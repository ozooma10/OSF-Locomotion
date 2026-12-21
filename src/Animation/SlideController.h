#pragma once

// Drives UE5 GASP FootOut combat slide animations (Into -> Loop -> Out)
// in response to Starfield's native Combat Slide state (bIsSliding + SlideStart/SlideEnd).
//
// While sliding (kInto / kLoop), Starfield retains native capsule velocity & crouch collision,
// FootLockIK stays released, and COM pitches smoothly to match longitudinal ground slope.
// On slide release (kExit), the matching Out_* recovery clip transitions directly into the
// player's chosen stance & gait (Stand/Crouch Idle, Walk, Crouch Walk, Run, or Sprint).

#include "Matching/MotionDatabase.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class SlidePhase : std::uint8_t
	{
		kInactive = 0,
		kInto,
		kLoop,
		kExit,
	};

	struct SlideInput
	{
		float dt = 1.0f / 60.0f;
		bool  isSliding = false;
		bool  isSneaking = false;
		bool  hasMoveIntent = false;
		bool  walkMode = false;
		bool  sprintHeld = false;
		bool  inReversal = false;
		bool  hardCancel = false;  // Airborne, boostpack, mantle, cover, swim, zero-G, external yield
		float actualSpeedXY = 0.0f;
		float desiredSpeedXY = 0.0f;
		float headingRad = 0.0f;

		// Actor-local foot positions for Lfoot vs Rfoot entry matching.
		float liveLFootY = 0.0f;
		float liveRFootY = 0.0f;
		bool  hasLiveFeet3D = false;
		float liveLFootLocal[3]{ 0.0f, 0.0f, 0.12f };
		float liveRFootLocal[3]{ 0.0f, 0.0f, 0.12f };

		// Optional world-space terrain normal below the capsule for ramp/slope pitch alignment.
		bool  hasGroundNormal = false;
		float groundNormalWorld[3]{ 0.0f, 0.0f, 1.0f };
	};

	struct SlideStepResult
	{
		SlidePhase   phase = SlidePhase::kInactive;
		bool         ownsPose = false;               // true during kInto / kLoop / kExit
		bool         isSlidingPose = false;          // true during kInto / kLoop (FootLockIK & SmoothMover OFF)
		bool         isExitingPose = false;          // true during kExit (rising back into gait/stance)
		bool         switchedClip = false;
		bool         justStartedSlide = false;
		bool         justExitedSlide = false;        // kInto/kLoop -> kExit
		bool         justFinishedSlideExit = false;  // kExit -> kInactive (triggers immediate MM handback)
		std::int32_t clipIndex = -1;
		float        entryTimeSec = 0.0f;
		float        blendDurationSec = 0.12f;
		float        playRate = 1.0f;
		float        slideElapsedSec = 0.0f;
		float        exitElapsedSec = 0.0f;
		float        exitProgress = 0.0f;            // [0..1] across kExit rise
		float        slopePitchRad = 0.0f;           // smoothed actor-local +X pitch (+uphill, -downhill)
	};

	class SlideController
	{
	public:
		struct Config
		{
			float sprintEntrySpeedMps = 4.40f;
			float intoBlendSec = 0.11f;
			float loopBlendSec = 0.22f;
			float exitBlendSec = 0.12f;
			float loopSwitchLeadSec = 0.35f;
			// Slides cancelled almost immediately (before hips drop) skip the ground-rise clip.
			float minSlideTimeForExitSec = 0.14f;
			float maxExitDurationSec = 0.85f;
			float stanceInterruptMinSec = 0.22f;
			float idleMoveInterruptMinSec = 0.18f;
			float reversalInterruptMinSec = 0.22f;
			float maxSlopePitchRad = 24.0f * Math::kDegToRad;
			float slopePitchHalfLifeSec = 0.055f;
		};

		[[nodiscard]] static const char* PhaseName(SlidePhase phase) noexcept
		{
			switch (phase) {
			case SlidePhase::kInactive: return "INACTIVE";
			case SlidePhase::kInto:     return "SLIDE_INTO";
			case SlidePhase::kLoop:     return "SLIDE_LOOP";
			case SlidePhase::kExit:     return "SLIDE_EXIT";
			default:                    return "UNKNOWN";
			}
		}

		void Configure(const Matching::MotionDatabase& db) noexcept
		{
			ClearCatalog();
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				const auto& c = db.clips[i];
				if (!c.isSlide) {
					continue;
				}
				const auto idx = static_cast<std::int32_t>(i);
				const std::size_t foot = (c.slideFootSide > 0) ? 1u : 0u;
				switch (c.slideKind) {
				case Matching::SlideClipKind::kIntoSprint:
					m_intoSprint[foot] = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kIntoRun:
					m_intoRun[foot] = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kLoop:
					m_loop = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutStandIdle:
					m_outStandIdle = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutCrouchIdle:
					m_outCrouchIdle = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutWalk:
					m_outWalk = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutCrouch:
					m_outCrouch = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutRun:
					m_outRun = idx;
					++m_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutSprint:
					m_outSprint = idx;
					++m_slideClipCount;
					break;
				default:
					break;
				}
			}
			// Fill single-foot fallbacks when only one lead foot exists.
			if (m_intoSprint[0] < 0) m_intoSprint[0] = m_intoSprint[1];
			if (m_intoSprint[1] < 0) m_intoSprint[1] = m_intoSprint[0];
			if (m_intoRun[0] < 0) m_intoRun[0] = m_intoRun[1];
			if (m_intoRun[1] < 0) m_intoRun[1] = m_intoRun[0];

			m_configured = (m_intoSprint[0] >= 0 || m_intoRun[0] >= 0 || m_loop >= 0);
		}

		void Reset() noexcept
		{
			m_phase = SlidePhase::kInactive;
			m_slideElapsedSec = 0.0f;
			m_intoBottomTimeSec = 0.0f;
			m_exitStartTimeSec = 0.0f;
			m_exitDoneTimeSec = 0.0f;
			m_exitElapsedSec = 0.0f;
			m_exitTargetSneaking = false;
			m_exitTargetMoving = false;
			m_slopePitchRad = 0.0f;
			m_needsClipRefresh = false;
		}

		void OnYielded() noexcept
		{
			Reset();
		}

		// Carry active slide progress across a bank switch (e.g. Lowered-360 -> Combat
		// or weapon draw/sheathe mid-slide) so the new bank resumes at matching time
		// rather than replaying the upright drop-in.
		void AdoptFrom(const SlideController& other) noexcept
		{
			if (!m_configured || other.m_phase == SlidePhase::kInactive) {
				Reset();
				return;
			}
			m_phase = other.m_phase;
			m_slideElapsedSec = other.m_slideElapsedSec;
			m_exitElapsedSec = other.m_exitElapsedSec;
			m_exitTargetSneaking = other.m_exitTargetSneaking;
			m_exitTargetMoving = other.m_exitTargetMoving;
			m_slopePitchRad = other.m_slopePitchRad;
			m_needsClipRefresh = true;
		}

		[[nodiscard]] bool IsConfigured() const noexcept { return m_configured; }
		[[nodiscard]] std::size_t SlideClipCount() const noexcept { return m_slideClipCount; }
		[[nodiscard]] SlidePhase Phase() const noexcept { return m_phase; }
		[[nodiscard]] bool IsActive() const noexcept { return m_phase != SlidePhase::kInactive; }
		// A fresh controller returns the default result until the first sliding
		// tick. After a slide, keep advancing any exit clocks and pitch decay.
		[[nodiscard]] bool NeedsUpdate(bool sliding) const noexcept
		{
			return sliding || IsActive() || m_needsClipRefresh || m_slopePitchRad != 0.f ||
			       m_slideElapsedSec != 0.f || m_exitElapsedSec != 0.f;
		}
		[[nodiscard]] bool IsSliding() const noexcept
		{
			return m_phase == SlidePhase::kInto || m_phase == SlidePhase::kLoop;
		}

		// Computes longitudinal ground slope pitch (rad) along actor heading (CW from +Y):
		//   +angle -> uphill (tilts +Y forward nose upward around right-handed +X)
		//   -angle -> downhill (tilts +Y forward nose downward around right-handed +X)
		[[nodiscard]] static float ComputeLongitudinalSlopePitchRad(
			const float normalWorld[3],
			float       headingRad,
			float       maxPitchRad = 24.0f * Math::kDegToRad) noexcept
		{
			const float nz = normalWorld[2];
			if (!std::isfinite(normalWorld[0]) || !std::isfinite(normalWorld[1]) ||
			    !std::isfinite(nz) || nz <= 0.15f) {
				return 0.0f;
			}
			const float fwdX = std::sin(headingRad);
			const float fwdY = std::cos(headingRad);
			const float fwdDotN = normalWorld[0] * fwdX + normalWorld[1] * fwdY;
			// Uphill surface normal tilts backward (-fwdDotN > 0); downhill tilts forward (-fwdDotN < 0).
			const float raw = std::atan2(-fwdDotN, nz);
			return std::clamp(raw, -maxPitchRad, maxPitchRad);
		}

		// Pre-multiplies actor-local COM rotation by a pure right-handed X-axis pitch quaternion.
		// Call BEFORE OffsetRootBone::ApplyToPose so the pitch axis stays aligned with visual heading.
		static void ApplySlopePitchToPose(
			std::vector<Math::PoseJoint>& pose,
			std::uint16_t                 comOzzIndex,
			float                         slopePitchRad) noexcept
		{
			if (comOzzIndex >= pose.size() || !std::isfinite(slopePitchRad) || std::abs(slopePitchRad) <= 1e-4f) {
				return;
			}
			const float half = 0.5f * slopePitchRad;
			const float qPitch[4]{ std::sin(half), 0.0f, 0.0f, std::cos(half) };
			float outRot[4]{};
			Math::QuatMul(qPitch, pose[comOzzIndex].rot, outRot);
			Math::QuatNormalize(outRot);
			for (int k = 0; k < 4; ++k) {
				pose[comOzzIndex].rot[k] = outRot[k];
			}
		}

		[[nodiscard]] SlideStepResult Update(
			const Matching::MotionDatabase& db,
			const SlideInput&               in,
			std::int32_t                    currentClip,
			float                           currentLocalTimeSec,
			const Config&                   cfg = {}) noexcept
		{
			SlideStepResult out{};
			const float dt = (std::isfinite(in.dt) && in.dt > 0.0f) ? std::min(in.dt, 0.10f) : 0.0f;

			if (!m_configured || in.hardCancel) {
				Reset();
				return out;
			}

			auto finishExit = [&]() noexcept {
				m_phase = SlidePhase::kInactive;
				m_needsClipRefresh = false;
				out.phase = SlidePhase::kInactive;
				out.ownsPose = false;
				out.justFinishedSlideExit = true;
			};

			auto enterInto = [&](float elapsedOffsetSec, float blendSec, bool isFreshStart) noexcept {
				const std::int32_t clipIdx = SelectIntoClip(db, in, cfg);
				if (clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= db.clips.size()) {
					Reset();
					return;
				}
				const auto& clip = db.clips[static_cast<std::size_t>(clipIdx)];
				const float entryStart = IntoEntryTimeSec(clip);
				m_intoBottomTimeSec = IntoBottomTimeSec(clip, entryStart);
				// On bank transfer well past the drop, switch straight into Loop if available.
				if (!isFreshStart && m_loop >= 0 && static_cast<std::size_t>(m_loop) < db.clips.size() &&
				    elapsedOffsetSec > (m_intoBottomTimeSec - entryStart) + 0.15f) {
					m_phase = SlidePhase::kLoop;
					out.clipIndex = m_loop;
					out.entryTimeSec = 0.0f;
					out.blendDurationSec = blendSec;
					out.playRate = 1.0f;
					out.switchedClip = true;
					return;
				}
				m_phase = SlidePhase::kInto;
				if (isFreshStart) {
					m_slideElapsedSec = 0.0f;
				}
				const float maxEntry = std::max(0.0f, clip.DurationSec() - 0.10f);
				out.clipIndex = clipIdx;
				out.entryTimeSec = std::clamp(entryStart + elapsedOffsetSec, 0.0f, maxEntry);
				out.blendDurationSec = blendSec;
				out.playRate = ComputeIntoPlayRate(in.actualSpeedXY, out.entryTimeSec < m_intoBottomTimeSec);
				out.switchedClip = true;
				out.justStartedSlide = isFreshStart;
			};

			auto enterExit = [&](float elapsedOffsetSec, float blendSec, bool isFreshExit) noexcept {
				const std::int32_t clipIdx = SelectExitClip(in);
				if (clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= db.clips.size()) {
					finishExit();
					return;
				}
				const auto& clip = db.clips[static_cast<std::size_t>(clipIdx)];
				m_phase = SlidePhase::kExit;
				m_exitStartTimeSec = OutEntryTimeSec(clip);
				m_exitDoneTimeSec = OutDoneTimeSec(clip, m_exitStartTimeSec);
				if (isFreshExit) {
					m_exitElapsedSec = 0.0f;
					m_exitTargetSneaking = in.isSneaking;
					m_exitTargetMoving = in.hasMoveIntent || in.desiredSpeedXY >= 0.35f;
				}
				const float maxEntry = std::max(0.0f, clip.DurationSec() - 0.05f);
				out.clipIndex = clipIdx;
				out.entryTimeSec = std::clamp(m_exitStartTimeSec + elapsedOffsetSec, 0.0f, maxEntry);
				out.blendDurationSec = blendSec;
				out.playRate = 1.05f;
				out.switchedClip = true;
				out.justExitedSlide = isFreshExit;
			};

			// Handle bank-transfer resume before ordinary phase advancement.
			if (m_needsClipRefresh) {
				m_needsClipRefresh = false;
				if ((m_phase == SlidePhase::kInto || m_phase == SlidePhase::kLoop) && !in.isSliding) {
					if (m_slideElapsedSec < cfg.minSlideTimeForExitSec) {
						finishExit();
					} else {
						enterExit(0.0f, cfg.exitBlendSec, /*isFreshExit=*/true);
					}
				} else if (m_phase == SlidePhase::kInto) {
					enterInto(m_slideElapsedSec, 0.08f, /*isFreshStart=*/false);
				} else if (m_phase == SlidePhase::kLoop) {
					if (m_loop >= 0 && static_cast<std::size_t>(m_loop) < db.clips.size()) {
						out.clipIndex = m_loop;
						out.entryTimeSec = 0.0f;
						out.blendDurationSec = 0.08f;
						out.playRate = 1.0f;
						out.switchedClip = true;
					} else {
						enterInto(m_slideElapsedSec, 0.08f, /*isFreshStart=*/false);
					}
				} else if (m_phase == SlidePhase::kExit) {
					if (in.isSliding) {
						enterInto(0.0f, cfg.intoBlendSec, /*isFreshStart=*/true);
					} else {
						enterExit(m_exitElapsedSec, 0.08f, /*isFreshExit=*/false);
					}
				}
			} else {
				switch (m_phase) {
				case SlidePhase::kInactive:
					if (in.isSliding) {
						enterInto(0.0f, cfg.intoBlendSec, /*isFreshStart=*/true);
					}
					break;

				case SlidePhase::kInto:
					m_slideElapsedSec += dt;
					if (!in.isSliding) {
						if (m_slideElapsedSec < cfg.minSlideTimeForExitSec) {
							finishExit();
						} else {
							enterExit(0.0f, cfg.exitBlendSec, /*isFreshExit=*/true);
						}
					} else {
						const bool validCur = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size());
						const float remaining = validCur
							? std::max(0.0f, db.clips[static_cast<std::size_t>(currentClip)].DurationSec() - currentLocalTimeSec)
							: 0.0f;
						if (validCur && remaining <= cfg.loopSwitchLeadSec &&
						    m_loop >= 0 && static_cast<std::size_t>(m_loop) < db.clips.size()) {
							m_phase = SlidePhase::kLoop;
							out.clipIndex = m_loop;
							out.entryTimeSec = 0.0f;
							out.blendDurationSec = cfg.loopBlendSec;
							out.playRate = 1.0f;
							out.switchedClip = true;
						} else {
							out.playRate = ComputeIntoPlayRate(in.actualSpeedXY, currentLocalTimeSec < m_intoBottomTimeSec);
						}
					}
					break;

				case SlidePhase::kLoop:
					m_slideElapsedSec += dt;
					if (!in.isSliding) {
						enterExit(0.0f, cfg.exitBlendSec, /*isFreshExit=*/true);
					} else {
						out.playRate = 1.0f;
					}
					break;

				case SlidePhase::kExit:
					if (in.isSliding) {
						enterInto(0.0f, cfg.intoBlendSec, /*isFreshStart=*/true);
						break;
					}
					m_exitElapsedSec += dt;
					// Starfield's Actor::IsSneaking() often flips false->true 2-6 frames after
					// bIsSliding clears. Retarget smoothly into the matching Crouch exit clip
					// early in kExit instead of aborting out of a standing rise mid-transition.
					if (!m_exitTargetSneaking && in.isSneaking && m_exitElapsedSec < cfg.stanceInterruptMinSec) {
						m_exitTargetSneaking = true;
						enterExit(m_exitElapsedSec, 0.08f, /*isFreshExit=*/false);
						break;
					}
					{
						const bool validCur = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size());
						const float clipDur = validCur ? db.clips[static_cast<std::size_t>(currentClip)].DurationSec() : 0.0f;
						const bool clipFinished = !validCur ||
							currentLocalTimeSec >= m_exitDoneTimeSec ||
							currentLocalTimeSec >= std::max(0.0f, clipDur - 0.05f);
						const bool timedOut = m_exitElapsedSec >= cfg.maxExitDurationSec;
						const bool stanceInterrupt =
							(in.isSneaking != m_exitTargetSneaking) && (m_exitElapsedSec >= cfg.stanceInterruptMinSec);
						const bool idleMoveInterrupt =
							!m_exitTargetMoving && in.hasMoveIntent && (m_exitElapsedSec >= cfg.idleMoveInterruptMinSec);
						const bool reversalInterrupt =
							in.inReversal && (m_exitElapsedSec >= cfg.reversalInterruptMinSec);
						if (clipFinished || timedOut || stanceInterrupt || idleMoveInterrupt || reversalInterrupt) {
							finishExit();
						} else {
							out.playRate = 1.05f;
						}
					}
					break;
				}
			}

			out.phase = m_phase;
			out.ownsPose = (m_phase != SlidePhase::kInactive);
			out.isSlidingPose = (m_phase == SlidePhase::kInto || m_phase == SlidePhase::kLoop);
			out.isExitingPose = (m_phase == SlidePhase::kExit);
			out.slideElapsedSec = m_slideElapsedSec;
			out.exitElapsedSec = m_exitElapsedSec;
			if (m_phase == SlidePhase::kExit) {
				const float span = std::max(0.15f, m_exitDoneTimeSec - m_exitStartTimeSec);
				const float progressed = out.switchedClip ? 0.0f : (currentLocalTimeSec - m_exitStartTimeSec);
				out.exitProgress = std::clamp(std::max(progressed, m_exitElapsedSec) / span, 0.0f, 1.0f);
			}

			// Smooth longitudinal slope pitch weighted by how low the body is in the slide.
			float pitchWeight = 0.0f;
			if (m_phase == SlidePhase::kInto) {
				pitchWeight = Math::Smoothstep(0.10f, 0.35f, m_slideElapsedSec);
			} else if (m_phase == SlidePhase::kLoop) {
				pitchWeight = 1.0f;
			} else if (m_phase == SlidePhase::kExit) {
				pitchWeight = 1.0f - Math::Smoothstep(0.05f, 0.65f, out.exitProgress);
			}
			const float rawSlopePitch = (pitchWeight > 1e-4f && in.hasGroundNormal)
				? ComputeLongitudinalSlopePitchRad(in.groundNormalWorld, in.headingRad, cfg.maxSlopePitchRad)
				: 0.0f;
			const float targetSlopePitch = rawSlopePitch * pitchWeight;
			if (dt > 0.0f) {
				m_slopePitchRad += (targetSlopePitch - m_slopePitchRad) * Math::ExpAlpha(dt, cfg.slopePitchHalfLifeSec);
			} else {
				m_slopePitchRad = targetSlopePitch;
			}
			if (targetSlopePitch == 0.0f && std::abs(m_slopePitchRad) < 1e-4f) {
				m_slopePitchRad = 0.0f;
			}
			out.slopePitchRad = m_slopePitchRad;
			return out;
		}

	private:
		void ClearCatalog() noexcept
		{
			m_intoSprint.fill(-1);
			m_intoRun.fill(-1);
			m_loop = -1;
			m_outStandIdle = -1;
			m_outCrouchIdle = -1;
			m_outWalk = -1;
			m_outCrouch = -1;
			m_outRun = -1;
			m_outSprint = -1;
			m_slideClipCount = 0;
			m_configured = false;
		}

		[[nodiscard]] static float IntoEntryTimeSec(const Matching::ClipEntry& clip) noexcept
		{
			const float invFps = (clip.fps > 0.0f) ? (1.0f / clip.fps) : (1.0f / 30.0f);
			if (clip.hasBakedEntryWindow && clip.entryStartFrame < clip.frameCount) {
				const float bakedStart = static_cast<float>(clip.entryStartFrame) * invFps;
				const float bakedEnd = (clip.entryEndFrame > clip.entryStartFrame && clip.entryEndFrame <= clip.frameCount)
					? static_cast<float>(clip.entryEndFrame) * invFps
					: std::min(bakedStart + 0.40f, clip.DurationSec());
				// Trim ~85 ms of pre-drop sprint run-up so the body drops promptly on trigger
				// and spends more of Starfield's ~0.68 s slide window in the low FootOut glide.
				const float maxSnappyStart = std::max(bakedStart, bakedEnd - 0.18f);
				return std::min(bakedStart + 0.085f, maxSnappyStart);
			}
			return std::min(0.60f, clip.DurationSec() * 0.25f);
		}

		[[nodiscard]] static float IntoBottomTimeSec(const Matching::ClipEntry& clip, float entryStartSec) noexcept
		{
			const float invFps = (clip.fps > 0.0f) ? (1.0f / clip.fps) : (1.0f / 30.0f);
			if (clip.hasBakedEntryWindow && clip.entryEndFrame > clip.entryStartFrame && clip.entryEndFrame <= clip.frameCount) {
				return static_cast<float>(clip.entryEndFrame) * invFps;
			}
			return std::min(entryStartSec + 0.40f, clip.DurationSec());
		}

		[[nodiscard]] static float OutEntryTimeSec(const Matching::ClipEntry& clip) noexcept
		{
			const float invFps = (clip.fps > 0.0f) ? (1.0f / clip.fps) : (1.0f / 30.0f);
			if (clip.hasBakedEntryWindow && clip.entryStartFrame < clip.frameCount) {
				return static_cast<float>(clip.entryStartFrame) * invFps;
			}
			return std::min(0.20f, clip.DurationSec() * 0.20f);
		}

		[[nodiscard]] static float OutDoneTimeSec(const Matching::ClipEntry& clip, float entryStartSec) noexcept
		{
			const float invFps = (clip.fps > 0.0f) ? (1.0f / clip.fps) : (1.0f / 30.0f);
			if (clip.hasBakedEntryWindow && clip.entryEndFrame > clip.entryStartFrame && clip.entryEndFrame <= clip.frameCount) {
				return static_cast<float>(clip.entryEndFrame) * invFps;
			}
			return std::min(entryStartSec + 0.55f, clip.DurationSec());
		}

		[[nodiscard]] static float ComputeIntoPlayRate(float actualSpeedXY, bool stillDropping) noexcept
		{
			if (!stillDropping) {
				return 1.0f;
			}
			return std::clamp(1.12f + 0.03f * std::max(0.0f, actualSpeedXY - 5.0f), 1.08f, 1.26f);
		}

		[[nodiscard]] std::int32_t SelectIntoClip(
			const Matching::MotionDatabase& db,
			const SlideInput&               in,
			const Config&                   cfg) const noexcept
		{
			const bool preferSprint = (in.sprintHeld || in.actualSpeedXY >= cfg.sprintEntrySpeedMps) && (m_intoSprint[0] >= 0);
			const auto& pair = preferSprint ? m_intoSprint : (m_intoRun[0] >= 0 ? m_intoRun : m_intoSprint);
			const std::int32_t leftIdx = db.FindPlayableClip(pair[0]) ? pair[0] : -1;
			const std::int32_t rightIdx = db.FindPlayableClip(pair[1]) ? pair[1] : -1;
			if (leftIdx < 0 && rightIdx < 0) {
				return m_loop;
			}
			if (leftIdx < 0) return rightIdx;
			if (rightIdx < 0 || leftIdx == rightIdx) return leftIdx;

			if (in.hasLiveFeet3D) {
				auto poseDistSq = [&](std::int32_t clipIdx) noexcept -> float {
					const auto& c = db.clips[static_cast<std::size_t>(clipIdx)];
					const std::uint32_t ef = (c.hasBakedEntryWindow && c.entryStartFrame < c.frameCount)
						? c.entryStartFrame
						: std::min<std::uint32_t>(18u, c.frameCount - 1u);
					const std::size_t gf = static_cast<std::size_t>(c.startFrameIndex) + ef;
					if (gf >= db.frames.size()) return 1e9f;
					const auto& fr = db.frames[gf];
					auto sq = [](float a, float b) noexcept { const float d = a - b; return d * d; };
					return sq(in.liveLFootLocal[0], fr.lFootLocal[0]) +
					       2.0f * sq(in.liveLFootLocal[1], fr.lFootLocal[1]) +
					       sq(in.liveLFootLocal[2], fr.lFootLocal[2]) +
					       sq(in.liveRFootLocal[0], fr.rFootLocal[0]) +
					       2.0f * sq(in.liveRFootLocal[1], fr.rFootLocal[1]) +
					       sq(in.liveRFootLocal[2], fr.rFootLocal[2]);
				};
				return (poseDistSq(rightIdx) < poseDistSq(leftIdx)) ? rightIdx : leftIdx;
			}
			return (in.liveRFootY > in.liveLFootY) ? rightIdx : leftIdx;
		}

		[[nodiscard]] std::int32_t SelectExitClip(const SlideInput& in) const noexcept
		{
			auto firstValid = [](std::initializer_list<std::int32_t> candidates) noexcept -> std::int32_t {
				for (const std::int32_t c : candidates) {
					if (c >= 0) return c;
				}
				return -1;
			};
			const bool moving = in.hasMoveIntent || in.desiredSpeedXY >= 0.35f;
			if (in.isSneaking) {
				return moving
					? firstValid({ m_outCrouch, m_outCrouchIdle, m_outWalk, m_outRun })
					: firstValid({ m_outCrouchIdle, m_outCrouch, m_outStandIdle, m_outWalk });
			}
			if (!moving) {
				return firstValid({ m_outStandIdle, m_outWalk, m_outCrouchIdle, m_outRun });
			}
			if (in.sprintHeld && in.desiredSpeedXY >= 4.50f) {
				return firstValid({ m_outSprint, m_outRun, m_outWalk, m_outStandIdle });
			}
			if (in.walkMode || in.desiredSpeedXY < 2.30f) {
				return firstValid({ m_outWalk, m_outRun, m_outStandIdle, m_outCrouch });
			}
			return firstValid({ m_outRun, m_outSprint, m_outWalk, m_outStandIdle });
		}

		std::array<std::int32_t, 2> m_intoSprint{ -1, -1 };  // [0]=Lfoot, [1]=Rfoot
		std::array<std::int32_t, 2> m_intoRun{ -1, -1 };     // [0]=Lfoot, [1]=Rfoot
		std::int32_t m_loop = -1;
		std::int32_t m_outStandIdle = -1;
		std::int32_t m_outCrouchIdle = -1;
		std::int32_t m_outWalk = -1;
		std::int32_t m_outCrouch = -1;
		std::int32_t m_outRun = -1;
		std::int32_t m_outSprint = -1;
		std::size_t  m_slideClipCount = 0;
		bool         m_configured = false;

		SlidePhase   m_phase = SlidePhase::kInactive;
		float        m_slideElapsedSec = 0.0f;
		float        m_intoBottomTimeSec = 0.0f;
		float        m_exitStartTimeSec = 0.0f;
		float        m_exitDoneTimeSec = 0.0f;
		float        m_exitElapsedSec = 0.0f;
		bool         m_exitTargetSneaking = false;
		bool         m_exitTargetMoving = false;
		float        m_slopePitchRad = 0.0f;
		bool         m_needsClipRefresh = false;
	};

	// The native slide signal spans bank changes and outlives some interruptions.
	// Only a fresh signal can start an OSF slide. Keep the current owner through
	// the glide and let an existing recovery finish even if the option changed.
	struct SlideHandoff
	{
		bool wasSliding = false;

		[[nodiscard]] bool Update(bool animations, bool sliding, const SlideController& current) noexcept
		{
			const bool starting = sliding && !wasSliding;
			wasSliding = sliding;
			if (starting) return animations;
			return sliding ? current.IsSliding() : current.IsActive();
		}
	};
}
