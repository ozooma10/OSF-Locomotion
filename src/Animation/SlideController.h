#pragma once

// Engine-free UE 5.8 GASP Momentum Power Slide state machine (M_Relaxed_Slide_FootOut_*).
//
// Triggers in Holstered 3P mode from EITHER:
//   1. Native Starfield Gymnastics combat slide (`SlideStart` graph event), OR
//   2. Kinetic Sprint / High-Speed Landing Crouch-Slide: pressing Crouch while sprinting
//      (>= 4.6 m/s) or within 0.30 s of a high-speed Grav Dash / Boost landing (>= 5.2 m/s),
//      delivering Apex/Titanfall-style momentum carry straight across flat decks and downhill ramps!
//
// Always yields cleanly on Jump (instant Slide-Jump momentum launch!), airborne fall,
// Boost/Grav Dash, weapon draw, 1P, or OSF scenes.

#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	enum class SlidePhase : std::uint8_t
	{
		kInactive = 0,
		kInto,
		kLoop,
		kExiting,
	};

	struct SlideInput
	{
		double      nowSec = 0.0;
		float       dt = 1.0f / 60.0f;
		float       actualSpeedXY = 0.0f;
		bool        hasMoveIntent = false;
		bool        sprintHeld = false;
		bool        walkMode = false;
		bool        isSneaking = false;
		bool        crouchPressedEdge = false;   // !prevIsSneaking && isSneaking
		bool        nativeSlideActive = false;   // Starfield SlideStart -> SneakStart event
		bool        justTouchedDown = false;     // true on exact landing impact frame (allows hold-crouch slide-land!)
		bool        justLandedRecently = false;  // true during landing or within ~0.30s post-touchdown
		bool        jumpInterrupt = false;       // jumpPressed || inJumpState || isInAir
		bool        hardYield = false;           // airborne yield, combat, 1P, sit, OSF scene, disabled
		std::int8_t slopeState = 0;              // +1 uphill, -1 downhill, 0 flat
		float       liveLFootY = 0.0f;
		float       liveRFootY = 0.0f;
	};

	struct SlideStepResult
	{
		SlidePhase   phase = SlidePhase::kInactive;
		bool         ownsPose = false;           // true while driving Into / Loop / Exiting
		bool         isSlidingLow = false;       // true in kInto / kLoop (FootLockIK OFF, low deck glide)
		bool         driveSlidePhysics = false;  // true while SmoothMover should use RootMotionMode::kSlide
		bool         switchedClip = false;
		bool         justStarted = false;
		bool         justFinished = false;
		std::int32_t clipIndex = -1;
		float        entryTimeSec = 0.0f;
		float        blendDurationSec = 0.14f;
		float        playRate = 1.0f;
		float        slideSpeedMps = 0.0f;       // momentum-coupled glide speed for SmoothMover::kSlide
		float        elapsedSec = 0.0f;
		float        phaseElapsedSec = 0.0f;
	};

	class SlideController
	{
	public:
		struct Config
		{
			float minSprintSlideSpeedMps = 4.60f;  // pressing crouch while sprinting >= 4.6 m/s launches slide
			float minLandSlideSpeedMps = 5.10f;    // high-speed landing crouch-slide threshold
			float launchBoostMinSpeedMps = 7.35f;  // athletic kick-in speed on a normal sprint slide
			float maxCarrySlideSpeedMps = 16.5f;   // preserves massive Grav Dash / Boost landing carry!
			float flatDecelMps2 = 4.50f;           // linear deck friction on flat ground
			float viscousDrag = 0.42f;             // smooth air/surface drag at high carry speeds
			float downhillSlopeBoostMps2 = 2.60f;  // reduces friction downhill (longer, faster ramp slides!)
			float uphillExtraDecelMps2 = 3.80f;    // uphill slides lose momentum faster
			float minSlideSpeedMps = 2.15f;        // speed where slide smoothly exits to Out_*
			float intoDurationSec = 0.50f;         // f14 -> f29 drop from sprint into low FootOut slide
			float minCommitSec = 0.30f;            // prevents 1-frame crouch-tap jitter before exit
			float maxFlatSlideSec = 1.25f;         // max flat slide duration before clean exit
			float maxDownhillSlideSec = 2.10f;     // downhill / high-carry slide ceiling
			float exitHoldSec = 0.54f;             // f6 -> f22 smooth rise back to Run/Sprint/Crouch/Idle
			float cooldownSec = 0.65f;             // anti-spam cooldown between slides
		};

		void Configure(const Matching::MotionDatabase& a_db) noexcept
		{
			ClearCatalog();
			for (std::size_t i = 0; i < a_db.clips.size(); ++i) {
				const auto& c = a_db.clips[i];
				if (!c.isSlide) {
					continue;
				}
				const auto idx = static_cast<std::int32_t>(i);
				const std::size_t f = (c.slideFootSide > 0) ? 1u : 0u;
				switch (c.slideKind) {
				case Matching::SlideClipKind::kIntoRun:
					_intoRun[f] = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kIntoSprint:
					_intoSprint[f] = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kLoop:
					_loopClip = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutIdleStand:
					_outIdleStand = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutIdleCrouch:
					_outIdleCrouch = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutMovingCrouch:
					_outMovingCrouch = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutMovingWalk:
					_outMovingWalk = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutMovingRun:
					_outMovingRun = idx;
					++_slideClipCount;
					break;
				case Matching::SlideClipKind::kOutMovingSprint:
					_outMovingSprint = idx;
					++_slideClipCount;
					break;
				default:
					break;
				}
			}
			if (_intoRun[0] < 0) _intoRun[0] = _intoRun[1];
			if (_intoRun[1] < 0) _intoRun[1] = _intoRun[0];
			if (_intoSprint[0] < 0) _intoSprint[0] = _intoSprint[1];
			if (_intoSprint[1] < 0) _intoSprint[1] = _intoSprint[0];
			if (_intoSprint[0] < 0) _intoSprint = _intoRun;
			if (_intoRun[0] < 0) _intoRun = _intoSprint;

			_configured = (_intoRun[0] >= 0 && _loopClip >= 0 && _outMovingRun >= 0);
			Reset();
		}

		[[nodiscard]] static const char* PhaseName(SlidePhase a_phase) noexcept
		{
			switch (a_phase) {
			case SlidePhase::kInactive: return "INACTIVE";
			case SlidePhase::kInto:     return "SLIDE_INTO";
			case SlidePhase::kLoop:     return "SLIDE_LOOP";
			case SlidePhase::kExiting:  return "SLIDE_OUT";
			default:                    return "UNKNOWN";
			}
		}

		[[nodiscard]] bool IsConfigured() const noexcept { return _configured; }
		[[nodiscard]] std::uint32_t SlideClipCount() const noexcept { return _slideClipCount; }
		[[nodiscard]] SlidePhase Phase() const noexcept { return _phase; }
		[[nodiscard]] bool IsActive() const noexcept { return _phase != SlidePhase::kInactive; }

		void Reset() noexcept
		{
			_phase = SlidePhase::kInactive;
			_activeClip = -1;
			_phaseElapsedSec = 0.0f;
			_totalElapsedSec = 0.0f;
			_slideSpeedMps = 0.0f;
			_lastExitSec = -10.0;
			_startedFromNative = false;
			_prevSprintHeld = false;
		}

		[[nodiscard]] SlideStepResult Update(
			const Matching::MotionDatabase& a_db,
			const SlideInput&               a_in,
			const Config&                   a_cfg = {}) noexcept
		{
			SlideStepResult out{};
			const float dt = std::clamp(a_in.dt, 0.001f, 0.1f);
			const bool sprintPressedEdge = a_in.sprintHeld && !_prevSprintHeld;
			_prevSprintHeld = a_in.sprintHeld;

			if (!_configured || a_in.hardYield || a_in.jumpInterrupt) {
				if (_phase != SlidePhase::kInactive) {
					_lastExitSec = a_in.nowSec;
					_phase = SlidePhase::kInactive;
					_activeClip = -1;
					_slideSpeedMps = 0.0f;
					out.justFinished = true;
				}
				return out;
			}

			const auto startExit = [&]() noexcept {
				const std::int32_t exitClip = SelectExitClip(a_in);
				_phase = SlidePhase::kExiting;
				_activeClip = exitClip;
				_phaseElapsedSec = 0.0f;
				out.switchedClip = true;
				out.clipIndex = exitClip;
				out.entryTimeSec = ComputeExitEntrySec(a_db, exitClip);
				out.blendDurationSec = 0.14f;
				out.playRate = 1.08f;
			};

			switch (_phase) {
			case SlidePhase::kInactive: {
				const bool cooldownReady = (a_in.nowSec - _lastExitSec) >= static_cast<double>(a_cfg.cooldownSec);
				const bool kineticSprintTrigger =
					cooldownReady &&
					a_in.hasMoveIntent &&
					((a_in.crouchPressedEdge && a_in.actualSpeedXY >= a_cfg.minSprintSlideSpeedMps) ||
					 (a_in.crouchPressedEdge && a_in.justLandedRecently && a_in.actualSpeedXY >= a_cfg.minLandSlideSpeedMps) ||
					 (a_in.justTouchedDown && a_in.isSneaking && a_in.actualSpeedXY >= a_cfg.minLandSlideSpeedMps));
				const bool nativeTrigger = a_in.nativeSlideActive && cooldownReady;

				if (nativeTrigger || kineticSprintTrigger) {
					const bool useSprintInto = (a_in.actualSpeedXY >= 4.80f || a_in.sprintHeld);
					const auto& pair = useSprintInto ? _intoSprint : _intoRun;
					// Match lead foot: if left foot is ahead (+Y), pick Lfoot slide entry.
					const std::int32_t clip = (a_in.liveLFootY >= a_in.liveRFootY) ? pair[0] : pair[1];

					_phase = SlidePhase::kInto;
					_activeClip = clip;
					_phaseElapsedSec = 0.0f;
					_totalElapsedSec = 0.0f;
					_startedFromNative = nativeTrigger;
					_slideSpeedMps = std::clamp(
						std::max(a_in.actualSpeedXY, a_cfg.launchBoostMinSpeedMps),
						a_cfg.launchBoostMinSpeedMps,
						a_cfg.maxCarrySlideSpeedMps);

					out.justStarted = true;
					out.switchedClip = true;
					out.clipIndex = clip;
					out.entryTimeSec = ComputeIntoEntrySec(a_db, clip);
					out.blendDurationSec = 0.12f;
					out.playRate = std::clamp(0.95f + (_slideSpeedMps - 5.5f) * 0.03f, 0.95f, 1.22f);
				}
				break;
			}

			case SlidePhase::kInto:
			case SlidePhase::kLoop: {
				_phaseElapsedSec += dt;
				_totalElapsedSec += dt;

				// Advance momentum-preserving deck slide physics (slope-aware!).
				float decel = a_cfg.flatDecelMps2 + _slideSpeedMps * a_cfg.viscousDrag;
				if (a_in.slopeState < 0) {
					decel = std::max(0.85f, decel - a_cfg.downhillSlopeBoostMps2);
				} else if (a_in.slopeState > 0) {
					decel += a_cfg.uphillExtraDecelMps2;
				}
				_slideSpeedMps = std::max(0.0f, _slideSpeedMps - decel * dt);

				const float maxDur = (a_in.slopeState < 0 || _slideSpeedMps > 7.5f)
					? a_cfg.maxDownhillSlideSec
					: a_cfg.maxFlatSlideSec;
				const bool userReleasedCrouch =
					!_startedFromNative && !a_in.isSneaking && (_totalElapsedSec >= a_cfg.minCommitSec);
				const bool nativeEnded =
					_startedFromNative && !a_in.nativeSlideActive && (_totalElapsedSec >= a_cfg.minCommitSec);
				const bool sprintPopOut =
					sprintPressedEdge && (_totalElapsedSec >= 0.24f);

				if (_slideSpeedMps <= a_cfg.minSlideSpeedMps ||
				    _totalElapsedSec >= maxDur ||
				    userReleasedCrouch ||
				    nativeEnded ||
				    sprintPopOut) {
					startExit();
				} else if (_phase == SlidePhase::kInto && _phaseElapsedSec >= a_cfg.intoDurationSec) {
					_phase = SlidePhase::kLoop;
					_activeClip = _loopClip;
					_phaseElapsedSec = 0.0f;
					out.switchedClip = true;
					out.clipIndex = _loopClip;
					out.entryTimeSec = 0.0f;
					out.blendDurationSec = 0.16f;
					out.playRate = std::clamp(0.85f + (_slideSpeedMps / 6.0f) * 0.25f, 0.85f, 1.30f);
				} else {
					out.clipIndex = _activeClip;
					out.playRate = (_phase == SlidePhase::kLoop)
						? std::clamp(0.85f + (_slideSpeedMps / 6.0f) * 0.25f, 0.85f, 1.30f)
						: 1.05f;
				}
				break;
			}

			case SlidePhase::kExiting: {
				_phaseElapsedSec += dt;
				_totalElapsedSec += dt;
				// Gently bleed residual slide speed while rising back up into the target gait.
				_slideSpeedMps = std::max(0.0f, _slideSpeedMps - 5.5f * dt);
				out.clipIndex = _activeClip;
				out.playRate = 1.08f;

				if (_phaseElapsedSec >= a_cfg.exitHoldSec) {
					_lastExitSec = a_in.nowSec;
					_phase = SlidePhase::kInactive;
					_activeClip = -1;
					_slideSpeedMps = 0.0f;
					out.justFinished = true;
				}
				break;
			}
			}

			out.phase = _phase;
			out.ownsPose = (_phase != SlidePhase::kInactive);
			out.isSlidingLow = (_phase == SlidePhase::kInto || _phase == SlidePhase::kLoop);
			out.driveSlidePhysics = (_phase == SlidePhase::kInto || _phase == SlidePhase::kLoop);
			out.slideSpeedMps = _slideSpeedMps;
			out.elapsedSec = _totalElapsedSec;
			out.phaseElapsedSec = _phaseElapsedSec;
			return out;
		}

	private:
		void ClearCatalog() noexcept
		{
			_intoRun = { -1, -1 };
			_intoSprint = { -1, -1 };
			_loopClip = -1;
			_outIdleStand = -1;
			_outIdleCrouch = -1;
			_outMovingCrouch = -1;
			_outMovingWalk = -1;
			_outMovingRun = -1;
			_outMovingSprint = -1;
			_slideClipCount = 0u;
			_configured = false;
		}

		[[nodiscard]] std::int32_t SelectExitClip(const SlideInput& a_in) const noexcept
		{
			if (!a_in.hasMoveIntent) {
				if (a_in.isSneaking && _outIdleCrouch >= 0) return _outIdleCrouch;
				if (_outIdleStand >= 0) return _outIdleStand;
				return _outIdleCrouch >= 0 ? _outIdleCrouch : _outMovingRun;
			}
			if (a_in.isSneaking && !a_in.sprintHeld && _outMovingCrouch >= 0) {
				return _outMovingCrouch;
			}
			if (a_in.sprintHeld && _outMovingSprint >= 0) {
				return _outMovingSprint;
			}
			if (a_in.walkMode && _outMovingWalk >= 0) {
				return _outMovingWalk;
			}
			return _outMovingRun;
		}

		[[nodiscard]] static float ComputeIntoEntrySec(
			const Matching::MotionDatabase& a_db,
			std::int32_t                    a_clipIndex) noexcept
		{
			if (a_clipIndex < 0 || static_cast<std::size_t>(a_clipIndex) >= a_db.clips.size()) {
				return 0.0f;
			}
			const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIndex)];
			const float fps = (c.fps > 1.0f) ? c.fps : 30.0f;
			const std::uint32_t entryF = c.hasBakedEntryWindow ? c.entryStartFrame : 14u;
			return static_cast<float>(std::min(entryF, c.frameCount > 1u ? c.frameCount - 1u : 0u)) / fps;
		}

		[[nodiscard]] static float ComputeExitEntrySec(
			const Matching::MotionDatabase& a_db,
			std::int32_t                    a_clipIndex) noexcept
		{
			if (a_clipIndex < 0 || static_cast<std::size_t>(a_clipIndex) >= a_db.clips.size()) {
				return 0.0f;
			}
			const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIndex)];
			const float fps = (c.fps > 1.0f) ? c.fps : 30.0f;
			const std::uint32_t entryF = c.hasBakedEntryWindow ? c.entryStartFrame : 6u;
			return static_cast<float>(std::min(entryF, c.frameCount > 1u ? c.frameCount - 1u : 0u)) / fps;
		}

		std::array<std::int32_t, 2> _intoRun{ -1, -1 };
		std::array<std::int32_t, 2> _intoSprint{ -1, -1 };
		std::int32_t                _loopClip = -1;
		std::int32_t                _outIdleStand = -1;
		std::int32_t                _outIdleCrouch = -1;
		std::int32_t                _outMovingCrouch = -1;
		std::int32_t                _outMovingWalk = -1;
		std::int32_t                _outMovingRun = -1;
		std::int32_t                _outMovingSprint = -1;
		std::uint32_t               _slideClipCount = 0u;
		bool                        _configured = false;

		SlidePhase   _phase = SlidePhase::kInactive;
		std::int32_t _activeClip = -1;
		float        _phaseElapsedSec = 0.0f;
		float        _totalElapsedSec = 0.0f;
		float        _slideSpeedMps = 0.0f;
		double       _lastExitSec = -10.0;
		bool         _startedFromNative = false;
		bool         _prevSprintHeld = false;
	};
}
