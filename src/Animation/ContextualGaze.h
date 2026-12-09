#pragma once

// Engine-free Contextual World POI Gaze controller for OSF Locomotion.
// Feeds two high-signal, low-noise exploration gaze cues into AdditiveLeanAndLookController
// (which drives UE 5.8 .mmao AdditiveAimOffsetLibrary with cascaded Head->Chest lead-lag):
//   1. Nearby speaking NPCs & companions (head/eye-level target, front hemisphere, with
//      strict saliency hysteresis, natural dwell limits, and per-target cooldowns so the
//      player never creepily stares or ping-pongs in crowds).
//   2. Cliff / balcony / ledge drop-off peek when standing still directly in front of a
//      verified drop >= 1.8 m (two-ray clear-sight + downward drop check so walls, stairs,
//      and curbs never false-trigger).
// Always yields immediately to active mouse look, jogging/sprinting, sharp turns, camera
// front-orbit inspection, drawn/lowered weapons, airborne states, or head/neck leases.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	struct GazePoiCandidate
	{
		std::uint32_t formId = 0u;
		float         headWorld[3]{ 0.0f, 0.0f, 0.0f };
		bool          isSpeaking = false;
		bool          isCompanion = false;
		bool          valid = false;
	};

	struct GazePoiSnapshot
	{
		static constexpr std::size_t                 kMaxCandidates = 4u;
		std::array<GazePoiCandidate, kMaxCandidates> candidates{};
		std::uint8_t                                 count = 0u;
		std::uint32_t                                generation = 0u;
	};

	struct LedgeProbeRays
	{
		// Forward clear-sight ray at chest height (rejects walls/doors/pillars directly ahead).
		float forwardStart[3]{ 0.0f, 0.0f, 0.0f };
		float forwardEnd[3]{ 0.0f, 0.0f, 0.0f };
		// Vertical drop ray at probe point ahead (only meaningful when forward ray does not hit).
		float downStart[3]{ 0.0f, 0.0f, 0.0f };
		float downEnd[3]{ 0.0f, 0.0f, 0.0f };
		float probeXY[2]{ 0.0f, 0.0f };
	};

	struct LedgeProbeSample
	{
		bool  detected = false;
		float dropDepthM = 0.0f;
		float targetPitchDeg = 0.0f;
	};

	enum class GazePoiKind : std::uint8_t
	{
		kNone = 0u,
		kSpeakingNpc = 1u,
		kCompanion = 2u,
		kLedgePeek = 3u,
	};

	class ContextualGazeController
	{
	public:
		struct Config
		{
			// Exploration speed & camera suppression thresholds:
			float maxActiveSpeedMps = 1.85f;      // idle + relaxed walk only; jog/sprint suppresses POI gaze
			float ledgeMaxSpeedMps = 0.25f;       // ledge peek strictly from grounded standstill
			float maxCamFrontOrbitDeg = 115.0f;   // yield to AimOffset wrap-back when inspecting front face
			float mousePanYawRateRadS = 0.45f;    // ~26 deg/s mouse pan immediately yields to player intent
			float mousePanPitchRateRadS = 0.35f;  // ~20 deg/s vertical mouse pan immediately yields
			float mousePanCooldownSec = 0.85f;    // quiet window after mouse stops before POI resumes
			float activeTurnYieldRad = 0.65f;     // ~37 deg desired turn error yields to turn look-ahead
			float snapshotStaleSec = 0.65f;       // drop NPC candidates if main-thread probe hasn't ticked

			// NPC / companion geometry & salience bounds:
			float minNpcDistM = 0.65f;
			float maxSpeakingDistM = 6.00f;
			float maxCompanionDistM = 4.20f;
			float maxNpcYawDeg = 78.0f;           // acquisition front cone (+-78 deg)
			float holdNpcYawDeg = 86.0f;          // release hysteresis cone (+-86 deg)
			float maxNpcPitchDeg = 44.0f;         // reject actors directly above/below on other floors
			float maxOutYawDeg = 72.0f;           // comfortable anatomical POI yaw ceiling
			float maxOutPitchUpDeg = 34.0f;
			float maxOutPitchDownDeg = 40.0f;

			// Dwell timers & cooldowns (prevents creepy staring and crowd ping-pong):
			float maxSpeakingDwellSec = 5.50f;    // look naturally during dialogue/barks, then glance away briefly
			float speakingTailSec = 0.55f;        // hold briefly after NPC finishes a line
			float speakingCooldownSec = 5.00f;    // cooldown before re-acquiring same speaker after max dwell
			float maxCompanionDwellSec = 2.25f;   // warm ~2.25s glance at quiet nearby companion
			float companionCooldownSec = 16.00f;  // long cooldown so you don't stare at your companion

			// Ledge drop-off peek thresholds:
			float ledgeProbeAheadM = 0.85f;
			float ledgeClearHeightM = 1.12f;      // chest height clears low balcony railings, hits solid walls
			float ledgeMaxCastDepthM = 4.50f;
			float ledgeMinDropM = 1.80f;          // strictly greater than stairs/curbs/porches
			float ledgeConfirmSec = 0.35f;        // require steady standing presence at the edge
			float maxLedgeDwellSec = 3.20f;       // glance down over the drop, then lift back to the vista
			float ledgeCooldownSec = 12.00f;      // cooldown at same spot (resets if player walks >1.2m away)
			float ledgeResetMoveDistM = 1.20f;

			// Output smoothing & peak blend weights:
			float speakingBlendWeight = 0.88f;
			float companionBlendWeight = 0.72f;
			float ledgeBlendWeight = 0.80f;
			float blendInHalfLifeSec = 0.14f;
			float blendOutHalfLifeSec = 0.12f;
			float fastCancelHalfLifeSec = 0.065f;
			float angleSmoothHalfLifeSec = 0.055f;
		};

		struct Input
		{
			bool            enabled = true;
			bool            yieldHeadNeck = false;
			bool            weaponDrawnOrLowered = false;
			bool            isAirborne = false;
			bool            grounded = true;
			bool            isCrouching = false;
			bool            hasMoveInput = false;
			float           capsuleWorld[3]{ 0.0f, 0.0f, 0.0f };
			float           visualWorldHeading = 0.0f;
			float           camWorldYaw = 0.0f;
			float           camPitchRad = 0.0f;
			float           desiredWorldYaw = 0.0f;
			float           speedXY = 0.0f;
			LedgeProbeSample ledge{};
		};

		struct Output
		{
			bool          active = false;
			GazePoiKind   kind = GazePoiKind::kNone;
			std::uint32_t targetFormId = 0u;
			float         yawDeg = 0.0f;
			float         pitchDeg = 0.0f;
			float         blendWeight = 0.0f;
		};

		// Builds the two-ray ledge probe (forward clear-sight + downward drop ray) in Starfield world space.
		[[nodiscard]] static LedgeProbeRays BuildLedgeProbeRays(
			const float a_capsuleWorld[3],
			float       a_visualWorldHeading,
			bool        a_isCrouching,
			const Config& a_cfg = {}) noexcept
		{
			LedgeProbeRays r{};
			const float fwdX = std::sin(a_visualWorldHeading);
			const float fwdY = std::cos(a_visualWorldHeading);
			const float clearH = a_isCrouching ? std::min(a_cfg.ledgeClearHeightM, 0.82f) : a_cfg.ledgeClearHeightM;
			const float ahead = std::clamp(a_cfg.ledgeProbeAheadM, 0.55f, 1.25f);

			r.forwardStart[0] = a_capsuleWorld[0] + fwdX * 0.18f;
			r.forwardStart[1] = a_capsuleWorld[1] + fwdY * 0.18f;
			r.forwardStart[2] = a_capsuleWorld[2] + clearH;

			r.forwardEnd[0] = a_capsuleWorld[0] + fwdX * (ahead + 0.06f);
			r.forwardEnd[1] = a_capsuleWorld[1] + fwdY * (ahead + 0.06f);
			r.forwardEnd[2] = a_capsuleWorld[2] + clearH;

			r.probeXY[0] = a_capsuleWorld[0] + fwdX * ahead;
			r.probeXY[1] = a_capsuleWorld[1] + fwdY * ahead;

			r.downStart[0] = r.probeXY[0];
			r.downStart[1] = r.probeXY[1];
			r.downStart[2] = a_capsuleWorld[2] + clearH;

			r.downEnd[0] = r.probeXY[0];
			r.downEnd[1] = r.probeXY[1];
			r.downEnd[2] = a_capsuleWorld[2] - std::max(a_cfg.ledgeMaxCastDepthM, a_cfg.ledgeMinDropM + 1.0f);
			return r;
		}

		// Evaluates the two-ray physics result into a LedgeProbeSample.
		//   a_forwardBlocked : true if the forward chest-height ray hit a wall/obstacle
		//   a_downHitValid   : true if the downward ray hit geometry
		//   a_downHitWorldZ  : Z coordinate of the downward hit (when a_downHitValid)
		[[nodiscard]] static LedgeProbeSample EvaluateLedgeProbe(
			float         a_capsuleZ,
			bool          a_hasGroundUnderFeet,
			bool          a_isCrouching,
			bool          a_forwardBlocked,
			bool          a_downHitValid,
			float         a_downHitWorldZ,
			const Config& a_cfg = {}) noexcept
		{
			LedgeProbeSample out{};
			if (!a_hasGroundUnderFeet || a_forwardBlocked || !std::isfinite(a_capsuleZ)) {
				return out;
			}
			float dropDepth = 0.0f;
			if (a_downHitValid) {
				if (!std::isfinite(a_downHitWorldZ)) {
					return out;
				}
				dropDepth = a_capsuleZ - a_downHitWorldZ;
			} else {
				// Open-air miss over a confirmed floor under feet => drop exceeds cast depth.
				dropDepth = a_cfg.ledgeMaxCastDepthM;
			}
			if (dropDepth < a_cfg.ledgeMinDropM) {
				return out;
			}
			out.detected = true;
			out.dropDepthM = dropDepth;
			// Aim gently over the drop-off edge (not straight between the character's shoes).
			const float eyeH = a_isCrouching ? 1.05f : 1.56f;
			const float clampedDrop = std::clamp(dropDepth, a_cfg.ledgeMinDropM, 4.5f);
			const float targetDz = -(eyeH + clampedDrop * 0.42f);
			const float targetHoriz = std::max(a_cfg.ledgeProbeAheadM * 2.1f, 1.55f);
			const float pitchDeg = std::atan2(targetDz, targetHoriz) * Math::kRadToDeg;
			out.targetPitchDeg = std::clamp(pitchDeg, -40.0f, -24.0f);
			return out;
		}

		void Reset() noexcept
		{
			_simTimeSec = 0.0f;
			_hasPrevCam = false;
			_prevCamYaw = 0.0f;
			_prevCamPitch = 0.0f;
			_smoothedCamYawRate = 0.0f;
			_smoothedCamPitchRate = 0.0f;
			_mouseQuietTimer = 0.0f;
			_lastSnapshotGen = 0u;
			_snapshotAgeSec = 0.0f;
			_activeKind = GazePoiKind::kNone;
			_activeFormId = 0u;
			_activeDwellSec = 0.0f;
			_speakTailSec = 0.0f;
			_ledgeConfirmSec = 0.0f;
			_ledgeCooldownUntilSec = 0.0f;
			_hasLedgeCooldownPos = false;
			_ledgeCooldownPos[0] = 0.0f;
			_ledgeCooldownPos[1] = 0.0f;
			_outYawDeg = 0.0f;
			_outPitchDeg = 0.0f;
			_blendWeight = 0.0f;
			_hasAngleInit = false;
			for (auto& c : _cooldowns) {
				c = {};
			}
		}

		[[nodiscard]] Output Update(
			const Input&           a_in,
			const GazePoiSnapshot& a_snapshot,
			float                  a_dt,
			const Config&          a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			_simTimeSec += dt;

			// Track snapshot freshness so stale main-thread snapshots never linger
			// (generation == 0u is reserved for static/unit-test snapshots without expiry).
			if (a_snapshot.generation == 0u) {
				_snapshotAgeSec = 0.0f;
			} else if (a_snapshot.generation != _lastSnapshotGen) {
				_lastSnapshotGen = a_snapshot.generation;
				_snapshotAgeSec = 0.0f;
			} else {
				_snapshotAgeSec += dt;
			}

			// Detect active mouse look (player camera intent always takes immediate priority).
			// Lightly EMA-filter angular rates (~28 ms) so single-frame high-FPS camera spring
			// micro-jitter never falsely latches _mouseQuietTimer, while fast flicks (>2 deg/frame)
			// or sustained mouse pans cancel POI gaze immediately.
			bool mousePanningNow = false;
			if (_hasPrevCam && dt > 1e-4f && std::isfinite(a_in.camWorldYaw) && std::isfinite(a_in.camPitchRad)) {
				const float dYaw = std::abs(Math::WrapPi(a_in.camWorldYaw - _prevCamYaw));
				const float dPitch = std::abs(a_in.camPitchRad - _prevCamPitch);
				const float rawYawRate = std::min(dYaw / dt, 15.0f);
				const float rawPitchRate = std::min(dPitch / dt, 15.0f);
				const float rateAlpha = Math::ExpAlpha(dt, 0.028f);
				_smoothedCamYawRate += (rawYawRate - _smoothedCamYawRate) * rateAlpha;
				_smoothedCamPitchRate += (rawPitchRate - _smoothedCamPitchRate) * rateAlpha;
				constexpr float kInstantFlickRad = 0.035f;  // ~2.0 deg single-frame flick
				if (_smoothedCamYawRate > a_cfg.mousePanYawRateRadS ||
				    _smoothedCamPitchRate > a_cfg.mousePanPitchRateRadS ||
				    dYaw > kInstantFlickRad || dPitch > kInstantFlickRad) {
					mousePanningNow = true;
					_mouseQuietTimer = a_cfg.mousePanCooldownSec;
				}
			}
			if (std::isfinite(a_in.camWorldYaw) && std::isfinite(a_in.camPitchRad)) {
				_prevCamYaw = a_in.camWorldYaw;
				_prevCamPitch = a_in.camPitchRad;
				_hasPrevCam = true;
			}
			if (!mousePanningNow && _mouseQuietTimer > 0.0f) {
				_mouseQuietTimer = std::max(0.0f, _mouseQuietTimer - dt);
			}

			// Clear ledge-spot cooldown once the player walks away to a different vantage point.
			if (_hasLedgeCooldownPos && _simTimeSec < _ledgeCooldownUntilSec) {
				const float dx = a_in.capsuleWorld[0] - _ledgeCooldownPos[0];
				const float dy = a_in.capsuleWorld[1] - _ledgeCooldownPos[1];
				if (dx * dx + dy * dy >= a_cfg.ledgeResetMoveDistM * a_cfg.ledgeResetMoveDistM) {
					_ledgeCooldownUntilSec = 0.0f;
					_hasLedgeCooldownPos = false;
				}
			}

			// Hard suppression gates.
			const float camErrDeg = std::isfinite(a_in.camWorldYaw)
				? (Math::WrapPi(a_in.camWorldYaw - a_in.visualWorldHeading) * Math::kRadToDeg)
				: 0.0f;
			const bool frontOrbitBlocked = std::abs(camErrDeg) > a_cfg.maxCamFrontOrbitDeg;
			const bool activeTurnBlocked = a_in.hasMoveInput &&
			                               std::abs(Math::WrapPi(a_in.desiredWorldYaw - a_in.visualWorldHeading)) > a_cfg.activeTurnYieldRad;
			const bool hardSuppressed = !a_in.enabled ||
			                            a_in.yieldHeadNeck ||
			                            a_in.weaponDrawnOrLowered ||
			                            a_in.isAirborne ||
			                            a_in.speedXY > a_cfg.maxActiveSpeedMps ||
			                            frontOrbitBlocked ||
			                            activeTurnBlocked ||
			                            _mouseQuietTimer > 0.0f;

			if (hardSuppressed) {
				if (_activeKind == GazePoiKind::kCompanion && _activeFormId != 0u && _activeDwellSec >= 0.45f) {
					SetCooldown(_activeFormId, _simTimeSec + a_cfg.companionCooldownSec * 0.5f, false);
				}
				_activeKind = GazePoiKind::kNone;
				_activeFormId = 0u;
				_activeDwellSec = 0.0f;
				_speakTailSec = 0.0f;
				_ledgeConfirmSec = 0.0f;

				const bool fastCancel = !a_in.enabled || a_in.yieldHeadNeck || a_in.weaponDrawnOrLowered ||
				                        mousePanningNow || frontOrbitBlocked || a_in.speedXY > a_cfg.maxActiveSpeedMps;
				const float hl = fastCancel ? a_cfg.fastCancelHalfLifeSec : a_cfg.blendOutHalfLifeSec;
				_blendWeight += (0.0f - _blendWeight) * Math::ExpAlpha(dt, hl);
				if (_blendWeight < 1e-3f) {
					_blendWeight = 0.0f;
					_hasAngleInit = false;
				}
				return Output{ _blendWeight > 1e-3f, GazePoiKind::kNone, 0u, _outYawDeg, _outPitchDeg, _blendWeight };
			}

			// Evaluate eligible NPC / companion candidates from a fresh snapshot.
			const float eyeX = a_in.capsuleWorld[0];
			const float eyeY = a_in.capsuleWorld[1];
			const float eyeZ = a_in.capsuleWorld[2] + (a_in.isCrouching ? 1.05f : 1.56f);

			const bool snapshotFresh = (a_snapshot.count > 0u) && (_snapshotAgeSec <= a_cfg.snapshotStaleSec);
			const std::size_t candCount = snapshotFresh
				? std::min<std::size_t>(a_snapshot.count, GazePoiSnapshot::kMaxCandidates)
				: 0u;

			int   bestIdx = -1;
			float bestScore = -1e9f;
			float bestYawDeg = 0.0f;
			float bestPitchDeg = 0.0f;
			bool  bestIsSpeaking = false;

			// Also check if our currently tracked speaking NPC is still in cone for a brief post-speech tail.
			int   tailIdx = -1;
			float tailYawDeg = 0.0f;
			float tailPitchDeg = 0.0f;

			for (std::size_t i = 0u; i < candCount; ++i) {
				const auto& c = a_snapshot.candidates[i];
				if (!c.valid || c.formId == 0u) continue;
				if (!std::isfinite(c.headWorld[0]) || !std::isfinite(c.headWorld[1]) || !std::isfinite(c.headWorld[2])) {
					continue;
				}

				const bool isCurrent = (_activeFormId != 0u && c.formId == _activeFormId);
				const float dx = c.headWorld[0] - eyeX;
				const float dy = c.headWorld[1] - eyeY;
				const float dz = c.headWorld[2] - eyeZ;
				const float distXY = std::hypot(dx, dy);
				const float dist3D = std::sqrt(dx * dx + dy * dy + dz * dz);
				if (dist3D < a_cfg.minNpcDistM) continue;

				const float yawDeg = Math::WrapPi(std::atan2(dx, dy) - a_in.visualWorldHeading) * Math::kRadToDeg;
				const float pitchDeg = std::atan2(dz, std::max(distXY, 0.35f)) * Math::kRadToDeg;
				const float coneLimit = isCurrent ? a_cfg.holdNpcYawDeg : a_cfg.maxNpcYawDeg;
				if (std::abs(yawDeg) > coneLimit || std::abs(pitchDeg) > a_cfg.maxNpcPitchDeg) {
					continue;
				}

				if (isCurrent && _activeKind == GazePoiKind::kSpeakingNpc && !c.isSpeaking &&
				    dist3D <= a_cfg.maxSpeakingDistM + 0.5f) {
					tailIdx = static_cast<int>(i);
					tailYawDeg = yawDeg;
					tailPitchDeg = pitchDeg;
				}

				if (!c.isSpeaking && !c.isCompanion) {
					continue;
				}

				const float maxDist = c.isSpeaking ? a_cfg.maxSpeakingDistM : a_cfg.maxCompanionDistM;
				const float effMaxDist = isCurrent ? (maxDist + 0.45f) : maxDist;
				if (dist3D > effMaxDist) continue;

				if (!isCurrent && IsOnCooldown(c.formId, c.isSpeaking)) {
					continue;
				}

				float score = c.isSpeaking ? 100.0f : 35.0f;
				if (c.isSpeaking && c.isCompanion) {
					score += 12.0f;
				}
				score -= 6.0f * dist3D;
				score -= 0.18f * std::abs(yawDeg);
				if (isCurrent) {
					score += 18.0f;  // hysteresis prevents crowd ping-pong
				}

				if (score > bestScore) {
					bestScore = score;
					bestIdx = static_cast<int>(i);
					bestYawDeg = yawDeg;
					bestPitchDeg = pitchDeg;
					bestIsSpeaking = c.isSpeaking;
				}
			}

			bool        hasGoal = false;
			GazePoiKind goalKind = GazePoiKind::kNone;
			std::uint32_t goalFormId = 0u;
			float       goalYawDeg = 0.0f;
			float       goalPitchDeg = 0.0f;
			float       goalWeight = 0.0f;

			// Handle speaking-NPC brief post-line tail if no other speaker is overriding.
			if (tailIdx >= 0 && (bestIdx < 0 || !bestIsSpeaking)) {
				_speakTailSec += dt;
				if (_speakTailSec <= a_cfg.speakingTailSec && _activeDwellSec + dt <= a_cfg.maxSpeakingDwellSec) {
					_activeDwellSec += dt;
					hasGoal = true;
					goalKind = GazePoiKind::kSpeakingNpc;
					goalFormId = _activeFormId;
					goalYawDeg = tailYawDeg;
					goalPitchDeg = tailPitchDeg;
					goalWeight = a_cfg.speakingBlendWeight;
				} else {
					// Natural end of a spoken line: suppress silent-companion stare immediately afterward,
					// while still allowing a follow-up spoken line to re-acquire gaze immediately.
					const std::uint32_t finishedFormId = _activeFormId;
					SetCooldown(finishedFormId, _simTimeSec + a_cfg.companionCooldownSec * 0.5f, false);
					if (bestIdx >= 0 && a_snapshot.candidates[static_cast<std::size_t>(bestIdx)].formId == finishedFormId) {
						bestIdx = -1;
					}
					_activeKind = GazePoiKind::kNone;
					_activeFormId = 0u;
					_activeDwellSec = 0.0f;
					_speakTailSec = 0.0f;
				}
			}

			if (!hasGoal && bestIdx >= 0) {
				const auto& best = a_snapshot.candidates[static_cast<std::size_t>(bestIdx)];
				const GazePoiKind nextKind = best.isSpeaking ? GazePoiKind::kSpeakingNpc : GazePoiKind::kCompanion;
				const bool sameTarget = (best.formId == _activeFormId &&
				                         (_activeKind == nextKind ||
				                          (_activeKind == GazePoiKind::kCompanion && nextKind == GazePoiKind::kSpeakingNpc)));
				if (!sameTarget && IsOnCooldown(best.formId, best.isSpeaking)) {
					bestIdx = -1;
				}
			}

			if (!hasGoal && bestIdx >= 0) {
				const auto& best = a_snapshot.candidates[static_cast<std::size_t>(bestIdx)];
				const GazePoiKind nextKind = best.isSpeaking ? GazePoiKind::kSpeakingNpc : GazePoiKind::kCompanion;
				const bool sameTarget = (best.formId == _activeFormId &&
				                         (_activeKind == nextKind ||
				                          (_activeKind == GazePoiKind::kCompanion && nextKind == GazePoiKind::kSpeakingNpc)));
				if (!sameTarget) {
					// If we were watching a previous companion for a meaningful glance, give them a brief cooldown.
					if (_activeKind == GazePoiKind::kCompanion && _activeFormId != 0u && _activeDwellSec >= 0.45f) {
						SetCooldown(_activeFormId, _simTimeSec + a_cfg.companionCooldownSec * 0.5f, false);
					}
					_activeKind = nextKind;
					_activeFormId = best.formId;
					_activeDwellSec = 0.0f;
					_speakTailSec = 0.0f;
				} else {
					_activeKind = nextKind;  // upgrade companion -> speaking cleanly
					_speakTailSec = 0.0f;
				}

				_activeDwellSec += dt;
				const float maxDwell = (nextKind == GazePoiKind::kSpeakingNpc)
					? a_cfg.maxSpeakingDwellSec
					: a_cfg.maxCompanionDwellSec;
				if (_activeDwellSec > maxDwell) {
					const float cd = (nextKind == GazePoiKind::kSpeakingNpc)
						? a_cfg.speakingCooldownSec
						: a_cfg.companionCooldownSec;
					SetCooldown(best.formId, _simTimeSec + cd, nextKind == GazePoiKind::kSpeakingNpc);
					_activeKind = GazePoiKind::kNone;
					_activeFormId = 0u;
					_activeDwellSec = 0.0f;
				} else {
					hasGoal = true;
					goalKind = nextKind;
					goalFormId = best.formId;
					goalYawDeg = bestYawDeg;
					goalPitchDeg = bestPitchDeg;
					goalWeight = (nextKind == GazePoiKind::kSpeakingNpc)
						? a_cfg.speakingBlendWeight
						: a_cfg.companionBlendWeight;
				}
			}

			// Fallback: grounded standstill ledge / balcony drop-off peek when no NPC POI is active.
			if (!hasGoal) {
				if (_activeKind == GazePoiKind::kSpeakingNpc || _activeKind == GazePoiKind::kCompanion) {
					if (_activeFormId != 0u && _activeDwellSec >= 0.45f) {
						const bool wasSpeak = (_activeKind == GazePoiKind::kSpeakingNpc);
						SetCooldown(_activeFormId,
							_simTimeSec + (wasSpeak ? a_cfg.speakingCooldownSec * 0.6f : a_cfg.companionCooldownSec * 0.5f),
							wasSpeak);
					}
					_activeKind = GazePoiKind::kNone;
					_activeFormId = 0u;
					_activeDwellSec = 0.0f;
					_speakTailSec = 0.0f;
				}

				const bool ledgeEligible = a_in.grounded &&
				                           a_in.speedXY < a_cfg.ledgeMaxSpeedMps &&
				                           a_in.ledge.detected &&
				                           (_simTimeSec >= _ledgeCooldownUntilSec);
				if (ledgeEligible) {
					if (_activeKind == GazePoiKind::kLedgePeek) {
						_activeDwellSec += dt;
						if (_activeDwellSec > a_cfg.maxLedgeDwellSec) {
							_ledgeCooldownUntilSec = _simTimeSec + a_cfg.ledgeCooldownSec;
							_ledgeCooldownPos[0] = a_in.capsuleWorld[0];
							_ledgeCooldownPos[1] = a_in.capsuleWorld[1];
							_hasLedgeCooldownPos = true;
							_activeKind = GazePoiKind::kNone;
							_activeDwellSec = 0.0f;
							_ledgeConfirmSec = 0.0f;
						} else {
							hasGoal = true;
							goalKind = GazePoiKind::kLedgePeek;
							goalYawDeg = std::clamp(camErrDeg * 0.22f, -18.0f, 18.0f);
							goalPitchDeg = a_in.ledge.targetPitchDeg;
							goalWeight = a_cfg.ledgeBlendWeight;
						}
					} else {
						_ledgeConfirmSec += dt;
						if (_ledgeConfirmSec >= a_cfg.ledgeConfirmSec) {
							_activeKind = GazePoiKind::kLedgePeek;
							_activeFormId = 0u;
							_activeDwellSec = 0.0f;
							hasGoal = true;
							goalKind = GazePoiKind::kLedgePeek;
							goalYawDeg = std::clamp(camErrDeg * 0.22f, -18.0f, 18.0f);
							goalPitchDeg = a_in.ledge.targetPitchDeg;
							goalWeight = a_cfg.ledgeBlendWeight;
						}
					}
				} else {
					_ledgeConfirmSec = 0.0f;
					if (_activeKind == GazePoiKind::kLedgePeek) {
						_activeKind = GazePoiKind::kNone;
						_activeDwellSec = 0.0f;
					}
				}
			} else {
				_ledgeConfirmSec = 0.0f;
			}

			// Smooth output angles (6 Hz NPC snapshots -> silky 120 FPS) and blend envelope.
			if (hasGoal) {
				const float clampedYaw = std::clamp(goalYawDeg, -a_cfg.maxOutYawDeg, a_cfg.maxOutYawDeg);
				const float clampedPitch = std::clamp(goalPitchDeg, -a_cfg.maxOutPitchDownDeg, a_cfg.maxOutPitchUpDeg);
				if (!_hasAngleInit || _blendWeight < 0.02f) {
					_outYawDeg = clampedYaw;
					_outPitchDeg = clampedPitch;
					_hasAngleInit = true;
				} else {
					const float angAlpha = Math::ExpAlpha(dt, a_cfg.angleSmoothHalfLifeSec);
					_outYawDeg += (clampedYaw - _outYawDeg) * angAlpha;
					_outPitchDeg += (clampedPitch - _outPitchDeg) * angAlpha;
				}
				_blendWeight += (goalWeight - _blendWeight) * Math::ExpAlpha(dt, a_cfg.blendInHalfLifeSec);
			} else {
				_blendWeight += (0.0f - _blendWeight) * Math::ExpAlpha(dt, a_cfg.blendOutHalfLifeSec);
				if (_blendWeight < 1e-3f) {
					_blendWeight = 0.0f;
					_hasAngleInit = false;
				}
			}

			return Output{
				_blendWeight > 1e-3f,
				hasGoal ? goalKind : GazePoiKind::kNone,
				hasGoal ? goalFormId : 0u,
				_outYawDeg,
				_outPitchDeg,
				_blendWeight
			};
		}

		[[nodiscard]] GazePoiKind ActiveKind() const noexcept { return _activeKind; }
		[[nodiscard]] float       BlendWeight() const noexcept { return _blendWeight; }

	private:
		struct CooldownEntry
		{
			std::uint32_t formId = 0u;
			float         untilSec = 0.0f;
			bool          wasSpeaking = false;
		};

		[[nodiscard]] bool IsOnCooldown(std::uint32_t a_formId, bool a_isSpeakingNow) const noexcept
		{
			for (const auto& e : _cooldowns) {
				if (e.formId == a_formId && _simTimeSec < e.untilSec) {
					// If a quiet companion we previously glanced at starts talking, interrupt the companion cooldown!
					if (a_isSpeakingNow && !e.wasSpeaking) {
						return false;
					}
					return true;
				}
			}
			return false;
		}

		void SetCooldown(std::uint32_t a_formId, float a_untilSec, bool a_wasSpeaking) noexcept
		{
			if (a_formId == 0u) return;
			std::size_t oldestIdx = 0u;
			float oldestUntil = 1e30f;
			for (std::size_t i = 0u; i < _cooldowns.size(); ++i) {
				if (_cooldowns[i].formId == a_formId) {
					_cooldowns[i].untilSec = std::max(_cooldowns[i].untilSec, a_untilSec);
					_cooldowns[i].wasSpeaking = a_wasSpeaking;
					return;
				}
				if (_cooldowns[i].formId == 0u || _cooldowns[i].untilSec < oldestUntil) {
					oldestUntil = (_cooldowns[i].formId == 0u) ? -1.0f : _cooldowns[i].untilSec;
					oldestIdx = i;
				}
			}
			_cooldowns[oldestIdx] = CooldownEntry{ a_formId, a_untilSec, a_wasSpeaking };
		}

		static constexpr std::size_t kCooldownSlots = 8u;
		std::array<CooldownEntry, kCooldownSlots> _cooldowns{};

		float         _simTimeSec = 0.0f;
		bool          _hasPrevCam = false;
		float         _prevCamYaw = 0.0f;
		float         _prevCamPitch = 0.0f;
		float         _smoothedCamYawRate = 0.0f;
		float         _smoothedCamPitchRate = 0.0f;
		float         _mouseQuietTimer = 0.0f;
		std::uint32_t _lastSnapshotGen = 0u;
		float         _snapshotAgeSec = 0.0f;

		GazePoiKind   _activeKind = GazePoiKind::kNone;
		std::uint32_t _activeFormId = 0u;
		float         _activeDwellSec = 0.0f;
		float         _speakTailSec = 0.0f;

		float         _ledgeConfirmSec = 0.0f;
		float         _ledgeCooldownUntilSec = 0.0f;
		bool          _hasLedgeCooldownPos = false;
		float         _ledgeCooldownPos[2]{ 0.0f, 0.0f };

		float         _outYawDeg = 0.0f;
		float         _outPitchDeg = 0.0f;
		float         _blendWeight = 0.0f;
		bool          _hasAngleInit = false;
	};
}
