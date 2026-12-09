#pragma once

// Engine-free Contextual World NPC Gaze controller for OSF Locomotion.
// Feeds high-signal, low-noise NPC exploration gaze cues into AdditiveLeanAndLookController
// (which drives UE 5.8 .mmao AdditiveAimOffsetLibrary with cascaded Head->Chest lead-lag):
//   1. Nearby speaking NPCs (highest priority, idle & walking up to 2.15 m/s, front +-80 deg).
//   2. Nearby companions (warm ~3.0 s glance with natural 10 s cooldown, immediately
//      interrupted if they start speaking).
//   3. Close face-to-face friendly NPCs ONLY when standing still or creeping slowly
//      (<= 0.45 m/s, <= 3.2 m, +-62 deg) with a brief ~2.2 s acknowledgment glance and
//      long 16 s cooldown so walking through crowds never causes ping-pong.
// Always yields cleanly to deliberate mouse look-around, jogging/sprinting, sharp turns,
// hand scanner, drawn/lowered weapons, airborne states, or external head/neck leases,
// while staying active when orbiting the camera to inspect your character's face.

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

	enum class GazePoiKind : std::uint8_t
	{
		kNone = 0u,
		kSpeakingNpc = 1u,
		kCompanion = 2u,
		kNearbyNpc = 3u,
	};

	class ContextualGazeController
	{
	public:
		struct Config
		{
			// Exploration speed & camera suppression thresholds:
			float maxActiveSpeedMps = 2.15f;      // idle + full walking (incl. mild SpeedMult); jog/sprint suppresses
			float nearbyNpcMaxSpeedMps = 0.45f;   // silent non-companion NPCs only when standing/creeping face-to-face
			float mousePanYawRateRadS = 0.75f;    // ~43 deg/s deliberate mouse pan yields to player intent
			float mousePanPitchRateRadS = 0.55f;  // ~32 deg/s vertical mouse pan yields to player intent
			float mousePanCooldownSec = 0.40f;    // crisp quiet window before POI resumes after mouse stops
			float activeTurnYieldRad = 0.70f;     // ~40 deg desired turn error yields to turn look-ahead
			float snapshotStaleSec = 0.65f;       // drop NPC candidates if main-thread probe hasn't ticked

			// NPC / companion geometry & salience bounds:
			float minNpcDistM = 0.60f;
			float maxSpeakingDistM = 6.50f;
			float maxCompanionDistM = 4.80f;
			float maxNearbyNpcDistM = 3.20f;
			float maxNpcYawDeg = 82.0f;           // acquisition front cone (+-82 deg) for speakers & companions
			float holdNpcYawDeg = 90.0f;          // release hysteresis cone (+-90 deg)
			float maxNearbyNpcYawDeg = 62.0f;     // tighter face-to-face cone for silent non-companion NPCs
			float maxNpcPitchDeg = 44.0f;         // reject actors directly above/below on other floors
			float maxOutYawDeg = 72.0f;           // comfortable anatomical POI yaw ceiling
			float maxOutPitchUpDeg = 34.0f;
			float maxOutPitchDownDeg = 38.0f;

			// Dwell timers & cooldowns (prevents creepy staring and crowd ping-pong):
			float maxSpeakingDwellSec = 6.00f;    // look naturally during dialogue/barks, then glance away briefly
			float speakingTailSec = 0.65f;        // hold briefly after NPC finishes a line
			float speakingCooldownSec = 4.50f;    // cooldown before re-acquiring same speaker after max dwell
			float maxCompanionDwellSec = 3.00f;   // warm ~3.0 s glance at quiet nearby companion
			float companionCooldownSec = 10.00f;  // natural cooldown before glancing at same quiet companion again
			float maxNearbyNpcDwellSec = 2.20f;   // brief ~2.2 s face-to-face acknowledgment glance
			float nearbyNpcCooldownSec = 16.00f;  // long cooldown so standing near a vendor never feels stalkerish

			// Output smoothing & peak blend weights:
			float speakingBlendWeight = 0.94f;
			float companionBlendWeight = 0.80f;
			float nearbyNpcBlendWeight = 0.74f;
			float blendInHalfLifeSec = 0.12f;
			float blendOutHalfLifeSec = 0.12f;
			float fastCancelHalfLifeSec = 0.065f;
			float angleSmoothHalfLifeSec = 0.050f;
		};

		struct Input
		{
			bool  enabled = true;
			bool  yieldHeadNeck = false;
			bool  weaponDrawnOrLowered = false;
			bool  isAirborne = false;
			bool  grounded = true;
			bool  isCrouching = false;
			bool  hasMoveInput = false;
			float capsuleWorld[3]{ 0.0f, 0.0f, 0.0f };
			float visualWorldHeading = 0.0f;
			float camWorldYaw = 0.0f;
			float camPitchRad = 0.0f;
			float desiredWorldYaw = 0.0f;
			float speedXY = 0.0f;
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

			// Detect deliberate mouse look (player camera intent takes immediate priority).
			// Lightly EMA-filter angular rates (~28 ms) so single-frame high-FPS camera spring
			// micro-jitter never falsely latches _mouseQuietTimer, while fast flicks (>2.5 deg/frame)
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
				constexpr float kInstantFlickRad = 0.045f;  // ~2.6 deg single-frame flick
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

			// Hard suppression gates (note: camera front-orbit does NOT suppress NPC gaze because
			// all NPC candidates are strictly within the character's front hemisphere, so orbiting
			// around to view your character's face naturally shows them looking at the NPC!).
			const bool activeTurnBlocked = a_in.hasMoveInput &&
			                               std::abs(Math::WrapPi(a_in.desiredWorldYaw - a_in.visualWorldHeading)) > a_cfg.activeTurnYieldRad;
			const bool hardSuppressed = !a_in.enabled ||
			                            a_in.yieldHeadNeck ||
			                            a_in.weaponDrawnOrLowered ||
			                            a_in.isAirborne ||
			                            a_in.speedXY > a_cfg.maxActiveSpeedMps ||
			                            activeTurnBlocked ||
			                            _mouseQuietTimer > 0.0f;

			if (hardSuppressed) {
				// Only apply cooldown if a quiet gaze already completed a substantial dwell (>= 1.6 s),
				// NOT when the player merely nudges the mouse while walking up to an NPC/companion!
				if (_activeFormId != 0u && _activeDwellSec >= 1.60f &&
				    (_activeKind == GazePoiKind::kCompanion || _activeKind == GazePoiKind::kNearbyNpc)) {
					const float cd = (_activeKind == GazePoiKind::kCompanion)
						? (a_cfg.companionCooldownSec * 0.6f)
						: (a_cfg.nearbyNpcCooldownSec * 0.6f);
					SetCooldown(_activeFormId, _simTimeSec + cd, false);
				}
				_activeKind = GazePoiKind::kNone;
				_activeFormId = 0u;
				_activeDwellSec = 0.0f;
				_speakTailSec = 0.0f;

				const bool fastCancel = !a_in.enabled || a_in.yieldHeadNeck || a_in.weaponDrawnOrLowered ||
				                        mousePanningNow || a_in.speedXY > a_cfg.maxActiveSpeedMps;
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
			const bool allowSilentNearbyNpc = a_in.grounded && (a_in.speedXY <= a_cfg.nearbyNpcMaxSpeedMps);

			int         bestIdx = -1;
			GazePoiKind bestKind = GazePoiKind::kNone;
			float       bestScore = -1e9f;
			float       bestYawDeg = 0.0f;
			float       bestPitchDeg = 0.0f;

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
				if (std::abs(pitchDeg) > a_cfg.maxNpcPitchDeg) {
					continue;
				}

				const float holdCone = isCurrent ? a_cfg.holdNpcYawDeg : a_cfg.maxNpcYawDeg;
				if (isCurrent && _activeKind == GazePoiKind::kSpeakingNpc && !c.isSpeaking &&
				    std::abs(yawDeg) <= holdCone && dist3D <= a_cfg.maxSpeakingDistM + 0.5f) {
					tailIdx = static_cast<int>(i);
					tailYawDeg = yawDeg;
					tailPitchDeg = pitchDeg;
				}

				GazePoiKind candKind = GazePoiKind::kNone;
				float maxDist = 0.0f;
				float coneLimit = holdCone;
				if (c.isSpeaking) {
					candKind = GazePoiKind::kSpeakingNpc;
					maxDist = a_cfg.maxSpeakingDistM;
				} else if (c.isCompanion) {
					candKind = GazePoiKind::kCompanion;
					maxDist = a_cfg.maxCompanionDistM;
				} else if (allowSilentNearbyNpc) {
					candKind = GazePoiKind::kNearbyNpc;
					maxDist = a_cfg.maxNearbyNpcDistM;
					coneLimit = isCurrent ? (a_cfg.maxNearbyNpcYawDeg + 8.0f) : a_cfg.maxNearbyNpcYawDeg;
				} else {
					continue;
				}

				if (std::abs(yawDeg) > coneLimit) {
					continue;
				}
				const float effMaxDist = isCurrent ? (maxDist + 0.45f) : maxDist;
				if (dist3D > effMaxDist) continue;

				if (!isCurrent && IsOnCooldown(c.formId, c.isSpeaking)) {
					continue;
				}

				float score = (candKind == GazePoiKind::kSpeakingNpc)
					? 100.0f
					: ((candKind == GazePoiKind::kCompanion) ? 40.0f : 15.0f);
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
					bestKind = candKind;
					bestYawDeg = yawDeg;
					bestPitchDeg = pitchDeg;
				}
			}

			bool          hasGoal = false;
			GazePoiKind   goalKind = GazePoiKind::kNone;
			std::uint32_t goalFormId = 0u;
			float         goalYawDeg = 0.0f;
			float         goalPitchDeg = 0.0f;
			float         goalWeight = 0.0f;

			// Handle speaking-NPC brief post-line tail if no other speaker is overriding.
			if (tailIdx >= 0 && (bestIdx < 0 || bestKind != GazePoiKind::kSpeakingNpc)) {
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
					// Natural end of a spoken line: suppress immediate silent stare afterward,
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
				const bool sameTarget = (best.formId == _activeFormId &&
				                         (_activeKind == bestKind ||
				                          bestKind == GazePoiKind::kSpeakingNpc));
				if (!sameTarget && IsOnCooldown(best.formId, best.isSpeaking)) {
					bestIdx = -1;
				}
			}

			if (!hasGoal && bestIdx >= 0) {
				const auto& best = a_snapshot.candidates[static_cast<std::size_t>(bestIdx)];
				const bool sameTarget = (best.formId == _activeFormId &&
				                         (_activeKind == bestKind ||
				                          bestKind == GazePoiKind::kSpeakingNpc));
				if (!sameTarget) {
					if (_activeFormId != 0u && _activeDwellSec >= 1.0f &&
					    (_activeKind == GazePoiKind::kCompanion || _activeKind == GazePoiKind::kNearbyNpc)) {
						const float cd = (_activeKind == GazePoiKind::kCompanion)
							? (a_cfg.companionCooldownSec * 0.5f)
							: (a_cfg.nearbyNpcCooldownSec * 0.5f);
						SetCooldown(_activeFormId, _simTimeSec + cd, false);
					}
					_activeKind = bestKind;
					_activeFormId = best.formId;
					_activeDwellSec = 0.0f;
					_speakTailSec = 0.0f;
				} else {
					_activeKind = bestKind;  // upgrade companion/nearby -> speaking cleanly
					_speakTailSec = 0.0f;
				}

				_activeDwellSec += dt;
				const float maxDwell = (bestKind == GazePoiKind::kSpeakingNpc)
					? a_cfg.maxSpeakingDwellSec
					: ((bestKind == GazePoiKind::kCompanion) ? a_cfg.maxCompanionDwellSec : a_cfg.maxNearbyNpcDwellSec);
				if (_activeDwellSec > maxDwell) {
					const float cd = (bestKind == GazePoiKind::kSpeakingNpc)
						? a_cfg.speakingCooldownSec
						: ((bestKind == GazePoiKind::kCompanion) ? a_cfg.companionCooldownSec : a_cfg.nearbyNpcCooldownSec);
					SetCooldown(best.formId, _simTimeSec + cd, bestKind == GazePoiKind::kSpeakingNpc);
					_activeKind = GazePoiKind::kNone;
					_activeFormId = 0u;
					_activeDwellSec = 0.0f;
				} else {
					hasGoal = true;
					goalKind = bestKind;
					goalFormId = best.formId;
					goalYawDeg = bestYawDeg;
					goalPitchDeg = bestPitchDeg;
					goalWeight = (bestKind == GazePoiKind::kSpeakingNpc)
						? a_cfg.speakingBlendWeight
						: ((bestKind == GazePoiKind::kCompanion) ? a_cfg.companionBlendWeight : a_cfg.nearbyNpcBlendWeight);
				}
			}

			if (!hasGoal && _activeKind != GazePoiKind::kNone) {
				if (_activeFormId != 0u && _activeDwellSec >= 1.0f) {
					const bool wasSpeak = (_activeKind == GazePoiKind::kSpeakingNpc);
					const float cd = wasSpeak
						? (a_cfg.speakingCooldownSec * 0.6f)
						: ((_activeKind == GazePoiKind::kCompanion) ? (a_cfg.companionCooldownSec * 0.5f) : (a_cfg.nearbyNpcCooldownSec * 0.5f));
					SetCooldown(_activeFormId, _simTimeSec + cd, wasSpeak);
				}
				_activeKind = GazePoiKind::kNone;
				_activeFormId = 0u;
				_activeDwellSec = 0.0f;
				_speakTailSec = 0.0f;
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
					// If an NPC/companion we previously glanced at starts talking, interrupt the silent cooldown!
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

		float         _outYawDeg = 0.0f;
		float         _outPitchDeg = 0.0f;
		float         _blendWeight = 0.0f;
		bool          _hasAngleInit = false;
	};
}
