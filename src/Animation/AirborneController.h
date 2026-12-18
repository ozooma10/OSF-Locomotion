#pragma once

// Choose jump, ledge, fall and landing clips using gravity and ground contact.
//
// Designed to pair with Starfield's native 1.16.244.0 animation graph variables:
//   - iSyncJumpState   (0=JumpLand, 1=JumpStart, 2=JumpFall, 3=JumpBoost)
//   - fGravityScale    (Actor::GetGravityScale() in Earth G's; <= 0.0 = Zero-G)
//   - bInJumpState, bIsTouchingGround, bIsInAir, bIsLanding
//   - bIsMantling, iSyncGravity, iState, iLadderClimbState, bIsInCover
//
// Starfield controls boost, mantling, zero-G, swimming, ladders, cover and slides.

#include "Matching/MotionDatabase.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	enum class AirbornePhase : std::uint8_t
	{
		kGrounded = 0,
		kJumpStart,
		kStepOff,
		kFallLoop,
		kPreLand,
		kLanding,
	};

	enum class AirborneYieldReason : std::uint8_t
	{
		kNone = 0,
		kBoostPack,
		kModdedJetpack,
		kMantling,
		kZeroG,
		kSwimming,
		kLadder,
		kCover,
		kSlide,
		kGravDash,
		kExternalGlide,
		kExternalLease,
		kUnconfiguredAirborne,
	};

	// Capsule travel stays in world space until each transition. A 360-degree
	// turn can change the visible forward axis between takeoff and touchdown.
	struct JumpTravel
	{
		bool enabled = false;
		float visualHeading = 0.0f;
		float velX = 0.0f;
		float velY = 0.0f;
		float cameraYaw = 0.0f;
		float moveX = 0.0f;
		float moveY = 0.0f;
	};

	struct AirborneInput
	{
		double       nowSec = 0.0;
		float        dt = 1.0f / 60.0f;
		float        capsuleZ = 0.0f;
		float        actualSpeedXY = 0.0f;
		float        desiredSpeedXY = 0.0f;
		bool         hasMoveIntent = false;
		bool         walkMode = false;
		bool         sprintHeld = false;
		bool         isSneaking = false;
		bool         jumpPressed = false;
		bool         inReversal = false;
		bool         enteringFromYield = false;
		JumpTravel   travel{};

		// Native Starfield animation graph variables
		bool         inJumpState = false;
		bool         hasSyncJumpState = false;
		std::int32_t syncJumpState = 0;  // 0=JumpLand, 1=JumpStart, 2=JumpFall, 3=JumpBoost
		bool         hasIsTouchingGround = false;
		bool         isTouchingGround = true;
		bool         isInAir = false;
		bool         isLandingGraph = false;
		bool         hasGravityScale = false;
		float        nativeGravityScale = 1.0f;

		// Native special-state yield predicates (must yield to vanilla)
		bool         isMantling = false;
		bool         isZeroG = false;
		bool         isSwimming = false;
		bool         isClimbingLadder = false;
		bool         isInCover = false;
		bool         isSliding = false;
		bool         isGravDashing = false;
		bool         isExternalGlide = false;
		bool         externalYieldAirborne = false;

		// TerrainProbe downward distance below capsule origin (meters) & transient floor penetration depth
		bool         hasGroundDistance = false;
		float        groundDistanceM = 0.0f;
		float        groundPenetrationM = 0.0f;

		// Actor-local foot positions (for exact 3D Lfoot vs Rfoot pose match against .mmdb entry frames)
		float        liveLFootY = 0.0f;
		float        liveRFootY = 0.0f;
		bool         hasLiveFeet3D = false;
		float        liveLFootLocal[3]{ 0.0f, 0.0f, 0.12f };
		float        liveRFootLocal[3]{ 0.0f, 0.0f, 0.12f };
	};

	struct AirborneStepResult
	{
		AirbornePhase       phase = AirbornePhase::kGrounded;
		AirborneYieldReason yieldReason = AirborneYieldReason::kNone;
		bool                shouldYieldToVanilla = false;
		bool                ownsPose = false;           // true while driving JumpStart/StepOff/FallLoop/PreLand/Landing
		bool                isAirbornePose = false;     // true in JumpStart/StepOff/FallLoop/PreLand (FootLockIK & SmoothMover OFF)
		bool                isLandingPose = false;      // true in Landing recovery (FootLockIK & SmoothMover ON)
		bool                switchedClip = false;
		bool                justFinishedLanding = false;
		bool                justTouchedDown = false;
		bool                isHeavyLanding = false;
		std::int32_t        clipIndex = -1;
		float               entryTimeSec = 0.0f;
		float               blendDurationSec = 0.12f;
		float               playRate = 1.0f;
		float               effectiveGravityG = 1.0f;
		float               verticalVelMps = 0.0f;
		float               peakImpactSpeedMps = 0.0f;
		float               fallDropM = 0.0f;
		float               landingElapsedSec = 0.0f;
	};

	class AirborneController
	{
	public:
		struct Config
		{
			// Sustained fall fallback when graph variables aren't set (matches terrain-safe 140ms / 42cm drop).
			float sustainedFallWindowSec = 0.14f;
			float sustainedFallDropM = 0.42f;
			// Minimum airborne time before allowing non-bIsLanding touchdown (avoids frame-0 takeoff bounce).
			float minAirTimeBeforeLandSec = 0.09f;
			// Modded jetpack (e.g., Mojo) upward surge detector while already airborne.
			float moddedBoostMinAirSec = 0.16f;
			float moddedBoostDeltaVzMps = 2.0f;
			float moddedBoostPostApexVzMps = 2.2f;
			float boostYieldCooldownSec = 0.18f;
			// Pre-landing is off by default. An early landing pose bends the knees in
			// mid-air and can be triggered by a one-frame floor penetration.
			bool  enablePredictivePreLand = false;
			float preLandMaxTtiSec = 0.055f;
			float preLandMaxDistM = 0.36f;
			float preLandMinFallSpeedMps = 2.6f;
			float preLandTimeoutSec = 0.16f;
			std::uint32_t preLandLeadFrames = 0u;
			// Base 1G thresholds for Heavy vs Light landing.
			// Calibrated to Starfield's native 0.91-1.0G jump parabola (~1.92m apex, ~7.8 m/s normal impact):
			// flat jumps always land Light, while drops from roofs/ships/cliffs (>= ~3.6m / 9.8 m/s) land Heavy.
			float baseHeavyImpactSpeedMps = 9.8f;
			float baseHeavyFallDropM = 3.6f;
			// Minimum ground clearance required for non-native sustained-fall fallback (prevents downhill ramp false triggers).
			float rampSafeMinGroundDistM = 0.55f;
			// Allow the pose to rise out of its landing crouch. Input, reversals and
			// another jump can interrupt the hold.
			float lightLandStandHoldSec = 0.52f;
			float lightLandStandMoveExitSec = 0.14f;
			float lightLandMoveHoldSec = 0.40f;
			float heavyLandStandHoldSec = 0.68f;
			float heavyLandStandMoveExitSec = 0.26f;
			float heavyLandMoveHoldSec = 0.54f;
			// Low-drop curb step-off handling (< 45 cm drop & < 3.4 m/s impact under Starfield's ~14 m/s^2 descent):
			// when moving, return straight to grounded locomotion (PelvisDynamics absorbs the small step dip)
			// instead of forcing a 0.40s landing squat; when stationary, play a brief soft settle.
			float lowStepOffMaxDropM = 0.45f;
			float lowStepOffMaxImpactSpeedMps = 3.4f;
			float lowStepOffStandHoldSec = 0.22f;
			float lowStepOffStandMoveExitSec = 0.10f;
		};

		[[nodiscard]] static const char* YieldReasonName(AirborneYieldReason a_reason) noexcept
		{
			switch (a_reason) {
			case AirborneYieldReason::kBoostPack:            return "boostPack";
			case AirborneYieldReason::kModdedJetpack:        return "moddedJetpack";
			case AirborneYieldReason::kMantling:             return "mantling";
			case AirborneYieldReason::kZeroG:                return "zeroG";
			case AirborneYieldReason::kSwimming:             return "swimming";
			case AirborneYieldReason::kLadder:               return "ladder";
			case AirborneYieldReason::kCover:                return "cover";
			case AirborneYieldReason::kSlide:                return "combatSlide";
			case AirborneYieldReason::kGravDash:             return "gravDash";
			case AirborneYieldReason::kExternalGlide:        return "externalGlide";
			case AirborneYieldReason::kExternalLease:        return "externalAirLease";
			case AirborneYieldReason::kUnconfiguredAirborne: return "airborneNoClips";
			default:                                         return "none";
			}
		}

		[[nodiscard]] static const char* PhaseName(AirbornePhase a_phase) noexcept
		{
			switch (a_phase) {
			case AirbornePhase::kGrounded:  return "GROUNDED";
			case AirbornePhase::kJumpStart: return "JUMP_START";
			case AirbornePhase::kStepOff:   return "STEP_OFF";
			case AirbornePhase::kFallLoop:  return "FALL_LOOP";
			case AirbornePhase::kPreLand:   return "PRE_LAND";
			case AirbornePhase::kLanding:   return "LANDING";
			default:                        return "UNKNOWN";
			}
		}

		// Gravity scaling curves (1.0 = Earth 1G, 0.16 = Luna, 2.0 = High-G).
		[[nodiscard]] static float ComputeAirPlayRate(float a_gravityG) noexcept
		{
			const float g = std::clamp(a_gravityG, 0.10f, 3.0f);
			return std::clamp(std::pow(g, 0.30f), 0.58f, 1.28f);
		}

		[[nodiscard]] static float ComputeTakeoffPlayRate(float a_gravityG) noexcept
		{
			const float g = std::clamp(a_gravityG, 0.10f, 3.0f);
			return std::clamp(std::pow(g, 0.22f), 0.72f, 1.22f);
		}

		[[nodiscard]] static float ComputeLandPlayRate(float a_gravityG, bool a_heavy) noexcept
		{
			const float g = std::clamp(a_gravityG, 0.10f, 3.0f);
			const float base = std::clamp(std::pow(g, 0.15f), 0.84f, 1.12f);
			return a_heavy ? std::clamp(base * 0.96f, 0.82f, 1.10f) : base;
		}

		[[nodiscard]] static float ComputeHeavyImpactSpeedThresh(float a_gravityG, const Config& a_cfg = {}) noexcept
		{
			const float g = std::clamp(a_gravityG, 0.10f, 3.0f);
			return std::clamp(a_cfg.baseHeavyImpactSpeedMps / std::pow(g, 0.25f), 7.5f, 12.5f);
		}

		[[nodiscard]] static float ComputeHeavyFallDropThresh(float a_gravityG, const Config& a_cfg = {}) noexcept
		{
			const float g = std::clamp(a_gravityG, 0.10f, 3.0f);
			return std::clamp(a_cfg.baseHeavyFallDropM / std::pow(g, 0.35f), 2.4f, 6.8f);
		}

		void Configure(const Matching::MotionDatabase& a_db) noexcept
		{
			ClearCatalog();
			for (std::size_t i = 0; i < a_db.clips.size(); ++i) {
				const auto& c = a_db.clips[i];
				if (!c.isJump) {
					continue;
				}
				const auto idx = static_cast<std::int32_t>(i);
				const std::size_t g = std::min<std::size_t>(c.jumpTargetGait, 3u);
				const std::size_t f = (c.jumpFootSide > 0) ? 1u : 0u;

				// Directional launches have no gait token. Keep them out of
				// the forward stand pair and the nearest-gait fill below.
				const auto dir = ClipDirection(c.name);
				if (dir != Direction::kForward) {
					auto& slots = _directional[static_cast<std::size_t>(dir)];
					if (c.jumpKind == Matching::JumpClipKind::kStart) {
						slots.start[f] = idx;
					} else if (c.jumpKind == Matching::JumpClipKind::kLandLight) {
						slots.light[g][f] = idx;
					} else if (c.jumpKind == Matching::JumpClipKind::kLandHeavy) {
						slots.heavy[g][f] = idx;
					} else {
						continue;
					}
					++_jumpClipCount;
					_hasDirections = true;
					continue;
				}

				switch (c.jumpKind) {
				case Matching::JumpClipKind::kStart:
					_startClips[g][f] = idx;
					++_jumpClipCount;
					break;
				case Matching::JumpClipKind::kStepOff:
					_stepOffClips[g][f] = idx;
					++_jumpClipCount;
					break;
				case Matching::JumpClipKind::kFallLoop:
					_fallLoopClip = idx;
					++_jumpClipCount;
					break;
				case Matching::JumpClipKind::kLandLight:
					_landLightClips[g][f] = idx;
					++_jumpClipCount;
					break;
				case Matching::JumpClipKind::kLandHeavy:
					_landHeavyClips[g][f] = idx;
					++_jumpClipCount;
					break;
				default:
					break;
				}
			}

			// Fill missing gait/foot fallbacks so lookup is always O(1) and safe.
			auto fillTable = [](std::array<std::array<std::int32_t, 2>, 4>& tbl) noexcept {
				for (std::size_t g = 0; g < 4; ++g) {
					if (tbl[g][0] < 0) tbl[g][0] = tbl[g][1];
					if (tbl[g][1] < 0) tbl[g][1] = tbl[g][0];
				}
				// Nearest-gait fallback order: 0<-1<-2<-3, 3<-2<-1<-0, etc.
				for (std::size_t g = 0; g < 4; ++g) {
					if (tbl[g][0] >= 0) continue;
					for (std::size_t d = 1; d < 4; ++d) {
						if (g >= d && tbl[g - d][0] >= 0) {
							tbl[g] = tbl[g - d];
							break;
						}
						if (g + d < 4 && tbl[g + d][0] >= 0) {
							tbl[g] = tbl[g + d];
							break;
						}
					}
				}
			};
			fillTable(_startClips);
			fillTable(_stepOffClips);
			fillTable(_landLightClips);
			fillTable(_landHeavyClips);

			_configured = (_fallLoopClip >= 0 && _startClips[0][0] >= 0 && _landLightClips[0][0] >= 0);
			Reset();
		}

		[[nodiscard]] bool IsConfigured() const noexcept { return _configured; }
		[[nodiscard]] std::uint32_t JumpClipCount() const noexcept { return _jumpClipCount; }
		[[nodiscard]] AirbornePhase Phase() const noexcept { return _phase; }
		[[nodiscard]] float EffectiveGravityG() const noexcept { return _effectiveGravityG; }
		[[nodiscard]] bool IsAirborneOrLanding() const noexcept { return _phase != AirbornePhase::kGrounded; }

		void Reset() noexcept
		{
			_phase = AirbornePhase::kGrounded;
			_activeClip = -1;
			_jumpTravel = {};
			_airTimeSec = 0.0f;
			_preLandTimeSec = 0.0f;
			_landingTimeSec = 0.0f;
			_landingIsHeavy = false;
			_lowStepOffLand = false;
			_fallLoopGroundConfirmSec = 0.0f;
			_lastFallLoopFastExitSec = -10.0;
			_landingGait = 0;
			_peakZ = 0.0f;
			_minVz = 0.0f;
			_reachedApex = false;
			_hasPrevZ = false;
			_prevZ = 0.0f;
			_lastUpdateSec = -1.0;
			_smoothedVz = 0.0f;
			_prevSmoothedVz = 0.0f;
			_prevInJumpState = false;
			_measuredGravityG = 1.0f;
			_effectiveGravityG = 1.0f;
			_boostYieldUntilSec = -1.0;
			_wasYieldedAirborne = false;
			_yieldedPeakZ = 0.0f;
			_yieldedMinVz = 0.0f;
			_zHistHead = 0;
			_zHistCount = 0;
		}

		// Soft reset when yielding to vanilla (preserves Z history & gravity estimate so re-entry
		// right after a boostpack pulse or brief pause stays smooth).
		// Pass a_preserveYieldedKinematics=true when the yield came from an airborne ability
		// (boostpack / Grav Dash / Glide) so touchdown still triggers cushioned GASP Landing.
		void OnYielded(bool a_preserveYieldedKinematics = false) noexcept
		{
			_phase = AirbornePhase::kGrounded;
			_activeClip = -1;
			_jumpTravel = {};
			_airTimeSec = 0.0f;
			_preLandTimeSec = 0.0f;
			_landingTimeSec = 0.0f;
			_landingIsHeavy = false;
			_lowStepOffLand = false;
			_fallLoopGroundConfirmSec = 0.0f;
			_lastFallLoopFastExitSec = -10.0;
			_reachedApex = false;
			_minVz = 0.0f;
			if (!a_preserveYieldedKinematics) {
				_wasYieldedAirborne = false;
				_yieldedPeakZ = 0.0f;
				_yieldedMinVz = 0.0f;
				// Clear pre-yield Z & vertical velocity so resuming after a 1-2s mantle / Parkour
				// traversal never divides the whole climb/drop by a single frame dt.
				_hasPrevZ = false;
				_lastUpdateSec = -1.0;
				_smoothedVz = 0.0f;
				_prevSmoothedVz = 0.0f;
				_zHistCount = 0;
			}
		}

		[[nodiscard]] AirborneStepResult Update(
			const Matching::MotionDatabase& a_db,
			const AirborneInput&            a_in,
			std::int32_t                    a_currentClip,
			float                           a_currentLocalTimeSec,
			const Config&                   a_cfg = {}) noexcept
		{
			AirborneStepResult out{};
			const float dt = std::clamp(a_in.dt, 0.001f, 0.1f);

			// 1. Update vertical kinematics & rolling Z history (always runs, even when yielding).
			float prevSmoothedVz = _smoothedVz;
			float rawVz = 0.0f;
			const bool timeGap =
				(_lastUpdateSec >= 0.0) &&
				((a_in.nowSec - _lastUpdateSec) > 0.15 || (a_in.nowSec - _lastUpdateSec) < -0.05);
			if (_hasPrevZ && !timeGap) {
				const float dz = a_in.capsuleZ - _prevZ;
				if (std::abs(dz) > 3.5f) {
					// Teleport / cell load guard.
					_zHistCount = 0;
					_smoothedVz = 0.0f;
					_prevSmoothedVz = 0.0f;
					prevSmoothedVz = 0.0f;
					_peakZ = a_in.capsuleZ;
				} else {
					rawVz = dz / dt;
					// Ignore discrete 1-frame Havok stair step-ups (+35cm -> +25 m/s) and down-snaps
					// (-45cm -> -32 m/s) while grounded so geometric step snaps never spike _smoothedVz
					// into +13 m/s STEP_OFF or -6 m/s JUMP_START artifacts.
					if (_phase == AirbornePhase::kGrounded && std::abs(rawVz) > 10.0f) {
						rawVz = 0.0f;
					} else {
						rawVz = std::clamp(rawVz, -28.0f, 20.0f);
					}
					const float alpha = 1.0f - std::exp(-dt / 0.025f);
					_smoothedVz += (rawVz - _smoothedVz) * alpha;
				}
			} else {
				_zHistCount = 0;
				_smoothedVz = 0.0f;
				_prevSmoothedVz = 0.0f;
				prevSmoothedVz = 0.0f;
				_peakZ = a_in.capsuleZ;
			}
			_prevZ = a_in.capsuleZ;
			_lastUpdateSec = a_in.nowSec;
			_hasPrevZ = true;
			_prevSmoothedVz = prevSmoothedVz;

			const bool sustainedFallDrop = UpdateZHistoryAndCheckFall(a_in.nowSec, a_in.capsuleZ, a_cfg);

			// Update effective gravity (native fGravityScale primary; freefall physics dvz/dt fallback).
			const bool inActiveAir = (_phase == AirbornePhase::kJumpStart ||
			                          _phase == AirbornePhase::kStepOff ||
			                          _phase == AirbornePhase::kFallLoop ||
			                          _phase == AirbornePhase::kPreLand);
			const bool nativeBoost = a_in.hasSyncJumpState && (a_in.syncJumpState == 3);
			if (inActiveAir && !nativeBoost && _airTimeSec >= 0.12f && _smoothedVz < -0.4f) {
				const float accelZ = (_smoothedVz - prevSmoothedVz) / dt;
				if (accelZ < -0.6f && accelZ > -35.0f) {
					const float sampleG = std::clamp(-accelZ / 9.81f, 0.10f, 3.0f);
					const float gAlpha = 1.0f - std::exp(-dt / 0.18f);
					_measuredGravityG += (sampleG - _measuredGravityG) * gAlpha;
				}
			}
			if (a_in.hasGravityScale && std::isfinite(a_in.nativeGravityScale) && a_in.nativeGravityScale > 0.02f) {
				_effectiveGravityG = std::clamp(a_in.nativeGravityScale, 0.10f, 3.0f);
			} else {
				_effectiveGravityG = _measuredGravityG;
			}

			out.effectiveGravityG = _effectiveGravityG;
			out.verticalVelMps = _smoothedVz;

			// Track height and descent even during an external handoff so touchdown
			// can end boost cooldown. Prefer iSyncJumpState when available. The graph
			// booleans can still report ground contact during takeoff or free fall.
			bool nativeJumpStart = false;
			bool nativeJumpFall = false;
			bool nativeTouchdown = false;
			if (a_in.hasSyncJumpState) {
				nativeJumpStart = (a_in.syncJumpState == 1);
				nativeJumpFall = (a_in.syncJumpState == 2);
				nativeTouchdown = (a_in.syncJumpState == 0);
			} else {
				nativeJumpStart = a_in.inJumpState && !_prevInJumpState &&
				                  (_smoothedVz > 0.8f || rawVz > 0.8f || a_in.jumpPressed);
				nativeJumpFall = (a_in.inJumpState || a_in.isInAir) &&
				                 (!a_in.hasIsTouchingGround || !a_in.isTouchingGround);
				nativeTouchdown = a_in.isLandingGraph ||
				                  (!a_in.inJumpState && !a_in.isInAir &&
				                   (!a_in.hasIsTouchingGround || a_in.isTouchingGround));
			}
			// Never trigger a false STEP_OFF when sprinting down steep ramps/stairs: require either
			// native airborne state OR verified air clearance above terrain (> 55 cm).
			const bool safeSustainedFall =
				sustainedFallDrop &&
				!a_in.hasSyncJumpState &&
				(!a_in.hasGroundDistance || a_in.groundDistanceM >= a_cfg.rampSafeMinGroundDistM);
			const bool anyAirborneSignal = nativeJumpStart || nativeJumpFall || safeSustainedFall;

			// 3. Check hard-yield predicates (states that Starfield / external mods must own natively).
			const bool zeroGByScale = a_in.hasGravityScale && std::isfinite(a_in.nativeGravityScale) &&
			                          (a_in.nativeGravityScale <= 0.02f);
			bool moddedBoost = false;
			if (inActiveAir && _airTimeSec >= a_cfg.moddedBoostMinAirSec) {
				const float dvz = _smoothedVz - prevSmoothedVz;
				if (dvz >= a_cfg.moddedBoostDeltaVzMps && _smoothedVz > 0.5f) {
					moddedBoost = true;
				} else if (_reachedApex && _smoothedVz >= a_cfg.moddedBoostPostApexVzMps) {
					moddedBoost = true;
				}
			}
			if (nativeBoost || moddedBoost) {
				_boostYieldUntilSec = a_in.nowSec + static_cast<double>(a_cfg.boostYieldCooldownSec);
			}
			const bool rawBoostCooldown = (a_in.nowSec < _boostYieldUntilSec);
			// Immediately release boost cooldown on confirmed touchdown so post-boost landings always
			// trigger cushioned GASP landing compression + Foot-Lock IK instead of 180ms stiff vanilla.
			const bool boostTouchdownExit =
				rawBoostCooldown && !nativeBoost && !moddedBoost &&
				(nativeTouchdown || (a_in.hasGroundDistance && a_in.groundDistanceM <= 0.12f && _smoothedVz <= 0.4f));
			if (boostTouchdownExit) {
				_boostYieldUntilSec = -1.0;
			}
			const bool boostCooldown = (a_in.nowSec < _boostYieldUntilSec);

			AirborneYieldReason yieldReason = AirborneYieldReason::kNone;
			if (a_in.isZeroG || zeroGByScale)           yieldReason = AirborneYieldReason::kZeroG;
			else if (a_in.isSwimming)                   yieldReason = AirborneYieldReason::kSwimming;
			else if (a_in.isClimbingLadder)             yieldReason = AirborneYieldReason::kLadder;
			else if (a_in.isMantling)                   yieldReason = AirborneYieldReason::kMantling;
			else if (a_in.isInCover)                    yieldReason = AirborneYieldReason::kCover;
			else if (a_in.isSliding)                    yieldReason = AirborneYieldReason::kSlide;
			else if (a_in.isGravDashing)                yieldReason = AirborneYieldReason::kGravDash;
			else if (a_in.isExternalGlide)              yieldReason = AirborneYieldReason::kExternalGlide;
			else if (moddedBoost)                       yieldReason = AirborneYieldReason::kModdedJetpack;
			else if (nativeBoost || boostCooldown)      yieldReason = AirborneYieldReason::kBoostPack;

			if (yieldReason != AirborneYieldReason::kNone) {
				const bool trackAerialYield =
					(yieldReason == AirborneYieldReason::kBoostPack ||
					 yieldReason == AirborneYieldReason::kModdedJetpack ||
					 yieldReason == AirborneYieldReason::kGravDash ||
					 yieldReason == AirborneYieldReason::kExternalGlide);
				if (trackAerialYield) {
					const bool offGround =
						nativeBoost || moddedBoost || a_in.isExternalGlide || anyAirborneSignal ||
						a_in.isInAir || (a_in.hasGroundDistance && a_in.groundDistanceM > 0.25f) ||
						_phase != AirbornePhase::kGrounded;
					if (offGround) {
						if (!_wasYieldedAirborne) {
							_yieldedPeakZ = (_phase != AirbornePhase::kGrounded)
								? std::max(_peakZ, a_in.capsuleZ)
								: a_in.capsuleZ;
							_yieldedMinVz = (_phase != AirbornePhase::kGrounded)
								? std::min(_minVz, _smoothedVz)
								: std::min(0.0f, _smoothedVz);
						} else if ((nativeBoost || moddedBoost) && _smoothedVz > -0.5f) {
							// Active boost thrust arrested the fall: reset drop peak to current apex
							// so cushioning a cliff drop with a boostpack lands Light instead of Heavy.
							_yieldedPeakZ = a_in.capsuleZ;
							_yieldedMinVz = std::min(0.0f, _smoothedVz);
						} else {
							_yieldedPeakZ = std::max(_yieldedPeakZ, a_in.capsuleZ);
							_yieldedMinVz = std::min(_yieldedMinVz, _smoothedVz);
						}
						_wasYieldedAirborne = true;
					}
					OnYielded(/*a_preserveYieldedKinematics=*/true);
				} else {
					OnYielded(/*a_preserveYieldedKinematics=*/false);
				}
				_prevInJumpState = a_in.inJumpState;
				out.yieldReason = yieldReason;
				out.shouldYieldToVanilla = true;
				out.phase = AirbornePhase::kGrounded;
				return out;
			}

			_prevInJumpState = a_in.inJumpState;

			if (!_configured || a_in.externalYieldAirborne) {
				if (anyAirborneSignal || _phase != AirbornePhase::kGrounded) {
					OnYielded(/*a_preserveYieldedKinematics=*/false);
					out.yieldReason = a_in.externalYieldAirborne
						? AirborneYieldReason::kExternalLease
						: AirborneYieldReason::kUnconfiguredAirborne;
					out.shouldYieldToVanilla = true;
				}
				return out;
			}

			const auto currentClipRemainingSec = [&]() noexcept -> float {
				if (a_currentClip < 0 || static_cast<std::size_t>(a_currentClip) >= a_db.clips.size()) {
					return 0.0f;
				}
				return std::max(0.0f, a_db.clips[static_cast<std::size_t>(a_currentClip)].DurationSec() - a_currentLocalTimeSec);
			};

			// Preserve the last real trajectory for a jump braked to a stand.
			// Step-offs, external handoffs and released leases do not inherit it.
			if (!a_in.travel.enabled || timeGap) {
				_jumpTravel = {};
			} else if (_jumpTravel.active) {
				_jumpTravel.Track(a_in.travel);
			}

			const auto enterJumpStart = [&]() noexcept {
				const std::uint8_t gait = SelectAirGait(a_in);
				_jumpTravel = {};
				if (_hasDirections && a_in.travel.enabled) {
					_jumpTravel.Begin(a_in.travel);
				}
				const auto dir = _jumpTravel.Transition(a_in.travel);
				const auto& starts = _directional[static_cast<std::size_t>(dir)].start;
				const auto& pair = (starts[0] >= 0 || starts[1] >= 0) ? starts : _startClips[gait];
				const std::int32_t clip = SelectBestFootClip(a_db, pair, a_in, 0u);
				_phase = AirbornePhase::kJumpStart;
				_activeClip = clip;
				_airTimeSec = 0.0f;
				_preLandTimeSec = 0.0f;
				_landingTimeSec = 0.0f;
				_landingIsHeavy = false;
				_lowStepOffLand = false;
				_fallLoopGroundConfirmSec = 0.0f;
				_peakZ = a_in.capsuleZ;
				// Never carry pre-takeoff downhill/step-snap velocity into jump impact tracking.
				_minVz = 0.0f;
				_reachedApex = false;

				out.switchedClip = true;
				out.isHeavyLanding = false;
				out.clipIndex = clip;
				out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, 0u);
				out.blendDurationSec = 0.15f;  // Matches UE 5.8 GASP Get_MMBlendTime (0.15s takeoff)
				out.playRate = ComputeTakeoffPlayRate(_effectiveGravityG);
			};

			const auto enterStepOffOrFall = [&](bool a_forceFallLoop) noexcept {
				_jumpTravel = {};
				const bool fromAerialYield = _wasYieldedAirborne;
				_airTimeSec = fromAerialYield ? a_cfg.minAirTimeBeforeLandSec : 0.0f;
				_preLandTimeSec = 0.0f;
				_landingTimeSec = 0.0f;
				_landingIsHeavy = false;
				_lowStepOffLand = false;
				_fallLoopGroundConfirmSec = 0.0f;
				_peakZ = fromAerialYield ? std::max(_yieldedPeakZ, a_in.capsuleZ) : a_in.capsuleZ;
				_minVz = fromAerialYield
					? std::min(_yieldedMinVz, _smoothedVz)
					: std::clamp(_smoothedVz, -3.0f, 0.0f);
				_wasYieldedAirborne = false;
				_reachedApex = true;
				out.isHeavyLanding = false;

				if (a_forceFallLoop || fromAerialYield || a_in.enteringFromYield || a_in.actualSpeedXY < 0.55f || _stepOffClips[1][0] < 0) {
					_phase = AirbornePhase::kFallLoop;
					_activeClip = _fallLoopClip;
					out.switchedClip = true;
					out.clipIndex = _fallLoopClip;
					out.entryTimeSec = 0.0f;
					out.blendDurationSec = a_in.enteringFromYield ? 0.16f : 0.22f;
					out.playRate = ComputeAirPlayRate(_effectiveGravityG);
				} else {
					const std::uint8_t gait = (a_in.actualSpeedXY >= 2.35f) ? 2u : 1u;
					const std::int32_t clip = SelectBestFootClip(a_db, _stepOffClips[gait], a_in, 0u);
					_phase = AirbornePhase::kStepOff;
					_activeClip = clip;
					out.switchedClip = true;
					out.clipIndex = clip;
					out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, 0u);
					out.blendDurationSec = 0.14f;
					out.playRate = ComputeAirPlayRate(_effectiveGravityG);
				}
			};

			const auto enterFallLoop = [&]() noexcept {
				_phase = AirbornePhase::kFallLoop;
				_activeClip = _fallLoopClip;
				_preLandTimeSec = 0.0f;
				out.switchedClip = true;
				out.clipIndex = _fallLoopClip;
				out.entryTimeSec = 0.0f;
				out.blendDurationSec = 0.35f;
				out.playRate = ComputeAirPlayRate(_effectiveGravityG);
			};

			const auto selectLandingClip = [&](
				bool&         a_outHeavy,
				std::uint8_t& a_outGait,
				std::uint32_t a_leadFrames) noexcept -> std::int32_t {
				const float impactSpd = std::max(-_minVz, -_smoothedVz);
				const float dropM = std::max(0.0f, _peakZ - a_in.capsuleZ);
				const float heavySpdThresh = ComputeHeavyImpactSpeedThresh(_effectiveGravityG, a_cfg);
				const float heavyDropThresh = ComputeHeavyFallDropThresh(_effectiveGravityG, a_cfg);
				a_outHeavy = (impactSpd >= heavySpdThresh) || (dropM >= heavyDropThresh);
				a_outGait = SelectLandGait(a_in);

				const auto dir = _jumpTravel.Transition(a_in.travel);
				if (dir != Direction::kForward) {
					const auto& slots = _directional[static_cast<std::size_t>(dir)];
					const auto& lands = a_outHeavy ? slots.heavy : slots.light;
					// Moving side/back landings have one take per gait. Run is
					// the fastest authored exit. Never turn a missing moving
					// clip into a stand landing or downgrade a heavy impact.
					const auto& pair = lands[std::min<std::size_t>(a_outGait, 2u)];
					const auto idx = SelectBestFootClip(a_db, pair, a_in, a_leadFrames, true);
					if (idx >= 0) return idx;
				}
				const auto& tbl = a_outHeavy ? _landHeavyClips : _landLightClips;
				const std::int32_t primary = SelectBestFootClip(a_db, tbl[a_outGait], a_in, a_leadFrames, /*a_isLanding=*/true);
				return (primary >= 0) ? primary : SelectBestFootClip(a_db, _landLightClips[a_outGait], a_in, a_leadFrames, /*a_isLanding=*/true);
			};

			const auto enterLanding = [&](bool a_predictivePreLand, bool a_lowStepOff = false) noexcept {
				bool isHeavy = false;
				std::uint8_t gait = 0;
				const std::uint32_t leadFrames = a_predictivePreLand ? a_cfg.preLandLeadFrames : 0u;
				const std::int32_t clip = selectLandingClip(isHeavy, gait, leadFrames);
				_landingIsHeavy = isHeavy;
				_lowStepOffLand = !a_predictivePreLand && a_lowStepOff && !isHeavy;
				_landingGait = gait;
				_activeClip = clip;

				if (a_predictivePreLand) {
					_phase = AirbornePhase::kPreLand;
					_preLandTimeSec = 0.0f;
					out.switchedClip = true;
					out.clipIndex = clip;
					out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, a_cfg.preLandLeadFrames);
					out.blendDurationSec = 0.10f;
					out.playRate = ComputeLandPlayRate(_effectiveGravityG, isHeavy);
				} else {
					const bool alreadyInPreLand = (_phase == AirbornePhase::kPreLand && a_currentClip == clip);
					_phase = AirbornePhase::kLanding;
					_landingTimeSec = 0.0f;
					out.justTouchedDown = true;
					out.isHeavyLanding = isHeavy;
					out.clipIndex = clip;
					out.playRate = ComputeLandPlayRate(_effectiveGravityG, isHeavy);
					if (!alreadyInPreLand) {
						out.switchedClip = true;
						out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, 0u);
						out.blendDurationSec = _lowStepOffLand ? 0.22f : 0.17f;
					}
				}
			};

			// 4. Advance Airborne State Machine.
			switch (_phase) {
			case AirbornePhase::kGrounded:
				if (nativeJumpStart) {
					_wasYieldedAirborne = false;
					enterJumpStart();
				} else if (nativeJumpFall || safeSustainedFall) {
					const bool recentFallLoopExit =
						(_lastFallLoopFastExitSec > -1.0) &&
						((a_in.nowSec - _lastFallLoopFastExitSec) >= 0.0) &&
						((a_in.nowSec - _lastFallLoopFastExitSec) < 0.18);
					enterStepOffOrFall(/*a_forceFallLoop=*/recentFallLoopExit);
				} else if (_wasYieldedAirborne) {
					const float yieldDropM = std::max(0.0f, _yieldedPeakZ - a_in.capsuleZ);
					const float yieldImpactSpd = std::max(-_yieldedMinVz, -_smoothedVz);
					const bool landedFromAir =
						(nativeTouchdown || a_in.isLandingGraph) &&
						(yieldDropM >= 0.35f || yieldImpactSpd >= 1.8f);
					if (landedFromAir) {
						_peakZ = std::max(_yieldedPeakZ, a_in.capsuleZ);
						_minVz = std::min(_yieldedMinVz, _smoothedVz);
						_wasYieldedAirborne = false;
						enterLanding(/*a_predictivePreLand=*/false);
					} else {
						_wasYieldedAirborne = false;
					}
				}
				break;

			case AirbornePhase::kJumpStart:
			case AirbornePhase::kStepOff:
			case AirbornePhase::kFallLoop: {
				_airTimeSec += dt;
				if (a_in.capsuleZ > _peakZ) _peakZ = a_in.capsuleZ;
				if (_smoothedVz < _minVz) _minVz = _smoothedVz;
				if (_smoothedVz < -0.25f) _reachedApex = true;

				// Never land while still climbing rapidly upward (protects against 1-frame graph sync jitter).
				const bool notRapidlyClimbing = (_smoothedVz <= 1.2f);
				const bool minAirMet = (_airTimeSec >= a_cfg.minAirTimeBeforeLandSec);
				// Catch touchdown on the exact impact frame (even when Havok steps 6-11 cm into the floor
				// and iSyncJumpState lags 2 frames / 35 ms behind physical ground contact):
				//   1. floorContactImpact: descending fast and capsule has already crossed the floor plane.
				//   2. rawArrestImpact: descending near ground (< 25 cm) and raw vertical velocity arrested/rebounded.
				const bool floorContactImpact =
					(_airTimeSec >= 0.18f) &&
					(_smoothedVz < -2.5f) &&
					a_in.hasGroundDistance &&
					(a_in.groundPenetrationM > 0.005f || a_in.groundDistanceM <= 0.02f);
				const bool rawArrestImpact =
					(_airTimeSec >= 0.16f) &&
					(_smoothedVz < -1.8f) &&
					(rawVz >= -0.5f) &&
					a_in.hasGroundDistance &&
					(a_in.groundDistanceM < 0.25f);
				const bool kinematicTouchdown =
					floorContactImpact || rawArrestImpact ||
					((_airTimeSec >= 0.16f) &&
					 (prevSmoothedVz < -1.5f) &&
					 (_smoothedVz > -0.35f) &&
					 a_in.hasGroundDistance &&
					 (a_in.groundDistanceM < 0.22f));

				if (minAirMet && notRapidlyClimbing && (nativeTouchdown || kinematicTouchdown)) {
					const float dropM = std::max(0.0f, _peakZ - a_in.capsuleZ);
					const float impactSpd = std::max(-_minVz, -_smoothedVz);
					const bool isLowCurbStepOff =
						(_phase == AirbornePhase::kStepOff ||
						 (_phase == AirbornePhase::kFallLoop && _airTimeSec < 0.45f)) &&
						(dropM < a_cfg.lowStepOffMaxDropM) &&
						(impactSpd < a_cfg.lowStepOffMaxImpactSpeedMps);
					const bool wantsFastGroundedExit =
						isLowCurbStepOff && (a_in.hasMoveIntent || a_in.actualSpeedXY >= 0.65f);
					if (wantsFastGroundedExit) {
						if (nativeTouchdown && !nativeJumpFall) {
							// Require ~2-3 consecutive grounded frames (~28 ms for kStepOff, 35 ms for kFallLoop)
							// so 1-frame ledge-lip / vault-rail js:2->0->2 skims never bounce STEP_OFF -> kGrounded
							// -> STEP_OFF or FALL_LOOP -> kGrounded -> STEP_OFF mid-air.
							const float reqConfirmSec = (_phase == AirbornePhase::kFallLoop) ? 0.035f : 0.028f;
							const bool confirmReady = (_fallLoopGroundConfirmSec >= reqConfirmSec);
							if (confirmReady) {
								if (_phase == AirbornePhase::kFallLoop) {
									_lastFallLoopFastExitSec = a_in.nowSec;
								}
								// Moving low-drop curb step-off: flow straight back into grounded locomotion
								// without a 0.40s landing squat (PelvisDynamics still absorbs the gentle dip).
								_phase = AirbornePhase::kGrounded;
								_activeClip = -1;
								_lowStepOffLand = false;
								_fallLoopGroundConfirmSec = 0.0f;
								out.justTouchedDown = true;
								out.justFinishedLanding = true;
							} else {
								_fallLoopGroundConfirmSec += dt;
								out.clipIndex = (_phase == AirbornePhase::kFallLoop) ? _fallLoopClip : _activeClip;
								out.playRate = ComputeAirPlayRate(_effectiveGravityG);
							}
						} else {
							// Transient kinematic arrest while Starfield's authoritative iSyncJumpState==2
							// is still active: keep the current airborne clip instead of dropping to
							// kGrounded and immediately re-entering kStepOff on the very next frame.
							_fallLoopGroundConfirmSec = 0.0f;
							out.clipIndex = (_phase == AirbornePhase::kFallLoop) ? _fallLoopClip : _activeClip;
							out.playRate = ComputeAirPlayRate(_effectiveGravityG);
						}
					} else {
						_fallLoopGroundConfirmSec = 0.0f;
						enterLanding(/*a_predictivePreLand=*/false, isLowCurbStepOff);
					}
				} else if (a_cfg.enablePredictivePreLand &&
				           _airTimeSec >= 0.16f &&
				           _smoothedVz <= -a_cfg.preLandMinFallSpeedMps &&
				           a_in.hasGroundDistance &&
				           a_in.groundDistanceM > 0.04f &&
				           a_in.groundDistanceM <= a_cfg.preLandMaxDistM &&
				           (a_in.groundDistanceM / std::max(0.5f, -_smoothedVz)) <= a_cfg.preLandMaxTtiSec) {
					_fallLoopGroundConfirmSec = 0.0f;
					enterLanding(/*a_predictivePreLand=*/true);
				} else if (_phase != AirbornePhase::kFallLoop) {
					_fallLoopGroundConfirmSec = 0.0f;
					const float rem = currentClipRemainingSec();
					// GASP Jump_F_Start_* clips include ~2.0-2.2s of smooth launch -> apex -> fall, so keep
					// normal 1G jumps (~1.15s) in one continuous unbroken clip without splicing a brief FallLoop.
					// Tall cliff falls and low-G moon arcs (> 1.35s) crossfade smoothly into Jump_Loop_Fall.
					const float fallLoopThresholdSec = (_phase == AirbornePhase::kStepOff) ? 0.58f : 1.35f;
					const bool longFall = (_airTimeSec >= fallLoopThresholdSec) && (_smoothedVz < -1.2f) &&
					                      (!a_in.hasGroundDistance || a_in.groundDistanceM > 1.2f);
					if (rem <= 0.30f || longFall) {
						enterFallLoop();
					} else {
						out.clipIndex = _activeClip;
						out.playRate = (_phase == AirbornePhase::kJumpStart && !_reachedApex)
							? ComputeTakeoffPlayRate(_effectiveGravityG)
							: ComputeAirPlayRate(_effectiveGravityG);
					}
				} else {
					_fallLoopGroundConfirmSec = 0.0f;
					out.clipIndex = _fallLoopClip;
					out.playRate = ComputeAirPlayRate(_effectiveGravityG);
				}
				break;
			}

			case AirbornePhase::kPreLand: {
				_airTimeSec += dt;
				_preLandTimeSec += dt;
				if (_smoothedVz < _minVz) _minVz = _smoothedVz;
				const bool kinematicTouchdown =
					(prevSmoothedVz < -1.2f && _smoothedVz > -0.35f) ||
					(!a_in.hasSyncJumpState && a_in.hasGroundDistance && a_in.groundDistanceM <= 0.06f);
				if ((_smoothedVz <= 1.2f) && (nativeTouchdown || kinematicTouchdown)) {
					enterLanding(/*a_predictivePreLand=*/false);
				} else if (_preLandTimeSec >= a_cfg.preLandTimeoutSec &&
				           (!a_in.hasGroundDistance || a_in.groundDistanceM > 0.55f)) {
					// Recover from an early landing prediction at a ledge.
					enterFallLoop();
				} else {
					out.clipIndex = _activeClip;
					out.playRate = ComputeLandPlayRate(_effectiveGravityG, _landingIsHeavy);
				}
				break;
			}

			case AirbornePhase::kLanding: {
				_landingTimeSec += dt;
				out.isHeavyLanding = _landingIsHeavy;
				out.clipIndex = _activeClip;
				out.playRate = ComputeLandPlayRate(_effectiveGravityG, _landingIsHeavy);

				// Allow a new jump to interrupt landing.
				if (nativeJumpStart && _landingTimeSec >= 0.05f) {
					enterJumpStart();
					break;
				}
				// Fell off another ledge mid-landing! Require genuine downward motion or ground
				// clearance when terrain probe is available so a stale iSyncJumpState==2 after
				// kinematicTouchdown on flat ground never bounces LANDING -> STEP_OFF.
				const bool genuinelyFallingFromLanding =
					safeSustainedFall ||
					(nativeJumpFall &&
					 (_smoothedVz < -1.0f ||
					  !a_in.hasGroundDistance ||
					  a_in.groundDistanceM > 0.30f));
				if (genuinelyFallingFromLanding && _landingTimeSec >= 0.12f) {
					enterStepOffOrFall(/*a_forceFallLoop=*/false);
					break;
				}

				const bool standLand = (_landingGait == 0);
				float holdSec = _lowStepOffLand
					? a_cfg.lowStepOffStandHoldSec
					: (_landingIsHeavy
						? (standLand ? a_cfg.heavyLandStandHoldSec : a_cfg.heavyLandMoveHoldSec)
						: (standLand ? a_cfg.lightLandStandHoldSec : a_cfg.lightLandMoveHoldSec));
				if (standLand && a_in.hasMoveIntent) {
					holdSec = _lowStepOffLand
						? a_cfg.lowStepOffStandMoveExitSec
						: (_landingIsHeavy ? a_cfg.heavyLandStandMoveExitSec : a_cfg.lightLandStandMoveExitSec);
				} else if (!standLand && a_in.inReversal) {
					// Finish the 0.17s touchdown blend and start rising before handing off into Turn_180
					// (SmoothMover already begins smooth deceleration from touchdown frame 0).
					holdSec = _landingIsHeavy ? 0.32f : 0.24f;
				} else if (!standLand && !a_in.hasMoveIntent && a_in.actualSpeedXY < 0.45f) {
					// Player released WASD on landing and SmoothMover already braked to near-stop:
					// hand off cleanly to Stop/Idle instead of striding in place for the full moving hold.
					holdSec = _landingIsHeavy ? 0.30f : 0.22f;
				}

				const float rem = currentClipRemainingSec();
				if (_landingTimeSec >= holdSec || rem <= 0.12f || a_in.isSneaking) {
					_phase = AirbornePhase::kGrounded;
					_activeClip = -1;
					_lowStepOffLand = false;
					out.justFinishedLanding = true;
				}
				break;
			}
			}

			out.phase = _phase;
			out.ownsPose = (_phase != AirbornePhase::kGrounded);
			out.isAirbornePose = (_phase == AirbornePhase::kJumpStart ||
			                      _phase == AirbornePhase::kStepOff ||
			                      _phase == AirbornePhase::kFallLoop ||
			                      _phase == AirbornePhase::kPreLand);
			out.isLandingPose = (_phase == AirbornePhase::kLanding);
			out.peakImpactSpeedMps = std::max(-_minVz, -_smoothedVz);
			out.fallDropM = std::max(0.0f, _peakZ - a_in.capsuleZ);
			out.landingElapsedSec = (_phase == AirbornePhase::kLanding) ? _landingTimeSec : 0.0f;
			return out;
		}

	private:
		struct ZSample
		{
			double t = 0.0;
			float  z = 0.0f;
		};

		enum class Direction : std::uint8_t { kForward, kBack, kLeft, kRight };

		static Direction ClipDirection(const std::string& a_name) noexcept
		{
			if (a_name.find("_Jump_B_") != std::string::npos) return Direction::kBack;
			// The left standing lands are tagged LR, moving lands and starts LL.
			if (a_name.find("_Jump_LL_") != std::string::npos ||
			    a_name.find("_Jump_LR_") != std::string::npos) return Direction::kLeft;
			if (a_name.find("_Jump_RL_") != std::string::npos) return Direction::kRight;
			return Direction::kForward;
		}

		struct JumpPath
		{
			bool active = false;
			float x = 0.0f, y = 0.0f;

			bool Track(const JumpTravel& a_travel) noexcept
			{
				const float v2 = a_travel.velX * a_travel.velX + a_travel.velY * a_travel.velY;
				if (!std::isfinite(v2) || v2 < 0.55f * 0.55f) return false;
				x = a_travel.velX;
				y = a_travel.velY;
				return true;
			}

			void Begin(const JumpTravel& a_travel) noexcept
			{
				active = true;
				// Simultaneous movement and jump may precede capsule motion by a tick.
				if (Track(a_travel)) return;
				SetIntent(a_travel, .25f);
			}

			void SetIntent(const JumpTravel& travel, float minimum) noexcept
			{
				const float mag2 = travel.moveX * travel.moveX + travel.moveY * travel.moveY;
				if (!std::isfinite(mag2) || mag2 < minimum * minimum || !std::isfinite(travel.cameraYaw)) return;
				const float c = std::cos(travel.cameraYaw), s = std::sin(travel.cameraYaw);
				x = c * travel.moveX + s * travel.moveY;
				y = c * travel.moveY - s * travel.moveX;
			}

			Direction Transition(const JumpTravel& travel) const noexcept
			{
				// The native mover turns with the body. During a late air turn
				// measured velocity is still forward even on a sharp reversal.
				// Sample the requested exit once, preserving actual trajectory
				// for neutral sticks and never redirecting the physical mover.
				if (!active || !travel.enabled || !std::isfinite(travel.visualHeading)) return Direction::kForward;
				auto path = *this;
				path.SetIntent(travel, .55f);
				return path.RelativeTo(travel.visualHeading);
			}

			Direction RelativeTo(float a_heading) const noexcept
			{
				if (!active) return Direction::kForward;
				float lx, ly;
				Math::WorldDeltaToActorLocal(x, y, a_heading, lx, ly);
				if (std::abs(lx) > std::abs(ly)) return lx < 0 ? Direction::kLeft : Direction::kRight;
				return ly < 0 ? Direction::kBack : Direction::kForward;
			}
		};

		struct JumpSlots
		{
			using Pair = std::array<std::int32_t, 2>;
			Pair start{ -1, -1 };
			std::array<Pair, 4> light{}, heavy{};

			JumpSlots() noexcept
			{
				light.fill({ -1, -1 });
				heavy.fill({ -1, -1 });
			}
		};

		void ClearCatalog() noexcept
		{
			_directional = {};
			_hasDirections = false;
			for (auto& row : _startClips) row = { -1, -1 };
			for (auto& row : _stepOffClips) row = { -1, -1 };
			for (auto& row : _landLightClips) row = { -1, -1 };
			for (auto& row : _landHeavyClips) row = { -1, -1 };
			_fallLoopClip = -1;
			_jumpClipCount = 0;
			_configured = false;
		}

		[[nodiscard]] static std::uint8_t SelectAirGait(const AirborneInput& a_in) noexcept
		{
			if (!a_in.hasMoveIntent && a_in.actualSpeedXY < 0.45f) return 0u;
			if (a_in.sprintHeld && a_in.actualSpeedXY >= 3.80f) return 3u;
			if (a_in.walkMode || a_in.actualSpeedXY < 2.25f) return 1u;
			return 2u;
		}

		[[nodiscard]] static std::uint8_t SelectLandGait(const AirborneInput& a_in) noexcept
		{
			// Preserve momentum on running/walking jumps even if the player releases WASD right before touchdown,
			// while landing cleanly into Stand when the player neutralized or reversed momentum to low speed mid-air.
			if (a_in.actualSpeedXY < 0.55f ||
			    (!a_in.hasMoveIntent && a_in.actualSpeedXY < 1.35f) ||
			    (a_in.inReversal && a_in.actualSpeedXY < 1.50f)) {
				return 0u;
			}
			if (a_in.sprintHeld && a_in.actualSpeedXY >= 4.20f) return 3u;
			if (a_in.walkMode || a_in.actualSpeedXY < 2.30f) return 1u;
			return 2u;
		}

		[[nodiscard]] static std::uint32_t ComputeEntryFrame(
			const Matching::MotionDatabase& a_db,
			std::int32_t                    a_clipIndex,
			std::uint32_t                   a_leadFramesBeforeWindow) noexcept
		{
			if (a_clipIndex < 0 || static_cast<std::size_t>(a_clipIndex) >= a_db.clips.size()) {
				return 0u;
			}
			const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIndex)];
			std::uint32_t frame = 0u;
			if (c.hasBakedEntryWindow) {
				std::uint32_t baseFrame = c.entryStartFrame;
				// Defensive guard for legacy .mmdb files where an unexcluded leading range [0, N)
				// left entryStartFrame == 0 on a Jump Start or Landing clip (the contact/launch
				// boundary sits at the end of the range, entryEndFrame - 1).
				if (baseFrame == 0u && c.entryEndFrame > 1u &&
				    (c.jumpKind == Matching::JumpClipKind::kStart ||
				     c.jumpKind == Matching::JumpClipKind::kLandLight ||
				     c.jumpKind == Matching::JumpClipKind::kLandHeavy)) {
					baseFrame = c.entryEndFrame - 1u;
				}
				frame = (baseFrame > a_leadFramesBeforeWindow)
					? (baseFrame - a_leadFramesBeforeWindow)
					: 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kLandHeavy) {
				frame = (30u > a_leadFramesBeforeWindow) ? (30u - a_leadFramesBeforeWindow) : 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kLandLight) {
				frame = (15u > a_leadFramesBeforeWindow) ? (15u - a_leadFramesBeforeWindow) : 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kStart) {
				frame = 10u;
			}
			return std::min<std::uint32_t>(frame, c.frameCount > 0u ? c.frameCount - 1u : 0u);
		}

		[[nodiscard]] static float ComputeEntryTimeSec(
			const Matching::MotionDatabase& a_db,
			std::int32_t                    a_clipIndex,
			std::uint32_t                   a_leadFramesBeforeWindow) noexcept
		{
			if (a_clipIndex < 0 || static_cast<std::size_t>(a_clipIndex) >= a_db.clips.size()) {
				return 0.0f;
			}
			const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIndex)];
			const std::uint32_t frame = ComputeEntryFrame(a_db, a_clipIndex, a_leadFramesBeforeWindow);
			return static_cast<float>(frame) / std::max(c.fps, 1.0f);
		}

		// True pose-matched Lfoot vs Rfoot selection against each candidate's actual entry frame in the
		// MotionDatabase. GASP names clips by the *contact/takeoff* foot rather than the forward swing foot,
		// so comparing live actor-local feet directly against `mf.lFootLocal` / `mf.rFootLocal` prevents
		// 70-95 cm scissor-leg cross-swaps across sprint takeoffs, ledge step-offs, and moving landings.
		[[nodiscard]] static std::int32_t SelectBestFootClip(
			const Matching::MotionDatabase&     a_db,
			const std::array<std::int32_t, 2>&  a_pair,
			const AirborneInput&                a_in,
			std::uint32_t                       a_leadFramesBeforeWindow,
			bool                                a_isLanding = false) noexcept
		{
			const std::int32_t c0 = a_pair[0];
			const std::int32_t c1 = a_pair[1];
			if (c0 < 0) return c1;
			if (c1 < 0 || c0 == c1) return c0;

			auto evalCost = [&](std::int32_t a_clipIdx) noexcept -> float {
				if (a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= a_db.clips.size()) {
					return 1e9f;
				}
				const auto& c = a_db.clips[static_cast<std::size_t>(a_clipIdx)];
				const std::uint32_t ef = ComputeEntryFrame(a_db, a_clipIdx, a_leadFramesBeforeWindow);
				const std::size_t gIdx = static_cast<std::size_t>(c.startFrameIndex) + ef;
				if (gIdx >= a_db.frames.size()) {
					return 1e9f;
				}
				const auto& mf = a_db.frames[gIdx];
				if (a_in.hasLiveFeet3D) {
					const float dlx = a_in.liveLFootLocal[0] - mf.lFootLocal[0];
					const float dly = a_in.liveLFootLocal[1] - mf.lFootLocal[1];
					const float dlz = a_in.liveLFootLocal[2] - mf.lFootLocal[2];
					const float drx = a_in.liveRFootLocal[0] - mf.rFootLocal[0];
					const float dry = a_in.liveRFootLocal[1] - mf.rFootLocal[1];
					const float drz = a_in.liveRFootLocal[2] - mf.rFootLocal[2];
					const float zWeight = a_isLanding ? 3.0f : 1.0f;
					float cost = (dlx * dlx + 1.5f * dly * dly + zWeight * dlz * dlz) +
					             (drx * drx + 1.5f * dry * dry + zWeight * drz * drz);
					// On landings, prefer matching which foot is actually reaching lower toward the floor so
					// a low trailing foot isn't swapped with a high tucked knee across the touchdown blend.
					if (a_isLanding) {
						const float liveDz = a_in.liveLFootLocal[2] - a_in.liveRFootLocal[2];
						const float candDz = mf.lFootLocal[2] - mf.rFootLocal[2];
						if (std::abs(liveDz) >= 0.12f && (liveDz * candDz) < -0.002f) {
							cost += 0.60f;
						}
					}
					return cost;
				}
				const float dly = a_in.liveLFootY - mf.lFootLocal[1];
				const float dry = a_in.liveRFootY - mf.rFootLocal[1];
				return dly * dly + dry * dry;
			};

			return (evalCost(c0) <= evalCost(c1)) ? c0 : c1;
		}

		[[nodiscard]] bool UpdateZHistoryAndCheckFall(double a_nowSec, float a_z, const Config& a_cfg) noexcept
		{
			if (_zHistCount > 0) {
				const std::size_t prevIdx = (_zHistHead + _zHistory.size() - 1) % _zHistory.size();
				const auto& prevS = _zHistory[prevIdx];
				if ((a_nowSec - prevS.t) > 0.5 || std::abs(a_z - prevS.z) > 2.5f) {
					_zHistCount = 0;
				}
			}
			_zHistory[_zHistHead] = { a_nowSec, a_z };
			_zHistHead = (_zHistHead + 1) % _zHistory.size();
			if (_zHistCount < _zHistory.size()) ++_zHistCount;

			const double targetT = a_nowSec - static_cast<double>(a_cfg.sustainedFallWindowSec);
			for (std::size_t age = 1; age < _zHistCount; ++age) {
				const std::size_t idx = (_zHistHead + _zHistory.size() - 1 - age) % _zHistory.size();
				const auto& oldS = _zHistory[idx];
				if (oldS.t <= targetT) {
					const float dz = a_z - oldS.z;
					return dz < -a_cfg.sustainedFallDropM;
				}
			}
			return false;
		}

		// Catalog
		std::array<JumpSlots, 4> _directional{};
		bool _hasDirections = false;
		JumpPath _jumpTravel{};
		std::array<std::array<std::int32_t, 2>, 4> _startClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _stepOffClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _landLightClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _landHeavyClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::int32_t                               _fallLoopClip = -1;
		std::uint32_t                              _jumpClipCount = 0;
		bool                                       _configured = false;

		// Live state
		AirbornePhase           _phase = AirbornePhase::kGrounded;
		std::int32_t            _activeClip = -1;
		float                   _airTimeSec = 0.0f;
		float                   _preLandTimeSec = 0.0f;
		float                   _landingTimeSec = 0.0f;
		bool                    _landingIsHeavy = false;
		bool                    _lowStepOffLand = false;
		float                   _fallLoopGroundConfirmSec = 0.0f;
		double                  _lastFallLoopFastExitSec = -10.0;
		std::uint8_t            _landingGait = 0;
		float                   _peakZ = 0.0f;
		float                   _minVz = 0.0f;
		bool                    _reachedApex = false;
		bool                    _hasPrevZ = false;
		float                   _prevZ = 0.0f;
		double                  _lastUpdateSec = -1.0;
		float                   _smoothedVz = 0.0f;
		float                   _prevSmoothedVz = 0.0f;
		bool                    _prevInJumpState = false;
		float                   _measuredGravityG = 1.0f;
		float                   _effectiveGravityG = 1.0f;
		double                  _boostYieldUntilSec = -1.0;
		bool                    _wasYieldedAirborne = false;
		float                   _yieldedPeakZ = 0.0f;
		float                   _yieldedMinVz = 0.0f;
		std::array<ZSample, 32> _zHistory{};
		std::size_t             _zHistHead = 0;
		std::size_t             _zHistCount = 0;
	};
}
