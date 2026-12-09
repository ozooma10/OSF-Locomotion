#pragma once

// Engine-free UE 5.8 GASP Jump / Ledge Step-Off / Fall Loop / Light & Heavy Landing
// state machine with Starfield Low-G / 1G / High-G gravity scaling.
//
// Designed to pair with Starfield's native 1.16.244.0 animation graph variables:
//   - iSyncJumpState   (0=JumpLand, 1=JumpStart, 2=JumpFall, 3=JumpBoost)
//   - fGravityScale    (Actor::GetGravityScale() in Earth G's; <= 0.0 = Zero-G)
//   - bInJumpState, bIsTouchingGround, bIsInAir, bIsLanding
//   - bIsMantling, iSyncGravity, iState, iLadderClimbState, bIsInCover
//
// Always yields cleanly to vanilla Starfield for boostpack thrust (vanilla & modded jetpacks),
// ledge mantling, Zero-G, swimming, ladders, cover, and combat slides.

#include "Matching/MotionDatabase.h"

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
		bool                isLandingRoll = false;
		bool                isLandingStumble = false;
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
			// Predictive pre-land lead-in window (disabled by default: starting Land_* at ew[0]
			// before floor contact squats the knees in mid-air and can trigger on Havok's 1-frame
			// floor-penetration bounce; entering on actual touchdown with a responsive C1 cubic
			// blend keeps knee impact compression grounded right on the floor).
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
			// Landing absorption hold durations before handing back to grounded Motion Matching.
			// Stand & moving holds let the character finish rising back near upright height before
			// blending smoothly into Idle / Run / Sprint (preventing abrupt mid-crouch pop-outs),
			// while movement from Stand or reversal/re-jump still exit immediately for responsiveness.
			float lightLandStandHoldSec = 0.52f;
			float lightLandStandMoveExitSec = 0.14f;
			float lightLandMoveHoldSec = 0.40f;
			float heavyLandStandHoldSec = 0.68f;
			float heavyLandStandMoveExitSec = 0.26f;
			float heavyLandMoveHoldSec = 0.54f;
			// Parkour forward landing roll & extreme-drop stumble recovery thresholds/durations.
			float rollMinSprintSpeedMps = 5.2f;     // heavy drop + sprint/fast speed -> shoulder roll!
			float rollCarrySpeedMps = 8.2f;         // Grav Dash / Boost carry dive speed (> normal sprint!) -> roll on >= 2.2m drop!
			float rollCarryMinDropM = 2.2f;
			float rollCarryMinImpactMps = 8.2f;
			float rollHoldSec = 1.05f;              // f29 -> f61 full dive-tuck-roll-rise into Sprint
			float stumbleDropMultiplier = 1.45f;    // >= 5.2m (1G) moving non-sprint drop -> athletic stumble
			float stumbleImpactMultiplier = 1.25f;  // >= 12.2 m/s (1G) moving non-sprint impact -> stumble
			float stumbleHoldSec = 0.78f;           // f29 -> f53 stumble recovery into Run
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
				case Matching::JumpClipKind::kLandRoll:
					_landRollClips[f] = idx;
					++_jumpClipCount;
					break;
				case Matching::JumpClipKind::kLandStumble:
					_landStumbleClips[f] = idx;
					++_jumpClipCount;
					break;
				default:
					break;
				}
			}
			if (_landRollClips[0] < 0) _landRollClips[0] = _landRollClips[1];
			if (_landRollClips[1] < 0) _landRollClips[1] = _landRollClips[0];
			if (_landStumbleClips[0] < 0) _landStumbleClips[0] = _landStumbleClips[1];
			if (_landStumbleClips[1] < 0) _landStumbleClips[1] = _landStumbleClips[0];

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
			_airTimeSec = 0.0f;
			_preLandTimeSec = 0.0f;
			_landingTimeSec = 0.0f;
			_landingIsHeavy = false;
			_landingIsRoll = false;
			_landingIsStumble = false;
			_landingGait = 0;
			_peakZ = 0.0f;
			_minVz = 0.0f;
			_reachedApex = false;
			_hasPrevZ = false;
			_prevZ = 0.0f;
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
		// (boostpack / Grav Dash / Glide) so touchdown still triggers cushioned GASP Landing!
		void OnYielded(bool a_preserveYieldedKinematics = false) noexcept
		{
			_phase = AirbornePhase::kGrounded;
			_activeClip = -1;
			_airTimeSec = 0.0f;
			_preLandTimeSec = 0.0f;
			_landingTimeSec = 0.0f;
			_landingIsHeavy = false;
			_landingIsRoll = false;
			_landingIsStumble = false;
			_reachedApex = false;
			_minVz = 0.0f;
			if (!a_preserveYieldedKinematics) {
				_wasYieldedAirborne = false;
				_yieldedPeakZ = 0.0f;
				_yieldedMinVz = 0.0f;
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
			const float prevSmoothedVz = _smoothedVz;
			float rawVz = 0.0f;
			if (_hasPrevZ) {
				const float dz = a_in.capsuleZ - _prevZ;
				if (std::abs(dz) > 3.5f) {
					// Teleport / cell load guard.
					_zHistCount = 0;
					_smoothedVz = 0.0f;
					_prevSmoothedVz = 0.0f;
					_peakZ = a_in.capsuleZ;
				} else {
					rawVz = dz / dt;
					const float alpha = 1.0f - std::exp(-dt / 0.025f);
					_smoothedVz += (rawVz - _smoothedVz) * alpha;
				}
			} else {
				_peakZ = a_in.capsuleZ;
			}
			_prevZ = a_in.capsuleZ;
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

			// 2. Determine live airborne / takeoff / touchdown predicates (read-only) before yield gates
			//    so boost cooldown can release immediately on floor touchdown and aerial yields can track
			//    true apex height + descent impact speed across boost/Grav Dash/Glide handoffs.
			// When Starfield's authoritative `iSyncJumpState` is present (0=JumpLand, 1=JumpStart,
			// 2=JumpFall, 3=JumpBoost), trust it exclusively and NEVER OR it with stale/unset
			// fallback booleans (bInJumpState / bIsInAir / bIsTouchingGround / bIsLanding can remain
			// 0/1 while iSyncJumpState==1 or 2, which would otherwise trigger mid-air landing thrash!).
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
			// trigger cushioned GASP landing compression + Foot-Lock IK instead of 180ms stiff vanilla!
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
							// so cushioning a cliff drop with a boostpack lands Light instead of Heavy!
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

			const auto enterJumpStart = [&]() noexcept {
				const std::uint8_t gait = SelectAirGait(a_in);
				const std::int32_t clip = SelectBestFootClip(a_db, _startClips[gait], a_in, 0u);
				_phase = AirbornePhase::kJumpStart;
				_activeClip = clip;
				_airTimeSec = 0.0f;
				_preLandTimeSec = 0.0f;
				_landingTimeSec = 0.0f;
				_peakZ = a_in.capsuleZ;
				_minVz = std::min(0.0f, _smoothedVz);
				_reachedApex = false;

				out.switchedClip = true;
				out.clipIndex = clip;
				out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, 0u);
				out.blendDurationSec = 0.15f;  // Matches UE 5.8 GASP Get_MMBlendTime (0.15s takeoff)
				out.playRate = ComputeTakeoffPlayRate(_effectiveGravityG);
			};

			const auto enterStepOffOrFall = [&](bool a_forceFallLoop) noexcept {
				const bool fromAerialYield = _wasYieldedAirborne;
				_airTimeSec = fromAerialYield ? a_cfg.minAirTimeBeforeLandSec : 0.0f;
				_preLandTimeSec = 0.0f;
				_landingTimeSec = 0.0f;
				_peakZ = fromAerialYield ? std::max(_yieldedPeakZ, a_in.capsuleZ) : a_in.capsuleZ;
				_minVz = fromAerialYield ? std::min(_yieldedMinVz, _smoothedVz) : std::min(0.0f, _smoothedVz);
				_wasYieldedAirborne = false;
				_reachedApex = true;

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
				bool          a_predictivePreLand,
				bool&         a_outHeavy,
				bool&         a_outRoll,
				bool&         a_outStumble,
				std::uint8_t& a_outGait,
				std::uint32_t a_leadFrames) noexcept -> std::int32_t {
				const float impactSpd = std::max(-_minVz, -_smoothedVz);
				const float dropM = std::max(0.0f, _peakZ - a_in.capsuleZ);
				const float heavySpdThresh = ComputeHeavyImpactSpeedThresh(_effectiveGravityG, a_cfg);
				const float heavyDropThresh = ComputeHeavyFallDropThresh(_effectiveGravityG, a_cfg);
				a_outHeavy = (impactSpd >= heavySpdThresh) || (dropM >= heavyDropThresh);
				a_outRoll = false;
				a_outStumble = false;
				a_outGait = SelectLandGait(a_in);

				// 1. Parkour Forward Landing Roll (holstered bank only):
				//    - Heavy drop while sprinting / carrying >= 5.2 m/s forward, OR
				//    - High-speed Grav Dash / Boost carry dive (>= 7.2 m/s on >= 1.6 m / 6.8 m/s drop).
				//    Holding Crouch skips Roll so the player can intentionally launch a GASP Power Slide instead!
				const bool hasRoll = (_landRollClips[0] >= 0);
				const bool heavySprintRoll = a_outHeavy && (a_in.sprintHeld || a_in.actualSpeedXY >= a_cfg.rollMinSprintSpeedMps);
				const bool carryDiveRoll =
					(a_in.actualSpeedXY >= a_cfg.rollCarrySpeedMps) &&
					(dropM >= a_cfg.rollCarryMinDropM || impactSpd >= a_cfg.rollCarryMinImpactMps);
				if (hasRoll && !a_predictivePreLand && a_in.hasMoveIntent && !a_in.inReversal && !a_in.isSneaking &&
				    (heavySprintRoll || carryDiveRoll)) {
					a_outHeavy = true;
					a_outRoll = true;
					a_outGait = 3u;
					return SelectBestFootClip(a_db, _landRollClips, a_in, a_leadFrames, /*a_isLanding=*/true);
				}

				// 2. Extreme-Drop Athletic Stumble Recovery (holstered bank only):
				//    Tall cliff drops (>= 1.45x heavy drop or 1.25x heavy impact) while moving without rolling.
				const bool hasStumble = (_landStumbleClips[0] >= 0);
				const bool extremeDrop =
					(dropM >= heavyDropThresh * a_cfg.stumbleDropMultiplier) ||
					(impactSpd >= heavySpdThresh * a_cfg.stumbleImpactMultiplier);
				if (hasStumble && !a_predictivePreLand && extremeDrop && !a_in.isSneaking && a_in.actualSpeedXY >= 1.8f) {
					a_outHeavy = true;
					a_outStumble = true;
					a_outGait = 2u;
					return SelectBestFootClip(a_db, _landStumbleClips, a_in, a_leadFrames, /*a_isLanding=*/true);
				}

				const auto& tbl = a_outHeavy ? _landHeavyClips : _landLightClips;
				const std::int32_t primary = SelectBestFootClip(a_db, tbl[a_outGait], a_in, a_leadFrames, /*a_isLanding=*/true);
				return (primary >= 0) ? primary : SelectBestFootClip(a_db, _landLightClips[a_outGait], a_in, a_leadFrames, /*a_isLanding=*/true);
			};

			const auto enterLanding = [&](bool a_predictivePreLand) noexcept {
				bool isHeavy = false;
				bool isRoll = false;
				bool isStumble = false;
				std::uint8_t gait = 0;
				const std::uint32_t leadFrames = a_predictivePreLand ? a_cfg.preLandLeadFrames : 0u;
				const std::int32_t clip = selectLandingClip(a_predictivePreLand, isHeavy, isRoll, isStumble, gait, leadFrames);
				_landingIsHeavy = isHeavy;
				_landingIsRoll = isRoll;
				_landingIsStumble = isStumble;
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
					out.isLandingRoll = isRoll;
					out.isLandingStumble = isStumble;
					out.clipIndex = clip;
					out.playRate = isRoll
						? std::clamp(ComputeLandPlayRate(_effectiveGravityG, false) * 1.06f, 0.92f, 1.18f)
						: ComputeLandPlayRate(_effectiveGravityG, isHeavy);
					if (!alreadyInPreLand) {
						out.switchedClip = true;
						out.entryTimeSec = ComputeEntryTimeSec(a_db, clip, 0u);
						out.blendDurationSec = isRoll ? 0.12f : 0.17f;  // Crisp dive-in for roll, cushioned for squat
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
					enterStepOffOrFall(/*a_forceFallLoop=*/false);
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
				// and iSyncJumpState lags 2 frames / 35 ms behind physical ground contact!):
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
					enterLanding(/*a_predictivePreLand=*/false);
				} else if (a_cfg.enablePredictivePreLand &&
				           _airTimeSec >= 0.16f &&
				           _smoothedVz <= -a_cfg.preLandMinFallSpeedMps &&
				           a_in.hasGroundDistance &&
				           a_in.groundDistanceM > 0.04f &&
				           a_in.groundDistanceM <= a_cfg.preLandMaxDistM &&
				           (a_in.groundDistanceM / std::max(0.5f, -_smoothedVz)) <= a_cfg.preLandMaxTtiSec) {
					enterLanding(/*a_predictivePreLand=*/true);
				} else if (_phase != AirbornePhase::kFallLoop) {
					const float rem = currentClipRemainingSec();
					// GASP Jump_F_Start_* clips include ~2.0-2.2s of smooth launch -> apex -> fall, so keep
					// normal 1G jumps (~1.15s) in one continuous unbroken clip without splicing a brief FallLoop!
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
					// False pre-land near a ledge edge — resume FallLoop cleanly!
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
				out.isLandingRoll = _landingIsRoll;
				out.isLandingStumble = _landingIsStumble;
				out.clipIndex = _activeClip;
				out.playRate = _landingIsRoll
					? std::clamp(ComputeLandPlayRate(_effectiveGravityG, false) * 1.06f, 0.92f, 1.18f)
					: ComputeLandPlayRate(_effectiveGravityG, _landingIsHeavy);

				// Immediate bunny-hop / re-jump out of landing (allow jump-cancel out of roll once back on feet ~0.60s).
				const float minJumpCancelSec = _landingIsRoll ? 0.60f : 0.05f;
				if (nativeJumpStart && _landingTimeSec >= minJumpCancelSec) {
					enterJumpStart();
					break;
				}
				// Fell off another ledge mid-landing!
				if ((nativeJumpFall || safeSustainedFall) && _landingTimeSec >= 0.12f) {
					enterStepOffOrFall(/*a_forceFallLoop=*/false);
					break;
				}

				const bool standLand = (_landingGait == 0);
				float holdSec = _landingIsRoll
					? a_cfg.rollHoldSec
					: (_landingIsStumble
						? a_cfg.stumbleHoldSec
						: (_landingIsHeavy
							? (standLand ? a_cfg.heavyLandStandHoldSec : a_cfg.heavyLandMoveHoldSec)
							: (standLand ? a_cfg.lightLandStandHoldSec : a_cfg.lightLandMoveHoldSec)));
				if (!_landingIsRoll && !_landingIsStumble) {
					if (standLand && a_in.hasMoveIntent) {
						holdSec = _landingIsHeavy ? a_cfg.heavyLandStandMoveExitSec : a_cfg.lightLandStandMoveExitSec;
					} else if (!standLand && a_in.inReversal) {
						// Finish the 0.17s touchdown blend and start rising before handing off into Turn_180
						// (SmoothMover already begins smooth deceleration from touchdown frame 0!).
						holdSec = _landingIsHeavy ? 0.32f : 0.24f;
					} else if (!standLand && !a_in.hasMoveIntent && a_in.actualSpeedXY < 0.45f) {
						// Player released WASD on landing and SmoothMover already braked to near-stop:
						// hand off cleanly to Stop/Idle instead of striding in place for the full moving hold.
						holdSec = _landingIsHeavy ? 0.30f : 0.22f;
					}
				}

				const float rem = currentClipRemainingSec();
				const bool crouchExit = a_in.isSneaking && (!_landingIsRoll || _landingTimeSec >= 0.72f);
				if (_landingTimeSec >= holdSec || rem <= 0.12f || crouchExit) {
					_phase = AirbornePhase::kGrounded;
					_activeClip = -1;
					_landingIsRoll = false;
					_landingIsStumble = false;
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

		void ClearCatalog() noexcept
		{
			for (auto& row : _startClips) row = { -1, -1 };
			for (auto& row : _stepOffClips) row = { -1, -1 };
			for (auto& row : _landLightClips) row = { -1, -1 };
			for (auto& row : _landHeavyClips) row = { -1, -1 };
			_landRollClips = { -1, -1 };
			_landStumbleClips = { -1, -1 };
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
			// while landing cleanly into Stand when the player neutralized or reversed momentum to low speed mid-air!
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
			if (c.jumpKind == Matching::JumpClipKind::kLandRoll ||
			    c.jumpKind == Matching::JumpClipKind::kLandStumble) {
				// UE 5.8 Land_Roll / Land_Stumble carry 0..29 airborne lead-in frames; exact ground impact is f=29!
				const std::uint32_t impactF = (c.hasBakedEntryWindow && c.entryEndFrame > 1u)
					? (c.entryEndFrame - 1u)
					: 29u;
				frame = (impactF > a_leadFramesBeforeWindow) ? (impactF - a_leadFramesBeforeWindow) : 0u;
			} else if (c.hasBakedEntryWindow) {
				frame = (c.entryStartFrame > a_leadFramesBeforeWindow)
					? (c.entryStartFrame - a_leadFramesBeforeWindow)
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
		// 70-95 cm scissor-leg cross-swaps across sprint takeoffs, ledge step-offs, and moving landings!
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
					// a low trailing foot isn't swapped with a high tucked knee across the touchdown blend!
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
		std::array<std::array<std::int32_t, 2>, 4> _startClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _stepOffClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _landLightClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> _landHeavyClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::int32_t, 2>                _landRollClips{ -1, -1 };
		std::array<std::int32_t, 2>                _landStumbleClips{ -1, -1 };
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
		bool                    _landingIsRoll = false;
		bool                    _landingIsStumble = false;
		std::uint8_t            _landingGait = 0;
		float                   _peakZ = 0.0f;
		float                   _minVz = 0.0f;
		bool                    _reachedApex = false;
		bool                    _hasPrevZ = false;
		float                   _prevZ = 0.0f;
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
