#pragma once

// Choose jump, ledge, fall, landing and slide clips using gravity and ground contact.
//
// Designed to pair with Starfield's native 1.16.244.0 animation graph variables:
//   - iSyncJumpState   (0=JumpLand, 1=JumpStart, 2=JumpFall, 3=JumpBoost)
//   - fGravityScale    (Actor::GetGravityScale() in Earth G's; <= 0.0 = Zero-G)
//   - bInJumpState, bIsTouchingGround, bIsInAir, bIsLanding
//   - bIsMantling, iSyncGravity, iState, bIsInCover
//
// Starfield controls boost, mantling, zero-G, swimming, ladders, cover and slides.
// Boosts and slides are ours in first person, where Starfield does not animate the body.

#include "Matching/MotionDatabase.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalMath.h"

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
		kSlide,  // On the ground, but no foot takes a step.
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
		kNativeJump,
		kEvade,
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

	// The player keeps one choice across weapon banks. A native landing can
	// occupy several graph frames, but its touchdown edge must fire only once.
	struct JumpHandoff
	{
		bool active = false;
		bool native = false;
		bool landed = false;
		// Starfield blends each boost pulse into its own directional fall. Taking the pose back
		// between pulses would swap owners on every tap, so a boosted flight stays native until touchdown.
		bool boosted = false;

		bool Update(bool animations, bool airborne, bool grounded, bool landing, bool& touchdown) noexcept
		{
			touchdown = false;
			if (airborne && (!active || landed)) {
				active = true;
				native = !animations;
				landed = false;
			}
			if (!active) return false;
			if (!airborne && grounded && !landed) {
				landed = true;
				touchdown = native;
			} else if (landed && !airborne && !landing && grounded) {
				*this = {};
			}
			return native;
		}
	};

	struct AirborneInput
	{
		bool         jumpAnimations = true;
		bool         firstPersonPose = false;  // Starfield leaves this body unanimated, so a jump, boost or slide handed back has no pose.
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
		bool         isEvading = false;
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
		bool                boosted = false;            // From the first boost pulse to touchdown, whoever owns the pose
		bool                ownsPose = false;           // true while driving JumpStart/StepOff/FallLoop/PreLand/Landing/Slide
		bool                isAirbornePose = false;     // true in JumpStart/StepOff/FallLoop/PreLand/Slide (FootLockIK & SmoothMover OFF)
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
			// Starfield's camera is down in 0.31 s, Epic's body in 0.40.
			float slidePlayRate = 1.25f;
		};

		[[nodiscard]] static const char* YieldReasonName(AirborneYieldReason reason) noexcept
		{
			switch (reason) {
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
			case AirborneYieldReason::kNativeJump:          return "nativeJump";
			case AirborneYieldReason::kEvade:                return "evade";
			default:                                         return "none";
			}
		}

		[[nodiscard]] static const char* PhaseName(AirbornePhase phase) noexcept
		{
			switch (phase) {
			case AirbornePhase::kGrounded:  return "GROUNDED";
			case AirbornePhase::kJumpStart: return "JUMP_START";
			case AirbornePhase::kStepOff:   return "STEP_OFF";
			case AirbornePhase::kFallLoop:  return "FALL_LOOP";
			case AirbornePhase::kPreLand:   return "PRE_LAND";
			case AirbornePhase::kLanding:   return "LANDING";
			case AirbornePhase::kSlide:     return "SLIDE";
			default:                        return "UNKNOWN";
			}
		}

		// Gravity scaling curves (1.0 = Earth 1G, 0.16 = Luna, 2.0 = High-G).
		[[nodiscard]] static float ComputeAirPlayRate(float gravityG) noexcept
		{
			const float g = std::clamp(gravityG, 0.10f, 3.0f);
			return std::clamp(std::pow(g, 0.30f), 0.58f, 1.28f);
		}

		[[nodiscard]] static float ComputeTakeoffPlayRate(float gravityG) noexcept
		{
			const float g = std::clamp(gravityG, 0.10f, 3.0f);
			return std::clamp(std::pow(g, 0.22f), 0.72f, 1.22f);
		}

		[[nodiscard]] static float ComputeLandPlayRate(float gravityG, bool heavy) noexcept
		{
			const float g = std::clamp(gravityG, 0.10f, 3.0f);
			const float base = std::clamp(std::pow(g, 0.15f), 0.84f, 1.12f);
			return heavy ? std::clamp(base * 0.96f, 0.82f, 1.10f) : base;
		}

		[[nodiscard]] static float ComputeHeavyImpactSpeedThresh(float gravityG, const Config& cfg = {}) noexcept
		{
			const float g = std::clamp(gravityG, 0.10f, 3.0f);
			return std::clamp(cfg.baseHeavyImpactSpeedMps / std::pow(g, 0.25f), 7.5f, 12.5f);
		}

		[[nodiscard]] static float ComputeHeavyFallDropThresh(float gravityG, const Config& cfg = {}) noexcept
		{
			const float g = std::clamp(gravityG, 0.10f, 3.0f);
			return std::clamp(cfg.baseHeavyFallDropM / std::pow(g, 0.35f), 2.4f, 6.8f);
		}

		void Configure(const Matching::MotionDatabase& db) noexcept
		{
			ClearCatalog();
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				const auto& c = db.clips[i];
				if (!c.isJump) {
					continue;
				}
				const auto idx = static_cast<std::int32_t>(i);
				const std::size_t g = std::min<std::size_t>(c.jumpTargetGait, 3u);
				const std::size_t f = (c.jumpFootSide > 0) ? 1u : 0u;

				// Directional launches have no gait token. Keep them out of
				// the forward stand pair and the nearest-gait fill below.
				const auto dir = c.jumpDirection;
				if (dir != Direction::kForward) {
					auto& slots = m_directional[static_cast<std::size_t>(dir)];
					if (c.jumpKind == Matching::JumpClipKind::kStart) {
						slots.start[f] = idx;
					} else if (c.jumpKind == Matching::JumpClipKind::kLandLight) {
						slots.light[g][f] = idx;
					} else if (c.jumpKind == Matching::JumpClipKind::kLandHeavy) {
						slots.heavy[g][f] = idx;
					} else {
						continue;
					}
					++m_jumpClipCount;
					m_hasDirections = true;
					continue;
				}

				switch (c.jumpKind) {
				case Matching::JumpClipKind::kStart:
					m_startClips[g][f] = idx;
					++m_jumpClipCount;
					break;
				case Matching::JumpClipKind::kStepOff:
					m_stepOffClips[g][f] = idx;
					++m_jumpClipCount;
					break;
				case Matching::JumpClipKind::kFallLoop:
					m_fallLoopClip = idx;
					++m_jumpClipCount;
					break;
				case Matching::JumpClipKind::kLandLight:
					m_landLightClips[g][f] = idx;
					++m_jumpClipCount;
					break;
				case Matching::JumpClipKind::kLandHeavy:
					m_landHeavyClips[g][f] = idx;
					++m_jumpClipCount;
					break;
				case Matching::JumpClipKind::kSlide:
					m_slideClips[f] = idx;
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
			fillTable(m_startClips);
			fillTable(m_stepOffClips);
			fillTable(m_landLightClips);
			fillTable(m_landHeavyClips);

			m_configured = (m_fallLoopClip >= 0 && m_startClips[0][0] >= 0 && m_landLightClips[0][0] >= 0);
			Reset();
		}

		[[nodiscard]] bool IsConfigured() const noexcept { return m_configured; }
		[[nodiscard]] std::uint32_t JumpClipCount() const noexcept { return m_jumpClipCount; }
		[[nodiscard]] AirbornePhase Phase() const noexcept { return m_phase; }
		[[nodiscard]] float EffectiveGravityG() const noexcept { return m_effectiveGravityG; }
		[[nodiscard]] bool IsAirborneOrLanding() const noexcept { return m_phase != AirbornePhase::kGrounded; }

		void Reset() noexcept
		{
			m_phase = AirbornePhase::kGrounded;
			m_activeClip = -1;
			m_jumpTravel = {};
			m_airTimeSec = 0.0f;
			m_preLandTimeSec = 0.0f;
			m_landingTimeSec = 0.0f;
			m_landingIsHeavy = false;
			m_lowStepOffLand = false;
			m_fallLoopGroundConfirmSec = 0.0f;
			m_lastFallLoopFastExitSec = -10.0;
			m_landingGait = 0;
			m_landingStepSec = 0.0f;
			m_peakZ = 0.0f;
			m_minVz = 0.0f;
			m_reachedApex = false;
			m_hasPrevZ = false;
			m_prevZ = 0.0f;
			m_lastUpdateSec = -1.0;
			m_smoothedVz = 0.0f;
			m_prevSmoothedVz = 0.0f;
			m_prevInJumpState = false;
			m_measuredGravityG = 1.0f;
			m_effectiveGravityG = 1.0f;
			m_wasYieldedAirborne = false;
			m_yieldedPeakZ = 0.0f;
			m_yieldedMinVz = 0.0f;
			m_handoff = {};
			m_zHistHead = 0;
			m_zHistCount = 0;
		}

		// Soft reset when yielding to vanilla (preserves Z history & gravity estimate so re-entry
		// right after a boostpack pulse or brief pause stays smooth).
		// Pass preserveYieldedKinematics=true when the yield came from an airborne ability
		// (boostpack / Grav Dash / Glide) so touchdown still triggers cushioned GASP Landing.
		void OnYielded(bool preserveYieldedKinematics = false) noexcept
		{
			m_phase = AirbornePhase::kGrounded;
			m_activeClip = -1;
			m_jumpTravel = {};
			m_airTimeSec = 0.0f;
			m_preLandTimeSec = 0.0f;
			m_landingTimeSec = 0.0f;
			m_landingIsHeavy = false;
			m_lowStepOffLand = false;
			m_fallLoopGroundConfirmSec = 0.0f;
			m_lastFallLoopFastExitSec = -10.0;
			m_reachedApex = false;
			m_minVz = 0.0f;
			if (!preserveYieldedKinematics) {
				m_wasYieldedAirborne = false;
				m_yieldedPeakZ = 0.0f;
				m_yieldedMinVz = 0.0f;
				// Clear pre-yield Z & vertical velocity so resuming after a 1-2s mantle / Parkour
				// traversal never divides the whole climb/drop by a single frame dt.
				m_hasPrevZ = false;
				m_lastUpdateSec = -1.0;
				m_smoothedVz = 0.0f;
				m_prevSmoothedVz = 0.0f;
				m_zHistCount = 0;
			}
		}

		[[nodiscard]] AirborneStepResult Update(
			const Matching::MotionDatabase& db,
			const AirborneInput&            in,
			std::int32_t                    currentClip,
			float                           currentLocalTimeSec,
			const Config&                   cfg = {},
			JumpHandoff*                    sharedHandoff = nullptr) noexcept
		{
			AirborneStepResult out{};
			auto& handoff = sharedHandoff ? *sharedHandoff : m_handoff;
			const float dt = std::clamp(in.dt, 0.001f, 0.1f);

			// 1. Update vertical kinematics & rolling Z history (always runs, even when yielding).
			float prevSmoothedVz = m_smoothedVz;
			float rawVz = 0.0f;
			const bool timeGap =
				(m_lastUpdateSec >= 0.0) &&
				((in.nowSec - m_lastUpdateSec) > 0.15 || (in.nowSec - m_lastUpdateSec) < -0.05);
			if (m_hasPrevZ && !timeGap) {
				const float dz = in.capsuleZ - m_prevZ;
				if (std::abs(dz) > 3.5f) {
					// Teleport / cell load guard.
					m_zHistCount = 0;
					m_smoothedVz = 0.0f;
					m_prevSmoothedVz = 0.0f;
					prevSmoothedVz = 0.0f;
					m_peakZ = in.capsuleZ;
				} else {
					rawVz = dz / dt;
					// Ignore discrete 1-frame Havok stair step-ups (+35cm -> +25 m/s) and down-snaps
					// (-45cm -> -32 m/s) while grounded so geometric step snaps never spike m_smoothedVz
					// into +13 m/s STEP_OFF or -6 m/s JUMP_START artifacts.
					if (m_phase == AirbornePhase::kGrounded && std::abs(rawVz) > 10.0f) {
						rawVz = 0.0f;
					} else {
						rawVz = std::clamp(rawVz, -28.0f, 20.0f);
					}
					const float alpha = 1.0f - std::exp(-dt / 0.025f);
					m_smoothedVz += (rawVz - m_smoothedVz) * alpha;
				}
			} else {
				m_zHistCount = 0;
				m_smoothedVz = 0.0f;
				m_prevSmoothedVz = 0.0f;
				prevSmoothedVz = 0.0f;
				m_peakZ = in.capsuleZ;
			}
			m_prevZ = in.capsuleZ;
			m_lastUpdateSec = in.nowSec;
			m_hasPrevZ = true;
			m_prevSmoothedVz = prevSmoothedVz;

			const bool sustainedFallDrop = UpdateZHistoryAndCheckFall(in.nowSec, in.capsuleZ, cfg);

			// Update effective gravity (native fGravityScale primary; freefall physics dvz/dt fallback).
			const bool inActiveAir = (m_phase == AirbornePhase::kJumpStart ||
			                          m_phase == AirbornePhase::kStepOff ||
			                          m_phase == AirbornePhase::kFallLoop ||
			                          m_phase == AirbornePhase::kPreLand);
			const bool nativeBoost = in.hasSyncJumpState && (in.syncJumpState == 3);
			if (inActiveAir && !nativeBoost && m_airTimeSec >= 0.12f && m_smoothedVz < -0.4f) {
				const float accelZ = (m_smoothedVz - prevSmoothedVz) / dt;
				if (accelZ < -0.6f && accelZ > -35.0f) {
					const float sampleG = std::clamp(-accelZ / 9.81f, 0.10f, 3.0f);
					const float gAlpha = 1.0f - std::exp(-dt / 0.18f);
					m_measuredGravityG += (sampleG - m_measuredGravityG) * gAlpha;
				}
			}
			const bool hasGravity = in.hasGravityScale && std::isfinite(in.nativeGravityScale);
			const bool zeroG = in.isZeroG || (hasGravity && in.nativeGravityScale <= 0.02f);
			if (zeroG) {
				m_effectiveGravityG = 0.0f;
			} else if (hasGravity) {
				m_effectiveGravityG = std::clamp(in.nativeGravityScale, 0.10f, 3.0f);
			} else {
				m_effectiveGravityG = m_measuredGravityG;
			}

			out.effectiveGravityG = m_effectiveGravityG;
			out.verticalVelMps = m_smoothedVz;

			// Track height and descent even during an external handoff so touchdown
			// can end a boosted flight. Prefer iSyncJumpState when available. The graph
			// booleans can still report ground contact during takeoff or free fall.
			bool nativeJumpStart = false;
			bool nativeJumpFall = false;
			bool nativeTouchdown = false;
			if (in.hasSyncJumpState) {
				nativeJumpStart = (in.syncJumpState == 1);
				nativeJumpFall = (in.syncJumpState == 2);
				nativeTouchdown = (in.syncJumpState == 0);
			} else {
				nativeJumpStart = in.inJumpState && !m_prevInJumpState &&
				                  (m_smoothedVz > 0.8f || rawVz > 0.8f || in.jumpPressed);
				nativeJumpFall = (in.inJumpState || in.isInAir) &&
				                 (!in.hasIsTouchingGround || !in.isTouchingGround);
				nativeTouchdown = in.isLandingGraph ||
				                  (!in.inJumpState && !in.isInAir &&
				                   (!in.hasIsTouchingGround || in.isTouchingGround));
			}
			// Never trigger a false STEP_OFF when sprinting down steep ramps/stairs: require either
			// native airborne state OR verified air clearance above terrain (> 55 cm).
			const bool safeSustainedFall =
				sustainedFallDrop &&
				!in.hasSyncJumpState &&
				(!in.hasGroundDistance || in.groundDistanceM >= cfg.rampSafeMinGroundDistM);
			const bool anyAirborneSignal = nativeJumpStart || nativeJumpFall || safeSustainedFall;

			// 3. Check hard-yield predicates (states that Starfield / external mods must own natively).
			bool moddedBoost = false;
			if (inActiveAir && m_airTimeSec >= cfg.moddedBoostMinAirSec) {
				const float dvz = m_smoothedVz - prevSmoothedVz;
				if (dvz >= cfg.moddedBoostDeltaVzMps && m_smoothedVz > 0.5f) {
					moddedBoost = true;
				} else if (m_reachedApex && m_smoothedVz >= cfg.moddedBoostPostApexVzMps) {
					moddedBoost = true;
				}
			}
			const bool thrust = nativeBoost || moddedBoost;
			const auto fellWhileYielded = [&]() noexcept {
				const float dropM = std::max(0.0f, m_yieldedPeakZ - in.capsuleZ);
				const float impactSpd = std::max(-m_yieldedMinVz, -m_smoothedVz);
				return m_wasYieldedAirborne && (dropM >= 0.35f || impactSpd >= 1.8f);
			};
			// iSyncJumpState can trail floor contact by two frames. End a real fall on contact so
			// its landing compresses on time. Skimming a ledge keeps the flight native.
			const bool boostContact =
				in.hasGroundDistance && in.groundDistanceM <= 0.12f && m_smoothedVz <= 0.4f && fellWhileYielded();
			const bool boostLanded = handoff.boosted && !thrust && (nativeTouchdown || boostContact);
			const bool boosted = thrust || (handoff.boosted && !boostLanded);
			handoff.boosted = boosted;
			// Measure the drop from where thrust stopped the fall, so a cushioned cliff drop lands Light.
			// A modded jetpack has no graph state, but climbing again shows the same thing.
			const bool fallArrested = (nativeBoost && m_smoothedVz > -0.5f) || m_smoothedVz > 0.5f;

			const bool ownsSlide = in.firstPersonPose && (m_slideClips[0] >= 0 || m_slideClips[1] >= 0);
			AirborneYieldReason yieldReason = AirborneYieldReason::kNone;
			if (zeroG)                               yieldReason = AirborneYieldReason::kZeroG;
			else if (in.isSwimming)                   yieldReason = AirborneYieldReason::kSwimming;
			else if (in.isClimbingLadder)             yieldReason = AirborneYieldReason::kLadder;
			else if (in.isMantling)                   yieldReason = AirborneYieldReason::kMantling;
			else if (in.isInCover)                    yieldReason = AirborneYieldReason::kCover;
			else if (in.isEvading)                    yieldReason = AirborneYieldReason::kEvade;
			else if (in.isSliding && !ownsSlide)      yieldReason = AirborneYieldReason::kSlide;
			else if (in.isGravDashing)                yieldReason = AirborneYieldReason::kGravDash;
			else if (in.isExternalGlide)              yieldReason = AirborneYieldReason::kExternalGlide;
			else if (in.firstPersonPose)              yieldReason = AirborneYieldReason::kNone;
			else if (moddedBoost)                       yieldReason = AirborneYieldReason::kModdedJetpack;
			else if (boosted)                           yieldReason = AirborneYieldReason::kBoostPack;

			// Native traversal and external leases retain priority. A boost
			// during an ordinary jump must not change the selected landing.
			const bool boostYield =
				yieldReason == AirborneYieldReason::kBoostPack || yieldReason == AirborneYieldReason::kModdedJetpack;
			out.boosted = boosted && (boostYield || yieldReason == AirborneYieldReason::kNone);
			if (in.externalYieldAirborne || (yieldReason != AirborneYieldReason::kNone && !boostYield)) {
				handoff = {};
			} else if (handoff.Update(in.jumpAnimations || in.firstPersonPose, anyAirborneSignal || boosted,
				nativeTouchdown, in.isLandingGraph, out.justTouchedDown) && !boosted && !in.firstPersonPose) {
				yieldReason = AirborneYieldReason::kNativeJump;
			}

			if (yieldReason != AirborneYieldReason::kNone) {
				const bool trackAerialYield =
					(boostYield ||
					 yieldReason == AirborneYieldReason::kGravDash ||
					 yieldReason == AirborneYieldReason::kExternalGlide);
				if (trackAerialYield) {
					const bool offGround =
						boosted || in.isExternalGlide || anyAirborneSignal ||
						in.isInAir || (in.hasGroundDistance && in.groundDistanceM > 0.25f) ||
						m_phase != AirbornePhase::kGrounded;
					if (offGround) {
						if (!m_wasYieldedAirborne) {
							m_yieldedPeakZ = (m_phase != AirbornePhase::kGrounded)
								? std::max(m_peakZ, in.capsuleZ)
								: in.capsuleZ;
							m_yieldedMinVz = (m_phase != AirbornePhase::kGrounded)
								? std::min(m_minVz, m_smoothedVz)
								: std::min(0.0f, m_smoothedVz);
						} else if (fallArrested) {
							m_yieldedPeakZ = in.capsuleZ;
							m_yieldedMinVz = std::min(0.0f, m_smoothedVz);
						} else {
							m_yieldedPeakZ = std::max(m_yieldedPeakZ, in.capsuleZ);
							m_yieldedMinVz = std::min(m_yieldedMinVz, m_smoothedVz);
						}
						m_wasYieldedAirborne = true;
					}
					OnYielded(/*preserveYieldedKinematics=*/true);
				} else {
					OnYielded(/*preserveYieldedKinematics=*/false);
				}
				m_prevInJumpState = in.inJumpState;
				out.yieldReason = yieldReason;
				out.shouldYieldToVanilla = true;
				out.phase = AirbornePhase::kGrounded;
				return out;
			}

			m_prevInJumpState = in.inJumpState;

			if (!m_configured || in.externalYieldAirborne) {
				if (anyAirborneSignal || m_phase != AirbornePhase::kGrounded) {
					OnYielded(/*preserveYieldedKinematics=*/false);
					out.yieldReason = in.externalYieldAirborne
						? AirborneYieldReason::kExternalLease
						: AirborneYieldReason::kUnconfiguredAirborne;
					out.shouldYieldToVanilla = true;
				}
				return out;
			}

			const auto currentClipRemainingSec = [&]() noexcept -> float {
				if (currentClip < 0 || static_cast<std::size_t>(currentClip) >= db.clips.size()) {
					return 0.0f;
				}
				return std::max(0.0f, db.clips[static_cast<std::size_t>(currentClip)].DurationSec() - currentLocalTimeSec);
			};

			// Preserve the last real trajectory for a jump braked to a stand.
			// Step-offs, external handoffs and released leases do not inherit it.
			if (!in.travel.enabled || timeGap) {
				m_jumpTravel = {};
			} else if (m_jumpTravel.active) {
				m_jumpTravel.Track(in.travel);
			}

			const auto enterJumpStart = [&]() noexcept {
				const std::uint8_t gait = SelectAirGait(in);
				m_jumpTravel = {};
				if (m_hasDirections && in.travel.enabled) {
					m_jumpTravel.Begin(in.travel);
				}
				const auto dir = m_jumpTravel.Transition(in.travel);
				const auto& starts = m_directional[static_cast<std::size_t>(dir)].start;
				const auto& pair = (starts[0] >= 0 || starts[1] >= 0) ? starts : m_startClips[gait];
				const std::int32_t clip = SelectBestFootClip(db, pair, in, 0u);
				m_phase = AirbornePhase::kJumpStart;
				m_activeClip = clip;
				m_airTimeSec = 0.0f;
				m_preLandTimeSec = 0.0f;
				m_landingTimeSec = 0.0f;
				m_landingIsHeavy = false;
				m_lowStepOffLand = false;
				m_fallLoopGroundConfirmSec = 0.0f;
				m_peakZ = in.capsuleZ;
				// Never carry pre-takeoff downhill/step-snap velocity into jump impact tracking.
				m_minVz = 0.0f;
				m_reachedApex = false;

				out.switchedClip = true;
				out.isHeavyLanding = false;
				out.clipIndex = clip;
				out.entryTimeSec = ComputeEntryTimeSec(db, clip, 0u);
				out.blendDurationSec = 0.15f;  // Matches UE 5.8 GASP Get_MMBlendTime (0.15s takeoff)
				out.playRate = ComputeTakeoffPlayRate(m_effectiveGravityG);
			};

			const auto enterStepOffOrFall = [&](bool forceFallLoop) noexcept {
				m_jumpTravel = {};
				const bool fromAerialYield = m_wasYieldedAirborne;
				m_airTimeSec = fromAerialYield ? cfg.minAirTimeBeforeLandSec : 0.0f;
				m_preLandTimeSec = 0.0f;
				m_landingTimeSec = 0.0f;
				m_landingIsHeavy = false;
				m_lowStepOffLand = false;
				m_fallLoopGroundConfirmSec = 0.0f;
				m_peakZ = fromAerialYield ? std::max(m_yieldedPeakZ, in.capsuleZ) : in.capsuleZ;
				m_minVz = fromAerialYield
					? std::min(m_yieldedMinVz, m_smoothedVz)
					: std::clamp(m_smoothedVz, -3.0f, 0.0f);
				m_wasYieldedAirborne = false;
				m_reachedApex = true;
				out.isHeavyLanding = false;

				if (forceFallLoop || fromAerialYield || in.enteringFromYield || in.actualSpeedXY < 0.55f || m_stepOffClips[1][0] < 0) {
					m_phase = AirbornePhase::kFallLoop;
					m_activeClip = m_fallLoopClip;
					out.switchedClip = true;
					out.clipIndex = m_fallLoopClip;
					out.entryTimeSec = 0.0f;
					out.blendDurationSec = in.enteringFromYield ? 0.16f : 0.22f;
					out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
				} else {
					const std::uint8_t gait = (in.actualSpeedXY >= 2.35f) ? 2u : 1u;
					const std::int32_t clip = SelectBestFootClip(db, m_stepOffClips[gait], in, 0u);
					m_phase = AirbornePhase::kStepOff;
					m_activeClip = clip;
					out.switchedClip = true;
					out.clipIndex = clip;
					out.entryTimeSec = ComputeEntryTimeSec(db, clip, 0u);
					out.blendDurationSec = 0.14f;
					out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
				}
			};

			const auto enterFallLoop = [&]() noexcept {
				m_phase = AirbornePhase::kFallLoop;
				m_activeClip = m_fallLoopClip;
				m_preLandTimeSec = 0.0f;
				out.switchedClip = true;
				out.clipIndex = m_fallLoopClip;
				out.entryTimeSec = 0.0f;
				out.blendDurationSec = 0.35f;
				out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
			};

			const auto selectLandingClip = [&](
				bool&         outHeavy,
				std::uint8_t& outGait,
				std::uint32_t leadFrames) noexcept -> std::int32_t {
				const float impactSpd = std::max(-m_minVz, -m_smoothedVz);
				const float dropM = std::max(0.0f, m_peakZ - in.capsuleZ);
				const float heavySpdThresh = ComputeHeavyImpactSpeedThresh(m_effectiveGravityG, cfg);
				const float heavyDropThresh = ComputeHeavyFallDropThresh(m_effectiveGravityG, cfg);
				outHeavy = (impactSpd >= heavySpdThresh) || (dropM >= heavyDropThresh);
				outGait = SelectLandGait(in);

				auto dir = m_jumpTravel.Transition(in.travel);
				if (outGait == 1u && (dir == Direction::kLeft || dir == Direction::kRight) &&
					in.hasMoveIntent && Movement::HasActiveMoveInput(std::hypot(in.travel.moveX, in.travel.moveY))) {
					// A held stick finishes turning the body before the feet take weight.
					// A sideways step would swing round with it and skate.
					dir = Direction::kForward;
				}
				if (dir != Direction::kForward) {
					const auto& slots = m_directional[static_cast<std::size_t>(dir)];
					const auto& lands = outHeavy ? slots.heavy : slots.light;
					// Moving side/back landings have one take per gait. Run is
					// the fastest authored exit. Never turn a missing moving
					// clip into a stand landing or downgrade a heavy impact.
					const auto& pair = lands[std::min<std::size_t>(outGait, 2u)];
					const auto idx = SelectBestFootClip(db, pair, in, leadFrames, true);
					if (idx >= 0) return idx;
				}
				const auto& tbl = outHeavy ? m_landHeavyClips : m_landLightClips;
				const std::int32_t primary = SelectBestFootClip(db, tbl[outGait], in, leadFrames, /*isLanding=*/true);
				return (primary >= 0) ? primary : SelectBestFootClip(db, m_landLightClips[outGait], in, leadFrames, /*isLanding=*/true);
			};

			const auto enterLanding = [&](bool predictivePreLand, bool lowStepOff = false) noexcept {
				bool isHeavy = false;
				std::uint8_t gait = 0;
				const std::uint32_t leadFrames = predictivePreLand ? cfg.preLandLeadFrames : 0u;
				const std::int32_t clip = selectLandingClip(isHeavy, gait, leadFrames);
				m_landingIsHeavy = isHeavy;
				m_lowStepOffLand = !predictivePreLand && lowStepOff && !isHeavy;
				m_landingGait = gait;
				m_landingStepSec = (gait == 1u && in.travel.enabled)
					? ForwardStepSec(db, clip, isHeavy ? cfg.heavyLandMoveHoldSec : cfg.lightLandMoveHoldSec)
					: 0.0f;
				m_activeClip = clip;

				if (predictivePreLand) {
					m_phase = AirbornePhase::kPreLand;
					m_preLandTimeSec = 0.0f;
					out.switchedClip = true;
					out.clipIndex = clip;
					out.entryTimeSec = ComputeEntryTimeSec(db, clip, cfg.preLandLeadFrames);
					out.blendDurationSec = 0.10f;
					out.playRate = ComputeLandPlayRate(m_effectiveGravityG, isHeavy);
				} else {
					const bool alreadyInPreLand = (m_phase == AirbornePhase::kPreLand && currentClip == clip);
					m_phase = AirbornePhase::kLanding;
					m_landingTimeSec = 0.0f;
					out.justTouchedDown = true;
					out.isHeavyLanding = isHeavy;
					out.clipIndex = clip;
					out.playRate = ComputeLandPlayRate(m_effectiveGravityG, isHeavy);
					if (!alreadyInPreLand) {
						out.switchedClip = true;
						out.entryTimeSec = ComputeEntryTimeSec(db, clip, 0u);
						out.blendDurationSec = m_lowStepOffLand ? 0.22f : 0.17f;
					}
				}
			};

			if (in.isSliding) {
				if (m_phase != AirbornePhase::kSlide) {
					OnYielded();  // A slide ends whatever came before it.
					m_phase = AirbornePhase::kSlide;
					m_activeClip = SelectBestFootClip(db, m_slideClips, in, 0u);
					const auto& clip = db.clips[static_cast<std::size_t>(m_activeClip)];
					out.switchedClip = true;
					// The camera is down already if the view changed during the slide.
					out.entryTimeSec = in.enteringFromYield ? SlideBottomSec(clip) : ComputeEntryTimeSec(db, m_activeClip, 0u);
					out.blendDurationSec = 0.11f;
				}
				out.clipIndex = m_activeClip;
				out.playRate = cfg.slidePlayRate;
				out.phase = m_phase;
				out.ownsPose = out.isAirbornePose = true;
				return out;
			}

			// 4. Advance Airborne State Machine.
			switch (m_phase) {
			case AirbornePhase::kSlide:
				m_phase = AirbornePhase::kGrounded;
				m_activeClip = -1;
				out.justFinishedLanding = true;
				[[fallthrough]];  // Into a jump or off a ledge.
			case AirbornePhase::kGrounded:
				if (nativeJumpStart) {
					m_wasYieldedAirborne = false;
					enterJumpStart();
				} else if (thrust) {
					enterStepOffOrFall(/*forceFallLoop=*/true);
				} else if (!boostLanded && (nativeJumpFall || safeSustainedFall)) {
					const bool recentFallLoopExit =
						(m_lastFallLoopFastExitSec > -1.0) &&
						((in.nowSec - m_lastFallLoopFastExitSec) >= 0.0) &&
						((in.nowSec - m_lastFallLoopFastExitSec) < 0.18);
					enterStepOffOrFall(/*forceFallLoop=*/recentFallLoopExit);
				} else if (m_wasYieldedAirborne) {
					if ((boostLanded || nativeTouchdown || in.isLandingGraph) && fellWhileYielded()) {
						m_peakZ = std::max(m_yieldedPeakZ, in.capsuleZ);
						m_minVz = std::min(m_yieldedMinVz, m_smoothedVz);
						enterLanding(/*predictivePreLand=*/false);
					}
					m_wasYieldedAirborne = false;
				}
				break;

			case AirbornePhase::kJumpStart:
			case AirbornePhase::kStepOff:
			case AirbornePhase::kFallLoop: {
				m_airTimeSec += dt;
				if (in.capsuleZ > m_peakZ) m_peakZ = in.capsuleZ;
				if (m_smoothedVz < m_minVz) m_minVz = m_smoothedVz;
				if (boosted && fallArrested) {
					m_peakZ = in.capsuleZ;
					m_minVz = std::min(0.0f, m_smoothedVz);
				}
				if (m_smoothedVz < -0.25f) m_reachedApex = true;

				// Never land while still climbing rapidly upward (protects against 1-frame graph sync jitter).
				const bool notRapidlyClimbing = (m_smoothedVz <= 1.2f);
				const bool minAirMet = (m_airTimeSec >= cfg.minAirTimeBeforeLandSec);
				// Catch touchdown on the exact impact frame (even when Havok steps 6-11 cm into the floor
				// and iSyncJumpState lags 2 frames / 35 ms behind physical ground contact):
				//   1. floorContactImpact: descending fast and capsule has already crossed the floor plane.
				//   2. rawArrestImpact: descending near ground (< 25 cm) and raw vertical velocity arrested/rebounded.
				const bool floorContactImpact =
					(m_airTimeSec >= 0.18f) &&
					(m_smoothedVz < -2.5f) &&
					in.hasGroundDistance &&
					(in.groundPenetrationM > 0.005f || in.groundDistanceM <= 0.02f);
				const bool rawArrestImpact =
					(m_airTimeSec >= 0.16f) &&
					(m_smoothedVz < -1.8f) &&
					(rawVz >= -0.5f) &&
					in.hasGroundDistance &&
					(in.groundDistanceM < 0.25f);
				const bool kinematicTouchdown =
					floorContactImpact || rawArrestImpact ||
					((m_airTimeSec >= 0.16f) &&
					 (prevSmoothedVz < -1.5f) &&
					 (m_smoothedVz > -0.35f) &&
					 in.hasGroundDistance &&
					 (in.groundDistanceM < 0.22f));

				if (thrust) {
					// Thrust near the floor stops the fall like a touchdown does. The jump clip's arc no longer fits either.
					if (m_phase != AirbornePhase::kFallLoop) {
						enterFallLoop();
					} else {
						out.clipIndex = m_fallLoopClip;
						out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
					}
					m_fallLoopGroundConfirmSec = 0.0f;
				} else if (minAirMet && notRapidlyClimbing && (nativeTouchdown || kinematicTouchdown)) {
					const float dropM = std::max(0.0f, m_peakZ - in.capsuleZ);
					const float impactSpd = std::max(-m_minVz, -m_smoothedVz);
					const bool isLowCurbStepOff =
						(m_phase == AirbornePhase::kStepOff ||
						 (m_phase == AirbornePhase::kFallLoop && m_airTimeSec < 0.45f)) &&
						(dropM < cfg.lowStepOffMaxDropM) &&
						(impactSpd < cfg.lowStepOffMaxImpactSpeedMps);
					const bool wantsFastGroundedExit =
						isLowCurbStepOff && (in.hasMoveIntent || in.actualSpeedXY >= 0.65f);
					if (wantsFastGroundedExit) {
						if (nativeTouchdown && !nativeJumpFall) {
							// Require ~2-3 consecutive grounded frames (~28 ms for kStepOff, 35 ms for kFallLoop)
							// so 1-frame ledge-lip / vault-rail js:2->0->2 skims never bounce STEP_OFF -> kGrounded
							// -> STEP_OFF or FALL_LOOP -> kGrounded -> STEP_OFF mid-air.
							const float reqConfirmSec = (m_phase == AirbornePhase::kFallLoop) ? 0.035f : 0.028f;
							const bool confirmReady = (m_fallLoopGroundConfirmSec >= reqConfirmSec);
							if (confirmReady) {
								if (m_phase == AirbornePhase::kFallLoop) {
									m_lastFallLoopFastExitSec = in.nowSec;
								}
								// Moving low-drop curb step-off: flow straight back into grounded locomotion
								// without a 0.40s landing squat (PelvisDynamics still absorbs the gentle dip).
								m_phase = AirbornePhase::kGrounded;
								m_activeClip = -1;
								m_lowStepOffLand = false;
								m_fallLoopGroundConfirmSec = 0.0f;
								out.justTouchedDown = true;
								out.justFinishedLanding = true;
							} else {
								m_fallLoopGroundConfirmSec += dt;
								out.clipIndex = (m_phase == AirbornePhase::kFallLoop) ? m_fallLoopClip : m_activeClip;
								out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
							}
						} else {
							// Transient kinematic arrest while Starfield's authoritative iSyncJumpState==2
							// is still active: keep the current airborne clip instead of dropping to
							// kGrounded and immediately re-entering kStepOff on the very next frame.
							m_fallLoopGroundConfirmSec = 0.0f;
							out.clipIndex = (m_phase == AirbornePhase::kFallLoop) ? m_fallLoopClip : m_activeClip;
							out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
						}
					} else {
						m_fallLoopGroundConfirmSec = 0.0f;
						enterLanding(/*predictivePreLand=*/false, isLowCurbStepOff);
					}
				} else if (cfg.enablePredictivePreLand &&
				           m_airTimeSec >= 0.16f &&
				           m_smoothedVz <= -cfg.preLandMinFallSpeedMps &&
				           in.hasGroundDistance &&
				           in.groundDistanceM > 0.04f &&
				           in.groundDistanceM <= cfg.preLandMaxDistM &&
				           (in.groundDistanceM / std::max(0.5f, -m_smoothedVz)) <= cfg.preLandMaxTtiSec) {
					m_fallLoopGroundConfirmSec = 0.0f;
					enterLanding(/*predictivePreLand=*/true);
				} else if (m_phase != AirbornePhase::kFallLoop) {
					m_fallLoopGroundConfirmSec = 0.0f;
					const float rem = currentClipRemainingSec();
					// GASP Jump_F_Start_* clips include ~2.0-2.2s of smooth launch -> apex -> fall, so keep
					// normal 1G jumps (~1.15s) in one continuous unbroken clip without splicing a brief FallLoop.
					// Tall cliff falls and low-G moon arcs (> 1.35s) crossfade smoothly into Jump_Loop_Fall.
					const float fallLoopThresholdSec = (m_phase == AirbornePhase::kStepOff) ? 0.58f : 1.35f;
					const bool longFall = (m_airTimeSec >= fallLoopThresholdSec) && (m_smoothedVz < -1.2f) &&
					                      (!in.hasGroundDistance || in.groundDistanceM > 1.2f);
					if (rem <= 0.30f || longFall) {
						enterFallLoop();
					} else {
						out.clipIndex = m_activeClip;
						out.playRate = (m_phase == AirbornePhase::kJumpStart && !m_reachedApex)
							? ComputeTakeoffPlayRate(m_effectiveGravityG)
							: ComputeAirPlayRate(m_effectiveGravityG);
					}
				} else {
					m_fallLoopGroundConfirmSec = 0.0f;
					out.clipIndex = m_fallLoopClip;
					out.playRate = ComputeAirPlayRate(m_effectiveGravityG);
				}
				break;
			}

			case AirbornePhase::kPreLand: {
				m_airTimeSec += dt;
				m_preLandTimeSec += dt;
				if (m_smoothedVz < m_minVz) m_minVz = m_smoothedVz;
				const bool kinematicTouchdown =
					(prevSmoothedVz < -1.2f && m_smoothedVz > -0.35f) ||
					(!in.hasSyncJumpState && in.hasGroundDistance && in.groundDistanceM <= 0.06f);
				if ((m_smoothedVz <= 1.2f) && (nativeTouchdown || kinematicTouchdown)) {
					enterLanding(/*predictivePreLand=*/false);
				} else if (m_preLandTimeSec >= cfg.preLandTimeoutSec &&
				           (!in.hasGroundDistance || in.groundDistanceM > 0.55f)) {
					// Recover from an early landing prediction at a ledge.
					enterFallLoop();
				} else {
					out.clipIndex = m_activeClip;
					out.playRate = ComputeLandPlayRate(m_effectiveGravityG, m_landingIsHeavy);
				}
				break;
			}

			case AirbornePhase::kLanding: {
				m_landingTimeSec += dt;
				out.isHeavyLanding = m_landingIsHeavy;
				out.clipIndex = m_activeClip;
				out.playRate = ComputeLandPlayRate(m_effectiveGravityG, m_landingIsHeavy);

				// Allow a new jump to interrupt landing.
				if (nativeJumpStart && m_landingTimeSec >= 0.05f) {
					enterJumpStart();
					break;
				}
				// Fell off another ledge mid-landing! Require genuine downward motion or ground
				// clearance when terrain probe is available so a stale iSyncJumpState==2 after
				// kinematicTouchdown on flat ground never bounces LANDING -> STEP_OFF.
				const bool genuinelyFallingFromLanding =
					safeSustainedFall ||
					(nativeJumpFall &&
					 (m_smoothedVz < -1.0f ||
					  !in.hasGroundDistance ||
					  in.groundDistanceM > 0.30f));
				if (thrust || (genuinelyFallingFromLanding && m_landingTimeSec >= 0.12f)) {
					enterStepOffOrFall(/*forceFallLoop=*/thrust);
					break;
				}

				const bool standLand = (m_landingGait == 0);
				bool midStep = false;
				float holdSec = m_lowStepOffLand
					? cfg.lowStepOffStandHoldSec
					: (m_landingIsHeavy
						? (standLand ? cfg.heavyLandStandHoldSec : cfg.heavyLandMoveHoldSec)
						: (standLand ? cfg.lightLandStandHoldSec : cfg.lightLandMoveHoldSec));
				if (standLand && in.hasMoveIntent) {
					holdSec = m_lowStepOffLand
						? cfg.lowStepOffStandMoveExitSec
						: (m_landingIsHeavy ? cfg.heavyLandStandMoveExitSec : cfg.lightLandStandMoveExitSec);
				} else if (!standLand && in.inReversal) {
					// Finish the 0.17s touchdown blend and start rising before handing off into Turn_180
					// (SmoothMover already begins smooth deceleration from touchdown frame 0).
					holdSec = m_landingIsHeavy ? 0.32f : 0.24f;
				} else if (!standLand && !in.hasMoveIntent && in.actualSpeedXY < 0.45f) {
					// Player released WASD on landing and SmoothMover already braked to near-stop:
					// hand off cleanly to Stop/Idle instead of striding in place for the full moving hold.
					holdSec = m_landingIsHeavy ? 0.30f : 0.22f;
				} else {
					// A walk landing leaves both feet behind the hips, a pose the walk loop never holds.
					// Handing over there drags the standing foot, so let the other one step through first.
					midStep = currentLocalTimeSec < m_landingStepSec && SelectLandGait(in) == m_landingGait;
				}

				const float rem = currentClipRemainingSec();
				if ((m_landingTimeSec >= holdSec && !midStep) || rem <= 0.12f || in.isSneaking) {
					m_phase = AirbornePhase::kGrounded;
					m_activeClip = -1;
					m_lowStepOffLand = false;
					out.justFinishedLanding = true;
				}
				break;
			}
			}

			out.phase = m_phase;
			out.ownsPose = (m_phase != AirbornePhase::kGrounded);
			out.isAirbornePose = (m_phase == AirbornePhase::kJumpStart ||
			                      m_phase == AirbornePhase::kStepOff ||
			                      m_phase == AirbornePhase::kFallLoop ||
			                      m_phase == AirbornePhase::kPreLand);
			out.isLandingPose = (m_phase == AirbornePhase::kLanding);
			out.peakImpactSpeedMps = std::max(-m_minVz, -m_smoothedVz);
			out.fallDropM = std::max(0.0f, m_peakZ - in.capsuleZ);
			out.landingElapsedSec = (m_phase == AirbornePhase::kLanding) ? m_landingTimeSec : 0.0f;
			return out;
		}

	private:
		struct ZSample
		{
			double t = 0.0;
			float  z = 0.0f;
		};

		using Direction = Matching::JumpDirection;

		struct JumpPath
		{
			bool active = false;
			float x = 0.0f, y = 0.0f;

			bool Track(const JumpTravel& travel) noexcept
			{
				const float v2 = travel.velX * travel.velX + travel.velY * travel.velY;
				if (!std::isfinite(v2) || v2 < 0.55f * 0.55f) return false;
				x = travel.velX;
				y = travel.velY;
				return true;
			}

			void Begin(const JumpTravel& travel) noexcept
			{
				active = true;
				// Simultaneous movement and jump may precede capsule motion by a tick.
				if (Track(travel)) return;
				SetIntent(travel, .25f);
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

			Direction RelativeTo(float heading) const noexcept
			{
				if (!active) return Direction::kForward;
				float lx, ly;
				Math::WorldDeltaToActorLocal(x, y, heading, lx, ly);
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
			m_directional = {};
			m_hasDirections = false;
			for (auto& row : m_startClips) row = { -1, -1 };
			for (auto& row : m_stepOffClips) row = { -1, -1 };
			for (auto& row : m_landLightClips) row = { -1, -1 };
			for (auto& row : m_landHeavyClips) row = { -1, -1 };
			m_slideClips = { -1, -1 };
			m_fallLoopClip = -1;
			m_jumpClipCount = 0;
			m_configured = false;
		}

		[[nodiscard]] static std::uint8_t SelectAirGait(const AirborneInput& in) noexcept
		{
			if (!in.hasMoveIntent && in.actualSpeedXY < 0.45f) return 0u;
			if (in.sprintHeld && in.actualSpeedXY >= 3.80f) return 3u;
			if (in.walkMode || in.actualSpeedXY < 2.25f) return 1u;
			return 2u;
		}

		[[nodiscard]] static std::uint8_t SelectLandGait(const AirborneInput& in) noexcept
		{
			// Preserve momentum on running/walking jumps even if the player releases WASD right before touchdown,
			// while landing cleanly into Stand when the player neutralized or reversed momentum to low speed mid-air.
			if (in.actualSpeedXY < 0.55f ||
			    (!in.hasMoveIntent && in.actualSpeedXY < 1.35f) ||
			    (in.inReversal && in.actualSpeedXY < 1.50f)) {
				return 0u;
			}
			if (in.sprintHeld && in.actualSpeedXY >= 4.20f) return 3u;
			if (in.walkMode || in.actualSpeedXY < 2.30f) return 1u;
			return 2u;
		}

		[[nodiscard]] static std::uint32_t ComputeEntryFrame(
			const Matching::MotionDatabase& db,
			std::int32_t                    clipIndex,
			std::uint32_t                   leadFramesBeforeWindow) noexcept
		{
			if (clipIndex < 0 || static_cast<std::size_t>(clipIndex) >= db.clips.size()) {
				return 0u;
			}
			const auto& c = db.clips[static_cast<std::size_t>(clipIndex)];
			std::uint32_t frame = 0u;
			if (c.hasBakedEntryWindow) {
				frame = (c.entryStartFrame > leadFramesBeforeWindow)
					? (c.entryStartFrame - leadFramesBeforeWindow)
					: 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kLandHeavy) {
				frame = (30u > leadFramesBeforeWindow) ? (30u - leadFramesBeforeWindow) : 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kLandLight) {
				frame = (15u > leadFramesBeforeWindow) ? (15u - leadFramesBeforeWindow) : 0u;
			} else if (c.jumpKind == Matching::JumpClipKind::kStart) {
				frame = 10u;
			}
			return std::min<std::uint32_t>(frame, c.frameCount > 0u ? c.frameCount - 1u : 0u);
		}

		[[nodiscard]] static float ComputeEntryTimeSec(
			const Matching::MotionDatabase& db,
			std::int32_t                    clipIndex,
			std::uint32_t                   leadFramesBeforeWindow) noexcept
		{
			if (clipIndex < 0 || static_cast<std::size_t>(clipIndex) >= db.clips.size()) {
				return 0.0f;
			}
			const auto& c = db.clips[static_cast<std::size_t>(clipIndex)];
			const std::uint32_t frame = ComputeEntryFrame(db, clipIndex, leadFramesBeforeWindow);
			return static_cast<float>(frame) / std::max(c.fps, 1.0f);
		}

		[[nodiscard]] static float SlideBottomSec(const Matching::ClipEntry& clip) noexcept
		{
			return static_cast<float>(clip.entryEndFrame) / std::max(clip.fps, 1.0f);
		}

		// Clip time when a foot has first stepped down after holdSec of a forward landing.
		// One more frame lets the ground lock take hold of it at low frame rates.
		[[nodiscard]] static float ForwardStepSec(
			const Matching::MotionDatabase& db,
			std::int32_t                    clipIndex,
			float                           holdSec) noexcept
		{
			if (clipIndex < 0 || static_cast<std::size_t>(clipIndex) >= db.clips.size()) {
				return 0.0f;
			}
			const auto& c = db.clips[static_cast<std::size_t>(clipIndex)];
			if (c.jumpDirection != Direction::kForward) {
				return 0.0f;
			}
			const float fps = std::max(c.fps, 1.0f);
			const auto  held = static_cast<std::uint32_t>(holdSec * fps);
			for (std::uint32_t f = ComputeEntryFrame(db, clipIndex, 0u) + held + 1u; f < c.frameCount; ++f) {
				const auto& prev = db.frames[c.startFrameIndex + f - 1u];
				const auto& cur = db.frames[c.startFrameIndex + f];
				if ((prev.contactL < 0.5f && cur.contactL >= 0.5f) || (prev.contactR < 0.5f && cur.contactR >= 0.5f)) {
					return static_cast<float>(f + 1u) / fps;
				}
			}
			return 0.0f;
		}

		// True pose-matched Lfoot vs Rfoot selection against each candidate's actual entry frame in the
		// MotionDatabase. GASP names clips by the *contact/takeoff* foot rather than the forward swing foot,
		// so comparing live actor-local feet directly against `mf.lFootLocal` / `mf.rFootLocal` prevents
		// 70-95 cm scissor-leg cross-swaps across sprint takeoffs, ledge step-offs, and moving landings.
		[[nodiscard]] static std::int32_t SelectBestFootClip(
			const Matching::MotionDatabase&     db,
			const std::array<std::int32_t, 2>&  pair,
			const AirborneInput&                in,
			std::uint32_t                       leadFramesBeforeWindow,
			bool                                isLanding = false) noexcept
		{
			const std::int32_t c0 = pair[0];
			const std::int32_t c1 = pair[1];
			if (c0 < 0) return c1;
			if (c1 < 0 || c0 == c1) return c0;

			auto evalCost = [&](std::int32_t clipIdx) noexcept -> float {
				if (clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= db.clips.size()) {
					return 1e9f;
				}
				const auto& c = db.clips[static_cast<std::size_t>(clipIdx)];
				const std::uint32_t ef = ComputeEntryFrame(db, clipIdx, leadFramesBeforeWindow);
				const std::size_t gIdx = static_cast<std::size_t>(c.startFrameIndex) + ef;
				if (gIdx >= db.frames.size()) {
					return 1e9f;
				}
				const auto& mf = db.frames[gIdx];
				if (in.hasLiveFeet3D) {
					const float dlx = in.liveLFootLocal[0] - mf.lFootLocal[0];
					const float dly = in.liveLFootLocal[1] - mf.lFootLocal[1];
					const float dlz = in.liveLFootLocal[2] - mf.lFootLocal[2];
					const float drx = in.liveRFootLocal[0] - mf.rFootLocal[0];
					const float dry = in.liveRFootLocal[1] - mf.rFootLocal[1];
					const float drz = in.liveRFootLocal[2] - mf.rFootLocal[2];
					const float zWeight = isLanding ? 3.0f : 1.0f;
					float cost = (dlx * dlx + 1.5f * dly * dly + zWeight * dlz * dlz) +
					             (drx * drx + 1.5f * dry * dry + zWeight * drz * drz);
					// On landings, prefer matching which foot is actually reaching lower toward the floor so
					// a low trailing foot isn't swapped with a high tucked knee across the touchdown blend.
					if (isLanding) {
						const float liveDz = in.liveLFootLocal[2] - in.liveRFootLocal[2];
						const float candDz = mf.lFootLocal[2] - mf.rFootLocal[2];
						if (std::abs(liveDz) >= 0.12f && (liveDz * candDz) < -0.002f) {
							cost += 0.60f;
						}
					}
					return cost;
				}
				const float dly = in.liveLFootY - mf.lFootLocal[1];
				const float dry = in.liveRFootY - mf.rFootLocal[1];
				return dly * dly + dry * dry;
			};

			return (evalCost(c0) <= evalCost(c1)) ? c0 : c1;
		}

		[[nodiscard]] bool UpdateZHistoryAndCheckFall(double nowSec, float z, const Config& cfg) noexcept
		{
			if (m_zHistCount > 0) {
				const std::size_t prevIdx = (m_zHistHead + m_zHistory.size() - 1) % m_zHistory.size();
				const auto& prevS = m_zHistory[prevIdx];
				if ((nowSec - prevS.t) > 0.5 || std::abs(z - prevS.z) > 2.5f) {
					m_zHistCount = 0;
				}
			}
			m_zHistory[m_zHistHead] = { nowSec, z };
			m_zHistHead = (m_zHistHead + 1) % m_zHistory.size();
			if (m_zHistCount < m_zHistory.size()) ++m_zHistCount;

			const double targetT = nowSec - static_cast<double>(cfg.sustainedFallWindowSec);
			for (std::size_t age = 1; age < m_zHistCount; ++age) {
				const std::size_t idx = (m_zHistHead + m_zHistory.size() - 1 - age) % m_zHistory.size();
				const auto& oldS = m_zHistory[idx];
				if (oldS.t <= targetT) {
					const float dz = z - oldS.z;
					return dz < -cfg.sustainedFallDropM;
				}
			}
			return false;
		}

		// Catalog
		std::array<JumpSlots, 4> m_directional{};
		bool m_hasDirections = false;
		JumpPath m_jumpTravel{};
		std::array<std::array<std::int32_t, 2>, 4> m_startClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> m_stepOffClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> m_landLightClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::array<std::int32_t, 2>, 4> m_landHeavyClips{ { { -1, -1 }, { -1, -1 }, { -1, -1 }, { -1, -1 } } };
		std::array<std::int32_t, 2>                m_slideClips{ -1, -1 };
		std::int32_t                               m_fallLoopClip = -1;
		std::uint32_t                              m_jumpClipCount = 0;
		bool                                       m_configured = false;

		// Live state
		AirbornePhase           m_phase = AirbornePhase::kGrounded;
		std::int32_t            m_activeClip = -1;
		float                   m_airTimeSec = 0.0f;
		float                   m_preLandTimeSec = 0.0f;
		float                   m_landingTimeSec = 0.0f;
		bool                    m_landingIsHeavy = false;
		bool                    m_lowStepOffLand = false;
		float                   m_fallLoopGroundConfirmSec = 0.0f;
		double                  m_lastFallLoopFastExitSec = -10.0;
		std::uint8_t            m_landingGait = 0;
		float                   m_landingStepSec = 0.0f;  // Earliest clip time a walk landing hands over.
		float                   m_peakZ = 0.0f;
		float                   m_minVz = 0.0f;
		bool                    m_reachedApex = false;
		bool                    m_hasPrevZ = false;
		float                   m_prevZ = 0.0f;
		double                  m_lastUpdateSec = -1.0;
		float                   m_smoothedVz = 0.0f;
		float                   m_prevSmoothedVz = 0.0f;
		bool                    m_prevInJumpState = false;
		float                   m_measuredGravityG = 1.0f;
		float                   m_effectiveGravityG = 1.0f;
		JumpHandoff             m_handoff{};  // Stands in when no bank shares one.
		bool                    m_wasYieldedAirborne = false;
		float                   m_yieldedPeakZ = 0.0f;
		float                   m_yieldedMinVz = 0.0f;
		std::array<ZSample, 32> m_zHistory{};
		std::size_t             m_zHistHead = 0;
		std::size_t             m_zHistCount = 0;
	};
}
