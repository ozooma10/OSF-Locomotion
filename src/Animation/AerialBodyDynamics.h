#pragma once

// Engine-free AAA Aerial & Zero-G Body Dynamics controller.
//
// Delivers continuous, physically grounded mid-air body language across two seamless regimes:
//   1. Active Airborne GASP Pose (JumpStart / StepOff / FallLoop / PreLand):
//      - Velocity + air-steering acceleration banking (roll around +Y) across COM + spine
//      - High-speed aerodynamic forward pitch / steep-fall upright brace (pitch around +X)
//      - Horizon-leveling head/neck counter-roll & counter-pitch (respects kOSFLease_YieldHeadNeck)
//      - Subtle secondary trailing leg inertia (L_Thigh / R_Thigh lag behind fast horizontal travel)
//   2. Additive Overlay on Native Boostpack, Grav Dash, External Glide & Zero-G:
//      - Layers smooth, C1-continuous 3D banking, thrust-ignition pitch kick, and Zero-G climb/dive
//        pitch directly onto Starfield's live rig pose while keeping native thruster VFX, Zero-G
//        hands, and Dr.p's Glide pose intact!
//
// Coordinate conventions (verified on Starfield skeleton_female.rig, RH Z-up):
//   - Actor-local: +X = right, +Y = forward, +Z = up.
//   - Heading H is clockwise from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - QuatRollY(+theta): tilts +Z (torso) RIGHT (+X) and -Z (legs) LEFT (-X).
//   - QuatPitchX(-theta): pitches +Z (torso) FORWARD (+Y) and -Z (legs) BACKWARD (-Y).
//   - C_Spine's direct parent is COM (sibling of C_Hips), NOT C_Hips!

#include "Animation/PoseWarping.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class AerialDynamicsMode : std::uint8_t
	{
		kOff = 0,          // Grounded / inactive: smoothly decay all angles back to 0
		kFreefall = 1,     // Active GASP JumpStart / StepOff / FallLoop / PreLand
		kBoost = 2,        // Native or modded Boostpack thrust / carry (additive on live pose)
		kGravDash = 3,     // Starborn Grav Dash burst / carry (additive on live pose)
		kGlide = 4,        // External Glide pose (additive air-steer bank & forward pitch)
		kZeroG = 5,        // Full-3D Zero-G flight (additive 3D strafe bank + climb/dive pitch)
	};

	struct AerialDynamicsInput
	{
		AerialDynamicsMode mode = AerialDynamicsMode::kOff;
		float              dt = 1.0f / 60.0f;
		float              headingRad = 0.0f;         // CW from +Y
		float              cameraYawRad = 0.0f;       // CW from +Y
		float              cameraPitchRad = 0.0f;     // + up, - down
		float              velX = 0.0f;               // World vel X (m/s)
		float              velY = 0.0f;               // World vel Y (m/s)
		float              velZ = 0.0f;               // World vel Z (m/s)
		float              gravityScaleG = 1.0f;      // Earth G's (<= 0.02 = Zero-G)
		bool               combatLowerOnly = false;   // True when weapon drawn -> COM/legs only
		bool               yieldHeadNeck = false;     // True under kOSFLease_YieldHeadNeck
		bool               wearingSpacesuit = false;  // Slightly weightier damping in spacesuit
	};

	struct AerialBodyChainIndices
	{
		int com = -1;
		int hips = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		std::array<int, 3> head{ -1, -1, -1 };       // C_Neck, C_Neck1, C_Head
		int lThigh = -1;
		int rThigh = -1;

		[[nodiscard]] bool HasSpine() const noexcept
		{
			return com >= 0 && spine[0] >= 0;
		}
	};

	struct AerialDynamicsOutput
	{
		float blendAlpha = 0.0f;       // [0..1] active envelope
		float bankRollRad = 0.0f;      // + = bank RIGHT (+X), - = bank LEFT (-X)
		float bodyPitchRad = 0.0f;     // + = lean FORWARD (+Y), - = brace BACK (-Y)
		float legTrailPitchRad = 0.0f; // + = thighs trail BACKWARD (-Y)
		float legTrailRollRad = 0.0f;  // + = thighs trail LEFT (-X) during rightward travel
		float thrustKickRad = 0.0f;    // transient boost/dash acceleration pitch kick
		float headLookYawCw = 0.0f;    // subtle horizon gaze yaw (additive mode only)
		float headLookPitch = 0.0f;    // subtle vertical gaze pitch (additive mode only)

		[[nodiscard]] bool IsNonZero() const noexcept
		{
			return blendAlpha > 1e-3f &&
			       (std::abs(bankRollRad) > 1e-4f ||
			        std::abs(bodyPitchRad) > 1e-4f ||
			        std::abs(legTrailPitchRad) > 1e-4f ||
			        std::abs(legTrailRollRad) > 1e-4f ||
			        std::abs(headLookYawCw) > 1e-4f ||
			        std::abs(headLookPitch) > 1e-4f);
		}
	};

	// Gate for applying additive aerial overlay onto Starfield's live rig during yielded flight
	// (Boostpack / Grav Dash / passive Glide / Zero-G). Respects MotionMatching toggle,
	// non-locomotion interaction/power/AnimObj states, and full-body/airborne/upper-body leases.
	struct AdditiveFlightEligibilityInput
	{
		bool          masterEnabled = false;
		bool          motionMatchingEnabled = false;
		bool          isThirdPerson = false;
		bool          isFirstPerson = false;
		bool          weaponDrawn = false;
		bool          isSittingOrSleeping = false;
		bool          isFurnitureExit = false;
		bool          isPairedAnim = false;
		bool          isBleedingOut = false;
		bool          isStaggered = false;
		bool          fullBodyActionHeld = false;
		bool          animObjHeld = false;
		bool          powerCastHeld = false;
		bool          osfBlocksLocomotion = false;
		std::uint32_t externalLeaseMask = 0u;
		std::uint32_t blockingLeaseMask = 0u;
	};

	[[nodiscard]] inline bool IsAdditiveFlightEligible(const AdditiveFlightEligibilityInput& a_in) noexcept
	{
		return a_in.masterEnabled &&
		       a_in.motionMatchingEnabled &&
		       a_in.isThirdPerson &&
		       !a_in.isFirstPerson &&
		       !a_in.weaponDrawn &&
		       !a_in.isSittingOrSleeping &&
		       !a_in.isFurnitureExit &&
		       !a_in.isPairedAnim &&
		       !a_in.isBleedingOut &&
		       !a_in.isStaggered &&
		       !a_in.fullBodyActionHeld &&
		       !a_in.animObjHeld &&
		       !a_in.powerCastHeld &&
		       !a_in.osfBlocksLocomotion &&
		       ((a_in.externalLeaseMask & a_in.blockingLeaseMask) == 0u);
	}

	class AerialBodyDynamicsController
	{
	public:
		struct Config
		{
			// Freefall / Jump banking & forward speed pitch
			float freefallMaxBankRad = 0.24f;       // ~13.8 deg athletic air-steer carve
			float freefallMaxFwdPitchRad = 0.19f;   // ~10.9 deg high-speed horizontal carry lean
			float freefallMaxBackPitchRad = 0.10f;  // ~5.7 deg steep-fall / air-brake upright brace

			// Boost / GravDash / Glide / Zero-G additive limits (keeps native VFX/poses clean!)
			float boostMaxBankRad = 0.28f;          // ~16.0 deg boost / glide carve banking
			float boostMaxFwdPitchRad = 0.24f;      // ~13.8 deg horizontal boost / Grav Dash drive lean
			float boostMaxBackPitchRad = 0.14f;     // ~8.0 deg air-brake / vertical hover tilt
			float zeroGMaxBankRad = 0.26f;          // ~14.9 deg 3D Zero-G strafe banking
			float zeroGMaxPitchRad = 0.22f;         // ~12.6 deg 3D Zero-G climb/dive/accel pitch

			// Sensitivity gains
			float latVelBankGain = 0.022f;          // rad per (m/s) lateral velocity
			float latAccelBankGain = 0.014f;        // rad per (m/s^2) lateral steering acceleration
			float yawBankGain = 0.012f;             // rad per (rad/s * m/s) centripetal turning
			float fwdVelPitchGain = 0.017f;         // rad per (m/s) forward horizontal carry above walk
			float fwdAccelPitchGain = 0.010f;       // rad per (m/s^2) longitudinal boost/dash surge
			float fallBraceGain = 0.008f;           // rad per (m/s) downward fall speed brace
			float zeroGClimbPitchGain = 0.024f;     // rad per (m/s) Zero-G vertical climb/dive pitch

			// Secondary trailing leg inertia (Freefall mode)
			float maxLegTrailPitchRad = 0.16f;      // ~9.2 deg trailing legs at high horizontal speed
			float maxLegTrailRollRad = 0.12f;       // ~6.9 deg trailing legs on lateral carve
			float legTrailVelGain = 0.013f;         // rad per (m/s)

			// Thruster ignition kick (critically damped transient impulse on boost/dash entry)
			float ignitionKickRad = 0.095f;         // ~5.4 deg crisp thrust-onset kick
			float ignitionDecayHalfLifeSec = 0.11f;

			// Horizon leveling on neck/head
			float headCounterRollFrac = 0.68f;
			float headCounterPitchFrac = 0.62f;

			// Exponential smoothing half-lives (C1 continuous, zero overshoot)
			float bankHalfLifeSec = 0.085f;
			float pitchHalfLifeSec = 0.095f;
			float legHalfLifeSec = 0.105f;
			float fadeInHalfLifeSec = 0.055f;
			float fadeOutHalfLifeSec = 0.075f;
		};

		void Reset() noexcept
		{
			_blendAlpha = 0.0f;
			_bankRoll = 0.0f;
			_bodyPitch = 0.0f;
			_legTrailPitch = 0.0f;
			_legTrailRoll = 0.0f;
			_thrustKick = 0.0f;
			_headLookYawCw = 0.0f;
			_headLookPitch = 0.0f;
			_prevMode = AerialDynamicsMode::kOff;
			_prevLocalRight = 0.0f;
			_prevLocalFwd = 0.0f;
			_prevVelZ = 0.0f;
			_prevHeading = 0.0f;
			_hasPrev = false;
			_lastOut = {};
		}

		[[nodiscard]] AerialDynamicsOutput Update(const AerialDynamicsInput& a_in, const Config& a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_in.dt, 0.0f, 0.1f);
			if (dt <= 1e-5f) {
				return _lastOut;
			}

			// Transform world horizontal velocity into actor-local (+X right, +Y forward).
			float localRight = 0.0f;
			float localFwd = 0.0f;
			Math::WorldDeltaToActorLocal(a_in.velX, a_in.velY, a_in.headingRad, localRight, localFwd);
			const float speedXY = Math::FastHypot(localRight, localFwd);

			float latAccel = 0.0f;
			float fwdAccel = 0.0f;
			float vertAccel = 0.0f;
			float angVelCw = 0.0f;
			if (_hasPrev) {
				latAccel = std::clamp((localRight - _prevLocalRight) / dt, -24.0f, 24.0f);
				fwdAccel = std::clamp((localFwd - _prevLocalFwd) / dt, -24.0f, 24.0f);
				vertAccel = std::clamp((a_in.velZ - _prevVelZ) / dt, -30.0f, 30.0f);
				angVelCw = std::clamp(Math::WrapPi(a_in.headingRad - _prevHeading) / dt, -8.0f, 8.0f);
			}

			// Trigger crisp thruster-ignition kick when entering Boost or GravDash, or on strong re-boost surge.
			const bool enteredThrust =
				(a_in.mode == AerialDynamicsMode::kBoost && _prevMode != AerialDynamicsMode::kBoost) ||
				(a_in.mode == AerialDynamicsMode::kGravDash && _prevMode != AerialDynamicsMode::kGravDash);
			const bool reboostSurge =
				(a_in.mode == AerialDynamicsMode::kBoost && vertAccel > 10.0f && _thrustKick < 0.03f);
			if (enteredThrust || reboostSurge) {
				const float kickDir = (a_in.mode == AerialDynamicsMode::kGravDash || localFwd > 5.0f) ? 1.0f : -0.65f;
				_thrustKick = std::clamp(_thrustKick + a_cfg.ignitionKickRad * kickDir, -0.14f, 0.14f);
			}
			_thrustKick *= std::exp(-Math::kLn2 * dt / std::max(0.02f, a_cfg.ignitionDecayHalfLifeSec));
			if (std::abs(_thrustKick) < 1e-4f) {
				_thrustKick = 0.0f;
			}

			const bool active = (a_in.mode != AerialDynamicsMode::kOff);
			const float suitDampScale = a_in.wearingSpacesuit ? 1.15f : 1.0f;

			float targetBank = 0.0f;
			float targetPitch = 0.0f;
			float targetLegPitch = 0.0f;
			float targetLegRoll = 0.0f;
			float targetLookYaw = 0.0f;
			float targetLookPitch = 0.0f;

			if (active) {
				const float turnSpeedFactor = std::clamp(speedXY / 4.5f, 0.0f, 1.6f);
				const float rawBank =
					localRight * a_cfg.latVelBankGain +
					latAccel * a_cfg.latAccelBankGain +
					angVelCw * speedXY * a_cfg.yawBankGain * turnSpeedFactor;

				const float fwdExcess = (localFwd > 1.5f) ? (localFwd - 1.5f) : ((localFwd < -1.0f) ? (localFwd + 1.0f) : 0.0f);
				const float fallBrace = (a_in.velZ < -3.5f) ? ((-a_in.velZ - 3.5f) * a_cfg.fallBraceGain) : 0.0f;

				switch (a_in.mode) {
				case AerialDynamicsMode::kFreefall: {
					targetBank = Math::SoftClamp(rawBank, a_cfg.freefallMaxBankRad);
					const float rawPitch = fwdExcess * a_cfg.fwdVelPitchGain + fwdAccel * (a_cfg.fwdAccelPitchGain * 0.5f) - fallBrace;
					targetPitch = (rawPitch >= 0.0f)
						? Math::SoftClamp(rawPitch, a_cfg.freefallMaxFwdPitchRad)
						: -Math::SoftClamp(-rawPitch, a_cfg.freefallMaxBackPitchRad);
					// Legs trail behind fast horizontal velocity and swing softly opposite lateral carve.
					const float legSpeedGate = std::clamp((speedXY - 1.8f) / 3.0f, 0.0f, 1.0f);
					targetLegPitch = Math::SoftClamp(localFwd * a_cfg.legTrailVelGain * legSpeedGate, a_cfg.maxLegTrailPitchRad);
					targetLegRoll = Math::SoftClamp(localRight * a_cfg.legTrailVelGain * legSpeedGate, a_cfg.maxLegTrailRollRad);
					break;
				}
				case AerialDynamicsMode::kBoost:
				case AerialDynamicsMode::kGravDash:
				case AerialDynamicsMode::kGlide: {
					const float bankScale = (a_in.mode == AerialDynamicsMode::kGlide) ? 1.05f : 1.0f;
					targetBank = Math::SoftClamp(rawBank * bankScale, a_cfg.boostMaxBankRad);
					const float rawPitch = fwdExcess * (a_cfg.fwdVelPitchGain * 1.15f) +
					                       fwdAccel * a_cfg.fwdAccelPitchGain -
					                       fallBrace * 0.45f +
					                       _thrustKick;
					targetPitch = (rawPitch >= 0.0f)
						? Math::SoftClamp(rawPitch, a_cfg.boostMaxFwdPitchRad)
						: -Math::SoftClamp(-rawPitch, a_cfg.boostMaxBackPitchRad);
					break;
				}
				case AerialDynamicsMode::kZeroG: {
					targetBank = Math::SoftClamp(rawBank * 1.15f, a_cfg.zeroGMaxBankRad);
					// In Zero-G: moving forward tilts smoothly into travel; climbing tilts slightly up (back),
					// diving tilts smoothly forward (nose-down).
					const float rawPitch =
						localFwd * (a_cfg.fwdVelPitchGain * 0.95f) +
						fwdAccel * (a_cfg.fwdAccelPitchGain * 0.85f) -
						a_in.velZ * a_cfg.zeroGClimbPitchGain;
					targetPitch = (rawPitch >= 0.0f)
						? Math::SoftClamp(rawPitch, a_cfg.zeroGMaxPitchRad)
						: -Math::SoftClamp(-rawPitch, a_cfg.zeroGMaxPitchRad);
					break;
				}
				default:
					break;
				}

				// Subtle camera gaze anticipation during additive flight modes (Boost/Glide/Zero-G)
				// when head/neck isn't claimed by an external headtracking lease.
				if (a_in.mode != AerialDynamicsMode::kFreefall && !a_in.yieldHeadNeck && !a_in.combatLowerOnly) {
					const float camErrCw = Math::WrapPi(a_in.cameraYawRad - a_in.headingRad);
					if (std::abs(camErrCw) < 1.85f) {
						const float frontFade = (std::abs(camErrCw) > 1.20f)
							? std::clamp((1.85f - std::abs(camErrCw)) / (1.85f - 1.20f), 0.0f, 1.0f)
							: 1.0f;
						targetLookYaw = std::clamp(camErrCw * 0.35f, -0.42f, 0.42f) * frontFade;
						if (std::isfinite(a_in.cameraPitchRad)) {
							targetLookPitch = std::clamp(a_in.cameraPitchRad * 0.50f, -0.38f, 0.45f) * frontFade;
						}
					}
				}
			}

			const float envAlpha = Math::ExpAlpha(
				dt, active ? a_cfg.fadeInHalfLifeSec : a_cfg.fadeOutHalfLifeSec);
			_blendAlpha += ((active ? 1.0f : 0.0f) - _blendAlpha) * envAlpha;
			if (!active && _blendAlpha < 1e-3f) {
				_blendAlpha = 0.0f;
			}

			const float bankAlpha = Math::ExpAlpha(dt, a_cfg.bankHalfLifeSec * suitDampScale);
			const float pitchAlpha = Math::ExpAlpha(dt, a_cfg.pitchHalfLifeSec * suitDampScale);
			const float legAlpha = Math::ExpAlpha(dt, a_cfg.legHalfLifeSec * suitDampScale);

			_bankRoll += (targetBank - _bankRoll) * bankAlpha;
			_bodyPitch += (targetPitch - _bodyPitch) * pitchAlpha;
			_legTrailPitch += (targetLegPitch - _legTrailPitch) * legAlpha;
			_legTrailRoll += (targetLegRoll - _legTrailRoll) * legAlpha;
			_headLookYawCw += (targetLookYaw - _headLookYawCw) * bankAlpha;
			_headLookPitch += (targetLookPitch - _headLookPitch) * pitchAlpha;

			_prevMode = a_in.mode;
			_prevLocalRight = localRight;
			_prevLocalFwd = localFwd;
			_prevVelZ = a_in.velZ;
			_prevHeading = a_in.headingRad;
			_hasPrev = true;

			_lastOut = {
				.blendAlpha = _blendAlpha,
				.bankRollRad = _bankRoll * _blendAlpha,
				.bodyPitchRad = _bodyPitch * _blendAlpha,
				.legTrailPitchRad = _legTrailPitch * _blendAlpha,
				.legTrailRollRad = _legTrailRoll * _blendAlpha,
				.thrustKickRad = _thrustKick * _blendAlpha,
				.headLookYawCw = _headLookYawCw * _blendAlpha,
				.headLookPitch = _headLookPitch * _blendAlpha,
			};
			return _lastOut;
		}

		// Applies the computed aerial banking, pitch, head horizon-leveling, and optional trailing leg
		// inertia onto an ozz-indexed joint pose vector in actor-space, converting cleanly back into
		// each bone's local quaternion frame via inv(newParentW).
		//   - Works on BOTH GASP `displayedPose` (Freefall) AND captured Starfield `livePose` (Boost/Zero-G/Glide)!
		//   - When a_combatLowerOnly is true, tilts COM/legs only so upper-body weapon aim stays exact.
		static void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const AerialBodyChainIndices&             a_chain,
			const AerialDynamicsOutput&               a_out,
			bool                                      a_combatLowerOnly = false,
			bool                                      a_yieldHeadNeck = false,
			bool                                      a_applyLegTrail = true,
			bool                                      a_applyAdditiveGaze = false,
			const Config&                             a_cfg = {}) noexcept
		{
			if (!a_out.IsNonZero() || !a_chain.HasSpine()) {
				return;
			}
			const std::size_t n = a_ioPose.size();
			if (static_cast<std::size_t>(a_chain.com) >= n) {
				return;
			}

			// 1. Apply 42% of total bank & pitch at COM so pelvis + legs carve organically with torso.
			constexpr float kComShare = 0.42f;
			const float comRoll = a_out.bankRollRad * kComShare;
			const float comPitch = -a_out.bodyPitchRad * kComShare;  // QuatPitchX(-theta) tilts +Z forward (+Y)

			float oldComW[4];
			for (int k = 0; k < 4; ++k) {
				oldComW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];
			}
			Math::QuatNormalize(oldComW);

			float qComRoll[4], qComPitch[4], qComAdd[4], newComW[4];
			Math::QuatRollY(comRoll, qComRoll);
			Math::QuatPitchX(comPitch, qComPitch);
			Math::QuatMul(qComRoll, qComPitch, qComAdd);
			Math::QuatMul(qComAdd, oldComW, newComW);
			Math::QuatNormalize(newComW);

			for (int k = 0; k < 4; ++k) {
				a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k] = newComW[k];
			}

			// 2. Apply subtle secondary trailing inertia to L_Thigh & R_Thigh in actor-space (under COM -> C_Hips).
			if (a_applyLegTrail &&
			    (std::abs(a_out.legTrailPitchRad) > 1e-4f || std::abs(a_out.legTrailRollRad) > 1e-4f) &&
			    a_chain.hips >= 0 && static_cast<std::size_t>(a_chain.hips) < n) {
				float hipsOldW[4], hipsNewW[4];
				Math::QuatMul(oldComW, a_ioPose[static_cast<std::size_t>(a_chain.hips)].rot, hipsOldW);
				Math::QuatNormalize(hipsOldW);
				Math::QuatMul(newComW, a_ioPose[static_cast<std::size_t>(a_chain.hips)].rot, hipsNewW);
				Math::QuatNormalize(hipsNewW);

				// Remember: COM already received kComShare of bank/pitch (which swings legs backward/left).
				// Layer the incremental secondary leg trail cleanly in actor-space on top of hipsNewW.
				float qLegRoll[4], qLegPitch[4], qLegAdd[4];
				Math::QuatRollY(a_out.legTrailRollRad, qLegRoll);
				Math::QuatPitchX(-a_out.legTrailPitchRad, qLegPitch);
				Math::QuatMul(qLegRoll, qLegPitch, qLegAdd);

				const float invHipsNew[4]{ -hipsNewW[0], -hipsNewW[1], -hipsNewW[2], hipsNewW[3] };
				const int thighs[2]{ a_chain.lThigh, a_chain.rThigh };
				for (int tIdx : thighs) {
					if (tIdx < 0 || static_cast<std::size_t>(tIdx) >= n) continue;
					float oldThighW[4], desiredThighW[4], newThighLocal[4];
					Math::QuatMul(hipsNewW, a_ioPose[static_cast<std::size_t>(tIdx)].rot, oldThighW);
					Math::QuatMul(qLegAdd, oldThighW, desiredThighW);
					Math::QuatMul(invHipsNew, desiredThighW, newThighLocal);
					Math::QuatNormalize(newThighLocal);
					for (int k = 0; k < 4; ++k) {
						a_ioPose[static_cast<std::size_t>(tIdx)].rot[k] = newThighLocal[k];
					}
				}
			}

			if (a_combatLowerOnly) {
				// Combat Lower-Body mode: ApplyUpperBodyPreservation will cancel COM tilt at C_Spine/C_Spine1
				// so weapon aim stays 0.000 deg exact while hips/legs bank naturally!
				return;
			}

			// 3. Distribute remaining 58% of bank & pitch smoothly up C_Spine -> C_Chest, then
			//    horizon-level C_Neck -> C_Neck1 -> C_Head (and optional additive gaze in Boost/Zero-G).
			//    CRITICAL: C_Spine's direct parent is COM (NOT C_Hips).
			int chainIdx[7]{};
			float totalFrac[7]{};     // cumulative fraction of full bank/pitch (starts above kComShare)
			float headCounter[7]{};
			float gazeFrac[7]{};
			int count = 0;

			constexpr float kSpineTotalW[4]{ 0.56f, 0.72f, 0.87f, 1.00f };
			constexpr float kSpineGazeW[4]{ 0.00f, 0.04f, 0.10f, 0.22f };
			for (int i = 0; i < 4; ++i) {
				if (a_chain.spine[i] >= 0 && static_cast<std::size_t>(a_chain.spine[i]) < n) {
					chainIdx[count] = a_chain.spine[i];
					totalFrac[count] = kSpineTotalW[i];
					headCounter[count] = 0.0f;
					gazeFrac[count] = kSpineGazeW[i];
					++count;
				}
			}
			constexpr float kHeadCounterW[3]{ 0.35f, 0.70f, 1.00f };
			constexpr float kHeadGazeW[3]{ 0.50f, 0.76f, 1.00f };
			if (!a_yieldHeadNeck) {
				for (int i = 0; i < 3; ++i) {
					if (a_chain.head[i] >= 0 && static_cast<std::size_t>(a_chain.head[i]) < n) {
						chainIdx[count] = a_chain.head[i];
						totalFrac[count] = 1.0f;
						headCounter[count] = kHeadCounterW[i];
						gazeFrac[count] = kHeadGazeW[i];
						++count;
					}
				}
			}
			if (count == 0) {
				return;
			}

			// Snapshot pre-dynamics actor-space world rotations along oldComW -> Spine -> Head.
			float oldW[7][4]{};
			float curW[4]{ oldComW[0], oldComW[1], oldComW[2], oldComW[3] };
			for (int i = 0; i < count; ++i) {
				Math::QuatMul(curW, a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
				Math::QuatNormalize(oldW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
			}

			// Apply cumulative desired actor-space orientation starting from newComW.
			float newParentW[4]{ newComW[0], newComW[1], newComW[2], newComW[3] };
			for (int i = 0; i < count; ++i) {
				const float roll = a_out.bankRollRad * (totalFrac[i] - a_cfg.headCounterRollFrac * headCounter[i]);
				float pitch = -a_out.bodyPitchRad * (totalFrac[i] - a_cfg.headCounterPitchFrac * headCounter[i]);
				float yawCcw = 0.0f;
				if (a_applyAdditiveGaze) {
					pitch += a_out.headLookPitch * gazeFrac[i];
					yawCcw = -a_out.headLookYawCw * gazeFrac[i];
				}

				float qRoll[4], qPitch[4], qYaw[4], qRP[4], qAdd[4];
				Math::QuatRollY(roll, qRoll);
				Math::QuatPitchX(pitch, qPitch);
				Math::QuatYawZ(yawCcw, qYaw);
				Math::QuatMul(qRoll, qPitch, qRP);
				Math::QuatMul(qYaw, qRP, qAdd);

				float desiredW[4], newLocal[4];
				Math::QuatMul(qAdd, oldW[i], desiredW);
				Math::QuatNormalize(desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Math::QuatMul(invParent, desiredW, newLocal);
				Math::QuatNormalize(newLocal);
				for (int k = 0; k < 4; ++k) {
					a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot[k] = newLocal[k];
					newParentW[k] = desiredW[k];
				}
			}
		}

		[[nodiscard]] const AerialDynamicsOutput& LastOutput() const noexcept { return _lastOut; }

	private:
		float                _blendAlpha = 0.0f;
		float                _bankRoll = 0.0f;
		float                _bodyPitch = 0.0f;
		float                _legTrailPitch = 0.0f;
		float                _legTrailRoll = 0.0f;
		float                _thrustKick = 0.0f;
		float                _headLookYawCw = 0.0f;
		float                _headLookPitch = 0.0f;
		AerialDynamicsMode   _prevMode = AerialDynamicsMode::kOff;
		float                _prevLocalRight = 0.0f;
		float                _prevLocalFwd = 0.0f;
		float                _prevVelZ = 0.0f;
		float                _prevHeading = 0.0f;
		bool                 _hasPrev = false;
		AerialDynamicsOutput _lastOut{};
	};
}
