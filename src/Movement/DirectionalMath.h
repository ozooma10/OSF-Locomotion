#pragma once

// Engine-free 360-degree directional facing controller, velocity-coupled reversal braking,
// and camera-to-actor movement input remapping in Starfield's clockwise-heading Z-up convention.
//
// Starfield heading H (radians, [0, 2pi)):
//   H = 0     -> +Y (North)
//   H = +pi/2 -> +X (East / Right)
//   forward(H) = (sin H, cos H)
//   right(H)   = (cos H, -sin H)

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Movement
{
	using Math::kPi;
	using Math::kTwoPi;
	using Math::WrapPi;
	using Math::Wrap2Pi;

	// Full-input, unmodified holstered travel matching UE 5.8 GASP mocap authored speeds
	// (M_Relaxed_Walk_Loop_F 1.69, Run_Loop_F 3.83, Sprint_Loop_F 5.98 m/s).
	// Presets share these endpoints, while acceleration, steering and braking remain independently tunable.
	inline constexpr float kWalkSpeedMps = 1.69f;
	inline constexpr float kJogSpeedMps = 3.83f;
	inline constexpr float kSprintSpeedMps = 5.98f;

	// Vanilla Starfield third-person travel speeds (used by Vanilla and Fast Sprint speed profiles).
	inline constexpr float kVanillaWalkSpeedMps = 1.09f;
	inline constexpr float kVanillaJogSpeedMps = 5.00f;
	inline constexpr float kVanillaSprintSpeedMps = 7.75f;

	[[nodiscard]] inline float FastHypot2D(float a_x, float a_y) noexcept
	{
		return Math::FastHypot(a_x, a_y);
	}

	// Single authoritative analog/digital movement deadzone shared across InputObserver,
	// GaitSpeedResolver, SmoothMover, TrajectoryPredictor, and LocomotionDriver so movement
	// physics and motion-matching intent never disagree on low-deflection stick tilts.
	inline constexpr float kMoveInputDeadzone = 0.08f;
	inline constexpr float kMoveInputActiveSpeedMps = 0.22f;

	[[nodiscard]] inline bool HasActiveMoveInput(float a_inputMag) noexcept
	{
		return std::isfinite(a_inputMag) && (a_inputMag > kMoveInputDeadzone);
	}

	// Both gaits treat a denied move the same way, including just above the stick deadzone.
	[[nodiscard]] inline bool NativeSpeedBlocksMovement(float a_speedMps) noexcept
	{
		return !std::isfinite(a_speedMps) || a_speedMps <= 0.01f;
	}

	// Native movement can see a key-up (or opposite keys cancelling) a tick before
	// the UI event queue. Only bridge the falling edge of an actual moving command.
	class KeyboardReleaseGuard
	{
	public:
		[[nodiscard]] bool Update(std::uint16_t a_key, float a_nativeSpeed,
			bool a_continuing, bool a_confirmedNeutral) noexcept
		{
			const bool release = a_continuing && a_key && a_key == _drivenKey &&
			                     a_nativeSpeed == 0.0f && a_confirmedNeutral;
			_drivenKey = !NativeSpeedBlocksMovement(a_nativeSpeed) ? a_key : 0;
			return release;
		}

	private:
		std::uint16_t _drivenKey = 0;
	};

	struct DirectionalConfig
	{
		float standTurnRateRadPerSec = 11.5f;   // ~660 deg/s from stand (crisp starts)
		float jogTurnRateRadPerSec = 9.2f;      // ~530 deg/s normal steering
		float sprintTurnRateRadPerSec = 7.2f;   // ~410 deg/s wide sprint arcs
		float reversalTurnRateRadPerSec = 8.4f; // ~480 deg/s matching GASP Run_Turn_180 (~375ms)
		float reversalAngleThresholdRad = 1.92f;// ~110 deg triggers velocity-coupled reversal braking
		float reversalMinSpeedMps = 2.1f;       // only brake reversals when carrying jog/sprint momentum
		float reversalBrakeDurationSec = 0.145f;// brief brake window so capsule plants through pivot foot
		float reversalBrakeInputScale = 0.24f;  // modulates Havok drive during peak reversal plant
		float inputDeadzone = kMoveInputDeadzone;
	};

	struct DirectionalOutput
	{
		float newHeadingRad = 0.0f;
		float deltaHeadingRad = 0.0f;
		float remappedMoveX = 0.0f;
		float remappedMoveY = 0.0f;
		float brakeScale = 1.0f;
		bool  inReversalBrake = false;
	};

	// A playing upper-body overlay can leave facing free. Use the playback decision,
	// not the presence of a scene, and keep ordinary airborne free look independent.
	struct FacingHandoff
	{
		bool seated = false;
		bool scanner = false;
		bool blocksLocomotion = false;
		bool interaction = false;
		bool movementLease = false;

		[[nodiscard]] bool Blocked() const noexcept
		{
			return seated || scanner || blocksLocomotion || interaction || movementLease;
		}
	};

	[[nodiscard]] inline bool CanCorrectCombatAim(bool a_directional, bool a_matching, bool a_combat) noexcept
	{
		return a_directional || (a_matching && a_combat);
	}

	struct DirectionalGateInput
	{
		bool enabled = false;
		bool inThirdPersonState = false;  // PlayerCamera::currentState == kThirdPerson (false during kFreeFly / kPCTransition / 1P)
		bool holstered = false;
		bool loweredWeapon360 = false;    // weapon drawn in Relaxed/GunDown posture with LoweredWeapon360 active
		bool paused = false;
		bool facingBlocked = false;
	};

	struct DirectionalGateDecision
	{
		// Controls bUseScreenSpaceMovement:Controls.
		// Stays ON during third-person OSF overlay scenes (e.g. Suit Protocol followActor upperBody/rightArm)
		// so Starfield never drops back into camera-locked mode (ShouldTurnWithCamera=true, LookHeadingOffset=cam-head)
		// and rotates/snaps the player. Drops to OFF whenever PlayerCamera leaves kThirdPerson (e.g. OSF orbit
		// camera FreeFly / kPCTransition exit glide) so camera transitions preserve exact OSF yaw.
		bool wantsScreenSpaceSetting = false;
		bool active = false;
	};

	[[nodiscard]] inline DirectionalGateDecision EvaluateDirectionalGate(const DirectionalGateInput& a_in) noexcept
	{
		const bool wantsSetting = a_in.enabled && a_in.inThirdPersonState && !a_in.facingBlocked;
		const bool active = wantsSetting && (a_in.holstered || a_in.loweredWeapon360) && !a_in.paused;
		return {
			.wantsScreenSpaceSetting = wantsSetting,
			.active = active,
		};
	}

	// Mirrors Starfield 1.16.244.0 ThirdPersonState free-rotation / screen-space yaw fields:
	//   +0x1E4 freeRotX             (relative offset when isScreenSpaceFreeRot==0; world yaw when ==1)
	//   +0x22C targetYaw
	//   +0x230 currentYaw
	//   +0x248 prevFreeRotX
	//   +0x288 freeRotEnabled
	//   +0x289 prevFreeRotEnabled
	//   +0x28F isScreenSpaceFreeRot (checked by ThirdPersonState::SetFreeRotationMode @ 0x141e9a40c;
	//                                when 0 during a freeRotEnabled 1->0 transition, Starfield assumes
	//                                freeRotX is a vanilla relative offset and executes
	//                                player->SetHeading(heading + freeRotX), turning the player around)
	struct ThirdPersonFreeRotState
	{
		float freeRotX = 0.0f;
		float prevFreeRotX = 0.0f;
		float targetYaw = 0.0f;
		float currentYaw = 0.0f;
		bool  freeRotEnabled = false;
		bool  prevFreeRotEnabled = false;
		bool  isScreenSpaceFreeRot = false;

		[[nodiscard]] float ResolveWorldYaw() const noexcept
		{
			if (isScreenSpaceFreeRot && freeRotEnabled && std::isfinite(freeRotX)) {
				return Wrap2Pi(freeRotX);
			}
			return std::isfinite(currentYaw) ? Wrap2Pi(currentYaw) : 0.0f;
		}
	};

	// Transitions ThirdPersonState cleanly into screen-space 360-degree free-orbit mode.
	// Always sets isScreenSpaceFreeRot (+0x28F) = true alongside freeRotEnabled = true so Starfield's
	// ThirdPersonState::SetFreeRotationMode (0x141e9a300) never misinterprets world-yaw freeRotX as a
	// relative heading delta after returning from 1st person, weapon draw, menus, or F6 toggle.
	inline void ArmScreenSpaceFreeRotation(ThirdPersonFreeRotState& a_state) noexcept
	{
		const float camWorldYaw = a_state.ResolveWorldYaw();
		a_state.freeRotX = WrapPi(camWorldYaw);
		a_state.prevFreeRotX = a_state.freeRotX;
		a_state.freeRotEnabled = true;
		a_state.prevFreeRotEnabled = true;
		a_state.isScreenSpaceFreeRot = true;
		a_state.targetYaw = 0.0f;
		a_state.currentYaw = 0.0f;
	}

	// Pop-free handback from screen-space 360-degree mode to vanilla ThirdPersonState ownership
	// (leaving kThirdPerson for 1st person / dialogue / furniture, weapon draw, F6 OFF, or pause).
	inline void DisarmScreenSpaceFreeRotation(ThirdPersonFreeRotState& a_state) noexcept
	{
		const float camWorldYaw = a_state.ResolveWorldYaw();
		a_state.freeRotX = 0.0f;
		a_state.prevFreeRotX = 0.0f;
		a_state.freeRotEnabled = false;
		a_state.prevFreeRotEnabled = false;
		a_state.isScreenSpaceFreeRot = false;
		a_state.targetYaw = camWorldYaw;
		a_state.currentYaw = camWorldYaw;
	}

	// Stationary weapon-drawn ADS / weapon-draw heading catch-up (Starfield 1.16.244.0):
	// While aiming (IronSights) or drawing a weapon (weaponState == 2), Starfield's
	// ShouldTurnWithCamera() returns true every frame so ApplyMovement discards Havok's
	// Turn-In-Place root rotation and uses ONLY FilterMovementData::outData.angVelZ.
	// However, FilterMovementData scales its (currentYaw - heading) catch-up term by
	// min(Actor::GetSpeed() / fSpeedNeededForMaxTurnOnSpotRotationPerFrame, 1.0) == 0.0
	// at standstill, leaving player->data.angle.z permanently frozen behind cameraYaw if
	// the player drew/aimed while facing away from the camera (e.g. exiting 360 mode) or
	// pressed ADS mid-turn. Adding smooth catch-up angular velocity aligns the player cleanly
	// toward cameraYaw without disturbing normal aligned mouse aiming.
	[[nodiscard]] inline float ComputeCombatStationaryAimAngVel(
		float a_camWorldYawRad,
		float a_actorHeadingRad,
		float a_vanillaAngVelZ,
		float a_dt,
		bool  a_isAimingOrDrawing,
		bool  a_isFreeOrbiting,
		float a_inputMag,
		float a_speedMps,
		bool  a_allowMovingSnap = false,
		float a_maxCatchUpRateRadS = 8.0f) noexcept
	{
		if (!a_isAimingOrDrawing || a_isFreeOrbiting ||
		    (!a_allowMovingSnap && (a_inputMag > 0.08f || a_speedMps >= 1.25f)) ||
		    !std::isfinite(a_camWorldYawRad) || !std::isfinite(a_actorHeadingRad) ||
		    !std::isfinite(a_vanillaAngVelZ) || !std::isfinite(a_dt) || a_dt <= 1e-4f) {
			return a_vanillaAngVelZ;
		}
		const float rawYawErr = WrapPi(a_camWorldYawRad - a_actorHeadingRad);
		const float errSign = (rawYawErr >= 0.0f) ? 1.0f : -1.0f;
		const float sameDirVanillaStep = std::max(0.0f, a_vanillaAngVelZ * a_dt * errSign);
		const float uncoveredErr = std::abs(rawYawErr) - sameDirVanillaStep;
		const float deadband = (std::abs(a_vanillaAngVelZ) < 0.25f) ? 0.035f : 0.18f;
		if (uncoveredErr <= deadband) {
			return a_vanillaAngVelZ;
		}
		const float maxCatchUpRate = std::isfinite(a_maxCatchUpRateRadS)
			? std::clamp(a_maxCatchUpRateRadS, 4.0f, 16.0f)
			: 8.0f;
		const float gain = a_allowMovingSnap ? 11.5f : 8.5f;
		const float maxNoOvershoot = uncoveredErr / std::max(a_dt, 0.004f);
		const float catchUpMag = std::min({ uncoveredErr * gain, maxCatchUpRate, maxNoOvershoot });
		return a_vanillaAngVelZ + std::copysign(catchUpMag, rawYawErr);
	}

	// Computes smooth, overshoot-free angular yaw velocity (rad/s, CW positive) to turn
	// a holstered 360-deg player smoothly toward the camera crosshair when casting an aimed
	// Starborn Power (CastTargetStart -> SpellFireLeftHand + follow-through), without touching
	// ThirdPersonState or bUseScreenSpaceMovement.
	[[nodiscard]] inline float ComputeTargetCastAimYawVel(
		float a_camWorldYawRad,
		float a_actorHeadingRad,
		float a_dt,
		float a_maxYawRateRadS = 13.5f) noexcept
	{
		if (!std::isfinite(a_camWorldYawRad) || !std::isfinite(a_actorHeadingRad) ||
		    !std::isfinite(a_dt) || a_dt <= 1e-4f) {
			return 0.0f;
		}
		const float err = WrapPi(a_camWorldYawRad - a_actorHeadingRad);
		if (std::abs(err) <= 0.01f) {
			return 0.0f;
		}
		const float maxRate = std::isfinite(a_maxYawRateRadS) ? std::clamp(a_maxYawRateRadS, 1.0f, 18.0f) : 13.5f;
		const float noOvershoot = std::abs(err) / std::max(a_dt, 0.004f);
		const float rate = std::min({ std::abs(err) * 14.0f, maxRate, noOvershoot });
		return std::copysign(rate, err);
	}

	// Computes angular yaw velocity (rad/s, CW positive) for an external Character Bus
	// movement drive (kOSFMoveDrive_YawRate or kOSFMoveDrive_TargetHeading).
	[[nodiscard]] inline bool ComputeExternalDriveAngVelZ(
		std::uint32_t a_driveFlags,
		float         a_targetHeadingRad,
		float         a_maxYawRateRadS,
		float         a_yawRateRadS,
		float         a_actorHeadingRad,
		float         a_dt,
		float&        a_outAngVelZ) noexcept
	{
		if (!std::isfinite(a_dt) || a_dt <= 1e-4f || !std::isfinite(a_actorHeadingRad)) {
			return false;
		}
		if ((a_driveFlags & 0x10u) != 0u) {  // kOSFMoveDrive_YawRate
			a_outAngVelZ = std::isfinite(a_yawRateRadS) ? std::clamp(a_yawRateRadS, -24.0f, 24.0f) : 0.0f;
			return true;
		}
		if ((a_driveFlags & 0x08u) != 0u) {  // kOSFMoveDrive_TargetHeading
			if (!std::isfinite(a_targetHeadingRad)) {
				return false;
			}
			const float err = WrapPi(a_targetHeadingRad - a_actorHeadingRad);
			if (std::abs(err) <= 0.004f) {
				a_outAngVelZ = 0.0f;
				return true;
			}
			const float maxRate = (std::isfinite(a_maxYawRateRadS) && a_maxYawRateRadS > 0.0f)
				? std::clamp(a_maxYawRateRadS, 0.1f, 24.0f)
				: 12.0f;
			const float noOvershoot = std::abs(err) / std::max(a_dt, 0.004f);
			const float rate = std::min({ std::abs(err) * 14.0f, maxRate, noOvershoot });
			a_outAngVelZ = std::copysign(rate, err);
			return true;
		}
		return false;
	}

	// Normalizes Starfield's live SpeedMult ActorValue (base 100.0 = 1.0x; Amp +35 -> 135.0 = 1.35x;
	// slowed 50.0 -> 0.50x) into a safe locomotion speed multiplier. Also tolerates 1.0-based mods.
	[[nodiscard]] inline float NormalizeSpeedMult(
		float a_currentSpeedMult,
		float a_baseSpeedMult = 100.0f) noexcept
	{
		if (!std::isfinite(a_currentSpeedMult)) {
			return 1.0f;
		}
		const float denom = (std::isfinite(a_baseSpeedMult) && a_baseSpeedMult >= 10.0f)
			? 100.0f
			: ((a_currentSpeedMult > 10.0f) ? 100.0f : 1.0f);
		const float ratio = a_currentSpeedMult / denom;
		if (ratio <= 0.01f) {
			return 0.0f;
		}
		return std::clamp(ratio, 0.30f, 2.25f);
	}

	// RDR2-style non-linear snow plowing drag: higher travel speeds lose a larger fraction
	// of speed in deep snow (quadratic plowing resistance), while shallow snow stays uniform.
	//   surfScale >= 0.84 (dry / shallow snow): returns surfScale unchanged.
	//   surfScale == 0.50 (fresh deep snow):
	//     - Walk  (<= 1.75 m/s): 0.50x  (~0.85 m/s)
	//     - Jog   (~3.83 m/s):   0.43x  (~1.65 m/s)
	//     - Sprint (>= 5.98 m/s): 0.39x (~2.33 m/s)
	[[nodiscard]] inline float ComputeSurfaceGaitSpeedScale(
		float a_surfaceSpeedScale,
		float a_baseSpeedMps) noexcept
	{
		const float surf = (std::isfinite(a_surfaceSpeedScale) && a_surfaceSpeedScale > 0.01f)
			? std::clamp(a_surfaceSpeedScale, 0.30f, 1.0f)
			: 1.0f;
		if (surf >= 0.84f || !std::isfinite(a_baseSpeedMps) || a_baseSpeedMps <= 1.75f) {
			return surf;
		}
		const float deepT = std::clamp((0.84f - surf) / (0.84f - 0.50f), 0.0f, 1.0f);
		const float speedT = std::clamp((a_baseSpeedMps - 1.75f) / (5.98f - 1.75f), 0.0f, 1.0f);
		const float extraPenalty = deepT * (0.14f * std::min(1.0f, speedT * 2.0f) +
		                                    0.08f * std::max(0.0f, (speedT - 0.5f) * 2.0f));
		return std::clamp(surf * (1.0f - extraPenalty), 0.30f, 1.0f);
	}

	// Viscous deep-snow braking boost: when releasing input in deep snow, the drift catches
	// the player's legs cleanly instead of letting them coast forward like on slick ground.
	[[nodiscard]] inline float ComputeSurfaceStopDragScale(float a_surfaceAccelScale) noexcept
	{
		const float accel = std::isfinite(a_surfaceAccelScale)
			? std::clamp(a_surfaceAccelScale, 0.35f, 1.0f)
			: 1.0f;
		return 1.0f + 0.65f * (1.0f - accel);
	}

	// Engine-free keyboard + gamepad analog gait & speed resolver.
	// Fixes two controller pain points simultaneously:
	//   1. Eliminates double-scaling (vanillaOutSpeed < 2.75 tripping walkMode AND SmoothMover multiplying by inputMag again).
	//   2. Provides a wide, predictable gamepad walk plateau (0.08..0.72 stick) with Schmitt-trigger
	//      hysteresis (enter jog >= 0.72, drop to walk <= 0.58) and zero velocity cliff at the boundary.
	class GaitSpeedResolver
	{
	public:
		struct Input
		{
			float inputMag = 0.0f;
			bool  usingGamepadStick = false;
			bool  sprinting = false;
			bool  sneaking = false;
			bool  holstered = true;
			float vanillaOutSpeed = 0.0f;
			float speedScale = 1.0f;         // live Starfield SpeedMult ratio (1.0 when disabled)
			float surfaceSpeedScale = 1.0f;  // environmental drag multiplier (e.g. deep snow, [0.30..1.0], not reflected in vanillaOutSpeed)
			float walkSpeedMps = kWalkSpeedMps;
			float crouchSpeedMps = 2.00f;
			float crouchWalkSpeedMps = 1.35f;
			float jogSpeedMps = kJogSpeedMps;
			float sprintSpeedMps = kSprintSpeedMps;
		};

		struct Output
		{
			bool  walkMode = false;
			bool  movementLocked = false;
			bool  sprinting = false;
			float effectiveSpeedScale = 1.0f;
			float targetSpeedMps = 0.0f;

			// A released stick leaves braking to the mover. Only an explicit lock forces zero.
			[[nodiscard]] float SpeedOverride() const noexcept
			{
				return movementLocked ? 0.0f : (targetSpeedMps > 0.0f ? targetSpeedMps : -1.0f);
			}
		};

		void Reset() noexcept
		{
			_analogJogLatched = false;
		}

		[[nodiscard]] Output Resolve(const Input& a_in) noexcept
		{
			Output out{};
			const float mag = std::clamp(a_in.inputMag, 0.0f, 1.0f);
			const float nativeScale = (std::isfinite(a_in.speedScale) && a_in.speedScale > 0.01f)
				? std::clamp(a_in.speedScale, 0.30f, 2.25f)
				: (a_in.speedScale <= 0.01f ? 0.0f : 1.0f);
			const float surfScale = (std::isfinite(a_in.surfaceSpeedScale) && a_in.surfaceSpeedScale > 0.01f)
				? std::clamp(a_in.surfaceSpeedScale, 0.30f, 1.0f)
				: 1.0f;
			const float scale = (nativeScale > 0.01f)
				? std::clamp(nativeScale * surfScale, 0.30f, 2.25f)
				: 0.0f;
			out.effectiveSpeedScale = scale;

			if (!HasActiveMoveInput(mag)) {
				_analogJogLatched = false;
				return out;
			}

			// Honor explicit engine movement locks (scripted freeze, dialogue lock, OSF lock).
			if (NativeSpeedBlocksMovement(a_in.vanillaOutSpeed) || scale <= 0.01f) {
				_analogJogLatched = false;
				out.movementLocked = true;
				out.targetSpeedMps = 0.0f;
				return out;
			}

			// Starfield's vanillaOutSpeed reflects native SpeedMult, not external surface drag.
			const float walkCeiling = (a_in.sneaking ? 1.55f : (a_in.holstered ? 2.75f : 2.45f)) *
			                          std::max(0.35f, nativeScale);

			// Classify the engine's speed before applying a held or toggled sprint.
			// Normalize stick travel once so a partial jog is not mistaken for a walk cap.
			const float nativeFullSpeed = a_in.usingGamepadStick ? a_in.vanillaOutSpeed / mag : a_in.vanillaOutSpeed;
			const bool nativeCappedToWalk = nativeFullSpeed < walkCeiling;
			out.sprinting = a_in.sprinting && !a_in.sneaking && !nativeCappedToWalk;

			const float baseWalk = a_in.sneaking ? a_in.crouchWalkSpeedMps : a_in.walkSpeedMps;
			const float baseJog = a_in.sneaking ? a_in.crouchSpeedMps : a_in.jogSpeedMps;
			const float walkSurf = ComputeSurfaceGaitSpeedScale(surfScale, baseWalk);
			const float jogSurf = ComputeSurfaceGaitSpeedScale(surfScale, baseJog);
			const float sprintSurf = ComputeSurfaceGaitSpeedScale(surfScale, a_in.sprintSpeedMps);
			const float walkScale = (nativeScale > 0.01f) ? std::clamp(nativeScale * walkSurf, 0.30f, 2.25f) : 0.0f;
			const float jogScale = (nativeScale > 0.01f) ? std::clamp(nativeScale * jogSurf, 0.30f, 2.25f) : 0.0f;
			const float sprintScale = (nativeScale > 0.01f) ? std::clamp(nativeScale * sprintSurf, 0.30f, 2.25f) : 0.0f;

			if (!a_in.usingGamepadStick) {
				_analogJogLatched = false;
				out.walkMode = nativeCappedToWalk;
				const float baseMax = a_in.sneaking
					? (out.walkMode ? a_in.crouchWalkSpeedMps : a_in.crouchSpeedMps)
					: (out.sprinting
						? a_in.sprintSpeedMps
						: (out.walkMode ? a_in.walkSpeedMps : a_in.jogSpeedMps));
				const float gaitScale = out.sprinting ? sprintScale : (out.walkMode ? walkScale : jogScale);
				out.effectiveSpeedScale = gaitScale;
				out.targetSpeedMps = baseMax * gaitScale * mag;
				return out;
			}

			if (out.sprinting) {
				_analogJogLatched = true;
				out.walkMode = false;
				out.effectiveSpeedScale = sprintScale;
				out.targetSpeedMps = a_in.sprintSpeedMps * sprintScale * std::clamp(mag, 0.75f, 1.0f);
				return out;
			}

			if (nativeCappedToWalk) {
				_analogJogLatched = false;
			} else if (!_analogJogLatched) {
				if (mag >= 0.72f) {
					_analogJogLatched = true;
				}
			} else {
				if (mag <= 0.58f) {
					_analogJogLatched = false;
				}
			}

			out.walkMode = !_analogJogLatched;
			out.effectiveSpeedScale = out.walkMode ? walkScale : jogScale;
			if (nativeCappedToWalk) {
				// Over-encumbered / forced-walk cap: continuous fine crawl-to-walk speed across full stick travel.
				const float t = std::clamp((mag - 0.08f) / (1.00f - 0.08f), 0.0f, 1.0f);
				out.targetSpeedMps = baseWalk * walkScale * (0.35f + 0.65f * t);
			} else {
				// Strictly C0-continuous monotonic speed curve across mag in [0.08, 1.00]:
				//   [0.08, 0.65] -> 0.35*walk .. 1.00*walk (generous, stepless creep-to-NPC-walk range)
				//   [0.65, 1.00] -> 1.00*walk .. 1.00*jog  (zero velocity jump across 0.58/0.72 gait hysteresis)
				constexpr float kWalkKnee = 0.65f;
				const float walkMax = baseWalk * walkScale;
				const float jogMax = baseJog * jogScale;
				if (mag <= kWalkKnee) {
					const float t = std::clamp((mag - 0.08f) / (kWalkKnee - 0.08f), 0.0f, 1.0f);
					out.targetSpeedMps = walkMax * (0.35f + 0.65f * t);
				} else {
					const float t = std::clamp((mag - kWalkKnee) / (1.00f - kWalkKnee), 0.0f, 1.0f);
					out.targetSpeedMps = walkMax + (jogMax - walkMax) * t;
				}
			}
			return out;
		}

		[[nodiscard]] bool IsAnalogJogLatched() const noexcept { return _analogJogLatched; }

	private:
		bool _analogJogLatched = false;
	};

	// Selects which holstered locomotion bank matches the active facing mode so camera-facing
	// exploration (360 movement off) uses 8-way strafe instead of playing forward-only
	// 360-degree clips while backpedaling.
	enum class HolsteredMotionPolicy : std::uint8_t
	{
		kYield = 0,
		kFree360FullBody,
		kCameraStrafeFullBody,
	};

	[[nodiscard]] inline HolsteredMotionPolicy ResolveHolsteredMotionPolicy(
		bool a_directional360Active,
		bool a_hasStrafeBank) noexcept
	{
		if (!a_directional360Active) {
			return a_hasStrafeBank
				? HolsteredMotionPolicy::kCameraStrafeFullBody
				: HolsteredMotionPolicy::kYield;
		}
		return HolsteredMotionPolicy::kFree360FullBody;
	}

	// Selects which lower-body locomotion bank owns weapon-drawn play:
	//   - kLowered360LowerBody  : weapon lowered + LoweredWeapon360 active -> holsteredBank 360-deg legs
	//                             under Starfield's live lowered-weapon upper body
	//   - kCombatStrafeLowerBody: raised/aiming/firing/combat OR LoweredWeapon360 off -> combatBank 8-way strafe legs
	//   - kYield                : CombatLocomotion disabled (or required bank unavailable)
	enum class WeaponDrawnMotionPolicy : std::uint8_t
	{
		kYield = 0,
		kCombatStrafeLowerBody,
		kLowered360LowerBody,
	};

	[[nodiscard]] inline WeaponDrawnMotionPolicy ResolveWeaponDrawnMotionPolicy(
		bool a_enableCombatLocomotion,
		bool a_loweredWeapon360Active,
		bool a_forceTargetStrafe,
		bool a_hasHolsteredBank,
		bool a_hasCombatBank) noexcept
	{
		if (!a_enableCombatLocomotion) {
			return WeaponDrawnMotionPolicy::kYield;
		}
		if (a_loweredWeapon360Active && !a_forceTargetStrafe && a_hasHolsteredBank) {
			return WeaponDrawnMotionPolicy::kLowered360LowerBody;
		}
		return a_hasCombatBank
			? WeaponDrawnMotionPolicy::kCombatStrafeLowerBody
			: WeaponDrawnMotionPolicy::kYield;
	}

	// Engine-free state machine for Weapon-Lowered Free-360° Exploration:
	//   - Allows free 360° roaming while carrying a fully drawn (or sheathing) weapon in Starfield's
	//     Relaxed / GunDown posture (`isWeaponLowered == true`).
	//   - Snaps with 0-frame latency straight into 8-way combat strafe the moment the player aims,
	//     fires, bashes/melees, throws a grenade, raises the weapon, enters cover/slide/Zero-G/swim/ladder,
	//     or casts an aimed Starborn Power.
	//   - Latches a brief raise hold (~450ms) on combat input/event taps so quick single-shot clicks
	//     never flicker back to 360° before Starfield's Havok graph updates `iSyncRelaxedReadyAlert`.
	//   - Arms a brief crosshair snap-alignment window (~450ms, cleared early once aligned) on every
	//     Lowered360 -> Combat Strafe transition so firing/aiming while running toward the camera
	//     whips the character crisply onto the crosshair with zero overshoot.
	class LoweredWeapon360Controller
	{
	public:
		struct Input
		{
			double       nowSec = 0.0;
			bool         featureEnabled = false;       // DirectionalMovement && LoweredWeapon360 && masterEnabled && hookInstalled
			bool         inThirdPerson = false;
			bool         paused = false;
			std::uint8_t weaponState = 0u;             // 0=holstered, 1/2=drawing, 3=drawn, 4/5=sheathing
			bool         isWeaponLowered = false;      // Relaxed (iSyncRelaxedReadyAlert==0) or GunDown (>0), and !iIsSighted
			bool         isAimingNative = false;       // middleHigh+0x518 != 0 or ThirdPersonState+0x290 != 0
			bool         aimHeld = false;              // SecondaryAttack (RMB / LT)
			bool         attackHeld = false;           // PrimaryAttack (LMB / RT)
			bool         meleeHeld = false;            // Melee (V / RThumb)
			bool         altAttackHeld = false;        // AltAttack (G / RB throwable)
			bool         recentCombatInput = false;    // 1-frame tap guard via lastCombatInputNs
			bool         combatEventActive = false;    // SightedStart / ReloadStart / WeaponFire / BashStart / ThrowStart / GunReady / GunAlert
			bool         blockedBySpecialState = false;// cover, slide, Zero-G, swimming, ladder
			bool         powerTargetAim = false;       // aimed Starborn Power cast window
			bool         isSittingOrSleeping = false;
			bool         osfBlocksLocomotion = false;
			double       enterConfirmSec = 0.08;       // brief continuous-lowered confirmation on Raised -> Lowered360
			double       combatRaiseHoldSec = 0.45;    // anti-flicker hold after combat input/event tap
			double       snapAlignWindowSec = 0.45;    // post-exit crosshair snap alignment ceiling
		};

		struct Output
		{
			bool active = false;
			bool justSnappedToCombat = false;
			bool combatSnapAlignActive = false;
			bool combatRaiseHeld = false;
		};

		void Reset() noexcept
		{
			_active = false;
			_hasLoweredSince = false;
			_loweredSinceSec = 0.0;
			_hasRaiseHold = false;
			_raiseHoldUntilSec = 0.0;
			_hasSnapAlign = false;
			_snapAlignUntilSec = 0.0;
			_hasLastNow = false;
			_lastNowSec = 0.0;
		}

		void NotifySnapAligned() noexcept
		{
			_hasSnapAlign = false;
		}

		[[nodiscard]] bool IsActive() const noexcept { return _active; }

		[[nodiscard]] Output Update(const Input& a_in) noexcept
		{
			if (_hasLastNow && (a_in.nowSec < _lastNowSec - 0.05 || a_in.nowSec - _lastNowSec > 10.0)) {
				Reset();
			}
			_hasLastNow = true;
			_lastNowSec = a_in.nowSec;

			const double confirmSec = std::clamp(a_in.enterConfirmSec, 0.0, 0.50);
			const double raiseHoldSec = std::clamp(a_in.combatRaiseHoldSec, 0.0, 1.50);
			const double snapAlignSec = std::clamp(a_in.snapAlignWindowSec, 0.0, 1.50);

			const bool combatTriggerNow =
				a_in.isAimingNative ||
				a_in.aimHeld ||
				a_in.attackHeld ||
				a_in.meleeHeld ||
				a_in.altAttackHeld ||
				a_in.recentCombatInput ||
				a_in.combatEventActive;

			if (combatTriggerNow) {
				_hasRaiseHold = true;
				_raiseHoldUntilSec = a_in.nowSec + raiseHoldSec;
			} else if (_hasRaiseHold && a_in.nowSec >= _raiseHoldUntilSec) {
				_hasRaiseHold = false;
			}
			const bool combatRaiseHeld = combatTriggerNow || _hasRaiseHold;

			// Holstered (weaponState == 0): clear cleanly without firing a combat snap.
			if (a_in.weaponState == 0u) {
				_active = false;
				_hasLoweredSince = false;
				_hasSnapAlign = false;
				return {
					.active = false,
					.justSnappedToCombat = false,
					.combatSnapAlignActive = false,
					.combatRaiseHeld = combatRaiseHeld,
				};
			}

			// Out of 3P, paused, disabled, sitting, or OSF-blocked: deactivate cleanly without combat snap.
			if (!a_in.featureEnabled || !a_in.inThirdPerson || a_in.paused ||
			    a_in.isSittingOrSleeping || a_in.osfBlocksLocomotion) {
				_active = false;
				_hasLoweredSince = false;
				_hasSnapAlign = false;
				return {
					.active = false,
					.justSnappedToCombat = false,
					.combatSnapAlignActive = false,
					.combatRaiseHeld = combatRaiseHeld,
				};
			}

			// Fully drawn (3) with lowered posture enters/maintains Lowered-360°.
			// Sheathing (4/5) preserves an ALREADY active Lowered-360° state smoothly into holster
			// even if Havok clears iIsGunDown/iSyncRelaxedReadyAlert mid-holster, while preventing
			// raised-combat sheathing or fresh draws (1/2) from flickering into 360°.
			const bool isSheathing = (a_in.weaponState == 4u || a_in.weaponState == 5u);
			const bool canStayWhileSheathing = _active && isSheathing;
			const bool loweredEligible =
				((a_in.weaponState == 3u && a_in.isWeaponLowered) || canStayWhileSheathing) &&
				!combatRaiseHeld &&
				!a_in.blockedBySpecialState &&
				!a_in.powerTargetAim;

			const bool wasActive = _active;
			bool nextActive = false;
			if (!loweredEligible) {
				_hasLoweredSince = false;
				nextActive = false;
			} else if (wasActive) {
				nextActive = true;
			} else {
				if (!_hasLoweredSince) {
					_hasLoweredSince = true;
					_loweredSinceSec = a_in.nowSec;
				}
				nextActive = ((a_in.nowSec - _loweredSinceSec) >= confirmSec);
			}

			const bool justSnappedToCombat = wasActive && !nextActive;
			if (justSnappedToCombat) {
				_hasSnapAlign = true;
				_snapAlignUntilSec = a_in.nowSec + snapAlignSec;
			} else if (nextActive || (_hasSnapAlign && a_in.nowSec >= _snapAlignUntilSec)) {
				_hasSnapAlign = false;
			}

			_active = nextActive;
			return {
				.active = _active,
				.justSnappedToCombat = justSnappedToCombat,
				.combatSnapAlignActive = !_active && _hasSnapAlign,
				.combatRaiseHeld = combatRaiseHeld,
			};
		}

	private:
		bool   _active = false;
		bool   _hasLoweredSince = false;
		double _loweredSinceSec = 0.0;
		bool   _hasRaiseHold = false;
		double _raiseHoldUntilSec = 0.0;
		bool   _hasSnapAlign = false;
		double _snapAlignUntilSec = 0.0;
		bool   _hasLastNow = false;
		double _lastNowSec = 0.0;
	};

	// Release-hysteresis guard for transient Starfield graph interaction flags
	// (AnimObjActive, bIsFurnitureExit, bPairedLead, bIsStaggered, bIsBleedingOut).
	// Prevents frame-to-frame pose chatter when multi-stage interactions or animation mods
	// briefly drop a graph variable for 1-3 frames between sub-animations.
	class InteractionYieldGuard
	{
	public:
		struct Input
		{
			double nowSec = 0.0;
			bool   animObjActive = false;
			bool   powerCastActive = false;
			bool   furnitureExit = false;
			bool   pairedAnim = false;
			bool   staggered = false;
			bool   bleedingOut = false;
			double holdSec = 0.20;
			double powerCastHoldSec = 0.12;
		};

		struct Output
		{
			bool animObjHeld = false;
			bool powerCastHeld = false;
			bool fullBodyActionHeld = false;
		};

		void Reset() noexcept
		{
			_animObjHoldUntil = -1.0;
			_powerCastHoldUntil = -1.0;
			_fullBodyHoldUntil = -1.0;
			_lastNowSec = -1.0;
		}

		[[nodiscard]] Output Update(const Input& a_in) noexcept
		{
			const double hold = std::clamp(a_in.holdSec, 0.0, 1.0);
			const double castHold = std::clamp(a_in.powerCastHoldSec, 0.0, 1.0);
			if (_lastNowSec >= 0.0 && (a_in.nowSec < _lastNowSec - 0.05 || a_in.nowSec - _lastNowSec > 10.0)) {
				Reset();
			}
			_lastNowSec = a_in.nowSec;

			if (a_in.animObjActive) {
				_animObjHoldUntil = a_in.nowSec + hold;
			}
			if (a_in.powerCastActive) {
				_powerCastHoldUntil = a_in.nowSec + castHold;
			}
			const bool fullBodyNow = a_in.furnitureExit || a_in.pairedAnim || a_in.staggered || a_in.bleedingOut;
			if (fullBodyNow) {
				_fullBodyHoldUntil = a_in.nowSec + hold;
			}
			return {
				.animObjHeld = a_in.animObjActive || (_animObjHoldUntil > 0.0 && a_in.nowSec < _animObjHoldUntil),
				.powerCastHeld = a_in.powerCastActive || (_powerCastHoldUntil > 0.0 && a_in.nowSec < _powerCastHoldUntil),
				.fullBodyActionHeld = fullBodyNow || (_fullBodyHoldUntil > 0.0 && a_in.nowSec < _fullBodyHoldUntil),
			};
		}

	private:
		double _animObjHoldUntil = -1.0;
		double _powerCastHoldUntil = -1.0;
		double _fullBodyHoldUntil = -1.0;
		double _lastNowSec = -1.0;
	};

	// Returns true when an active OSF scene has locked player movement input (so FilterMovementData /
	// ArbiterSetDelta must emit zero angular velocity and never rewrite root displacement even if raw
	// WASD keys are observed in UI::PerformInputProcessing before OSF InputService filters them).
	[[nodiscard]] inline bool IsOsfSceneMovementLocked(bool a_osfScenePlaying, float a_vanillaOutSpeed) noexcept
	{
		return a_osfScenePlaying && (a_vanillaOutSpeed <= 1e-4f);
	}

	// Mirrors OSF::API::ActorPlaybackFlags (OSF_GetActorPlaybackFlagsV1) without any link/header dependency.
	namespace OsfPlaybackFlags
	{
		inline constexpr std::uint32_t kNone             = 0u;
		inline constexpr std::uint32_t kPlaying          = 1u << 0;  // live, non-faded-out playback graph exists
		inline constexpr std::uint32_t kFirstPerson      = 1u << 1;  // targets the 1P viewmodel skeleton
		inline constexpr std::uint32_t kAnchored         = 1u << 2;  // root-pinned to a world/furniture anchor
		inline constexpr std::uint32_t kDrivesLowerBody  = 1u << 3;  // full-body, lowerBody mask, or retiring lower-body crossfade
		inline constexpr std::uint32_t kLocksPlayerInput = 1u << 4;  // OSF player input lock is active for the player
	}

	struct OsfPlaybackDecision
	{
		bool playing = false;           // any live OSF Animation playback on actor
		bool blocksLocomotion = false;  // true -> yield LocomotionDriver + SmoothMover
		bool locksMovement = false;     // true -> emit zero yawVel and never rewrite ArbiterSetDelta
	};

	// Classifies an active OSF Animation playback for locomotion coexistence:
	//   - Unanchored, unlocked 3P upper-body/arm overlays (e.g. Suit Protocol helmet animations)
	//     leave blocksLocomotion=false so GASP locomotion + SmoothMover stay active underneath while
	//     OSF Animation layers its masked bones on top before native composition.
	//   - Full-body, lowerBody, anchored, or input-locked scenes yield locomotion cleanly.
	//   - Older OSF Animation builds without OSF_GetActorPlaybackFlagsV1 fall back conservatively to
	//     yielding whenever legacy IsPlaying() is true.
	[[nodiscard]] inline OsfPlaybackDecision EvaluateOsfPlayback(
		std::uint32_t a_flags,
		bool          a_hasDetailedFlags,
		bool          a_legacyPlaying,
		float         a_vanillaOutSpeed = 1.0f) noexcept
	{
		if (a_hasDetailedFlags) {
			const bool playing = (a_flags & OsfPlaybackFlags::kPlaying) != 0u;
			const bool anchored = (a_flags & OsfPlaybackFlags::kAnchored) != 0u;
			const bool drivesLowerBody = (a_flags & OsfPlaybackFlags::kDrivesLowerBody) != 0u;
			const bool locksInput = (a_flags & OsfPlaybackFlags::kLocksPlayerInput) != 0u;
			return {
				.playing = playing,
				.blocksLocomotion = anchored || drivesLowerBody || locksInput,
				.locksMovement = locksInput,
			};
		}
		return {
			.playing = a_legacyPlaying,
			.blocksLocomotion = a_legacyPlaying,
			.locksMovement = IsOsfSceneMovementLocked(a_legacyPlaying, a_vanillaOutSpeed),
		};
	}

	// Rotates camera-space input (a_rawX, a_rawY) into actor-local space given the difference
	// between actor heading and camera world yaw (Starfield clockwise heading convention).
	inline void RemapCameraInputToActorLocal(
		float  a_rawMoveX,
		float  a_rawMoveY,
		float  a_actorHeadingRad,
		float  a_camWorldYawRad,
		float& a_outLocalX,
		float& a_outLocalY) noexcept
	{
		const float alpha = WrapPi(a_actorHeadingRad - a_camWorldYawRad);
		const float c = std::cos(alpha);
		const float s = std::sin(alpha);
		a_outLocalX = a_rawMoveX * c - a_rawMoveY * s;
		a_outLocalY = a_rawMoveX * s + a_rawMoveY * c;
	}

	class DirectionalMath
	{
	public:
		void Reset() noexcept
		{
			_brakeTimerSec = 0.0f;
			_brakeScale = 1.0f;
			_lastTurnSign = 1.0f;
		}

		// Advances character heading smoothly toward camera-relative movement intent,
		// detects sharp momentum reversals to engage a brief braking plant window,
		// and outputs both the updated heading and actor-local remapped movement input.
		[[nodiscard]] DirectionalOutput Step(
			float                    a_rawMoveX,
			float                    a_rawMoveY,
			bool                     a_sprintHeld,
			float                    a_camWorldYawRad,
			float                    a_actorHeadingRad,
			float                    a_velX,
			float                    a_velY,
			float                    a_dt,
			const DirectionalConfig& a_cfg = {}) noexcept
		{
			DirectionalOutput out{};
			out.newHeadingRad = Wrap2Pi(a_actorHeadingRad);
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float mag = std::min(1.0f, FastHypot2D(a_rawMoveX, a_rawMoveY));
			const float speed = FastHypot2D(a_velX, a_velY);

			if (mag <= a_cfg.inputDeadzone) {
				// Standing still / coasting: keep current character facing so player can freely orbit camera.
				_brakeTimerSec = std::max(0.0f, _brakeTimerSec - dt);
				_brakeScale += (1.0f - _brakeScale) * std::min(1.0f, dt * 18.0f);
				out.brakeScale = _brakeScale;
				out.inReversalBrake = _brakeTimerSec > 0.0f;
				return out;
			}

			// Desired travel yaw in Starfield's clockwise heading convention:
			// W (0,+1) -> camYaw, D (+1,0) -> camYaw + pi/2, S (0,-1) -> camYaw + pi, A (-1,0) -> camYaw - pi/2.
			const float inputAngle = std::atan2(a_rawMoveX, a_rawMoveY);
			const float desiredWorldYaw = Wrap2Pi(a_camWorldYawRad + inputAngle);
			float headingErr = WrapPi(desiredWorldYaw - a_actorHeadingRad);
			// Deterministic tie-breaker near exact +-180 deg so reversals commit cleanly to one side.
			if (std::abs(headingErr) > kPi - 0.06f) {
				headingErr = std::copysign(std::abs(headingErr), _lastTurnSign);
			} else if (std::abs(headingErr) > 0.15f) {
				_lastTurnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
			}

			// Check momentum reversal against actual travel velocity vector.
			bool sharpReversal = false;
			if (speed >= a_cfg.reversalMinSpeedMps) {
				const float desDirX = std::sin(desiredWorldYaw);
				const float desDirY = std::cos(desiredWorldYaw);
				const float velDot = (a_velX * desDirX + a_velY * desDirY) / speed;
				// cos(110 deg) = -0.342
				const float cosThresh = std::cos(a_cfg.reversalAngleThresholdRad);
				if (velDot < cosThresh && std::abs(headingErr) >= a_cfg.reversalAngleThresholdRad * 0.75f) {
					sharpReversal = true;
				}
			}

			if (sharpReversal && _brakeTimerSec <= 0.0f) {
				_brakeTimerSec = a_cfg.reversalBrakeDurationSec;
			}
			if (_brakeTimerSec > 0.0f) {
				_brakeTimerSec = std::max(0.0f, _brakeTimerSec - dt);
				// End braking early once character has already pivoted within 65 deg of new travel direction.
				if (std::abs(headingErr) < 1.13f && speed < 1.8f) {
					_brakeTimerSec = 0.0f;
				}
			}

			const float targetBrake = (_brakeTimerSec > 0.0f) ? a_cfg.reversalBrakeInputScale : 1.0f;
			const float brakeSmoothRate = (_brakeTimerSec > 0.0f) ? 35.0f : 18.0f;
			_brakeScale += (targetBrake - _brakeScale) * std::min(1.0f, dt * brakeSmoothRate);

			// Select turn rate: smooth GASP-matched pivot speed on 180-deg reversal, snappy starts from rest.
			float turnRate = a_cfg.jogTurnRateRadPerSec;
			if (_brakeTimerSec > 0.0f || std::abs(headingErr) > a_cfg.reversalAngleThresholdRad) {
				turnRate = a_cfg.reversalTurnRateRadPerSec;
			} else if (speed < 0.8f) {
				turnRate = a_cfg.standTurnRateRadPerSec;
			} else if (a_sprintHeld || speed > 5.8f) {
				turnRate = a_cfg.sprintTurnRateRadPerSec;
			}

			// Exponential-clamped step: smooth easing into small angles, constant max angular rate on big turns.
			const float maxStep = turnRate * dt;
			const float easedStep = headingErr * std::min(1.0f, dt * 16.0f);
			float step = (std::abs(headingErr) > 0.35f)
				? std::clamp(headingErr, -maxStep, maxStep)
				: std::clamp(easedStep, -maxStep, maxStep);
			if (std::abs(headingErr) < 1e-4f) {
				step = headingErr;
			}

			out.deltaHeadingRad = step;
			out.newHeadingRad = Wrap2Pi(a_actorHeadingRad + step);
			out.brakeScale = _brakeScale;
			out.inReversalBrake = _brakeTimerSec > 0.0f;

			// Remap camera-relative input into the new actor-local frame & apply reversal braking scale.
			float locX = 0.0f, locY = 0.0f;
			RemapCameraInputToActorLocal(a_rawMoveX, a_rawMoveY, out.newHeadingRad, a_camWorldYawRad, locX, locY);
			out.remappedMoveX = locX * _brakeScale;
			out.remappedMoveY = locY * _brakeScale;
			return out;
		}

		[[nodiscard]] bool  InReversalBrake() const noexcept { return _brakeTimerSec > 0.0f; }
		[[nodiscard]] float CurrentBrakeScale() const noexcept { return _brakeScale; }

	private:
		float _brakeTimerSec = 0.0f;
		float _brakeScale = 1.0f;
		float _lastTurnSign = 1.0f;
	};
}
