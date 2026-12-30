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
#include "Movement/FacingBlockers.h"
#include "Surface.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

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

	// Preserve both authored endpoints and interpolate physical jog thresholds
	// for intermediate Custom speeds. Clip sampling still uses the bank speeds.
	[[nodiscard]] constexpr float JogSpeedFraction(float jogSpeedMps) noexcept
	{
		return std::clamp((jogSpeedMps - kJogSpeedMps) / (kVanillaJogSpeedMps - kJogSpeedMps), 0.0f, 1.0f);
	}

	[[nodiscard]] inline float FastHypot2D(float x, float y) noexcept
	{
		return Math::FastHypot(x, y);
	}

	// Single authoritative analog/digital movement deadzone shared across InputObserver,
	// GaitSpeedResolver, SmoothMover, TrajectoryPredictor, and LocomotionDriver so movement
	// physics and motion-matching intent never disagree on low-deflection stick tilts.
	inline constexpr float kMoveInputDeadzone = 0.08f;
	inline constexpr float kMoveInputActiveSpeedMps = 0.22f;

	[[nodiscard]] inline bool HasActiveMoveInput(float inputMag) noexcept
	{
		return std::isfinite(inputMag) && (inputMag > kMoveInputDeadzone);
	}

	// The engine divides a move's displacement by its own step to get controller velocity. Scale
	// commands by that same step, or a short step launches the player. Empty leaves the move native.
	[[nodiscard]] inline std::optional<float> ResolveMoveStep(float engineDt) noexcept
	{
		if (!std::isfinite(engineDt) || engineDt <= 0.0f) return std::nullopt;
		return std::min(engineDt, 0.1f);
	}

	// Both gaits treat a denied move the same way, including just above the stick deadzone.
	[[nodiscard]] inline bool NativeSpeedBlocksMovement(float speedMps) noexcept
	{
		return !std::isfinite(speedMps) || speedMps <= 0.01f;
	}

	// Native movement can see a key-up (or opposite keys cancelling) a tick before
	// the UI event queue. Only bridge the falling edge of an actual moving command.
	class KeyboardReleaseGuard
	{
	public:
		[[nodiscard]] bool Update(std::uint16_t key, float nativeSpeed,
			bool continuing, bool confirmedNeutral) noexcept
		{
			const bool release = continuing && key && key == m_drivenKey &&
			                     nativeSpeed == 0.0f && confirmedNeutral;
			m_drivenKey = !NativeSpeedBlocksMovement(nativeSpeed) ? key : 0;
			return release;
		}

	private:
		std::uint16_t m_drivenKey = 0;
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
		bool blocksLocomotion = false;
		std::uint32_t animation = 0;  // FacingBlocker bits from the pose driver.
		bool movementLease = false;

		[[nodiscard]] std::uint32_t Blockers() const noexcept
		{
			return animation | BlockIf(seated, kBlockSeated) |
				BlockIf(blocksLocomotion, kBlockOsfScene) | BlockIf(movementLease, kBlockMovementLease);
		}

		[[nodiscard]] bool Blocked() const noexcept { return Blockers() != 0u; }

		// A carried object only has to stay in front of the player, so strafing remains available.
		[[nodiscard]] bool BlocksStrafe() const noexcept { return (Blockers() & ~kBlockCarriedObject) != 0u; }
	};

	[[nodiscard]] inline bool CanCorrectCombatAim(bool directional, bool matching, bool combat) noexcept
	{
		return directional || (matching && combat);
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

	[[nodiscard]] inline DirectionalGateDecision EvaluateDirectionalGate(const DirectionalGateInput& in) noexcept
	{
		const bool wantsSetting = in.enabled && in.inThirdPersonState && !in.facingBlocked;
		const bool active = wantsSetting && (in.holstered || in.loweredWeapon360) && !in.paused;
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
	inline void ArmScreenSpaceFreeRotation(ThirdPersonFreeRotState& state) noexcept
	{
		const float camWorldYaw = state.ResolveWorldYaw();
		state.freeRotX = WrapPi(camWorldYaw);
		state.prevFreeRotX = state.freeRotX;
		state.freeRotEnabled = true;
		state.prevFreeRotEnabled = true;
		state.isScreenSpaceFreeRot = true;
		state.targetYaw = 0.0f;
		state.currentYaw = 0.0f;
	}

	// Pop-free handback from screen-space 360-degree mode to vanilla ThirdPersonState ownership
	// (leaving kThirdPerson for 1st person / dialogue / furniture, weapon draw, F6 OFF, or pause).
	inline void DisarmScreenSpaceFreeRotation(ThirdPersonFreeRotState& state) noexcept
	{
		const float camWorldYaw = state.ResolveWorldYaw();
		state.freeRotX = 0.0f;
		state.prevFreeRotX = 0.0f;
		state.freeRotEnabled = false;
		state.prevFreeRotEnabled = false;
		state.isScreenSpaceFreeRot = false;
		state.targetYaw = camWorldYaw;
		state.currentYaw = camWorldYaw;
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
		float camWorldYawRad,
		float actorHeadingRad,
		float vanillaAngVelZ,
		float deltaTime,
		bool  isAimingOrDrawing,
		bool  isFreeOrbiting,
		float inputMag,
		float speedMps,
		bool  allowMovingSnap = false,
		float maxCatchUpRateRadS = 8.0f) noexcept
	{
		if (!isAimingOrDrawing || isFreeOrbiting ||
		    (!allowMovingSnap && (inputMag > 0.08f || speedMps >= 1.25f)) ||
		    !std::isfinite(camWorldYawRad) || !std::isfinite(actorHeadingRad) ||
		    !std::isfinite(vanillaAngVelZ) || !std::isfinite(deltaTime) || deltaTime <= 1e-4f) {
			return vanillaAngVelZ;
		}
		const float rawYawErr = WrapPi(camWorldYawRad - actorHeadingRad);
		const float errSign = (rawYawErr >= 0.0f) ? 1.0f : -1.0f;
		const float sameDirVanillaStep = std::max(0.0f, vanillaAngVelZ * deltaTime * errSign);
		const float uncoveredErr = std::abs(rawYawErr) - sameDirVanillaStep;
		const float deadband = (std::abs(vanillaAngVelZ) < 0.25f) ? 0.035f : 0.18f;
		if (uncoveredErr <= deadband) {
			return vanillaAngVelZ;
		}
		const float maxCatchUpRate = std::isfinite(maxCatchUpRateRadS)
			? std::clamp(maxCatchUpRateRadS, 4.0f, 16.0f)
			: 8.0f;
		const float gain = allowMovingSnap ? 11.5f : 8.5f;
		const float maxNoOvershoot = uncoveredErr / std::max(deltaTime, 0.004f);
		const float catchUpMag = std::min({ uncoveredErr * gain, maxCatchUpRate, maxNoOvershoot });
		return vanillaAngVelZ + std::copysign(catchUpMag, rawYawErr);
	}

	// Computes smooth, overshoot-free angular yaw velocity (rad/s, CW positive) to turn
	// a holstered 360-deg player smoothly toward the camera crosshair when casting an aimed
	// Starborn Power (CastTargetStart -> SpellFireLeftHand + follow-through), without touching
	// ThirdPersonState or bUseScreenSpaceMovement.
	[[nodiscard]] inline float ComputeTargetCastAimYawVel(
		float camWorldYawRad,
		float actorHeadingRad,
		float deltaTime,
		float maxYawRateRadS = 18.0f) noexcept
	{
		if (!std::isfinite(camWorldYawRad) || !std::isfinite(actorHeadingRad) ||
		    !std::isfinite(deltaTime) || deltaTime <= 1e-4f) {
			return 0.0f;
		}
		const float err = WrapPi(camWorldYawRad - actorHeadingRad);
		if (std::abs(err) <= 0.01f) {
			return 0.0f;
		}
		// Aimed powers can fire after just 0.23 seconds of simulation.
		const float maxRate = std::isfinite(maxYawRateRadS) ? std::clamp(maxYawRateRadS, 1.0f, 18.0f) : 18.0f;
		const float noOvershoot = std::abs(err) / std::max(deltaTime, 0.004f);
		const float rate = std::min({ std::abs(err) * 25.0f, maxRate, noOvershoot });
		return std::copysign(rate, err);
	}

	// ApplyMovement can damp or discard the filter's turn. Replace the final
	// delta once, preserving the world path of any already converted XY step.
	inline void CommitHeadingDelta(float turn, float& yawDelta, bool hasLocalXY, float& x, float& y) noexcept
	{
		if (hasLocalXY && turn != yawDelta)
			Math::WorldDeltaToActorLocal(x, y, turn - yawDelta, x, y);
		yawDelta = turn;
	}

	// Computes angular yaw velocity (rad/s, CW positive) for an external Character Bus
	// movement drive (kOSFMoveDrive_YawRate or kOSFMoveDrive_TargetHeading).
	[[nodiscard]] inline bool ComputeExternalDriveAngVelZ(
		std::uint32_t driveFlags,
		float         targetHeadingRad,
		float         maxYawRateRadS,
		float         yawRateRadS,
		float         actorHeadingRad,
		float         deltaTime,
		float&        outAngVelZ) noexcept
	{
		if (!std::isfinite(deltaTime) || deltaTime <= 1e-4f || !std::isfinite(actorHeadingRad)) {
			return false;
		}
		if ((driveFlags & 0x10u) != 0u) {  // kOSFMoveDrive_YawRate
			outAngVelZ = std::isfinite(yawRateRadS) ? std::clamp(yawRateRadS, -24.0f, 24.0f) : 0.0f;
			return true;
		}
		if ((driveFlags & 0x08u) != 0u) {  // kOSFMoveDrive_TargetHeading
			if (!std::isfinite(targetHeadingRad)) {
				return false;
			}
			const float err = WrapPi(targetHeadingRad - actorHeadingRad);
			if (std::abs(err) <= 0.004f) {
				outAngVelZ = 0.0f;
				return true;
			}
			const float maxRate = (std::isfinite(maxYawRateRadS) && maxYawRateRadS > 0.0f)
				? std::clamp(maxYawRateRadS, 0.1f, 24.0f)
				: 12.0f;
			const float noOvershoot = std::abs(err) / std::max(deltaTime, 0.004f);
			const float rate = std::min({ std::abs(err) * 14.0f, maxRate, noOvershoot });
			outAngVelZ = std::copysign(rate, err);
			return true;
		}
		return false;
	}

	// Normalizes Starfield's live SpeedMult ActorValue (base 100.0 = 1.0x; Amp +35 -> 135.0 = 1.35x;
	// slowed 50.0 -> 0.50x) into a safe locomotion speed multiplier. Also tolerates 1.0-based mods.
	[[nodiscard]] inline float NormalizeSpeedMult(
		float currentSpeedMult,
		float baseSpeedMult = 100.0f) noexcept
	{
		if (!std::isfinite(currentSpeedMult)) {
			return 1.0f;
		}
		const float denom = (std::isfinite(baseSpeedMult) && baseSpeedMult >= 10.0f)
			? 100.0f
			: ((currentSpeedMult > 10.0f) ? 100.0f : 1.0f);
		const float ratio = currentSpeedMult / denom;
		if (ratio <= 0.01f) {
			return 0.0f;
		}
		return std::clamp(ratio, 0.30f, 2.25f);
	}

	// Native deltas have speed but no gait. Blend the same provider endpoints
	// used by the keyboard and stick paths, without assuming a material curve.
	[[nodiscard]] inline float NativeSurfaceScale(const SurfaceMotion& motion, float speed) noexcept
	{
		if (!std::isfinite(speed) || speed <= kWalkSpeedMps) return motion.walk;
		if (speed < kJogSpeedMps)
			return std::lerp(motion.walk, motion.jog, (speed - kWalkSpeedMps) / (kJogSpeedMps - kWalkSpeedMps));
		if (speed < kSprintSpeedMps)
			return std::lerp(motion.jog, motion.sprint, (speed - kJogSpeedMps) / (kSprintSpeedMps - kJogSpeedMps));
		return motion.sprint;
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
			bool  fighting = false;          // See StillFighting.
			bool  walking = false;           // From the last output.
			float vanillaOutSpeed = 0.0f;
			float speedScale = 1.0f;         // live Starfield SpeedMult ratio (1.0 when disabled)
			SurfaceMotion surface{};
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
			bool  walking = false;   // By a walk toggle or too heavy a load, not an aim or a block.
			bool  slowGait = false;  // Walking, or sneaking by choice. Starfield does both slower than we do.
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
			m_analogJogLatched = false;
		}

		[[nodiscard]] Output Resolve(const Input& in) noexcept
		{
			Output out{ .walking = in.walking };
			const float mag = std::clamp(in.inputMag, 0.0f, 1.0f);
			const float nativeScale = (std::isfinite(in.speedScale) && in.speedScale > 0.01f)
				? std::clamp(in.speedScale, 0.30f, 2.25f)
				: (in.speedScale <= 0.01f ? 0.0f : 1.0f);
			auto scaled = [&](float gait) {
				return nativeScale > 0.01f ? std::clamp(nativeScale * gait, 0.30f, 2.25f) : 0.0f;
			};
			out.effectiveSpeedScale = scaled(in.surface.walk);

			if (!HasActiveMoveInput(mag)) {
				m_analogJogLatched = false;
				return out;
			}

			// Honor explicit engine movement locks (scripted freeze, dialogue lock, OSF lock).
			if (NativeSpeedBlocksMovement(in.vanillaOutSpeed) || nativeScale <= 0.01f) {
				m_analogJogLatched = false;
				out.movementLocked = true;
				out.targetSpeedMps = 0.0f;
				return out;
			}

			// Starfield's vanillaOutSpeed reflects native SpeedMult, not external surface drag.
			const float walkCeiling = (in.sneaking ? 1.55f : (in.holstered ? 2.75f : 2.45f)) *
			                          std::max(0.35f, nativeScale);

			// Classify the engine's speed before applying a held or toggled sprint.
			// Normalize stick travel once so a partial jog is not mistaken for a walk cap.
			const float nativeFullSpeed = in.usingGamepadStick ? in.vanillaOutSpeed / mag : in.vanillaOutSpeed;
			// Aims and blocks can be as slow as a walk, or faster. Whoever walked before the fight walks until Starfield runs.
			constexpr float kFasterThanAims = 3.8f;
			const float fightCeiling = in.sneaking ? walkCeiling : kFasterThanAims * std::max(0.35f, nativeScale);
			out.walking = in.fighting ? in.walking && nativeFullSpeed < fightCeiling : nativeFullSpeed < walkCeiling;
			const bool nativeCappedToWalk = out.walking || nativeFullSpeed < walkCeiling;
			out.slowGait = out.walking || (in.sneaking && !nativeCappedToWalk);
			out.sprinting = in.sprinting && !in.sneaking && !nativeCappedToWalk;

			const float baseWalk = in.sneaking ? in.crouchWalkSpeedMps : in.walkSpeedMps;
			const float baseJog = in.sneaking ? in.crouchSpeedMps : in.jogSpeedMps;
			const float walkScale = scaled(in.surface.walk);
			const float jogScale = scaled(in.surface.jog);
			const float sprintScale = scaled(in.surface.sprint);

			if (!in.usingGamepadStick) {
				m_analogJogLatched = false;
				out.walkMode = nativeCappedToWalk;
				const float baseMax = out.sprinting ? in.sprintSpeedMps : (out.walking ? baseWalk : baseJog);
				const float gaitScale = out.sprinting ? sprintScale : (out.walkMode ? walkScale : jogScale);
				out.effectiveSpeedScale = gaitScale;
				out.targetSpeedMps = baseMax * gaitScale * mag;
				return out;
			}

			if (out.sprinting) {
				m_analogJogLatched = true;
				out.walkMode = false;
				out.effectiveSpeedScale = sprintScale;
				out.targetSpeedMps = in.sprintSpeedMps * sprintScale * std::clamp(mag, 0.75f, 1.0f);
				return out;
			}

			if (nativeCappedToWalk) {
				m_analogJogLatched = false;
			} else if (!m_analogJogLatched) {
				if (mag >= 0.72f) {
					m_analogJogLatched = true;
				}
			} else {
				if (mag <= 0.58f) {
					m_analogJogLatched = false;
				}
			}

			out.walkMode = !m_analogJogLatched;
			out.effectiveSpeedScale = out.walkMode ? walkScale : jogScale;
			if (out.walking) {
				// Over-encumbered / forced-walk cap: continuous fine crawl-to-walk speed across full stick travel.
				const float t = std::clamp((mag - 0.08f) / (1.00f - 0.08f), 0.0f, 1.0f);
				out.targetSpeedMps = baseWalk * walkScale * (0.35f + 0.65f * t);
			} else {
				// Strictly C0-continuous monotonic speed curve across mag in [0.08, 1.00]:
				//   [0.08, 0.65] -> 0.35*walk .. 1.00*walk (generous, stepless creep-to-NPC-walk range)
				//   [0.65, 1.00] -> 1.00*walk .. 1.00*jog  (zero velocity jump across 0.58/0.72 gait hysteresis)
				constexpr float kWalkKnee = 0.65f;
				const float jogMax = baseJog * jogScale;
				const float walkMax = std::min(baseWalk * walkScale, jogMax);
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

		void SeedAnalogJogLatched(bool latched) noexcept { m_analogJogLatched = latched; }
		[[nodiscard]] bool IsAnalogJogLatched() const noexcept { return m_analogJogLatched; }

	private:
		bool m_analogJogLatched = false;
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
		bool directional360Active,
		bool hasStrafeBank) noexcept
	{
		if (!directional360Active) {
			return hasStrafeBank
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
		bool enableCombatLocomotion,
		bool loweredWeapon360Active,
		bool forceTargetStrafe,
		bool hasHolsteredBank,
		bool hasCombatBank) noexcept
	{
		if (!enableCombatLocomotion) {
			return WeaponDrawnMotionPolicy::kYield;
		}
		if (loweredWeapon360Active && !forceTargetStrafe && hasHolsteredBank) {
			return WeaponDrawnMotionPolicy::kLowered360LowerBody;
		}
		return hasCombatBank
			? WeaponDrawnMotionPolicy::kCombatStrafeLowerBody
			: WeaponDrawnMotionPolicy::kYield;
	}

	// A fight starts with an aim or attack and lasts until the weapon is down again. Starfield also raises a weapon by
	// itself, while the player draws, swaps or reloads it. That changes neither the player's pace nor where the body faces.
	[[nodiscard]] constexpr bool StillFighting(bool fighting, std::uint8_t weaponState, bool lowered, bool engaged) noexcept
	{
		return weaponState != 0u && (engaged || (fighting && !lowered));
	}

	// Starfield keeps a gun up for several seconds after aiming, but 360 movement is back much sooner. Lower the gun when
	// the player runs off, or it points wherever they run.
	class RaisedGunRelease
	{
	public:
		static constexpr double kRetrySec = 0.5;        // Starfield blends a gun down within this.
		static constexpr double kAfterAttackSec = 1.5;  // Single shots on the run must not lower the gun in between.

		void Reset() noexcept { *this = {}; }

		// Returns whether to ask Starfield now. Firing and casting raise the gun without an aim.
		[[nodiscard]] bool Update(double nowSec, bool raisedOnTheMove, bool attacking) noexcept
		{
			if (attacking) m_nextSec = nowSec + kAfterAttackSec;
			if (!raisedOnTheMove || nowSec < m_nextSec) return false;
			m_nextSec = nowSec + kRetrySec;
			return true;
		}

	private:
		double m_nextSec = 0.0;
	};

	// Starfield runs faster with a raised weapon than we jog. The player keeps their own pace, and aims and blocks slow a
	// jog as in Starfield.
	[[nodiscard]] inline float DrawnSpeed(float nativeSpeedMps, const GaitSpeedResolver::Output& pace) noexcept
	{
		if (pace.targetSpeedMps <= 0.0f) return nativeSpeedMps;
		return pace.slowGait ? pace.targetSpeedMps : std::min(nativeSpeedMps, pace.targetSpeedMps);
	}

	// Engine-free state machine for 360° movement with a drawn weapon:
	//   - Allows free 360° roaming until the player starts a fight. Drawing, swapping, reloading and sheathing keep the
	//     body on its travel, although Starfield raises the weapon for them. Turning to the camera for that second would
	//     twist the body there and back.
	//   - Snaps with 0-frame latency straight into 8-way combat strafe the moment the player aims,
	//     fires, bashes/melees or throws a grenade with the weapon out, enters cover/slide/Zero-G/swim/ladder,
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
			bool         fighting = false;             // The last output, from either view.
			bool         isWeaponLowered = false;      // Relaxed (iSyncRelaxedReadyAlert==0) or GunDown (>0), and !iIsSighted
			bool         isAimingNative = false;       // iIsSighted
			bool         aimHeld = false;              // SecondaryAttack (RMB / LT)
			bool         attackHeld = false;           // PrimaryAttack (LMB / RT)
			bool         meleeHeld = false;            // Melee (V / RThumb)
			bool         altAttackHeld = false;        // AltAttack (G / RB throwable)
			bool         recentCombatInput = false;    // 1-frame tap guard via lastCombatInputNs
			bool         attackEventActive = false;    // WeaponFire / BashStart / ThrowStart, or an attack state in the graph
			bool         handlingWeapon = false;       // Drawing, swapping, reloading, or GunReady / GunAlert
			bool         blockedBySpecialState = false;// cover, slide, Zero-G, swimming, ladder
			bool         powerTargetAim = false;       // aimed Starborn Power cast window
			bool         isSittingOrSleeping = false;
			bool         osfBlocksLocomotion = false;
			double       restConfirmSec = 0.08;        // brief continuous-lowered confirmation before a fight ends
			double       combatRaiseHoldSec = 0.45;    // anti-flicker hold after combat input/event tap
			double       snapAlignWindowSec = 0.45;    // post-exit crosshair snap alignment ceiling
		};

		struct Output
		{
			bool active = false;
			bool justSnappedToCombat = false;
			bool combatSnapAlignActive = false;
			bool combatRaiseHeld = false;
			bool fighting = false;  // See StillFighting.
			bool atRest = false;    // Out and lowered, and nobody has used or handled it for a moment.
			bool drawKeeps360 = false;  // Holstered, and a draw now would leave 360 movement on.
		};

		void Reset() noexcept
		{
			*this = {};
		}

		void NotifySnapAligned() noexcept
		{
			m_hasSnapAlign = false;
		}

		[[nodiscard]] bool IsActive() const noexcept { return m_active; }

		[[nodiscard]] Output Update(const Input& in) noexcept
		{
			if (m_hasLastNow && (in.nowSec < m_lastNowSec - 0.05 || in.nowSec - m_lastNowSec > 10.0)) {
				Reset();
			}
			m_hasLastNow = true;
			m_lastNowSec = in.nowSec;

			const double confirmSec = std::clamp(in.restConfirmSec, 0.0, 0.50);
			const double raiseHoldSec = std::clamp(in.combatRaiseHoldSec, 0.0, 1.50);
			const double snapAlignSec = std::clamp(in.snapAlignWindowSec, 0.0, 1.50);

			// Aiming and attacking also draw a weapon that is away, and it is out before an ordinary click ends. So a press
			// from before it is out counts only if it goes on for longer. Starfield can begin the draw before we see the
			// press, and tells when it fires or swings sooner.
			constexpr double kDrawClickSec = 0.35;
			const bool drawing = in.weaponState == 1u || in.weaponState == 2u;
			const bool out = in.weaponState == 3u;
			const unsigned held = (in.aimHeld ? 1u : 0u) | (in.attackHeld ? 2u : 0u) | (in.meleeHeld ? 4u : 0u) | (in.altAttackHeld ? 8u : 0u);
			const bool newPress = (held & ~m_held) != 0u;
			const bool pressed = held != 0u || in.recentCombatInput;
			if (!pressed && !in.isAimingNative) {
				m_drawPressSec.reset();
			} else if (!out || !m_wasOut) {
				if (pressed && (newPress || !m_drawPressSec)) m_drawPressSec = in.nowSec;
			} else if (newPress) {
				m_drawPressSec.reset();
			}
			m_held = held;
			m_wasOut = out;
			const bool goesOn = held != 0u || in.isAimingNative;
			const bool onlyDraws = m_drawPressSec && (!goesOn || in.nowSec - *m_drawPressSec < kDrawClickSec);
			const bool engaged = out && (in.attackEventActive || ((pressed || in.isAimingNative) && !onlyDraws));

			if (engaged || drawing || in.handlingWeapon) {
				m_hasRaiseHold = true;
				m_raiseHoldUntilSec = in.nowSec + raiseHoldSec;
			} else if (m_hasRaiseHold && in.nowSec >= m_raiseHoldUntilSec) {
				m_hasRaiseHold = false;
			}
			const bool combatRaiseHeld = m_hasRaiseHold;

			if (in.weaponState != 3u || !in.isWeaponLowered || combatRaiseHeld) {
				m_loweredSinceSec.reset();
			} else if (!m_loweredSinceSec) {
				m_loweredSinceSec = in.nowSec;
			}
			const bool atRest = m_loweredSinceSec && in.nowSec - *m_loweredSinceSec >= confirmSec;
			const bool fighting = StillFighting(in.fighting, in.weaponState, atRest, engaged);

			// Holstered, out of 3P, paused, disabled, sitting, or OSF-blocked: deactivate cleanly without combat snap.
			if (in.weaponState == 0u || !in.featureEnabled || !in.inThirdPerson || in.paused ||
			    in.isSittingOrSleeping || in.osfBlocksLocomotion) {
				m_active = false;
				m_hasSnapAlign = false;
				return {
					.combatRaiseHeld = combatRaiseHeld,
					.fighting = fighting,
					.atRest = atRest,
					.drawKeeps360 = in.weaponState == 0u && in.featureEnabled && in.inThirdPerson && !in.paused &&
						!in.isSittingOrSleeping && !in.osfBlocksLocomotion && !in.blockedBySpecialState && !in.powerTargetAim,
				};
			}

			const bool wasActive = m_active;
			const bool nextActive = !fighting && !in.blockedBySpecialState && !in.powerTargetAim;
			const bool justSnappedToCombat = wasActive && !nextActive;
			if (justSnappedToCombat) {
				m_hasSnapAlign = true;
				m_snapAlignUntilSec = in.nowSec + snapAlignSec;
			} else if (nextActive || (m_hasSnapAlign && in.nowSec >= m_snapAlignUntilSec)) {
				m_hasSnapAlign = false;
			}

			m_active = nextActive;
			return {
				.active = m_active,
				.justSnappedToCombat = justSnappedToCombat,
				.combatSnapAlignActive = !m_active && m_hasSnapAlign,
				.combatRaiseHeld = combatRaiseHeld,
				.fighting = fighting,
				.atRest = atRest,
			};
		}

	private:
		bool   m_active = false;
		bool   m_wasOut = true;
		bool   m_hasRaiseHold = false;
		double m_raiseHoldUntilSec = 0.0;
		bool   m_hasSnapAlign = false;
		double m_snapAlignUntilSec = 0.0;
		bool   m_hasLastNow = false;
		double m_lastNowSec = 0.0;
		unsigned m_held = 0u;  // The buttons.
		std::optional<double> m_drawPressSec;
		std::optional<double> m_loweredSinceSec;
	};

	// Release-hysteresis guard for transient graph and actor interaction states.
	// Prevents frame-to-frame pose chatter when multi-stage interactions or animation mods
	// briefly drop a graph variable for 1-3 frames between sub-animations.
	class InteractionYieldGuard
	{
	public:
		struct Input
		{
			double nowSec = 0.0;
			bool   firstPersonPose = false;  // kOSFLease_FirstPersonPose held in first person.
			bool   animObjActive = false;
			bool   powerCastActive = false;
			bool   furnitureExit = false;
			bool   pairedAnim = false;
			bool   staggered = false;
			bool   paralyzed = false;
			bool   bleedingOut = false;
			bool   freeArms = false;        // Fists, or a lowered weapon that our arms take along.
			bool   armsBusy = false;        // Attacking, blocking, throwing, casting, drawing or holstering.
			bool   weaponAtRest = true;     // Nobody handles the weapon that the arms would take along. No hold follows.
			bool   armsSwinging = false;    // Travelling upright, so the arms can swing with the stride.
			double holdSec = 0.20;
			double powerCastHoldSec = 0.12;
		};

		static constexpr double kGuardHoldSec = 0.60;  // Keeps the guard up between punches.
		static constexpr double kRestHoldSec = 0.30;   // Outlasts the blend into Starfield's stance.

		struct Output
		{
			bool animObjHeld = false;
			bool powerCastHeld = false;
			bool fullBodyActionHeld = false;
			bool armsHeld = false;  // Starfield poses the free arms.

			[[nodiscard]] bool YieldsUpperBody() const noexcept
			{
				return animObjHeld || powerCastHeld || armsHeld;
			}
		};

		void Reset() noexcept
		{
			m_animObjHoldUntil = -1.0;
			m_powerCastHoldUntil = -1.0;
			m_fullBodyHoldUntil = -1.0;
			m_armsHoldUntil = -1.0;
			m_lastNowSec = -1.0;
		}

		[[nodiscard]] Output Update(const Input& in) noexcept
		{
			const double hold = std::clamp(in.holdSec, 0.0, 1.0);
			const double castHold = std::clamp(in.powerCastHoldSec, 0.0, 1.0);
			if (m_lastNowSec >= 0.0 && (in.nowSec < m_lastNowSec - 0.05 || in.nowSec - m_lastNowSec > 10.0)) {
				Reset();
			}
			m_lastNowSec = in.nowSec;

			// Starfield does not animate this model in first person, so it has no pose for these to hand back to.
			const bool animObjNow = in.animObjActive && !in.firstPersonPose;
			const bool powerCastNow = in.powerCastActive && !in.firstPersonPose;
			const bool staggerNow = in.staggered && !in.firstPersonPose;
			if (animObjNow) {
				m_animObjHoldUntil = in.nowSec + hold;
			}
			if (powerCastNow) {
				m_powerCastHoldUntil = in.nowSec + castHold;
			}
			const bool fullBodyNow = in.furnitureExit || in.pairedAnim || staggerNow || in.paralyzed || in.bleedingOut;
			if (fullBodyNow) {
				m_fullBodyHoldUntil = in.nowSec + hold;
			}
			if (in.armsBusy) {
				m_armsHoldUntil = in.nowSec + kGuardHoldSec;
			} else if (!in.armsSwinging) {
				m_armsHoldUntil = std::max(m_armsHoldUntil, in.nowSec + kRestHoldSec);
			}
			return {
				.animObjHeld = animObjNow || (m_animObjHoldUntil > 0.0 && in.nowSec < m_animObjHoldUntil),
				.powerCastHeld = powerCastNow || (m_powerCastHoldUntil > 0.0 && in.nowSec < m_powerCastHoldUntil),
				.fullBodyActionHeld = fullBodyNow || (m_fullBodyHoldUntil > 0.0 && in.nowSec < m_fullBodyHoldUntil),
				.armsHeld = in.freeArms && (!in.weaponAtRest || in.nowSec < m_armsHoldUntil),
			};
		}

	private:
		double m_animObjHoldUntil = -1.0;
		double m_powerCastHoldUntil = -1.0;
		double m_fullBodyHoldUntil = -1.0;
		double m_armsHoldUntil = -1.0;
		double m_lastNowSec = -1.0;
	};

	// Returns true when an active OSF scene has locked player movement input (so FilterMovementData /
	// ArbiterSetDelta must emit zero angular velocity and never rewrite root displacement even if raw
	// WASD keys are observed in UI::PerformInputProcessing before OSF InputService filters them).
	[[nodiscard]] inline bool IsOsfSceneMovementLocked(bool osfScenePlaying, float vanillaOutSpeed) noexcept
	{
		return osfScenePlaying && (vanillaOutSpeed <= 1e-4f);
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
		std::uint32_t flags,
		bool          hasDetailedFlags,
		bool          legacyPlaying,
		float         vanillaOutSpeed = 1.0f) noexcept
	{
		if (hasDetailedFlags) {
			const bool playing = (flags & OsfPlaybackFlags::kPlaying) != 0u;
			const bool anchored = (flags & OsfPlaybackFlags::kAnchored) != 0u;
			const bool drivesLowerBody = (flags & OsfPlaybackFlags::kDrivesLowerBody) != 0u;
			const bool locksInput = (flags & OsfPlaybackFlags::kLocksPlayerInput) != 0u;
			return {
				.playing = playing,
				.blocksLocomotion = anchored || drivesLowerBody || locksInput,
				.locksMovement = locksInput,
			};
		}
		return {
			.playing = legacyPlaying,
			.blocksLocomotion = legacyPlaying,
			.locksMovement = IsOsfSceneMovementLocked(legacyPlaying, vanillaOutSpeed),
		};
	}

	// Rotates camera-space input (rawX, rawY) into actor-local space given the difference
	// between actor heading and camera world yaw (Starfield clockwise heading convention).
	inline void RemapCameraInputToActorLocal(
		float  rawMoveX,
		float  rawMoveY,
		float  actorHeadingRad,
		float  camWorldYawRad,
		float& outLocalX,
		float& outLocalY) noexcept
	{
		const float alpha = WrapPi(actorHeadingRad - camWorldYawRad);
		const float c = std::cos(alpha);
		const float s = std::sin(alpha);
		outLocalX = rawMoveX * c - rawMoveY * s;
		outLocalY = rawMoveX * s + rawMoveY * c;
	}

	class DirectionalMath
	{
	public:
		void Reset() noexcept
		{
			m_brakeTimerSec = 0.0f;
			m_brakeScale = 1.0f;
			m_lastTurnSign = 1.0f;
		}

		// Advances character heading smoothly toward camera-relative movement intent,
		// detects sharp momentum reversals to engage a brief braking plant window,
		// and outputs both the updated heading and actor-local remapped movement input.
		[[nodiscard]] DirectionalOutput Step(
			float                    rawMoveX,
			float                    rawMoveY,
			bool                     sprintHeld,
			float                    camWorldYawRad,
			float                    actorHeadingRad,
			float                    velX,
			float                    velY,
			float                    deltaTime,
			const DirectionalConfig& cfg = {}) noexcept
		{
			DirectionalOutput out{};
			out.newHeadingRad = Wrap2Pi(actorHeadingRad);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float mag = std::min(1.0f, FastHypot2D(rawMoveX, rawMoveY));
			const float speed = FastHypot2D(velX, velY);

			if (mag <= cfg.inputDeadzone) {
				// Standing still / coasting: keep current character facing so player can freely orbit camera.
				m_brakeTimerSec = std::max(0.0f, m_brakeTimerSec - dt);
				m_brakeScale += (1.0f - m_brakeScale) * std::min(1.0f, dt * 18.0f);
				out.brakeScale = m_brakeScale;
				out.inReversalBrake = m_brakeTimerSec > 0.0f;
				return out;
			}

			// Desired travel yaw in Starfield's clockwise heading convention:
			// W (0,+1) -> camYaw, D (+1,0) -> camYaw + pi/2, S (0,-1) -> camYaw + pi, A (-1,0) -> camYaw - pi/2.
			const float inputAngle = std::atan2(rawMoveX, rawMoveY);
			const float desiredWorldYaw = Wrap2Pi(camWorldYawRad + inputAngle);
			float headingErr = WrapPi(desiredWorldYaw - actorHeadingRad);
			// Deterministic tie-breaker near exact +-180 deg so reversals commit cleanly to one side.
			if (std::abs(headingErr) > kPi - 0.06f) {
				headingErr = std::copysign(std::abs(headingErr), m_lastTurnSign);
			} else if (std::abs(headingErr) > 0.15f) {
				m_lastTurnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
			}

			// Check momentum reversal against actual travel velocity vector.
			bool sharpReversal = false;
			if (speed >= cfg.reversalMinSpeedMps) {
				const float desDirX = std::sin(desiredWorldYaw);
				const float desDirY = std::cos(desiredWorldYaw);
				const float velDot = (velX * desDirX + velY * desDirY) / speed;
				// cos(110 deg) = -0.342
				const float cosThresh = std::cos(cfg.reversalAngleThresholdRad);
				if (velDot < cosThresh && std::abs(headingErr) >= cfg.reversalAngleThresholdRad * 0.75f) {
					sharpReversal = true;
				}
			}

			if (sharpReversal && m_brakeTimerSec <= 0.0f) {
				m_brakeTimerSec = cfg.reversalBrakeDurationSec;
			}
			if (m_brakeTimerSec > 0.0f) {
				m_brakeTimerSec = std::max(0.0f, m_brakeTimerSec - dt);
				// End braking early once character has already pivoted within 65 deg of new travel direction.
				if (std::abs(headingErr) < 1.13f && speed < 1.8f) {
					m_brakeTimerSec = 0.0f;
				}
			}

			const float targetBrake = (m_brakeTimerSec > 0.0f) ? cfg.reversalBrakeInputScale : 1.0f;
			const float brakeSmoothRate = (m_brakeTimerSec > 0.0f) ? 35.0f : 18.0f;
			m_brakeScale += (targetBrake - m_brakeScale) * std::min(1.0f, dt * brakeSmoothRate);

			// Select turn rate: smooth GASP-matched pivot speed on 180-deg reversal, snappy starts from rest.
			float turnRate = cfg.jogTurnRateRadPerSec;
			if (m_brakeTimerSec > 0.0f || std::abs(headingErr) > cfg.reversalAngleThresholdRad) {
				turnRate = cfg.reversalTurnRateRadPerSec;
			} else if (speed < 0.8f) {
				turnRate = cfg.standTurnRateRadPerSec;
			} else if (sprintHeld || speed > 5.8f) {
				turnRate = cfg.sprintTurnRateRadPerSec;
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
			out.newHeadingRad = Wrap2Pi(actorHeadingRad + step);
			out.brakeScale = m_brakeScale;
			out.inReversalBrake = m_brakeTimerSec > 0.0f;

			// Remap camera-relative input into the new actor-local frame & apply reversal braking scale.
			float locX = 0.0f, locY = 0.0f;
			RemapCameraInputToActorLocal(rawMoveX, rawMoveY, out.newHeadingRad, camWorldYawRad, locX, locY);
			out.remappedMoveX = locX * m_brakeScale;
			out.remappedMoveY = locY * m_brakeScale;
			return out;
		}

		[[nodiscard]] bool  InReversalBrake() const noexcept { return m_brakeTimerSec > 0.0f; }

	private:
		float m_brakeTimerSec = 0.0f;
		float m_brakeScale = 1.0f;
		float m_lastTurnSign = 1.0f;
	};
}
