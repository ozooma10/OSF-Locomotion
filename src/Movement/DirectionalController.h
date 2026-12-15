#pragma once

// Camera-relative movement and reversal braking for Starfield 1.16.244.0.
//
// Hooks guarded by Address Library and runtime layout checks:
//   - ThirdPersonState (VTABLE 459751) slot 12 (Update) & slot 22 (IsFreeRotationEnabled)
//   - PlayerControls__MovementHandler (VTABLE 433596) slot 10 (Update)

#include "Animation/ContextualGaze.h"
#include "BuildConfig.h"
#include "Movement/SmoothMover.h"
#if OSF_LOCOMOTION_DEV_TELEMETRY
#include "Telemetry/MovementTrace.h"
#endif

#include <cstdint>

namespace OSF::Locomotion::Movement
{
	class DirectionalController
	{
	public:
		static DirectionalController& GetSingleton();

		[[nodiscard]] bool CheckRuntimeLayout() const noexcept;
		void SetRawLayoutSupport(bool a_supported) noexcept;

		// Installs the 1.16.244 hooks and sets initial enabled state from the DirectionalMovement setting.
		bool InstallHooks();

		void SetEnabled(bool a_enabled) noexcept;
		// Disables 360° directional & combat movement helpers when the active 3P player skeleton
		// lacks core locomotion bones, ensuring full fail-to-vanilla parity without altering user toggles.
		void SetRigCompatible(bool a_compatible) noexcept;
		[[nodiscard]] bool IsEnabled() const noexcept;
		[[nodiscard]] bool IsActive() const noexcept;
		[[nodiscard]] bool IsLoweredWeapon360Active() const noexcept;
		[[nodiscard]] bool IsCombatSnapAlignActive() const noexcept;
		[[nodiscard]] bool InReversalBrake() const noexcept;
		[[nodiscard]] bool InReversalPivot() const noexcept;
		[[nodiscard]] float CommittedTurnSign() const noexcept;
		[[nodiscard]] float ActiveTurnSign() const noexcept;
		[[nodiscard]] bool IsWalkMode() const noexcept;
		[[nodiscard]] bool IsSprinting() const noexcept;
		[[nodiscard]] float LiveSpeedScale() const noexcept;
		[[nodiscard]] float DesiredTargetSpeedMps() const noexcept;
		[[nodiscard]] bool IsScannerOpen() const noexcept;

		// Allows/disallows UE 5.8 SmoothMover 2D capsule velocity takeover (true only during grounded
		// holstered 3P motion matching; false on jump/airborne/activate/weapon-drawn/F6-OFF).
		void SetSmoothMoverAllowed(bool a_allowed) noexcept;
		// Allows/disallows velocity-only UE 5.8 Combat Strafe SmoothMover physics during grounded
		// weapon-drawn 3P motion matching (leaves Starfield's native combat facing, ADS speed, aim,
		// recoil, and cover completely untouched).
		void SetCombatSmoothMoverAllowed(bool a_allowed) noexcept;
		// When true (airborne jump/fall, boostpack, mantling, Zero-G, swimming, ladder, cover, combat slide),
		// yields BOTH SmoothMover AND the 360-degree fallback redirection so Havok owns air/mantle/boost natively.
		void SetNativeMovementOverride(bool a_override) noexcept;
		// Updates live player sneak/crouch stance (from Starfield's bIsSneaking graph variable)
		// so SmoothMover caps crouch velocity cleanly to match GASP Crouch locomotion clips.
		void SetSneaking(bool a_sneaking) noexcept;
		// Enables temporary camera-crosshair aim-facing & 8-way strafe SmoothMover during holstered
		// aimed Starborn Power casts (CastTargetStart -> SpellFireLeftHand + follow-through) without
		// disarming ThirdPersonState or bUseScreenSpaceMovement.
		void SetPowerTargetAimActive(bool a_active) noexcept;
		// Blocks Weapon-Lowered Free-360° during special native states (cover, slide, Zero-G, swim, ladder)
		// without blocking normal jumps while carrying a lowered weapon.
		void SetLoweredWeapon360Blocked(bool a_blocked) noexcept;
		// Yield third-person facing to interactions without tying free look to every airborne pose.
		void SetInteractionFacingBlocked(bool a_blocked) noexcept;

		// Feeds latest smoothed capsule world velocity (m/s) from LocomotionDriver/Telemetry.
		void UpdateCapsuleVelocity(float a_velX, float a_velY) noexcept;

		// Synchronized snapshot of SmoothMover's noiseless analytical 2D velocity and Starfield's
		// authoritative physics simulation delta (shared between SmoothMover and LocomotionDriver
		// to eliminate clock beat judder and velocity finite-difference lag).
		struct AuthoritativeMotionSample
		{
			bool                         hasVelocity = false;
			float                        velX = 0.0f;
			float                        velY = 0.0f;
			StopHeading                  stopHeading{};
			bool                         hasSimDt = false;
			float                        simDt = 0.0f;
			std::uint16_t                releasedKey = 0;  // Single key or diagonal ahead of the UI queue for this tick.
			bool                         hasMoverState = false;
			SmoothMover::PredictionState moverState{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
			Telemetry::MovementTrace     trace{};
#endif
		};
		[[nodiscard]] AuthoritativeMotionSample ReadAuthoritativeMotion() const noexcept;

		// Publishes live clip root-motion speed, apex phase, and scaled CW yaw rate for 1:1 SmoothMover Turn_180 / Stop coupling.
		void UpdateRootMotionDrive(
			RootMotionMode a_mode,
			float          a_speedMps,
			bool           a_postApex,
			float          a_yawRateCw = 0.0f,
			bool           a_hasYawRate = false,
			float          a_stopHeadingRad = 0.0f) noexcept;
		void ClearRootMotionDrive() noexcept;

		// Returns exact camera world yaw (currentYaw + freeRotationX when free-orbiting) if valid.
		[[nodiscard]] bool TryGetCameraWorldYaw(float& a_outYawRad) const noexcept;
		// Returns exact camera vertical pitch (+ = looking up, - = looking down) from cameraRoot if valid.
		[[nodiscard]] bool TryGetCameraWorldPitch(float& a_outPitchRad) const noexcept;
		// Returns true when Starfield's ThirdPersonState is currently in free-orbit or vanity camera mode
		// (camera yaw is detached from actor combat aim/facing).
		[[nodiscard]] bool IsCameraFreeOrbiting() const noexcept;
		// Returns the latest main-thread throttled snapshot of nearby speaking NPCs & companions.
		[[nodiscard]] Animation::GazePoiSnapshot ReadGazePoiSnapshot() const noexcept;

		// Live snapshot of Starfield's bhkCharacterController wall-contact / capsule radius state
		// (verified 1.16.244.0 @ 0x141a2ee00..0x141a2efb9: +0x120 outward wall normal, +0x3B0 radius, +0x4B3 wall contact).
		struct HavokContactSnapshot
		{
			bool  valid = false;
			bool  wallContact = false;
			float capsuleRadiusM = 0.35f;
			float wallNormal[3]{ 0.0f, 0.0f, 0.0f };
		};
		[[nodiscard]] HavokContactSnapshot ReadPlayerHavokContact() const noexcept;

		// Lightweight main-thread hook from InputObserver: disarms third-person directional
		// ownership immediately when leaving 3rd-person (where ThirdPersonState::Update stops ticking).
		void SyncMenuAndCameraState() noexcept;

		void OnWorldReset();

	private:
		DirectionalController() = default;
	};
}
