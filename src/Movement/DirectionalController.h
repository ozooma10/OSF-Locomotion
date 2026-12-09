#pragma once

// Phase 3: Built-in 360-degree directional facing & velocity-coupled reversal braking
// for Starfield 1.16.244.0.
//
// Hooks (all vtable-RTTI & exact-version guarded):
//   - ThirdPersonState (VTABLE 459751) slot 12 (Update) & slot 22 (IsFreeRotationEnabled)
//   - PlayerControls__MovementHandler (VTABLE 433596) slot 10 (Update)
//
// Coexistence:
//   - If Stride (DyMC.dll) is detected at boot, starts in STANDBY (disabled) so it never
//     fights Stride's camera hooks. Press F6 to toggle locomotion live, or disable Stride in MO2 to
//     auto-enable OSF Locomotion's built-in 360-degree directional movement.

#include "Movement/SmoothMover.h"

#include <cstdint>

namespace OSF::Locomotion::Movement
{
	class DirectionalController
	{
	public:
		static DirectionalController& GetSingleton();

		void SetRawLayoutSupport(bool a_supported) noexcept;

		// Installs the 1.16.244 hooks and sets initial enabled state (ON if Stride absent, STANDBY if Stride present).
		bool InstallHooks();

		void SetEnabled(bool a_enabled) noexcept;
		// Explicit F6 master toggle override: when toggling ON while Stride is present in Auto mode,
		// allows user to manually override standby until next restart or setting change.
		void SetMasterToggle(bool a_enabled) noexcept;
		[[nodiscard]] bool IsEnabled() const noexcept;
		[[nodiscard]] bool IsActive() const noexcept;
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
		// Updates live jump/fall/boostpack airborne flag for AAA dynamic airborne camera open-up.
		void SetAirborneForCamera(bool a_airborne) noexcept;

		// Feeds latest smoothed capsule world velocity (m/s) from LocomotionDriver/Telemetry.
		void UpdateCapsuleVelocity(float a_velX, float a_velY) noexcept;

		// Lock-free snapshot of SmoothMover's noiseless analytical 2D velocity and Starfield's
		// authoritative physics simulation delta (shared across SmoothMover, LocomotionDriver,
		// and CameraSpring to eliminate 3-clock beat judder and 55ms velocity finite-difference lag).
		struct AuthoritativeMotionSample
		{
			bool  hasVelocity = false;
			float velX = 0.0f;
			float velY = 0.0f;
			bool  hasSimDt = false;
			float simDt = 0.0f;
		};
		[[nodiscard]] AuthoritativeMotionSample ReadAuthoritativeMotion() const noexcept;

		// Triggers zero-overshoot critically damped tactile camera responses:
		//   - NotifyLandingImpact: downward cushion synced to GASP landing knee compression.
		//   - NotifyThrustKick: brief elastic pull-back on Boostpack ignition or Grav Dash launch.
		void NotifyLandingImpact(float a_impactSpeedMps, bool a_isHeavyLanding, bool a_wearingSpacesuit) noexcept;
		void NotifyThrustKick(bool a_isGravDash) noexcept;

		// Publishes live clip root-motion speed, apex phase, and scaled CW yaw rate for 1:1 SmoothMover Turn_180 / Stop coupling.
		void UpdateRootMotionDrive(
			RootMotionMode a_mode,
			float          a_speedMps,
			bool           a_postApex,
			float          a_yawRateCw = 0.0f,
			bool           a_hasYawRate = false) noexcept;
		void ClearRootMotionDrive() noexcept;

		// Returns exact camera world yaw (currentYaw + freeRotationX when free-orbiting) if valid.
		[[nodiscard]] bool TryGetCameraWorldYaw(float& a_outYawRad) const noexcept;
		// Returns exact camera vertical pitch (+ = looking up, - = looking down) from cameraRoot if valid.
		[[nodiscard]] bool TryGetCameraWorldPitch(float& a_outPitchRad) const noexcept;
		// Returns true when Starfield's ThirdPersonState is currently in free-orbit or vanity camera mode
		// (camera yaw is detached from actor combat aim/facing).
		[[nodiscard]] bool IsCameraFreeOrbiting() const noexcept;

		// Lightweight main-thread hook from InputObserver: restores vanilla FOV immediately when
		// entering menus or leaving 3rd-person (where ThirdPersonState::Update stops ticking).
		void SyncMenuAndCameraState() noexcept;

		void OnWorldReset();

	private:
		DirectionalController() = default;
	};
}
