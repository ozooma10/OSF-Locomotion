#pragma once

// Camera-relative movement and reversal braking for Starfield 1.16.244.0.

#include "BuildConfig.h"
#include "Config/LocomotionConfig.h"
#include "Movement/SmoothMover.h"
#if OSF_LOCOMOTION_DEV_TELEMETRY
#include "Telemetry/MovementTrace.h"
#endif

#include <cstdint>

namespace OSF::Locomotion::Movement::Directional
{
	// Installs the 1.16.244 hooks and sets initial enabled state from the DirectionalMovement setting.
	[[nodiscard]] bool InstallHooks();

	// Consolidated per-frame movement control flags published by LocomotionDriver.
	struct MovementControlState
	{
		bool rigCompatible = false;
		bool sneaking = false;
		bool smoothMoverAllowed = false;
		bool combatSmoothAllowed = false;
		bool nativeMovementOverride = false;
		bool powerTargetAimActive = false;
		bool loweredWeapon360Blocked = false;
		bool interactionFacingBlocked = false;
		bool slideHeadingLock = false;
	};

	void PublishControlState(const MovementControlState& state) noexcept;
	void SetRigCompatible(bool compatible) noexcept;
	void SetSneaking(bool sneaking) noexcept;

	[[nodiscard]] bool IsEnabled() noexcept;
	[[nodiscard]] bool IsLoweredWeapon360Active() noexcept;
	[[nodiscard]] bool IsCombatSnapAlignActive() noexcept;
	[[nodiscard]] bool InReversalBrake() noexcept;
	[[nodiscard]] bool InReversalPivot() noexcept;
	[[nodiscard]] float CommittedTurnSign() noexcept;
	[[nodiscard]] float ActiveTurnSign() noexcept;
	[[nodiscard]] bool IsWalkMode() noexcept;
	[[nodiscard]] bool IsSprinting() noexcept;
	[[nodiscard]] float LiveSpeedScale() noexcept;
	[[nodiscard]] float DesiredTargetSpeedMps() noexcept;
	[[nodiscard]] bool IsScannerOpen() noexcept;

	// Feeds latest smoothed capsule world velocity (m/s) from LocomotionDriver/Telemetry.
	void UpdateCapsuleVelocity(float velX, float velY) noexcept;

	// Synchronized snapshot of SmoothMover's noiseless analytical 2D velocity and Starfield's
	// authoritative physics simulation delta (shared between SmoothMover and LocomotionDriver
	// to eliminate clock beat judder and velocity finite-difference lag).
	struct AuthoritativeMotionSample
	{
		Config::SettingsSnapshot     settings;
		bool                         braking = false;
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
	[[nodiscard]] AuthoritativeMotionSample ReadAuthoritativeMotion() noexcept;
	void EndSettingsCompose(const Config::SettingsSnapshot& settings, bool busy) noexcept;
	void ResetSettingsPose() noexcept;

	// Publishes live clip root-motion speed, apex phase, and scaled CW yaw rate for 1:1 SmoothMover Turn_180 / Stop coupling.
	void UpdateRootMotionDrive(
		RootMotionMode mode,
		float          speedMps,
		bool           postApex,
		float          yawRateCw = 0.0f,
		bool           hasYawRate = false,
		float          stopHeadingRad = 0.0f) noexcept;
	void ClearRootMotionDrive() noexcept;

	// Returns the cached world heading in radians. It already includes any orbit rotation.
	[[nodiscard]] bool TryGetCameraWorldYaw(float& outYawRad) noexcept;
	// Returns exact camera vertical pitch (+ = looking up, - = looking down) from cameraRoot if valid.
	[[nodiscard]] bool TryGetCameraWorldPitch(float& outPitchRad) noexcept;
	// Returns true when Starfield's ThirdPersonState is currently in free-orbit or vanity camera mode
	// (camera yaw is detached from actor combat aim/facing).
	[[nodiscard]] bool IsCameraFreeOrbiting() noexcept;

	// Live snapshot of Starfield's bhkCharacterController wall-contact / capsule radius state
	// (verified 1.16.244.0 @ 0x141a2ee00..0x141a2efb9: +0x120 outward wall normal, +0x3B0 radius, +0x4B3 wall contact).
	struct HavokContactSnapshot
	{
		bool  valid = false;
		bool  wallContact = false;
		float capsuleRadiusM = 0.35f;
		float wallNormal[3]{ 0.0f, 0.0f, 0.0f };
	};
	[[nodiscard]] HavokContactSnapshot ReadPlayerHavokContact() noexcept;

	// Lightweight main-thread hook from InputObserver: disarms third-person directional
	// ownership immediately when leaving 3rd-person (where ThirdPersonState::Update stops ticking).
	void SyncMenuAndCameraState() noexcept;

	void OnWorldReset();
}
