#pragma once

// Camera-relative movement and reversal braking for Starfield 1.16.244.0.

#include "BuildConfig.h"
#include "Config/LocomotionConfig.h"
#include "Movement/MovementHandoff.h"
#include "Movement/SmoothMover.h"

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

	// Feeds latest smoothed capsule world velocity (m/s) from LocomotionDriver/Telemetry.
	void UpdateCapsuleVelocity(float velX, float velY) noexcept;

	// Everything animation needs from movement this frame. Read it once and pass it along.
	[[nodiscard]] MovementFrame ReadMovement() noexcept;
	void EndSettingsCompose(const Config::SettingsSnapshot& settings, bool busy) noexcept;
	void ResetSettingsPose() noexcept;

	// Publishes live clip root-motion speed, apex phase, and scaled CW yaw rate for 1:1 SmoothMover Turn_180 / Stop coupling.
	void UpdateRootMotionDrive(const RootMotionDrive& drive) noexcept;
	void ClearRootMotionDrive() noexcept;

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
