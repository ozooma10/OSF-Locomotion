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
	[[nodiscard]] bool CheckRuntimeLayout() noexcept;
	void SetRawLayoutSupport(bool supported) noexcept;

	// Installs the 1.16.244 hooks and sets initial enabled state from the DirectionalMovement setting.
	[[nodiscard]] bool InstallHooks();

	// Disables 360° directional & combat movement helpers when the active 3P player skeleton
	// lacks core locomotion bones, ensuring full fail-to-vanilla parity without altering user toggles.
	void SetRigCompatible(bool compatible) noexcept;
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

	// Allows/disallows UE 5.8 SmoothMover 2D capsule velocity takeover (true only during grounded
	// holstered 3P motion matching; false on jump/airborne/activate/weapon-drawn/F6-OFF).
	void SetSmoothMoverAllowed(bool allowed) noexcept;
	// Allows/disallows velocity-only UE 5.8 Combat Strafe SmoothMover physics during grounded
	// weapon-drawn 3P motion matching (leaves Starfield's native combat facing, ADS speed, aim,
	// recoil, and cover completely untouched).
	void SetCombatSmoothMoverAllowed(bool allowed) noexcept;
	// When true (airborne jump/fall, boostpack, mantling, Zero-G, swimming, ladder, cover, combat slide),
	// yields BOTH SmoothMover AND the 360-degree fallback redirection so Havok owns air/mantle/boost natively.
	void SetNativeMovementOverride(bool overrideNative) noexcept;
	// Updates live player sneak/crouch stance (from Starfield's bIsSneaking graph variable)
	// so SmoothMover caps crouch velocity cleanly to match GASP Crouch locomotion clips.
	void SetSneaking(bool sneaking) noexcept;
	// Enables temporary camera-crosshair aim-facing & 8-way strafe SmoothMover during holstered
	// aimed Starborn Power casts (CastTargetStart -> SpellFireLeftHand + follow-through) without
	// disarming ThirdPersonState or bUseScreenSpaceMovement.
	void SetPowerTargetAimActive(bool active) noexcept;
	// Blocks Weapon-Lowered Free-360° during special native states (cover, slide, Zero-G, swim, ladder)
	// without blocking normal jumps while carrying a lowered weapon.
	void SetLoweredWeapon360Blocked(bool blocked) noexcept;
	// Yield third-person facing to interactions without tying free look to every airborne pose.
	void SetInteractionFacingBlocked(bool blocked) noexcept;
	// Hold the 360-degree launch heading during a combat slide so Starfield's native slide
	// impulse travels straight along the sprint direction instead of snapping toward camera yaw.
	void SetSlideHeadingLock(bool active) noexcept;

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
