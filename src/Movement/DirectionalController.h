#pragma once

// Camera-relative movement and reversal braking for Starfield 1.16.244.0.

#include "BuildConfig.h"
#include "Config/LocomotionConfig.h"
#include "Movement/AnimationHandoff.h"
#include "Movement/MovementHandoff.h"

namespace OSF::Locomotion::Movement::Directional
{
	[[nodiscard]] bool InstallHooks();  // At plugin load. The 1.16.244 hooks pass through until GameplayReady.
	void InstallLateHooks();            // At kPostPostDataLoad, once other mods have installed theirs.
	void Start();                       // Takes the initial state from the settings. Call once, before MarkGameplayReady.

	// Hands one finished pose frame to movement. Call once per frame, after clip selection.
	void PublishAnimation(const AnimationFeedback& feedback) noexcept;
	void SetSneaking(bool sneaking) noexcept;

	// Everything animation needs from movement this frame. Read it once and pass it along.
	[[nodiscard]] MovementFrame ReadMovement() noexcept;
	void EndSettingsCompose(const Config::SettingsSnapshot& settings, bool busy) noexcept;
	void ResetSettingsPose() noexcept;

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

	// Which movement mode drives the player right now.
	struct DriveStatus
	{
		bool thirdPerson360 = false;
		bool firstPerson = false;
		bool screenSpaceSetting = false;  // Starfield's own setting, which 360 movement needs on.
	};
	[[nodiscard]] DriveStatus ReadDriveStatus() noexcept;

	void OnWorldReset();
}
