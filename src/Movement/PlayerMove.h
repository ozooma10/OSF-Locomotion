#pragma once

#include "API/CharacterBusCore.h"
#include "Movement/DirectionalMath.h"

#include <optional>

namespace OSF::Locomotion::Movement
{
	// One PlayerCharacter::ApplyMovement call. The arbiter and direct touchdown
	// commit share the same drive, including when a provider updates mid-step.
	struct PlayerMove
	{
		bool  active = false;
		bool  seated = false;
		float dt = 0.0f;
		bool  appliedDelta = false;
		bool  ownTravel = false;  // XY is where we steer, not Starfield's root motion.
		bool  smoothGround = false;
		bool  addedZ = false;
		std::optional<API::ActiveMovementDriveSnapshot> drive;

		[[nodiscard]] const API::ActiveMovementDriveSnapshot& ResolveDrive(
			API::CharacterBusCore& bus, std::uint64_t nowNs) noexcept
		{
			if (!drive) drive = bus.QueryActiveMovementDrive(nowNs, API::CharacterBusCore::DriveUse::kApply);
			return *drive;
		}

		// Reproject XY after the final heading is known. Additive Z is a displacement
		// already carried by the arbiter's output, unlike the absolute overrides.
		bool ApplyTranslation(float heading, float* delta) noexcept
		{
			if (!drive || !drive->active) return false;
			const auto flags = drive->flags;
			if (!(flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ))) return false;
			if (flags & kOSFMoveDrive_OverrideXY) {
				Math::WorldDeltaToActorLocal(drive->velWorld[0] * dt, drive->velWorld[1] * dt, heading, delta[0], delta[1]);
				ownTravel = true;
			}
			if (flags & kOSFMoveDrive_OverrideZ) {
				delta[2] = drive->velWorld[2] * dt;
			} else if ((flags & kOSFMoveDrive_AdditiveZ) && !addedZ) {
				delta[2] += drive->velWorld[2] * dt;
				addedZ = true;
			}
			appliedDelta = true;
			smoothGround = false;
			return true;
		}
	};
}
