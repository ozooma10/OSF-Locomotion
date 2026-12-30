#pragma once

#include "API/CharacterBusCore.h"
#include "Math/Vec2.h"
#include "Movement/AnimationHandoff.h"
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
		bool  smoothGround = false;
		bool  addedZ = false;
		MeleeStep meleeStep{};
		MeleeFacing meleeFacing{};
		std::optional<API::ActiveMovementDriveSnapshot> drive;

		[[nodiscard]] const API::ActiveMovementDriveSnapshot& ResolveDrive(
			API::CharacterBusCore& bus, std::uint64_t nowNs) noexcept
		{
			if (!drive) drive = bus.QueryActiveMovementDrive(nowNs, API::CharacterBusCore::DriveUse::kApply);
			return *drive;
		}

		// The engine may damp or discard filter yaw. Author the final turn
		// before projecting the step, including an idle or planted interval.
		void FaceMelee(float heading, float& yaw, float* delta) const noexcept
		{
			if (!meleeFacing.active || !active || seated || !drive || drive->active) return;
			CommitHeadingDelta(meleeFacing.Turn(heading, dt), yaw, appliedDelta, delta[0], delta[1]);
		}

		// A native swing can already carry displacement. Replace its XY at both
		// hooks with the same local step and let the controller resolve contact.
		bool ApplyMeleeStep(float* delta, float heading = 0.f) noexcept
		{
			if (!meleeStep.active || !active || seated || !drive || drive->active) return false;
			Math::Vec2 velocity{ meleeStep.rightMps, meleeStep.forwardMps };
			const auto axis = meleeFacing.committed ? meleeFacing.target : meleeStep.travelYaw;
			if (axis) velocity = Math::Turned(velocity, *axis - heading);
			delta[0] = velocity.x * dt;
			delta[1] = velocity.y * dt;
			appliedDelta = true;
			smoothGround = false;
			return true;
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
