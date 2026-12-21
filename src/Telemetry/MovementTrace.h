#pragma once

#include <cstdint>

namespace OSF::Locomotion::Telemetry
{
#if OSF_LOCOMOTION_DEV_TELEMETRY
	// Per-world totals. Compare consecutive recording rows to include
	// player graph events that arrived between two compose calls.
	struct FootstepTrace
	{
		std::uint32_t emitted = 0;
		std::uint32_t suppressed = 0;
		std::uint32_t forwarded = 0;
		std::uint32_t bus = 0;
	};
#endif

	// Dev CSV only. Zero timestamps indicate that the filter or commit wasn't
	// observed. Repeated filter timestamps identify reuse across compose frames.
	struct MovementTrace
	{
		std::int64_t filterQpc = 0;
		std::int64_t commitQpc = 0;
		float        inputX = 0.0f;
		float        inputY = 0.0f;
		float        nativeSpeed = -1.0f;
		bool         movementLocked = false;
		bool         earlyRelease = false;
		float        cmdVelX = 0.0f;
		float        cmdVelY = 0.0f;
		float        commitLocalX = 0.0f;
		float        commitLocalY = 0.0f;
		float        commitHeading = 0.0f;
		float        stopHeading = -1.0f;  // Bounded filter target, negative when no stop owns yaw.
	};

	struct WallReachTrace
	{
		float distance = 0.0f;
		float requested = 0.0f;
		float facingDot = 0.0f;
		float weight = 0.0f;
		float take = 0.0f;
		float wristClearance[2]{};  // [0]=left, [1]=right
		float wristZ[2]{};          // [0]=left, [1]=right
	};

	struct WallResponseTrace
	{
		float normalX = 0.0f;
		float normalY = 0.0f;
		float gap = 0.0f;
		float normalStep = 0.0f;
		float alongStep = 0.0f;
		float retained = 0.0f;
		float planted = 0.0f;
	};

	struct WallStepTrace
	{
		float side = 0.0f;
		float phase = 0.0f;
		float holdXY = 0.0f;
		float dz = 0.0f;
		float supportToeZ = 0.0f;
		float otherToeZ = 0.0f;
	};

	// Dev CSV wall/airborne diagnostic fields (matches ws_*, step_*, air_*, visual_yaw columns).
	struct WallStudyTrace
	{
		WallReachTrace    reach{};
		WallResponseTrace response{};
		WallStepTrace     step{};
		float             wearingSpacesuit = 0.0f;
		float             mantling = 0.0f;
		float             weaponState = 0.0f;
		float             flatWallFloor = 0.0f;
		float             braking = 0.0f;
		float             airPhase = 0.0f;
		float             airYaw = 0.0f;
		float             airVelX = 0.0f;
		float             airVelY = 0.0f;
		float             visualYaw = 0.0f;
	};
}
