#pragma once

#include <cstdint>

namespace OSF::Locomotion::Telemetry
{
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
}
