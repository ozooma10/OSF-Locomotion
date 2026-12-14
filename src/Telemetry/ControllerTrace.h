#pragma once

#include <cstdint>
#include <mutex>

namespace OSF::Locomotion::Telemetry
{
	// Workbench only. Capture the player controller independently of the
	// movement filter so the F6-off comparison has the same observations.
	struct ControllerTrace
	{
		std::int64_t qpc{};
		std::uint32_t steps{};
		float stepDt{}, remainder{}, inputDt{}, controllerDt{};
		float inputX{}, inputY{}, desiredX{}, desiredY{};
		float actorX{}, actorY{};
		bool interpolated{};
		float projectedX{}, projectedY{};
		alignas(16) float before[4]{};
		alignas(16) float after[4]{};
	};

	inline std::mutex controllerTraceLock;
	inline ControllerTrace lastControllerTrace;
}
