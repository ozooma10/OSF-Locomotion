#pragma once

#include "Input/InputBindings.h"

#include <cstdint>

namespace OSF::Locomotion::Input
{
	struct Snapshot
	{
		float         moveX = 0.0f;
		float         moveY = 0.0f;
		HeldActions   held{};
		bool          usingGamepadStick = false;
		std::uint64_t lastChangeNs = 0;
		std::uint64_t lastCombatInputNs = 0;
		std::uint32_t markerId = 0;

		[[nodiscard]] bool IsHeld(Action action) const noexcept { return held.IsHeld(action); }
	};

	[[nodiscard]] bool Install();
	[[nodiscard]] Snapshot ReadSnapshot() noexcept;
	void ResetState() noexcept;
}
