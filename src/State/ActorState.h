#pragma once

#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::State
{
	// The pin exposes both state words but has no named sprint, furniture or
	// weapon masks. Read the same packed fields in movement and pose sampling.
	static_assert(offsetof(RE::Actor, actorState1) == 0xF8);
	static_assert(offsetof(RE::Actor, actorState2) == 0xFC);

	[[nodiscard]] inline bool IsSprinting(const RE::ActorState& state) noexcept
	{
		return (state.actorState1 & (1u << 8)) != 0;
	}

	[[nodiscard]] inline bool IsSittingOrSleeping(const RE::ActorState& state) noexcept
	{
		return (state.actorState1 & (0x7u << 14)) != 0;
	}

	[[nodiscard]] inline std::uint8_t WeaponState(const RE::ActorState& state) noexcept
	{
		return static_cast<std::uint8_t>(state.actorState2 & 0x7u);
	}
}
