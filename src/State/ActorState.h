#pragma once

#include "State/FurnitureStage.h"

#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::State
{
	// The pin exposes both state words but lacks names for these masks.
	// Read the same packed fields in movement and pose sampling.
	static_assert(offsetof(RE::Actor, actorState1) == 0xF8);
	static_assert(offsetof(RE::Actor, actorState2) == 0xFC);

	[[nodiscard]] inline bool IsSprinting(const RE::ActorState& state) noexcept
	{
		return (state.actorState1 & (1u << 8)) != 0;
	}

	// Verified on 1.16.244.0 in OSF RE engine.animation_graphs. ID 73188 sets
	// this for both actors and clears it on failed registration. ID 73165
	// clears it on teardown. The bPairedLead role can outlive the pair.
	[[nodiscard]] inline bool IsInPairedAnimation(const RE::ActorState& state) noexcept
	{
		constexpr std::uint32_t kPairedAnimation = 1u << 14;
		return (state.actorState2 & kPairedAnimation) != 0;
	}

	// Verified 1.16.244.0: ActorState vtable[0x34] ID 100594, which GetSitting calls.
	[[nodiscard]] inline FurnitureStage GetFurnitureStage(const RE::ActorState& state) noexcept
	{
		return static_cast<FurnitureStage>((state.actorState2 >> 11) & 0x3u);
	}

	// True from heading to the furniture until the player has stood up again.
	[[nodiscard]] inline bool IsSittingOrSleeping(const RE::ActorState& state) noexcept
	{
		return GetFurnitureStage(state) != FurnitureStage::kNone;
	}

	[[nodiscard]] inline std::uint8_t WeaponState(const RE::ActorState& state) noexcept
	{
		return static_cast<std::uint8_t>(state.actorState2 & 0x7u);
	}

	// Verified 1.16.244.0: PlayerCharacter+0x10A8 holds the active ladder traversal
	// pointer (set in ID 102664, polled in ID 102667, cleared on TraversalFinished
	// in PlayerCharacter vtable[0x180] ID 102670). SaveGame and LoadGame keep it.
	static_assert(offsetof(RE::PlayerCharacter, unk10A8) == 0x10A8);

	[[nodiscard]] inline std::uint64_t LadderTraversal(const RE::PlayerCharacter& player) noexcept
	{
		return player.unk10A8;
	}

	// Verified 1.16.244.0: PlayerCharacter+0xDA4 is the handle of the object or body the player is carrying, which
	// GetPlayerGrabbedRef (ID 66339) prints. ID 102778 sets it on a grab and ID 102780 zeroes it on release. The
	// carry update (ID 102779) also zeroes it once the reference is gone.
	static_assert(offsetof(RE::PlayerCharacter, unk0DA0) == 0xDA0);

	[[nodiscard]] inline bool IsCarryingObject(const RE::PlayerCharacter& player) noexcept
	{
		return (player.unk0DA0 >> 32) != 0;
	}
}
