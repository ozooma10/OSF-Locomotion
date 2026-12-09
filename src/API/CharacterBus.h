#pragma once

// Runtime Starfield bridge for the OSF Locomotion Character Bus v1 C-ABI.
// Wraps the engine-free CharacterBusCore with steady clock timestamps, BGSModelNode
// bone lookup/mirroring helpers, pre-compose stage dispatch, and the exported
// OSF_RequestLocomotionAPI symbol.

#include "API/CharacterBusCore.h"

#include <cstdint>

namespace RE
{
	class BGSModelNode;
	class PlayerCharacter;
}

namespace OSF::Locomotion::API
{
	class CharacterBus
	{
	public:
		static CharacterBus& GetSingleton() noexcept;

		// Returns the current aggregate external lease bitmask (OSFLocomotionLeaseFlags).
		[[nodiscard]] std::uint32_t ActiveLeaseMask() noexcept;

		// Queries active Blink / teleport-carry state.
		[[nodiscard]] TeleportCarrySnapshot QueryTeleportCarry(bool a_consumeVelocity = false) noexcept;

		// Publishes the current frame's player blackboard snapshot.
		void PublishBlackboard(const OSFLocomotionBlackboardV1& a_bb) noexcept;

		// Invokes registered pre-compose pose layers for the given stage on the player's
		// BGSModelNode right BEFORE Starfield composes rig->world.
		void DispatchPoseStage(
			std::uint32_t                    a_stage,
			RE::PlayerCharacter*             a_player,
			RE::BGSModelNode*                a_modelNode,
			const OSFLocomotionBlackboardV1& a_blackboard) noexcept;

		// Clears transient leases, teleport carry, and stale blackboard on SaveLoad / LoadGame.
		void OnWorldReset() noexcept;

		// Exposes underlying core for internal diagnostics/testing.
		[[nodiscard]] CharacterBusCore& Core() noexcept { return _core; }
		[[nodiscard]] static std::uint64_t NowSteadyNs() noexcept;

	private:
		CharacterBus() = default;
		CharacterBusCore _core;
	};
}
