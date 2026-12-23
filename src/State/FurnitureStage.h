#pragma once

#include <cstdint>

namespace OSF::Locomotion::State
{
	// Bits 11 and 12 of ActorState::actorState2.
	enum class FurnitureStage : std::uint8_t
	{
		kNone,
		kSittingDown,  // From heading to the furniture until its idle starts.
		kSeated,       // Or asleep.
		kGettingUp,
	};
}
