#pragma once

// An arm for ComputeLegFk and SolveTwoBoneLeg, with the clavicle for the hips.

#include "Animation/ArmClearance.h"
#include "Animation/TwoBoneLegIK.h"

#include <array>

namespace OSF::Locomotion::Animation
{
	// The right arm comes first.
	[[nodiscard]] inline std::array<LegChainIndices, 2> ArmsOf(const ArmClearanceChainIndices& chain) noexcept
	{
		return {
			LegChainIndices{ .com = chain.com, .hips = chain.rClavicle, .thigh = chain.rBiceps, .calf = chain.rForearm, .foot = chain.rWrist },
			LegChainIndices{ .com = chain.com, .hips = chain.lClavicle, .thigh = chain.lBiceps, .calf = chain.lForearm, .foot = chain.lWrist },
		};
	}
}
