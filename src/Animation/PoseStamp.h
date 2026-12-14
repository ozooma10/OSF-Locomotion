#pragma once

#include "OSF/LocomotionAPI.h"

#include <cstddef>

namespace OSF::Locomotion::Animation
{
	// Bound bones are sorted into lower body + waist, upper body, then head + neck.
	// A repeated pass may lose ownership after stage 50, but cannot acquire joints
	// for which the cached pose has no valid sample.
	[[nodiscard]] inline std::size_t PoseStampCount(std::size_t lowerWaistEnd,
		std::size_t bodyUpperEnd, std::size_t total, bool upper, bool head,
		const OSFLocomotionBlackboardV1* replay = nullptr) noexcept
	{
		if (replay) {
			const auto mask = replay->activeLeaseMask;
			const bool airborne = replay->airbornePhase != kOSFAir_Grounded || (replay->flags & kOSFBB_InAir);
			if ((mask & kOSFLease_YieldFullBodyPose) || (airborne && (mask & kOSFLease_YieldAirbornePose))) {
				return 0;
			}
			upper = upper && !(mask & kOSFLease_YieldUpperBody);
			head = head && !(mask & kOSFLease_YieldHeadNeck);
		}
		return !upper ? lowerWaistEnd : (head ? total : bodyUpperEnd);
	}
}
