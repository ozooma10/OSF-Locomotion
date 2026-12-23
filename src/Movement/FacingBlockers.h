#pragma once

#include <algorithm>
#include <cstdint>
#include <string>

namespace OSF::Locomotion::Movement
{
	// Everything that hands the player's facing back to Starfield while 360 movement is on.
	enum FacingBlocker : std::uint32_t
	{
		kBlockSeated          = 1u << 0,
		kBlockScanner         = 1u << 1,
		kBlockOsfScene        = 1u << 2,
		kBlockMovementLease   = 1u << 3,
		kBlockFurnitureExit   = 1u << 4,
		kBlockPairedAnimation = 1u << 5,
		kBlockStagger         = 1u << 6,
		kBlockBleedout        = 1u << 7,
		kBlockParalysis       = 1u << 8,
		kBlockInteractionEnd  = 1u << 9,  // The short hold after any of the five above.
		kBlockAnimatedObject  = 1u << 10,
		kBlockPowerCast       = 1u << 11,
		kBlockCover           = 1u << 12,
		kBlockSlide           = 1u << 13,
		kBlockMantle          = 1u << 14,
		kBlockLadder          = 1u << 15,
		kBlockZeroG           = 1u << 16,
		kBlockDrawKey         = 1u << 17,
		kBlockSkeleton        = 1u << 18,
		kBlockUnknown         = 1u << 19,
	};
	inline constexpr std::uint32_t kAllFacingBlockers = (1u << 17) - 1u;

	[[nodiscard]] constexpr std::uint32_t BlockIf(bool blocked, FacingBlocker blocker) noexcept
	{
		return blocked ? blocker : 0u;
	}

	[[nodiscard]] inline std::string FacingBlockerNames(std::uint32_t blockers)
	{
		struct Entry
		{
			FacingBlocker blocker;
			const char*   name;
		};
		static constexpr Entry kNames[]{
			{ kBlockSeated, "seated" },
			{ kBlockScanner, "hand scanner" },
			{ kBlockOsfScene, "OSF scene" },
			{ kBlockMovementLease, "another mod" },
			{ kBlockFurnitureExit, "leaving furniture" },
			{ kBlockPairedAnimation, "paired animation" },
			{ kBlockStagger, "stagger" },
			{ kBlockBleedout, "bleedout" },
			{ kBlockParalysis, "paralysis" },
			{ kBlockInteractionEnd, "interaction ending" },
			{ kBlockAnimatedObject, "animated object" },
			{ kBlockPowerCast, "power cast" },
			{ kBlockCover, "cover" },
			{ kBlockSlide, "slide" },
			{ kBlockMantle, "mantle" },
			{ kBlockLadder, "ladder" },
			{ kBlockZeroG, "zero gravity" },
			{ kBlockDrawKey, "draw key held" },
			{ kBlockSkeleton, "incompatible skeleton" },
			{ kBlockUnknown, "unknown" },
		};
		std::string names;
		for (const auto& [blocker, name] : kNames) {
			if ((blockers & blocker) == 0u) continue;
			if (!names.empty()) names += ", ";
			names += name;
		}
		return names.empty() ? "none" : names;
	}
}
