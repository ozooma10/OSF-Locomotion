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
		kBlockOsfScene        = 1u << 1,
		kBlockMovementLease   = 1u << 2,
		kBlockFurnitureExit   = 1u << 3,
		kBlockPairedAnimation = 1u << 4,
		kBlockStagger         = 1u << 5,
		kBlockBleedout        = 1u << 6,
		kBlockParalysis       = 1u << 7,
		kBlockInteractionEnd  = 1u << 8,  // The short hold after any of the five above.
		kBlockAnimatedObject  = 1u << 9,
		kBlockPowerCast       = 1u << 10,
		kBlockCover           = 1u << 11,
		kBlockSlide           = 1u << 12,
		kBlockMantle          = 1u << 13,
		kBlockLadder          = 1u << 14,
		kBlockZeroG           = 1u << 15,
		kBlockSkeleton        = 1u << 16,
		kBlockWeaponDrawn     = 1u << 17,
		kBlockCarriedObject   = 1u << 18,
		kBlockUnknown         = 1u << 19,
	};
	inline constexpr std::uint32_t kAllFacingBlockers = (1u << 20) - 1u;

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
			{ kBlockSkeleton, "incompatible skeleton" },
			{ kBlockWeaponDrawn, "weapon drawn" },
			{ kBlockCarriedObject, "carried object" },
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

	// Notices when 360 movement stays off while the player keeps trying to run.
	class BlockedRunWatch
	{
	public:
		static constexpr std::uint64_t kLimitNs = 10'000'000'000;

		void Reset() noexcept { *this = {}; }

		// True after kLimitNs of running without 360 movement, once per blocker until Reset.
		// Standing still keeps the count. Any moment of 360 movement clears it.
		[[nodiscard]] bool Update(std::uint64_t nowNs, bool active, bool running, std::uint32_t blockers) noexcept
		{
			const auto elapsed = m_lastNs != 0u && nowNs > m_lastNs ? std::min(nowNs - m_lastNs, kMaxStepNs) : 0u;
			m_lastNs = nowNs;
			if (active) m_blockedNs = 0u;
			else if (running) m_blockedNs += elapsed;
			if (m_blockedNs < kLimitNs) return false;

			m_blockedNs = 0u;
			const bool isNew = (blockers & ~m_reported) != 0u;
			m_reported |= blockers;
			return isNew;
		}

	private:
		static constexpr std::uint64_t kMaxStepNs = 250'000'000;  // A hitch or load is not running.

		std::uint64_t m_lastNs = 0;
		std::uint64_t m_blockedNs = 0;
		std::uint32_t m_reported = 0;
	};
}
