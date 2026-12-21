#pragma once

#include "Animation/AdditivePoseLibraries.h"
#include "Animation/ClipLoader.h"
#include "Matching/MotionDatabase.h"

namespace OSF::Locomotion::Animation
{
	// Little-endian v1. Six contiguous sections in this fixed order, without
	// padding or external references. Bump the format on incompatible Ozz changes.
	struct PackHeader
	{
		enum Section : std::size_t { HolsteredDb, HolsteredClips, CombatDb, CombatClips, Leans, AimOffset, Count };
		std::uint64_t checksum = 0;  // all bytes following this field
		char magic[4] = { 'O', 'S', 'F', 'L' };
		std::uint32_t version = 1;
		std::uint32_t sizes[Count]{};
	};
	static_assert(sizeof(PackHeader) == 40);
	inline constexpr std::size_t kMaxPackBytes = 512u * 1024u * 1024u;

	struct LocomotionPack
	{
		Matching::MotionDatabase holsteredDb, combatDb;
		ClipLibrary holsteredClips, combatClips;
		AdditiveLeanLibrary leans;
		AdditiveAimOffsetLibrary aimOffset;
		std::uint64_t checksum = 0;

		// Publishes both banks together. No mapped storage survives this call.
		bool Load(const std::filesystem::path& path, std::string& error);
	};
}
