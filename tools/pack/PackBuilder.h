#pragma once

#include "Animation/LocomotionPack.h"

#include <filesystem>
#include <functional>
#include <iosfwd>
#include <string>

namespace OSF::Locomotion::Animation
{
	bool ValidateReleaseBank(const Matching::MotionDatabase& db, PackHeader::Section section, std::string& error);
	bool BuildLocomotionPack(const std::filesystem::path& assets, const std::filesystem::path& output, std::string& error);
	bool BuildAddon(const std::filesystem::path& manifest, const std::filesystem::path& database,
		const std::filesystem::path& output, std::string& error);

	// Compile a manifest against motion data that is already in memory.
	using LoadAddonClips = std::function<bool(const std::vector<std::string>& paths, ClipLibrary& out, std::string& error)>;
	bool BuildAddon(std::string_view manifest, const Matching::MotionDatabase& db, const LoadAddonClips& loadClips,
		const std::filesystem::path& output, std::string& error);

	// Standalone authoring: a folder of GLBs named after animation slots becomes
	// <folder>.ozzpack beside it. The skeleton GLB supplies the player rig.
	bool BuildFolder(const std::filesystem::path& folder, const std::filesystem::path& skeleton,
		std::filesystem::path& output, std::ostream& log, std::string& error);
}
