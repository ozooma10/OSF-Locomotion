#pragma once

#include "Animation/LocomotionPack.h"

#include <filesystem>
#include <string>

namespace OSF::Locomotion::Animation
{
	bool ValidateReleaseBank(const Matching::MotionDatabase& db, PackHeader::Section section, std::string& error);
	bool BuildLocomotionPack(const std::filesystem::path& assets, const std::filesystem::path& output, std::string& error);
	bool BuildAddon(const std::filesystem::path& manifest, const std::filesystem::path& database,
		const std::filesystem::path& output, std::string& error);
}
