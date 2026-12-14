#pragma once

#include <filesystem>
#include <string>

namespace OSF::Locomotion::Animation
{
	bool BuildLocomotionPack(const std::filesystem::path& assets, const std::filesystem::path& output, std::string& error);
}
