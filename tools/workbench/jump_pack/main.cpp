// Private offline helper. Compile only new GLBs and round-trip the result through
// the production loader, preserving the original Ozz archive as an exact prefix.
#include "Animation/LocomotionPack.h"
#include "Animation/BinaryFile.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
namespace fs = std::filesystem;

namespace
{
	void Require(bool ok, const std::string& why)
	{
		if (!ok) throw std::runtime_error(why);
	}

	void Build(const fs::path& baseline, const fs::path& source, const fs::path& dbPath, const fs::path& output)
	{
		using H = PackHeader;
		std::string error;
		LocomotionPack base;
		Require(base.Load(baseline, error), error);
		constexpr std::uint64_t kRC4 = 0xaed0a33f1ca8aebfULL;
		constexpr std::uint64_t kJumpPack = 0xff594b5611425d43ULL;
		constexpr std::uint64_t kGroundPack = 0xdf7786e65a3d8fceULL;
		const auto holstered = base.holsteredDb.clips.size();
		const bool jumps = base.checksum == kRC4 && holstered == 198;
		const bool ground = base.checksum == kJumpPack && holstered == 228;
		const bool combat = base.checksum == kGroundPack && holstered == 252;
		Require((jumps || ground || combat) && base.combatDb.clips.size() == 296, "wrong private baseline");

		const auto first = combat ? base.combatDb.clips.size() : holstered;
		const auto dbSection = combat ? H::CombatDb : H::HolsteredDb;
		const auto archiveSection = combat ? H::CombatClips : H::HolsteredClips;

		Matching::MotionDatabase db;
		Require(db.LoadFromFile(dbPath, error), error);
		Require(db.clips.size() == first + (jumps ? 30 : combat ? 18 : 24), "wrong number of additional clips");
		std::vector<std::string> paths;
		for (auto i = first; i < db.clips.size(); ++i) {
			const auto& clip = db.clips[i];
			const auto& name = clip.name;
			const bool curve = name.starts_with("M_Neutral_Sprint_Loop_F_");
			const bool sidestep = name.contains("_Shuffle_") || name.contains("_Switch_");
			const bool sprint = curve || name.starts_with("M_Neutral_Sprint_Diamond_");
			const bool jump = clip.isJump && clip.hasBakedEntryWindow && name.starts_with("M_Relaxed_Jump_");
			Require((jumps ? jump : !clip.isJump && (sidestep || (ground && sprint))) && clip.isLoop == curve &&
			        name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos &&
			        clip.glbRelPath == "clips/" + name + ".glb", "unexpected entry " + name);
			paths.push_back(clip.glbRelPath);
		}

		ClipLibrary extra;
		Require(LoadClipLibrary(source, paths, extra, error), error);
		auto& clips = combat ? base.combatClips : base.holsteredClips;
		const auto& oldRig = *clips.skeleton;
		const auto& newRig = *extra.skeleton;
		Require(newRig.num_joints() == oldRig.num_joints(), "wrong skeleton size");
		for (int j = 0; j < oldRig.num_joints(); ++j) {
			Require(std::strcmp(oldRig.joint_names()[j], newRig.joint_names()[j]) == 0 &&
			        oldRig.joint_parents()[j] == newRig.joint_parents()[j], "wrong joint order");
		}
		clips.animations.insert(clips.animations.end(), extra.animations.begin(), extra.animations.end());

		MappedReadOnlyFile input, table;
		Require(input.Open(baseline, sizeof(H), kMaxPackBytes) && table.Open(dbPath, sizeof(Matching::MmdbHeader), kMaxPackBytes),
			"unable to read pack or expanded table");
		H header;
		std::memcpy(&header, input.Data(), sizeof(header));
		// Replace one database/archive pair and preserve every other section verbatim.
		const auto* oldDb = input.Data() + sizeof(H);
		for (std::size_t i = 0; i < dbSection; ++i) oldDb += header.sizes[i];
		const auto* archive = oldDb + header.sizes[dbSection];
		const auto* tail = archive + header.sizes[archiveSection];
		std::vector<std::byte> bytes(input.Data(), oldDb);
		bytes.insert(bytes.end(), table.Data(), table.Data() + table.Size());
		const auto start = bytes.size();
		Require(AppendClipArchive(bytes, clips), "archive serialization failed");
		Require(bytes.size() - start > header.sizes[archiveSection] &&
		        std::memcmp(bytes.data() + start, archive, header.sizes[archiveSection]) == 0,
		        "original Ozz tracks changed");
		header.sizes[dbSection] = static_cast<std::uint32_t>(table.Size());
		header.sizes[archiveSection] = static_cast<std::uint32_t>(bytes.size() - start);
		bytes.insert(bytes.end(), tail, input.Data() + input.Size());
		Require(bytes.size() <= kMaxPackBytes, "oversized pack");
		std::memcpy(bytes.data(), &header, sizeof(header));
		const auto body = std::span(bytes).subspan(sizeof(header.checksum));
		header.checksum = FastHash64(body.data(), body.size());
		std::memcpy(bytes.data(), &header, sizeof(header));

		Require(!fs::exists(output), "refusing to overwrite an existing file");
		std::ofstream file(output, std::ios::binary);
		file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
		file.close();
		Require(file.good(), "cannot write private pack");
		LocomotionPack check;
		Require(check.Load(output, error), error);
		const auto& loaded = combat ? check.combatDb : check.holsteredDb;
		const auto& library = combat ? check.combatClips : check.holsteredClips;
		for (auto i = first; i < db.clips.size(); ++i) {
			const auto& clip = loaded.clips.at(i);
			const auto& animation = *library.animations.at(i);
			Require(std::abs(animation.duration() - clip.DurationSec()) < 0.0001f, "duration mismatch: " + clip.name);
			std::cout << i << '\t' << clip.name << '\t' << clip.frameCount << '\t'
			          << clip.entryStartFrame << '\t' << clip.entryEndFrame << '\n';
		}
		std::cout << "Loaded " << check.holsteredDb.clips.size() << " holstered + "
		          << check.combatDb.clips.size() << " combat in the production pack reader. "
		          << "Original archive prefix unchanged.\n";
	}
}

int main(int argc, char** argv)
{
	try {
		Require(argc == 5, "usage: private-jump-pack <baseline> <library root> <expanded MMDB> <new pack>");
		Build(argv[1], argv[2], argv[3], argv[4]);
		return 0;
	} catch (const std::exception& e) {
		std::cerr << e.what() << '\n';
		return 1;
	}
}
