#include "Animation/LocomotionPack.h"
#include "Animation/BinaryFile.h"
#include "PackBuilder.h"

#include <chrono>
#include <iostream>
#include <stdexcept>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
namespace fs = std::filesystem;

namespace
{
	void Require(bool ok, const std::string& message)
	{
		if (!ok) throw std::runtime_error(message);
	}

	void CheckReleaseCatalog(const Matching::MotionDatabase& source, PackHeader::Section bank)
	{
		Matching::MotionDatabase candidate;
		candidate.clips = source.clips;
		std::string error;
		auto reject = [&] {
			error.clear();
			Require(!ValidateReleaseBank(candidate, bank, error) && !error.empty(), "incorrect catalog accepted");
		};
		Require(ValidateReleaseBank(candidate, bank, error), error);
		auto& clips = candidate.clips;
		std::swap(clips[0], clips[1]);
		reject();
		std::swap(clips[0], clips[1]);
		clips[0].isLoop = !clips[0].isLoop;
		reject();
		clips[0] = source.clips[0];
		clips[0].name = clips[1].name;
		reject();
		clips[0] = source.clips[0];
		clips[0].glbRelPath = clips[1].glbRelPath;
		reject();
		clips[0] = clips[1];
		reject();
		clips[0] = source.clips[0];
		clips.pop_back();
		reject();
	}

	void CheckBank(const fs::path& source, const Matching::MotionDatabase& db,
		const ClipLibrary& clips, std::size_t count)
	{
		Matching::MotionDatabase loose;
		std::string error;
		Require(loose.LoadFromFile(source, error), error);
		Require(db.clips.size() == count && loose.clips.size() == count &&
			clips.animations.size() == count && db.rootDir.empty(), "wrong bank or clip count");
		Require(db.frames.size() == loose.frames.size() &&
			std::memcmp(db.frames.data(), loose.frames.data(), db.frames.size() * sizeof(Matching::MmdbFrame)) == 0,
			"motion features changed");
		std::vector<std::string> paths;
		for (std::size_t i = 0; i < count; ++i) {
			Require(loose.clips[i].name == db.clips[i].name, "changed clip order");
			paths.push_back(loose.clips[i].glbRelPath);
		}
		ClipLibrary original;
		Require(LoadClipLibrary(loose.rootDir, paths, original, error), error);
		Require(original.NumJoints() == clips.NumJoints(), "wrong skeleton");
		ozz::animation::SamplingJob::Context ca(clips.NumJoints()), cb(clips.NumJoints());
		std::vector<ozz::math::SoaTransform> a(clips.skeleton->num_soa_joints()), b(a.size());
		for (std::size_t i = 0; i < count; ++i) {
			ozz::animation::SamplingJob left, right;
			left.animation = original.animations[i].get();
			right.animation = clips.animations[i].get();
			left.context = &ca;
			right.context = &cb;
			left.output = ozz::make_span(a);
			right.output = ozz::make_span(b);
			Require(left.animation->duration() == right.animation->duration(), "changed clip duration");
			for (float ratio : { 0.f, .25f, .5f, .75f, 1.f }) {
				left.ratio = right.ratio = ratio;
				Require(left.Run() && right.Run() && !std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])),
					"pose mismatch: " + paths[i] + " at " + std::to_string(ratio));
			}
		}
		std::cout << count << " clips, " << db.frames.size() << " frames, " << count * 5 << " poses matched\n";
	}
}

int main() try
{
	const auto path = fs::temp_directory_path() /
		("osf-pack-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".ozzpack");
	struct Cleanup {
		fs::path file;
		~Cleanup() { std::error_code ec; fs::remove(file, ec); }
	} cleanup{ path };
	std::string error;
	LocomotionPack pack;
	Require(!pack.Load(path, error), "missing pack accepted");
	Require(BuildLocomotionPack("assets", path, error), error);
	Require(pack.Load(path, error), error);
	Require(pack.leans.IsReady() && pack.aimOffset.IsReady(), "unbound additives");
	CheckBank("assets/gasp_holstered/holstered.mmdb", pack.holsteredDb, pack.holsteredClips, 198);
	CheckBank("assets/gasp_combat/combat.mmdb", pack.combatDb, pack.combatClips, 296);

	CheckReleaseCatalog(pack.holsteredDb, PackHeader::HolsteredDb);
	CheckReleaseCatalog(pack.combatDb, PackHeader::CombatDb);
	const auto id = pack.checksum;
	Require(!BuildLocomotionPack("assets/missing", path, error) && pack.Load(path, error) && pack.checksum == id,
		"failed build replaced a valid pack");
	std::vector<std::byte> bytes(fs::file_size(path));
	std::ifstream(path, std::ios::binary).read(reinterpret_cast<char*>(bytes.data()), bytes.size());
	auto reject = [&](const char* test) {
		std::ofstream out(path, std::ios::binary | std::ios::trunc);
		out.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
		out.close();
		Require(out.good() && !pack.Load(path, error) && !error.empty(), test);
		Require(pack.checksum == id && pack.combatClips.Valid() && pack.holsteredClips.Valid(), "partial publish");
	};
	for (auto pos : { offsetof(PackHeader, magic), offsetof(PackHeader, version),
		offsetof(PackHeader, sizes), bytes.size() / 2, bytes.size() - 1 }) {
		bytes[pos] ^= std::byte{0xff};
		reject("corrupt pack accepted");
		bytes[pos] ^= std::byte{0xff};
	}
	bytes.push_back(std::byte{0});
	reject("trailing bytes accepted");
	bytes.pop_back();
	// An intact outer checksum must not hide a wrong database format.
	bytes[sizeof(PackHeader)] ^= std::byte{0xff};
	const auto hash = FastHash64(bytes.data() + sizeof(id), bytes.size() - sizeof(id));
	std::memcpy(bytes.data(), &hash, sizeof(hash));
	reject("invalid inner table accepted");
	bytes.resize(sizeof(PackHeader) + 1);
	reject("truncated section accepted");
	bytes.resize(sizeof(PackHeader) - 1);
	reject("truncated header accepted");
	return 0;
} catch (const std::exception& ex) {
	std::cerr << "Pack test failed: " << ex.what() << '\n';
	return 1;
}
