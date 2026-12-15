#include "Animation/LocomotionPack.h"
#include "Animation/BinaryFile.h"
#include "Animation/ResolvedBank.h"
#include "Matching/MotionMatcher.h"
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

	ResolvedBank BindAndCheck(BankKind kind, Matching::MotionDatabase& db, ClipLibrary& clips)
	{
		const auto* frames = db.frames.data();
		const auto* search = db.soaTrajBlocks.data();
		const auto* poses = clips.animations.data();
		ResolvedBank result;
		result.BindBase(kind, std::move(db), std::move(clips));
		Require(result.Database().frames.data() == frames && result.Database().soaTrajBlocks.data() == search &&
			result.Clips().animations.data() == poses, "base binding rebuilt or copied the bank");
		const auto catalog = BaseCatalog(kind);
		const auto bindings = result.Bindings();
		Require(bindings.size() == catalog.size(), "incomplete slot table");
		for (std::size_t i = 0; i < catalog.size(); ++i) {
			Require(bindings[i].slot == catalog[i].slot && bindings[i].provider == "base" &&
				bindings[i].sourceIndex == i && result.FindSlot(bindings[i].slot) == i &&
				result.Database().clips[i].name == catalog[i].name, "ambiguous slot or changed index");
		}
		return result;
	}

	void CheckOverrides(LocomotionPack& pack, const fs::path& path)
	{
		using namespace Matching;
		auto bank = BindAndCheck(BankKind::Holstered, pack.holsteredDb, pack.holsteredClips);
		auto combat = BindAndCheck(BankKind::Combat, pack.combatDb, pack.combatClips);
		Require(!bank.FindSlot("combat.walk.forward") && !combat.FindSlot("walk.forward") &&
			combat.FindSlot("combat.walk.forward") && combat.FindSlot("combat.crouch.stop.forward_right.right_foot"),
			"bank namespace or crouch alias lost");
		const auto run = bank.FindSlot("run.forward").value();
		const auto walk = bank.FindSlot("walk.forward").value();
		const auto idle = bank.FindSlot("idle.standing").value();
		const auto stop = bank.FindSlot("walk.stop.left.180.right_foot").value();
		const auto* idlePose = bank.Clips().animations[idle].get();
		const auto* walkPose = bank.Clips().animations[walk].get();
		const auto* frames = bank.Database().frames.data();
		const auto stopSettle = bank.Database().clips[stop].stopSettleFrame;

		// Use real paired data with different lengths and deliberately misleading
		// source roles. Reverse provider order to catch index-based overrides.
		std::string error;
		LocomotionPack other;
		Require(other.Load(path, error), error);
		MotionDatabase source;
		source.frames = std::move(other.holsteredDb.frames);
		ClipLibrary poses;
		poses.skeleton = std::move(other.holsteredClips.skeleton);
		for (auto key : { "run.uphill", "walk.downhill" }) {
			const auto i = bank.FindSlot(key).value();
			source.clips.push_back(other.holsteredDb.clips[i]);
			poses.animations.push_back(std::move(other.holsteredClips.animations[i]));
		}
		source.clips[0].name = "CustomA";
		source.clips[1].name = "CustomB";
		const auto* replacement = poses.animations[1].get();
		const std::string_view slots[]{ "run.forward", "walk.forward" };
		auto reject = [&](std::string_view second) {
			const std::string_view bad[]{ slots[0], second };
			error.clear();
			Require(!bank.ApplyOverrides("trial", bad, source, std::move(poses), error) && !error.empty(),
				"accepted invalid overrides");
			Require(bank.Clips().animations[walk].get() == walkPose && bank.Database().frames.data() == frames &&
				bank.Bindings()[run].provider == "base" && poses.animations[1].get() == replacement &&
				poses.animations[0], "rejected set consumed clips or published partial data");
		};
		reject("missing");
		reject(slots[0]);
		reject("combat.walk.forward");
		reject("walk.stop.left.180.right_foot");
		source.clips[1].fps *= 2;
		reject(slots[1]);
		source.clips[1].fps *= 0.5f;
		const auto start = source.clips[1].startFrameIndex;
		source.clips[1].startFrameIndex = UINT32_MAX;
		reject(slots[1]);
		source.clips[1].startFrameIndex = start;
		Require(bank.ApplyOverrides("trial", slots, source, std::move(poses), error), error);

		const auto& db = bank.Database();
		const auto& entry = db.clips[walk];
		Require(bank.Bindings()[walk].provider == "trial" && bank.Bindings()[walk].sourceIndex == 1 &&
			bank.Clips().animations[walk].get() == replacement && entry.name == "CustomB" &&
			entry.frameCount == source.clips[1].frameCount && entry.gait == ClipGait::kWalk && !entry.slopeDir &&
			!std::memcmp(&db.frames[entry.startFrameIndex], &source.frames[source.clips[1].startFrameIndex],
				entry.frameCount * sizeof(MmdbFrame)), "replacement pose, role or features mismatched");
		Require(bank.Bindings()[idle].provider == "base" && bank.Clips().animations[idle].get() == idlePose &&
			db.clips[stop].stopSettleFrame == stopSettle && db.clips[stop].stopStyle == StopStyle::kLeft180 &&
			db.hasDirectionalStops && db.hasSearchIndex, "untouched slots or derived data changed");
		for (std::size_t i = 0; i < db.clips.size(); ++i) {
			const auto& clip = db.clips[i];
			for (std::uint32_t f = 0; f < clip.frameCount; ++f) {
				const auto global = clip.startFrameIndex + f;
				Require(db.frameClipIndex[global] == i && db.frameLocalIndex[global] == f &&
					db.soaTrajBlocks[clip.soaBlockStart + f / 4].rootSpeedXY[f % 4] == db.frames[global].rootSpeedXY,
					"stale frame index or SIMD block");
			}
		}
		TrajectoryPredictor predictor;
		QueryFeatures query{};
		for (int i = 0; i < 30; ++i) {
			const double t = i / 60.0;
			predictor.UpdateAndPredict(t, 0, static_cast<float>(4.25 * t), 0, 0, 0, 1, false, false, query);
		}
		const auto match = MotionMatcher::Search(db, query, -1, 0, true);
		Require(match.clipIndex == run && db.clips[match.clipIndex].name == "CustomA" &&
			match.globalFrame == db.clips[run].startFrameIndex + match.localFrame,
			"matcher failed to select the replacement forward run");

		// An older or experimental library can have a different order, extra
		// clips or ambiguous names. Binding must never change playback indices.
		auto& legacy = other.combatDb;
		auto& library = other.combatClips;
		std::swap(legacy.clips[0], legacy.clips[1]);
		std::swap(library.animations[0], library.animations[1]);
		legacy.clips[2].name = "Unknown";
		legacy.clips[3].name = legacy.clips[4].name;
		const auto* unknown = library.animations[2].get();
		combat.BindBase(BankKind::Combat, std::move(legacy), std::move(library));
		Require(combat.FindSlot("combat.idle.standing") == 1 && combat.Bindings()[2].slot.empty() &&
			combat.Clips().animations[2].get() == unknown && !combat.FindSlot("") &&
			!combat.FindSlot("combat.turn.standing.left.45"), "legacy slot fallback changed");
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
	CheckOverrides(pack, path);
	Require(pack.Load(path, error), error);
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
