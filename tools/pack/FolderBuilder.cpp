#include "PackBuilder.h"
#include "Animation/AnimPacks.h"
#include "Animation/BinaryFile.h"

#include "ozz/animation/runtime/local_to_model_job.h"

#include <nlohmann/json.hpp>

#include <format>
#include <fstream>
#include <map>
#include <numbers>
#include <ostream>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Json = nlohmann::json;
		using Matching::ClipGait;

		constexpr float kSampleRate = 30.0f;  // Matches the built-in banks.

		// Subfolders share their names with the manifest shortcuts.
		constexpr std::array<std::string_view, 12> kFolders{ "male", "female", "pistol", "rifle", "shotgun", "heavy",
			"melee", "spacesuit", "lowgravity", "weapondrawn", "holstered", "unarmed" };

		void Require(bool condition, const std::string& message)
		{
			if (!condition) throw std::runtime_error(message);
		}

		std::string ShortcutKey(const std::string& folder)
		{
			if (folder == "lowgravity") return "lowGravity";
			if (folder == "weapondrawn") return "weaponDrawn";
			return folder;
		}

		const ClipSpec* FindSpec(std::string_view slot)
		{
			for (auto bank : { BankKind::Holstered, BankKind::Combat })
				for (const auto& spec : BaseCatalog(bank))
					if (slot == spec.slot) return &spec;
			return nullptr;
		}

		Json ReadGlbJson(const std::filesystem::path& path)
		{
			std::ifstream file(path, std::ios::binary);
			std::uint32_t head[5]{};  // magic, version, length, JSON size, JSON tag
			Require(bool(file.read(reinterpret_cast<char*>(head), sizeof(head))) && head[0] == 0x46546C67 &&
				head[1] == 2 && head[4] == 0x4E4F534A && head[3] <= 64u * 1024u * 1024u, "not a binary glTF 2.0 file");
			std::string text(head[3], '\0');
			Require(bool(file.read(text.data(), static_cast<std::streamsize>(text.size()))), "truncated GLB");
			return Json::parse(text);
		}

		// The runtime only reports a bad rig in the player's log. Catch it here.
		void CheckSource(const Json& gltf, const ozz::animation::Skeleton& rig)
		{
			const auto animations = gltf.value("animations", Json::array());
			Require(animations.size() == 1, "expected one animation, found " + std::to_string(animations.size()));
			for (const auto& sampler : animations[0].at("samplers")) {
				Require(sampler.value("interpolation", "LINEAR") != "CUBICSPLINE", "export sampled keys instead of cubic curves");
				const auto& keys = gltf.at("accessors").at(sampler.at("input").get<std::size_t>());
				Require(!keys.contains("min") || std::abs(keys.at("min").at(0).get<float>()) < 1e-4f,
					"the first key is not at 0 seconds. In Blender, move the keys so the first is on frame 0");
			}

			struct Bone { std::string parent; std::array<float, 3> offset{}; };
			const auto& nodes = gltf.at("nodes");
			std::vector<std::string> names;
			for (const auto& node : nodes) names.push_back(Math::ToLower(node.value("name", "")));
			std::map<std::string, Bone> bones;
			for (std::size_t i = 0; i < nodes.size(); ++i)
				bones[names[i]].offset = nodes[i].value("translation", std::array<float, 3>{});
			for (std::size_t i = 0; i < nodes.size(); ++i)
				for (const auto& child : nodes[i].value("children", std::vector<std::size_t>{}))
					bones[names.at(child)].parent = names[i];

			std::vector<JointTrs> rest;
			PopulateRestPose(rig, rest);
			for (int i = 0; i < rig.num_joints(); ++i) {
				const std::string name = rig.joint_names()[i];
				const auto it = bones.find(Math::ToLower(name));
				Require(it != bones.end(), "missing bone " + name);
				const int parent = rig.joint_parents()[i];
				if (parent < 0) continue;
				const std::string parentName = rig.joint_names()[parent];
				Require(it->second.parent == Math::ToLower(parentName), name + " must be a child of " + parentName);
				// COM carries motion. Every other offset is fixed, so a difference
				// means another scale, bone axis convention or skeleton.
				if (Math::ToLower(name) == "com") continue;
				const auto& offset = it->second.offset;
				Require(std::hypot(offset[0] - rest[i].pos[0], offset[1] - rest[i].pos[1], offset[2] - rest[i].pos[2]) < 0.05f,
					name + " has a different scale or bone axes from the Starfield skeleton");
			}
		}

		// Planar travel. Positive yaw turns +Y toward -X, as in osf_anim.core.features.
		struct Travel
		{
			double x = 0, y = 0, yaw = 0;
		};

		double Wrap(double a) { return std::remainder(a, 2 * std::numbers::pi); }

		Travel Compose(const Travel& a, const Travel& b)
		{
			const double c = std::cos(a.yaw), s = std::sin(a.yaw);
			return { a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw };
		}

		Travel Relative(const Travel& from, const Travel& to)
		{
			const double c = std::cos(from.yaw), s = std::sin(from.yaw), x = to.x - from.x, y = to.y - from.y;
			return { c * x + s * y, -s * x + c * y, Wrap(to.yaw - from.yaw) };
		}

		// Round for the report without printing a negative zero.
		double Tidy(double value, double scale) { return std::round(value * scale) / scale + 0.0; }

		// Interpolate inside the clip, chain loops along their own path and
		// continue one-shots at their boundary velocity.
		Travel TravelAt(const std::vector<Travel>& root, double frame, bool loop)
		{
			const int last = static_cast<int>(root.size()) - 1;
			auto inside = [&](double f) {
				const int i = std::clamp(static_cast<int>(std::floor(f)), 0, last - 1);
				const double a = f - i;
				const auto &p = root[i], &q = root[i + 1];
				return Travel{ p.x + (q.x - p.x) * a, p.y + (q.y - p.y) * a, p.yaw + Wrap(q.yaw - p.yaw) * a };
			};
			if (loop) {
				const int wraps = static_cast<int>(std::floor(frame / last));
				const auto cycle = wraps < 0 ? Relative(root.back(), root.front()) : Relative(root.front(), root.back());
				Travel start = root.front();
				for (int i = 0; i < std::abs(wraps); ++i) start = Compose(start, cycle);
				return Compose(start, Relative(root.front(), inside(frame - wraps * last)));
			}
			auto extend = [&](int a, int b, const Travel& from, double frames) {
				const auto &p = root[a], &q = root[b];
				const double k = frames / (b - a);
				return Travel{ from.x + (q.x - p.x) * k, from.y + (q.y - p.y) * k, from.yaw + Wrap(q.yaw - p.yaw) * k };
			};
			if (frame < 0) return extend(0, std::min(3, last), root.front(), frame);
			if (frame > last) return extend(std::max(0, last - 3), last, root.back(), frame - last);
			return inside(frame);
		}

		struct Sampler
		{
			const ClipLibrary& clips;
			ozz::animation::SamplingJob::Context context{ clips.NumJoints() };
			std::vector<ozz::math::SoaTransform> locals{ static_cast<std::size_t>(clips.skeleton->num_soa_joints()) };
			std::vector<ozz::math::Float4x4> models{ static_cast<std::size_t>(clips.NumJoints()) };

			int Joint(std::string_view name) const
			{
				const auto names = clips.skeleton->joint_names();
				for (int i = 0; i < clips.NumJoints(); ++i)
					if (Math::ToLower(names[i]) == name) return i;
				throw std::runtime_error("missing bone " + std::string(name));
			}

			void Sample(const ozz::animation::Animation& clip, float seconds)
			{
				ozz::animation::SamplingJob job;
				job.animation = &clip;
				job.context = &context;
				job.ratio = std::clamp(seconds / clip.duration(), 0.0f, 1.0f);
				job.output = ozz::make_span(locals);
				Require(job.Run(), "could not sample animation");
			}

			void ToModel()
			{
				ozz::animation::LocalToModelJob job;
				job.skeleton = clips.skeleton.get();
				job.input = ozz::make_span(locals);
				job.output = ozz::make_span(models);
				Require(job.Run(), "could not pose skeleton");
			}

			std::array<float, 3> Position(int joint) const
			{
				std::array<float, 3> out{};
				ozz::math::Store3PtrU(models[joint].cols[3], out.data());
				return out;
			}
		};

		// Playback strips Root, so read its travel from an unstripped copy. Exporters
		// may rotate the whole rig to Y-up. Work relative to Root's rest transform.
		std::vector<Travel> ReadTravel(const std::filesystem::path& path, std::uint32_t count, float fps)
		{
			ClipLibrary clip;
			std::string error;
			Require(LoadClipLibrary(path.parent_path(), { path.filename().string() }, clip, error, {}, nullptr, false), error);
			Sampler sampler{ clip };
			const int root = sampler.Joint("root");
			const auto& rest = clip.restPose[root];
			const float inverse[4]{ -rest.rot[0], -rest.rot[1], -rest.rot[2], rest.rot[3] };
			std::vector<Travel> out;
			for (std::uint32_t i = 0; i < count; ++i) {
				sampler.Sample(*clip.animations[0], static_cast<float>(i) / fps);
				JointTrs joint;
				ReadSoaJoint(sampler.locals, root, joint);
				const float moved[3]{ joint.pos[0] - rest.pos[0], joint.pos[1] - rest.pos[1], joint.pos[2] - rest.pos[2] };
				// With rest C the exported values are C * travel and C * turn.
				const float ahead[3]{ 0, 1, 0 };
				float position[3], turn[4], forward[3];
				Math::QuatRotVec(inverse, moved, position);
				Math::QuatMul(inverse, joint.rot, turn);
				Math::QuatRotVec(turn, ahead, forward);
				out.push_back({ position[0], position[1], std::atan2(-forward[0], forward[1]) });
			}
			return out;
		}

		// Same features as osf_anim.core.features, which bakes the built-in banks.
		void Bake(Sampler& pose, std::size_t index, const std::filesystem::path& source, const ClipSpec& spec,
			const std::string& name, Matching::MotionDatabase& db, std::ostream& log)
		{
			const auto& animation = *pose.clips.animations[index];
			const float duration = animation.duration();
			const auto count = static_cast<std::uint32_t>(std::lround(duration * kSampleRate)) + 1;
			Require(count >= 4, "no usable keyframes on the Starfield bones");
			Require(count <= 65536, "animation is too long");
			const float fps = static_cast<float>(count - 1) / duration;  // Keep the exact duration.

			const std::array joints{ pose.Joint("l_foot"), pose.Joint("r_foot"), pose.Joint("c_hips") };
			std::vector<ozz::math::SoaTransform> restPose(pose.clips.skeleton->joint_rest_poses().begin(),
				pose.clips.skeleton->joint_rest_poses().end());
			pose.locals = restPose;
			pose.ToModel();
			const float ankle = 0.5f * (pose.Position(joints[0])[2] + pose.Position(joints[1])[2]);

			std::vector<std::array<std::array<float, 3>, 3>> points(count);  // left foot, right foot, hips
			for (std::uint32_t i = 0; i < count; ++i) {
				pose.Sample(animation, static_cast<float>(i) / fps);
				pose.ToModel();
				for (std::size_t j = 0; j < joints.size(); ++j) points[i][j] = pose.Position(joints[j]);
			}
			const auto root = ReadTravel(source, count, fps);

			auto& clip = db.clips.emplace_back();
			clip.name = name;
			clip.isLoop = spec.loop;
			clip.fps = fps;
			clip.frameCount = count;
			clip.startFrameIndex = static_cast<std::uint32_t>(db.frames.size());
			constexpr double offsets[]{ -0.2, 0.2, 0.4, 0.6, 1.0 };
			double distance = 0;
			for (std::uint32_t i = 0; i < count; ++i) {
				const auto prev = i ? i - 1 : 0, next = std::min(i + 1, count - 1);
				const double span = (next - prev) / static_cast<double>(fps);
				Matching::MmdbFrame frame;
				float* const local[]{ frame.lFootLocal, frame.rFootLocal };
				float* const velocity[]{ frame.lFootVel, frame.rFootVel, frame.hipsVel };
				for (std::size_t j = 0; j < 3; ++j) {
					for (std::size_t k = 0; k < 3; ++k) {
						if (j < 2) local[j][k] = points[i][j][k];
						velocity[j][k] = static_cast<float>((points[next][j][k] - points[prev][j][k]) / span);
					}
				}
				for (std::size_t s = 0; s < std::size(offsets); ++s) {
					const auto at = Relative(root[i], TravelAt(root, i + offsets[s] * fps, spec.loop));
					frame.trajPosXY[s][0] = static_cast<float>(at.x);
					frame.trajPosXY[s][1] = static_cast<float>(at.y);
					frame.trajDirXY[s][0] = static_cast<float>(-std::sin(at.yaw));
					frame.trajDirXY[s][1] = static_cast<float>(std::cos(at.yaw));
				}
				frame.rootSpeedXY = static_cast<float>(std::hypot(root[next].x - root[prev].x, root[next].y - root[prev].y) / span);
				frame.rootYawRate = static_cast<float>(Wrap(root[next].yaw - root[prev].yaw) / span);
				frame.contactL = points[i][0][2] <= ankle + 0.04f;
				frame.contactR = points[i][1][2] <= ankle + 0.04f;
				// GASP warps steady travel but not turns in place or sharp one-shot turns.
				frame.enableWarping = frame.rootSpeedXY > 0.1f && (spec.loop || std::abs(frame.rootYawRate) < 0.5f);
				db.frames.push_back(frame);
				if (i) distance += std::hypot(root[i].x - root[i - 1].x, root[i].y - root[i - 1].y);
			}

			const double speed = distance / duration;
			const auto gait = Matching::ClipRole::FromLegacyName(spec.name, spec.loop).gait;
			Require(!spec.loop || gait == ClipGait::kIdle || gait == ClipGait::kJump || speed > 0.1,
				"Root does not travel. Animate the movement on Root and keep COM above it");
			const auto total = Relative(root.front(), root.back());
			log << std::format("  {:<32} {:5.2f} s {:5.2f} m/s  forward {:5.2f} m  right {:5.2f} m  turn {:4.0f} deg\n", name, duration,
				speed, Tidy(total.y, 100), Tidy(total.x, 100), Tidy(-total.yaw * 180 / std::numbers::pi, 1));
			if (spec.loop) {
				float gap = 0;
				for (std::size_t j = 0; j < 2; ++j)
					for (std::size_t k = 0; k < 3; ++k)
						gap = std::max(gap, std::abs(points.front()[j][k] - points.back()[j][k]));
				if (gap > 0.02f) log << "    Warning: the last frame should repeat the first. This loop will pop.\n";
			}
		}
	}

	bool BuildFolder(const std::filesystem::path& input, const std::filesystem::path& skeleton,
		std::filesystem::path& output, std::ostream& log, std::string& error)
	try {
		namespace fs = std::filesystem;
		auto folder = fs::absolute(input).lexically_normal();
		if (!folder.has_filename()) folder = folder.parent_path();  // Trailing separator.
		Require(fs::is_directory(folder), "expected a folder of GLB files");
		Require(fs::is_regular_file(skeleton), "missing " + skeleton.string());
		auto id = Math::ToLower(folder.filename().string());
		for (auto& c : id)
			if (!(c >= 'a' && c <= 'z') && !(c >= '0' && c <= '9') && c != '-') c = '_';
		output = folder.parent_path() / (id + ".ozzpack");

		struct Source
		{
			fs::path path;
			const ClipSpec* spec;
		};
		std::map<std::string, Source> sources;  // Clip name, such as female/walk.forward
		Json manifest{ { "id", id } };
		std::map<std::string, Json> surfaceSets;
		auto scan = [&](const fs::path& dir, const std::string& condition) {
			for (const auto& entry : fs::directory_iterator(dir)) {
				const auto& path = entry.path();
				if (!entry.is_regular_file() || Math::ToLower(path.extension().string()) != ".glb") continue;
				const auto slot = Math::ToLower(path.stem().string());
				const auto shown = path.lexically_relative(folder).generic_string();
				SurfaceKey key;
				const bool surface = condition.starts_with("surface.") && key.Assign(std::string_view(condition).substr(8));
				Require(surface || condition.empty() || std::ranges::find(kFolders, condition) != kFolders.end(),
					shown + ": unknown folder name " + condition);
				const auto* spec = FindSpec(slot);
				Require(spec, shown + ": no animation slot has this name. See slots.txt");
				auto name = condition.empty() ? slot : condition + "/" + slot;
				// Long selectors still fit in the fixed-size archive clip name.
				if (surface && name.size() >= sizeof(AddonClip::name))
					name = std::format("surface_{:016x}", FastHash64(name.data(), name.size()));
				Require(sources.emplace(name, Source{ path, spec }).second, shown + ": duplicate clip name " + name);
				if (surface) surfaceSets[std::string(key.View())][slot] = name;
				else manifest[condition.empty() ? "default" : ShortcutKey(condition)][slot] = name;
			}
		};
		scan(folder, {});
		for (const auto& entry : fs::directory_iterator(folder))
			if (entry.is_directory()) scan(entry.path(), Math::ToLower(entry.path().filename().string()));
		for (auto& [name, overrides] : surfaceSets)
			manifest["sets"].push_back({ { "when", { { "surface", name } } }, { "overrides", std::move(overrides) } });
		Require(!sources.empty(), "no GLB files found. Name each one after a slot, such as walk.forward.glb");

		// Compile every clip against the player rig, whatever joint order it was
		// exported with. The skeleton file goes first and its own clip is dropped.
		auto load = [&](const std::vector<std::string>& names, ClipLibrary& out, std::string& loadError) {
			std::vector<std::string> paths{ fs::absolute(skeleton).string() };
			for (const auto& name : names) paths.push_back(name);
			if (!LoadClipLibrary(folder, paths, out, loadError)) return false;
			out.animations.erase(out.animations.begin());
			return true;
		};
		ClipLibrary rig;
		if (!LoadClipLibrary({}, { fs::absolute(skeleton).string() }, rig, error)) return false;
		std::vector<std::string> paths;
		for (const auto& [name, source] : sources) {
			try {
				CheckSource(ReadGlbJson(source.path), *rig.skeleton);
			} catch (const std::exception& ex) {
				throw std::runtime_error(name + ".glb: " + ex.what());
			}
			paths.push_back(source.path.lexically_relative(folder).generic_string());
		}
		ClipLibrary clips;
		if (!load(paths, clips, error)) return false;

		log << "Building " << id << '\n';
		Matching::MotionDatabase db;
		Sampler pose{ clips };
		std::size_t index = 0;
		for (const auto& [name, source] : sources) {
			try {
				Bake(pose, index++, source.path, *source.spec, name, db, log);
				db.clips.back().glbRelPath = source.path.lexically_relative(folder).generic_string();
			} catch (const std::exception& ex) {
				throw std::runtime_error(name + ".glb: " + ex.what());
			}
		}
		return BuildAddon(manifest.dump(), db, load, output, error);
	} catch (const std::exception& ex) {
		error = ex.what();
		return false;
	}
}
