#include "Animation/ClipLoader.h"

#include "fastgltf/core.hpp"
#include "fastgltf/tools.hpp"
#include "fastgltf/types.hpp"

#include "ozz/animation/offline/animation_builder.h"
#include "ozz/animation/offline/raw_animation.h"
#include "ozz/animation/offline/raw_skeleton.h"
#include "ozz/animation/offline/skeleton_builder.h"
#include "ozz/animation/runtime/skeleton_utils.h"
#include "ozz/base/maths/simd_math.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <unordered_map>

namespace fastgltf
{
	template <>
	struct ElementTraits<ozz::math::Float3> : ElementTraitsBase<ozz::math::Float3, AccessorType::Vec3, float> {};

	template <>
	struct ElementTraits<ozz::math::Quaternion> : ElementTraitsBase<ozz::math::Quaternion, AccessorType::Vec4, float> {};
}

namespace OSF::Locomotion::Animation
{
	namespace
	{
		std::string ToLower(std::string_view a_s)
		{
			std::string out{ a_s };
			for (auto& c : out) {
				if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
			}
			return out;
		}

		bool LoadGltfAsset(const std::filesystem::path& a_path, fastgltf::Asset& a_out, std::string& a_err)
		{
			std::ifstream f(a_path, std::ios::binary | std::ios::ate);
			if (!f) {
				a_err = "failed to open " + a_path.string();
				return false;
			}
			const auto sz = f.tellg();
			if (sz <= 0 || sz > 64 * 1024 * 1024) {
				a_err = "invalid file size for " + a_path.string();
				return false;
			}
			std::vector<std::byte> bytes(static_cast<std::size_t>(sz));
			f.seekg(0);
			if (!f.read(reinterpret_cast<char*>(bytes.data()), sz)) {
				a_err = "failed to read " + a_path.string();
				return false;
			}
			auto buf = fastgltf::GltfDataBuffer::FromBytes(bytes.data(), bytes.size());
			if (buf.error() != fastgltf::Error::None) {
				a_err = "fastgltf buffer error";
				return false;
			}
			fastgltf::Parser parser;
			const auto opts = fastgltf::Options::LoadExternalBuffers | fastgltf::Options::DecomposeNodeMatrices;
			const auto cats = fastgltf::Category::Animations | fastgltf::Category::Nodes |
			                  fastgltf::Category::Buffers | fastgltf::Category::BufferViews | fastgltf::Category::Accessors;
			auto parsed = parser.loadGltf(buf.get(), a_path.parent_path(), opts, cats);
			if (parsed.error() != fastgltf::Error::None) {
				a_err = "fastgltf parse error in " + a_path.filename().string();
				return false;
			}
			a_out = std::move(parsed.get());
			return true;
		}

		ozz::math::Transform NodeTrs(const fastgltf::Node& a_node)
		{
			ozz::math::Transform t = ozz::math::Transform::identity();
			if (std::holds_alternative<fastgltf::TRS>(a_node.transform)) {
				const auto& trs = std::get<fastgltf::TRS>(a_node.transform);
				t.translation = { trs.translation[0], trs.translation[1], trs.translation[2] };
				t.rotation = { trs.rotation[0], trs.rotation[1], trs.rotation[2], trs.rotation[3] };
				t.scale = { trs.scale[0], trs.scale[1], trs.scale[2] };
			}
			return t;
		}

		ozz::unique_ptr<ozz::animation::Skeleton> BuildSkeleton(const fastgltf::Asset& a_asset)
		{
			const auto& nodes = a_asset.nodes;
			std::vector<bool> isChild(nodes.size(), false);
			for (const auto& n : nodes) {
				for (auto ch : n.children) {
					if (ch < nodes.size()) isChild[ch] = true;
				}
			}

			ozz::animation::offline::RawSkeleton raw;
			struct Pending
			{
				std::size_t                                               idx;
				ozz::animation::offline::RawSkeleton::Joint::Children*    dst;
			};
			std::vector<bool> visited(nodes.size(), false);
			std::vector<Pending> stack;
			for (std::size_t i = nodes.size(); i-- > 0;) {
				if (!isChild[i]) stack.push_back({ i, &raw.roots });
			}

			while (!stack.empty()) {
				const auto cur = stack.back();
				stack.pop_back();
				if (cur.idx >= nodes.size() || visited[cur.idx]) return nullptr;
				visited[cur.idx] = true;
				const auto& n = nodes[cur.idx];
				auto& j = cur.dst->emplace_back();
				j.name = n.name.c_str();
				j.transform = NodeTrs(n);
				for (auto it = n.children.rbegin(); it != n.children.rend(); ++it) {
					if (*it < nodes.size()) stack.push_back({ *it, &j.children });
				}
			}
			if (!raw.Validate()) return nullptr;
			ozz::animation::offline::SkeletonBuilder builder;
			return builder(raw);
		}

		ozz::unique_ptr<ozz::animation::Animation> BuildAnimation(
			const fastgltf::Asset& a_asset,
			const ozz::animation::Skeleton& a_skel,
			const std::unordered_map<std::string, int>& a_jointByLowerName)
		{
			if (a_asset.animations.empty()) return nullptr;
			const auto& ganim = a_asset.animations[0];

			const int numJoints = a_skel.num_joints();
			ozz::animation::offline::RawAnimation raw;
			raw.tracks.resize(static_cast<std::size_t>(numJoints));
			raw.duration = 0.0f;

			for (const auto& ch : ganim.channels) {
				if (!ch.nodeIndex.has_value() || ch.nodeIndex.value() >= a_asset.nodes.size()) continue;
				if (ch.samplerIndex >= ganim.samplers.size()) continue;
				const auto& node = a_asset.nodes[ch.nodeIndex.value()];
				const auto it = a_jointByLowerName.find(ToLower(node.name.c_str()));
				if (it == a_jointByLowerName.end()) continue;

				const auto& sampler = ganim.samplers[ch.samplerIndex];
				if (sampler.inputAccessor >= a_asset.accessors.size() ||
					sampler.outputAccessor >= a_asset.accessors.size()) continue;
				const auto& timeAcc = a_asset.accessors[sampler.inputAccessor];
				const auto& dataAcc = a_asset.accessors[sampler.outputAccessor];
				if (timeAcc.count != dataAcc.count) continue;

				auto& track = raw.tracks[static_cast<std::size_t>(it->second)];
				for (std::size_t k = 0; k < timeAcc.count; ++k) {
					const float t = fastgltf::getAccessorElement<float>(a_asset, timeAcc, k);
					if (t > raw.duration) raw.duration = t;
					if (ch.path == fastgltf::AnimationPath::Rotation) {
						track.rotations.push_back({ t, fastgltf::getAccessorElement<ozz::math::Quaternion>(a_asset, dataAcc, k) });
					} else if (ch.path == fastgltf::AnimationPath::Translation) {
						track.translations.push_back({ t, fastgltf::getAccessorElement<ozz::math::Float3>(a_asset, dataAcc, k) });
					} else if (ch.path == fastgltf::AnimationPath::Scale) {
						track.scales.push_back({ t, fastgltf::getAccessorElement<ozz::math::Float3>(a_asset, dataAcc, k) });
					}
				}
			}

			if (raw.duration <= 0.0f) raw.duration = 1.0f / 30.0f;
			for (int i = 0; i < numJoints; ++i) {
				auto& track = raw.tracks[static_cast<std::size_t>(i)];
				const auto rest = ozz::animation::GetJointLocalRestPose(a_skel, i);
				if (track.rotations.empty()) track.rotations.push_back({ 0.0f, rest.rotation });
				if (track.translations.empty()) track.translations.push_back({ 0.0f, rest.translation });
				if (track.scales.empty()) track.scales.push_back({ 0.0f, rest.scale });
			}

			ozz::animation::offline::AnimationBuilder builder;
			return builder(raw);
		}
	}

	bool LoadClipLibrary(
		const std::filesystem::path&    a_rootDir,
		const std::vector<std::string>& a_glbRelPaths,
		ClipLibrary&                    a_out,
		std::string&                    a_outError)
	{
		a_out = {};
		if (a_glbRelPaths.empty()) {
			a_outError = "clip list is empty";
			return false;
		}

		std::unordered_map<std::string, int> jointByLower;
		a_out.animations.reserve(a_glbRelPaths.size());

		for (std::size_t i = 0; i < a_glbRelPaths.size(); ++i) {
			fastgltf::Asset asset;
			if (!LoadGltfAsset(a_rootDir / a_glbRelPaths[i], asset, a_outError)) {
				return false;
			}
			if (!a_out.skeleton) {
				a_out.skeleton = BuildSkeleton(asset);
				if (!a_out.skeleton) {
					a_outError = "failed to build ozz skeleton from " + a_glbRelPaths[i];
					return false;
				}
				const auto names = a_out.skeleton->joint_names();
				const int numJoints = a_out.skeleton->num_joints();
				a_out.restPose.resize(static_cast<std::size_t>(numJoints));
				for (int j = 0; j < numJoints; ++j) {
					jointByLower[ToLower(names[j])] = j;
					const auto rest = ozz::animation::GetJointLocalRestPose(*a_out.skeleton, j);
					a_out.restPose[static_cast<std::size_t>(j)] = {
						.pos = { rest.translation.x, rest.translation.y, rest.translation.z },
						.rot = { rest.rotation.x, rest.rotation.y, rest.rotation.z, rest.rotation.w },
					};
				}
			}

			auto anim = BuildAnimation(asset, *a_out.skeleton, jointByLower);
			if (!anim) {
				a_outError = "failed to build ozz animation from " + a_glbRelPaths[i];
				return false;
			}
			a_out.animations.push_back(std::move(anim));
		}

		return true;
	}

	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept
	{
		a_outTrs.resize(static_cast<std::size_t>(a_numJoints));
		for (int i = 0; i < a_numJoints; i += 4) {
			const auto& soa = a_soa[static_cast<std::size_t>(i / 4)];
			alignas(16) float tx[4], ty[4], tz[4];
			alignas(16) float rx[4], ry[4], rz[4], rw[4];
			ozz::math::StorePtr(soa.translation.x, tx);
			ozz::math::StorePtr(soa.translation.y, ty);
			ozz::math::StorePtr(soa.translation.z, tz);
			ozz::math::StorePtr(soa.rotation.x, rx);
			ozz::math::StorePtr(soa.rotation.y, ry);
			ozz::math::StorePtr(soa.rotation.z, rz);
			ozz::math::StorePtr(soa.rotation.w, rw);

			const int end = std::min(i + 4, a_numJoints);
			for (int k = i; k < end; ++k) {
				const int lane = k - i;
				auto& dst = a_outTrs[static_cast<std::size_t>(k)];
				dst.pos[0] = tx[lane];
				dst.pos[1] = ty[lane];
				dst.pos[2] = tz[lane];
				dst.rot[0] = rx[lane];
				dst.rot[1] = ry[lane];
				dst.rot[2] = rz[lane];
				dst.rot[3] = rw[lane];
			}
		}
	}
}
