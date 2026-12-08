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
#include <atomic>
#include <cctype>
#include <cmath>
#include <fstream>
#include <mutex>
#include <thread>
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
		void ToLowerInto(std::string_view a_s, std::string& a_out)
		{
			a_out.resize(a_s.size());
			for (std::size_t i = 0; i < a_s.size(); ++i) {
				const char c = a_s[i];
				a_out[i] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
			}
		}

		std::string ToLower(std::string_view a_s)
		{
			std::string out;
			ToLowerInto(a_s, out);
			return out;
		}

		bool LoadGltfAsset(
			const std::filesystem::path& a_path,
			fastgltf::Parser&            a_parser,
			std::vector<std::byte>&      a_fileBuf,
			fastgltf::Asset&             a_out,
			std::string&                 a_err)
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
			a_fileBuf.resize(static_cast<std::size_t>(sz));
			f.seekg(0);
			if (!f.read(reinterpret_cast<char*>(a_fileBuf.data()), sz)) {
				a_err = "failed to read " + a_path.string();
				return false;
			}
			auto buf = fastgltf::GltfDataBuffer::FromBytes(a_fileBuf.data(), a_fileBuf.size());
			if (buf.error() != fastgltf::Error::None) {
				a_err = "fastgltf buffer error";
				return false;
			}
			const auto opts = fastgltf::Options::LoadExternalBuffers | fastgltf::Options::DecomposeNodeMatrices;
			const auto cats = fastgltf::Category::Animations | fastgltf::Category::Nodes |
			                  fastgltf::Category::Buffers | fastgltf::Category::BufferViews | fastgltf::Category::Accessors;
			auto parsed = a_parser.loadGltf(buf.get(), a_path.parent_path(), opts, cats);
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
			const fastgltf::Asset&                         a_asset,
			const std::vector<ozz::math::Transform>&       a_restTransforms,
			const std::unordered_map<std::string, int>&    a_jointByLowerName,
			std::string&                                   a_lowerScratch,
			std::vector<float>&                            a_timesScratch)
		{
			if (a_asset.animations.empty()) return nullptr;
			const auto& ganim = a_asset.animations[0];

			const std::size_t numJoints = a_restTransforms.size();
			ozz::animation::offline::RawAnimation raw;
			raw.tracks.resize(numJoints);
			raw.duration = 0.0f;

			for (const auto& ch : ganim.channels) {
				if (!ch.nodeIndex.has_value() || ch.nodeIndex.value() >= a_asset.nodes.size()) continue;
				if (ch.samplerIndex >= ganim.samplers.size()) continue;
				const auto& node = a_asset.nodes[ch.nodeIndex.value()];
				ToLowerInto(node.name.c_str(), a_lowerScratch);
				const auto it = a_jointByLowerName.find(a_lowerScratch);
				if (it == a_jointByLowerName.end()) continue;

				const auto& sampler = ganim.samplers[ch.samplerIndex];
				if (sampler.inputAccessor >= a_asset.accessors.size() ||
					sampler.outputAccessor >= a_asset.accessors.size()) continue;
				const auto& timeAcc = a_asset.accessors[sampler.inputAccessor];
				const auto& dataAcc = a_asset.accessors[sampler.outputAccessor];
				if (timeAcc.count != dataAcc.count || timeAcc.count == 0) continue;

				const std::size_t keyCount = timeAcc.count;
				a_timesScratch.resize(keyCount);
				fastgltf::copyFromAccessor<float>(a_asset, timeAcc, a_timesScratch.data());
				for (float t : a_timesScratch) {
					if (t > raw.duration) raw.duration = t;
				}

				auto& track = raw.tracks[static_cast<std::size_t>(it->second)];
				if (ch.path == fastgltf::AnimationPath::Rotation) {
					track.rotations.reserve(track.rotations.size() + keyCount);
					fastgltf::iterateAccessorWithIndex<ozz::math::Quaternion>(
						a_asset, dataAcc, [&](const ozz::math::Quaternion& q, std::size_t k) {
							track.rotations.push_back({ a_timesScratch[k], q });
						});
				} else if (ch.path == fastgltf::AnimationPath::Translation) {
					track.translations.reserve(track.translations.size() + keyCount);
					fastgltf::iterateAccessorWithIndex<ozz::math::Float3>(
						a_asset, dataAcc, [&](const ozz::math::Float3& v, std::size_t k) {
							track.translations.push_back({ a_timesScratch[k], v });
						});
				} else if (ch.path == fastgltf::AnimationPath::Scale) {
					track.scales.reserve(track.scales.size() + keyCount);
					fastgltf::iterateAccessorWithIndex<ozz::math::Float3>(
						a_asset, dataAcc, [&](const ozz::math::Float3& v, std::size_t k) {
							track.scales.push_back({ a_timesScratch[k], v });
						});
				}
			}

			if (raw.duration <= 0.0f) raw.duration = 1.0f / 30.0f;
			for (std::size_t i = 0; i < numJoints; ++i) {
				auto& track = raw.tracks[i];
				const auto& rest = a_restTransforms[i];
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

		// 1. Load clip 0 synchronously to build the shared ozz skeleton, rest pose, and lookup map.
		std::unordered_map<std::string, int> jointByLower;
		std::vector<ozz::math::Transform> restTransforms;
		const std::size_t clipCount = a_glbRelPaths.size();
		a_out.animations.resize(clipCount);

		{
			fastgltf::Parser parser;
			std::vector<std::byte> fileBuf;
			std::string lowerScratch;
			std::vector<float> timesScratch;
			fastgltf::Asset asset;
			if (!LoadGltfAsset(a_rootDir / a_glbRelPaths[0], parser, fileBuf, asset, a_outError)) {
				return false;
			}
			a_out.skeleton = BuildSkeleton(asset);
			if (!a_out.skeleton) {
				a_outError = "failed to build ozz skeleton from " + a_glbRelPaths[0];
				return false;
			}
			const auto names = a_out.skeleton->joint_names();
			const int numJoints = a_out.skeleton->num_joints();
			a_out.restPose.resize(static_cast<std::size_t>(numJoints));
			restTransforms.resize(static_cast<std::size_t>(numJoints));
			jointByLower.reserve(static_cast<std::size_t>(numJoints) * 2u);
			for (int j = 0; j < numJoints; ++j) {
				jointByLower[ToLower(names[j])] = j;
				const auto rest = ozz::animation::GetJointLocalRestPose(*a_out.skeleton, j);
				restTransforms[static_cast<std::size_t>(j)] = rest;
				a_out.restPose[static_cast<std::size_t>(j)] = {
					.pos = { rest.translation.x, rest.translation.y, rest.translation.z },
					.rot = { rest.rotation.x, rest.rotation.y, rest.rotation.z, rest.rotation.w },
				};
			}

			a_out.animations[0] = BuildAnimation(asset, restTransforms, jointByLower, lowerScratch, timesScratch);
			if (!a_out.animations[0]) {
				a_outError = "failed to build ozz animation from " + a_glbRelPaths[0];
				return false;
			}
		}

		if (clipCount == 1) {
			return true;
		}

		// 2. Load & compile remaining GLBs in parallel (each worker owns its own parser & scratch buffers).
		const unsigned hw = std::thread::hardware_concurrency();
		const std::size_t workerCount = std::min<std::size_t>(
			clipCount - 1,
			std::max<std::size_t>(1, std::min<std::size_t>(hw > 0 ? hw : 4, 8)));

		std::atomic<std::size_t> nextIndex{ 1 };
		std::atomic_bool         failed{ false };
		std::mutex               errLock;
		std::string              firstErr;

		auto workerFn = [&]() {
			fastgltf::Parser       parser;
			std::vector<std::byte> fileBuf;
			fileBuf.reserve(512 * 1024);
			std::string            lowerScratch;
			lowerScratch.reserve(64);
			std::vector<float>     timesScratch;
			timesScratch.reserve(512);

			while (!failed.load(std::memory_order_relaxed)) {
				const std::size_t i = nextIndex.fetch_add(1, std::memory_order_relaxed);
				if (i >= clipCount) {
					break;
				}
				fastgltf::Asset asset;
				std::string localErr;
				if (!LoadGltfAsset(a_rootDir / a_glbRelPaths[i], parser, fileBuf, asset, localErr)) {
					if (!failed.exchange(true, std::memory_order_acq_rel)) {
						std::scoped_lock l{ errLock };
						firstErr = std::move(localErr);
					}
					break;
				}
				auto anim = BuildAnimation(asset, restTransforms, jointByLower, lowerScratch, timesScratch);
				if (!anim) {
					if (!failed.exchange(true, std::memory_order_acq_rel)) {
						std::scoped_lock l{ errLock };
						firstErr = "failed to build ozz animation from " + a_glbRelPaths[i];
					}
					break;
				}
				a_out.animations[i] = std::move(anim);
			}
		};

		if (workerCount <= 1) {
			workerFn();
		} else {
			std::vector<std::thread> workers;
			workers.reserve(workerCount);
			for (std::size_t w = 0; w < workerCount; ++w) {
				workers.emplace_back(workerFn);
			}
			for (auto& t : workers) {
				t.join();
			}
		}

		if (failed.load(std::memory_order_acquire)) {
			a_out = {};
			a_outError = std::move(firstErr);
			return false;
		}
		return true;
	}

	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept
	{
		UnpackSoaToAoS(a_soa, a_numJoints, a_outTrs);
	}
}
