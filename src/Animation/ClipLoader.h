#pragma once

// Engine-free GLB -> ozz skeleton + runtime animation loader for OSF Locomotion.

#include "Animation/PoseWarping.h"
#include "Math/LocomotionMath.h"

#include "ozz/animation/runtime/animation.h"
#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/animation/runtime/skeleton.h"
#include "ozz/base/maths/simd_math.h"
#include "ozz/base/maths/soa_transform.h"
#include "ozz/base/memory/unique_ptr.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Animation
{
	using JointTrs = Math::PoseJoint;

	// Exact Starfield human rig locomotion bones driven by GASP retargeting (71 bones).
	// Everything outside this allowlist (Root, face, eyes, hair, cloth, weapons, IK targets) stays
	// engine-driven and never needs animated tracks in runtime ozz clips or `.ozzcache`.
	inline constexpr std::array<std::string_view, 71> kDrivenLocomotionBones = {
		"com",
		"c_hips", "c_waist", "c_spine", "c_spine1", "c_spine2", "c_chest",
		"c_neck", "c_neck_twist", "c_neck1", "c_head",
		"l_thigh", "l_thigh_twist", "l_thigh_twist1", "l_calf", "l_foot", "l_toe",
		"r_thigh", "r_thigh_twist", "r_thigh_twist1", "r_calf", "r_foot", "r_toe",
		"l_clavicle", "l_biceps", "l_biceps_twist", "l_biceps_twist1",
		"l_forearm", "l_wrist_twist", "l_wrist_twist1", "l_wrist_twist2", "l_wrist",
		"r_clavicle", "r_biceps", "r_biceps_twist", "r_biceps_twist1",
		"r_forearm", "r_wrist_twist", "r_wrist_twist1", "r_wrist_twist2", "r_wrist",
		"l_thumb", "l_thumb1", "l_thumb2",
		"l_index", "l_index1", "l_index2",
		"l_middle", "l_middle1", "l_middle2",
		"l_ring", "l_ring1", "l_ring2",
		"l_pinky", "l_pinky1", "l_pinky2",
		"r_thumb", "r_thumb1", "r_thumb2",
		"r_index", "r_index1", "r_index2",
		"r_middle", "r_middle1", "r_middle2",
		"r_ring", "r_ring1", "r_ring2",
		"r_pinky", "r_pinky1", "r_pinky2",
	};

	[[nodiscard]] inline bool IsDrivenLocomotionBoneName(std::string_view a_lowerName) noexcept
	{
		for (const auto& name : kDrivenLocomotionBones) {
			if (a_lowerName == name) {
				return true;
			}
		}
		return false;
	}

	struct ClipLibrary
	{
		// Decoded tracks are immutable. Sex-specific tables share the same Ozz
		// objects (including the original ozz::Deleter) across unmodified slots.
		std::shared_ptr<const ozz::animation::Skeleton>               skeleton;
		std::vector<std::shared_ptr<const ozz::animation::Animation>> animations;
		std::vector<JointTrs>                                         restPose;

		[[nodiscard]] bool Valid() const noexcept { return skeleton != nullptr && !animations.empty(); }
		[[nodiscard]] int  NumJoints() const noexcept { return skeleton ? skeleton->num_joints() : 0; }
	};

	// Shared runtime representation for development caches and release packs.
	void PopulateRestPose(const ozz::animation::Skeleton& a_skeleton, std::vector<JointTrs>& a_outRestPose,
		std::vector<ozz::math::Transform>* a_outTransforms = nullptr);
	bool ReadClipArchive(std::span<const std::byte> a_bytes, std::size_t a_expectedClipCount, ClipLibrary& a_out);
	bool AppendClipArchive(std::vector<std::byte>& a_bytes, const ClipLibrary& a_lib);

	// Loads a shared ozz skeleton from the first GLB and compiles every clip against it.
	// When `a_cachePath` is non-empty, loads pre-built ozz runtime objects from a self-invalidating
	// binary `.ozzcache` pack if all source GLB paths, sizes, and mtimes match (rebuilding and
	// atomically refreshing the cache on miss; silently ignores cache write errors on read-only dirs).
	bool LoadClipLibrary(
		const std::filesystem::path&     a_rootDir,
		const std::vector<std::string>&  a_glbRelPaths,
		ClipLibrary&                     a_out,
		std::string&                     a_outError,
		const std::filesystem::path&     a_cachePath = {},
		bool*                            a_outCacheHit = nullptr,
		bool                             a_stripUndrivenTracks = true);

	// Precomputes per-SoA-block SIMD blend factors (0.0=lower, 0.5=mid spine, 1.0=upper) once on skeleton load
	// so per-slot split upper/lower weights pack in 1 SIMD multiply-add per 4 joints with zero branches.
	inline void BuildBlendTierFactors(
		const std::vector<std::uint8_t>&       a_jointTiers,
		std::size_t                            a_numSoaJoints,
		std::vector<ozz::math::SimdFloat4>&    a_outFactors)
	{
		a_outFactors.resize(a_numSoaJoints);
		const std::size_t totalJoints = a_jointTiers.size();
		for (std::size_t soaI = 0; soaI < a_numSoaJoints; ++soaI) {
			float lanes[4]{ 0.0f, 0.0f, 0.0f, 0.0f };
			for (std::size_t lane = 0; lane < 4; ++lane) {
				const std::size_t j = soaI * 4u + lane;
				if (j < totalJoints) {
					const std::uint8_t tier = a_jointTiers[j];
					lanes[lane] = (tier == 2u) ? 1.0f : ((tier == 1u) ? 0.5f : 0.0f);
				}
			}
			a_outFactors[soaI] = ozz::math::simd_float4::Load(lanes[0], lanes[1], lanes[2], lanes[3]);
		}
	}

	inline void FillSplitJointWeights(
		const std::vector<ozz::math::SimdFloat4>& a_tierFactors,
		float                                     a_wLow,
		float                                     a_wUp,
		std::vector<ozz::math::SimdFloat4>&       a_outWeights) noexcept
	{
		const std::size_t n = std::min(a_tierFactors.size(), a_outWeights.size());
		const ozz::math::SimdFloat4 vLow = ozz::math::simd_float4::Load1(a_wLow);
		const ozz::math::SimdFloat4 vDiff = ozz::math::simd_float4::Load1(a_wUp - a_wLow);
		for (std::size_t i = 0; i < n; ++i) {
			a_outWeights[i] = vLow + a_tierFactors[i] * vDiff;
		}
	}

	// Root motion is stripped from the retargeted clips. COM carries the
	// corresponding body displacement on the Starfield skeleton.
	inline void SetRootBlendWeight(std::vector<ozz::math::SimdFloat4>& weights, int com, float weight) noexcept
	{
		if (com < 0 || static_cast<std::size_t>(com / 4) >= weights.size()) return;
		auto& lanes = weights[com / 4];
		lanes = ozz::math::SetI(lanes, ozz::math::simd_float4::Load1(weight), com % 4);
	}

	// Unpacks ozz SoaTransform output directly into any AoS joint type with pos[3] and rot[4].
	template <typename JointT>
	inline void UnpackSoaToAoS(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointT>&                        a_outJoints) noexcept
	{
		a_outJoints.resize(static_cast<std::size_t>(a_numJoints));
		JointT* const out = a_outJoints.data();
		const int fullEnd = a_numJoints & ~3;
		for (int i = 0; i < fullEnd; i += 4) {
			const auto& soa = a_soa[static_cast<std::size_t>(i >> 2)];
			alignas(16) float tx[4], ty[4], tz[4];
			alignas(16) float rx[4], ry[4], rz[4], rw[4];
			ozz::math::StorePtr(soa.translation.x, tx);
			ozz::math::StorePtr(soa.translation.y, ty);
			ozz::math::StorePtr(soa.translation.z, tz);
			ozz::math::StorePtr(soa.rotation.x, rx);
			ozz::math::StorePtr(soa.rotation.y, ry);
			ozz::math::StorePtr(soa.rotation.z, rz);
			ozz::math::StorePtr(soa.rotation.w, rw);

			for (int lane = 0; lane < 4; ++lane) {
				auto& dst = out[i + lane];
				dst.pos[0] = tx[lane];
				dst.pos[1] = ty[lane];
				dst.pos[2] = tz[lane];
				dst.rot[0] = rx[lane];
				dst.rot[1] = ry[lane];
				dst.rot[2] = rz[lane];
				dst.rot[3] = rw[lane];
			}
		}
		if (fullEnd < a_numJoints) {
			const auto& soa = a_soa[static_cast<std::size_t>(fullEnd >> 2)];
			alignas(16) float tx[4], ty[4], tz[4];
			alignas(16) float rx[4], ry[4], rz[4], rw[4];
			ozz::math::StorePtr(soa.translation.x, tx);
			ozz::math::StorePtr(soa.translation.y, ty);
			ozz::math::StorePtr(soa.translation.z, tz);
			ozz::math::StorePtr(soa.rotation.x, rx);
			ozz::math::StorePtr(soa.rotation.y, ry);
			ozz::math::StorePtr(soa.rotation.z, rz);
			ozz::math::StorePtr(soa.rotation.w, rw);

			for (int k = fullEnd; k < a_numJoints; ++k) {
				const int lane = k - fullEnd;
				auto& dst = out[k];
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

	// Reads a single joint from an ozz SoaTransform buffer into an AoS joint (zero full-skeleton unpack).
	template <typename JointT>
	inline void ReadSoaJoint(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_jointIdx,
		JointT&                                     a_outJoint) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(a_jointIdx >> 2);
		const int lane = a_jointIdx & 3;
		if (block >= a_soa.size()) return;
		const auto& soa = a_soa[block];
		alignas(16) float v[4];
		ozz::math::StorePtr(soa.translation.x, v); a_outJoint.pos[0] = v[lane];
		ozz::math::StorePtr(soa.translation.y, v); a_outJoint.pos[1] = v[lane];
		ozz::math::StorePtr(soa.translation.z, v); a_outJoint.pos[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.x, v);    a_outJoint.rot[0] = v[lane];
		ozz::math::StorePtr(soa.rotation.y, v);    a_outJoint.rot[1] = v[lane];
		ozz::math::StorePtr(soa.rotation.z, v);    a_outJoint.rot[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.w, v);    a_outJoint.rot[3] = v[lane];
	}

	// Reads only a single joint's rotation from an ozz SoaTransform buffer (skips translation unpack).
	template <typename JointT>
	inline void ReadSoaJointRot(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_jointIdx,
		JointT&                                     a_outJoint) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(a_jointIdx >> 2);
		const int lane = a_jointIdx & 3;
		if (block >= a_soa.size()) return;
		const auto& soa = a_soa[block];
		alignas(16) float v[4];
		ozz::math::StorePtr(soa.rotation.x, v); a_outJoint.rot[0] = v[lane];
		ozz::math::StorePtr(soa.rotation.y, v); a_outJoint.rot[1] = v[lane];
		ozz::math::StorePtr(soa.rotation.z, v); a_outJoint.rot[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.w, v); a_outJoint.rot[3] = v[lane];
	}

	// Writes a single AoS joint back into an ozz SoaTransform buffer (preserving the other 3 SIMD lanes).
	template <typename JointT>
	inline void WriteSoaJoint(
		std::vector<ozz::math::SoaTransform>& a_soa,
		int                                   a_jointIdx,
		const JointT&                         a_joint,
		bool                                  a_writePos = true) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(a_jointIdx >> 2);
		const int lane = a_jointIdx & 3;
		if (block >= a_soa.size()) return;
		auto& soa = a_soa[block];
		alignas(16) float v[4];
		if (a_writePos) {
			ozz::math::StorePtr(soa.translation.x, v); v[lane] = a_joint.pos[0]; soa.translation.x = ozz::math::simd_float4::LoadPtr(v);
			ozz::math::StorePtr(soa.translation.y, v); v[lane] = a_joint.pos[1]; soa.translation.y = ozz::math::simd_float4::LoadPtr(v);
			ozz::math::StorePtr(soa.translation.z, v); v[lane] = a_joint.pos[2]; soa.translation.z = ozz::math::simd_float4::LoadPtr(v);
		}
		ozz::math::StorePtr(soa.rotation.x, v); v[lane] = a_joint.rot[0]; soa.rotation.x = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.y, v); v[lane] = a_joint.rot[1]; soa.rotation.y = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.z, v); v[lane] = a_joint.rot[2]; soa.rotation.z = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.w, v); v[lane] = a_joint.rot[3]; soa.rotation.w = ozz::math::simd_float4::LoadPtr(v);
	}

	// Applies OrientationWarper directly onto a single BlendStack slot's ozz SoaTransform buffer
	// (touches only COM + 4 spine joints so ozz SIMD BlendingJob blends pre-warped slots natively).
	inline void ApplyOrientationWarpToSoa(
		std::vector<ozz::math::SoaTransform>& a_ioSoa,
		int                                   a_numJoints,
		const SpineChainIndices&              a_chain,
		float                                 a_warpAngleCw,
		const OrientationWarper::Config&      a_cfg = {}) noexcept
	{
		if (std::abs(a_warpAngleCw) < 1e-4f || !a_chain.Valid() || a_chain.com >= a_numJoints) {
			return;
		}
		Matching::InertialPoseJoint comJoint{};
		ReadSoaJoint(a_ioSoa, a_chain.com, comJoint);

		Matching::InertialPoseJoint spineJoints[4]{};
		Matching::InertialPoseJoint* spinePtrs[4]{};
		int validIdx[4]{};
		int spineCount = 0;
		for (int idx : a_chain.spine) {
			if (idx >= 0 && idx < a_numJoints) {
				ReadSoaJointRot(a_ioSoa, idx, spineJoints[spineCount]);
				spinePtrs[spineCount] = &spineJoints[spineCount];
				validIdx[spineCount] = idx;
				++spineCount;
			}
		}

		OrientationWarper::ApplyWarpAngleToChain(comJoint, spinePtrs, spineCount, a_warpAngleCw, a_cfg);

		WriteSoaJoint(a_ioSoa, a_chain.com, comJoint, /*a_writePos=*/true);
		for (int i = 0; i < spineCount; ++i) {
			WriteSoaJoint(a_ioSoa, validIdx[i], spineJoints[i], /*a_writePos=*/false);
		}
	}

	// C_Hips and C_Spine are siblings. During camera steering, align the
	// legs to travel without advancing the torso ahead of its facing spring.
	inline void ApplySteeringWarpToSoa(
		std::vector<ozz::math::SoaTransform>& soa, int count, const SpineChainIndices& chain,
		float totalCw, float hipsCw) noexcept
	{
		if (!chain.Valid() || chain.com >= count || chain.hips >= count) return;
		ApplyOrientationWarpToSoa(soa, count, chain, totalCw - hipsCw);
		if (std::abs(hipsCw) < 1e-4f) return;
		Matching::InertialPoseJoint com{}, hips{};
		ReadSoaJointRot(soa, chain.com, com);
		ReadSoaJointRot(soa, chain.hips, hips);
		// Express actor up in COM space, including any bank in the parent.
		const float inv[4]{ -com.rot[0], -com.rot[1], -com.rot[2], com.rot[3] };
		float yaw[4], world[4], rotated[4];
		Math::QuatYawZ(-hipsCw, yaw);
		Matching::detail::QuatMul(com.rot, hips.rot, world);
		Matching::detail::QuatMul(yaw, world, rotated);
		Matching::detail::QuatMul(inv, rotated, hips.rot);
		WriteSoaJoint(soa, chain.hips, hips, false);
	}

	// Unpacks ozz SoaTransform output directly into AoS JointTrs (no matrix round-trip).
	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept;
}
