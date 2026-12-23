#pragma once

// Engine-free GLB -> ozz skeleton + runtime animation loader for OSF Locomotion.

#include "Animation/LowerBodyMask.h"
#include "Animation/OrientationWarper.h"
#include "Matching/MotionDatabase.h"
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

	[[nodiscard]] inline bool IsDrivenLocomotionBoneName(std::string_view lowerName) noexcept
	{
		for (const auto& name : kDrivenLocomotionBones) {
			if (lowerName == name) {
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
	void PopulateRestPose(const ozz::animation::Skeleton& skeleton, std::vector<JointTrs>& outRestPose,
		std::vector<ozz::math::Transform>* outTransforms = nullptr);
	bool ReadClipArchive(std::span<const std::byte> bytes, std::size_t expectedClipCount, ClipLibrary& out);
	bool AppendClipArchive(std::vector<std::byte>& bytes, const ClipLibrary& lib);

	// Loads a shared ozz skeleton from the first GLB and compiles every clip against it.
	// When `cachePath` is non-empty, loads pre-built ozz runtime objects from a self-invalidating
	// binary `.ozzcache` pack if all source GLB paths, sizes, and mtimes match (rebuilding and
	// atomically refreshing the cache on miss; silently ignores cache write errors on read-only dirs).
	bool LoadClipLibrary(
		const std::filesystem::path&     rootDir,
		const std::vector<std::string>&  glbRelPaths,
		ClipLibrary&                     out,
		std::string&                     outError,
		const std::filesystem::path&     cachePath = {},
		bool*                            outCacheHit = nullptr,
		bool                             stripUndrivenTracks = true);

	// Precomputes per-SoA-block SIMD blend factors (0.0=lower, 0.5=mid spine, 1.0=upper) once on skeleton load
	// so per-slot split upper/lower weights pack in 1 SIMD multiply-add per 4 joints with zero branches.
	inline void BuildBlendTierFactors(
		const std::vector<std::uint8_t>&       jointTiers,
		std::size_t                            numSoaJoints,
		std::vector<ozz::math::SimdFloat4>&    outFactors)
	{
		outFactors.resize(numSoaJoints);
		const std::size_t totalJoints = jointTiers.size();
		for (std::size_t soaI = 0; soaI < numSoaJoints; ++soaI) {
			float lanes[4]{ 0.0f, 0.0f, 0.0f, 0.0f };
			for (std::size_t lane = 0; lane < 4; ++lane) {
				const std::size_t j = soaI * 4u + lane;
				if (j < totalJoints) {
					const std::uint8_t tier = jointTiers[j];
					lanes[lane] = (tier == 2u) ? 1.0f : ((tier == 1u) ? 0.5f : 0.0f);
				}
			}
			outFactors[soaI] = ozz::math::simd_float4::Load(lanes[0], lanes[1], lanes[2], lanes[3]);
		}
	}

	inline void FillSplitJointWeights(
		const std::vector<ozz::math::SimdFloat4>& tierFactors,
		float                                     wLow,
		float                                     wUp,
		std::vector<ozz::math::SimdFloat4>&       outWeights) noexcept
	{
		const std::size_t n = std::min(tierFactors.size(), outWeights.size());
		const ozz::math::SimdFloat4 vLow = ozz::math::simd_float4::Load1(wLow);
		const ozz::math::SimdFloat4 vDiff = ozz::math::simd_float4::Load1(wUp - wLow);
		for (std::size_t i = 0; i < n; ++i) {
			outWeights[i] = vLow + tierFactors[i] * vDiff;
		}
	}

	// Puts joint rotations back into a sampled pose and leaves its translations and scales alone.
	template <typename JointT>
	inline void PackRotationsToSoa(
		const std::vector<JointT>&           joints,
		std::vector<ozz::math::SoaTransform>& ioSoa) noexcept
	{
		for (std::size_t first = 0; first < joints.size(); first += 4) {
			auto& q = ioSoa[first / 4].rotation;
			alignas(16) float lanes[4][4];
			ozz::math::StorePtr(q.x, lanes[0]);
			ozz::math::StorePtr(q.y, lanes[1]);
			ozz::math::StorePtr(q.z, lanes[2]);
			ozz::math::StorePtr(q.w, lanes[3]);
			for (std::size_t lane = 0; lane < 4 && first + lane < joints.size(); ++lane) {
				for (std::size_t k = 0; k < 4; ++k) lanes[k][lane] = joints[first + lane].rot[k];
			}
			q.x = ozz::math::simd_float4::LoadPtr(lanes[0]);
			q.y = ozz::math::simd_float4::LoadPtr(lanes[1]);
			q.z = ozz::math::simd_float4::LoadPtr(lanes[2]);
			q.w = ozz::math::simd_float4::LoadPtr(lanes[3]);
		}
	}

	// Unpacks ozz SoaTransform output directly into any AoS joint type with pos[3] and rot[4].
	template <typename JointT>
	inline void UnpackSoaToAoS(
		const std::vector<ozz::math::SoaTransform>& soaTransforms,
		int                                         numJoints,
		std::vector<JointT>&                        outJoints) noexcept
	{
		outJoints.resize(static_cast<std::size_t>(numJoints));
		JointT* const out = outJoints.data();
		const int fullEnd = numJoints & ~3;
		for (int i = 0; i < fullEnd; i += 4) {
			const auto& soa = soaTransforms[static_cast<std::size_t>(i >> 2)];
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
		if (fullEnd < numJoints) {
			const auto& soa = soaTransforms[static_cast<std::size_t>(fullEnd >> 2)];
			alignas(16) float tx[4], ty[4], tz[4];
			alignas(16) float rx[4], ry[4], rz[4], rw[4];
			ozz::math::StorePtr(soa.translation.x, tx);
			ozz::math::StorePtr(soa.translation.y, ty);
			ozz::math::StorePtr(soa.translation.z, tz);
			ozz::math::StorePtr(soa.rotation.x, rx);
			ozz::math::StorePtr(soa.rotation.y, ry);
			ozz::math::StorePtr(soa.rotation.z, rz);
			ozz::math::StorePtr(soa.rotation.w, rw);

			for (int k = fullEnd; k < numJoints; ++k) {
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
		const std::vector<ozz::math::SoaTransform>& soaTransforms,
		int                                         jointIdx,
		JointT&                                     outJoint) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(jointIdx >> 2);
		const int lane = jointIdx & 3;
		if (block >= soaTransforms.size()) return;
		const auto& soa = soaTransforms[block];
		alignas(16) float v[4];
		ozz::math::StorePtr(soa.translation.x, v); outJoint.pos[0] = v[lane];
		ozz::math::StorePtr(soa.translation.y, v); outJoint.pos[1] = v[lane];
		ozz::math::StorePtr(soa.translation.z, v); outJoint.pos[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.x, v);    outJoint.rot[0] = v[lane];
		ozz::math::StorePtr(soa.rotation.y, v);    outJoint.rot[1] = v[lane];
		ozz::math::StorePtr(soa.rotation.z, v);    outJoint.rot[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.w, v);    outJoint.rot[3] = v[lane];
	}

	// Reads only a single joint's rotation from an ozz SoaTransform buffer (skips translation unpack).
	template <typename JointT>
	inline void ReadSoaJointRot(
		const std::vector<ozz::math::SoaTransform>& soaTransforms,
		int                                         jointIdx,
		JointT&                                     outJoint) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(jointIdx >> 2);
		const int lane = jointIdx & 3;
		if (block >= soaTransforms.size()) return;
		const auto& soa = soaTransforms[block];
		alignas(16) float v[4];
		ozz::math::StorePtr(soa.rotation.x, v); outJoint.rot[0] = v[lane];
		ozz::math::StorePtr(soa.rotation.y, v); outJoint.rot[1] = v[lane];
		ozz::math::StorePtr(soa.rotation.z, v); outJoint.rot[2] = v[lane];
		ozz::math::StorePtr(soa.rotation.w, v); outJoint.rot[3] = v[lane];
	}

	// Writes a single AoS joint back into an ozz SoaTransform buffer (preserving the other 3 SIMD lanes).
	template <typename JointT>
	inline void WriteSoaJoint(
		std::vector<ozz::math::SoaTransform>& soaTransforms,
		int                                   jointIdx,
		const JointT&                         joint,
		bool                                  writePos = true) noexcept
	{
		const std::size_t block = static_cast<std::size_t>(jointIdx >> 2);
		const int lane = jointIdx & 3;
		if (block >= soaTransforms.size()) return;
		auto& soa = soaTransforms[block];
		alignas(16) float v[4];
		if (writePos) {
			ozz::math::StorePtr(soa.translation.x, v); v[lane] = joint.pos[0]; soa.translation.x = ozz::math::simd_float4::LoadPtr(v);
			ozz::math::StorePtr(soa.translation.y, v); v[lane] = joint.pos[1]; soa.translation.y = ozz::math::simd_float4::LoadPtr(v);
			ozz::math::StorePtr(soa.translation.z, v); v[lane] = joint.pos[2]; soa.translation.z = ozz::math::simd_float4::LoadPtr(v);
		}
		ozz::math::StorePtr(soa.rotation.x, v); v[lane] = joint.rot[0]; soa.rotation.x = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.y, v); v[lane] = joint.rot[1]; soa.rotation.y = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.z, v); v[lane] = joint.rot[2]; soa.rotation.z = ozz::math::simd_float4::LoadPtr(v);
		ozz::math::StorePtr(soa.rotation.w, v); v[lane] = joint.rot[3]; soa.rotation.w = ozz::math::simd_float4::LoadPtr(v);
	}

	// Applies OrientationWarper directly onto a single BlendStack slot's ozz SoaTransform buffer
	// (touches only COM + 4 spine joints so ozz SIMD BlendingJob blends pre-warped slots natively).
	inline void ApplyOrientationWarpToSoa(
		std::vector<ozz::math::SoaTransform>& ioSoa,
		int                                   numJoints,
		const SpineChainIndices&              chain,
		float                                 warpAngleCw,
		const OrientationWarper::Config&      cfg = {}) noexcept
	{
		if (std::abs(warpAngleCw) < 1e-4f || !chain.Valid() || chain.com >= numJoints) {
			return;
		}
		Matching::InertialPoseJoint comJoint{};
		ReadSoaJoint(ioSoa, chain.com, comJoint);

		Matching::InertialPoseJoint spineJoints[4]{};
		Matching::InertialPoseJoint* spinePtrs[4]{};
		int validIdx[4]{};
		int spineCount = 0;
		for (int idx : chain.spine) {
			if (idx >= 0 && idx < numJoints) {
				ReadSoaJointRot(ioSoa, idx, spineJoints[spineCount]);
				spinePtrs[spineCount] = &spineJoints[spineCount];
				validIdx[spineCount] = idx;
				++spineCount;
			}
		}

		OrientationWarper::ApplyWarpAngleToChain(comJoint, spinePtrs, spineCount, warpAngleCw, cfg);

		WriteSoaJoint(ioSoa, chain.com, comJoint, /*writePos=*/true);
		for (int i = 0; i < spineCount; ++i) {
			WriteSoaJoint(ioSoa, validIdx[i], spineJoints[i], /*writePos=*/false);
		}
	}

	// Sprint pivots can carry over 110 degrees of counter-rotation under
	// the extracted root. Correct the sampled slot before blending so its
	// correction fades with the pose, even on an interrupted turn.
	inline void AlignSprintPivot(
		std::vector<ozz::math::SoaTransform>& soa, std::span<const JointTrs> rest, const SpineChainIndices& chain,
		const Matching::ClipEntry& clip, bool steeredTurn, bool sprintPlant = false) noexcept
	{
		if (!steeredTurn || !clip.isTurn180 || clip.gait != Matching::ClipGait::kSprint || clip.slopeDir ||
		    !chain.Valid() || static_cast<std::size_t>(chain.hips) >= rest.size()) return;

		// Measure both branches in COM space. Following just the pelvis
		// pulls the shoulders back as the planted leg releases.
		JointTrs hips{}, spine{};
		ReadSoaJointRot(soa, chain.hips, hips);
		const float pelvis = SignedTwistZRad(hips.rot, rest[chain.hips].rot);
		float chest[4]{ 0, 0, 0, 1 }, bind[4]{ 0, 0, 0, 1 };
		for (const int index : chain.spine) {
			if (static_cast<std::size_t>(index) >= rest.size()) return;
			JointTrs upper{};
			auto& joint = index == chain.spine[0] ? spine : upper;
			ReadSoaJointRot(soa, index, joint);
			Math::QuatMul(chest, joint.rot, chest);
			Math::QuatMul(bind, rest[index].rot, bind);
		}
		const float torso = SignedTwistZRad(chest, bind);
		const float twistCcw = .5f * (pelvis + torso);
		if (twistCcw * clip.turnDir <= 0.f) return;  // turnDir is clockwise

		// The matched plant already steers the root. Keep more of its
		// shared wind-up, preserving the lead of the chest over the hips.
		// Fade out near the signed angle seam on replacement animations.
		const float extent = std::max(std::abs(pelvis), std::abs(torso));
		const float weight = 1.f - Math::Smoothstep(.75f * Math::kPi, Math::kPi, extent);
		const float steeringShare = sprintPlant ? 0.40f : 2.0f / 3.0f;
		float yaw[4];
		Math::QuatYawZ(-twistCcw * steeringShare * weight, yaw);
		Math::QuatMul(yaw, hips.rot, hips.rot);
		Math::QuatMul(yaw, spine.rot, spine.rot);
		WriteSoaJoint(soa, chain.hips, hips, false);
		WriteSoaJoint(soa, chain.spine[0], spine, false);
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
		Math::QuatMul(com.rot, hips.rot, world);
		Math::QuatMul(yaw, world, rotated);
		Math::QuatMul(inv, rotated, hips.rot);
		WriteSoaJoint(soa, chain.hips, hips, false);
	}

	// Unpacks ozz SoaTransform output directly into AoS JointTrs (no matrix round-trip).
	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& soa,
		int                                         numJoints,
		std::vector<JointTrs>&                      outTrs) noexcept;
}
