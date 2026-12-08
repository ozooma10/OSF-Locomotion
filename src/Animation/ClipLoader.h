#pragma once

// Engine-free GLB -> ozz skeleton + runtime animation loader for OSF Locomotion.

#include "ozz/animation/runtime/animation.h"
#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/animation/runtime/skeleton.h"
#include "ozz/base/maths/simd_math.h"
#include "ozz/base/maths/soa_transform.h"
#include "ozz/base/memory/unique_ptr.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct JointTrs
	{
		float pos[3]{ 0.0f, 0.0f, 0.0f };
		float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // x, y, z, w
	};

	struct ClipLibrary
	{
		ozz::unique_ptr<ozz::animation::Skeleton>                skeleton;
		std::vector<ozz::unique_ptr<ozz::animation::Animation>>  animations;
		std::vector<JointTrs>                                    restPose;

		[[nodiscard]] bool Valid() const noexcept { return skeleton != nullptr && !animations.empty(); }
		[[nodiscard]] int  NumJoints() const noexcept { return skeleton ? skeleton->num_joints() : 0; }
	};

	// Loads a shared ozz skeleton from the first GLB and compiles every clip against it.
	bool LoadClipLibrary(
		const std::filesystem::path&     a_rootDir,
		const std::vector<std::string>&  a_glbRelPaths,
		ClipLibrary&                     a_out,
		std::string&                     a_outError);

	// Unpacks ozz SoaTransform output directly into any AoS joint type with pos[3] and rot[4].
	template <typename JointT>
	inline void UnpackSoaToAoS(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointT>&                        a_outJoints) noexcept
	{
		a_outJoints.resize(static_cast<std::size_t>(a_numJoints));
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
				auto& dst = a_outJoints[static_cast<std::size_t>(k)];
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

	// Unpacks ozz SoaTransform output directly into AoS JointTrs (no matrix round-trip).
	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept;
}
