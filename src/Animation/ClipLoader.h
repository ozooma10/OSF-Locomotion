#pragma once

// Engine-free GLB -> ozz skeleton + runtime animation loader for OSF Locomotion.

#include "ozz/animation/runtime/animation.h"
#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/animation/runtime/skeleton.h"
#include "ozz/base/maths/soa_transform.h"
#include "ozz/base/memory/unique_ptr.h"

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

	// Unpacks ozz SoaTransform output directly into AoS JointTrs (no matrix round-trip).
	void UnpackSoaToTrs(
		const std::vector<ozz::math::SoaTransform>& a_soa,
		int                                         a_numJoints,
		std::vector<JointTrs>&                      a_outTrs) noexcept;
}
