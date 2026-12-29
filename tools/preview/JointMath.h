#pragma once

#include "Math/LocomotionMath.h"

#include <cmath>

namespace OSF::Locomotion::Offline
{
	[[nodiscard]] inline Math::PoseJoint Compose(const Math::PoseJoint& parent, const Math::PoseJoint& local) noexcept
	{
		Math::PoseJoint out;
		Math::QuatRotVec(parent.rot, local.pos, out.pos);
		for (int axis = 0; axis < 3; ++axis) out.pos[axis] += parent.pos[axis];
		Math::QuatMul(parent.rot, local.rot, out.rot);
		Math::QuatNormalize(out.rot);
		return out;
	}

	inline void Blend(Math::PoseJoint& joint, const Math::PoseJoint& to, float share) noexcept
	{
		for (int axis = 0; axis < 3; ++axis) joint.pos[axis] = std::lerp(joint.pos[axis], to.pos[axis], share);
		Math::QuatSlerp(joint.rot, to.rot, share, joint.rot);
	}

	// The local transform for which Compose(parent, local) gives child.
	[[nodiscard]] inline Math::PoseJoint Relative(const Math::PoseJoint& parent, const Math::PoseJoint& child) noexcept
	{
		const float back[4]{ -parent.rot[0], -parent.rot[1], -parent.rot[2], parent.rot[3] };
		const float offset[3]{ child.pos[0] - parent.pos[0], child.pos[1] - parent.pos[1], child.pos[2] - parent.pos[2] };
		Math::PoseJoint out;
		Math::QuatRotVec(back, offset, out.pos);
		Math::QuatMul(back, child.rot, out.rot);
		return out;
	}
}
