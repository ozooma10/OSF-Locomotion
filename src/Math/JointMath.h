#pragma once

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Math
{
	[[nodiscard]] inline PoseJoint Compose(const PoseJoint& parent, const PoseJoint& local) noexcept
	{
		PoseJoint out;
		QuatRotVec(parent.rot, local.pos, out.pos);
		for (int axis = 0; axis < 3; ++axis) out.pos[axis] += parent.pos[axis];
		QuatMul(parent.rot, local.rot, out.rot);
		QuatNormalize(out.rot);
		return out;
	}

	// The local transform for which Compose(parent, local) gives child.
	[[nodiscard]] inline PoseJoint Relative(const PoseJoint& parent, const PoseJoint& child) noexcept
	{
		const float back[4]{ -parent.rot[0], -parent.rot[1], -parent.rot[2], parent.rot[3] };
		const float offset[3]{ child.pos[0] - parent.pos[0], child.pos[1] - parent.pos[1], child.pos[2] - parent.pos[2] };
		PoseJoint out;
		QuatRotVec(back, offset, out.pos);
		QuatMul(back, child.rot, out.rot);
		return out;
	}

	// Close enough to be one rotation that went through a matrix and back.
	[[nodiscard]] inline bool SameRotation(const float a[4], const float b[4]) noexcept
	{
		constexpr float kTiny = 1e-5f;
		const float     sign = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0.0f ? -1.0f : 1.0f;
		return std::equal(a, a + 4, b, [sign](float x, float y) { return std::abs(x - sign * y) < kTiny; });
	}
}
