#pragma once

// Holds a lowered pistol low beside the hip while our clips move the rest of the body. Starfield has a good pose for
// it, but swings the arm in time with its own faster legs. The average of that pose is the hold. The arm then only
// moves with the chest, in step with our feet.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace OSF::Locomotion::Animation
{
	class PistolCarry
	{
	public:
		static constexpr std::size_t kBones = 4;  // Right wrist up to the clavicle.
		using Joints = std::array<std::size_t, kBones>;
		using Rotations = std::array<std::array<float, 4>, kBones>;

		// The next hold starts from the arm Starfield shows then.
		void Reset() noexcept { m_heldSec = -1.0f; }

		void Apply(std::vector<Math::PoseJoint>& pose, const Joints& joints, const Rotations& starfield, float dt) noexcept
		{
			if (m_heldSec < 0.0f) {
				m_hold = starfield;
				m_heldSec = 0.0f;
			} else if (dt > 0.0f) {
				m_heldSec += dt;
				// A plain average at first, so that the hold settles within the first strides.
				const float share = std::max(dt / (m_heldSec + dt), 1.0f - std::exp(-dt / kAverageSec));
				for (std::size_t i = 0; i < kBones; ++i) {
					Math::QuatSlerp(m_hold[i].data(), starfield[i].data(), share, m_hold[i].data());
				}
			}
			for (std::size_t i = 0; i < kBones; ++i) {
				if (joints[i] < pose.size()) std::ranges::copy(m_hold[i], pose[joints[i]].rot);
			}
		}

	private:
		static constexpr float kAverageSec = 1.0f;  // Leaves about a tenth of Starfield's swing.

		Rotations m_hold{};
		float     m_heldSec = -1.0f;
	};
}
