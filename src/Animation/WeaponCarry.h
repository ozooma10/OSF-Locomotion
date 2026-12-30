#pragma once

// Holds a lowered weapon still while our clips move the rest of the body. Starfield has good poses for a pistol beside
// the hip and a heavy weapon in both hands, but moves the arms in time with its own legs. The average of that pose is
// the hold. The arms then only move with the chest, in step with our feet, and WeaponWeight lets them trail it.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Animation
{
	class WeaponCarry
	{
	public:
		// Each arm lists its chain from the wrist up to the clavicle, then the twists that spread its roll over the sleeve.
		static constexpr std::array<std::string_view, 18> kBoneNames{
			"r_wrist", "r_forearm", "r_biceps", "r_clavicle",
			"r_wrist_twist", "r_wrist_twist1", "r_wrist_twist2", "r_biceps_twist", "r_biceps_twist1",
			"l_wrist", "l_forearm", "l_biceps", "l_clavicle",
			"l_wrist_twist", "l_wrist_twist1", "l_wrist_twist2", "l_biceps_twist", "l_biceps_twist1",
		};
		static constexpr std::size_t kBones = kBoneNames.size();
		static constexpr std::size_t kArmBones = kBones / 2;
		static constexpr std::size_t kChainBones = 4;
		using Joints = std::array<std::size_t, kBones>;
		using Rotations = std::array<std::array<float, 4>, kBones>;

		// The next hold starts from the arms Starfield shows then.
		void Reset() noexcept { m_heldSec = -1.0f; }

		// Follows both arms, and holds the right one or both.
		void Apply(std::vector<Math::PoseJoint>& pose, const Joints& joints, const Rotations& starfield, bool bothArms, float dt) noexcept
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
			for (std::size_t i = 0; i < (bothArms ? kBones : kArmBones); ++i) {
				if (joints[i] < pose.size()) std::ranges::copy(m_hold[i], pose[joints[i]].rot);
			}
		}

	private:
		static constexpr float kAverageSec = 1.0f;  // Leaves about a tenth of Starfield's swing.

		Rotations m_hold{};
		float     m_heldSec = -1.0f;
	};
}
