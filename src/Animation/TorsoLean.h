#pragma once

// Lets Starfield's upper body react to our hips. With a gun out, our legs start, stop and turn round under a chest that
// keeps Starfield's exact direction, which looks stiff. Here the torso leans along for a moment. The head stays level,
// and the hands keep the gun pointing where it did.

#include "Animation/ArmClearance.h"
#include "Animation/LeanAndLook.h"
#include "Animation/LowerBodyMask.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <vector>

namespace OSF::Locomotion::Animation
{
	class TorsoLean
	{
	public:
		// How much of our hips' tilt the chest takes over.
		static constexpr float kShare = 0.4f;
		static constexpr float kAimedShare = 0.15f;

		struct Joints
		{
			UpperBodyChainIndices    body{};
			ArmClearanceChainIndices arms{};
			int                      waist = -1;  // C_Waist, if there is one.
		};

		// `hipsRest` is the actor-space rotation of C_Hips in the rest pose.
		void Bind(const Joints& joints, const float hipsRest[4]) noexcept;

		// The next lean starts upright.
		void Reset() noexcept { m_state = {}; }

		// `pose` has our hips and legs under the upper body of `starfield`, as ApplyUpperBodyPreservation leaves it.
		// `share` of the hips' tilt goes to the chest. Without time passing the torso leans as it did last.
		void Apply(std::vector<Math::PoseJoint>& pose, const std::vector<Math::PoseJoint>& starfield, float share, float deltaTime) noexcept;

		// The upper body differs from Starfield's.
		[[nodiscard]] bool Active() const noexcept;

	private:
		// Towards the actor's right and front, rad.
		struct Tilt
		{
			float right = 0.0f;
			float front = 0.0f;
		};
		struct State
		{
			Tilt hips{};  // Of our hips against Starfield's, without what lasts.
			Tilt hipsRate{};
			Tilt chest{};
			Tilt chestRate{};
			Tilt steady{};
			bool started = false;
		};

		[[nodiscard]] bool CanLean(std::size_t jointCount) const noexcept;
		[[nodiscard]] RigMath::Vec3 HipsUp(const std::vector<Math::PoseJoint>& pose) const noexcept;
		void Advance(const Tilt& hips, float share, float deltaTime) noexcept;

		Joints        m_joints{};
		RigMath::Vec3 m_up{ 0.0f, 0.0f, 1.0f };  // The actor's up in the hips' own axes, standing straight.
		State         m_state{};
	};
}
