#pragma once

// Fixed shoulder, chest and head offsets chosen in the settings.

#include "Animation/ArmClearance.h"
#include "Animation/LeanAndLook.h"
#include "Config/LocomotionOptions.h"
#include "Matching/Inertializer.h"

#include <array>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Turns the shoulders, chest and head by the same angle in every clip. The upper arms keep their direction,
	// so raised shoulders lift the arms without spreading them. Tilting the chest leaves the gaze level.
	class BodyPositionController
	{
	public:
		void Bind(const std::vector<Matching::InertialPoseJoint>& restPose,
			const UpperBodyChainIndices& torso, const ArmClearanceChainIndices& arms) noexcept;

		void Reset() noexcept;

		// The pose blended out over an entry already shows whatever offset it had. Fade the new one in on the
		// same curve, so the two add up to a steady posture.
		void BeginEntry(float blendSec) noexcept;

		void UpdateAndApply(std::vector<Matching::InertialPoseJoint>& ioPose,
			const Config::BodyPosition& target, float deltaTime, bool yieldHeadNeck, float strength = 1.f) noexcept;

	private:
		UpperBodyChainIndices    m_torso{};
		ArmClearanceChainIndices m_arms{};
		std::array<float, 4>     m_invChestBind{ 0.f, 0.f, 0.f, 1.f };
		std::array<float, 4>     m_invHeadBind{ 0.f, 0.f, 0.f, 1.f };
		bool                     m_bound = false;

		Config::BodyPosition m_current{};
		bool                 m_initialized = false;
		float                m_entryElapsed = 0.f;
		float                m_entryDuration = 0.f;
	};
}
