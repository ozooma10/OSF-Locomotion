#pragma once

#include "Math/LocomotionMath.h"

#include <cmath>
#include <utility>

namespace OSF::Locomotion::Animation
{
	// How much of the way (0 to 1) crouched hips rise to Starfield's height while it holds the upper body.
	class CrouchLift
	{
	public:
		// The next update takes its weight at once.
		void Reset() noexcept { *this = {}; }

		// Standing up has to fade the lift, or the hips drop to the clip's lower crouch before they rise.
		[[nodiscard]] float Update(bool wanted, float deltaTime) noexcept
		{
			const float target = wanted ? 1.0f : 0.0f;
			m_weight += (target - m_weight) * (std::exchange(m_fresh, false) ? 1.0f : Math::ExpAlpha(deltaTime, wanted ? 0.045f : 0.10f));
			if (std::abs(target - m_weight) < 1e-3f) m_weight = target;
			return m_weight;
		}

	private:
		float m_weight = 0.0f;
		bool  m_fresh = true;
	};
}
