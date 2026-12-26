#pragma once

// Engine-free. Which way the first-person body faces.

#include "Animation/AirborneController.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalMath.h"

#include <cmath>

namespace OSF::Locomotion::Animation
{
	// The view stays where the player looks, and the body under it turns into its travel, as in third person. Only
	// backing away keeps it facing the view, because it would have to turn its back on what the player looks at.
	class TravelFacing
	{
	public:
		// Keys give 90 degrees for straight to the side and 135 for a backward diagonal. A stick can rest anywhere, so
		// it has to come some way back before the body turns around again.
		static constexpr float kBackAwayRad = 1.96f;
		static constexpr float kTurnAgainRad = 1.75f;

		// The input is relative to the view.
		void Update(float moveX, float moveY, AirbornePhase phase) noexcept
		{
			// There is nothing to turn against in the air.
			if (phase != AirbornePhase::kGrounded && phase != AirbornePhase::kLanding && phase != AirbornePhase::kSlide) return;
			if (phase == AirbornePhase::kSlide || !Movement::HasActiveMoveInput(Math::FastHypot(moveX, moveY))) {
				*this = {};
				return;
			}
			const float travelCw = std::atan2(moveX, moveY);
			m_backingAway = std::abs(travelCw) > (m_backingAway ? kTurnAgainRad : kBackAwayRad);
			m_offsetCw = m_backingAway ? 0.0f : travelCw;
		}

		// From the view, in radians clockwise. The body takes a moment to get there.
		[[nodiscard]] float OffsetCw() const noexcept { return m_offsetCw; }

	private:
		float m_offsetCw = 0.0f;
		bool  m_backingAway = false;
	};
}
