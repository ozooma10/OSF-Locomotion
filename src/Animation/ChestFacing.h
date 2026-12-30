#pragma once

// Turns the upper body that Starfield animates. It faces the way the capsule does, but a body that faces its travel can
// be half a turn behind the capsule when it reverses. The chest has to come along, or the waist is wrung. With a raised
// weapon the chest stays on the view.

#include "Animation/LocomotionGate.h"
#include "Math/JointMath.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <vector>

namespace OSF::Locomotion::Animation
{
	class ChestFacing
	{
	public:
		void Reset() noexcept { *this = {}; }

		// Call every frame, whoever has the arms. `bodyCw` is how far our body is turned from the capsule. Between modes the
		// chest eases over from where it faced in the world.
		void Update(BankMode mode, float headingRad, float bodyCw, float deltaTime) noexcept
		{
			const float target = mode == BankMode::kNone || IsStrafeBankMode(mode) ? 0.0f : bodyCw;
			if (!m_started) m_worldCw = headingRad;  // Until now the chest was Starfield's.
			if (mode != m_mode) {
				m_rest = Math::WrapPi(m_worldCw - headingRad - target);
				m_restRate = 0.0f;
			}
			Math::ApproachCriticallyDamped(m_rest, m_restRate, 0.0f, kHalfLifeSec, deltaTime);
			m_turnCw = Math::WrapPi(target + m_rest);
			m_worldCw = headingRad + m_turnCw;
			m_mode = mode;
			m_started = true;
		}

		// Call on Starfield's pose before the chest is taken from it. `shown` has our hips.
		void Turn(std::vector<Math::PoseJoint>& starfield, const std::vector<Math::PoseJoint>& shown, int com, int hips) noexcept
		{
			const auto size = std::min(starfield.size(), shown.size());
			if (com < 0 || hips < 0 || static_cast<std::size_t>(com) >= size || static_cast<std::size_t>(hips) >= size) return;
			// Until Starfield writes a new pose, the rig holds the one we made, which is turned already.
			const float done = Math::SameRotation(starfield[hips].rot, m_shownHips) ? m_shownCw : 0.0f;
			float       yaw[4];
			Math::QuatYawZ(done - m_turnCw, yaw);
			auto& rot = starfield[com].rot;
			Math::QuatMul(yaw, rot, rot);
			std::ranges::copy(shown[hips].rot, m_shownHips);
			m_shownCw = m_turnCw;
		}

	private:
		static constexpr float kHalfLifeSec = 0.05f;

		BankMode m_mode = BankMode::kNone;
		bool     m_started = false;
		float    m_turnCw = 0.0f;
		float    m_worldCw = 0.0f;
		float    m_rest = 0.0f;  // What is left of the last mode.
		float    m_restRate = 0.0f;
		float    m_shownHips[4]{};
		float    m_shownCw = 0.0f;
	};
}
