#pragma once

// Engine-free placement of the first-person body under the camera.

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// Keeps the neck a fixed distance behind the eye. Works in the view frame so a turn
	// carries the offset with it, and smooths so gait sway stays visible.
	class BodyPlacement
	{
	public:
		static constexpr float kNeckBehindEyeM = 0.20f;
		static constexpr float kMaxOffsetM = 0.60f;
		static constexpr float kSmoothingSec = 0.15f;

		struct Vec2
		{
			float x = 0.0f;
			float y = 0.0f;
		};

		void Reset() noexcept { *this = {}; }

		// Positions are world XY relative to the actor root. The neck excludes the current offset.
		void Update(Vec2 eye, Vec2 neck, float yawRad, float deltaTime) noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			const float dx = eye.x - neck.x;
			const float dy = eye.y - neck.y;
			float forward = dx * s + dy * c - kNeckBehindEyeM;
			float right = dx * c - dy * s;
			if (!std::isfinite(forward) || !std::isfinite(right)) return;
			if (const float length = std::hypot(forward, right); length > kMaxOffsetM) {
				forward *= kMaxOffsetM / length;
				right *= kMaxOffsetM / length;
			}
			const float blend = m_ready ? 1.0f - std::exp(-std::max(deltaTime, 0.0f) / kSmoothingSec) : 1.0f;
			m_forward += (forward - m_forward) * blend;
			m_right += (right - m_right) * blend;
			m_ready = true;
		}

		// World XY offset. Heading is clockwise from +Y.
		[[nodiscard]] Vec2 Offset(float yawRad) const noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			return { m_forward * s + m_right * c, m_forward * c - m_right * s };
		}

	private:
		float m_forward = 0.0f;
		float m_right = 0.0f;
		bool  m_ready = false;
	};
}
