#pragma once

// Engine-free stance choice and placement of the first-person body under the camera.

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// The relaxed set only travels forward. The strafe set covers every direction, but its
	// weapon-ready stance turns the shoulders about 23 degrees off the view at rest.
	[[nodiscard]] inline bool UseRelaxedFirstPersonStance(
		bool weaponDrawn, float moveX, float moveY, float speedMps, bool wasRelaxed) noexcept
	{
		constexpr float kSettledSpeedMps = 0.30f;
		constexpr float kMaxSideRatio = 0.5f;
		if (weaponDrawn) return false;
		if (std::hypot(moveX, moveY) < 0.10f) {
			return wasRelaxed || speedMps < kSettledSpeedMps;  // Finish a strafe stop first.
		}
		return moveY > 0.0f && std::abs(moveX) <= moveY * kMaxSideRatio;
	}

	// Keeps the neck at a fixed place behind and below the eye. Works in the view frame so a
	// turn carries the offset with it, and smooths so gait sway stays visible.
	class BodyPlacement
	{
	public:
		static constexpr float kNeckBehindEyeM = 0.20f;
		static constexpr float kNeckBelowEyeM = 0.19f;
		static constexpr float kMaxOffsetM = 0.60f;
		static constexpr float kSmoothingSec = 0.15f;
		// The feet should stay near the floor, so only an airborne body follows the camera far.
		static constexpr float kMaxGroundedLiftM = 0.10f;
		static constexpr float kMaxAirborneLiftM = 0.40f;
		static constexpr float kLiftSmoothingSec = 0.06f;

		struct Vec3
		{
			float x = 0.0f;
			float y = 0.0f;
			float z = 0.0f;
		};

		void Reset() noexcept { *this = {}; }

		// Positions are world offsets from the actor root. The neck excludes the current offset.
		void Update(const Vec3& eye, const Vec3& neck, float yawRad, bool airborne, float deltaTime) noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			const float dx = eye.x - neck.x;
			const float dy = eye.y - neck.y;
			float forward = dx * s + dy * c - kNeckBehindEyeM;
			float right = dx * c - dy * s;
			float lift = eye.z - neck.z - kNeckBelowEyeM;
			if (!std::isfinite(forward) || !std::isfinite(right) || !std::isfinite(lift)) return;
			if (const float length = std::hypot(forward, right); length > kMaxOffsetM) {
				forward *= kMaxOffsetM / length;
				right *= kMaxOffsetM / length;
			}
			const float maxLift = airborne ? kMaxAirborneLiftM : kMaxGroundedLiftM;
			lift = std::clamp(lift, -maxLift, maxLift);

			const auto blend = [&](float seconds) {
				return m_ready ? 1.0f - std::exp(-std::max(deltaTime, 0.0f) / seconds) : 1.0f;
			};
			const float planar = blend(kSmoothingSec);
			m_forward += (forward - m_forward) * planar;
			m_right += (right - m_right) * planar;
			m_lift += (lift - m_lift) * blend(kLiftSmoothingSec);
			m_ready = true;
		}

		// World offset. Heading is clockwise from +Y.
		[[nodiscard]] Vec3 Offset(float yawRad) const noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			return { m_forward * s + m_right * c, m_forward * c - m_right * s, m_lift };
		}

	private:
		float m_forward = 0.0f;
		float m_right = 0.0f;
		float m_lift = 0.0f;
		bool  m_ready = false;
	};
}
