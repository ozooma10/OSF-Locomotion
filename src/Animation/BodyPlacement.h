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

	// Keeps the neck at a fixed place behind and below the eye. The eye is followed at once. The
	// neck is smoothed in the view frame, so gait sway stays visible and a turn carries it along.
	class BodyPlacement
	{
	public:
		static constexpr float kNeckBehindEyeM = 0.20f;
		static constexpr float kNeckBelowEyeM = 0.19f;
		static constexpr float kMaxOffsetM = 0.95f;  // A sprint start leaves the camera 0.5 m behind the root.
		static constexpr float kNeckSmoothingSec = 0.06f;
		static constexpr float kNeckHeightSmoothingSec = 0.03f;
		// Start clips dip the neck by up to 0.45 m. The feet should stay near the floor, so on the
		// ground the spine takes most of the lift. The chest hides the stretched waist.
		static constexpr float kMaxGroundedBodyLiftM = 0.10f;
		static constexpr float kMaxAirborneBodyLiftM = 0.40f;
		static constexpr float kMaxSpineLiftM = 0.35f;
		static constexpr float kBodyLiftSmoothingSec = 0.06f;
		// Crouched travel leans the torso about 60 degrees, which puts the chest behind the neck and
		// out of view. Standing travel stays under this limit.
		static constexpr float kMaxLeanRad = 0.35f;
		static constexpr float kMaxStraightenRad = 0.90f;
		static constexpr float kLeanSmoothingSec = 0.05f;

		struct Vec3
		{
			float x = 0.0f;
			float y = 0.0f;
			float z = 0.0f;
		};

		// World axes.
		struct Offset
		{
			Vec3  body{};
			float spineLift = 0.0f;
		};

		void Reset() noexcept { *this = {}; }

		// Positions are world offsets from the actor root. The neck excludes the applied offset.
		void ObserveNeck(const Vec3& neck, float yawRad, float deltaTime) noexcept
		{
			if (!std::isfinite(neck.x) || !std::isfinite(neck.y) || !std::isfinite(neck.z)) return;
			const auto  view = ToView(neck, yawRad);
			const float planar = m_ready ? Blend(deltaTime, kNeckSmoothingSec) : 1.0f;
			m_neck.x += (view.x - m_neck.x) * planar;
			m_neck.y += (view.y - m_neck.y) * planar;
			m_neck.z += (view.z - m_neck.z) * (m_ready ? Blend(deltaTime, kNeckHeightSmoothingSec) : 1.0f);
			m_ready = true;
		}

		// spineToNeck is as composed, so it already includes the straightening applied to that compose.
		void ObserveLean(const Vec3& spineToNeck, float appliedRad, float yawRad, float deltaTime) noexcept
		{
			const auto  view = ToView(spineToNeck, yawRad);
			const float lean = std::atan2(view.y, view.z) + appliedRad;
			if (std::isfinite(lean)) m_lean += (lean - m_lean) * Blend(deltaTime, kLeanSmoothingSec);
		}

		[[nodiscard]] float StraightenRad() const noexcept
		{
			return std::clamp(m_lean - kMaxLeanRad, 0.0f, kMaxStraightenRad);
		}

		// Turns a world vector backwards about the view's right axis.
		[[nodiscard]] static Vec3 PitchBack(const Vec3& world, float yawRad, float angleRad) noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			const auto  view = ToView(world, yawRad);
			const float forward = view.y * std::cos(angleRad) - view.z * std::sin(angleRad);
			const float up = view.y * std::sin(angleRad) + view.z * std::cos(angleRad);
			return { forward * s + view.x * c, forward * c - view.x * s, up };
		}

		[[nodiscard]] Offset Place(const Vec3& eye, float yawRad, bool airborne, float deltaTime) noexcept
		{
			if (!m_ready || !std::isfinite(eye.x) || !std::isfinite(eye.y) || !std::isfinite(eye.z)) return {};
			const auto view = ToView(eye, yawRad);
			float right = view.x - m_neck.x;
			float forward = view.y - m_neck.y - kNeckBehindEyeM;
			if (const float length = std::hypot(forward, right); length > kMaxOffsetM) {
				forward *= kMaxOffsetM / length;
				right *= kMaxOffsetM / length;
			}

			const float lift = view.z - m_neck.z - kNeckBelowEyeM;
			const float maxBodyLift = airborne ? kMaxAirborneBodyLiftM : kMaxGroundedBodyLiftM;
			m_bodyLift += (std::clamp(lift, -maxBodyLift, maxBodyLift) - m_bodyLift) * Blend(deltaTime, kBodyLiftSmoothingSec);

			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			return { .body = { forward * s + right * c, forward * c - right * s, m_bodyLift },
				.spineLift = std::clamp(lift - m_bodyLift, -kMaxSpineLiftM, kMaxSpineLiftM) };
		}

		// Right, forward, up. Heading is clockwise from +Y.
		[[nodiscard]] static Vec3 ToView(const Vec3& world, float yawRad) noexcept
		{
			const float s = std::sin(yawRad);
			const float c = std::cos(yawRad);
			return { world.x * c - world.y * s, world.x * s + world.y * c, world.z };
		}

	private:
		[[nodiscard]] static float Blend(float deltaTime, float seconds) noexcept
		{
			return 1.0f - std::exp(-std::max(deltaTime, 0.0f) / seconds);
		}

		Vec3  m_neck{};  // View frame.
		float m_bodyLift = 0.0f;
		float m_lean = 0.0f;
		bool  m_ready = false;
	};
}
