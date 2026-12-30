#pragma once

#include "Math/Vec2.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace OSF::Locomotion::Movement
{
	// A frame of independent facing. No target holds the current heading
	// while the camera orbits. Only a committed attack fixes the root axis.
	struct MeleeFacing
	{
		bool active = false;
		bool aim = false;
		bool committed = false;
		std::optional<float> target;
		float previousTurn = 0.f;

		[[nodiscard]] float Turn(float heading, float dt) const noexcept
		{
			if (!active || !target || !(dt > 0.f && dt <= .1f) || !std::isfinite(heading)) return 0.f;
			float error = Math::WrapPi(*target - heading);
			// Exact reversals must choose the same side on either side of north.
			if (std::abs(error) >= Math::kPi - .0001f) error = Math::kPi;
			if (aim || committed) return std::clamp(error, -6.f * Math::kPi * dt, 6.f * Math::kPi * dt);

			// Only ease the body. The mover gets the new travel axis immediately.
			// Both movement consumers read the same last observed turn.
			constexpr float kTopRate = 4.f * Math::kPi;
			constexpr float kAccel = kTopRate / .05f;
			const float previous = std::max(0.f, previousTurn * std::copysign(1.f, error));
			const float brake = std::max(kAccel * dt, std::sqrt(2.f * kAccel * std::abs(error)));
			const float limit = std::min({ kTopRate * dt, previous + kAccel * dt * dt, brake * dt });
			return std::clamp(error, -limit, limit);
		}
	};

	// Track input intent separately from the turning skeleton. The input
	// still lives in camera space. Never restart the launch at each 45°
	// crossing or rotate a planted stop when the user pans the camera.
	class MeleeSteering
	{
	public:
		struct Input
		{
			unsigned weapon = 0;
			Math::Vec2 stick{};
			float camera = 0.f;
			float heading = 0.f;
			bool moving = false;
			bool guarding = false;
			bool light = false;
			bool committed = false;
			bool sprintAttack = false;
			bool entering = false;
		};

		[[nodiscard]] MeleeFacing Update(const Input& in) noexcept
		{
			if (!in.weapon || !std::isfinite(in.camera) || !std::isfinite(in.heading) ||
				!std::isfinite(in.stick.x) || !std::isfinite(in.stick.y)) {
				*this = {};
				return {};
			}
			if (in.weapon != m_weapon) {
				*this = {};
				m_weapon = in.weapon;
				m_travelYaw = in.heading;
			}
			if (in.moving) m_travelYaw = Math::Wrap2Pi(in.camera + in.stick.Heading());
			const float turn = m_previousHeading ? Math::WrapPi(in.heading - *m_previousHeading) : 0.f;
			m_previousHeading.reset();
			if (in.committed) {
				// Sprint can consume the movement input a tick before its lead.
				if (in.entering || !m_lock) m_lock = in.moving || in.sprintAttack ? m_travelYaw : in.camera;
				return { .active = true, .committed = true, .target = m_lock };
			}
			m_lock.reset();
			// Releasing movement during a light must not pull the remainder
			// of the swing back toward the camera. A new standing cut can aim.
			if (in.entering || !in.light) m_aimLight = in.light && !in.moving;
			if (in.moving) m_aimLight = false;
			if (in.guarding || m_aimLight) return { .active = true, .aim = true, .target = in.camera };
			if (in.moving) {
				m_previousHeading = in.heading;
				return { .active = true, .target = m_travelYaw, .previousTurn = turn };
			}
			return { .active = true };
		}

		[[nodiscard]] float TravelYaw() const noexcept { return m_travelYaw; }

		// A sharp change under a launch cannot rotate its baked velocity
		// instantly. Let the combat mover brake and steer until the next
		// transition, without restarting the footwork as the body turns.
		[[nodiscard]] bool RedirectsLaunch(bool entering, bool moving) noexcept
		{
			if (entering) m_launchYaw = m_travelYaw;
			if (m_launchYaw && std::abs(Math::WrapPi(m_travelYaw - *m_launchYaw)) > .26f * Math::kPi) {
				m_launchYaw.reset();
			}
			return moving && !m_launchYaw;
		}

	private:
		unsigned m_weapon = 0;
		float m_travelYaw = 0.f;
		std::optional<float> m_lock;
		std::optional<float> m_launchYaw;
		std::optional<float> m_previousHeading;
		bool m_aimLight = false;
	};
}
