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
		bool guarding = false;
		bool light = false;
		bool committed = false;
		std::optional<float> target;
		float previousTurn = 0.f;
		float spinError = 0.f;
		float windupSec = 0.f;
		bool pivot = false;

		[[nodiscard]] float Turn(float heading, float dt) const noexcept
		{
			if (!active || !target || !(dt > 0.f && dt <= .1f) || !std::isfinite(heading)) return 0.f;
			float error = Math::WrapPi(*target - heading);
			// A pivot already supplies an eased absolute target for this
			// interval. Applying the usual steering spring would lag the feet.
			if (pivot) return std::clamp(error, -5.f * Math::kPi * dt, 5.f * Math::kPi * dt);
			if (windupSec > 0.f) {
				// The movement consumer can read a more recent heading.
				const float remaining = spinError + Math::WrapPi(error - spinError);
				const float limit = 6.f * Math::kPi * dt;
				return std::clamp(remaining * std::min(1.f, dt / windupSec), -limit, limit);
			}
			// Exact reversals must choose the same side on either side of north.
			if (std::abs(error) >= Math::kPi - .0001f) error = Math::kPi;
			if (guarding || committed) return std::clamp(error, -6.f * Math::kPi * dt, 6.f * Math::kPi * dt);

			// Only ease the body. The mover gets the new travel axis immediately.
			// Both movement consumers read the same last observed turn.
			// Even B's short wind-up must allow a half turn from a backpedal.
			const float topRate = (light ? 6.f : 4.f) * Math::kPi;
			const float accel = topRate * (light ? 30.f : 20.f);
			const float previous = std::max(0.f, previousTurn * std::copysign(1.f, error));
			const float brake = std::max(accel * dt, std::sqrt(2.f * accel * std::abs(error)));
			const float limit = std::min({ topRate * dt, previous + accel * dt * dt, brake * dt });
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
			bool atContact = false;
			bool committed = false;
			bool sprintAttack = false;
			bool entering = false;
			float spinSign = 0.f;
			float windupSec = 0.f;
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
			// Each cut follows the camera until its first displayed hit pose.
			// A held marker, key release or orbit cannot drag contact around.
			if (in.entering || !in.light || in.guarding || in.committed) m_contactYaw.reset();
			if (in.entering || !in.light || in.guarding || in.committed || in.atContact || !in.spinSign) m_spinError.reset();
			if (in.committed) {
				// Sprint can consume the movement input a tick before its lead.
				if (in.entering || !m_lock) m_lock = in.moving || in.sprintAttack ? m_travelYaw : in.camera;
				return { .active = true, .committed = true, .target = m_lock };
			}
			m_lock.reset();
			if (in.guarding) return { .active = true, .guarding = true, .target = in.camera };
			if (in.light) {
				if (in.atContact && !m_contactYaw) m_contactYaw = in.camera;
				m_previousHeading = in.heading;
				if (!m_contactYaw && in.spinSign && in.windupSec > 0.f) {
					// A long turn into an authored revolution would add nearly
					// another half-turn. Wind the root the other way over the
					// remaining windup, following camera changes across north.
					float error = Math::WrapPi(in.camera - in.heading);
					if (m_spinError) error = *m_spinError + Math::WrapPi(error - *m_spinError);
					else if (error * in.spinSign > .6f * Math::kPi) error -= in.spinSign * 2.f * Math::kPi;
					m_spinError = error;
					return { .active = true, .light = true, .target = in.camera, .previousTurn = turn,
						.spinError = error, .windupSec = in.windupSec };
				}
				return { .active = true, .light = true, .target = m_contactYaw.value_or(in.camera), .previousTurn = turn };
			}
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
		std::optional<float> m_contactYaw;
		std::optional<float> m_spinError;
	};
}
