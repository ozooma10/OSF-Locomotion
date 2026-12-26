#include "StarfieldWeapon.h"

#include "Animation/LocomotionGate.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Offline
{
	namespace
	{
		using Kind = StarfieldClip::Kind;

		constexpr std::uint8_t kSheathing = 5;
		constexpr double kStaysRaisedSec = 0.9;  // After the weapon came out or was last needed.

		// The human movement types in Starfield.esm.
		constexpr float kWalk = 1.09f, kSprint = 7.7f;
		constexpr float kAim = 2.5f, kBlock = 1.09f;
		constexpr float kSneakWalk = 0.72f, kSneakRun = 1.74f, kSneakAim = 0.81f;
	}

	void StarfieldWeapon::Update(const Input& in)
	{
		const auto carried = in.crouching ? WeaponStance::kSneak : m_lowered ? WeaponStance::kRelaxed : WeaponStance::kReady;
		if (in.out && m_state != Animation::kWeaponDrawn) {
			m_state = Animation::kWeaponDrawn;
			m_lowered = false;
			m_lowerAtSec = in.nowSec + kStaysRaisedSec;
			(void)m_pose.Play(Kind::kEquip, in.crouching ? WeaponStance::kSneak : WeaponStance::kReady);
		} else if (!in.out && m_state == Animation::kWeaponDrawn) {
			m_state = kSheathing;
			m_awayAtSec = in.nowSec + m_pose.Play(Kind::kUnequip, carried);
		} else if (m_state == kSheathing && in.nowSec >= m_awayAtSec) {
			m_state = 0;
		}

		m_aimed = in.aimed && m_state == Animation::kWeaponDrawn;
		if (m_state == Animation::kWeaponDrawn) {
			if (m_aimed || in.raised) m_lowerAtSec = in.nowSec + kStaysRaisedSec;
			const bool lowered = in.nowSec >= m_lowerAtSec;
			if (lowered != m_lowered && !in.moving && !in.crouching && !m_aimed) {
				(void)m_pose.Play(lowered ? Kind::kLower : Kind::kRaise, lowered ? WeaponStance::kRelaxed : WeaponStance::kReady);
			}
			m_lowered = lowered;
		}
		// Raising and lowering are for a player who stands. Any other stance blends in at once.
		if (in.moving || in.crouching || m_aimed || !m_lowered) m_pose.Cut(Kind::kLower);
		if (in.moving || in.crouching || m_aimed || m_lowered) m_pose.Cut(Kind::kRaise);

		using enum WeaponStance;
		m_pose.Update({
			.dt = in.dt,
			.stance = m_aimed ? (in.crouching ? kSneakSighted : kSighted) : in.crouching ? kSneak : m_lowered ? kRelaxed : kReady,
			.speedMps = m_speedMps,
			.directionCw = m_directionCw,
			.sprinting = m_sprinting,
			.airborne = in.airborne,
		});
	}

	float StarfieldWeapon::SpeedMps(float moveX, float moveY, bool walk, bool sprint, bool crouch) const noexcept
	{
		const float mag = std::hypot(moveX, moveY);
		if (mag <= 0.08f) return 0.0f;
		const float full = std::min(mag, 1.0f);
		if (crouch) return full * (m_aimed ? kSneakAim : walk ? kSneakWalk : kSneakRun);
		if (m_aimed) return full * (m_grip == WeaponGrip::kMelee || m_grip == WeaponGrip::kFists ? kBlock : kAim);
		if (walk) return full * kWalk;
		if (sprint && MaySprint(moveX, moveY)) return full * kSprint;
		const auto run = m_lowered ? ArmedRun{} : m_raisedRun;
		return full * std::hypot(moveX * run.side, moveY * (moveY < 0.0f ? run.back : run.ahead)) / mag;
	}
}
