#pragma once

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	// Classifies whether a weapon-drawn actor is currently in Starfield's lowered / "down" posture
	// (Relaxed: iSyncRelaxedReadyAlert == 0, or GunDown: iIsGunDown > 0 / iSyncGunDown > 0) while
	// not actively aiming down sights (iIsSighted == 0). In this posture vanilla Starfield keeps
	// the upper body square with capsule heading until |cam - heading| crosses ~25 deg and native
	// Turn-In-Place rotates the capsule; CombatStationaryTurnGate uses this flag to suppress twist
	// only while the capsule stays stationary and open immediately once the capsule turns.
	struct WeaponLoweredInput
	{
		std::uint8_t weaponState = 0u;
		bool         isSighted = false;
		bool         isGunDown = false;
		bool         hasRelaxedReadyAlert = false;
		std::int32_t relaxedReadyAlert = 1;  // 0=Relaxed (down), 1=Ready (up), 2=Alert (up)
	};

	[[nodiscard]] inline bool IsWeaponLoweredPosture(const WeaponLoweredInput& in) noexcept
	{
		if (in.weaponState == 0u || in.isSighted) {
			return false;
		}
		if (in.isGunDown) {
			return true;
		}
		return in.hasRelaxedReadyAlert && (in.relaxedReadyAlert == 0);
	}

	// The gun pose Starfield plays (iSyncRelaxReadySneak). iSyncRelaxedReadyAlert reads 0 whatever Starfield does, because
	// the getter finds the graph's own slot and not the value Starfield binds to that name.
	[[nodiscard]] constexpr bool IsGunPoseRaised(std::int32_t relaxReadySneak) noexcept
	{
		return relaxReadySneak == 1 || relaxReadySneak == 3;  // Ready, Alert. 0 is Relaxed, 2 is Sneak.
	}

	// Suppress stationary turns during free orbit. With a lowered weapon, wait
	// for the capsule to turn. Starfield can hold heading until the camera is
	// about 25 degrees off axis, then wind up in the opposite direction.
	// A raised weapon or holstered strafe uses the normal turn rules.
	class CombatStationaryTurnGate
	{
	public:
		static constexpr float kMinCapsuleTurnRateRadS = 0.12f;  // ~7 deg/s (framerate-independent)
		static constexpr float kTeleportDeltaRad = 1.05f;        // ~60 deg/frame teleport guard
		static constexpr float kTurnSustainSec = 0.45f;          // bridges brief pauses between native turn cycles

		void Reset() noexcept
		{
			*this = {};
		}

		void SyncHeading(float capsuleHeadingRad) noexcept
		{
			m_prevHeading = Math::Wrap2Pi(capsuleHeadingRad);
			m_hasPrevHeading = true;
			m_sustainSec = 0.0f;
		}

		[[nodiscard]] bool UpdateSuppressTwist(
			float capsuleHeadingRad,
			float deltaTime,
			bool  isFreeOrbiting,
			bool  isWeaponLowered,
			bool  isStationaryGrounded,
			bool  isActiveStandTurn) noexcept
		{
			const float curH = Math::Wrap2Pi(capsuleHeadingRad);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			float capYawRateAbs = 0.0f;
			if (!m_hasPrevHeading) {
				m_prevHeading = curH;
				m_hasPrevHeading = true;
			} else {
				const float dH = Math::WrapPi(curH - m_prevHeading);
				m_prevHeading = curH;
				if (std::abs(dH) > kTeleportDeltaRad) {
					m_sustainSec = 0.0f;
				} else if (dt > 1e-4f) {
					capYawRateAbs = std::abs(dH) / dt;
				}
			}

			if (isFreeOrbiting) {
				m_sustainSec = 0.0f;
				return true;
			}
			if (!isWeaponLowered || !isStationaryGrounded) {
				m_sustainSec = 0.0f;
				return false;
			}

			if (capYawRateAbs >= kMinCapsuleTurnRateRadS) {
				m_sustainSec = kTurnSustainSec;
			} else if (isActiveStandTurn) {
				// Keep a short sustain tail across Stand_Turn settle so multi-step spins chain
				// cleanly when Starfield pauses briefly between native turn-in-place cycles.
				m_sustainSec = std::max(m_sustainSec, 0.15f);
			} else {
				m_sustainSec = std::max(0.0f, m_sustainSec - dt);
			}
			return !isActiveStandTurn && (m_sustainSec <= 0.0f);
		}

		[[nodiscard]] bool IsTurnSustained() const noexcept { return m_sustainSec > 0.0f; }

	private:
		float m_prevHeading = 0.0f;
		bool  m_hasPrevHeading = false;
		float m_sustainSec = 0.0f;
	};
}
