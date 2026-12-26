#pragma once

// Starfield's side of a weapon: when it is out, lowered or aimed, how fast the player may travel with it, and the arms.

#include "StarfieldPose.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Offline
{
	// How fast the player runs with a raised weapon. The defaults are Starfield's.
	struct ArmedRun
	{
		float ahead = 5.0f, side = 5.0f, back = 4.4f;
	};

	class StarfieldWeapon
	{
	public:
		struct Input
		{
			double nowSec = 0.0;
			float  dt = 0.0f;
			bool   out = false;
			bool   raised = false;
			bool   aimed = false;
			bool   moving = false;
			bool   crouching = false;
			bool   airborne = false;
		};

		StarfieldWeapon(const StarfieldClips& clips, std::vector<std::uint16_t> bodyJoints, const ArmedRun& raisedRun)
			: m_grip(clips.Grip())
			, m_raisedRun(raisedRun)
			, m_pose(clips, std::move(bodyJoints))
		{}

		// Poses the arms for the travel that the last frame ended with.
		void Update(const Input& in);
		void SetTravel(float speedMps, float directionCw, bool sprinting) noexcept
		{
			m_speedMps = speedMps;
			m_directionCw = directionCw;
			m_sprinting = sprinting;
		}

		// Nobody sprints while they aim, and with a raised weapon only forwards.
		[[nodiscard]] bool MaySprint(float moveX, float moveY) const noexcept
		{
			return !m_aimed && (m_lowered || (moveY > 0.10f && moveY >= std::abs(moveX)));
		}
		// How fast the player moves for this input.
		[[nodiscard]] float SpeedMps(float moveX, float moveY, bool walk, bool sprint, bool crouch) const noexcept;

		[[nodiscard]] WeaponGrip Grip() const noexcept { return m_grip; }
		[[nodiscard]] std::uint8_t State() const noexcept { return m_state; }  // As Starfield counts it. See kWeaponDrawn.
		[[nodiscard]] bool Drawn() const noexcept { return m_state != 0; }
		[[nodiscard]] bool Lowered() const noexcept { return m_lowered; }
		[[nodiscard]] bool Aimed() const noexcept { return m_aimed; }
		[[nodiscard]] const StarfieldPose& Pose() const noexcept { return m_pose; }

	private:
		const WeaponGrip m_grip;
		const ArmedRun   m_raisedRun;
		StarfieldPose    m_pose;
		std::uint8_t     m_state = 0;
		bool             m_lowered = false;
		bool             m_aimed = false;
		double           m_lowerAtSec = 0.0;
		double           m_awayAtSec = 0.0;
		float            m_speedMps = 0.0f;
		float            m_directionCw = 0.0f;
		bool             m_sprinting = false;
	};
}
