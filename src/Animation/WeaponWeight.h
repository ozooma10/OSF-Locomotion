#pragma once

// Gives a weapon that WeaponCarry holds some weight. Held still, it would move as one piece with the chest. Here the arm
// trails the chest a little with every step, and swings out and settles once on a start, a stop or a turn.

#include "Animation/ArmClearance.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <vector>

namespace OSF::Locomotion::Animation
{
	struct WeaponWeightInput
	{
		float headingRad = 0.0f;  // Of the actor, clockwise.
		float velX = 0.0f;        // Smoothed world travel. The capsule itself moves in steps that would shake the arm.
		float velY = 0.0f;
		float deltaTime = 0.0f;
		bool  bothArms = false;   // Both hands hold the weapon and turn with it as one piece.
	};

	class WeaponWeight
	{
	public:
		// The next hold starts at rest.
		void Reset() noexcept { *this = {}; }

		// Call after WeaponCarry. Without time passing it moves the arms as it did last.
		void Apply(std::vector<Math::PoseJoint>& pose, const ArmClearanceChainIndices& chain, const WeaponWeightInput& in) noexcept;

	private:
		void Advance(const float chestWorld[4], const RigMath::Vec3& right, float handZ, const WeaponWeightInput& in) noexcept;

		// How far the arm is behind the chest. Rotation vectors are in world space.
		float         m_chest[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		RigMath::Vec3 m_lag{};
		RigMath::Vec3 m_turnRate{};
		RigMath::Vec3 m_steadyRate{};
		float         m_handZ = 0.0f;
		float         m_lagZ = 0.0f;
		float         m_rateZ = 0.0f;

		// The swing, as the horizontal travel of a hand one metre below the shoulder. World XY.
		float m_vel[2]{};
		float m_accel[2]{};
		float m_steadyAccel[2]{};  // To the right and front of the chest, where a curve pulls steadily.
		float m_swing[2]{};
		float m_swingRate[2]{};
		bool  m_started = false;
	};
}
