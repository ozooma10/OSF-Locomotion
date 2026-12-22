#pragma once

// Secondary pelvis vertical-spring dynamics: landing impact absorption scaled by
// impact speed & planetary gravity, braking weight drop, and foot-strike micro-compression.

#include "Animation/TwoBoneLegIK.h"
#include "Telemetry/RigMath.h"

#include <array>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// Secondary pelvis vertical-spring dynamics inputs (landing impact absorption scaled by
	// impact speed & planetary gravity, hard-stop / 180-deg pivot braking weight drop, and
	// gravity/speed-coupled foot-strike micro-compression). Disabled by default so legacy callers
	// and flat-ground FK unit tests keep identical behavior unless explicitly supplied.
	struct PelvisDynamicsInput
	{
		bool  enabled = false;
		float gravityScaleG = 1.0f;       // Earth G's (0.16 Luna .. 1.0 Jemison .. 2.0+ High-G)
		bool  justTouchedDown = false;    // rising edge on landing impact
		bool  isLandingPose = false;      // currently in landing absorption clip
		float impactSpeedMps = 0.0f;      // positive downward impact speed (m/s)
		bool  isHeavyLanding = false;     // true when Heavy landing clip was selected
		bool  inReversalBrake = false;    // active 180-deg reversal deceleration
		bool  isStopping = false;         // active Stop clip / zero-input brake
		float forwardDecelMps2 = 0.0f;    // positive longitudinal deceleration magnitude (m/s^2)
		bool  isCrouching = false;        // attenuate dip while crouched (protect leg flexion headroom)
		bool  isCombatLowerOnly = false;  // gentler amplitude in weapon-drawn mode (keep crosshair steady)
		bool  wearingSpacesuit = false;   // subtle extra physical mass & inertia in a spacesuit
	};

	struct PelvisDynamicsFrame
	{
		float                contactL = 0.0f;
		float                contactR = 0.0f;
		float                actualSpeedMps = 0.0f;
		float                deltaTime = 0.0f;
		float                pelvisDynamicsScale = 1.0f;
		float                maxDynamicPelvisDipM = 0.095f;
		float                pelvisDrop = 0.0f;
		float                pelvisLift = 0.0f;
		float                uphillMove = 0.0f;
		const LegFkSnapshot& fkL;
		const LegFkSnapshot& fkR;
		const RigMath::Vec3& targetL;
		const RigMath::Vec3& targetR;
		float                groundProxL = 0.0f;
		float                groundProxR = 0.0f;
	};

	class PelvisDynamicsSpring
	{
	public:
		void Reset() noexcept
		{
			*this = {};
		}

		[[nodiscard]] bool HasResidual() const noexcept
		{
			return std::abs(m_z) > 1e-4f || std::abs(m_vel) > 1e-3f;
		}

		[[nodiscard]] float OffsetZ() const noexcept { return m_z; }

		void DecayAirborne(float dt) noexcept;

		// Advances the 2nd-order critically-damped secondary pelvis vertical spring and clamps the
		// applied downward compression against remaining anatomical leg flexion headroom.
		float Update(const PelvisDynamicsInput& dyn, const PelvisDynamicsFrame& frame) noexcept;

	private:
		struct StrikeTracker
		{
			bool  init = false;
			bool  planted = false;
			float cooldownSec = 0.0f;
		};

		std::array<StrikeTracker, 2> m_strike{};
		float                        m_z = 0.0f;
		float                        m_vel = 0.0f;
		float                        m_stepStrikeGraceSec = 0.0f;
		float                        m_cachedG = 1.0f;
		float                        m_cachedGravWeight = 1.0f;
		float                        m_cachedInvPow15 = 1.0f;
	};
}
