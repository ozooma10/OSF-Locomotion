#include "Animation/PelvisDynamics.h"

#include "Math/LocomotionMath.h"
#include "Movement/DirectionalMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	void PelvisDynamicsSpring::DecayAirborne(float dt) noexcept
	{
		for (auto& st : m_strike) {
			st = {};
		}
		Math::DecayCriticallyDamped(m_z, m_vel, 0.036f, dt);
		if (std::abs(m_z) < 0.0008f && std::abs(m_vel) < 0.01f) {
			m_z = 0.0f;
			m_vel = 0.0f;
		}
		m_stepStrikeGraceSec = 0.0f;
	}

	float PelvisDynamicsSpring::Update(const PelvisDynamicsInput& dyn, const PelvisDynamicsFrame& frame) noexcept
	{
		const float deltaTime = frame.deltaTime;
		if (m_stepStrikeGraceSec > 0.0f) {
			m_stepStrikeGraceSec = std::max(0.0f, m_stepStrikeGraceSec - deltaTime);
		}
		for (auto& st : m_strike) {
			st.cooldownSec = std::min(5.0f, st.cooldownSec + deltaTime);
		}

		const float dynScale = std::isfinite(frame.pelvisDynamicsScale)
			? std::clamp(frame.pelvisDynamicsScale, 0.0f, 2.0f)
			: 1.0f;
		const float effMaxDipM = std::min(0.125f, frame.maxDynamicPelvisDipM * std::max(1.0f, dynScale));
		if (!dyn.enabled || effMaxDipM <= 1e-4f) {
			if (std::abs(m_z) > 1e-4f || std::abs(m_vel) > 1e-3f) {
				Math::DecayCriticallyDamped(m_z, m_vel, 0.050f, deltaTime);
				if (std::abs(m_z) < 0.0005f && std::abs(m_vel) < 0.005f) {
					m_z = 0.0f;
					m_vel = 0.0f;
				}
			}
			return m_z;
		}

		const float g = std::clamp(std::isfinite(dyn.gravityScaleG) ? dyn.gravityScaleG : 1.0f, 0.10f, 3.0f);
		if (g != m_cachedG) {
			m_cachedG = g;
			m_cachedGravWeight = std::clamp(std::pow(g, 0.30f), 0.70f, 1.38f);
			m_cachedInvPow15 = 1.0f / std::pow(g, 0.15f);
		}
		const float gravWeight = m_cachedGravWeight;
		const float suitScale = dyn.wearingSpacesuit ? 1.12f : 1.0f;
		const float stanceScale = (dyn.isCrouching ? 0.50f : 1.0f) *
		                          (dyn.isCombatLowerOnly ? 0.62f : 1.0f);
		// Floatier cushioned spring in Low-G (0.138s on Luna), taut athletic spring in 1G/High-G.
		const float baseSpringHl = std::clamp(0.105f * m_cachedInvPow15, 0.088f, 0.140f) *
		                           (dyn.wearingSpacesuit ? 1.06f : 1.0f);

		constexpr float kEulerE = 2.718281828f;

		// A zero strength still tracks strike edges and relaxes the existing
		// spring through the same knee reach guard. Re-enabling cannot replay a plant.
		// 1. Continuous landing impact velocity impulse (strictly monotonic with impact speed & gravity).
		if (dyn.justTouchedDown) {
			const float impSpd = std::isfinite(dyn.impactSpeedMps) ? std::max(0.0f, dyn.impactSpeedMps) : 0.0f;
			const float impNorm = Math::Smoothstep(1.8f, 11.0f, impSpd);
			const float baseDip = 0.008f + 0.068f * impNorm;
			const float targetDip = Math::SoftClamp(baseDip * gravWeight * suitScale * stanceScale * dynScale, effMaxDipM);
			const float y = (2.0f * Math::kLn2) / std::max(0.02f, baseSpringHl);
			const float vKick = targetDip * kEulerE * y;
			m_vel = std::min(m_vel, 0.0f) - vKick;
			m_stepStrikeGraceSec = 0.18f;
		}

		// 2. Contact-edge foot-strike micro-compression (subtle weight feel at Run/Sprint & High-G;
		//    zero chatter at Idle/Turn-In-Place and suppressed during Landing grace).
		const float contacts[2]{ frame.contactL, frame.contactR };
		bool stepStruck = false;
		for (std::size_t i = 0; i < 2; ++i) {
			auto& st = m_strike[i];
			const float c = std::clamp(contacts[i], 0.0f, 1.0f);
			if (!st.init) {
				st.planted = (c >= 0.50f);
				st.init = true;
				continue;
			}
			if (st.planted) {
				if (c <= 0.38f) {
					st.planted = false;
				}
			} else if (c >= 0.65f) {
				st.planted = true;
				if (st.cooldownSec >= 0.16f) {
					st.cooldownSec = 0.0f;
					stepStruck = true;
				}
			}
		}
		// Never stack redundant step-strike or braking PelvisDynamics dips on top of an already-deep
		// terrain pelvis drop (e.g. stairs or steep cliff lip) or during active uphill stair climbs.
		const float terrainDynRoom = (1.0f - Math::Smoothstep(0.06f, 0.18f, frame.pelvisDrop)) *
		                             (1.0f - 0.65f * frame.uphillMove);
		if (stepStruck &&
		    !dyn.justTouchedDown &&
		    !dyn.isLandingPose &&
		    !(dyn.isStopping && !dyn.inReversalBrake) &&
		    m_stepStrikeGraceSec <= 0.0f &&
		    !dyn.isCrouching &&
		    terrainDynRoom > 0.05f &&
		    frame.actualSpeedMps >= 0.85f) {
			// Reach full step compression at a sprint, including after the
			// increase in jog cadence. Preserve the separate strafe tuning.
			const float fullDipSpeed = dyn.isCombatLowerOnly ? 6.2f : Movement::kSprintSpeedMps;
			const float spdNorm = Math::Smoothstep(0.85f, fullDipSpeed, frame.actualSpeedMps);
			const float stepGrav = std::clamp(std::pow(g, 0.72f), 0.22f, 1.85f);
			const float combatAtten = dyn.isCombatLowerOnly ? 0.55f : 1.0f;
			// Prevent rapid consecutive steps from ratcheting COM downward while already compressed.
			const float depthAtten = std::clamp(1.0f + m_z / 0.045f, 0.0f, 1.0f);
			const float stepCap = std::min(0.032f, 0.022f * std::max(1.0f, dynScale));
			const float stepDip = Math::SoftClamp(
				(0.0022f + 0.0095f * spdNorm) * stepGrav * suitScale * combatAtten * depthAtten * terrainDynRoom * dynScale,
				stepCap);
			if (stepDip > 0.0005f) {
				const float stepHl = std::max(0.055f, baseSpringHl * 0.75f);
				const float yStep = (2.0f * Math::kLn2) / stepHl;
				m_vel -= stepDip * kEulerE * yStep;
			}
		}

		// 3. Hard-stop / 180-deg pivot braking weight drop (equilibrium target of the damped spring).
		//    Authored Stop clips already bake their own braking knee-bend dip (-7..-19 cm), so attenuate
		//    procedural braking drop during straight stops to avoid stacking a redundant -22 mm sag-and-bounce
		//    on top of Walk_Stop / Run_Stop / Sprint_Stop (keep full drop on 180-deg reversal pivots).
		float eqZ = 0.0f;
		if (!dyn.isLandingPose && terrainDynRoom > 0.05f &&
		    (dyn.inReversalBrake || dyn.isStopping || dyn.forwardDecelMps2 > 4.0f)) {
			const float decel = std::isfinite(dyn.forwardDecelMps2) ? std::max(0.0f, dyn.forwardDecelMps2) : 0.0f;
			const float decelExcess = std::max(0.0f, decel - 3.5f);
			if (decelExcess > 0.05f) {
				const float stopAtten = (dyn.isStopping && !dyn.inReversalBrake)
					? (dyn.isCombatLowerOnly || dyn.isCrouching ? 0.20f : 0.12f) : 1.0f;
				const float rawBrakeDip = Math::SoftClamp(decelExcess * 0.0027f * stopAtten, 0.032f);
				const float brakeCap = std::min(0.060f, 0.040f * std::max(1.0f, dynScale));
				eqZ = -Math::SoftClamp(rawBrakeDip * gravWeight * suitScale * stanceScale * terrainDynRoom * dynScale, brakeCap);
			}
		}

		// 4. Advance exact analytical critically-damped 2nd-order spring.
		if (deltaTime > 1e-5f) {
			// On short stops, let the previous stride's strike impulse settle
			// within the brake instead of carrying it into the idle pose.
			const bool settling = dyn.isStopping && !dyn.inReversalBrake &&
				!dyn.isCrouching && !dyn.isCombatLowerOnly && !dyn.isLandingPose;
			const float halfLife = settling ? std::min(baseSpringHl, 0.048f) : baseSpringHl;
			Math::ApproachCriticallyDamped(m_z, m_vel, eqZ, halfLife, deltaTime);
		}
		m_z = std::clamp(m_z, -effMaxDipM, 0.015f);
		if (std::abs(eqZ) < 1e-4f && std::abs(m_z) < 0.0004f && std::abs(m_vel) < 0.004f) {
			m_z = 0.0f;
			m_vel = 0.0f;
		}

		// 5. Anatomical knee-flexion headroom guard: never fold grounded/IK-constrained knees past
		//    safe squat limits when stacking dynamic dip on top of a deep stair drop or crouch pose.
		//    Mid-air tucked swing legs (groundProx == 0, e.g. Sprint_Loop_F heel tucked to 0.76 m)
		//    translate rigidly with COM and never fold, so they MUST NOT clamp COM dip to zero.
		if (m_z < -1e-4f) {
			const float minReachL = std::abs(frame.fkL.upperLen - frame.fkL.lowerLen) + 0.16f;
			const float minReachR = std::abs(frame.fkR.upperLen - frame.fkR.lowerLen) + 0.16f;
			const float distL = RigMath::Length(frame.targetL - frame.fkL.thighPos);
			const float distR = RigMath::Length(frame.targetR - frame.fkR.thighPos);
			const float rawAvailL = std::max(0.0f, (distL - minReachL) - frame.pelvisDrop + frame.pelvisLift);
			const float rawAvailR = std::max(0.0f, (distR - minReachR) - frame.pelvisDrop + frame.pelvisLift);
			const float pL = std::clamp(frame.groundProxL, 0.0f, 1.0f);
			const float pR = std::clamp(frame.groundProxR, 0.0f, 1.0f);
			const float availL = effMaxDipM + (std::min(effMaxDipM, rawAvailL) - effMaxDipM) * pL;
			const float availR = effMaxDipM + (std::min(effMaxDipM, rawAvailR) - effMaxDipM) * pR;
			const float safeMaxDip = std::min(effMaxDipM, std::min(availL, availR));
			return std::max(m_z, -safeMaxDip);
		}
		return m_z;
	}
}
