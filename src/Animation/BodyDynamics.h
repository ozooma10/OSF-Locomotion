#pragma once

// Engine-free AAA Grounded Body Dynamics controller:
//   1. Exertion Breathing (dual-source: live Starfield O2/CO2 ActorValues + kinematic sprint/climb/
//      high-G/heavy-landing effort accumulator -> organic asymmetric respiration waveform on upper
//      spine, chest, and clavicles with horizon-stabilized head/neck and fatigue posture slouch).
//   2. Grounded Planetary Gravity Modulation (Starfield fGravityScale: subtle High-G weighted
//      carriage, clavicle heft, and foot-strike impact pulse; Low-G lighter upright poise; exact
//      deadzone around 0.85G..1.15G so Earth/Jemison stay pure untouched GASP posture).
//   3. Grounded Slope Upper-Body Modulation (continuous longitudinal climb/descent torso pitch +
//      lateral cross-slope equilibrium counter-roll from native CastFootIKRay ground normal and
//      capsule stair velocity, with automatic non-doubling when GASP Slope_up/down loops play).
//
// Operates strictly ABOVE COM (C_Spine..C_Chest, L/R_Clavicle, C_Neck..C_Head) so lower-body
// Foot-Lock IK, Terrain IK, and Combat Upper-Body Preservation stay 100% undisturbed.
//
// Coordinate conventions (verified on Starfield skeleton_female.rig, RH Z-up):
//   - Actor-local: +X = right, +Y = forward, +Z = up.
//   - Heading H is clockwise from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - QuatAxisAngle(visRight, -theta): pitches +Z (torso) FORWARD (+Y).
//   - QuatAxisAngle(visFwd,   +theta): rolls   +Z (torso) RIGHT   (+X).
//   - Clavicle lift around chest-local forward (cFwd):
//       Left  (sign = -1): +liftRad lifts shoulder UP (+Z)
//       Right (sign = +1): -liftRad lifts shoulder UP (+Z)
//   - C_Spine's direct parent is COM (sibling of C_Hips), NOT C_Hips!

#include "Matching/Inertializer.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Pure normalizer converting Starfield's live Oxygen, CarbonDioxide, and CarbonDioxideOxygenMax
	// ActorValues into a [0..1] vital exertion score (0 = full O2 & zero CO2; 1 = depleted O2 + heavy CO2).
	// Automatically captures sprinting stamina burn, high-G fatigue, and over-encumbered hauling!
	[[nodiscard]] inline float ComputeVitalExertion(
		float a_currentO2,
		float a_currentCO2,
		float a_maxPool) noexcept
	{
		if (!std::isfinite(a_maxPool) || a_maxPool < 10.0f || a_maxPool > 100000.0f) {
			return 0.0f;
		}
		float o2Deficit = 0.0f;
		if (std::isfinite(a_currentO2)) {
			const float o2Ratio = std::clamp(a_currentO2 / a_maxPool, 0.0f, 1.0f);
			o2Deficit = 1.0f - o2Ratio;
		}
		float co2Load = 0.0f;
		if (std::isfinite(a_currentCO2) && a_currentCO2 > 0.0f) {
			co2Load = std::clamp(a_currentCO2 / a_maxPool, 0.0f, 1.0f);
		}
		// Full O2 depletion reaches ~0.62 exertion; accumulating red CO2 drives through 1.0.
		return std::clamp(o2Deficit * 0.62f + co2Load * 0.72f, 0.0f, 1.0f);
	}

	// Projects world ground normal and optional stair/capsule vertical velocity into visual-body-local
	// longitudinal slope (+ = ground rises in front of chest, - = ground drops in front of chest)
	// and lateral cross-slope (+ = ground slopes down to body's right / up to body's left).
	struct BodySlopeAngles
	{
		float forwardSlopeRad = 0.0f;  // + uphill ahead of chest, - downhill ahead of chest
		float lateralSlopeRad = 0.0f;  // + ground normal tilts right (uphill is to the left)
	};

	[[nodiscard]] inline BodySlopeAngles ComputeBodySlopeAngles(
		const float a_groundNormalWorld[3],
		bool        a_hasGroundNormal,
		float       a_visualWorldHeadingRad,
		float       a_travelSlopeRad,
		float       a_velX,
		float       a_velY) noexcept
	{
		BodySlopeAngles out{};
		const float fwdX = std::sin(a_visualWorldHeadingRad);
		const float fwdY = std::cos(a_visualWorldHeadingRad);
		const float rightX = fwdY;
		const float rightY = -fwdX;

		float normalFwdSlope = 0.0f;
		if (a_hasGroundNormal &&
		    std::isfinite(a_groundNormalWorld[0]) &&
		    std::isfinite(a_groundNormalWorld[1]) &&
		    std::isfinite(a_groundNormalWorld[2]) &&
		    a_groundNormalWorld[2] > 0.45f) {
			const float nz = std::max(0.25f, a_groundNormalWorld[2]);
			// Facing uphill: ground normal tilts backward against chest forward -> -(n . fwd) > 0.
			normalFwdSlope = std::atan2(
				-(a_groundNormalWorld[0] * fwdX + a_groundNormalWorld[1] * fwdY), nz);
			out.lateralSlopeRad = std::clamp(
				std::atan2(a_groundNormalWorld[0] * rightX + a_groundNormalWorld[1] * rightY, nz),
				-0.70f, 0.70f);
		}

		// Fuse with smoothed capsule travel slope (catches flat-tread staircases where normal == +Z).
		float stairFwdSlope = 0.0f;
		const float speedXY = Math::FastHypot(a_velX, a_velY);
		if (std::isfinite(a_travelSlopeRad) && speedXY > 0.55f) {
			const float fwdProj = (a_velX * fwdX + a_velY * fwdY) / speedXY;
			// Scale by cosine alignment so sideways stair strafing doesn't invert pitch.
			stairFwdSlope = a_travelSlopeRad * fwdProj;
		}

		const float chosenFwd = (std::abs(stairFwdSlope) > std::abs(normalFwdSlope) && std::abs(stairFwdSlope) > 0.14f)
			? stairFwdSlope
			: normalFwdSlope;
		out.forwardSlopeRad = std::clamp(chosenFwd, -0.70f, 0.70f);
		return out;
	}

	struct GroundedBodyChainIndices
	{
		int                com = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		std::array<int, 3> head{ -1, -1, -1 };       // C_Neck, C_Neck1, C_Head
		int                lClavicle = -1;
		int                rClavicle = -1;
		float              chestBindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // actor-space bind world rotation of C_Chest

		[[nodiscard]] bool HasSpine() const noexcept
		{
			return com >= 0 && spine[0] >= 0;
		}

		[[nodiscard]] bool HasClavicles() const noexcept
		{
			return lClavicle >= 0 && rClavicle >= 0;
		}
	};

	struct GroundedBodyDynamicsInput
	{
		float dt = 1.0f / 60.0f;
		bool  groundedActive = false;       // true when grounded full-body GASP owns upper body
		bool  airbornePose = false;         // true during JumpStart/StepOff/FallLoop/PreLand
		bool  isLandingPose = false;        // true during Landing recovery
		bool  justTouchedDown = false;      // rising edge of landing touchdown
		bool  isHeavyLanding = false;       // heavy drop impact
		float landingImpactSpeedMps = 0.0f; // peak downward impact speed (m/s)
		float speedXY = 0.0f;               // live horizontal speed (m/s)
		float velX = 0.0f;                  // smoothed world vel X (m/s)
		float velY = 0.0f;                  // smoothed world vel Y (m/s)
		float visualWorldHeadingRad = 0.0f; // capsuleHeading + OffsetRootBone CW rad
		float offsetRootYawCw = 0.0f;       // OffsetRootBone visual yaw offset relative to capsule (CW rad)
		bool  isSprinting = false;
		bool  isSneaking = false;
		bool  isIdleBreak = false;
		bool  isTurn180 = false;
		bool  isSlopeClip = false;          // true for GASP M_Relaxed_*_Slope_{up,down}_Loop_F
		bool  wearingSpacesuit = false;
		float effectiveGravityG = 1.0f;     // Earth G's (1.0 = normal, 0.16 = Luna, 2.0 = High-G)
		float travelSlopeRad = 0.0f;        // smoothed travel slope (+ uphill, - downhill)
		bool  hasGroundNormal = false;
		float groundNormalWorld[3]{ 0.0f, 0.0f, 1.0f };
		float contactL = 1.0f;              // [0..1] baked left foot ground contact curve
		float contactR = 1.0f;              // [0..1] baked right foot ground contact curve
		bool  hasVitalExertion = false;
		float vitalExertion = 0.0f;         // [0..1] live Starfield O2/CO2 depletion score
		bool  yieldHeadNeck = false;        // true under kOSFLease_YieldHeadNeck
	};

	struct GroundedBodyDynamicsOutput
	{
		float blendAlpha = 0.0f;            // [0..1] active pose envelope (0 while airborne/yielded)
		float exertion = 0.0f;              // [0..1] current smoothed exertion level
		float breathPhase = 0.0f;           // [0..1) continuous respiration cycle phase
		float breathWave = 0.0f;            // [-0.35..+0.65] signed asymmetric breath wave (+ = inhale)
		float breathChestPitchRad = 0.0f;   // + = inhale thoracic expansion (chest opens up/back)
		float postureFwdPitchRad = 0.0f;    // + = forward torso pitch (uphill / High-G / fatigue / step pulse)
		float crossSlopeRollRad = 0.0f;     // + = torso rolls RIGHT (+X) toward uphill equilibrium
		float clavicleLiftRad = 0.0f;       // + = shoulders rise UP (+Z), - = shoulders drop DOWN (-Z)
		float offsetRootYawCw = 0.0f;       // visual body yaw relative to capsule for exact sagittal/frontal axes

		[[nodiscard]] bool IsNonZero() const noexcept
		{
			return blendAlpha > 1e-3f &&
			       (std::abs(breathChestPitchRad) > 1e-4f ||
			        std::abs(postureFwdPitchRad) > 1e-4f ||
			        std::abs(crossSlopeRollRad) > 1e-4f ||
			        std::abs(clavicleLiftRad) > 1e-4f);
		}
	};

	class GroundedBodyDynamicsController
	{
	public:
		struct Config
		{
			// User / INI tuning scales ([0..2], 0 disables subsystem cleanly).
			float exertionBreathingScale = 1.0f;
			float gravityPostureScale = 1.0f;
			float slopePostureScale = 1.0f;

			// 1. Exertion & Respiration parameters:
			float restBreathHz = 0.23f;             // ~14 breaths/min calm resting idle
			float maxBreathHz = 0.76f;              // ~46 breaths/min heavy post-sprint / high-CO2 panting
			float restChestPitchRad = 0.0095f;      // ~0.54 deg subtle living idle breath
			float maxExertChestPitchRad = 0.058f;   // ~3.3 deg visible post-sprint / exhausted chest heave
			float restClavicleLiftRad = 0.0080f;    // ~0.46 deg gentle resting shoulder rise
			float maxExertClavicleLiftRad = 0.046f; // ~2.64 deg exerted shoulder rise
			float maxFatigueSlouchRad = 0.036f;     // ~2.1 deg tired forward upper-spine slouch when heavily winded
			float maxFatigueClavSagRad = 0.014f;    // ~0.80 deg subtle fatigued shoulder droop at exhale baseline
			float sprintBuildRate = 0.135f;         // exertion/sec while sprinting (~7s to high exertion)
			float jogBuildCap = 0.26f;              // gentle exertion cap while steady flat jogging
			float idleRecoveryHalfLifeSec = 3.8f;   // catch-your-breath recovery time standing still
			float walkRecoveryHalfLifeSec = 5.4f;   // slower recovery while still walking

			// 2. Planetary Gravity grounded posture parameters (1.0G = Earth, deadzone 0.85..1.15G):
			float highGIdlePitchRad = 0.020f;       // ~1.15 deg weighted stance at >= 2.1G
			float highGMovePitchRad = 0.048f;       // ~2.75 deg weighted effort forward lean moving at >= 2.1G
			float highGClavicleSagRad = 0.024f;     // ~1.38 deg heavy gravity shoulder pull
			float lowGUprightReliefRad = 0.026f;    // ~1.50 deg lighter, taller posture on 0.16G moons
			float lowGClavicleLiftRad = 0.012f;     // ~0.69 deg buoyant relaxed shoulders on Low-G
			float stepImpulseHighGRad = 0.024f;     // ~1.38 deg subtle foot-strike weight compression at High-G
			float stepImpulseBaseRad = 0.006f;      // ~0.34 deg tiny athletic cadence pulse at 1G sprint
			float stepImpulseDecayHalfLifeSec = 0.065f;

			// 3. Grounded Slope upper-body modulation parameters:
			float slopeDeadzoneRad = 0.055f;        // ~3.2 deg flat-floor noise deadzone
			float uphillPitchGain = 0.27f;          // torso pitch / slope radian climbing
			float downhillPitchGain = 0.21f;        // torso brace-back / slope radian descending
			float maxUphillPitchRad = 0.118f;       // ~6.8 deg max forward climb lean (sprinting/stairs/steep)
			float maxDownhillPitchRad = 0.086f;     // ~4.9 deg max downhill braking brace-back
			float slopeClipResidualScale = 0.18f;   // non-doubling attenuation while GASP Slope_up/down loops play
			float crossSlopeDeadzoneRad = 0.070f;   // ~4.0 deg cross-slope deadzone
			float crossSlopeRollGain = 0.14f;       // subtle lateral equilibrium counter-roll
			float maxCrossSlopeRollRad = 0.055f;    // ~3.15 deg max side-slope counter-roll

			// Horizon-leveling head/neck stabilization fractions:
			float headBreathCounterFrac = 0.80f;    // eyes stay steady while chest breathes
			float headPostureCounterFrac = 0.68f;   // head levels toward horizon on climbs/descents/High-G
			float headRollCounterFrac = 0.65f;      // head levels on cross-slopes

			// C1 smoothing half-lives:
			float envelopeFadeInHalfLifeSec = 0.085f;
			float envelopeFadeOutHalfLifeSec = 0.055f;
			float postureHalfLifeSec = 0.135f;
			float gravityHalfLifeSec = 0.240f;
			float slopeHalfLifeSec = 0.125f;
		};

		void Reset() noexcept
		{
			_blendAlpha = 0.0f;
			_kinematicExertion = 0.0f;
			_exertion = 0.0f;
			_breathPhase = 0.0f;
			_breathModPhase = 0.0f;
			_smoothedGravityG = 1.0f;
			_hasGravity = false;
			_smoothedFwdSlope = 0.0f;
			_smoothedLatSlope = 0.0f;
			_postureFwdPitch = 0.0f;
			_crossSlopeRoll = 0.0f;
			_clavicleBaseOffset = 0.0f;
			_stepImpulse = 0.0f;
			_stepClavImpulse = 0.0f;
			_prevPlantedL = true;
			_prevPlantedR = true;
			_hasContactHistory = false;
			_lastOut = {};
		}

		// Organic asymmetric respiration waveform in [0..1]:
		// brisker ~40% inhale rise, soft apex, longer ~60% relaxed exhale with a natural resting pause.
		[[nodiscard]] static float EvaluateBreathWave01(float a_phase01) noexcept
		{
			const float p = a_phase01 - std::floor(a_phase01);
			constexpr float kInhaleFrac = 0.40f;
			if (p < kInhaleFrac) {
				const float t = p / kInhaleFrac;
				// Raised-cosine inhale: C1 smooth at 0 and apex.
				return 0.5f * (1.0f - std::cos(Math::kPi * t));
			}
			const float t = (p - kInhaleFrac) / (1.0f - kInhaleFrac);
			// Slightly skewed exhale (faster initial release, gentle resting tail at bottom).
			const float c = 0.5f * (1.0f + std::cos(Math::kPi * t));
			return c * c * (3.0f - 2.0f * c) * 0.45f + c * 0.55f;
		}

		[[nodiscard]] GroundedBodyDynamicsOutput Update(
			const GroundedBodyDynamicsInput& a_in,
			const Config&                    a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_in.dt, 0.0f, 0.1f);
			if (dt <= 1e-5f) {
				return _lastOut;
			}

			const float breathScale = std::clamp(a_cfg.exertionBreathingScale, 0.0f, 2.0f);
			const float gravityScale = std::clamp(a_cfg.gravityPostureScale, 0.0f, 2.0f);
			const float slopeScale = std::clamp(a_cfg.slopePostureScale, 0.0f, 2.0f);

			// 1. Smooth effective planetary gravity (ignore Zero-G <= 0.02G where AerialBodyDynamics owns flight).
			const float rawG = (std::isfinite(a_in.effectiveGravityG) && a_in.effectiveGravityG > 0.02f)
				? std::clamp(a_in.effectiveGravityG, 0.10f, 3.0f)
				: 1.0f;
			if (!_hasGravity) {
				_smoothedGravityG = rawG;
				_hasGravity = true;
			} else {
				_smoothedGravityG += (rawG - _smoothedGravityG) * Math::ExpAlpha(dt, a_cfg.gravityHalfLifeSec);
			}
			// Deadzone 0.85G..1.15G leaves Earth/Jemison/ship interiors completely untouched.
			const float highG = Math::Smoothstep(1.15f, 2.10f, _smoothedGravityG);
			const float lowG = 1.0f - Math::Smoothstep(0.16f, 0.85f, _smoothedGravityG);

			// 2. Compute visual-body-aligned longitudinal & lateral slope angles.
			const BodySlopeAngles rawSlopes = (!a_in.airbornePose && !a_in.isLandingPose)
				? ComputeBodySlopeAngles(
					a_in.groundNormalWorld, a_in.hasGroundNormal,
					a_in.visualWorldHeadingRad, a_in.travelSlopeRad,
					a_in.velX, a_in.velY)
				: BodySlopeAngles{};
			const float slopeAlpha = Math::ExpAlpha(dt, a_cfg.slopeHalfLifeSec);
			_smoothedFwdSlope += (rawSlopes.forwardSlopeRad - _smoothedFwdSlope) * slopeAlpha;
			_smoothedLatSlope += (rawSlopes.lateralSlopeRad - _smoothedLatSlope) * slopeAlpha;

			// 3. Update dual-source exertion model (always ticks, even while weapon-drawn or airborne,
			//    so holstering after a sprint or landing from a heavy drop immediately breathes naturally!).
			const float speed = std::max(0.0f, std::isfinite(a_in.speedXY) ? a_in.speedXY : 0.0f);
			const float uphillEffort = Math::Smoothstep(0.08f, 0.38f, _smoothedFwdSlope);
			const float gravEffortMult = 1.0f + 0.45f * highG - 0.18f * lowG;
			const float suitEffortMult = a_in.wearingSpacesuit ? 1.12f : 1.0f;

			if (a_in.justTouchedDown) {
				const float impactExcess = std::max(0.0f, a_in.landingImpactSpeedMps - 4.5f);
				const float landSpike = a_in.isHeavyLanding
					? std::clamp(0.18f + impactExcess * 0.020f, 0.18f, 0.34f)
					: std::clamp(impactExcess * 0.015f, 0.0f, 0.12f);
				_kinematicExertion = std::clamp(_kinematicExertion + landSpike * gravEffortMult, 0.0f, 1.0f);
			}

			if (!a_in.airbornePose && (a_in.isSprinting || speed >= 4.65f)) {
				const float rate = (a_cfg.sprintBuildRate + 0.085f * uphillEffort) * gravEffortMult * suitEffortMult;
				_kinematicExertion = std::clamp(_kinematicExertion + rate * dt, 0.0f, 1.0f);
			} else if (!a_in.airbornePose && speed >= 2.40f) {
				const float cap = std::clamp(
					a_cfg.jogBuildCap + 0.22f * uphillEffort + 0.14f * highG, 0.0f, 0.65f);
				if (_kinematicExertion < cap) {
					const float jogRate = (0.045f + 0.045f * uphillEffort) * gravEffortMult;
					_kinematicExertion = std::min(cap, _kinematicExertion + jogRate * dt);
				} else {
					// Slowing from sprint -> jog recovers gradually toward jog cap.
					const float hl = a_cfg.walkRecoveryHalfLifeSec * 1.45f;
					_kinematicExertion = cap + (_kinematicExertion - cap) * Math::ExpDecay(dt, hl);
				}
			} else if (!a_in.airbornePose) {
				const float baseHl = (speed < 0.35f) ? a_cfg.idleRecoveryHalfLifeSec : a_cfg.walkRecoveryHalfLifeSec;
				const float effHl = baseHl * (1.0f + 0.25f * highG);
				_kinematicExertion *= Math::ExpDecay(dt, effHl);
				if (_kinematicExertion < 1e-4f) {
					_kinematicExertion = 0.0f;
				}
			}

			const float vitalEx = a_in.hasVitalExertion
				? std::clamp(a_in.vitalExertion, 0.0f, 1.0f)
				: 0.0f;
			const float targetExertion = std::max(_kinematicExertion, vitalEx);
			const float exertHl = (targetExertion >= _exertion) ? 0.40f : 1.05f;
			_exertion += (targetExertion - _exertion) * Math::ExpAlpha(dt, exertHl);
			_exertion = std::clamp(_exertion, 0.0f, 1.0f);

			// 4. Advance continuous respiration phase (zero phase discontinuity when frequency shifts)
			//    + slow non-repeating breath-depth modulation (~0.09 Hz) so breaths feel organic.
			const float breathHz = a_cfg.restBreathHz + (a_cfg.maxBreathHz - a_cfg.restBreathHz) * _exertion;
			_breathPhase += breathHz * dt;
			_breathPhase -= std::floor(_breathPhase);
			_breathModPhase += 0.093f * dt;
			_breathModPhase -= std::floor(_breathModPhase);
			const float depthJitter = 1.0f + 0.10f * std::sin(Math::kTwoPi * _breathModPhase);
			const float breathWaveSigned = (EvaluateBreathWave01(_breathPhase) - 0.35f) * depthJitter;

			// 5. Footstep-contact micro-weight pulse (subtle torso/clavicle compression on foot strike,
			//    most felt on High-G worlds and heavy landing touchdowns, nearly absent on 0.16G moons).
			if (a_in.groundedActive && !a_in.airbornePose) {
				const bool plantedL = (a_in.contactL >= 0.62f);
				const bool plantedR = (a_in.contactR >= 0.62f);
				if (_hasContactHistory && speed > 0.65f) {
					const bool strike = (plantedL && !_prevPlantedL) || (plantedR && !_prevPlantedR);
					if (strike) {
						const float spdGate = Math::Smoothstep(0.65f, 4.20f, speed);
						const float strikeStrength =
							(a_cfg.stepImpulseBaseRad * (1.0f - 0.65f * lowG) + a_cfg.stepImpulseHighGRad * highG) *
							spdGate * gravityScale;
						_stepImpulse = std::min(0.042f, _stepImpulse + strikeStrength);
						_stepClavImpulse = std::min(0.032f, _stepClavImpulse + strikeStrength * 0.72f);
					}
				}
				if (a_in.justTouchedDown) {
					const float landAmt = std::clamp(a_in.landingImpactSpeedMps / 9.5f, 0.25f, 1.35f);
					const float landKick = (a_in.isHeavyLanding ? 0.034f : 0.016f) * landAmt *
					                       (0.75f + 0.50f * highG - 0.25f * lowG) * gravityScale;
					_stepImpulse = std::min(0.052f, _stepImpulse + landKick);
					_stepClavImpulse = std::min(0.038f, _stepClavImpulse + landKick * 0.75f);
				}
				_prevPlantedL = plantedL;
				_prevPlantedR = plantedR;
				_hasContactHistory = true;
			} else {
				_hasContactHistory = false;
			}
			const float stepDecay = Math::ExpDecay(dt, a_cfg.stepImpulseDecayHalfLifeSec);
			_stepImpulse *= stepDecay;
			_stepClavImpulse *= stepDecay;
			if (_stepImpulse < 1e-4f) _stepImpulse = 0.0f;
			if (_stepClavImpulse < 1e-4f) _stepClavImpulse = 0.0f;

			// 6. Compute target breathing, gravity, fatigue, and slope upper-body angles.
			const float idleToRun = Math::Smoothstep(0.30f, 3.00f, speed);
			// Breathing shines at Idle & Walk; gently tempered during high-energy Run/Sprint & IdleBreaks.
			const float gaitBreathMask =
				(1.0f - 0.58f * idleToRun * (1.0f - 0.55f * _exertion)) *
				(a_in.isIdleBreak ? 0.55f : 1.0f) *
				(a_in.isTurn180 ? 0.40f : 1.0f) *
				(a_in.isSneaking ? 0.75f : 1.0f);
			const float suitClavDamp = a_in.wearingSpacesuit ? 0.80f : 1.0f;

			const float chestBreathAmp =
				(a_cfg.restChestPitchRad + (a_cfg.maxExertChestPitchRad - a_cfg.restChestPitchRad) * _exertion) *
				gaitBreathMask * breathScale;
			const float clavBreathAmp =
				(a_cfg.restClavicleLiftRad + (a_cfg.maxExertClavicleLiftRad - a_cfg.restClavicleLiftRad) * _exertion) *
				gaitBreathMask * suitClavDamp * breathScale;

			const float breathChestPitch = breathWaveSigned * chestBreathAmp;
			const float breathClavLift = breathWaveSigned * clavBreathAmp;

			// Fatigue posture (when heavily winded / high CO2 while stopped or walking):
			const float fatigueFrac = Math::Smoothstep(0.50f, 1.0f, _exertion) * (1.0f - 0.65f * idleToRun);
			const float fatigueSlouch = fatigueFrac * a_cfg.maxFatigueSlouchRad * (a_in.isSneaking ? 0.45f : 1.0f) * breathScale;
			const float fatigueClavSag = -fatigueFrac * a_cfg.maxFatigueClavSagRad * suitClavDamp * breathScale;

			// Grounded gravity carriage:
			const float moveWeight = Math::Smoothstep(0.20f, 2.20f, speed);
			const float highGPitch = (a_cfg.highGIdlePitchRad + (a_cfg.highGMovePitchRad - a_cfg.highGIdlePitchRad) * moveWeight) * highG;
			const float lowGRelief = -a_cfg.lowGUprightReliefRad * (0.65f + 0.35f * moveWeight) * lowG;
			const float gravPitch = (highGPitch + lowGRelief) * (a_in.isSneaking ? 0.55f : 1.0f) * gravityScale;
			const float gravClav = (-a_cfg.highGClavicleSagRad * highG + a_cfg.lowGClavicleLiftRad * lowG) *
			                       suitClavDamp * gravityScale;

			// Grounded longitudinal slope pitch (smart non-doubling with GASP Slope_up/down loops):
			float targetSlopePitch = 0.0f;
			const float absFwdSlope = std::abs(_smoothedFwdSlope);
			if (absFwdSlope > a_cfg.slopeDeadzoneRad && slopeScale > 1e-4f) {
				const float effSlope = absFwdSlope - a_cfg.slopeDeadzoneRad;
				// Standing on a steep hillside still gets 35% balance lean; walking/running/sprinting gets 100%+.
				const float slopeMoveScale = 0.35f + 0.65f * Math::Smoothstep(0.20f, 1.85f, speed);
				const float sprintBoost = (a_in.isSprinting && _smoothedFwdSlope > 0.0f) ? 1.15f : 1.0f;
				const float stanceScale = a_in.isSneaking ? 0.60f : 1.0f;
				const float turnScale = a_in.isTurn180 ? 0.35f : 1.0f;
				const float slopeClipMask = a_in.isSlopeClip ? a_cfg.slopeClipResidualScale : 1.0f;

				if (_smoothedFwdSlope > 0.0f) {
					const float raw = effSlope * a_cfg.uphillPitchGain * slopeMoveScale * sprintBoost * stanceScale * turnScale * slopeClipMask;
					targetSlopePitch = Math::SoftClamp(raw, a_cfg.maxUphillPitchRad) * slopeScale;
				} else {
					const float raw = effSlope * a_cfg.downhillPitchGain * slopeMoveScale * stanceScale * turnScale * slopeClipMask;
					targetSlopePitch = -Math::SoftClamp(raw, a_cfg.maxDownhillPitchRad) * slopeScale;
				}
			}

			// Lateral cross-slope counter-roll (normal tilts right -> uphill is left -> roll torso slightly left (-)):
			float targetCrossRoll = 0.0f;
			const float absLatSlope = std::abs(_smoothedLatSlope);
			if (absLatSlope > a_cfg.crossSlopeDeadzoneRad && slopeScale > 1e-4f) {
				const float effLat = absLatSlope - a_cfg.crossSlopeDeadzoneRad;
				const float turnScale = a_in.isTurn180 ? 0.30f : 1.0f;
				const float rawRoll = -std::copysign(effLat * a_cfg.crossSlopeRollGain * turnScale, _smoothedLatSlope);
				targetCrossRoll = Math::SoftClamp(rawRoll, a_cfg.maxCrossSlopeRollRad) * slopeScale;
			}

			const float targetPosturePitch = fatigueSlouch + gravPitch + targetSlopePitch;
			const float targetBaseClav = fatigueClavSag + gravClav;

			const float postAlpha = Math::ExpAlpha(dt, a_cfg.postureHalfLifeSec);
			_postureFwdPitch += (targetPosturePitch - _postureFwdPitch) * postAlpha;
			_crossSlopeRoll += (targetCrossRoll - _crossSlopeRoll) * postAlpha;
			_clavicleBaseOffset += (targetBaseClav - _clavicleBaseOffset) * postAlpha;

			// 7. Smooth pose output envelope (fades cleanly to 0 on airborne takeoff or yield).
			const bool poseActive = a_in.groundedActive && !a_in.airbornePose;
			const float envHl = poseActive ? a_cfg.envelopeFadeInHalfLifeSec : a_cfg.envelopeFadeOutHalfLifeSec;
			_blendAlpha += ((poseActive ? 1.0f : 0.0f) - _blendAlpha) * Math::ExpAlpha(dt, envHl);
			if (!poseActive && _blendAlpha < 1e-3f) {
				_blendAlpha = 0.0f;
			}

			_lastOut = {
				.blendAlpha = _blendAlpha,
				.exertion = _exertion,
				.breathPhase = _breathPhase,
				.breathWave = breathWaveSigned,
				.breathChestPitchRad = breathChestPitch * _blendAlpha,
				.postureFwdPitchRad = (_postureFwdPitch + _stepImpulse) * _blendAlpha,
				.crossSlopeRollRad = _crossSlopeRoll * _blendAlpha,
				.clavicleLiftRad = (breathClavLift + _clavicleBaseOffset - _stepClavImpulse) * _blendAlpha,
				.offsetRootYawCw = std::isfinite(a_in.offsetRootYawCw) ? a_in.offsetRootYawCw : 0.0f,
			};
			return _lastOut;
		}

		// Applies grounded breathing, gravity carriage, and slope pitch/roll strictly ABOVE COM
		// (C_Spine..C_Chest, C_Neck..C_Head, L/R_Clavicle) in a single topological pass, leaving
		// COM, C_Hips, legs, and (when yielded) C_Neck..C_Head 100% untouched!
		static void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const GroundedBodyChainIndices&           a_chain,
			const GroundedBodyDynamicsOutput&         a_out,
			bool                                      a_yieldHeadNeck = false,
			const Config&                             a_cfg = {}) noexcept
		{
			if (!a_out.IsNonZero() || !a_chain.HasSpine()) {
				return;
			}
			const std::size_t n = a_ioPose.size();
			if (static_cast<std::size_t>(a_chain.com) >= n) {
				return;
			}

			// Visual-body-aligned horizontal axes in capsule actor-local space so breathing and slope
			// pitch ALWAYS act in the character's true sagittal/frontal planes even mid-turn!
			const float cOff = std::cos(a_out.offsetRootYawCw);
			const float sOff = std::sin(a_out.offsetRootYawCw);
			const float visRight[3]{ cOff, -sOff, 0.0f };
			const float visFwd[3]{ sOff, cOff, 0.0f };

			float comW[4];
			for (int k = 0; k < 4; ++k) {
				comW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];
			}
			Math::QuatNormalize(comW);

			// Build ordered upper-body chain (up to 4 spine + 3 neck/head bones).
			int   chainIdx[7]{};
			float postureW[7]{};
			float breathW[7]{};
			float headCounterW[7]{};
			int   spineEndCount = 0;
			int   count = 0;

			// Progressive spine distribution: posture bends gently from lumbar through chest;
			// breathing concentrates in upper thoracic spine & chest so lumbar stays grounded!
			constexpr float kPostureSpineW[4]{ 0.22f, 0.48f, 0.76f, 1.00f };
			constexpr float kBreathSpineW[4]{ 0.06f, 0.26f, 0.64f, 1.00f };
			for (int i = 0; i < 4; ++i) {
				if (a_chain.spine[i] >= 0 && static_cast<std::size_t>(a_chain.spine[i]) < n) {
					chainIdx[count] = a_chain.spine[i];
					postureW[count] = kPostureSpineW[i];
					breathW[count] = kBreathSpineW[i];
					headCounterW[count] = 0.0f;
					++count;
				}
			}
			spineEndCount = count;

			constexpr float kHeadCounterW[3]{ 0.35f, 0.70f, 1.00f };
			if (!a_yieldHeadNeck) {
				for (int i = 0; i < 3; ++i) {
					if (a_chain.head[i] >= 0 && static_cast<std::size_t>(a_chain.head[i]) < n) {
						chainIdx[count] = a_chain.head[i];
						postureW[count] = 1.0f;
						breathW[count] = 1.0f;
						headCounterW[count] = kHeadCounterW[i];
						++count;
					}
				}
			}
			if (count == 0) {
				return;
			}

			// Snapshot pre-modulation actor-space world rotations along COM -> Spine -> Head.
			float oldW[7][4]{};
			float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < count; ++i) {
				Math::QuatMul(curW, a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
				Math::QuatNormalize(oldW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
			}

			// Apply cumulative actor-space pitch (visual sagittal) & roll (visual frontal),
			// converting cleanly back to each bone's local quaternion frame via inv(newParentW).
			float newParentW[4]{ comW[0], comW[1], comW[2], comW[3] };
			float newChestW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < count; ++i) {
				const float effPosturePitch =
					a_out.postureFwdPitchRad * (postureW[i] - a_cfg.headPostureCounterFrac * headCounterW[i]);
				const float effBreathPitch =
					a_out.breathChestPitchRad * (breathW[i] - a_cfg.headBreathCounterFrac * headCounterW[i]);
				// Positive RH pitch around visRight tilts +Z backward (-Y); forward pitch uses -effPosturePitch,
				// inhale chest expansion opens backward/upward (+effBreathPitch).
				const float pitchAngle = -effPosturePitch + effBreathPitch;
				const float rollAngle =
					a_out.crossSlopeRollRad * (postureW[i] - a_cfg.headRollCounterFrac * headCounterW[i]);

				float qPitch[4], qRoll[4], qAdd[4];
				Math::QuatAxisAngle(visRight, pitchAngle, qPitch);
				Math::QuatAxisAngle(visFwd, rollAngle, qRoll);
				Math::QuatMul(qRoll, qPitch, qAdd);

				float desiredW[4], newLocal[4];
				Math::QuatMul(qAdd, oldW[i], desiredW);
				Math::QuatNormalize(desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Math::QuatMul(invParent, desiredW, newLocal);
				Math::QuatNormalize(newLocal);
				for (int k = 0; k < 4; ++k) {
					a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot[k] = newLocal[k];
					newParentW[k] = desiredW[k];
				}
				if (i + 1 == spineEndCount) {
					for (int k = 0; k < 4; ++k) newChestW[k] = desiredW[k];
				}
			}

			// Apply subtle shoulder breathing rise / High-G & fatigue clavicle sag in newChestW frame.
			// Exact same verified chest-forward convention as ArmClearanceController!
			if (std::abs(a_out.clavicleLiftRad) >= 1e-5f &&
			    a_chain.HasClavicles() &&
			    static_cast<std::size_t>(a_chain.lClavicle) < n &&
			    static_cast<std::size_t>(a_chain.rClavicle) < n) {
				const float invChestBind[4]{
					-a_chain.chestBindW[0], -a_chain.chestBindW[1], -a_chain.chestBindW[2], a_chain.chestBindW[3]
				};
				float dChest[4];
				Math::QuatMul(newChestW, invChestBind, dChest);
				Math::QuatNormalize(dChest);

				constexpr float kAxisY[3]{ 0.0f, 1.0f, 0.0f };
				float cFwd[3];
				Math::QuatRotVec(dChest, kAxisY, cFwd);

				const float invNewChest[4]{ -newChestW[0], -newChestW[1], -newChestW[2], newChestW[3] };
				auto applyClav = [&](int a_clavIdx, float a_sign) noexcept {
					auto& clav = a_ioPose[static_cast<std::size_t>(a_clavIdx)];
					float clavW[4], qLift[4], newClavW[4], newClavLocal[4];
					Math::QuatMul(newChestW, clav.rot, clavW);
					Math::QuatAxisAngle(cFwd, -a_sign * a_out.clavicleLiftRad, qLift);
					Math::QuatMul(qLift, clavW, newClavW);
					Math::QuatMul(invNewChest, newClavW, newClavLocal);
					Math::QuatNormalize(newClavLocal);
					for (int k = 0; k < 4; ++k) clav.rot[k] = newClavLocal[k];
				};
				applyClav(a_chain.lClavicle, -1.0f);
				applyClav(a_chain.rClavicle, +1.0f);
			}
		}

		[[nodiscard]] const GroundedBodyDynamicsOutput& LastOutput() const noexcept { return _lastOut; }
		[[nodiscard]] float Exertion() const noexcept { return _exertion; }
		[[nodiscard]] float SmoothedGravityG() const noexcept { return _smoothedGravityG; }

	private:
		float                      _blendAlpha = 0.0f;
		float                      _kinematicExertion = 0.0f;
		float                      _exertion = 0.0f;
		float                      _breathPhase = 0.0f;
		float                      _breathModPhase = 0.0f;
		float                      _smoothedGravityG = 1.0f;
		bool                       _hasGravity = false;
		float                      _smoothedFwdSlope = 0.0f;
		float                      _smoothedLatSlope = 0.0f;
		float                      _postureFwdPitch = 0.0f;
		float                      _crossSlopeRoll = 0.0f;
		float                      _clavicleBaseOffset = 0.0f;
		float                      _stepImpulse = 0.0f;
		float                      _stepClavImpulse = 0.0f;
		bool                       _prevPlantedL = true;
		bool                       _prevPlantedR = true;
		bool                       _hasContactHistory = false;
		GroundedBodyDynamicsOutput _lastOut{};
	};
}
