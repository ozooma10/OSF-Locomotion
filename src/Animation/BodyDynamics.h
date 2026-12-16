#pragma once

// Use the ground normal and vertical travel to pitch and roll the upper body.
// Reduce the correction for clips that already include a slope adjustment.
// Only the spine and neck chains change, preserving the leg IK solution.
//
// Coordinate conventions (verified on Starfield skeleton_female.rig, RH Z-up):
//   - Actor-local: +X = right, +Y = forward, +Z = up.
//   - Heading H is clockwise from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - QuatAxisAngle(visRight, -theta): pitches +Z (torso) FORWARD (+Y).
//   - QuatAxisAngle(visFwd,   +theta): rolls   +Z (torso) RIGHT   (+X).
//   - C_Spine and C_Hips both descend directly from COM.

#include "Matching/Inertializer.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Projects world ground normal and optional stair/capsule vertical velocity into visual-body-local
	// longitudinal slope (+ = ground rises in front of chest, - = ground drops in front of chest)
	// and lateral cross-slope (+ = ground normal tilts right / uphill is to the left).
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

		[[nodiscard]] bool HasSpine() const noexcept
		{
			return com >= 0 && spine[0] >= 0;
		}
	};

	struct GroundedBodyDynamicsInput
	{
		float dt = 1.0f / 60.0f;
		bool  groundedActive = false;       // true when grounded full-body GASP owns upper body
		bool  airbornePose = false;         // true during JumpStart/StepOff/FallLoop/PreLand
		bool  isLandingPose = false;        // true during Landing recovery
		float speedXY = 0.0f;               // live horizontal speed (m/s)
		float velX = 0.0f;                  // smoothed world vel X (m/s)
		float velY = 0.0f;                  // smoothed world vel Y (m/s)
		float visualWorldHeadingRad = 0.0f; // capsuleHeading + OffsetRootBone CW rad
		float offsetRootYawCw = 0.0f;       // OffsetRootBone visual yaw offset relative to capsule (CW rad)
		bool  isSprinting = false;
		bool  isSneaking = false;
		bool  isTurn180 = false;
		bool  isSlopeClip = false;          // true for GASP M_Relaxed_*_Slope_{up,down}_Loop_F
		float uphillSlopeClipWeight = 0.0f; // [0..1] BlendStack weight of active _Slope_up_ clips (eases 30-deg hunch on stairs)
		float travelSlopeRad = 0.0f;        // smoothed travel slope (+ uphill, - downhill)
		bool  hasGroundNormal = false;
		float groundNormalWorld[3]{ 0.0f, 0.0f, 1.0f };
	};

	struct GroundedBodyDynamicsOutput
	{
		float blendAlpha = 0.0f;            // [0..1] active pose envelope (0 while airborne/yielded)
		float postureFwdPitchRad = 0.0f;    // + = forward torso pitch (uphill), - = downhill brace-back
		float crossSlopeRollRad = 0.0f;     // + = torso rolls RIGHT (+X) toward uphill equilibrium
		float offsetRootYawCw = 0.0f;       // visual body yaw relative to capsule for exact sagittal/frontal axes

		[[nodiscard]] bool IsNonZero() const noexcept
		{
			return blendAlpha > 1e-3f &&
			       (std::abs(postureFwdPitchRad) > 1e-4f ||
			        std::abs(crossSlopeRollRad) > 1e-4f);
		}
	};

	class GroundedBodyDynamicsController
	{
	public:
		struct Config
		{
			// User / INI tuning scale ([0..2], 0 disables subsystem cleanly).
			float slopePostureScale = 1.0f;

			// Grounded Slope upper-body modulation parameters:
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
			float headPostureCounterFrac = 0.68f;   // head levels toward horizon on climbs/descents
			float headRollCounterFrac = 0.65f;      // head levels on cross-slopes

			// C1 smoothing half-lives:
			float envelopeFadeInHalfLifeSec = 0.085f;
			float envelopeFadeOutHalfLifeSec = 0.055f;
			float postureHalfLifeSec = 0.135f;
			float slopeHalfLifeSec = 0.125f;
		};

		void Reset() noexcept
		{
			_blendAlpha = 0.0f;
			_smoothedFwdSlope = 0.0f;
			_smoothedLatSlope = 0.0f;
			_postureFwdPitch = 0.0f;
			_crossSlopeRoll = 0.0f;
			_lastOut = {};
		}

		[[nodiscard]] GroundedBodyDynamicsOutput Update(
			const GroundedBodyDynamicsInput& a_in,
			const Config&                    a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_in.dt, 0.0f, 0.1f);
			if (dt <= 1e-5f) {
				return _lastOut;
			}

			const float slopeScale = std::clamp(a_cfg.slopePostureScale, 0.0f, 2.0f);

			// 1. Compute visual-body-aligned longitudinal & lateral slope angles.
			const BodySlopeAngles rawSlopes = (!a_in.airbornePose && !a_in.isLandingPose)
				? ComputeBodySlopeAngles(
					a_in.groundNormalWorld, a_in.hasGroundNormal,
					a_in.visualWorldHeadingRad, a_in.travelSlopeRad,
					a_in.velX, a_in.velY)
				: BodySlopeAngles{};
			const float slopeAlpha = Math::ExpAlpha(dt, a_cfg.slopeHalfLifeSec);
			_smoothedFwdSlope += (rawSlopes.forwardSlopeRad - _smoothedFwdSlope) * slopeAlpha;
			_smoothedLatSlope += (rawSlopes.lateralSlopeRad - _smoothedLatSlope) * slopeAlpha;

			const float speed = std::max(0.0f, std::isfinite(a_in.speedXY) ? a_in.speedXY : 0.0f);

			// 2. Grounded longitudinal slope pitch (smart non-doubling with GASP Slope_up/down loops):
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
			// GASP Walk/Run_Slope_up_Loop_F were captured on a steep 30-deg hill scramble (+20..33 deg
			// forward torso lean); gently open excess torso hunch on normal stairs & ramps (< 35 deg)
			// so uphill climbing reads upright and athletic rather than hunched/crouched.
			const float uphillW = std::clamp(a_in.uphillSlopeClipWeight, 0.0f, 1.0f);
			if (uphillW > 1e-3f && !a_in.isSneaking && slopeScale > 1e-4f) {
				const float mildSlopeFrac = 1.0f - Math::Smoothstep(0.42f, 0.66f, std::max(0.0f, _smoothedFwdSlope));
				const float runHunchBoost = Math::Smoothstep(2.0f, 3.6f, speed);
				const float maxEaseRad = 0.065f + 0.045f * runHunchBoost; // ~3.7 deg walk -> ~6.3 deg run
				targetSlopePitch -= maxEaseRad * uphillW * mildSlopeFrac * std::min(slopeScale, 1.25f);
			}

			// 3. Lateral cross-slope counter-roll (normal tilts right -> uphill is left -> roll torso slightly left (-)):
			float targetCrossRoll = 0.0f;
			const float absLatSlope = std::abs(_smoothedLatSlope);
			if (absLatSlope > a_cfg.crossSlopeDeadzoneRad && slopeScale > 1e-4f) {
				const float effLat = absLatSlope - a_cfg.crossSlopeDeadzoneRad;
				const float turnScale = a_in.isTurn180 ? 0.30f : 1.0f;
				const float rawRoll = -std::copysign(effLat * a_cfg.crossSlopeRollGain * turnScale, _smoothedLatSlope);
				targetCrossRoll = Math::SoftClamp(rawRoll, a_cfg.maxCrossSlopeRollRad) * slopeScale;
			}

			const float postAlpha = Math::ExpAlpha(dt, a_cfg.postureHalfLifeSec);
			_postureFwdPitch += (targetSlopePitch - _postureFwdPitch) * postAlpha;
			_crossSlopeRoll += (targetCrossRoll - _crossSlopeRoll) * postAlpha;
			if (std::abs(_postureFwdPitch) < 1e-4f && std::abs(targetSlopePitch) < 1e-4f) {
				_postureFwdPitch = 0.0f;
			}
			if (std::abs(_crossSlopeRoll) < 1e-4f && std::abs(targetCrossRoll) < 1e-4f) {
				_crossSlopeRoll = 0.0f;
			}

			// 4. Smooth pose output envelope (fades cleanly to 0 on airborne takeoff or yield).
			const bool poseActive = a_in.groundedActive && !a_in.airbornePose;
			const float envHl = poseActive ? a_cfg.envelopeFadeInHalfLifeSec : a_cfg.envelopeFadeOutHalfLifeSec;
			_blendAlpha += ((poseActive ? 1.0f : 0.0f) - _blendAlpha) * Math::ExpAlpha(dt, envHl);
			if (!poseActive && _blendAlpha < 1e-3f) {
				_blendAlpha = 0.0f;
			}

			_lastOut = {
				.blendAlpha = _blendAlpha,
				.postureFwdPitchRad = _postureFwdPitch * _blendAlpha,
				.crossSlopeRollRad = _crossSlopeRoll * _blendAlpha,
				.offsetRootYawCw = std::isfinite(a_in.offsetRootYawCw) ? a_in.offsetRootYawCw : 0.0f,
			};
			return _lastOut;
		}

		// Applies grounded slope pitch & cross-slope roll strictly ABOVE COM
		// (C_Spine..C_Chest, C_Neck..C_Head) in a single topological pass, leaving
		// COM, C_Hips, legs, and (when yielded) C_Neck..C_Head unchanged.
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

			// Visual-body-aligned horizontal axes in capsule actor-local space so slope pitch/roll
			// ALWAYS act in the character's true sagittal/frontal planes even mid-turn.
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
			float headCounterW[7]{};
			int   count = 0;

			constexpr float kPostureSpineW[4]{ 0.22f, 0.48f, 0.76f, 1.00f };
			for (int i = 0; i < 4; ++i) {
				if (a_chain.spine[i] >= 0 && static_cast<std::size_t>(a_chain.spine[i]) < n) {
					chainIdx[count] = a_chain.spine[i];
					postureW[count] = kPostureSpineW[i];
					headCounterW[count] = 0.0f;
					++count;
				}
			}

			constexpr float kHeadCounterW[3]{ 0.35f, 0.70f, 1.00f };
			if (!a_yieldHeadNeck) {
				for (int i = 0; i < 3; ++i) {
					if (a_chain.head[i] >= 0 && static_cast<std::size_t>(a_chain.head[i]) < n) {
						chainIdx[count] = a_chain.head[i];
						postureW[count] = 1.0f;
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
			for (int i = 0; i < count; ++i) {
				const float pitchAngle =
					-a_out.postureFwdPitchRad * (postureW[i] - a_cfg.headPostureCounterFrac * headCounterW[i]);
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
			}
		}

		[[nodiscard]] const GroundedBodyDynamicsOutput& LastOutput() const noexcept { return _lastOut; }

	private:
		float                      _blendAlpha = 0.0f;
		float                      _smoothedFwdSlope = 0.0f;
		float                      _smoothedLatSlope = 0.0f;
		float                      _postureFwdPitch = 0.0f;
		float                      _crossSlopeRoll = 0.0f;
		GroundedBodyDynamicsOutput _lastOut{};
	};
}
