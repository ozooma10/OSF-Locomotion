#include "Animation/LeanAndLook.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	void AdditiveLeanAndLookController::UpdateAndApply(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const UpperBodyChainIndices&              chain,
		float                                     visualWorldHeading,
		float                                     velX,
		float                                     velY,
		float                                     camWorldYaw,
		float                                     camPitchRad,
		float                                     desiredWorldYaw,
		bool                                      hasMoveInput,
		float                                     deltaTime,
		const Config&                             cfg,
		const AdditiveLeanLibrary*                leanLib,
		float                                     leanWeight,
		const AdditiveAimOffsetLibrary*           aimOffsetLib,
		bool                                      isCrouching,
		float                                     aimOffsetWeight,
		bool                                      hasLookTarget,
		float                                     lookTargetYawDeg,
		float                                     lookTargetPitchDeg,
		float                                     lookTargetWeight,
		float                                     offsetRootYawCw) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		const float leanMask = std::clamp(leanWeight, 0.0f, 1.0f);
		const bool useMocapLeans = (leanLib != nullptr) && leanLib->IsReady();
		const bool useMocapAimOffset = (aimOffsetLib != nullptr) && aimOffsetLib->IsReady();
		const float speed = Math::FastHypot(velX, velY);
		const float fwdSpeed = velX * std::sin(visualWorldHeading) + velY * std::cos(visualWorldHeading);

		float targetBank = 0.0f;
		float targetPitch = 0.0f;
		float targetLeanX = 0.0f;
		float targetLeanY = 0.0f;
		float targetLookCw = 0.0f;
		float targetLookPitch = 0.0f;
		const float targetGaitAlpha = std::clamp((speed - 1.75f) / 1.95f, 0.0f, 1.0f);

		// Compute camera & desired heading deltas once (shared by anticipatory lean lead and gaze).
		const float camErrCw = Math::WrapPi(camWorldYaw - visualWorldHeading);
		const float absCam = std::abs(camErrCw);
		const float desErrCw = hasMoveInput
			? Math::WrapPi(desiredWorldYaw - visualWorldHeading)
			: 0.0f;
		const float absDes = std::abs(desErrCw);

		if (m_hasPrev && dt > 1e-4f) {
			const float dH = Math::WrapPi(visualWorldHeading - m_prevHeading);
			const float rawAngVelCw = std::clamp(dH / dt, -8.0f, 8.0f);
			const float rawFwdAccel = std::clamp((fwdSpeed - m_prevFwdSpeed) / dt, -14.0f, 14.0f);
			// Pre-filter raw 1-frame kinematics lightly (~25 ms) so frame-to-frame heading/speed
			// quantization never kicks the upper-body lean spring.
			if (rawAngVelCw != m_smoothedAngVelCw || rawFwdAccel != m_smoothedFwdAccel) {
				const float derivAlpha = Math::ExpAlpha(dt, 0.025f);
				m_smoothedAngVelCw += (rawAngVelCw - m_smoothedAngVelCw) * derivAlpha;
				m_smoothedFwdAccel += (rawFwdAccel - m_smoothedFwdAccel) * derivAlpha;
				if (rawAngVelCw == 0.0f && std::abs(m_smoothedAngVelCw) < 1e-5f) {
					m_smoothedAngVelCw = 0.0f;
				}
				if (rawFwdAccel == 0.0f && std::abs(m_smoothedFwdAccel) < 1e-5f) {
					m_smoothedFwdAccel = 0.0f;
				}
			}
			const float angVelCw = m_smoothedAngVelCw;
			const float fwdAccel = m_smoothedFwdAccel;

			// Anticipatory lateral turn-in lead: initiates subtle shoulder/torso banking as soon
			// as desired heading diverges from visual heading (before realized heading yaw rate catches
			// up), fading smoothly to zero on deep >95..126 deg 180-reversals that brake straight.
			const float antWeight = std::clamp(cfg.anticipatoryBankWeight, 0.0f, 1.0f);
			float effAngVelCw = angVelCw;
			if (hasMoveInput && speed > 0.50f && antWeight > 1e-4f) {
				const float revFade = 1.0f - Math::Smoothstep(1.65f, 2.20f, absDes);
				const float antRateCw = std::clamp(
					desErrCw * cfg.anticipatoryBankGain,
					-cfg.maxAnticipatoryAngVelRadS,
					cfg.maxAnticipatoryAngVelRadS) * revFade;
				effAngVelCw = angVelCw * (1.0f - 0.18f * antWeight) + antRateCw * antWeight;
			}

			if (!useMocapLeans) {
				// 1. Procedural centripetal banking lean into turns (fallback when .mmlp unavailable).
				const float speedFactor = std::clamp((speed - 0.8f) / 3.0f, 0.0f, 1.5f);
				targetBank = std::clamp(effAngVelCw * speed * cfg.bankGain * speedFactor * cfg.turnLeanScale,
					-cfg.maxBankRollRad, cfg.maxBankRollRad) * leanMask;

				// 2. Procedural forward acceleration lean / braking lean-back.
				const float rawPitch = fwdAccel * cfg.accelPitchGain * cfg.accelLeanScale;
				targetPitch = std::clamp(rawPitch, -cfg.maxBrakePitchRad, cfg.maxAccelPitchRad) * leanMask;
			}

			// 2b. UE 5.8 2D Lean BlendSpace coordinates (covers Walk 1.7 m/s, Run 4.25 m/s, and Sprint 6.35 m/s).
			const float leanSpeedGate = std::clamp((speed - 0.50f) / 0.85f, 0.0f, 1.0f) * leanMask;
			targetLeanX = std::clamp(
				effAngVelCw * (cfg.mocapLatBaseGain + cfg.mocapLatSpeedGain * speed) * leanSpeedGate * cfg.turnLeanScale,
				-1.0f, 1.0f);
			targetLeanY = std::clamp(
				fwdAccel * cfg.mocapLonAccelGain * leanSpeedGate * cfg.accelLeanScale,
				-cfg.mocapMaxLonWeight, cfg.mocapMaxLonWeight);
		}
		m_prevHeading = visualWorldHeading;
		m_prevFwdSpeed = fwdSpeed;
		m_hasPrev = true;

		// Smooth moving-vs-idle gaze blend so brief input taps/releases mid-turn never jump
		// target gaze by 90+ deg in a single frame (idle tests start at m_moveIntentAlpha = 0).
		if (dt > 1e-5f) {
			if (hasMoveInput) {
				if (m_moveIntentAlpha < 1.0f) {
					m_moveIntentAlpha += (1.0f - m_moveIntentAlpha) * Math::ExpAlpha(dt, 0.035f);
					if (m_moveIntentAlpha > 1.0f - 1e-4f) {
						m_moveIntentAlpha = 1.0f;
					}
				}
			} else if (m_moveIntentAlpha > 0.0f) {
				m_moveIntentAlpha *= Math::ExpDecay(dt, 0.085f);
				if (m_moveIntentAlpha < 1e-3f) {
					m_moveIntentAlpha = 0.0f;
				}
			}
		}

		// Fade the camera contribution after its wrap/clamp. Movement anticipation
		// and external targets still use their own angles at zero camera follow.
		const float cameraScale = cfg.cameraLookScale;
		if (!useMocapAimOffset && aimOffsetWeight > 0.0f && cfg.maxLookYawRad > 0.0f) {
			// 3. Procedural head + upper-chest look-ahead (fallback when .mmao unavailable).
			float idleLookCw = 0.0f;
			if (speed < 0.35f && absCam < 1.85f) {
				const float frontFade = (absCam > 1.20f)
					? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
					: 1.0f;
				idleLookCw = std::clamp(camErrCw * 0.45f, -cfg.maxLookYawRad * 0.85f, cfg.maxLookYawRad * 0.85f) * frontFade * cameraScale;
			}
			if (hasMoveInput) {
				const float turnLookAlpha = Math::Smoothstep(0.08f, 0.30f, absDes);
				const float seamFade = 1.0f - Math::Smoothstep(2.25f, Math::kPi, absDes);
				const float moveLook = std::clamp(desErrCw * 0.75f, -cfg.maxLookYawRad, cfg.maxLookYawRad) * seamFade;
				float camLook = 0.0f;
				if (absCam < 1.85f) {
					const float frontFade = (absCam > 1.20f)
						? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
						: 1.0f;
					camLook = std::clamp(camErrCw * 0.30f, -0.35f, 0.35f) * frontFade * cameraScale;
				}
				m_lastMoveLookCw = camLook + (moveLook - camLook) * turnLookAlpha;
			}
			targetLookCw = idleLookCw + (m_lastMoveLookCw - idleLookCw) * m_moveIntentAlpha;

			// 4. Procedural camera-pitch tracking (fallback when .mmao unavailable).
			if (std::isfinite(camPitchRad) && absCam < 1.85f) {
				const float frontFade = (absCam > 1.20f)
					? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
					: 1.0f;
				const float sprintAtten = 1.0f - 0.35f * std::clamp((speed - 3.0f) / 3.2f, 0.0f, 1.0f);
				float turnAtten = 1.0f;
				if (hasMoveInput && absDes > 1.05f) {
					turnAtten = std::clamp(1.0f - (absDes - 1.05f) * 0.45f, 0.35f, 1.0f);
				}
				const float rawPitch = camPitchRad * cfg.lookPitchGain;
				const float clampedPitch = (rawPitch >= 0.0f)
					? Math::SoftClamp(rawPitch, cfg.maxLookPitchUpRad)
					: -Math::SoftClamp(-rawPitch, cfg.maxLookPitchDownRad);
				targetLookPitch = clampedPitch * frontFade * sprintAtten * turnAtten * cameraScale;
			}
		}

		// 5. Real UE 5.8 2D AimOffset coordinates (Stand/Crouch 7x3 grid, +-115 deg over-the-shoulder
		//    look with smooth C1 behind-the-back wrap-back between 115..152 deg so orbiting in front
		//    of the character glides naturally back to center with zero owl-neck snap).
		constexpr float kRadToDeg = 180.0f / Math::kPi;
		constexpr float kDegToRad = Math::kPi / 180.0f;
		const float aoMask = (cfg.maxLookYawRad <= 1e-4f && cfg.lookPitchGain <= 1e-4f)
			? 0.0f
			: std::clamp(aimOffsetWeight, 0.0f, 1.0f);
		const float camErrDeg = camErrCw * kRadToDeg;
		const float absCamDeg = absCam * kRadToDeg;
		float wrapFade = 1.0f;
		if (absCamDeg >= 152.0f) {
			wrapFade = 0.0f;
		} else if (absCamDeg > 115.0f) {
			const float t = (152.0f - absCamDeg) / (152.0f - 115.0f);
			wrapFade = t * t * (3.0f - 2.0f * t);
		}

		float targetAoYawDeg = 0.0f;
		float targetAoPitchDeg = 0.0f;
		float targetAoWeight = 0.0f;
		if (aoMask > 1e-4f) {
			const float speedFrac = std::clamp((speed - 1.5f) / 4.8f, 0.0f, 1.0f);
			const float camYawDeg = std::clamp(camErrDeg, -115.0f, 115.0f) * wrapFade * cameraScale;
			const float idleSpeedBlend = Math::Smoothstep(0.20f, 0.55f, speed);
			const float idleAoWeight = std::lerp(0.92f, 0.65f, idleSpeedBlend) * aoMask;
			if (hasMoveInput) {
				// Continuous C1 blend between camera-facing gaze (absDes <= ~4.5 deg) and
				// movement-intent look-ahead (absDes >= ~17 deg), fading cleanly to 0 at +-180 deg
				// so turning past the rear seam never flips gaze sign.
				const float turnLookAlpha = Math::Smoothstep(0.08f, 0.30f, absDes);
				const float seamFade = 1.0f - Math::Smoothstep(2.25f, Math::kPi, absDes);
				const float moveYawDeg = std::clamp(desErrCw * kRadToDeg * 0.78f, -65.0f, 65.0f) * seamFade;
				const float moveWeight = (0.85f - 0.20f * speedFrac) * aoMask;
				const float camWeight = (0.75f - 0.42f * speedFrac) * aoMask;
				m_lastMoveAoYawDeg = camYawDeg + (moveYawDeg - camYawDeg) * turnLookAlpha;
				m_lastMoveAoWeight = camWeight + (moveWeight - camWeight) * turnLookAlpha;
			}
			targetAoYawDeg = camYawDeg + (m_lastMoveAoYawDeg - camYawDeg) * m_moveIntentAlpha;
			targetAoWeight = idleAoWeight + (m_lastMoveAoWeight - idleAoWeight) * m_moveIntentAlpha;

			if (std::isfinite(camPitchRad) && wrapFade > 1e-4f) {
				const float sprintAtten = 1.0f - 0.30f * std::clamp((speed - 3.0f) / 3.2f, 0.0f, 1.0f);
				float turnAtten = 1.0f;
				if (hasMoveInput && absDes > 1.05f) {
					turnAtten = std::clamp(1.0f - (absDes - 1.05f) * 0.45f, 0.35f, 1.0f);
				}
				targetAoPitchDeg = std::clamp(camPitchRad * kRadToDeg * 1.15f, -90.0f, 90.0f) *
				                   wrapFade * sprintAtten * turnAtten * cameraScale;
			}

			// 5b. Cooperative Character Bus look target blend:
			//     Blends cleanly into both procedural look and UE 5.8 .mmao AimOffset targets so
			//     external look targets automatically inherit the cascaded Head->Chest lead-lag springs below.
			const float lookW = (hasLookTarget && std::isfinite(lookTargetYawDeg) && std::isfinite(lookTargetPitchDeg))
				? std::clamp(lookTargetWeight, 0.0f, 1.0f)
				: 0.0f;
			if (lookW > 1e-4f) {
				const float clampedLookYawDeg = std::clamp(lookTargetYawDeg, -90.0f, 90.0f);
				const float clampedLookPitchDeg = std::clamp(lookTargetPitchDeg, -55.0f, 50.0f);
				if (!useMocapAimOffset) {
					const float lookYawRad = std::clamp(
						clampedLookYawDeg * kDegToRad, -cfg.maxLookYawRad, cfg.maxLookYawRad);
					const float lookPitchRad = std::clamp(
						clampedLookPitchDeg * kDegToRad, -cfg.maxLookPitchDownRad, cfg.maxLookPitchUpRad);
					targetLookCw = targetLookCw + (lookYawRad - targetLookCw) * lookW;
					targetLookPitch = targetLookPitch + (lookPitchRad - targetLookPitch) * lookW;
				}

				targetAoYawDeg = targetAoYawDeg + (clampedLookYawDeg - targetAoYawDeg) * lookW;
				targetAoPitchDeg = targetAoPitchDeg + (clampedLookPitchDeg - targetAoPitchDeg) * lookW;
				targetAoWeight = std::max(targetAoWeight, 0.92f * aoMask * lookW);
			}
		}

		m_lastTargetAoYawDeg = targetAoYawDeg;
		m_lastTargetAoWeight = targetAoWeight;

		// UE 5.8 FFloatSpringState: 2nd-order critically-damped springs for upper-body banking,
		// acceleration pitch, and cascaded Head->Chest 2D AimOffset gaze (C_Neck..C_Head leads
		// C_Spine..C_Chest by ~80-100 ms with zero velocity kink or overshoot).
		const float leanHl = std::max(0.02f, cfg.leanHalfLifeSec);
		const float lookHl = std::max(0.02f, cfg.lookHalfLifeSec);
		const float aoHl = (wrapFade < 0.99f) ? std::max(lookHl, 0.115f) : lookHl;
		const float headAoHl = std::clamp(aoHl * cfg.headLeadHalfLifeScale, 0.030f, 0.095f);
		const float torsoAoHl = std::clamp(aoHl * cfg.torsoLagHalfLifeScale, headAoHl + 0.045f, 0.240f);
		if (dt > 1e-5f) {
			// Precompute critically-damped spring exponentials only when the springs sharing
			// that half-life are not already settled at target (saves 1-3 exp calls on idle/cruise).
			const bool needLeanSpring =
				(!useMocapLeans &&
				 (m_bankRoll != targetBank || m_bankRollVel != 0.0f ||
				  m_accelPitch != targetPitch || m_accelPitchVel != 0.0f)) ||
				(m_mocapLeanX != targetLeanX || m_mocapLeanXVel != 0.0f ||
				 m_mocapLeanY != targetLeanY || m_mocapLeanYVel != 0.0f);
			if (needLeanSpring) {
				const auto cLean = Math::CritDampCoeffs::Make(leanHl, dt);
				if (!useMocapLeans) {
					Math::ApproachCriticallyDamped(m_bankRoll, m_bankRollVel, targetBank, cLean);
					Math::ApproachCriticallyDamped(m_accelPitch, m_accelPitchVel, targetPitch, cLean);
				}
				Math::ApproachCriticallyDamped(m_mocapLeanX, m_mocapLeanXVel, targetLeanX, cLean);
				Math::ApproachCriticallyDamped(m_mocapLeanY, m_mocapLeanYVel, targetLeanY, cLean);
				if (targetLeanX == 0.0f && std::abs(m_mocapLeanX) < 1e-5f && std::abs(m_mocapLeanXVel) < 1e-4f) {
					m_mocapLeanX = 0.0f;
					m_mocapLeanXVel = 0.0f;
				}
				if (targetLeanY == 0.0f && std::abs(m_mocapLeanY) < 1e-5f && std::abs(m_mocapLeanYVel) < 1e-4f) {
					m_mocapLeanY = 0.0f;
					m_mocapLeanYVel = 0.0f;
				}
			}

			bool hasTorsoAoCoeffs = false;
			Math::CritDampCoeffs cTorsoAo{};
			const bool needTorsoAoSpring =
				m_aoYawDeg != targetAoYawDeg || m_aoYawVel != 0.0f ||
				m_aoPitchDeg != targetAoPitchDeg || m_aoPitchVel != 0.0f;
			if (needTorsoAoSpring) {
				cTorsoAo = Math::CritDampCoeffs::Make(torsoAoHl, dt);
				hasTorsoAoCoeffs = true;
				const float prevAoYawDeg = m_aoYawDeg;
				Math::ApproachCriticallyDamped(m_aoYawDeg, m_aoYawVel, targetAoYawDeg, cTorsoAo);
				Math::ApproachCriticallyDamped(m_aoPitchDeg, m_aoPitchVel, targetAoPitchDeg, cTorsoAo);
				// Physiological angular-velocity cap (360 deg/s torso) prevents sudden whips.
				const float maxTorsoStep = 360.0f * dt;
				const float dTorso = m_aoYawDeg - prevAoYawDeg;
				if (std::abs(dTorso) > maxTorsoStep) {
					const float clamped = std::copysign(maxTorsoStep, dTorso);
					m_aoYawDeg = prevAoYawDeg + clamped;
					m_aoYawVel = clamped / dt;
				}
				if (std::abs(m_aoYawDeg - targetAoYawDeg) < 1e-4f && std::abs(m_aoYawVel) < 1e-3f) {
					m_aoYawDeg = targetAoYawDeg;
					m_aoYawVel = 0.0f;
				}
				if (std::abs(m_aoPitchDeg - targetAoPitchDeg) < 1e-4f && std::abs(m_aoPitchVel) < 1e-3f) {
					m_aoPitchDeg = targetAoPitchDeg;
					m_aoPitchVel = 0.0f;
				}
			}

			bool hasHeadAoCoeffs = false;
			Math::CritDampCoeffs cHeadAo{};
			const bool needHeadAoSpring =
				m_aoHeadYawDeg != targetAoYawDeg || m_aoHeadYawVel != 0.0f ||
				m_aoHeadPitchDeg != targetAoPitchDeg || m_aoHeadPitchVel != 0.0f;
			if (needHeadAoSpring) {
				cHeadAo = Math::CritDampCoeffs::Make(headAoHl, dt);
				hasHeadAoCoeffs = true;
				const float prevAoHeadYawDeg = m_aoHeadYawDeg;
				Math::ApproachCriticallyDamped(m_aoHeadYawDeg, m_aoHeadYawVel, targetAoYawDeg, cHeadAo);
				Math::ApproachCriticallyDamped(m_aoHeadPitchDeg, m_aoHeadPitchVel, targetAoPitchDeg, cHeadAo);
				// Physiological angular-velocity cap (500 deg/s head) preserves ~80 ms Head->Chest lead.
				const float maxHeadStep = 500.0f * dt;
				const float dHead = m_aoHeadYawDeg - prevAoHeadYawDeg;
				if (std::abs(dHead) > maxHeadStep) {
					const float clamped = std::copysign(maxHeadStep, dHead);
					m_aoHeadYawDeg = prevAoHeadYawDeg + clamped;
					m_aoHeadYawVel = clamped / dt;
				}
				if (std::abs(m_aoHeadYawDeg - targetAoYawDeg) < 1e-4f && std::abs(m_aoHeadYawVel) < 1e-3f) {
					m_aoHeadYawDeg = targetAoYawDeg;
					m_aoHeadYawVel = 0.0f;
				}
				if (std::abs(m_aoHeadPitchDeg - targetAoPitchDeg) < 1e-4f && std::abs(m_aoHeadPitchVel) < 1e-3f) {
					m_aoHeadPitchDeg = targetAoPitchDeg;
					m_aoHeadPitchVel = 0.0f;
				}
			}

			if (!useMocapAimOffset) {
				const float headLookHl = std::clamp(lookHl * cfg.headLeadHalfLifeScale, 0.028f, 0.085f);
				const float torsoLookHl = std::clamp(lookHl * cfg.torsoLagHalfLifeScale, headLookHl + 0.045f, 0.220f);
				const auto cTorsoLook = (hasTorsoAoCoeffs && torsoLookHl == torsoAoHl)
					? cTorsoAo
					: Math::CritDampCoeffs::Make(torsoLookHl, dt);
				const auto cHeadLook = (hasHeadAoCoeffs && headLookHl == headAoHl)
					? cHeadAo
					: Math::CritDampCoeffs::Make(headLookHl, dt);
				Math::ApproachCriticallyDamped(m_lookYawCw, m_lookYawVel, targetLookCw, cTorsoLook);
				Math::ApproachCriticallyDamped(m_lookPitch, m_lookPitchVel, targetLookPitch, cTorsoLook);
				Math::ApproachCriticallyDamped(m_headLookYawCw, m_headLookYawVel, targetLookCw, cHeadLook);
				Math::ApproachCriticallyDamped(m_headLookPitch, m_headLookPitchVel, targetLookPitch, cHeadLook);
			}
		}
		// Enforce soft anatomical head-vs-torso lead cap so fast 180-deg flicks never over-twist C_Neck.
		const float maxLeadYawDeg = std::clamp(cfg.maxHeadLeadYawDeg, 10.0f, 60.0f);
		const float maxLeadPitchDeg = std::clamp(cfg.maxHeadLeadPitchDeg, 8.0f, 45.0f);
		const float appliedAoHeadYawDeg =
			m_aoYawDeg + std::clamp(m_aoHeadYawDeg - m_aoYawDeg, -maxLeadYawDeg, maxLeadYawDeg);
		const float appliedAoHeadPitchDeg =
			m_aoPitchDeg + std::clamp(m_aoHeadPitchDeg - m_aoPitchDeg, -maxLeadPitchDeg, maxLeadPitchDeg);
		if (std::abs(targetGaitAlpha - m_mocapGaitAlpha) > 1e-6f) {
			const float leanAlpha = 1.0f - std::exp(-Math::kLn2 * dt / leanHl);
			m_mocapGaitAlpha += (targetGaitAlpha - m_mocapGaitAlpha) * leanAlpha;
			if (std::abs(targetGaitAlpha - m_mocapGaitAlpha) <= 1e-5f) {
				m_mocapGaitAlpha = targetGaitAlpha;
			}
		}
		if (std::abs(targetAoWeight - m_aoWeight) > 1e-6f) {
			const float aoAlpha = 1.0f - std::exp(-Math::kLn2 * dt / aoHl);
			m_aoWeight += (targetAoWeight - m_aoWeight) * aoAlpha;
			if (std::abs(targetAoWeight - m_aoWeight) <= 1e-5f) {
				m_aoWeight = targetAoWeight;
			}
		}
		const float targetCrouchAlpha = isCrouching ? 1.0f : 0.0f;
		if (std::abs(targetCrouchAlpha - m_aoCrouchAlpha) > 1e-6f) {
			const float crouchAlphaStep = 1.0f - std::exp(-Math::kLn2 * dt / 0.14f);
			m_aoCrouchAlpha += (targetCrouchAlpha - m_aoCrouchAlpha) * crouchAlphaStep;
			if (std::abs(targetCrouchAlpha - m_aoCrouchAlpha) <= 1e-5f) {
				m_aoCrouchAlpha = targetCrouchAlpha;
			}
		}

		if (!chain.Valid() || static_cast<std::size_t>(chain.com) >= ioPose.size()) {
			return;
		}
		const Math::BodyFrameScope bodyFrame(ioPose[static_cast<std::size_t>(chain.com)].rot, offsetRootYawCw);

		const float appliedHeadLookYawCw = useMocapAimOffset
			? 0.0f
			: (m_lookYawCw + std::clamp(m_headLookYawCw - m_lookYawCw, -maxLeadYawDeg * kDegToRad, maxLeadYawDeg * kDegToRad));
		const float appliedHeadLookPitch = useMocapAimOffset
			? 0.0f
			: (m_lookPitch + std::clamp(m_headLookPitch - m_lookPitch, -maxLeadPitchDeg * kDegToRad, maxLeadPitchDeg * kDegToRad));

		// UE 5.8 ABP: separate head lean from AimOffset so active yaw/pitch look-ahead never double-rotates C_Head.
		const float activeYawRad = useMocapAimOffset
			? (std::max(std::abs(m_aoYawDeg), std::abs(appliedAoHeadYawDeg)) * kDegToRad * m_aoWeight)
			: std::max(std::abs(m_lookYawCw), std::abs(appliedHeadLookYawCw));
		const float activePitchRad = useMocapAimOffset
			? (std::max(std::abs(m_aoPitchDeg), std::abs(appliedAoHeadPitchDeg)) * kDegToRad * m_aoWeight)
			: std::max(std::abs(m_lookPitch), std::abs(appliedHeadLookPitch));
		const float aimActivity = std::clamp(
			std::max(activeYawRad / 0.22f, activePitchRad / 0.22f),
			0.0f, 1.0f);
		m_headLeanWeight = 1.0f - aimActivity;

		if (useMocapLeans && useMocapAimOffset) {
			aimOffsetLib->ApplyCombinedWithLean(
				ioPose, chain.com,
				*leanLib, m_mocapLeanX, m_mocapLeanY, m_mocapGaitAlpha, m_headLeanWeight,
				m_aoYawDeg, m_aoPitchDeg,
				appliedAoHeadYawDeg, appliedAoHeadPitchDeg,
				m_aoCrouchAlpha, m_aoWeight, 1.0f);
			return;
		}
		if (useMocapLeans) {
			leanLib->ApplyToPose(ioPose, chain.com, m_mocapLeanX, m_mocapLeanY, m_mocapGaitAlpha, m_headLeanWeight);
		}
		if (useMocapAimOffset) {
			aimOffsetLib->ApplyToPoseCascaded(
				ioPose, chain.com,
				m_aoYawDeg, m_aoPitchDeg,
				appliedAoHeadYawDeg, appliedAoHeadPitchDeg,
				m_aoCrouchAlpha, m_aoWeight, 1.0f);
		}

		const float effBankRoll = useMocapLeans ? 0.0f : m_bankRoll;
		const float effAccelPitch = useMocapLeans ? 0.0f : m_accelPitch;
		const float effLookYawCw = useMocapAimOffset ? 0.0f : m_lookYawCw;
		const float effLookPitch = useMocapAimOffset ? 0.0f : m_lookPitch;
		const float effHeadLookYawCw = useMocapAimOffset ? 0.0f : appliedHeadLookYawCw;
		const float effHeadLookPitch = useMocapAimOffset ? 0.0f : appliedHeadLookPitch;
		if (std::abs(effBankRoll) < 1e-4f && std::abs(effAccelPitch) < 1e-4f &&
		    std::abs(effLookYawCw) < 1e-4f && std::abs(effLookPitch) < 1e-4f &&
		    std::abs(effHeadLookYawCw) < 1e-4f && std::abs(effHeadLookPitch) < 1e-4f) {
			return;
		}

		// Snapshot pre-lean body-frame rotations along COM -> Spine[0..3] -> Head[0..2].
		// CRITICAL (Starfield skeleton_female.rig): C_Spine's direct parent is COM, NOT C_Hips.
		// Multiplying C_Hips (which is rotated 90/180 deg downward for legs) would swap +Z yaw into X pitch.
		float comW[4];
		for (int k = 0; k < 4; ++k) comW[k] = ioPose[static_cast<std::size_t>(chain.com)].rot[k];

		// Build ordered upper-body chain (up to 4 spine + 3 neck/head bones).
		int chainIdx[7]{};
		float spineFrac[7]{};
		float lookFrac[7]{};
		float pitchLookFrac[7]{};
		float headCounterFrac[7]{};
		int count = 0;

		constexpr float kSpineW[4]{ 0.22f, 0.48f, 0.76f, 1.00f };
		constexpr float kSpineLookW[4]{ 0.00f, 0.04f, 0.10f, 0.22f };
		constexpr float kSpinePitchLookW[4]{ 0.00f, 0.05f, 0.13f, 0.24f };
		for (int i = 0; i < 4; ++i) {
			if (chain.spine[i] >= 0 && static_cast<std::size_t>(chain.spine[i]) < ioPose.size()) {
				chainIdx[count] = chain.spine[i];
				spineFrac[count] = kSpineW[i];
				lookFrac[count] = kSpineLookW[i];
				pitchLookFrac[count] = kSpinePitchLookW[i];
				headCounterFrac[count] = 0.0f;
				++count;
			}
		}
		constexpr float kHeadLookW[3]{ 0.50f, 0.76f, 1.00f };
		constexpr float kHeadPitchLookW[3]{ 0.52f, 0.78f, 1.00f };
		constexpr float kHeadCounterW[3]{ 0.35f, 0.70f, 1.00f };
		for (int i = 0; i < 3; ++i) {
			if (chain.head[i] >= 0 && static_cast<std::size_t>(chain.head[i]) < ioPose.size()) {
				chainIdx[count] = chain.head[i];
				spineFrac[count] = 1.0f;
				lookFrac[count] = kHeadLookW[i];
				pitchLookFrac[count] = kHeadPitchLookW[i];
				headCounterFrac[count] = kHeadCounterW[i];
				++count;
			}
		}

		float oldW[7][4]{};
		float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
		for (int i = 0; i < count; ++i) {
			Math::QuatMul(curW, ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
			for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
		}

		// Apply cumulative body-frame pitch (+X), roll (+Y), and look-ahead yaw (+Z) in
		// qYaw * qRoll * qPitch order (pitch first in sagittal plane, then yaw around vertical +Z
		// so combined yaw+pitch gaze keeps a level horizon with zero unintended head roll),
		// converting cleanly back into each bone's local frame via inv(newParentW).
		float newParentW[4]{ comW[0], comW[1], comW[2], comW[3] };
		const float effHeadCounterRoll = cfg.headCounterRollFrac + (1.0f - cfg.headCounterRollFrac) * aimActivity;
		const float effHeadCounterPitch = 0.55f + 0.45f * aimActivity;
		for (int i = 0; i < count; ++i) {
			const float cascadeT = headCounterFrac[i];  // 0 for spine, 0.35/0.70/1.0 for neck/neck1/head
			const float boneLookYawCw = effLookYawCw + (effHeadLookYawCw - effLookYawCw) * cascadeT;
			const float boneLookPitch = effLookPitch + (effHeadLookPitch - effLookPitch) * cascadeT;
			const float roll = effBankRoll * (spineFrac[i] - effHeadCounterRoll * headCounterFrac[i]);
			const float pitch = -effAccelPitch * (spineFrac[i] - effHeadCounterPitch * headCounterFrac[i]) +
			                    boneLookPitch * pitchLookFrac[i];
			const float yawCcw = -boneLookYawCw * lookFrac[i];

			float qRoll[4], qPitch[4], qYaw[4], qRP[4], qAdd[4];
			Math::QuatRollY(roll, qRoll);
			Math::QuatPitchX(pitch, qPitch);
			Math::QuatYawZ(yawCcw, qYaw);
			Math::QuatMul(qRoll, qPitch, qRP);
			Math::QuatMul(qYaw, qRP, qAdd);

			float desiredW[4];
			Math::QuatMul(qAdd, oldW[i], desiredW);

			const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
			Math::QuatMul(invParent, desiredW, ioPose[static_cast<std::size_t>(chainIdx[i])].rot);
			for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
		}
	}
}
