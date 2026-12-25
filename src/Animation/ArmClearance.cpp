#include "Animation/ArmClearance.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	void ArmClearanceController::UpdateAndApply(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const ArmClearanceChainIndices&           chain,
		bool                                      wearingSpacesuit,
		float                                     deltaTime,
		const Config&                             cfg,
		float                                     speedMps) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		const float target = wearingSpacesuit ? 1.0f : 0.0f;
		const float targetUserDeg = std::isfinite(cfg.userAbductDeg)
			? std::clamp(cfg.userAbductDeg, -6.0f, 6.0f)
			: 0.0f;
		if (!m_initialized) {
			m_weight = target;
			m_smoothedUserDeg = targetUserDeg;
			m_suitClearanceScale = cfg.suitClearanceScale;
			m_bodyBulk = cfg.bodyBulk;
			m_initialized = true;
		} else if (m_weight != target ||
		           m_suitClearanceScale != cfg.suitClearanceScale ||
		           m_bodyBulk != cfg.bodyBulk ||
		           m_smoothedUserDeg != targetUserDeg) {
			const float alpha = 1.0f - std::exp(-Math::kLn2 * dt / std::max(0.01f, cfg.blendHalfLifeSec));
			m_weight += (target - m_weight) * alpha;
			m_suitClearanceScale += (cfg.suitClearanceScale - m_suitClearanceScale) * alpha;
			if (std::abs(m_weight - target) < 1e-4f) {
				m_weight = target;
			}
			if (std::abs(m_suitClearanceScale - cfg.suitClearanceScale) < 1e-4f) {
				m_suitClearanceScale = cfg.suitClearanceScale;
			}
			m_bodyBulk += (cfg.bodyBulk - m_bodyBulk) * alpha;
			if (std::abs(m_bodyBulk - cfg.bodyBulk) < 1e-4f) {
				m_bodyBulk = cfg.bodyBulk;
			}
			m_smoothedUserDeg += (targetUserDeg - m_smoothedUserDeg) * alpha;
			if (std::abs(m_smoothedUserDeg - targetUserDeg) < 1e-3f) {
				m_smoothedUserDeg = targetUserDeg;
			}
		}

		float influence = 1.0f;
		if (m_handbackElapsed < m_handbackDuration) {
			m_handbackElapsed += dt;
			influence = Math::QuinticSmoothstep(std::min(m_handbackElapsed / m_handbackDuration, 1.0f));
		}
		// Keep the safety floor and splay knee tied to the outfit and body alone.
		const float clearance = m_weight * m_suitClearanceScale;
		// Hanging arms already clear a heavy body in a spacesuit, so there bulk only widens bent arms.
		const float clothBulk = (1.0f - m_weight) * m_bodyBulk;
		const float bulk = m_weight + clothBulk;
		const float bulkExtraDeg = cfg.extraAbductDeg * (clearance + clothBulk);
		const float bentExtraDeg = cfg.bulkBentAbductDeg * m_bodyBulk;
		const float totalClavLiftDeg = std::clamp(m_smoothedUserDeg * 0.25f, -1.5f, 1.5f) +
		                               cfg.clavicleLiftDeg * clearance;
		// Hanging-arm inward splay compression applies only at Idle/Walk speeds:
		// fade cleanly to 0 above walk speed so a sprinting arm's brief downward backswing never snaps!
		const float walkSpeedGate = 1.0f - Math::Smoothstep(2.1f, 3.2f, std::max(0.0f, speedMps));
		const float bulkSpeedGate = 1.0f - 0.70f * Math::Smoothstep(3.0f, 5.2f, std::max(0.0f, speedMps));
		const float splayRatio = std::clamp(cfg.splayTuckRatio, 0.0f, 0.90f) * walkSpeedGate;
		const float athleticRatio = std::clamp(cfg.athleticSplayRatio, 0.0f, 0.85f) * (1.0f - bulk);

		if (!chain.Valid() ||
		    (splayRatio <= 1e-4f && athleticRatio <= 1e-4f && std::abs(bulkExtraDeg) < 1e-3f &&
		     std::abs(m_smoothedUserDeg) < 1e-3f && std::abs(totalClavLiftDeg) < 1e-3f &&
		     std::abs(m_smoothedBoostDeg[0]) < 1e-3f && std::abs(m_smoothedBoostDeg[1]) < 1e-3f)) {
			return;
		}
		const auto poseSize = ioPose.size();
		if (static_cast<std::size_t>(chain.com) >= poseSize ||
			static_cast<std::size_t>(chain.lForearm) >= poseSize ||
			static_cast<std::size_t>(chain.rForearm) >= poseSize) {
			return;
		}

		// Compute C_Chest current actor-space world rotation along COM -> C_Spine..C_Chest.
		float chestW[4];
		for (int k = 0; k < 4; ++k) chestW[k] = ioPose[static_cast<std::size_t>(chain.com)].rot[k];
		for (int idx : chain.spine) {
			if (idx >= 0 && static_cast<std::size_t>(idx) < poseSize) {
				float nextW[4];
				Math::QuatMul(chestW, ioPose[static_cast<std::size_t>(idx)].rot, nextW);
				for (int k = 0; k < 4; ++k) chestW[k] = nextW[k];
			}
		}

		// Extract chest-local Right (+X), Forward (+Y), Down (-Z) axes in actor space.
		const float invChestBind[4]{
			-chain.chestBindW[0], -chain.chestBindW[1], -chain.chestBindW[2], chain.chestBindW[3]
		};
		float dChest[4];
		Math::QuatMul(chestW, invChestBind, dChest);

		constexpr float kAxisX[3]{ 1.0f, 0.0f, 0.0f };
		constexpr float kAxisY[3]{ 0.0f, 1.0f, 0.0f };
		constexpr float kAxisNegZ[3]{ 0.0f, 0.0f, -1.0f };
		constexpr float kDegToRad = Math::kPi / 180.0f;
		constexpr float kRadToDeg = 180.0f / Math::kPi;
		float cRight[3], cFwd[3], cDown[3];
		Math::QuatRotVec(dChest, kAxisX, cRight);
		Math::QuatRotVec(dChest, kAxisY, cFwd);
		Math::QuatRotVec(dChest, kAxisNegZ, cDown);

		// Arms hang straight down when someone stands with one shoulder lower. Measured from the tilted chest, the arm
		// on that side would seem to stick out and get tucked into the hip.
		const float standing = 1.0f - Math::Smoothstep(0.3f, 1.0f, std::max(0.0f, speedMps));
		const float maxTilt = cfg.maxStandingTiltDeg * kDegToRad;
		const float tilt = standing > 0.0f
			? std::clamp(std::atan2(-cRight[2], -cDown[2]), -maxTilt, maxTilt) * standing
			: 0.0f;
		if (std::abs(tilt) > 1e-6f) {
			float untilt[4], dLevel[4];
			Math::QuatAxisAngle(kAxisY, -tilt, untilt);
			Math::QuatMul(dChest, untilt, dLevel);
			Math::QuatRotVec(dLevel, kAxisX, cRight);
			Math::QuatRotVec(dLevel, kAxisNegZ, cDown);
		}

		const float splayKneeDeg = cfg.splayKneeClothDeg +
		                           (cfg.splayKneeSuitDeg - cfg.splayKneeClothDeg) * bulk;
		const float minSafeDeg = cfg.minSafeAbductDeg +
		                         (cfg.minSafeAbductSuitDeg - cfg.minSafeAbductDeg) * bulk;
		const float smoothSpan = std::max(0.5f, cfg.splaySmoothSpanDeg);
		auto softExcess = [smoothSpan](float x, float knee) noexcept {
			if (x <= knee) {
				return 0.0f;
			}
			const float d = x - knee;
			if (d < smoothSpan) {
				return (d * d) / (2.0f * smoothSpan);
			}
			return d - 0.5f * smoothSpan;
		};

		bool armAlphaReady = false;
		float armAlpha = 1.0f;
		const float maxBoostStepDeg = (dt > 1e-5f)
			? std::max(0.5f, cfg.maxBoostRateDegS * dt)
			: 360.0f;

		const float liftRad = totalClavLiftDeg * kDegToRad * influence;
		const bool hasClavLift = std::abs(liftRad) > 1e-6f;
		float lift[4];
		if (hasClavLift) Math::QuatAxisAngle(cFwd, liftRad, lift);

		const auto applySide = [&](std::size_t sideIdx, int clavIdx, int biIdx, int faIdx, int wrIdx, float sign) noexcept {
			if (static_cast<std::size_t>(clavIdx) >= poseSize ||
				static_cast<std::size_t>(biIdx) >= poseSize ||
				static_cast<std::size_t>(faIdx) >= poseSize) {
				return;
			}
			float clavW[4], biW[4];
			Math::QuatMul(chestW, ioPose[static_cast<std::size_t>(clavIdx)].rot, clavW);
			Math::QuatMul(clavW, ioPose[static_cast<std::size_t>(biIdx)].rot, biW);

			// 1. Subtle signed clavicle lift/relax matching user Arm Carriage + spacesuit pauldrons.
			float newClavW[4]{ clavW[0], clavW[1], clavW[2], clavW[3] };
			if (hasClavLift) {
				// The shoulders rotate by opposite angles around the same forward axis.
				const float qLift[4]{ -sign * lift[0], -sign * lift[1], -sign * lift[2], lift[3] };
				Math::QuatMul(qLift, clavW, newClavW);
				const float invChestW[4]{ -chestW[0], -chestW[1], -chestW[2], chestW[3] };
				Math::QuatMul(invChestW, newClavW, ioPose[static_cast<std::size_t>(clavIdx)].rot);
			}

			// 2. Measure current upper-arm abduction in chest space from actual live Forearm offset.
			float uRaw[3];
			Math::QuatRotVec(biW, ioPose[static_cast<std::size_t>(faIdx)].pos, uRaw);
			const float uLen = std::sqrt(uRaw[0] * uRaw[0] + uRaw[1] * uRaw[1] + uRaw[2] * uRaw[2]);
			if (uLen < 1e-4f) {
				return;
			}
			const float invLen = 1.0f / uLen;
			const float u[3]{ uRaw[0] * invLen, uRaw[1] * invLen, uRaw[2] * invLen };

			const float uOut = sign * (u[0] * cRight[0] + u[1] * cRight[1] + u[2] * cRight[2]);
			const float uDn = u[0] * cDown[0] + u[1] * cDown[1] + u[2] * cDown[2];
			const float dnGate = Math::Smoothstep(0.15f, 0.60f, uDn);
			const float hangDnGate = Math::Smoothstep(cfg.hangUdnLo, cfg.hangUdnHi, uDn);
			// When both gates close the target is zero. Still advance smoothing
			// and apply any remaining correction while the weapon comes up.
			const bool raised = dnGate == 0.0f && hangDnGate == 0.0f;
			const float abdDeg = raised ? 0.0f : std::atan2(uOut, std::max(1e-4f, uDn)) * kRadToDeg;

			// Measure elbow flexion when splay tuck, athletic carriage, or spacesuit clearance uses it.
			float elbowGate = 1.0f;
			const bool needElbowGate =
				(splayRatio > 1e-4f) ||
				(athleticRatio > 1e-4f && dnGate > 1e-4f) ||
				(dnGate > 1e-4f && (std::abs(bulkExtraDeg) > 1e-4f || bulk > 0.01f));
			if (!raised && needElbowGate && wrIdx >= 0 && static_cast<std::size_t>(wrIdx) < poseSize) {
				float faW[4], faRaw[3];
				Math::QuatMul(biW, ioPose[static_cast<std::size_t>(faIdx)].rot, faW);
				Math::QuatRotVec(faW, ioPose[static_cast<std::size_t>(wrIdx)].pos, faRaw);
				const float faLen = std::sqrt(faRaw[0] * faRaw[0] + faRaw[1] * faRaw[1] + faRaw[2] * faRaw[2]);
				if (faLen >= 1e-4f) {
					const float invFa = 1.0f / faLen;
					const float dotUF = std::clamp(
						(u[0] * faRaw[0] + u[1] * faRaw[1] + u[2] * faRaw[2]) * invFa, -1.0f, 1.0f);
					// acos(0.6) < 54 degrees and acos(0.2) > 78 degrees.
					// Skip trig only inside a constant part of the configured ramp.
					const float lo = cfg.hangElbowFlexLoDeg;
					const float hi = cfg.hangElbowFlexHiDeg;
					if (dotUF <= 0.2f && hi <= 78.0f) {
						elbowGate = 0.0f;
					} else if (!(dotUF >= 0.6f && std::min(lo, hi) >= 54.0f)) {
						elbowGate = 1.0f - Math::Smoothstep(lo, hi, std::acos(dotUF) * kRadToDeg);
					}
				}
			}

			// 2a. Spacesuit and heavy-body hip clearance (fades out cleanly by 27 deg and on bent Run/Sprint elbows).
			const float bulkTaper = 1.0f - Math::Smoothstep(cfg.suitTaperLoDeg, cfg.suitTaperHiDeg, abdDeg);
			const float bulkBoostDeg = bulkExtraDeg * bulkTaper * dnGate * elbowGate * bulkSpeedGate;

			// 2b. Hanging-arm wide-splay soft compression (gates to 0 on bent Run/Sprint arms & raised gestures),
			//     complemented smoothly by optional clothing-only athletic carriage compression on bent/running arms.
			const float hangGate = hangDnGate * elbowGate;
			float splayTuckDeg = 0.0f;
			if (splayRatio > 1e-4f && hangGate > 1e-4f) {
				splayTuckDeg = -splayRatio * softExcess(abdDeg + bulkBoostDeg, splayKneeDeg) * hangGate;
			}
			if (athleticRatio > 1e-4f && dnGate > 1e-4f) {
				const float athleticGate = dnGate * (1.0f - walkSpeedGate * hangGate);
				if (athleticGate > 1e-4f) {
					splayTuckDeg -= athleticRatio * softExcess(abdDeg, cfg.athleticSplayKneeDeg) * athleticGate;
				}
			}

			// 2c. Bent arms swing in front of the belly, so a heavy body needs them wider at any angle.
			const float bentBoostDeg = bentExtraDeg * dnGate * (1.0f - elbowGate);

			// 2d. Signed user ArmCarriageDeg adjustment.
			const float userTaper = 1.0f - Math::Smoothstep(cfg.taperLoDeg, cfg.taperHiDeg, abdDeg);
			const float userBoostDeg = m_smoothedUserDeg * userTaper * dnGate;

			float targetBoostDeg = bulkBoostDeg + bentBoostDeg + splayTuckDeg + userBoostDeg;
			if (targetBoostDeg < 0.0f) {
				const float maxInward = std::max(0.0f, abdDeg - minSafeDeg);
				targetBoostDeg = -std::min(-targetBoostDeg, maxInward);
			}
			if (bulk > 0.01f && dnGate > 1e-4f && elbowGate > 1e-4f) {
				// Ensure narrow hanging arms in bulky spacesuits and on heavy bodies stay at/above minSafeAbductSuitDeg.
				const float floorDeficit = std::max(0.0f, cfg.minSafeAbductSuitDeg - (abdDeg + targetBoostDeg));
				targetBoostDeg += floorDeficit * bulk * dnGate * elbowGate * bulkSpeedGate;
			}
			if (!m_armInit[sideIdx]) {
				m_smoothedBoostDeg[sideIdx] = targetBoostDeg;
				m_armInit[sideIdx] = true;
			} else if (targetBoostDeg != m_smoothedBoostDeg[sideIdx]) {
				if (!armAlphaReady) {
					armAlpha = (dt > 1e-5f)
						? (1.0f - std::exp(-Math::kLn2 * dt / std::max(0.01f, cfg.perArmHalfLifeSec)))
						: 1.0f;
					armAlphaReady = true;
				}
				const float rawDelta = (targetBoostDeg - m_smoothedBoostDeg[sideIdx]) * armAlpha;
				m_smoothedBoostDeg[sideIdx] += std::clamp(rawDelta, -maxBoostStepDeg, maxBoostStepDeg);
				if (std::abs(m_smoothedBoostDeg[sideIdx]) < 1e-3f && std::abs(targetBoostDeg) < 1e-3f) {
					m_smoothedBoostDeg[sideIdx] = 0.0f;
				}
			}
			const float boostRad = m_smoothedBoostDeg[sideIdx] * kDegToRad * influence;
			const bool hasBoost = std::abs(boostRad) > 1e-6f;
			if (!hasClavLift && !hasBoost) {
				return;
			}

			float newBiW[4]{ biW[0], biW[1], biW[2], biW[3] };
			if (hasBoost) {
				float qAbd[4];
				Math::QuatAxisAngle(cFwd, -sign * boostRad, qAbd);
				Math::QuatMul(qAbd, biW, newBiW);
			}

			// Convert final upper-arm world rotation back into newClavW-local frame.
			// Forearm, wrist, and finger local rotations stay unchanged.
			const float invNewClav[4]{ -newClavW[0], -newClavW[1], -newClavW[2], newClavW[3] };
			Math::QuatMul(invNewClav, newBiW, ioPose[static_cast<std::size_t>(biIdx)].rot);
		};

		applySide(0u, chain.lClavicle, chain.lBiceps, chain.lForearm, chain.lWrist, -1.0f);
		applySide(1u, chain.rClavicle, chain.rBiceps, chain.rForearm, chain.rWrist, +1.0f);
	}
}
