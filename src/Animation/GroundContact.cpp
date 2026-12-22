#include "Animation/GroundContact.h"

#include "Animation/StopFootLock.h"
#include "Matching/MotionMatcher.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		// The braking boot of a walk stop already lands where a straight walk swings it. After a
		// turn or a cancelled clip it has to travel there, like any other boot.
		[[nodiscard]] bool StoppingFromStraightWalk(const ClipSelectionState& state) noexcept
		{
			const auto& db = state.ActiveBank().Motion().Database();
			return !state.stackInertializer.IsActive() && std::ranges::all_of(state.blendStack.Slots(), [&](const auto& slot) {
				if (!slot.active || slot.isPrimary) return true;
				const auto* clip = db.FindPlayableClip(slot.clipIndex);
				return clip && clip->gait == Matching::ClipGait::kWalk &&
					(clip->isLoop || (clip->isStart && clip->turnDir == 0));
			});
		}
	}

	void BrakeTracker::Update(float speedMps, float deltaTime) noexcept
	{
		if (m_hasPrev && deltaTime > 1e-4f) {
			const float rawDecel = std::clamp((m_prevSpeedMps - speedMps) / deltaTime, 0.0f, 24.0f);
			m_decelMps2 += (rawDecel - m_decelMps2) * Math::ExpAlpha(deltaTime, 0.030f);
		} else {
			m_decelMps2 = 0.0f;
		}
		m_prevSpeedMps = speedMps;
		m_hasPrev = true;
	}

	float ApplyRootTranslation(
		ClipSelectionState&            state,
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled) noexcept
	{
		const auto& airStep = in.airStep;
		const auto& slideStep = in.slideStep;
		const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
		                              activeClip.isStop || activeClip.isMicroStep;
		float offsetM = 0.0f;
		if (in.combatMode) {
			auto combatPosCfg = in.feelCfg.offsetRoot;
			combatPosCfg.maxPosOffsetTurnM = 0.12f;
			combatPosCfg.maxPosOffsetNormalM = 0.07f;
			combatPosCfg.maxPosOffsetIdleM = 0.03f;
			combatPosCfg.posAccumulateHalfLifeSec = 0.10f;
			combatPosCfg.posInterpolateHalfLifeSec = 0.065f;
			combatPosCfg.posIdleStopHalfLifeSec = 0.055f;

			const bool adsOrAir = airStep.isAirbornePose || slideStep.isSlidingPose || query.walkMode || activeClip.isStandTurn;
			const float speedGapMps = std::abs(query.actualSpeedXY - sampled.effectiveRootSpeed);
			const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.45f;
			const bool activeStopBrake = (activeClip.isStop || activeClip.isMicroStep) && query.actualSpeedXY >= 0.20f;
			const bool accumulatePosOffset = !adsOrAir && !airStep.isLandingPose && !slideStep.isExitingPose && (
				activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart ||
				activeStopBrake || activeClip.isTransition ||
				(speedGapMps > speedGapThresh && query.actualSpeedXY > 0.35f));
			const bool allowWidePosOffset = !adsOrAir && !airStep.isLandingPose && !slideStep.isExitingPose && (
				activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart || activeStopBrake);
			offsetM = state.offsetRoot.UpdateTranslation(
				in.capsulePos.x, in.capsulePos.y,
				adsOrAir ? 0.0f : sampled.effectiveRootSpeed, 1.0f,
				accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
				allowWidePosOffset, in.deltaTime, combatPosCfg,
				adsOrAir || isIdleOrStopping || airStep.isLandingPose || slideStep.isExitingPose);
		} else if (airStep.isAirbornePose || slideStep.isSlidingPose) {
			offsetM = state.offsetRoot.UpdateTranslation(
				in.capsulePos.x, in.capsulePos.y,
				0.0f, 1.0f,
				OffsetRootMode::kInterpolate,
				false, in.deltaTime, in.feelCfg.offsetRoot,
				/*isIdleOrStopping=*/true);
		} else {
			const float translationSpeed = Matching::MotionMatcher::GetGroundedLimits(activeClip, query, false)
				.TranslationSpeed(sampled.effectiveRootSpeed, query.actualSpeedXY);
			const float speedGapMps = std::abs(query.actualSpeedXY - translationSpeed);
			const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.35f;
			const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
			const bool stoppingDecel = !sampled.hasMoveInput && query.desiredSpeedXY < 0.15f && !activeClip.isMicroStep;
			const bool activeMicroBrake = activeClip.isMicroStep && query.actualSpeedXY >= 0.20f;
			const bool isMovingLand = airStep.isLandingPose && activeClip.jumpTargetGait >= 1u;
			const bool movingLandSettle = isMovingLand && (airStep.landingElapsedSec >= 0.06f);
			const bool accumulatePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop &&
				!slideStep.isExitingPose && (!airStep.isLandingPose || movingLandSettle) && (
				sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart ||
				activeMicroBrake || activeClip.isTransition || movingLandSettle ||
				(speedGapMps > speedGapThresh && query.actualSpeedXY > 0.25f));
			const bool allowWidePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop &&
				!airStep.isLandingPose && !slideStep.isExitingPose && (
				sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart || activeMicroBrake);
			auto posOffCfg = in.feelCfg.offsetRoot;
			if (in.lowerBodyOnly) {
				posOffCfg.maxPosOffsetTurnM = std::min(posOffCfg.maxPosOffsetTurnM, 0.16f);
				posOffCfg.maxPosOffsetNormalM = std::min(posOffCfg.maxPosOffsetNormalM, 0.10f);
				posOffCfg.maxPosOffsetIdleM = std::min(posOffCfg.maxPosOffsetIdleM, 0.05f);
			}
			offsetM = state.offsetRoot.UpdateTranslation(
				in.capsulePos.x, in.capsulePos.y,
				translationSpeed, 1.0f,
				accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
				allowWidePosOffset, in.deltaTime, posOffCfg,
				isIdleOrStopping || stoppingDecel || slideStep.isExitingPose || (airStep.isLandingPose && !isMovingLand));
		}
		state.offsetRoot.ApplyTranslationToPose(state.displayedPose, static_cast<int>(state.comOzzIndex), in.headingRad);
		return offsetM;
	}

	FootLockController::Config MakeFootLockConfig(
		const ClipSelectionState&      state,
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled) noexcept
	{
		const auto& airStep = in.airStep;
		const auto& slideStep = in.slideStep;
		const auto& db = state.ActiveBank().Motion().Database();
		const bool isIdleClip = (activeClip.gait == Matching::ClipGait::kIdle);
		const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
		FootLockController::Config cfg{};
		cfg.pelvisDynamicsScale = in.feelCfg.pelvisDynamicsScale;
		if (!in.combatMode && (activeClip.isStop || isIdleClip)) {
			ConfigureStopRecovery(cfg, db, state.blendStack, query);
		}
		const auto limits = Matching::MotionMatcher::GetGroundedLimits(activeClip, query, in.combatMode);
		cfg.maxStrideScale = limits.maxStrideScale;
		cfg.followToeRoll = limits.followToeRoll;
		if (!in.combatMode && !in.lowerBodyOnly && !airStep.ownsPose && !query.slopeState &&
		    query.sprintHeld && activeClip.gait == Matching::ClipGait::kSprint &&
		    (activeClip.RequiresGroundSelector() || (activeClip.isLoop && state.blendStack.ActiveCount() > 1))) {
			const auto& curve = state.ActiveBank().sprintCurve;
			for (const auto& slot : state.blendStack.Slots()) {
				if (!slot.active || slot.weight <= 0.f || !curve.Diamond(slot.clipIndex)) continue;
				ConfigureCrossoverContact(cfg, db, activeClip, state.localTimeSec);
				break;
			}
		}
		cfg.isCrouching = in.isSneaking;
		cfg.rapidDescentBlend = Math::Smoothstep(1.6f, 3.6f, -airStep.verticalVelMps);
		cfg.clampAnkleFloor = airStep.isLandingPose;
		cfg.minAnkleFloorZ = 0.095f;

		if (isTurn180 || activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
		    activeClip.isStop ||
		    (airStep.isLandingPose && activeClip.jumpTargetGait == 0u)) {
			cfg.minStrideScale = 1.0f;
			cfg.maxStrideScale = 1.0f;
		} else if (airStep.isLandingPose) {
			cfg.minStrideScale = 0.55f;
			cfg.maxStrideScale = 1.18f;
		} else if (slideStep.isExitingPose) {
			cfg.minStrideScale = 0.65f;
			cfg.maxStrideScale = 1.15f;
		} else if (activeClip.isMicroStep || activeClip.isStanceTransition ||
		           activeClip.gait == Matching::ClipGait::kIdle ||
		           activeClip.gait == Matching::ClipGait::kStandTurn) {
			cfg.maxStrideScale = 1.0f;
		}

		const bool turningInPlace = activeClip.isStandTurn ||
		                            (!activeClip.isStop && !in.combatMode && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
		                             std::abs(query.headingYawRateCw) >= 0.55f);
		const bool idleSettlingOrStill = isIdleClip &&
		                                 (state.blendStack.ActiveCount() > 1u || state.stackInertializer.IsActive() ||
		                                  query.actualSpeedXY < 0.08f);
		if (activeClip.isIdleBreak || activeClip.isStanceTransition || turningInPlace ||
		    state.inertializer.IsActive() || idleSettlingOrStill) {
			cfg.lockStrength = 0.0f;
		} else if (airStep.isLandingPose) {
			cfg.lockStrength = (activeClip.jumpTargetGait == 0u)
				? std::clamp((airStep.landingElapsedSec - 0.025f) / 0.055f, 0.0f, 1.0f)
				: std::clamp((airStep.landingElapsedSec - 0.06f) / 0.08f, 0.0f, 1.0f);
		} else if (slideStep.isExitingPose) {
			cfg.lockStrength = std::clamp((slideStep.exitElapsedSec - 0.08f) / 0.10f, 0.0f, 1.0f);
		} else if (activeClip.isStop) {
			const auto* primSlot = state.blendStack.PrimarySlot();
			ConfigureStopFootLock(cfg, db, activeClip, query, state.localTimeSec, primSlot ? primSlot->weight : 1.0f,
				state.stopRotation.plan.SprintPivot());
		} else if (activeClip.isMicroStep || activeClip.isTurn || activeClip.isPivot || activeClip.isBoxCut) {
			ConfigurePivotFootLock(cfg, activeClip, query);
			if (isTurn180 && !in.combatMode && !in.lowerBodyOnly) {
				ConfigureSteeredPivot(cfg, db, activeClip, query, state.blendStack);
			}
		}
		const bool walking = query.walkMode || query.walkSupport >= 0;
		const bool blending = state.blendStack.ActiveCount() > 1u || state.stackInertializer.IsActive();
		// The body rarely faces where a recorded turn or start expects, so its support boot ends up
		// out of reach during the push-off. Step off early instead of sliding back under the hips.
		const bool pushingOff = activeClip.isTurn || activeClip.isStart;
		if ((blending || pushingOff) && !in.combatMode && !in.lowerBodyOnly && !airStep.ownsPose && !slideStep.isExitingPose &&
		    !query.slopeState) {
			cfg.swingClearance = walking || in.isSneaking ? kLowStepClearanceM : kMovingBootClearanceM;
			if (walking && !in.isSneaking && StoppingFromStraightWalk(state)) cfg.unliftedFoot = activeClip.walkSupport;
		}
		if (!in.combatMode && !in.lowerBodyOnly && !airStep.isLandingPose && !slideStep.isExitingPose && !turningInPlace) {
			ConfigureWalkStop(cfg, db, activeClip, query, state.localTimeSec);
		}
		return cfg;
	}

	RigMath::Vec3 StrideDirection(
		const ClipSelectionState&      state,
		float                          headingRad,
		const Matching::QueryFeatures& query,
		float                          offsetRootCw) noexcept
	{
		RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
		const float velBlend = Math::Smoothstep(0.25f, 0.85f, query.actualSpeedXY);
		if (velBlend > 1e-4f) {
			float vLx = 0.0f, vLy = 1.0f;
			Math::WorldDeltaToActorLocal(
				state.trajectory.SmoothedVelX(), state.trajectory.SmoothedVelY(),
				headingRad, vLx, vLy);
			const float vLen = Math::FastHypot(vLx, vLy);
			if (vLen > 1e-4f) {
				vLx /= vLen;
				vLy /= vLen;
				if (vLx * strideDirLocal.x + vLy * strideDirLocal.y < 0.0f) {
					vLx = -vLx;
					vLy = -vLy;
				}
				strideDirLocal.x += (vLx - strideDirLocal.x) * velBlend;
				strideDirLocal.y += (vLy - strideDirLocal.y) * velBlend;
			}
		}
		const float strideDirLen = Math::FastHypot(strideDirLocal.x, strideDirLocal.y);
		return (strideDirLen > 1e-4f)
			? RigMath::Vec3{ strideDirLocal.x / strideDirLen, strideDirLocal.y / strideDirLen, 0.0f }
			: RigMath::Vec3{ 0.0f, 1.0f, 0.0f };
	}

	PelvisDynamicsInput MakePelvisInput(
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled,
		float                          brakeDecelMps2) noexcept
	{
		const auto& airStep = in.airStep;
		return {
			.enabled = true,
			.gravityScaleG = airStep.effectiveGravityG,
			.justTouchedDown = airStep.justTouchedDown,
			.isLandingPose = airStep.isLandingPose,
			.impactSpeedMps = airStep.peakImpactSpeedMps,
			.isHeavyLanding = airStep.isHeavyLanding,
			.inReversalBrake = sampled.effectiveReversal || (activeClip.isTurn && activeClip.isTurn180) || activeClip.isPivot,
			.isStopping = activeClip.isStop || activeClip.isMicroStep ||
				(!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f),
			.forwardDecelMps2 = brakeDecelMps2,
			.isCrouching = in.isSneaking,
			.isCombatLowerOnly = in.lowerBodyOnly,
			.wearingSpacesuit = in.wearingSpacesuit,
		};
	}
}
