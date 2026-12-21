#include "Animation/LocomotionDriverInternal.h"

#include "API/CharacterBus.h"
#include "Animation/StopFootLock.h"
#include "Audio/FootstepAudioBridge.h"
#include "Matching/MotionMatcher.h"
#include "Movement/DirectionalController.h"
#include "Telemetry/RuntimeProfiler.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Impl = LocomotionDriver::Impl;
		using PosePassInput = Impl::PosePassInput;
		using SampledFrame = Impl::SampledFrame;

		// Syncs live non-COM local translations, calibrates leg height scale once per rig,
		// captures kPostBlend trace, and returns applied touchdown penetration compensation.
		[[nodiscard]] float SyncLiveBoneTranslationsAndHeightScale(
			Impl&                self,
			const PosePassInput& pass) noexcept
		{
			const float* const localBuf = pass.localBuf;
			for (const auto& b : self.binding.bones) {
				if (!b.writeTranslation && b.ozzIndex < self.displayedPose.size()) {
					const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
					auto& dst = self.displayedPose[b.ozzIndex];
					dst.pos[0] = slot[12];
					dst.pos[1] = slot[13];
					dst.pos[2] = slot[14];
				}
			}

			if (!self.heightScaleComputed && self.leftLegChain.Valid() && self.comOzzIndex < self.displayedPose.size()) {
				const float liveSpan = Impl::MeasureLegSpan(self.displayedPose, self.leftLegChain);
				if (self.restLegSpan > 0.2f && liveSpan > 0.2f) {
					self.liveHeightScale = std::clamp(liveSpan / self.restLegSpan, 0.85f, 1.15f);
					self.heightScaleComputed = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
					if (!self.loggedLegCalib) {
						self.loggedLegCalib = true;
						REX::INFO("[PoseDiag] Leg span calibration: live={:.4f}m rest={:.4f}m -> heightScale={:.4f}",
							liveSpan, self.restLegSpan, self.liveHeightScale);
					}
#endif
				}
			}
			if (self.comOzzIndex < self.displayedPose.size() && std::abs(self.liveHeightScale - 1.0f) > 0.002f) {
				constexpr float kSfAnkleZ = 0.1154f;
				auto& com = self.displayedPose[self.comOzzIndex];
				com.pos[0] *= self.liveHeightScale;
				com.pos[1] *= self.liveHeightScale;
				com.pos[2] = kSfAnkleZ + (com.pos[2] - kSfAnkleZ) * self.liveHeightScale;
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			self.CaptureBoneTraceStage(pass.ctx.boneTrace, Telemetry::BoneTraceStage::kPostBlend);
#endif
			float appliedPenCompM = 0.0f;
			if (self.comOzzIndex < self.displayedPose.size() &&
			    pass.airStep.isLandingPose &&
			    pass.airStep.landingElapsedSec < 0.08f &&
			    pass.impactPenetrationM > 0.005f) {
				const float penFade = 1.0f - std::clamp((pass.airStep.landingElapsedSec - 0.03f) / 0.05f, 0.0f, 1.0f);
				appliedPenCompM = std::clamp(pass.impactPenetrationM, 0.0f, 0.15f) * penFade;
				self.displayedPose[self.comOzzIndex].pos[2] += appliedPenCompM;
			}
			return appliedPenCompM;
		}

		void ApplyRootPoseAndTranslationWarp(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled,
			float&                         outOffsetRootCw,
			float&                         outPostVisualHeading,
			float&                         outOffsetRootPosM) noexcept
		{
			const auto& ctx = pass.ctx;
			const auto& feelCfg = pass.feelCfg;
			const auto& airStep = pass.airStep;
			const auto& slideStep = pass.slideStep;
			const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
			                              activeClip.isStop || activeClip.isMicroStep;

			// Clamp world pelvis yaw including authored hip lag so 135/180 turns cannot over-twist the spine.
			outOffsetRootCw = sampled.offsetRootCw;
			const bool combatSnapAlign = pass.combatMode && Movement::Directional::IsCombatSnapAlignActive();
			if (pass.combatMode && !combatSnapAlign && !sampled.entering && !sampled.combatFreeOrbit &&
			    !airStep.ownsPose && !slideStep.ownsPose && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
			    !activeClip.isStop && !activeClip.isMicroStep && self.ActiveBank().hasIdleHipsRef &&
			    self.waistBridge.com >= 0 && self.waistBridge.hips >= 0 &&
			    static_cast<std::size_t>(self.waistBridge.com) < self.displayedPose.size() &&
			    static_cast<std::size_t>(self.waistBridge.hips) < self.displayedPose.size()) {
				const float* idleHipsRef = ctx.isSneaking
					? self.ActiveBank().crouchIdleHipsActorRef
					: self.ActiveBank().standIdleHipsActorRef;
				const float clipHipsYawCw = ComputeClipHipsYawDeltaCw(
					self.displayedPose[static_cast<std::size_t>(self.waistBridge.com)].rot,
					self.displayedPose[static_cast<std::size_t>(self.waistBridge.hips)].rot,
					idleHipsRef);
				const float pelvisRefYaw = (ctx.weaponState != 0u && ctx.isWeaponLowered)
					? ctx.headingRad
					: ctx.cameraYawRad;
				outOffsetRootCw = self.offsetRoot.ClampCombatPelvisTwist(
					ctx.headingRad, pelvisRefYaw, clipHipsYawCw, /*maxPelvisTwistRad=*/0.84f);
			}
			outPostVisualHeading = self.offsetRoot.VisualWorldHeading(ctx.headingRad);

			if (self.comOzzIndex < self.displayedPose.size()) {
				SlideController::ApplySlopePitchToPose(self.displayedPose, self.comOzzIndex, slideStep.slopePitchRad);
				self.offsetRoot.ApplyToPose(self.displayedPose, static_cast<int>(self.comOzzIndex));
			}

			outOffsetRootPosM = 0.0f;
			if (pass.combatMode) {
				auto combatPosCfg = feelCfg.offsetRoot;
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
				outOffsetRootPosM = self.offsetRoot.UpdateTranslation(
					ctx.capsulePos.x, ctx.capsulePos.y,
					adsOrAir ? 0.0f : sampled.effectiveRootSpeed, 1.0f,
					accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					allowWidePosOffset, pass.deltaTime, combatPosCfg,
					adsOrAir || isIdleOrStopping || airStep.isLandingPose || slideStep.isExitingPose);
				if (self.comOzzIndex < self.displayedPose.size() && outOffsetRootPosM > 1e-4f) {
					self.offsetRoot.ApplyTranslationToPose(self.displayedPose, static_cast<int>(self.comOzzIndex), ctx.headingRad);
				}
				return;
			}

			if (airStep.isAirbornePose || slideStep.isSlidingPose) {
				outOffsetRootPosM = self.offsetRoot.UpdateTranslation(
					ctx.capsulePos.x, ctx.capsulePos.y,
					0.0f, 1.0f,
					OffsetRootMode::kInterpolate,
					false, pass.deltaTime, feelCfg.offsetRoot,
					/*isIdleOrStopping=*/true);
				if (self.comOzzIndex < self.displayedPose.size() && outOffsetRootPosM > 1e-4f) {
					self.offsetRoot.ApplyTranslationToPose(self.displayedPose, static_cast<int>(self.comOzzIndex), ctx.headingRad);
				}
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
				auto posOffCfg = feelCfg.offsetRoot;
				if (pass.lowerBodyOnly) {
					posOffCfg.maxPosOffsetTurnM = std::min(posOffCfg.maxPosOffsetTurnM, 0.16f);
					posOffCfg.maxPosOffsetNormalM = std::min(posOffCfg.maxPosOffsetNormalM, 0.10f);
					posOffCfg.maxPosOffsetIdleM = std::min(posOffCfg.maxPosOffsetIdleM, 0.05f);
				}
				outOffsetRootPosM = self.offsetRoot.UpdateTranslation(
					ctx.capsulePos.x, ctx.capsulePos.y,
					translationSpeed, 1.0f,
					accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					allowWidePosOffset, pass.deltaTime, posOffCfg,
					isIdleOrStopping || stoppingDecel || slideStep.isExitingPose || (airStep.isLandingPose && !isMovingLand));
				if (self.comOzzIndex < self.displayedPose.size()) {
					self.offsetRoot.ApplyTranslationToPose(self.displayedPose, static_cast<int>(self.comOzzIndex), ctx.headingRad);
				}
			}
		}

		void ApplyAdditiveLeansAndLook(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled,
			float                          postVisualHeading) noexcept
		{
			if (pass.combatMode) return;
			if (pass.lowerBodyOnly) {
				self.leanAndLook.Reset();
				return;
			}
			const auto& ctx = pass.ctx;
			auto leanCfg = pass.feelCfg.leanAndLook;
			const bool leaseYieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
			if (leaseYieldHeadNeck) {
				leanCfg.maxLookYawRad = 0.0f;
				leanCfg.maxLookPitchUpRad = 0.0f;
				leanCfg.maxLookPitchDownRad = 0.0f;
				leanCfg.lookPitchGain = 0.0f;
			}
			if (ctx.isSneaking) {
				constexpr float kCrouchLeanScale = 0.25f;
				leanCfg.maxBankRollRad *= kCrouchLeanScale;
				leanCfg.maxAccelPitchRad *= kCrouchLeanScale;
				leanCfg.maxBrakePitchRad *= kCrouchLeanScale;
				leanCfg.mocapLatBaseGain *= kCrouchLeanScale;
				leanCfg.mocapLatSpeedGain *= kCrouchLeanScale;
				leanCfg.mocapLonAccelGain *= kCrouchLeanScale;
			}
			float leanWeight = std::clamp(1.0f - sampled.disableAdditiveLeans, 0.0f, 1.0f);
			leanWeight *= 1.0f - self.wall.Brace();
			if (pass.airStep.isAirbornePose || pass.slideStep.isSlidingPose) {
				leanWeight = 0.0f;
			} else if (pass.airStep.isLandingPose || pass.slideStep.isExitingPose) {
				leanWeight *= 0.35f;
			} else if (activeClip.isStop || activeClip.isMicroStep ||
			           (!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f)) {
				leanWeight = 0.0f;
			} else if (activeClip.isArcLoop) {
				leanWeight *= 0.40f;
			} else if (activeClip.isTurn) {
				const float turnFloor = activeClip.isTurn180 ? 0.15f : 0.25f;
				const float turnCap = turnFloor + (1.0f - turnFloor) * std::clamp(sampled.enableWarping, 0.0f, 1.0f);
				leanWeight = std::min(leanWeight, turnCap);
			}
			const float postDesiredWorldYaw = sampled.hasMoveInput ? sampled.desiredWorldYaw : postVisualHeading;
			const float aoWeight = leaseYieldHeadNeck
				? 0.0f
				: (pass.slideStep.isSlidingPose ? 0.35f : (pass.airStep.isAirbornePose ? 0.45f : 1.0f));

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAdditiveLeanAndLook);
			const bool lookTargetAllowed =
				!pass.combatMode && !pass.lowerBodyOnly &&
				!leaseYieldHeadNeck && !leaseYieldUpper &&
				!ctx.isScannerOpen &&
				!self.curInteractYield.animObjHeld &&
				!self.curInteractYield.powerCastHeld;
			API::ResolvedLookTarget lookOut{};
			if (lookTargetAllowed) {
				const auto busLook = API::CharacterBus::GetSingleton().QueryLookTarget();
				if (busLook.active) {
					const float capPos[3]{ ctx.capsulePos.x, ctx.capsulePos.y, ctx.capsulePos.z };
					lookOut = API::ResolveLookTarget(busLook, capPos, ctx.isSneaking, postVisualHeading);
				}
			}

			self.leanAndLook.UpdateAndApply(
				self.displayedPose, self.upperBodyChain, postVisualHeading,
				self.trajectory.SmoothedVelX(), self.trajectory.SmoothedVelY(),
				ctx.cameraYawRad, ctx.cameraPitchRad, postDesiredWorldYaw,
				sampled.hasMoveInput, pass.deltaTime, leanCfg,
				self.leanLib.IsReady() ? &self.leanLib : nullptr,
				leanWeight,
				self.aimOffsetLib.IsReady() ? &self.aimOffsetLib : nullptr,
				ctx.isSneaking,
				aoWeight,
				lookOut.active,
				lookOut.yawDeg,
				lookOut.pitchDeg,
				lookOut.weight);
		}

		void ComputeSlopeClipWeights(
			const BlendStack&               blendStack,
			const Matching::MotionDatabase& db,
			const Matching::ClipEntry&      activeClip,
			float&                          outSlopeW,
			float&                          outUphillW,
			float&                          outDownhillW) noexcept
		{
			outSlopeW = 0.0f;
			outUphillW = 0.0f;
			outDownhillW = 0.0f;
			if (!blendStack.Empty()) {
				for (const auto& sl : blendStack.Slots()) {
					if (!sl.active || sl.weight <= 1e-4f) continue;
					if (sl.clipIndex >= 0 && static_cast<std::size_t>(sl.clipIndex) < db.clips.size()) {
						const std::int8_t sDir = db.clips[static_cast<std::size_t>(sl.clipIndex)].slopeDir;
						if (sDir != 0) {
							outSlopeW += sl.weight;
							if (sDir > 0) outUphillW += sl.weight;
							else outDownhillW += sl.weight;
						}
					}
				}
				outSlopeW = std::clamp(outSlopeW, 0.0f, 1.0f);
				outUphillW = std::clamp(outUphillW, 0.0f, 1.0f);
				outDownhillW = std::clamp(outDownhillW, 0.0f, 1.0f);
			} else {
				outSlopeW = (activeClip.slopeDir != 0) ? 1.0f : 0.0f;
				outUphillW = (activeClip.slopeDir > 0) ? 1.0f : 0.0f;
				outDownhillW = (activeClip.slopeDir < 0) ? 1.0f : 0.0f;
			}
		}

		void ApplyBodyDynamicsAndArmClearance(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			float                          postVisualHeading,
			float                          offsetRootCw,
			float                          uphillSlopeClipWeight,
			GroundedBodyDynamicsOutput&    outGbd) noexcept
		{
			const auto& ctx = pass.ctx;
			const auto& feelCfg = pass.feelCfg;
			const auto& airStep = pass.airStep;
			const auto& slideStep = pass.slideStep;
			const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;

			outGbd = {};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverGroundedBodyDyn);
				const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool externalUpperYield = leaseYieldUpper ||
				                                self.curInteractYield.animObjHeld ||
				                                self.curInteractYield.powerCastHeld;

				GroundedBodyDynamicsInput gbdIn{};
				gbdIn.dt = pass.deltaTime;
				gbdIn.groundedActive = !pass.lowerBodyOnly && !externalUpperYield && !airStep.isAirbornePose && !slideStep.isSlidingPose;
				gbdIn.airbornePose = airStep.isAirbornePose;
				gbdIn.isLandingPose = airStep.isLandingPose;
				gbdIn.speedXY = query.actualSpeedXY;
				gbdIn.velX = self.trajectory.SmoothedVelX();
				gbdIn.velY = self.trajectory.SmoothedVelY();
				gbdIn.visualWorldHeadingRad = postVisualHeading;
				gbdIn.offsetRootYawCw = offsetRootCw;
				gbdIn.isSprinting = query.sprintHeld || ctx.isSprinting;
				gbdIn.isSneaking = ctx.isSneaking;
				gbdIn.isTurn180 = activeClip.isTurn && activeClip.isTurn180;
				gbdIn.isSlopeClip = (activeClip.slopeDir != 0);
				gbdIn.uphillSlopeClipWeight = uphillSlopeClipWeight;
				gbdIn.travelSlopeRad = self.slopeEstimator.SmoothedSlopeRad();
				gbdIn.hasGroundNormal = self.hasLastGroundNormal;
				gbdIn.groundNormalWorld[0] = self.lastGroundNormalWorld.x;
				gbdIn.groundNormalWorld[1] = self.lastGroundNormalWorld.y;
				gbdIn.groundNormalWorld[2] = self.lastGroundNormalWorld.z;

				outGbd = self.groundedDynamics.Update(gbdIn, feelCfg.bodyDynamics);
				if (gbdIn.groundedActive && !airStep.ownsPose && !slideStep.ownsPose && self.wall.Brace() > 0.0f) {
					self.wall.ApplyPosture(postVisualHeading, outGbd.postureFwdPitchRad, outGbd.crossSlopeRollRad);
					outGbd.blendAlpha = std::max(outGbd.blendAlpha, self.wall.Brace());
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				self.secondaryDbg = {};
				self.secondaryDbg.isMicroStep = activeClip.isMicroStep;
				self.secondaryDbg.wallBrace = self.wall.Brace();
				self.secondaryDbg.wallBlocked = self.wall.Blocked();
#endif
				if (!pass.lowerBodyOnly && !externalUpperYield && outGbd.IsNonZero()) {
					GroundedBodyDynamicsController::ApplyToPose(
						self.displayedPose, self.groundedBodyChain, outGbd, yieldHeadNeck, feelCfg.bodyDynamics);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					self.secondaryDbg.posturePitchDeg = outGbd.postureFwdPitchRad * Math::kRadToDeg;
					self.secondaryDbg.slopeRollDeg = outGbd.crossSlopeRollRad * Math::kRadToDeg;
#endif
				}
			}

			if (!pass.lowerBodyOnly) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverArmClearance);
				ArmClearanceController::Config armCfg{};
				armCfg.userAbductDeg = feelCfg.armCarriageDeg;
				armCfg.suitClearanceScale = feelCfg.suitClearanceScale;
				self.armClearance.UpdateAndApply(self.displayedPose, self.armClearanceChain, ctx.isWearingSpacesuit, pass.deltaTime, armCfg, query.actualSpeedXY);
				if (!airStep.ownsPose && !slideStep.ownsPose) {
					self.wall.ApplyArms(self.displayedPose, self.armClearanceChain, ctx.headingRad, ctx.isWearingSpacesuit);
				}
			}

			// Fade aerial banking and leg trail out at touchdown before foot IK.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAerialBodyDyn);
				AerialDynamicsInput airDynIn{};
				airDynIn.mode = airStep.isAirbornePose ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				airDynIn.dt = pass.deltaTime;
				airDynIn.headingRad = pass.combatMode ? ctx.headingRad : postVisualHeading;
				airDynIn.cameraYawRad = ctx.cameraYawRad;
				airDynIn.cameraPitchRad = ctx.cameraPitchRad;
				airDynIn.velX = self.trajectory.SmoothedVelX();
				airDynIn.velY = self.trajectory.SmoothedVelY();
				airDynIn.velZ = airStep.verticalVelMps;
				airDynIn.gravityScaleG = airStep.effectiveGravityG;
				airDynIn.combatLowerOnly = pass.lowerBodyOnly;
				airDynIn.yieldHeadNeck = yieldHeadNeck;
				airDynIn.wearingSpacesuit = ctx.isWearingSpacesuit;
				const AerialDynamicsOutput airDynOut = self.aerialDynamics.Update(airDynIn);
				if (airDynOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(
						self.displayedPose, self.aerialChain, airDynOut,
						/*combatLowerOnly=*/pass.lowerBodyOnly,
						yieldHeadNeck,
						/*applyLegTrail=*/airStep.isAirbornePose,
						/*applyAdditiveGaze=*/false);
				}
			}
		}

		[[nodiscard]] TerrainInput ProbeFootTerrain(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const SampledFrame&            sampled,
			const LegFkSnapshot&           preL,
			const LegFkSnapshot&           preR,
			const RigMath::Vec3&           unitStrideLocal,
			float                          appliedPenCompM) noexcept
		{
			TerrainInput terrain{};
			const auto& ctx = pass.ctx;
			if (!ctx.player) {
				self.footRayCache[0].valid = false;
				self.footRayCache[1].valid = false;
				return terrain;
			}

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTerrainFootRays);
			void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
			if (!physWorld) {
				return terrain;
			}

			const RigMath::Vec3 footWL = RigMath::TransformPoint(ctx.preRoot, preL.footPos);
			const RigMath::Vec3 footWR = RigMath::TransformPoint(ctx.preRoot, preR.footPos);
			auto makeFootProbeW = [&](std::size_t idx, const RigMath::Vec3& footW) noexcept -> RigMath::Vec3 {
				float pinX = 0.0f, pinY = 0.0f;
				if (self.footLock.TryGetLockedFootWorldXY(idx, pinX, pinY)) {
					const float dx = pinX - footW.x;
					const float dy = pinY - footW.y;
					if ((dx * dx + dy * dy) < (0.45f * 0.45f)) {
						return { pinX, pinY, ctx.preRoot.pos.z };
					}
				}
				return { footW.x, footW.y, ctx.preRoot.pos.z };
			};
			const RigMath::Vec3 probeL = makeFootProbeW(0u, footWL);
			const RigMath::Vec3 probeR = makeFootProbeW(1u, footWR);
			const float rayUpL = std::clamp(
				std::max({ 0.50f, preL.footPos.z + 0.28f, self.footLock.FootTerrainZ(0) + 0.45f }),
				0.50f, 0.92f);
			const float rayUpR = std::clamp(
				std::max({ 0.50f, preR.footPos.z + 0.28f, self.footLock.FootTerrainZ(1) + 0.45f }),
				0.50f, 0.92f);
			const bool allowFootRayCache = !pass.airStep.isAirbornePose && !pass.airStep.isLandingPose;
			auto probeFootCached = [&](std::size_t footIdx, const RigMath::Vec3& probeW, float rayUp) noexcept -> TerrainProbeHit {
				auto& entry = self.footRayCache[footIdx];
				if (allowFootRayCache && entry.valid && entry.hit.valid && entry.physWorld == physWorld) {
					const double age = ctx.nowSec - entry.timeSec;
					if (age >= 0.0 && age < 0.12) {
						const float dx = probeW.x - entry.probeWorld.x;
						const float dy = probeW.y - entry.probeWorld.y;
						const float dz = std::abs(probeW.z - entry.probeWorld.z);
						if ((dx * dx + dy * dy) < (0.015f * 0.015f) &&
						    dz < 0.005f &&
						    std::abs(rayUp - entry.rayUp) < 0.04f) {
							return entry.hit;
						}
					}
				}
				const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(ctx.player, physWorld, probeW, rayUp);
				entry.valid = hit.valid;
				entry.physWorld = physWorld;
				entry.timeSec = ctx.nowSec;
				entry.probeWorld = probeW;
				entry.rayUp = rayUp;
				entry.hit = hit;
				return hit;
			};
			TerrainProbeHit hitL = probeFootCached(0u, probeL, rayUpL);
			TerrainProbeHit hitR = probeFootCached(1u, probeR, rayUpR);

			// Forefoot stair-nose look-ahead while climbing so swinging boots clear risers ahead of the ankle ray.
			const bool probeForefootSteps =
				query.actualSpeedXY > 0.45f &&
				!pass.airStep.isAirbornePose && !pass.airStep.isLandingPose &&
				(self.slopeEstimator.SmoothedSlopeRad() > 0.06f ||
				 self.footLock.IsUphillClimbing() ||
				 (hitL.valid && (hitL.groundWorldZ - ctx.preRoot.pos.z) > 0.04f) ||
				 (hitR.valid && (hitR.groundWorldZ - ctx.preRoot.pos.z) > 0.04f));
			if (probeForefootSteps) {
				const RigMath::Vec3 strideDirW = RigMath::Normalize({
					ctx.preRoot.row0.x * unitStrideLocal.x + ctx.preRoot.row1.x * unitStrideLocal.y,
					ctx.preRoot.row0.y * unitStrideLocal.x + ctx.preRoot.row1.y * unitStrideLocal.y,
					0.0f,
				}, { 0.0f, 1.0f, 0.0f });
				auto applyForefootProbe = [&](std::size_t idx, const LegFkSnapshot& pre, float contact, float rayUp, TerrainProbeHit& ioHit) noexcept {
					float dummyX = 0.0f, dummyY = 0.0f;
					if (self.footLock.TryGetLockedFootWorldXY(idx, dummyX, dummyY)) {
						return;
					}
					const float fwd = (pre.footPos.x - pre.hipsPos.x) * unitStrideLocal.x +
					                  (pre.footPos.y - pre.hipsPos.y) * unitStrideLocal.y;
					const float fwdW = Math::Smoothstep(-0.04f, 0.08f, fwd);
					if (fwdW <= 1e-3f) {
						return;
					}
					const float swingW = 1.0f - Math::Smoothstep(0.05f, 0.50f, contact);
					const float lowSwingW = 1.0f - Math::Smoothstep(0.24f, 0.36f, pre.footPos.z);
					const float lookAheadM = 0.065f + 0.060f * (swingW * lowSwingW);
					const RigMath::Vec3 footW = RigMath::TransformPoint(ctx.preRoot, pre.footPos);
					const RigMath::Vec3 toeProbeW{
						footW.x + strideDirW.x * lookAheadM,
						footW.y + strideDirW.y * lookAheadM,
						ctx.preRoot.pos.z,
					};
					const TerrainProbeHit toeHit = StarfieldTerrainProbe::CastFootRay(
						ctx.player, physWorld, toeProbeW, rayUp, 0.55f, /*allowMultiRay=*/false);
					if (toeHit.valid && toeHit.normalWorld.z > 0.72f) {
						const float baseZ = ioHit.valid ? ioHit.groundWorldZ : ctx.preRoot.pos.z;
						const float rise = toeHit.groundWorldZ - baseZ;
						if (rise > 0.02f && rise <= 0.27f) {
							ioHit.valid = true;
							ioHit.groundWorldZ = baseZ + rise * fwdW;
							if (contact < 0.50f && fwdW > 0.50f) {
								ioHit.normalWorld = toeHit.normalWorld;
							}
						}
					}
				};
				applyForefootProbe(0u, preL, sampled.contactL, rayUpL, hitL);
				applyForefootProbe(1u, preR, sampled.contactR, rayUpR, hitR);
			}

			// Bound downward ray depth on open-riser uphill staircases.
			const float uphillOpenRiserBlend = Math::Smoothstep(0.12f, 0.22f, self.slopeEstimator.SmoothedSlopeRad());
			const float minUphillFootZ = -0.42f + (-0.22f - (-0.42f)) * uphillOpenRiserBlend;

			auto toLocalSample = [&](const RigMath::Vec3& probeW, const TerrainProbeHit& hit) noexcept {
				TerrainFootSample s{};
				if (!hit.valid) return s;
				const RigMath::Vec3 hitLocal = RigMath::InversePoint(
					ctx.preRoot, { probeW.x, probeW.y, hit.groundWorldZ });
				s.valid = true;
				s.groundLocalZ = std::max(hitLocal.z - appliedPenCompM, minUphillFootZ);
				s.normalLocal = RigMath::Normalize({
					RigMath::Dot(hit.normalWorld, ctx.preRoot.row0),
					RigMath::Dot(hit.normalWorld, ctx.preRoot.row1),
					RigMath::Dot(hit.normalWorld, ctx.preRoot.row2),
				}, { 0.0f, 0.0f, 1.0f });
				return s;
			};
			terrain.left = toLocalSample(probeL, hitL);
			terrain.right = toLocalSample(probeR, hitR);

			if (hitL.valid && hitR.valid) {
				self.lastGroundNormalWorld = RigMath::Normalize(hitL.normalWorld + hitR.normalWorld, { 0.0f, 0.0f, 1.0f });
				self.hasLastGroundNormal = true;
			} else if (hitL.valid) {
				self.lastGroundNormalWorld = hitL.normalWorld;
				self.hasLastGroundNormal = true;
			} else if (hitR.valid) {
				self.lastGroundNormalWorld = hitR.normalWorld;
				self.hasLastGroundNormal = true;
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (!self.diag.loggedTerrain && (hitL.valid || hitR.valid)) {
				self.diag.loggedTerrain = true;
				REX::INFO("[TerrainIK] Native Starfield CastFootIKRay active (L={:.3f}m nZ={:.2f}, R={:.3f}m nZ={:.2f})",
					terrain.left.valid ? terrain.left.groundLocalZ : 0.0f,
					terrain.left.valid ? terrain.left.normalLocal.z : 1.0f,
					terrain.right.valid ? terrain.right.groundLocalZ : 0.0f,
					terrain.right.valid ? terrain.right.normalLocal.z : 1.0f);
			}
#endif
			return terrain;
		}

		[[nodiscard]] FootLockController::DebugState SolveFootIK(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			const Matching::QueryFeatures&  query,
			const Matching::ClipEntry&      activeClip,
			const SampledFrame&             sampled,
			float                           offsetRootCw,
			float                           appliedPenCompM,
			float                           slopeClipWeight,
			float                           uphillSlopeClipWeight,
			float                           downhillSlopeClipWeight) noexcept
		{
			const auto& ctx = pass.ctx;
			const auto& airStep = pass.airStep;
			const auto& slideStep = pass.slideStep;

			FootLockController::DebugState ikDbg{};
			if (airStep.isAirbornePose || slideStep.isSlidingPose) {
				self.hasPrevGroundedSpeed = false;
				self.smoothedForwardDecelMps2 = 0.0f;
				self.footLock.ApplyAirborneRelease(self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot, pass.deltaTime);
				return ikDbg;
			}
			if (!ctx.hasPreRoot || !self.leftLegChain.Valid() || !self.rightLegChain.Valid()) {
				return ikDbg;
			}

			const bool isIdleClip = (activeClip.gait == Matching::ClipGait::kIdle);
			const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
			FootLockController::Config ikCfg{};
			ikCfg.pelvisDynamicsScale = pass.feelCfg.pelvisDynamicsScale;
			if (!pass.combatMode && (activeClip.isStop || isIdleClip)) {
				ConfigureStopRecovery(ikCfg, db, self.blendStack, query);
			}
			const auto limits = Matching::MotionMatcher::GetGroundedLimits(activeClip, query, pass.combatMode);
			ikCfg.maxStrideScale = limits.maxStrideScale;
			ikCfg.followToeRoll = limits.followToeRoll;
			if (!pass.combatMode && !pass.lowerBodyOnly && !airStep.ownsPose && !query.slopeState &&
			    query.sprintHeld && activeClip.gait == Matching::ClipGait::kSprint &&
			    (activeClip.RequiresGroundSelector() || (activeClip.isLoop && self.blendStack.ActiveCount() > 1))) {
				const auto& curve = self.ActiveBank().sprintCurve;
				for (const auto& slot : self.blendStack.Slots()) {
					if (!slot.active || slot.weight <= 0.f || !curve.Diamond(slot.clipIndex)) continue;
					ConfigureCrossoverContact(ikCfg, db, activeClip, self.localTimeSec);
					break;
				}
			}
			ikCfg.slopeClipWeight = slopeClipWeight;
			ikCfg.uphillSlopeClipWeight = uphillSlopeClipWeight;
			ikCfg.downhillSlopeClipWeight = downhillSlopeClipWeight;
			ikCfg.travelSlopeRad = self.slopeEstimator.SmoothedSlopeRad();
			ikCfg.isSlopeClip = false;
			ikCfg.isCrouching = ctx.isSneaking;
			ikCfg.rapidDescentBlend = Math::Smoothstep(1.6f, 3.6f, -airStep.verticalVelMps);
			ikCfg.clampAnkleFloor = airStep.isLandingPose;
			ikCfg.minAnkleFloorZ = 0.095f;

			if (isTurn180 || activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
			    activeClip.isStop ||
			    (airStep.isLandingPose && activeClip.jumpTargetGait == 0u)) {
				ikCfg.minStrideScale = 1.0f;
				ikCfg.maxStrideScale = 1.0f;
			} else if (airStep.isLandingPose) {
				ikCfg.minStrideScale = 0.55f;
				ikCfg.maxStrideScale = 1.18f;
			} else if (slideStep.isExitingPose) {
				ikCfg.minStrideScale = 0.65f;
				ikCfg.maxStrideScale = 1.15f;
			} else if (activeClip.isMicroStep || activeClip.isStanceTransition ||
			           activeClip.gait == Matching::ClipGait::kIdle ||
			           activeClip.gait == Matching::ClipGait::kStandTurn) {
				ikCfg.maxStrideScale = 1.0f;
			}

			const bool turningInPlace = activeClip.isStandTurn ||
			                            (!activeClip.isStop && !pass.combatMode && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
			                             std::abs(query.headingYawRateCw) >= 0.55f);
			const bool idleSettlingOrStill = isIdleClip &&
			                                 (self.blendStack.ActiveCount() > 1u || self.stackInertializer.IsActive() ||
			                                  query.actualSpeedXY < 0.08f);
			if (activeClip.isIdleBreak || activeClip.isStanceTransition || turningInPlace ||
			    self.inertializer.IsActive() || idleSettlingOrStill) {
				ikCfg.lockStrength = 0.0f;
			} else if (airStep.isLandingPose) {
				ikCfg.lockStrength = (activeClip.jumpTargetGait == 0u)
					? std::clamp((airStep.landingElapsedSec - 0.025f) / 0.055f, 0.0f, 1.0f)
					: std::clamp((airStep.landingElapsedSec - 0.06f) / 0.08f, 0.0f, 1.0f);
			} else if (slideStep.isExitingPose) {
				ikCfg.lockStrength = std::clamp((slideStep.exitElapsedSec - 0.08f) / 0.10f, 0.0f, 1.0f);
			} else if (activeClip.isStop) {
				const auto* primSlot = self.blendStack.PrimarySlot();
				ConfigureStopFootLock(ikCfg, db, activeClip, query, self.localTimeSec, primSlot ? primSlot->weight : 1.0f,
					self.stopRotation.plan.SprintPivot());
			} else if (activeClip.isMicroStep || activeClip.isTurn || activeClip.isPivot || activeClip.isBoxCut) {
				ConfigurePivotFootLock(ikCfg, activeClip, query);
				if (isTurn180 && !pass.combatMode && !pass.lowerBodyOnly) {
					ConfigureSprintPivotClearance(ikCfg, db, activeClip, query, self.blendStack);
				}
			}
			if (!pass.combatMode && !pass.lowerBodyOnly && !airStep.isLandingPose && !slideStep.isExitingPose && !turningInPlace) {
				ConfigureWalkStop(ikCfg, db, activeClip, query, self.localTimeSec);
			}

			// Match Starfield's live crouched COM height in lower-body combat crouch to avoid vertical bob.
			const float wantCombatCrouchLift = (pass.lowerBodyOnly && ctx.isSneaking && !slideStep.ownsPose) ? 1.0f : 0.0f;
			if (sampled.entering) {
				self.combatCrouchLiftAlpha = wantCombatCrouchLift;
			} else {
				self.combatCrouchLiftAlpha += (wantCombatCrouchLift - self.combatCrouchLiftAlpha) * Math::ExpAlpha(pass.deltaTime, 0.045f);
				if (self.combatCrouchLiftAlpha < 1e-3f && wantCombatCrouchLift == 0.0f) {
					self.combatCrouchLiftAlpha = 0.0f;
				}
			}
			if (self.combatCrouchLiftAlpha > 1e-3f && ctx.isSneaking && pass.localBuf &&
			    self.binding.comRig < self.binding.rigBoneCount) {
				const float liveComZ = pass.localBuf[static_cast<std::size_t>(self.binding.comRig) * 16u + 14u];
				(void)ApplyCombatCrouchComHeightLift(
					self.displayedPose, self.leftLegChain, self.rightLegChain, liveComZ, self.combatCrouchLiftAlpha);
			}

			const LegFkSnapshot preL = ComputeLegFk(self.displayedPose, self.leftLegChain);
			const LegFkSnapshot preR = ComputeLegFk(self.displayedPose, self.rightLegChain);

			RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
			const float velBlend = Math::Smoothstep(0.25f, 0.85f, query.actualSpeedXY);
			if (velBlend > 1e-4f) {
				float vLx = 0.0f, vLy = 1.0f;
				Math::WorldDeltaToActorLocal(
					self.trajectory.SmoothedVelX(), self.trajectory.SmoothedVelY(),
					ctx.headingRad, vLx, vLy);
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
			const RigMath::Vec3 unitStrideLocal = (strideDirLen > 1e-4f)
				? RigMath::Vec3{ strideDirLocal.x / strideDirLen, strideDirLocal.y / strideDirLen, 0.0f }
				: RigMath::Vec3{ 0.0f, 1.0f, 0.0f };

			const TerrainInput terrain = ProbeFootTerrain(
				self, pass, query, sampled, preL, preR, unitStrideLocal, appliedPenCompM);

			if (self.hasPrevGroundedSpeed && pass.deltaTime > 1e-4f) {
				const float rawDecel = std::clamp((self.prevGroundedSpeedXY - query.actualSpeedXY) / pass.deltaTime, 0.0f, 24.0f);
				self.smoothedForwardDecelMps2 += (rawDecel - self.smoothedForwardDecelMps2) * Math::ExpAlpha(pass.deltaTime, 0.030f);
			} else {
				self.smoothedForwardDecelMps2 = 0.0f;
			}
			self.prevGroundedSpeedXY = query.actualSpeedXY;
			self.hasPrevGroundedSpeed = true;

			PelvisDynamicsInput pelDyn{};
			pelDyn.enabled = true;
			pelDyn.gravityScaleG = airStep.effectiveGravityG;
			pelDyn.justTouchedDown = airStep.justTouchedDown;
			pelDyn.isLandingPose = airStep.isLandingPose;
			pelDyn.impactSpeedMps = airStep.peakImpactSpeedMps;
			pelDyn.isHeavyLanding = airStep.isHeavyLanding;
			pelDyn.inReversalBrake = sampled.effectiveReversal || isTurn180 || activeClip.isPivot;
			pelDyn.isStopping = activeClip.isStop || activeClip.isMicroStep ||
			                    (!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f);
			pelDyn.forwardDecelMps2 = self.smoothedForwardDecelMps2;
			pelDyn.isCrouching = ctx.isSneaking;
			pelDyn.isCombatLowerOnly = pass.lowerBodyOnly;
			pelDyn.wearingSpacesuit = ctx.isWearingSpacesuit;

			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootLockIK);
				ikDbg = self.footLock.Apply(
					self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot,
					FootLockController::ApplyParams{
						.contactL = sampled.contactL,
						.contactR = sampled.contactR,
						.actualSpeedMps = query.actualSpeedXY,
						.effectiveClipSpeedMps = sampled.effectiveRootSpeed,
						.deltaTime = pass.deltaTime,
						.cfg = &ikCfg,
						.strideDirLocal = strideDirLocal,
						.terrain = &terrain,
						.preFkL = &preL,
						.preFkR = &preR,
						.dyn = &pelDyn,
					});
			}
			return ikDbg;
		}

		void ApplyUpperBodyWaistAndWallBracing(
			Impl&                                         self,
			const PosePassInput&                          pass,
			const Matching::QueryFeatures&                query,
			[[maybe_unused]] const Matching::ClipEntry&   activeClip,
			const FootLockController::DebugState&         ikDbg,
			bool&                                         outStampUpperBody,
			bool&                                         outExternalHeadNeckYield) noexcept
		{
			const auto& ctx = pass.ctx;
			if (pass.airStep.isAirbornePose || pass.slideStep.isSlidingPose || !ctx.hasPreRoot || pass.lowerBodyOnly) {
				self.handbackFeet.Begin(0.0f);
			} else {
				self.handbackFeet.Apply(self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot, pass.deltaTime);
			}

			const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
			const bool externalUpperYield = leaseYieldUpper ||
			                                self.curInteractYield.animObjHeld ||
			                                self.curInteractYield.powerCastHeld;
			outExternalHeadNeckYield = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			outStampUpperBody = !pass.lowerBodyOnly && !externalUpperYield;

			if (pass.lowerBodyOnly || externalUpperYield) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverWaistBridgeAndRelease);
				if (self.upperBodyRelease.IsReacquiring()) {
					self.upperBodyRelease.Reset();
				}
				const bool releasingUpper = !leaseYieldUpper && self.upperBodyRelease.IsReleasing();
				if (releasingUpper) {
					self.CaptureLivePose(pass.localBuf);
				} else {
					self.CaptureWaistLivePose(pass.localBuf);
				}
				ApplyUpperBodyPreservation(self.displayedPose, self.livePose, self.waistBridge, 0.30f);
				if (releasingUpper) {
					outStampUpperBody = self.upperBodyRelease.UpdateAndBlend(
						self.livePose, self.binding.upperOnlyOzzIndices, self.waistBridge, pass.deltaTime, self.displayedPose);
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (pass.lowerBodyOnly && !self.diag.loggedCombatEntry) {
					self.diag.loggedCombatEntry = true;
					REX::INFO("[Locomotion] Combat Lower-Body active (ws={}, clip='{}', lowerBones={}, waistBound={})",
						ctx.weaponState,
						activeClip.name,
						self.binding.lowerAndWaistOzzIndices.size(),
						self.waistBridge.HasFullFourBoneSpine()
							? "4-bone(C_Spine..C_Chest)"
							: (self.waistBridge.HasFullTwoBoneWaist() ? "2-bone(C_Spine+C_Spine1)" : "1-bone(C_Spine)"));
				}
#endif
			} else if (self.upperBodyRelease.IsReacquiring()) {
				(void)self.upperBodyRelease.UpdateReacquire(self.binding.upperOnlyOzzIndices, self.waistBridge, pass.deltaTime, self.displayedPose);
			} else if (self.upperBodyRelease.IsReleasing()) {
				self.upperBodyRelease.Reset();
			}

			const bool canBrace = outStampUpperBody && !pass.lowerBodyOnly && !pass.combatMode &&
				!pass.airStep.ownsPose && !pass.slideStep.ownsPose && !self.upperBodyRelease.IsReacquiring();
			const bool reaching = self.wallReach.Active();
			const bool sprintReach = self.wallReach.Sprint();
			const bool approaching = reaching && self.wall.CanReach();
#if OSF_LOCOMOTION_DEV_TELEMETRY
			auto& ws = self.secondaryDbg.wallStudy;
			auto* reachTrace = &ws.reach;
			auto* stepTrace = &ws.step;
			self.wall.Trace(ws.response);
			ws.wearingSpacesuit = ctx.isWearingSpacesuit ? 1.f : 0.f;
			ws.mantling = ctx.isMantling ? 1.f : 0.f;
			ws.weaponState = float(ctx.weaponState);
			ws.flatWallFloor = ikDbg.flatWallFloor ? 1.f : 0.f;
#else
			constexpr Telemetry::WallReachTrace* reachTrace = nullptr;
			constexpr Telemetry::WallStepTrace* stepTrace = nullptr;
#endif
			self.wallStep.Apply(self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot,
				canBrace && ctx.hasPreRoot && !query.slopeState && ikDbg.flatWallFloor,
				reaching && self.wall.CanStep(sprintReach), pass.deltaTime, stepTrace,
				sprintReach && approaching, reaching && self.wall.Braking(), !sprintReach && approaching);
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerRecord);
				const auto& recordIndices = outStampUpperBody ? self.binding.drivenOzzIndices : self.binding.lowerAndWaistOzzIndices;
				self.inertializer.RecordFinalDisplayedPose(
					self.displayedPose, pass.deltaTime, recordIndices.data(), recordIndices.size());
			}
			// Keep wallReach outside inertializer history so escape transitions never replay contact poses.
			self.wallReach.Apply(self.displayedPose, self.armClearanceChain, canBrace,
				pass.feelCfg.wallBracing && self.wall.CanReach(), self.wall.Incoming(),
				self.wall.NormalX(), self.wall.NormalY(), self.wall.Plane(),
				ctx.headingRad, pass.deltaTime, ctx.isWearingSpacesuit, reachTrace);
		}

		[[nodiscard]] Audio::FootstepKind DetectPendingFootstep(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled) noexcept
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootstepDetect);
			Audio::Footsteps::SetLocomotionActive(true);
			if (pass.airStep.isAirbornePose || pass.slideStep.isSlidingPose || self.wall.Planted()) {
				self.footstepCtrl.Reset();
				return Audio::FootstepKind::kNone;
			}
			if (pass.airStep.justTouchedDown || pass.slideStep.justExitedSlide) {
				self.footstepCtrl.ResetWithGrace(pass.airStep.justTouchedDown ? 0.15f : 0.12f);
				return Audio::FootstepKind::kNone;
			}
			if (Audio::Footsteps::IsEnabled() && pass.ctx.player) {
				const bool isActionStep = activeClip.isStart || activeClip.isStop || activeClip.isMicroStep || activeClip.isTurn ||
				                          activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
				                          pass.airStep.isLandingPose || pass.slideStep.isExitingPose;
				const bool isIdleSpecial = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                           activeClip.isIdleBreak || activeClip.isStanceTransition;
				return self.footstepCtrl.Update(
					sampled.contactL, sampled.contactR, query.actualSpeedXY, pass.deltaTime,
					pass.ctx.isSneaking, pass.ctx.isSprinting, isActionStep, isIdleSpecial,
					{}, /*allowStationary=*/activeClip.isStandTurn || activeClip.isMicroStep);
			}
			return Audio::FootstepKind::kNone;
		}
	}

	Audio::FootstepKind LocomotionDriver::Impl::ApplyPoseWarpingAndIK(
		const PosePassInput&           pass,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled) noexcept
	{
		const auto& db = ActiveBank().Motion().Database();
		const float appliedPenCompM = SyncLiveBoneTranslationsAndHeightScale(*this, pass);

		float offsetRootCw = 0.0f;
		float postVisualHeading = 0.0f;
		float offsetRootPosM = 0.0f;
		ApplyRootPoseAndTranslationWarp(*this, pass, query, activeClip, sampled, offsetRootCw, postVisualHeading, offsetRootPosM);
		ApplyAdditiveLeansAndLook(*this, pass, query, activeClip, sampled, postVisualHeading);

		float slopeClipWeight = 0.0f;
		float uphillSlopeClipWeight = 0.0f;
		float downhillSlopeClipWeight = 0.0f;
		ComputeSlopeClipWeights(blendStack, db, activeClip, slopeClipWeight, uphillSlopeClipWeight, downhillSlopeClipWeight);

		GroundedBodyDynamicsOutput gbdOut{};
		ApplyBodyDynamicsAndArmClearance(*this, pass, query, activeClip, postVisualHeading, offsetRootCw, uphillSlopeClipWeight, gbdOut);

#if OSF_LOCOMOTION_DEV_TELEMETRY
		CaptureBoneTraceStage(pass.ctx.boneTrace, Telemetry::BoneTraceStage::kPostWarp);
#endif
		const FootLockController::DebugState ikDbg = SolveFootIK(
			*this, pass, db, query, activeClip, sampled,
			offsetRootCw, appliedPenCompM,
			slopeClipWeight, uphillSlopeClipWeight, downhillSlopeClipWeight);

#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (!pass.combatMode && !pass.lowerBodyOnly && !diag.loggedIdle && query.actualSpeedXY < 0.15f && !inertializer.IsActive()) {
			diag.loggedIdle = true;
			CaptureLivePose(pass.localBuf);
			LogPoseSnapshot("FirstSteadyIdle", pass.localBuf, pass.modelNode);
		} else if (!pass.combatMode && !pass.lowerBodyOnly && !diag.loggedRun && query.actualSpeedXY > 3.2f) {
			diag.loggedRun = true;
			CaptureLivePose(pass.localBuf);
			LogPoseSnapshot("FirstSteadyRun", pass.localBuf, pass.modelNode);
			REX::INFO("[PoseDiag]   GASP Warp: offsetRoot={:+.1f}d offPos={:.1f}cm orientWarp={:+.1f}d mocapLean=({:+.2f},{:+.2f}) lookYaw={:+.1f}d lookPitch={:+.1f}d stride={:.2f}x | SlopePosture: pitch={:+.2f}d roll={:+.2f}d | FootLock: wL={:.2f}({}) wR={:.2f}({}) pelDyn={:+.1f}mm toe=({:+.1f}d,{:+.1f}d)",
				offsetRootCw * Math::kRadToDeg,
				offsetRootPosM * 100.0f,
				sampled.orientWarpCw * Math::kRadToDeg,
				leanAndLook.MocapLeanX(),
				leanAndLook.MocapLeanY(),
				leanAndLook.LookYawCwRad() * Math::kRadToDeg,
				leanAndLook.LookPitchRad() * Math::kRadToDeg,
				ikDbg.strideScale,
				gbdOut.postureFwdPitchRad * Math::kRadToDeg,
				gbdOut.crossSlopeRollRad * Math::kRadToDeg,
				ikDbg.lockWeightL, ikDbg.lockedL ? "L" : "U",
				ikDbg.lockWeightR, ikDbg.lockedR ? "L" : "U",
				ikDbg.pelvisDynZ * 1000.0f,
				ikDbg.toeBendDegL,
				ikDbg.toeBendDegR);
		}
		secondaryDbg.pelvisDynMm = ikDbg.pelvisDynZ * 1000.0f;
		secondaryDbg.toeBendDegL = ikDbg.toeBendDegL;
		secondaryDbg.toeBendDegR = ikDbg.toeBendDegR;
#endif

		bool stampUpperBody = true;
		bool externalHeadNeckYield = false;
		ApplyUpperBodyWaistAndWallBracing(*this, pass, query, activeClip, ikDbg, stampUpperBody, externalHeadNeckYield);

		wasActiveLastFrame = true;
		lastStampedUpperBody = stampUpperBody;
		lastStampedHeadNeck = !externalHeadNeckYield;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (pass.ctx.boneTrace) {
			auto& bt = *pass.ctx.boneTrace;
			bt.simDtSec = pass.deltaTime;
			bt.clipRootSpeed = sampled.clipRootSpeed;
			bt.effectiveRootSpeed = sampled.effectiveRootSpeed;
			bt.visualHeadingRad = postVisualHeading;
			bt.offsetRootYawCw = offsetRootCw;
			bt.offsetRootPosX = offsetRoot.WorldPosOffsetX();
			bt.offsetRootPosY = offsetRoot.WorldPosOffsetY();
			bt.orientWarpCw = sampled.orientWarpCw;
			bt.strideScale = ikDbg.strideScale;
			bt.lockWeightL = ikDbg.lockWeightL;
			bt.lockWeightR = ikDbg.lockWeightR;
			bt.terrainOffL = ikDbg.terrainOffL;
			bt.terrainOffR = ikDbg.terrainOffR;
			bt.pelvisDrop = ikDbg.pelvisDrop;
			bt.pelvisDynZ = ikDbg.pelvisDynZ;
			bt.activeBlendSlots = static_cast<std::uint8_t>(std::min<std::size_t>(blendStack.ActiveCount(), 255u));
			const auto* prim = blendStack.PrimarySlot();
			bt.primarySlotWeight255 = prim
				? static_cast<std::uint8_t>(std::clamp(prim->weight, 0.0f, 1.0f) * 255.0f + 0.5f)
				: 0u;
			if (sampled.switchedClip)         bt.flags |= Telemetry::BoneTraceFlags::kSwitchedClip;
			if (sampled.entering)             bt.flags |= Telemetry::BoneTraceFlags::kEntering;
			if (inertializer.IsActive())      bt.flags |= Telemetry::BoneTraceFlags::kInertializerActive;
			if (stackInertializer.IsActive()) bt.flags |= Telemetry::BoneTraceFlags::kStackInertializerActive;
			if (ikDbg.lockedL)                bt.flags |= Telemetry::BoneTraceFlags::kFootLockedL;
			if (ikDbg.lockedR)                bt.flags |= Telemetry::BoneTraceFlags::kFootLockedR;
			if (pass.combatMode)              bt.flags |= Telemetry::BoneTraceFlags::kCombatMode;
			if (pass.lowerBodyOnly)           bt.flags |= Telemetry::BoneTraceFlags::kLowerBodyOnly;
			if (pass.airStep.isAirbornePose)  bt.flags |= Telemetry::BoneTraceFlags::kAirbornePose;
			if (pass.airStep.isLandingPose)   bt.flags |= Telemetry::BoneTraceFlags::kLandingPose;
			CaptureBoneTraceStage(&bt, Telemetry::BoneTraceStage::kPostIK);
		}
#endif
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverStampDisplayedPose);
			StampDisplayedPose(pass.modelNode, pass.localBuf, stampUpperBody, !externalHeadNeckYield);
		}
		return DetectPendingFootstep(*this, pass, query, activeClip, sampled);
	}
}
