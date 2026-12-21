#include "Animation/LocomotionDriverInternal.h"
#include "Animation/PoseStamp.h"
#include "Animation/StopFootLock.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Impl = LocomotionDriver::Impl;

		[[nodiscard]] BankMode ResolveTargetBankMode(
			const Impl&                self,
			const FrameContext&        ctx,
			const Config::FeelProfile& feelCfg,
			bool                       baseCommon,
			bool                       forceTargetStrafe,
			bool                       wantsSlide) noexcept
		{
			if (baseCommon && ctx.weaponState != 0) {
				const bool loweredWeapon360Active = Movement::Directional::IsLoweredWeapon360Active();
				const auto weaponPolicy = Movement::ResolveWeaponDrawnMotionPolicy(
					feelCfg.enableCombatLocomotion,
					loweredWeapon360Active,
					forceTargetStrafe,
					self.holsteredBank.loaded,
					self.combatBank.loaded,
					wantsSlide && self.combatBank.slide.IsConfigured());
				if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kLowered360LowerBody) {
					return BankMode::kWeaponLowered360LowerBody;
				}
				if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kCombatStrafeLowerBody) {
					return BankMode::kCombatLowerBody;
				}
				return BankMode::kNone;
			}
			const bool wantsHolstered = baseCommon && (ctx.weaponState == 0) && !ctx.input.IsHeld(Input::Action::kDraw);
			if (wantsHolstered) {
				const bool forceHolsteredTargetStrafe = forceTargetStrafe && self.combatBank.loaded;
				const auto holsteredPolicy = Movement::ResolveHolsteredMotionPolicy(
					Movement::Directional::IsEnabled() && !forceHolsteredTargetStrafe,
					self.combatBank.loaded);
				if (holsteredPolicy == Movement::HolsteredMotionPolicy::kFree360FullBody) {
					return BankMode::kHolsteredFullBody;
				}
				if (holsteredPolicy == Movement::HolsteredMotionPolicy::kCameraStrafeFullBody) {
					return BankMode::kHolsteredStrafeFullBody;
				}
			}
			return BankMode::kNone;
		}

		void SeedCompositeLowerPose(Impl& self, const float* localBuf) noexcept
		{
			self.CaptureLivePose(localBuf);
			for (std::uint16_t idx : self.binding.lowerAndWaistOzzIndices) {
				if (idx < self.livePose.size() && idx < self.displayedPose.size()) {
					self.livePose[idx] = self.displayedPose[idx];
				}
			}
			self.inertializer.SeedDisplayed(self.livePose);
		}

		void HandleBankModeTransition(
			Impl&               self,
			const FrameContext& ctx,
			const float*        localBuf,
			BankMode            targetBankMode,
			bool                prevStampedUpper) noexcept
		{
			const SlideController prevSlide = self.ActiveBank().slide;
			if (self.mode == DriveMode::kActive &&
			    IsFullBodyBankMode(self.activeBankMode) &&
			    IsLowerBodyOnlyBankMode(targetBankMode)) {
				self.upperBodyRelease.Start(self.displayedPose, 0.12f);
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/false);
			} else if (self.mode == DriveMode::kActive &&
			           IsLowerBodyOnlyBankMode(self.activeBankMode) &&
			           IsFullBodyBankMode(targetBankMode)) {
				SeedCompositeLowerPose(self, localBuf);
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
			} else if (self.mode == DriveMode::kActive &&
			           IsLowerBodyOnlyBankMode(self.activeBankMode) &&
			           IsLowerBodyOnlyBankMode(targetBankMode)) {
				self.inertializer.SeedDisplayed(self.displayedPose);
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
			} else if (self.mode == DriveMode::kActive &&
			           IsFullBodyBankMode(self.activeBankMode) &&
			           IsFullBodyBankMode(targetBankMode)) {
				if (!prevStampedUpper) {
					SeedCompositeLowerPose(self, localBuf);
				} else {
					self.inertializer.SeedDisplayed(self.displayedPose);
				}
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
			} else if (self.mode == DriveMode::kReleasing &&
			           IsFullBodyBankMode(self.releaseBankMode) &&
			           IsLowerBodyOnlyBankMode(targetBankMode)) {
				self.upperBodyRelease.Start(self.displayedPose, 0.10f);
				self.currentClip = -1;
			} else {
				self.upperBodyRelease.Reset();
				self.currentClip = -1;
			}
			self.activeBankMode = targetBankMode;
			if (prevSlide.IsActive()) {
				self.ActiveBank().slide.AdoptFrom(prevSlide);
			}
			self.poseHistory.valid = false;
			self.lastSearchSec = -1.0;
			self.lastSwitchSec = -1.0;
			self.prevStrafeReversal = false;
			self.prevStrafeCut90 = false;
			self.standTurnStalled = false;
			self.combatTurnGate.SyncHeading(ctx.headingRad);
		}

		void UpdateWallResponseProbe(
			Impl&                      self,
			FrameContext&              ctx,
			const Config::FeelProfile& feelCfg,
			float                      clampedDt,
			bool                       allowWall) noexcept
		{
			const auto& pos = ctx.capsulePos;
			self.wall.Update(allowWall, ctx.nowSec, clampedDt, pos.x, pos.y, pos.z, ctx.cameraYawRad,
				ctx.input.moveX, ctx.input.moveY, ctx.motion.velX, ctx.motion.velY,
				[&](float ux, float uy, float reach, float height) noexcept -> WallHit {
					void* world = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
					if (!world) return {};
					const RigMath::Vec3 start{ pos.x, pos.y, pos.z + height };
					const RigMath::Vec3 end{ pos.x + ux * reach, pos.y + uy * reach, start.z };
					const auto hit = StarfieldTerrainProbe::CastWorldRay(ctx.player, world, start, end);
					if (!hit.valid) return {};
					const auto& n = hit.normalWorld;
					const auto contact = Movement::Directional::ReadPlayerHavokContact();
					const bool touching = contact.valid && contact.wallContact &&
						contact.wallNormal[0] * n.x + contact.wallNormal[1] * n.y > 0.75f;
					return { hit.distanceM, n.x, n.y, n.z, contact.capsuleRadiusM, touching };
				}, feelCfg.wallBracing);

			if (!allowWall || !feelCfg.wallBracing) {
				self.wallReach.Reset();
				self.wallStep.Reset();
			}
		}

		[[nodiscard]] bool GatherLiveFeet3D(
			const Impl&                     self,
			const Matching::MotionDatabase& activeDb,
			float                           clampedDt,
			float                           outLFoot[3],
			float                           outRFoot[3]) noexcept
		{
			outLFoot[0] = self.prevLiveLFoot.x; outLFoot[1] = self.prevLiveLFoot.y; outLFoot[2] = self.prevLiveLFoot.z;
			outRFoot[0] = self.prevLiveRFoot.x; outRFoot[1] = self.prevLiveRFoot.y; outRFoot[2] = self.prevLiveRFoot.z;
			if (self.mode == DriveMode::kActive && self.poseHistory.valid) {
				outLFoot[0] = self.poseHistory.lFoot.x; outLFoot[1] = self.poseHistory.lFoot.y; outLFoot[2] = self.poseHistory.lFoot.z;
				outRFoot[0] = self.poseHistory.rFoot.x; outRFoot[1] = self.poseHistory.rFoot.y; outRFoot[2] = self.poseHistory.rFoot.z;
				return true;
			}
			if (self.mode == DriveMode::kActive &&
			    self.currentClip >= 0 &&
			    static_cast<std::size_t>(self.currentClip) < activeDb.clips.size()) {
				const auto& curC = activeDb.clips[static_cast<std::size_t>(self.currentClip)];
				float sampleT = self.localTimeSec + clampedDt * self.playRate;
				const float dur = curC.DurationSec();
				if (curC.isLoop && dur > 1e-4f) {
					sampleT = Math::WrapPeriod(sampleT, dur);
				}
				const std::uint32_t cf = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(sampleT * curC.fps)),
					0, static_cast<int>(curC.frameCount) - 1));
				const auto& mf = activeDb.frames[curC.startFrameIndex + cf];
				std::memcpy(outLFoot, mf.lFootLocal, 3 * sizeof(float));
				std::memcpy(outRFoot, mf.rFootLocal, 3 * sizeof(float));
				return true;
			}
			return self.hasPrevLiveFk;
		}

		void PopulateBaseTelemetryStatus(
			const Impl&                    self,
			const FrameContext&            ctx,
			const Matching::QueryFeatures& query,
			const AirborneInput&           airIn,
			const AirborneStepResult&      airStep,
			bool                           inReversalPivot,
			bool                           effectiveSprint,
			bool                           walkMode,
			float                          liveSpeedScale,
			DriverStatus&                  status) noexcept
		{
			status.smoothedVelX = self.trajectory.SmoothedVelX();
			status.smoothedVelY = self.trajectory.SmoothedVelY();
			status.verticalVelZ = airStep.verticalVelMps;
			status.horizontalSpeedMps = query.actualSpeedXY;
			status.desiredSpeedMps = query.desiredSpeedXY;
			status.effectiveGravityG = airStep.effectiveGravityG;
			status.groundDistanceM = airIn.hasGroundDistance ? airIn.groundDistanceM : -1.0f;
			status.airbornePhase = static_cast<std::uint8_t>(airStep.phase);
			status.inReversalPivot = inReversalPivot;
			status.boostPackActive = airStep.shouldYieldToVanilla &&
				(airStep.yieldReason == AirborneYieldReason::kBoostPack ||
				 airStep.yieldReason == AirborneYieldReason::kModdedJetpack);
			status.justTouchedDown = airStep.justTouchedDown;
			status.isHeavyLanding = (airStep.justTouchedDown || airStep.isLandingPose) && airStep.isHeavyLanding;
			status.landingImpactSpeedMps = (airStep.justTouchedDown || airStep.isLandingPose) ? airStep.peakImpactSpeedMps : 0.0f;
			status.speedScale = liveSpeedScale;
			status.slopeGrade = query.slopeState;
			if (self.hasLastGroundNormal) {
				status.groundNormal[0] = self.lastGroundNormalWorld.x;
				status.groundNormal[1] = self.lastGroundNormalWorld.y;
				status.groundNormal[2] = self.lastGroundNormalWorld.z;
			}
			if (ctx.isSneaking) {
				status.gait = kOSFGait_Crouch;
			} else if (!query.isMoving && query.actualSpeedXY < 0.25f) {
				status.gait = kOSFGait_Idle;
			} else if (effectiveSprint) {
				status.gait = kOSFGait_Sprint;
			} else if (walkMode || query.actualSpeedXY < 2.20f) {
				status.gait = kOSFGait_Walk;
			} else {
				status.gait = kOSFGait_Run;
			}
		}
	}

	void LocomotionDriver::Impl::ResetPosePipeline(
		bool resetUpperBodyRelease,
		bool resetDynamics,
		bool resetArmClearance,
		bool softReleaseFeet) noexcept
	{
		stackInertializer.Reset();
		if (resetUpperBodyRelease) {
			upperBodyRelease.Reset();
		}
		blendStack.Reset();
		offsetRoot.Reset();
		leanAndLook.Reset();
		if (resetDynamics) {
			groundedDynamics.Reset();
			aerialDynamics.Reset();
		}
		if (resetArmClearance) {
			armClearance.Reset();
		}
		turnPhase.Reset();
		idleBreak.Reset();
		if (softReleaseFeet) {
			footLock.SoftReleasePins();
		} else {
			footLock.Reset();
			hasPrevGroundedSpeed = false;
			smoothedForwardDecelMps2 = 0.0f;
			combatCrouchLiftAlpha = 0.0f;
		}
		currentClip = -1;
	}

	void LocomotionDriver::Impl::ResetTransientBankState(
		float                headingRad,
		const RigMath::Vec3& capsulePos,
		bool                 resetUpperBodyRelease) noexcept
	{
		ResetPosePipeline(resetUpperBodyRelease, /*resetDynamics=*/false, /*resetArmClearance=*/true, /*softReleaseFeet=*/true);
		offsetRoot.SyncCapsuleHeading(headingRad);
		offsetRoot.SyncCapsulePosition(capsulePos.x, capsulePos.y);
		stopRotation = {};
		holsteredBank.airborne.OnYielded();
		combatBank.airborne.OnYielded();
		holsteredBank.slide.OnYielded();
		combatBank.slide.OnYielded();
		releaseBankMode = activeBankMode;
		mode = DriveMode::kReleasing;
	}

	void LocomotionDriver::Impl::AdvanceClockAndZHistory(
		const FrameContext& ctx,
		float&              outDt,
		bool                hasAuthSimDt,
		float               authSimDt) noexcept
	{
		const float dt = (lastFrameSec >= 0.0) ? static_cast<float>(ctx.nowSec - lastFrameSec) : 0.0f;
		const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
		lastFrameSec = ctx.nowSec;
		const float smoothedWallDt = dtSmoother.Smooth(rawDt);
		outDt = (hasAuthSimDt && authSimDt > 0.001f && authSimDt < 0.08f)
			? authSimDt
			: smoothedWallDt;

		slopeEstimator.PushSample(ctx.nowSec, ctx.capsulePos.z);
	}

	bool LocomotionDriver::Impl::ProbeAirborneGroundDistance(
		const FrameContext& ctx,
		float&              outDistM,
		float&              outPenetrationM,
		RigMath::Vec3*      outNormalWorld) const noexcept
	{
		outDistM = 0.0f;
		outPenetrationM = 0.0f;
		if (!ctx.player) {
			return false;
		}
		void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
		if (!physWorld) {
			return false;
		}
		const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(
			ctx.player, physWorld, ctx.capsulePos,
			/*rayUpM=*/0.35f, /*rayDownM=*/3.50f, /*allowMultiRay=*/false);
		if (!hit.valid) {
			return false;
		}
		const float deltaZ = ctx.capsulePos.z - hit.groundWorldZ;
		outDistM = std::max(0.0f, deltaZ);
		outPenetrationM = std::clamp(-deltaZ, 0.0f, 0.18f);
		if (outNormalWorld) {
			*outNormalWorld = hit.normalWorld;
		}
		return true;
	}

	std::int8_t LocomotionDriver::Impl::UpdateSlopeGrade(const FrameContext& ctx, float deltaTime, bool suppressSlope) noexcept
	{
		return slopeEstimator.Update(
			ctx.nowSec, ctx.capsulePos.z,
			trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
			hasLastGroundNormal, lastGroundNormalWorld,
			deltaTime, suppressSlope);
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
	const char* LocomotionDriver::Impl::ComputeYieldReason(
		const FrameContext& ctx,
		AirborneYieldReason airYieldReason,
		bool                driverEnabled) const noexcept
	{
		if (!driverEnabled) return "disabled(F6)";
		if (!ctx.motion.settings->profile.enableMotionMatching) return "motionMatchingOff";
		if (ctx.cameraState != RE::CameraState::kThirdPerson) return "cameraState";
		if (ctx.isFirstPerson) return "firstPerson";
		if (ctx.weaponState != 0 && !ctx.motion.settings->profile.enableCombatLocomotion) return "combatLocomotionOff";
		if (ctx.weaponState != 0 &&
		    !Movement::Directional::IsLoweredWeapon360Active() &&
		    !combatBank.loaded) return "weaponDrawn(noCombatBank)";
		if (ctx.isSittingOrSleeping) return "sitting";
		if (ctx.isScannerOpen) return "scanner";
		if (ctx.isFurnitureExit) return "furnitureExit";
		if (ctx.isPairedAnim) return "pairedAnim";
		if (ctx.isBleedingOut) return "bleedout";
		if (ctx.isStaggered) return "staggered";
		if (curInteractYield.fullBodyActionHeld) return "interactionHold";
		if (curInteractYield.animObjHeld) return "animObjStationary";
		if (curInteractYield.powerCastHeld) return "powerCastStationary";
		if (ctx.weaponState == 0 && ctx.input.IsHeld(Input::Action::kDraw)) return "drawKey";
		if (ctx.osfBlocksLocomotion) return "osfScene";
		if ((ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) return "externalFullBodyLease";
		if (airYieldReason != AirborneYieldReason::kNone) return AirborneController::YieldReasonName(airYieldReason);
		return "other";
	}

	const char* LocomotionDriver::Impl::ActiveLowerOwnerName() const noexcept
	{
		if (mode == DriveMode::kReleasing) return "releasing";
		if (mode != DriveMode::kActive) return "vanilla";
		switch (activeBankMode) {
		case BankMode::kHolsteredFullBody:         return "gasp_360";
		case BankMode::kHolsteredStrafeFullBody:   return "gasp_strafe";
		case BankMode::kCombatLowerBody:           return "gasp_combat";
		case BankMode::kWeaponLowered360LowerBody: return "gasp_360_lowered";
		default:                                   return "vanilla";
		}
	}

	const char* LocomotionDriver::Impl::ActiveUpperOwnerName(const FrameContext& ctx, bool lowerBodyOnly) const noexcept
	{
		if (mode == DriveMode::kInactive) return "vanilla";
		if ((ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u) return "external_lease";
		if (curInteractYield.powerCastHeld) return "powerCast_vanilla";
		if (curInteractYield.animObjHeld) return "animObj_vanilla";
		if (lowerBodyOnly) return "weapon_vanilla";
		if (mode == DriveMode::kReleasing) return "releasing";
		return (activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "gasp_strafe" : "gasp_360";
	}
#endif

	void LocomotionDriver::Impl::HandleYieldAndRelease(
		const RE::BGSModelNode*   modelNode,
		float*                    localBuf,
		const FrameContext&       ctx,
		float                     deltaTime,
		const AirborneStepResult& airStep,
		Matching::QueryFeatures&  query,
		DriverStatus&             status) noexcept
	{
		const AirborneYieldReason airYieldReason = airStep.yieldReason;
		stopRotation = {};
		Movement::Directional::ClearRootMotionDrive();
		Audio::Footsteps::SetLocomotionActive(false);
		footstepCtrl.Reset();
		const bool preserveYieldedAir =
			(airYieldReason == AirborneYieldReason::kBoostPack ||
			 airYieldReason == AirborneYieldReason::kModdedJetpack ||
			 airYieldReason == AirborneYieldReason::kGravDash ||
			 airYieldReason == AirborneYieldReason::kExternalGlide);
		holsteredBank.airborne.OnYielded(preserveYieldedAir);
		combatBank.airborne.OnYielded(preserveYieldedAir);
		holsteredBank.slide.OnYielded();
		combatBank.slide.OnYielded();
#if OSF_LOCOMOTION_DEV_TELEMETRY
		diag.prevAirPhase = AirbornePhase::kGrounded;
		diag.prevSlidePhase = SlidePhase::kInactive;
		const char* const yieldReason = ComputeYieldReason(ctx, airYieldReason, status.enabled);
		status.yieldReason = yieldReason;
		if (wasActiveLastFrame && diag.yieldCount < 40) {
			++diag.yieldCount;
			REX::INFO("[Locomotion] Yield -> vanilla (reason={}, mode={}, cam={}, ws={}, js={}, g={:.2f}, capZ={:.2f})",
				yieldReason,
				(activeBankMode == BankMode::kCombatLowerBody)
					? "combat"
					: ((activeBankMode == BankMode::kWeaponLowered360LowerBody)
						? "lowered360"
						: ((activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "holsteredStrafe" : "holstered")),
				ctx.cameraState, ctx.weaponState,
				ctx.hasSyncJumpState ? ctx.syncJumpState : -1,
				ActiveBank().airborne.EffectiveGravityG(), ctx.capsulePos.z);
		}
#endif
		wasActiveLastFrame = false;
		poseHistory.valid = false;
		prevIsSneaking = ctx.isSneaking;
		prevSustainedCut90 = false;
		prevEffectiveReversal = false;
		prevStrafeReversal = false;
		prevStrafeCut90 = false;
		prevIsMoving = false;
		standTurnStalled = false;
		combatTurnGate.Reset();
		ComputeLiveFootFeatures(modelNode, ctx, deltaTime, query);
		offsetRoot.SyncCapsuleHeading(ctx.headingRad);
		offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);

		if (ctx.isFirstPerson || (ctx.cameraState == RE::CameraState::kFirstPerson)) {
			if (mode != DriveMode::kInactive) {
				inertializer.Reset();
				ResetPosePipeline(/*resetUpperBodyRelease=*/true, /*resetDynamics=*/true, /*resetArmClearance=*/true, /*softReleaseFeet=*/false);
				offsetRoot.SyncCapsuleHeading(ctx.headingRad);
				offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
				mode = DriveMode::kInactive;
				activeBankMode = BankMode::kNone;
				releaseBankMode = BankMode::kNone;
			}
			return;
		}

		const bool externalFullBodyLease = (ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
		if (mode == DriveMode::kActive) {
			float releaseDurSec = 0.14f;
			if (externalFullBodyLease) {
				float hintSec = -1.0f;
				if (API::CharacterBus::GetSingleton().ConsumeEntryBlendSec(hintSec)) {
					releaseDurSec = hintSec;
				}
			}
			releaseBankMode = activeBankMode;
			CaptureLivePose(localBuf);
			ResetPosePipeline(/*resetUpperBodyRelease=*/true, /*resetDynamics=*/false, /*resetArmClearance=*/false, /*softReleaseFeet=*/false);
			offsetRoot.SyncCapsuleHeading(ctx.headingRad);
			offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
			if (externalFullBodyLease && releaseDurSec <= 0.001f) {
				inertializer.Reset();
				mode = DriveMode::kInactive;
				activeBankMode = BankMode::kNone;
				releaseBankMode = BankMode::kNone;
			} else {
				inertializer.TriggerTransition(livePose, releaseDurSec);
				mode = DriveMode::kReleasing;
			}
		} else if (mode == DriveMode::kReleasing) {
			CaptureLivePose(localBuf);
		}

		const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
		const bool additiveFlightEligible = IsAdditiveFlightEligible({
			.masterEnabled = status.enabled,
			.motionMatchingEnabled = ctx.motion.settings->profile.enableMotionMatching,
			.isThirdPerson = (ctx.cameraState == RE::CameraState::kThirdPerson),
			.isFirstPerson = ctx.isFirstPerson,
			.weaponDrawn = (ctx.weaponState != 0),
			.isSittingOrSleeping = ctx.isSittingOrSleeping,
			.isFurnitureExit = ctx.isFurnitureExit,
			.isPairedAnim = ctx.isPairedAnim,
			.isBleedingOut = ctx.isBleedingOut,
			.isStaggered = ctx.isStaggered,
			.fullBodyActionHeld = curInteractYield.fullBodyActionHeld,
			.animObjHeld = curInteractYield.animObjHeld,
			.powerCastHeld = curInteractYield.powerCastHeld,
			.osfBlocksLocomotion = ctx.osfBlocksLocomotion,
			.externalLeaseMask = ctx.externalLeaseMask,
			.blockingLeaseMask = kOSFLease_YieldFullBodyPose | kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody,
		});
		AerialDynamicsMode yieldAirMode = AerialDynamicsMode::kOff;
		if (additiveFlightEligible) {
			switch (airYieldReason) {
			case AirborneYieldReason::kBoostPack:
			case AirborneYieldReason::kModdedJetpack:
				yieldAirMode = AerialDynamicsMode::kBoost;
				break;
			case AirborneYieldReason::kGravDash:
				yieldAirMode = AerialDynamicsMode::kGravDash;
				break;
			case AirborneYieldReason::kExternalGlide:
				yieldAirMode = AerialDynamicsMode::kGlide;
				break;
			case AirborneYieldReason::kZeroG:
				yieldAirMode = AerialDynamicsMode::kZeroG;
				break;
			default:
				break;
			}
		}

		AerialDynamicsInput airDynIn{};
		airDynIn.mode = yieldAirMode;
		airDynIn.dt = deltaTime;
		airDynIn.headingRad = ctx.headingRad;
		airDynIn.cameraYawRad = ctx.cameraYawRad;
		airDynIn.cameraPitchRad = ctx.cameraPitchRad;
		airDynIn.velX = trajectory.SmoothedVelX();
		airDynIn.velY = trajectory.SmoothedVelY();
		airDynIn.velZ = airStep.verticalVelMps;
		airDynIn.gravityScaleG = airStep.effectiveGravityG;
		airDynIn.combatLowerOnly = false;
		airDynIn.yieldHeadNeck = yieldHeadNeck;
		airDynIn.wearingSpacesuit = ctx.isWearingSpacesuit;
		const AerialDynamicsOutput airDynOut = aerialDynamics.Update(airDynIn);

		{
			GroundedBodyDynamicsInput gbdYieldIn{};
			gbdYieldIn.dt = deltaTime;
			gbdYieldIn.groundedActive = false;
			gbdYieldIn.airbornePose = (yieldAirMode != AerialDynamicsMode::kOff);
			gbdYieldIn.speedXY = query.actualSpeedXY;
			gbdYieldIn.velX = trajectory.SmoothedVelX();
			gbdYieldIn.velY = trajectory.SmoothedVelY();
			gbdYieldIn.visualWorldHeadingRad = ctx.headingRad;
			gbdYieldIn.isSprinting = ctx.isSprinting;
			gbdYieldIn.isSneaking = ctx.isSneaking;
			(void)groundedDynamics.Update(gbdYieldIn, ctx.motion.settings->profile.bodyDynamics);
		}

		if (mode == DriveMode::kReleasing) {
			inertializer.Update(livePose, deltaTime, displayedPose);
			const bool stampUpper = !IsLowerBodyOnlyBankMode(releaseBankMode) &&
			                        ((ctx.externalLeaseMask & kOSFLease_YieldUpperBody) == 0u) &&
			                        !curInteractYield.animObjHeld &&
			                        !curInteractYield.powerCastHeld;
			const bool stampHeadNeck = !yieldHeadNeck;
			if (!stampUpper) {
				ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
			} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
				AerialBodyDynamicsController::ApplyToPose(
					displayedPose, aerialChain, airDynOut,
					/*combatLowerOnly=*/false, yieldHeadNeck,
					/*applyLegTrail=*/false, /*applyAdditiveGaze=*/true);
			}
			lastStampedUpperBody = stampUpper;
			lastStampedHeadNeck = stampHeadNeck;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (ctx.boneTrace) {
				ctx.boneTrace->simDtSec = deltaTime;
				ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kReleasing;
				if (inertializer.IsActive()) {
					ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kInertializerActive;
				}
				CaptureBoneTraceStage(ctx.boneTrace, Telemetry::BoneTraceStage::kPostIK);
			}
#endif
			StampDisplayedPose(modelNode, localBuf, stampUpper, stampHeadNeck);
			if (!inertializer.IsActive()) {
				mode = DriveMode::kInactive;
				activeBankMode = BankMode::kNone;
				releaseBankMode = BankMode::kNone;
				inertializer.Reset();
			} else {
				status.active = true;
			}
		} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
			ApplyAdditiveAerialOverlayToLiveRig(modelNode, localBuf, airDynOut, yieldHeadNeck);
		}
	}

	LocomotionDriver::LocomotionDriver() :
		m_impl(std::make_unique<Impl>())
	{}

	LocomotionDriver::~LocomotionDriver() = default;

	LocomotionDriver& LocomotionDriver::GetSingleton()
	{
		static LocomotionDriver instance;
		return instance;
	}

	bool LocomotionDriver::IsLoaded() const noexcept
	{
		return m_impl->loaded.load(std::memory_order_acquire);
	}

	void LocomotionDriver::OnWorldReset()
	{
		std::scoped_lock l{ m_impl->lock };
		Movement::Directional::SetSmoothMoverAllowed(false);
		Movement::Directional::SetCombatSmoothMoverAllowed(false);
		Movement::Directional::SetNativeMovementOverride(false);
		Movement::Directional::SetPowerTargetAimActive(false);
		Movement::Directional::SetSlideHeadingLock(false);
		PackEquipment::Reset();
		m_impl->binding.Invalidate();
		m_impl->sampleCache.Clear();
		m_impl->trajectory.Reset();
		m_impl->stopRotation = {};
		m_impl->wall.Reset();
		m_impl->jumpHandoff = {};
		m_impl->slideHandoff = {};
		m_impl->wallReach.Reset();
		m_impl->wallStep.Reset();
		m_impl->inertializer.Reset();
		m_impl->ResetPosePipeline(/*resetUpperBodyRelease=*/true, /*resetDynamics=*/true, /*resetArmClearance=*/true, /*softReleaseFeet=*/false);
		m_impl->footstepCtrl.Reset();
		m_impl->holsteredBank.airborne.Reset();
		m_impl->combatBank.airborne.Reset();
		m_impl->holsteredBank.slide.Reset();
		m_impl->combatBank.slide.Reset();
		m_impl->mode = DriveMode::kInactive;
		m_impl->activeBankMode = BankMode::kNone;
		m_impl->releaseBankMode = BankMode::kNone;
		m_impl->lastStampedUpperBody = true;
		m_impl->lastStampedHeadNeck = true;
		m_impl->localTimeSec = 0.0f;
		m_impl->playRate = 1.0f;
		m_impl->lastFrameSec = -1.0;
		m_impl->lastSearchSec = -1.0;
		m_impl->lastSwitchSec = -1.0;
		m_impl->lastInputChangeNs = 0;
		m_impl->dtSmoother.Reset();
		m_impl->zeroInputSinceSec = -1.0;
		m_impl->stopDebouncePending = false;
		m_impl->prevEffectiveSprint = false;
		m_impl->prevWalkMode = false;
		m_impl->prevIsSneaking = false;
		m_impl->prevSustainedCut90 = false;
		m_impl->prevEffectiveReversal = false;
		m_impl->prevStrafeReversal = false;
		m_impl->prevStrafeCut90 = false;
		m_impl->prevIsMoving = false;
		m_impl->standTurnStalled = false;
		m_impl->combatTurnGate.Reset();
		m_impl->slopeEstimator.Reset();
		m_impl->hasPrevLiveFk = false;
		m_impl->poseHistory.valid = false;
		m_impl->wasActiveLastFrame = false;
		m_impl->failedRig = {};
		m_impl->rigIncompatible = false;
		m_impl->interactionGuard.Reset();
		m_impl->curInteractYield = {};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_impl->diag.Reset();
#endif
		m_impl->lastGroundNormalWorld = { 0.0f, 0.0f, 1.0f };
		m_impl->hasLastGroundNormal = false;
		m_impl->footRayCache = {};
		m_impl->heightScaleComputed = false;
		m_impl->liveHeightScale = 1.0f;
		m_impl->handback.Reset();
	}

	void LocomotionDriver::CaptureExternalHandbackPose(RE::BGSModelNode* modelNode, double nowSec, float deltaTime) noexcept
	{
		std::scoped_lock l{ m_impl->lock };
		if (!m_impl->loaded.load(std::memory_order_relaxed) || !m_impl->holsteredBank.loaded ||
		    m_impl->mode != DriveMode::kInactive || !modelNode ||
		    !m_impl->EnsureBound(modelNode, /*allowIncompatibleNotice=*/false)) {
			return;
		}
		const float* localBuf = reinterpret_cast<const float*>(modelNode->rig->local->data);
		m_impl->CaptureExternalHandbackSnapshot(localBuf, nowSec, deltaTime);
	}

	bool LocomotionDriver::RestampCachedPose(RE::BGSModelNode* modelNode,
		const OSFLocomotionBlackboardV1& replay) noexcept
	{
		std::scoped_lock l{ m_impl->lock };
		if (m_impl->mode == DriveMode::kInactive || !modelNode || !modelNode->rig ||
		    !modelNode->rig->local || !modelNode->rig->local->data ||
		    !m_impl->binding.MatchesSkeleton(modelNode) || m_impl->binding.nodeCount != modelNode->nodes.size()) {
			return false;
		}
		auto* localBuf = reinterpret_cast<float*>(modelNode->rig->local->data);
		return m_impl->StampDisplayedPose(modelNode, localBuf, m_impl->lastStampedUpperBody,
			m_impl->lastStampedHeadNeck, &replay);
	}

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* modelNode, const FrameContext& rawCtx)
	{
		auto ctx = rawCtx;  // WallResponse may project intent along a wall while leaving input untouched.
		DriverStatus status{};
		Audio::FootstepKind pendingFootstep = Audio::FootstepKind::kNone;
		{
			std::scoped_lock l{ m_impl->lock };
			status.loaded = m_impl->loaded.load(std::memory_order_relaxed);
			status.enabled = status.loaded && State::InterOp::GameplayReady() && ctx.motion.settings && ctx.motion.settings->profile.enabled;
			status.visualHeadingRad = ctx.headingRad;
			const bool allowRigWarn = !ctx.isFirstPerson && (ctx.cameraState == RE::CameraState::kThirdPerson);
			if (!status.loaded || !ctx.motion.settings || !modelNode || !m_impl->EnsureBound(modelNode, allowRigWarn)) {
				Movement::Directional::ResetSettingsPose();
				m_impl->wall.Reset();
				m_impl->jumpHandoff = {};
				m_impl->slideHandoff = {};
				m_impl->holsteredBank.slide.OnYielded();
				m_impl->combatBank.slide.OnYielded();
				m_impl->wallReach.Reset();
				m_impl->wallStep.Reset();
				status.yieldReason = !status.loaded ? "dbUnloaded" : "incompatibleRig";
				Movement::Directional::SetRigCompatible(false);
				Movement::Directional::SetSmoothMoverAllowed(false);
				Movement::Directional::SetCombatSmoothMoverAllowed(false);
				Movement::Directional::SetNativeMovementOverride(false);
				Movement::Directional::SetPowerTargetAimActive(false);
				Movement::Directional::SetSlideHeadingLock(false);
				Movement::Directional::SetLoweredWeapon360Blocked(false);
				Movement::Directional::SetInteractionFacingBlocked(false);
				Audio::Footsteps::SetLocomotionActive(false);
				return status;
			}
			Movement::Directional::SetRigCompatible(true);

			float* localBuf = reinterpret_cast<float*>(modelNode->rig->local->data);
			const auto& authMotion = ctx.motion;
			float clampedDt = 1.0f / 60.0f;
			m_impl->AdvanceClockAndZHistory(ctx, clampedDt, authMotion.hasSimDt, authMotion.simDt);
			const auto& feelCfg = authMotion.settings->profile;

			const auto interactYield = m_impl->interactionGuard.Update({
				.nowSec = ctx.nowSec,
				.animObjActive = ctx.animObjActive,
				.powerCastActive = ctx.isPowerCasting,
				.furnitureExit = ctx.isFurnitureExit,
				.pairedAnim = ctx.isPairedAnim,
				.staggered = ctx.isStaggered,
				.paralyzed = ctx.player && ctx.player->IsParalyzed(),
				.bleedingOut = ctx.isBleedingOut,
				.holdSec = 0.20,
				.powerCastHoldSec = 0.12,
			});
			m_impl->curInteractYield = interactYield;

			const float rawMoveMag = Math::FastHypot(ctx.input.moveX, ctx.input.moveY);
			const bool rawHasMoveInput = Movement::HasActiveMoveInput(rawMoveMag);
			const bool stationaryAnimObj = interactYield.animObjHeld &&
			                               !rawHasMoveInput &&
			                               (m_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			const bool stationaryPowerCast = (ctx.weaponState == 0) &&
			                                 interactYield.powerCastHeld &&
			                                 !rawHasMoveInput &&
			                                 (m_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			const bool leaseYieldMovement = (ctx.externalLeaseMask & kOSFLease_YieldMovement) != 0u;
			const bool leaseYieldFullBody = (ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
			const bool leaseYieldAirborne = (ctx.externalLeaseMask & kOSFLease_YieldAirbornePose) != 0u;
			const bool baseCommon =
				status.enabled &&
				feelCfg.enableMotionMatching &&
				ctx.cameraState == RE::CameraState::kThirdPerson &&
				!ctx.isFirstPerson &&
				!ctx.isSittingOrSleeping && !ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!stationaryAnimObj &&
				!stationaryPowerCast &&
				!ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody;
			const bool forceTargetStrafe = ctx.isPowerTargetAim && interactYield.powerCastHeld;
			const bool wantsSlide = m_impl->slideHandoff.Update(
				feelCfg.slideAnimations, ctx.isSliding, m_impl->ActiveBank().slide);
			const BankMode targetBankMode = ResolveTargetBankMode(*m_impl, ctx, feelCfg, baseCommon, forceTargetStrafe, wantsSlide);
			const bool combatMode = IsStrafeBankMode(targetBankMode);
			const bool lowerBodyOnly = IsLowerBodyOnlyBankMode(targetBankMode);
			const DriveMode prevMode = m_impl->mode;
			const bool prevStampedUpper = m_impl->lastStampedUpperBody;

			const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
			const bool packChanged = targetBankMode != BankMode::kNone && m_impl->selectByState &&
				SelectPlayerPacks(ctx, combatMode, surface.context.View());
			if (targetBankMode != BankMode::kNone && (packChanged || targetBankMode != m_impl->activeBankMode)) {
				HandleBankModeTransition(*m_impl, ctx, localBuf, targetBankMode, prevStampedUpper);
			}

			// Start smooth upper-body yield/reacquire before SelectAndSampleClips overwrites displayedPose.
			if (targetBankMode != BankMode::kNone && !lowerBodyOnly && prevMode == DriveMode::kActive) {
				const bool leaseYieldUpperNow = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool vanillaUpperYieldNow = interactYield.animObjHeld || interactYield.powerCastHeld;
				const bool wantsUpperYieldNow = leaseYieldUpperNow || vanillaUpperYieldNow;
				if (!leaseYieldUpperNow && vanillaUpperYieldNow && prevStampedUpper && !m_impl->upperBodyRelease.IsReleasing()) {
					m_impl->upperBodyRelease.Start(m_impl->displayedPose, 0.09f);
				} else if (!wantsUpperYieldNow && !prevStampedUpper && !m_impl->upperBodyRelease.IsReacquiring()) {
					m_impl->CaptureLivePose(localBuf);
					m_impl->upperBodyRelease.StartReacquire(m_impl->livePose, 0.16f);
				}
			}

			auto& activeBank = m_impl->ActiveBank();
			const bool extDriveActive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active;
			const bool allowWall = targetBankMode == BankMode::kHolsteredFullBody &&
				ctx.player && authMotion.hasVelocity &&
				!leaseYieldMovement && !leaseYieldAirborne && !extDriveActive &&
				!(ctx.externalLeaseMask & (kOSFLease_YieldUpperBody | kOSFLease_PreserveTeleportVel)) &&
				!interactYield.animObjHeld && !interactYield.powerCastHeld &&
				!ctx.isSneaking && !ctx.input.IsHeld(Input::Action::kJump) && !ctx.input.IsHeld(Input::Action::kActivate) &&
				!activeBank.airborne.IsAirborneOrLanding() && !ctx.inJumpState && !ctx.isInAir &&
				(!ctx.hasSyncJumpState || ctx.syncJumpState == 0) &&
				(!ctx.hasIsTouchingGround || ctx.isTouchingGround) &&
				!ctx.isLandingGraph && !ctx.isMantling && !ctx.isZeroG && !ctx.isSwimming &&
				!ctx.isClimbingLadder && !ctx.isInCover && !ctx.isSliding && !activeBank.slide.IsActive() &&
				!ctx.isGravDashing && !ctx.isExternalGlide;
			UpdateWallResponseProbe(*m_impl, ctx, feelCfg, clampedDt, allowWall);

			const bool blocked = m_impl->wall.Blocked();
			const float matchMoveMag = blocked ? Math::FastHypot(ctx.input.moveX, ctx.input.moveY) : rawMoveMag;
			const bool inReversalPivot = !combatMode && !blocked && Movement::Directional::InReversalPivot();
			const float committedTurnSign = !combatMode && !blocked ? Movement::Directional::CommittedTurnSign() : 0.0f;
			const float activeTurnSign = !combatMode && !blocked ? Movement::Directional::ActiveTurnSign() : 0.0f;
			const bool walkMode = Movement::Directional::IsWalkMode();
			const float liveSpeedScale = Movement::Directional::LiveSpeedScale();
			const float desiredPhysSpeed = blocked ? Math::FastHypot(authMotion.velX, authMotion.velY) : Movement::Directional::DesiredTargetSpeedMps();
			const bool effectiveSprint = !ctx.isSneaking && Movement::HasActiveMoveInput(matchMoveMag) && !walkMode &&
			                             (ctx.isSprinting || (!combatMode && Movement::Directional::IsSprinting()));
			const bool likelyStationaryCombat = combatMode && (m_impl->mode == DriveMode::kActive) &&
			                                    !rawHasMoveInput &&
			                                    (m_impl->trajectory.SmoothedSpeedXY() < 0.30f);
			const float combatPreOffsetCw = (combatMode && m_impl->mode == DriveMode::kActive)
				? (likelyStationaryCombat
					? m_impl->offsetRoot.AbsorbedYawOffsetCw(ctx.headingRad)
					: m_impl->offsetRoot.VisualYawOffsetCw())
				: 0.0f;
			const float preVisualHeading = (m_impl->mode == DriveMode::kActive)
				? (combatMode
					? Math::Wrap2Pi(ctx.headingRad + combatPreOffsetCw)
					: m_impl->offsetRoot.VisualWorldHeading(ctx.headingRad))
				: ctx.headingRad;

			const auto& activeDb = activeBank.Motion().Database();
			const auto bankClipSpeeds = activeBank.Motion().ClipSpeeds();
			auto trajCfg = feelCfg.trajectory;
			surface.motion.ApplyTo(trajCfg.mover);
			trajCfg.walkClipSpeedMps = bankClipSpeeds.walk;
			trajCfg.jogClipSpeedMps = bankClipSpeeds.jog;
			trajCfg.sprintClipSpeedMps = bankClipSpeeds.sprint;
			Matching::QueryFeatures query{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryHistory);
				if (combatMode) {
					m_impl->trajectory.UpdateHistoryStrafe(
						Matching::TrajectoryPredictor::StrafeHistoryInput{
							.timeSec = ctx.nowSec,
							.capX = ctx.capsulePos.x,
							.capY = ctx.capsulePos.y,
							.headingRad = ctx.headingRad,
							.camYawRad = ctx.cameraYawRad,
							.moveX = ctx.input.moveX,
							.moveY = ctx.input.moveY,
							.sprintHeld = effectiveSprint,
							.walkMode = walkMode,
							.isCrouching = ctx.isSneaking,
							.hasNativeSpeed = ctx.hasNativeSpeed,
							.nativeSpeedMps = ctx.nativeSpeed,
							.offsetRootYawCw = combatPreOffsetCw,
							.hasAuthVel = authMotion.hasVelocity,
							.authVelX = authMotion.velX,
							.authVelY = authMotion.velY,
							.simDtSec = clampedDt,
						},
						query, trajCfg);
				} else {
					m_impl->trajectory.UpdateHistory(
						Matching::TrajectoryPredictor::HistoryInput{
							.timeSec = ctx.nowSec,
							.capX = ctx.capsulePos.x,
							.capY = ctx.capsulePos.y,
							.headingRad = preVisualHeading,
							.camYawRad = ctx.cameraYawRad,
							.moveX = ctx.input.moveX,
							.moveY = ctx.input.moveY,
							.sprintHeld = effectiveSprint,
							.walkMode = walkMode,
							.inReversalHint = inReversalPivot,
							.isCrouching = ctx.isSneaking,
							.committedTurnSign = committedTurnSign,
							.hasAuthVel = authMotion.hasVelocity,
							.authVelX = authMotion.velX,
							.authVelY = authMotion.velY,
							.speedScale = liveSpeedScale,
							.desiredPhysSpeedMps = desiredPhysSpeed,
							.capsuleTurnSign = activeTurnSign,
							.simDtSec = clampedDt,
							.moverState = (authMotion.hasMoverState && !blocked) ? &authMotion.moverState : nullptr,
							.outgoing = (static_cast<std::size_t>(m_impl->currentClip) < activeDb.clips.size())
								? &activeDb.clips[m_impl->currentClip] : nullptr,
						},
						query, trajCfg);
					CarryWalkSupport(query, m_impl->footLock);
				}
			}
			Movement::Directional::UpdateCapsuleVelocity(blocked ? rawCtx.motion.velX : m_impl->trajectory.SmoothedVelX(),
				blocked ? rawCtx.motion.velY : m_impl->trajectory.SmoothedVelY());

			float liveLFoot[3]{};
			float liveRFoot[3]{};
			const bool hasLiveFeet3D = GatherLiveFeet3D(*m_impl, activeDb, clampedDt, liveLFoot, liveRFoot);

			AirborneInput airIn{};
			airIn.nowSec = ctx.nowSec;
			airIn.dt = clampedDt;
			airIn.capsuleZ = ctx.capsulePos.z;
			airIn.actualSpeedXY = query.actualSpeedXY;
			airIn.desiredSpeedXY = query.desiredSpeedXY;
			if (targetBankMode == BankMode::kHolsteredFullBody && !ctx.isSneaking &&
			    !extDriveActive && !leaseYieldMovement && !leaseYieldAirborne && !leaseYieldFullBody) {
				airIn.travel.enabled = true;
				airIn.travel.visualHeading = preVisualHeading;
				airIn.travel.velX = m_impl->trajectory.SmoothedVelX();
				airIn.travel.velY = m_impl->trajectory.SmoothedVelY();
				airIn.travel.cameraYaw = ctx.cameraYawRad;
				airIn.travel.moveX = ctx.input.moveX;
				airIn.travel.moveY = ctx.input.moveY;
			}
			airIn.hasMoveIntent = query.isMoving;
			airIn.walkMode = combatMode ? query.walkMode : walkMode;
			airIn.sprintHeld = combatMode ? query.sprintHeld : effectiveSprint;
			airIn.isSneaking = ctx.isSneaking;
			airIn.jumpAnimations = feelCfg.jumpAnimations;
			airIn.jumpPressed = ctx.input.IsHeld(Input::Action::kJump);
			airIn.inReversal = combatMode ? query.strafeReversal : (inReversalPivot || query.inReversal);
			airIn.enteringFromYield = (m_impl->mode != DriveMode::kActive);
			airIn.inJumpState = ctx.inJumpState;
			airIn.hasSyncJumpState = ctx.hasSyncJumpState;
			airIn.syncJumpState = ctx.syncJumpState;
			airIn.hasIsTouchingGround = ctx.hasIsTouchingGround;
			airIn.isTouchingGround = ctx.isTouchingGround;
			airIn.isInAir = ctx.isInAir;
			airIn.isLandingGraph = ctx.isLandingGraph;
			airIn.hasGravityScale = ctx.hasGravityScale;
			airIn.nativeGravityScale = ctx.nativeGravityScale;
			airIn.isMantling = ctx.isMantling;
			airIn.isZeroG = ctx.isZeroG;
			airIn.isSwimming = ctx.isSwimming;
			airIn.isClimbingLadder = ctx.isClimbingLadder;
			airIn.isInCover = ctx.isInCover;
			const bool nativeSlide = ctx.isSliding &&
				(!wantsSlide || targetBankMode == BankMode::kNone || !activeBank.slide.IsConfigured());
			airIn.isSliding = nativeSlide;
			airIn.isGravDashing = ctx.isGravDashing;
			airIn.isExternalGlide = ctx.isExternalGlide;
			airIn.externalYieldAirborne = leaseYieldAirborne || leaseYieldFullBody;
			airIn.liveLFootY = liveLFoot[1];
			airIn.liveRFootY = liveRFoot[1];
			airIn.hasLiveFeet3D = hasLiveFeet3D;
			std::memcpy(airIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
			std::memcpy(airIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));

			const bool probeAirGround =
				activeBank.airborne.IsAirborneOrLanding() || ctx.inJumpState || ctx.isInAir ||
				(ctx.hasSyncJumpState && ctx.syncJumpState != 0);
			const bool probeSlideGround = wantsSlide && !nativeSlide;
			if (probeAirGround || probeSlideGround) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneGroundRay);
				RigMath::Vec3 probeNormal{ 0.0f, 0.0f, 1.0f };
				float probeDistM = 0.0f;
				float probePenM = 0.0f;
				if (m_impl->ProbeAirborneGroundDistance(ctx, probeDistM, probePenM, &probeNormal)) {
					if (probeAirGround) {
						airIn.hasGroundDistance = true;
						airIn.groundDistanceM = probeDistM;
						airIn.groundPenetrationM = probePenM;
					}
					if (probeSlideGround && probeDistM <= 0.45f) {
						m_impl->lastGroundNormalWorld = probeNormal;
						m_impl->hasLastGroundNormal = true;
					}
				}
			}

			const float projLocalTime = m_impl->localTimeSec + clampedDt * m_impl->playRate;
			AirborneStepResult airStep{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneUpdate);
				airStep = activeBank.airborne.Update(
					activeDb, airIn, m_impl->currentClip, projLocalTime, {}, &m_impl->jumpHandoff);
			}

			const bool externalMoveYield = leaseYieldMovement || extDriveActive || ctx.isGravDashing || ctx.isExternalGlide;
			SlideStepResult slideStep{};
			if (!nativeSlide && activeBank.slide.IsConfigured() && activeBank.slide.NeedsUpdate(ctx.isSliding)) {
				SlideInput slideIn{};
				slideIn.dt = clampedDt;
				slideIn.isSliding = ctx.isSliding;
				slideIn.isSneaking = ctx.isSneaking;
				slideIn.hasMoveIntent = query.isMoving;
				slideIn.walkMode = combatMode ? query.walkMode : walkMode;
				slideIn.sprintHeld = combatMode ? query.sprintHeld : effectiveSprint;
				slideIn.inReversal = combatMode ? query.strafeReversal : (inReversalPivot || query.inReversal);
				slideIn.hardCancel = (targetBankMode == BankMode::kNone) || airStep.ownsPose ||
				                     airStep.shouldYieldToVanilla || externalMoveYield;
				slideIn.actualSpeedXY = query.actualSpeedXY;
				slideIn.desiredSpeedXY = query.desiredSpeedXY;
				slideIn.headingRad = ctx.headingRad;
				slideIn.liveLFootY = liveLFoot[1];
				slideIn.liveRFootY = liveRFoot[1];
				slideIn.hasLiveFeet3D = hasLiveFeet3D;
				std::memcpy(slideIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
				std::memcpy(slideIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));
				slideIn.hasGroundNormal = m_impl->hasLastGroundNormal;
				slideIn.groundNormalWorld[0] = m_impl->lastGroundNormalWorld.x;
				slideIn.groundNormalWorld[1] = m_impl->lastGroundNormalWorld.y;
				slideIn.groundNormalWorld[2] = m_impl->lastGroundNormalWorld.z;
				slideStep = activeBank.slide.Update(activeDb, slideIn, m_impl->currentClip, projLocalTime);
			}

			const std::int8_t rawSlopeState = m_impl->UpdateSlopeGrade(
				ctx, clampedDt, airStep.isAirbornePose || airStep.isLandingPose || slideStep.ownsPose);
			query.slopeState = combatMode ? 0 : rawSlopeState;

			const bool wantsActive = targetBankMode != BankMode::kNone && !airStep.shouldYieldToVanilla &&
				(ctx.weaponState == 0 || feelCfg.enableCombatLocomotion || slideStep.ownsPose);
			const bool holsteredSmoothActive =
				wantsActive &&
				(targetBankMode == BankMode::kHolsteredFullBody ||
				 targetBankMode == BankMode::kWeaponLowered360LowerBody ||
				 (targetBankMode == BankMode::kHolsteredStrafeFullBody && Movement::Directional::IsEnabled()));
			const bool combatSmoothActive = wantsActive && !holsteredSmoothActive && combatMode;

			PopulateBaseTelemetryStatus(
				*m_impl, ctx, query, airIn, airStep,
				inReversalPivot, effectiveSprint, walkMode, liveSpeedScale, status);

			Movement::Directional::SetSneaking(ctx.isSneaking);
			const bool realNativeOverride =
				airStep.isAirbornePose ||
				slideStep.isSlidingPose ||
				airStep.shouldYieldToVanilla ||
				externalMoveYield ||
				ctx.isSittingOrSleeping || ctx.isScannerOpen ||
				interactYield.fullBodyActionHeld ||
				stationaryAnimObj ||
				stationaryPowerCast ||
				ctx.osfBlocksLocomotion ||
				leaseYieldFullBody;
			const bool allowPowerTargetAim =
				status.enabled && (ctx.weaponState == 0) &&
				!ctx.isFirstPerson &&
				ctx.cameraState == RE::CameraState::kThirdPerson &&
				!ctx.isSittingOrSleeping && !ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody &&
				!externalMoveYield &&
				!airStep.isAirbornePose &&
				!slideStep.isSlidingPose &&
				!airStep.shouldYieldToVanilla &&
				ctx.isPowerTargetAim &&
				interactYield.powerCastHeld;
			const bool isBoostOrGlide =
				(ctx.hasSyncJumpState && ctx.syncJumpState == 3) ||
				ctx.isExternalGlide ||
				airStep.yieldReason == AirborneYieldReason::kBoostPack ||
				airStep.yieldReason == AirborneYieldReason::kModdedJetpack ||
				airStep.yieldReason == AirborneYieldReason::kExternalGlide;
			const bool blockLowered360Special =
				ctx.isInCover || ctx.isZeroG || ctx.isSwimming ||
				ctx.isClimbingLadder || ctx.isMantling || ctx.isGravDashing ||
				isBoostOrGlide || ctx.isFurnitureExit || ctx.isPairedAnim ||
				ctx.isStaggered || ctx.isBleedingOut || interactYield.fullBodyActionHeld;
			Movement::Directional::SetInteractionFacingBlocked(interactYield.fullBodyActionHeld || stationaryAnimObj ||
				(stationaryPowerCast && !allowPowerTargetAim) || ctx.isInCover || nativeSlide ||
				ctx.isMantling || ctx.isClimbingLadder);
			Movement::Directional::SetLoweredWeapon360Blocked(blockLowered360Special);
			Movement::Directional::SetPowerTargetAimActive(allowPowerTargetAim);
			Movement::Directional::SetSlideHeadingLock(slideStep.isSlidingPose);
			Movement::Directional::SetNativeMovementOverride(realNativeOverride);
			// Pre-authorize the paired weapon-drawn SmoothMover mode while grounded so lowered-360 <-> combat-strafe carries velocity cleanly.
			const bool allow360Smooth =
				(holsteredSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kCombatLowerBody && m_impl->holsteredBank.loaded)) &&
				!airStep.isAirbornePose && !slideStep.isSlidingPose && !externalMoveYield;
			const bool allowCombatSmooth =
				(combatSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kWeaponLowered360LowerBody && m_impl->combatBank.loaded)) &&
				!airStep.isAirbornePose && !slideStep.isSlidingPose && !externalMoveYield;
			Movement::Directional::SetSmoothMoverAllowed(allow360Smooth);
			Movement::Directional::SetCombatSmoothMoverAllowed(allowCombatSmooth);
			if (blocked || !allow360Smooth || combatMode || realNativeOverride || blockLowered360Special ||
			    allowPowerTargetAim || airStep.ownsPose || slideStep.ownsPose || !activeDb.hasDirectionalStops) {
				query.stopFacing = {};
				query.crouchPivotHeading.reset();
				m_impl->stopRotation = {};
			}

			const Matching::ClipEntry* sampledClip = nullptr;
			if (wantsActive) {
				const Impl::PosePassInput pass{
					.modelNode = modelNode,
					.localBuf = localBuf,
					.ctx = ctx,
					.feelCfg = feelCfg,
					.airStep = airStep,
					.slideStep = slideStep,
					.deltaTime = clampedDt,
					.moveMag = matchMoveMag,
					.preVisualHeading = preVisualHeading,
					.impactPenetrationM = airIn.groundPenetrationM,
					.effectiveSprint = effectiveSprint,
					.walkMode = walkMode,
					.inReversalPivot = inReversalPivot,
					.combatMode = combatMode,
					.lowerBodyOnly = lowerBodyOnly,
				};
				Impl::SampledFrame sampled{};
				sampledClip = m_impl->SelectAndSampleClips(pass, query, sampled);
				if (sampledClip) {
					pendingFootstep = m_impl->ApplyPoseWarpingAndIK(pass, query, *sampledClip, sampled);

					status.active = true;
					const auto* primary = m_impl->blendStack.PrimarySlot();
					status.clipIndex = static_cast<std::int16_t>(primary ? primary->poseIndex : m_impl->currentClip);
					status.localTimeSec = m_impl->localTimeSec;
					status.localFrame = m_impl->localTimeSec * sampledClip->fps;
					status.playRate = m_impl->playRate;
					status.bankMode = ToPublicBankMode(m_impl->activeBankMode);
					status.visualHeadingRad = m_impl->offsetRoot.VisualWorldHeading(ctx.headingRad);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					status.lowerOwner = m_impl->ActiveLowerOwnerName();
					status.upperOwner = m_impl->ActiveUpperOwnerName(ctx, lowerBodyOnly);
					status.yieldReason = "none";
					status.secondary = m_impl->secondaryDbg;
					auto& ws = status.secondary.wallStudy;
					ws.braking = m_impl->wall.Braking() ? 1.f : 0.f;
					ws.airPhase = static_cast<float>(airStep.phase);
					ws.airYaw = preVisualHeading;
					ws.airVelX = airIn.travel.velX;
					ws.airVelY = airIn.travel.velY;
					ws.visualYaw = status.visualHeadingRad;
#endif
				}
			}
			if (!sampledClip) {
				if (wantsActive) {
					if (m_impl->mode != DriveMode::kActive) {
						m_impl->blendStack.Reset();
						m_impl->currentClip = -1;
					}
					Movement::Directional::SetSmoothMoverAllowed(false);
					Movement::Directional::SetCombatSmoothMoverAllowed(false);
					Movement::Directional::SetSlideHeadingLock(false);
				}
				m_impl->HandleYieldAndRelease(modelNode, localBuf, ctx, clampedDt, airStep, query, status);
				status.bankMode = ToPublicBankMode(m_impl->activeBankMode);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				status.lowerOwner = m_impl->ActiveLowerOwnerName();
				status.upperOwner = m_impl->ActiveUpperOwnerName(ctx, IsLowerBodyOnlyBankMode(m_impl->releaseBankMode));
#endif
			}
			Movement::Directional::EndSettingsCompose(
				authMotion.settings, HoldsMovementSettings(sampledClip, airStep.isLandingPose));
		}

		// Dispatch native BGSFootstepManager outside m_impl->lock.
		if (pendingFootstep != Audio::FootstepKind::kNone && ctx.player) {
			Audio::Footsteps::EmitFootstep(ctx.player, pendingFootstep);
		}
		return status;
	}
}
