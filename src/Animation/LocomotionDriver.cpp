#include "Animation/LocomotionDriverInternal.h"
#include "Animation/PoseStamp.h"
#include "Animation/StopFootLock.h"

#include "API/CharacterBus.h"
#include "API/MeleePose.h"
#include "Audio/FootstepAudioBridge.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/MovementOverlay.h"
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

		// The pose on screen while Starfield poses the arms: its upper body on our legs and waist.
		void CaptureCompositePose(Impl& self, const float* localBuf) noexcept
		{
			self.CaptureLivePose(localBuf);
			self.KeepDisplayedLowerBody();
		}

		void SeedCompositeLowerPose(Impl& self, const float* localBuf) noexcept
		{
			CaptureCompositePose(self, localBuf);
			self.inertializer.SeedDisplayed(self.livePose);
		}

		void HandleBankModeTransition(
			Impl&               self,
			const FrameContext& ctx,
			const float*        localBuf,
			BankMode            targetBankMode,
			bool                prevStampedUpper,
			bool                takesLegsBack) noexcept
		{
			if (self.mode == DriveMode::kActive &&
			    IsFullBodyBankMode(self.activeBankMode) &&
			    IsLowerBodyOnlyBankMode(targetBankMode)) {
				// Arms that Starfield already poses have nothing to blend from.
				if (prevStampedUpper) self.upperBodyRelease.Start(self.displayedPose, 0.12f);
				else self.upperBodyRelease.Reset();
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/false);
			} else if (self.mode == DriveMode::kActive &&
			           IsLowerBodyOnlyBankMode(self.activeBankMode) &&
			           IsFullBodyBankMode(targetBankMode)) {
				SeedCompositeLowerPose(self, localBuf);
				self.ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
			} else if (self.mode == DriveMode::kActive &&
			           IsLowerBodyOnlyBankMode(self.activeBankMode) &&
			           IsLowerBodyOnlyBankMode(targetBankMode)) {
				// The steps of a cut leave the legs in motion.
				if (!takesLegsBack) {
					self.LevelDisplayedLegs();
					self.inertializer.SeedDisplayed(self.displayedPose);
				}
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
			self.poseHistory.valid = false;
			self.lastSearchSec = -1.0;
			self.lastSwitchSec = -1.0;
			self.prevStrafeReversal = false;
			self.prevStrafeCut90 = false;
			self.standTurnStalled = false;
			self.combatTurnGate.SyncHeading(ctx.headingRad);
		}

		template <class ResolveWorldFn>
		void UpdateWallResponseProbe(
			Impl&                      self,
			FrameContext&              ctx,
			const Config::FeelProfile& feelCfg,
			float                      clampedDt,
			bool                       allowWall,
			ResolveWorldFn&&           resolvePhysWorld) noexcept
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverWallProbe);
			const auto& pos = ctx.capsulePos;
			self.wall.Update(allowWall, ctx.nowSec, clampedDt, pos.x, pos.y, pos.z, ctx.cameraYawRad,
				ctx.input.moveX, ctx.input.moveY, ctx.movement.motion.velX, ctx.movement.motion.velY,
				[&](float ux, float uy, float reach, float height) noexcept -> WallHit {
					void* world = resolvePhysWorld();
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
			// Other plugins see a slide in the blackboard flags. The player is on the ground.
			status.airbornePhase = airStep.phase == AirbornePhase::kSlide ? 0u : static_cast<std::uint8_t>(airStep.phase);
			status.inReversalPivot = inReversalPivot;
			status.boostPackActive = airStep.boosted;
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
			brake.Reset();
			crouchLift.Reset();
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
		void*               physWorld,
		float&              outDistM,
		float&              outPenetrationM) const noexcept
	{
		outDistM = 0.0f;
		outPenetrationM = 0.0f;
		if (!ctx.player || !physWorld) {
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
		return true;
	}

	SaberFootwork::Body LocomotionDriver::Impl::SaberBody(const FrameContext& ctx, bool lowerBodyOnly, float deltaTime) const noexcept
	{
		// The planned steps have the size of the bind pose, and the way of the body is in world metres.
		constexpr float kSizeOff = 0.02f;
		const auto& root = ctx.preRoot;
		const auto& motion = ctx.movement.motion;
		return {
			.at = { root.pos.x, root.pos.y },
			.heading = std::atan2(root.row1.x, root.row1.y),
			.speedMps = motion.hasVelocity ? std::hypot(motion.velX, motion.velY) : trajectory.SmoothedSpeedXY(),
			.dt = deltaTime,
			.canStep = lowerBodyOnly && mode == DriveMode::kActive && ctx.hasPreRoot && !ctx.isSneaking &&
				!ctx.inJumpState && !ctx.isInAir && !(ctx.hasSyncJumpState && ctx.syncJumpState != 0) && !ActiveBank().airborne.IsAirborneOrLanding() &&
				std::abs(root.scale - 1.0f) < kSizeOff && std::abs(liveHeightScale - 1.0f) < kSizeOff,
		};
	}

	// The foot lock puts the blend out of this pose on the ground again, which it is on already.
	void LocomotionDriver::Impl::LevelDisplayedLegs() noexcept
	{
		if (!saberFootwork) return;
		const auto& legs = saberFootwork->Legs();
		legs.Level(displayedPose, legs.Active() ? legs.SunkM() : footLock.HipsM());
	}

	// The clips went on unseen under the planned steps of a cut. Returns true when their legs are due on screen again.
	bool LocomotionDriver::Impl::TakeLegsBack(const SaberFootwork::Body& body, const Movement::CutSteps* steps) noexcept
	{
		if (!saberFootwork) return false;
		const auto end = saberFootwork->HandBack(body, steps);
		if (end == SaberFootwork::End::kNone) return false;
		Telemetry::DiagLog::SaberStepsEnd(end);
		const auto& legs = saberFootwork->Legs();
		legs.Level(displayedPose, legs.SunkM());
		inertializer.ChangeDisplayed([&](auto& pose) { legs.Level(pose, legs.SunkM()); });
		footLock.Restart(legs.SunkM());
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
	const char* LocomotionDriver::Impl::ActiveLowerOwnerName() const noexcept
	{
		if (mode == DriveMode::kReleasing) return "releasing";
		if (mode == DriveMode::kHoldingFurniturePose) return "furniture_pose";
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
		if (curInteractYield.armsHeld) return "arms_vanilla";
		if (lowerBodyOnly) return ctx.isScannerOpen ? "scanner_vanilla" : "weapon_vanilla";
		if (mode == DriveMode::kReleasing) return "releasing";
		if (mode == DriveMode::kHoldingFurniturePose) return "furniture_pose";
		return (activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "gasp_strafe" : "gasp_360";
	}
#endif

	void LocomotionDriver::Impl::HandleYieldAndRelease(
		const RE::BGSModelNode*       modelNode,
		float*                        localBuf,
		const FrameContext&           ctx,
		float                         deltaTime,
		const AirborneStepResult&     airStep,
		const LocomotionGateDecision& gate,
		bool                          releaseCombatPose,
		Matching::QueryFeatures&      query,
		DriverStatus&                 status) noexcept
	{
		const AirborneYieldReason airYieldReason = airStep.yieldReason;
		stopRotation = {};
		ForgetSaberSteps();
		Audio::Footsteps::SetLocomotionActive(false);
		footstepCtrl.Reset();
		const bool preserveYieldedAir =
			(airYieldReason == AirborneYieldReason::kBoostPack ||
			 airYieldReason == AirborneYieldReason::kModdedJetpack ||
			 airYieldReason == AirborneYieldReason::kGravDash ||
			 airYieldReason == AirborneYieldReason::kExternalGlide);
		holsteredBank.airborne.OnYielded(preserveYieldedAir);
		combatBank.airborne.OnYielded(preserveYieldedAir);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		diag.prevAirPhase = AirbornePhase::kGrounded;
		const char* const yieldReason = gate.yieldReason;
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
		if (mode == DriveMode::kActive || mode == DriveMode::kMelee) {
			const auto release = SelectPoseRelease(activeBankMode, mode == DriveMode::kMelee,
				releaseCombatPose, lastStampedUpperBody, externalFullBodyLease);
			float releaseDurSec = release.duration;
			if (externalFullBodyLease) {
				float hintSec = -1.0f;
				if (API::CharacterBus::GetSingleton().ConsumeEntryBlendSec(hintSec)) {
					releaseDurSec = hintSec;
				}
			}
			// A graph interruption can end a full-body attack before the
			// matcher can resume. Start a real release from the last strike.
			releaseBankMode = release.bank;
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
		const bool additiveFlightEligible = gate.additiveFlightEligible;
		const AerialDynamicsMode yieldAirMode = gate.yieldAirMode;

		AerialDynamicsInput airDynIn{};
		airDynIn.mode = yieldAirMode;
		airDynIn.dt = deltaTime;
		airDynIn.headingRad = ctx.headingRad;
		airDynIn.cameraYawRad = ctx.cameraYawRad;
		airDynIn.cameraPitchRad = ctx.cameraPitchRad;
		airDynIn.velX = trajectory.SmoothedVelX();
		airDynIn.velY = trajectory.SmoothedVelY();
		airDynIn.velZ = airStep.verticalVelMps;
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
			(void)groundedDynamics.Update(gbdYieldIn, ctx.movement.settings->profile.bodyDynamics);
		}

		if (mode == DriveMode::kReleasing) {
			inertializer.Update(livePose, deltaTime, displayedPose);
			const bool stampUpper = !IsLowerBodyOnlyBankMode(releaseBankMode) &&
			                        !YieldsUpperBody(ctx.externalLeaseMask);
			const bool stampHeadNeck = !yieldHeadNeck;
			if (!stampUpper) {
				ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
			} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
				AerialBodyDynamicsController::ApplyToPose(
					displayedPose, aerialChain, airDynOut,
					/*combatLowerOnly=*/false, yieldHeadNeck,
					/*applyLegTrail=*/false, /*applyAdditiveGaze=*/true);
			}
			HoldWeapon(ctx, localBuf, stampUpper);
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
		API::g_meleePoses.Reset();
		Movement::Directional::PublishAnimation({});
		PackEquipment::Reset();
		m_impl->binding.Invalidate();
		m_impl->sampleCache.Clear();
		m_impl->trajectory.Reset();
#if OSF_LOCOMOTION_VISUALS
		Telemetry::MovementView::Reset();
#endif
		m_impl->stopRotation = {};
		m_impl->wall.Reset();
		m_impl->jumpHandoff = {};
		m_impl->wallReach.Reset();
		m_impl->wallStep.Reset();
		m_impl->inertializer.Reset();
		m_impl->ResetPosePipeline(/*resetUpperBodyRelease=*/true, /*resetDynamics=*/true, /*resetArmClearance=*/true, /*softReleaseFeet=*/false);
		m_impl->footstepCtrl.Reset();
		m_impl->ForgetSaberSteps();
		m_impl->holsteredBank.airborne.Reset();
		m_impl->combatBank.airborne.Reset();
		m_impl->mode = DriveMode::kInactive;
		m_impl->activeBankMode = BankMode::kNone;
		m_impl->releaseBankMode = BankMode::kNone;
		m_impl->lastStampedUpperBody = true;
		m_impl->lastStampedHeadNeck = true;
		m_impl->lastStampedFirstPerson = false;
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
		m_impl->slidePitchRad = 0.0f;
		m_impl->hasPrevLiveFk = false;
		m_impl->poseHistory.valid = false;
		m_impl->wasActiveLastFrame = false;
		m_impl->failedRig = {};
		m_impl->rigIncompatible = false;
		m_impl->interactionGuard.Reset();
		m_impl->meleeAttack = {};
		m_impl->meleePlayback = {};
		m_impl->guardBlend = {};
		m_impl->strikeSupport = {};
		m_impl->ResetSteps();
		m_impl->curInteractYield = {};
		m_impl->primaryWeapon = {};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_impl->diag.Reset();
#endif
		m_impl->lastGroundNormalWorld = { 0.0f, 0.0f, 1.0f };
		m_impl->hasLastGroundNormal = false;
		m_impl->footRayCache = {};
		m_impl->heightScaleComputed = false;
		m_impl->liveHeightScale = 1.0f;
		m_impl->playerAudience = Audience::Universal;
		m_impl->playerBodyBulk = 0.0f;
		m_impl->handback.Reset();
		m_impl->furniturePose.clear();
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
	CompareSet LocomotionDriver::NextCompareSet() noexcept
	{
		using enum CompareSet;
		const auto current = m_impl->compareSet.load();
		const auto next = current == kPacks ? kComparePacks : current == kComparePacks ? kVanilla : kPacks;
		m_impl->compareSet.store(next);
		return next;
	}

	CompareSet LocomotionDriver::CurrentCompareSet() const noexcept { return m_impl->compareSet.load(); }

	std::string_view LocomotionDriver::PackNames(CompareSet set) const noexcept
	{
		switch (set) {
		case CompareSet::kPacks: return m_impl->packNames;
		case CompareSet::kComparePacks: return m_impl->comparePackNames;
		default: return {};
		}
	}
#endif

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

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* modelNode, FrameContext& ctx)
	{
#if OSF_LOCOMOTION_VISUALS
		const auto rawCtx = ctx;
#endif
		const bool firstPersonPose = ctx.cameraState == RE::CameraState::kFirstPerson &&
			(ctx.externalLeaseMask & kOSFLease_FirstPersonPose) != 0u;
		if (firstPersonPose) ctx.cameraPitchRad = 0.0f;  // Looking down would bend the torso into the camera.
		DriverStatus status{};
		const bool extDriveActive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active;
		Audio::FootstepKind pendingFootstep = Audio::FootstepKind::kNone;
		{
			std::scoped_lock l{ m_impl->lock };
			if (m_impl->mode == DriveMode::kHoldingFurniturePose) m_impl->mode = DriveMode::kInactive;
			status.loaded = m_impl->loaded.load(std::memory_order_relaxed);
			status.enabled = status.loaded && State::InterOp::GameplayReady() && ctx.movement.settings && ctx.movement.settings->profile.enabled;
			status.visualHeadingRad = ctx.headingRad;
			const bool thirdPerson = !ctx.isFirstPerson && (ctx.cameraState == RE::CameraState::kThirdPerson);
			if (!status.loaded || !ctx.movement.settings || !modelNode || !m_impl->EnsureBound(modelNode, thirdPerson)) {
				Telemetry::DiagLog::Count(Telemetry::DiagLog::kPoseWithoutRig);
				Movement::Directional::ResetSettingsPose();
				m_impl->meleeAttack = {};
				m_impl->meleePlayback = {};
				m_impl->guardBlend = {};
				m_impl->strikeSupport = {};
				m_impl->ResetSteps();
				m_impl->wall.Reset();
				m_impl->jumpHandoff = {};
				m_impl->wallReach.Reset();
				m_impl->wallStep.Reset();
				m_impl->ForgetSaberSteps();
				status.yieldReason = !status.loaded ? "dbUnloaded" : "incompatibleRig";
				Movement::Directional::PublishAnimation({
					.capsuleVelX = m_impl->trajectory.SmoothedVelX(),
					.capsuleVelY = m_impl->trajectory.SmoothedVelY(),
				});
				Audio::Footsteps::SetLocomotionActive(false);
				return status;
			}

			float* localBuf = reinterpret_cast<float*>(modelNode->rig->local->data);
			m_impl->lastStampedFirstPerson = firstPersonPose;
			const auto& authMotion = ctx.movement.motion;
			const auto& steering = ctx.movement.steering;
			const auto& camera = ctx.movement.camera;
			float clampedDt = 1.0f / 60.0f;
			m_impl->AdvanceClockAndZHistory(ctx, clampedDt, authMotion.hasSimDt, authMotion.simDt);
			const auto& feelCfg = ctx.movement.settings->profile;

			const float rawMoveMag = Math::FastHypot(ctx.input.moveX, ctx.input.moveY);
			const bool rawHasMoveInput = Movement::HasActiveMoveInput(rawMoveMag);

			// Sampled while holstered too, so the answer is ready when the weapon comes up.
			m_impl->primaryWeapon = PackEquipment::Sample(ctx.nowSec, m_impl->weaponTypes);
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (auto& diag = m_impl->diag; diag.weaponLogCount < 200u &&
				(diag.loggedWeapon.id != m_impl->primaryWeapon.id || diag.loggedWeaponRig != m_impl->binding.weaponRig)) {
				++diag.weaponLogCount;
				diag.loggedWeapon = m_impl->primaryWeapon;
				diag.loggedWeaponRig = m_impl->binding.weaponRig;
				REX::INFO("[Locomotion] Primary weapon {:08X} (category={}, swings={}), weapon bone {}, rigBones={}, nodes={}",
					diag.loggedWeapon.id, static_cast<unsigned>(diag.loggedWeapon.category.type), diag.loggedWeapon.category.swings,
					diag.loggedWeaponRig, m_impl->binding.rigBoneCount, m_impl->binding.nodeCount);
			}
#endif
			const bool loweredWeapon360 = ctx.weaponState != 0u && camera.loweredWeapon360;
			const bool freeArms = ctx.weaponState != 0u && !firstPersonPose && !ctx.isScannerOpen &&
				m_impl->primaryWeapon.CanSwingArms(loweredWeapon360 && (ctx.isWeaponLowered || !camera.saberAssist), m_impl->binding.CanHoldWeapon());
			const bool armsBusy = ctx.weaponState != kWeaponDrawn || ctx.isAttackingOrBlocking ||
				ctx.isPowerCasting || ctx.animObjActive ||
				ctx.input.IsHeld(Input::Action::kPrimaryAttack) || ctx.input.IsHeld(Input::Action::kSecondaryAttack) ||
				ctx.input.IsHeld(Input::Action::kMelee) || ctx.input.IsHeld(Input::Action::kAltAttack);
			const bool armsSwinging = !ctx.isSneaking &&
				(rawHasMoveInput || m_impl->trajectory.SmoothedSpeedXY() >= 0.25f);

			const bool paralyzed = ctx.player && ctx.player->IsParalyzed();
			const auto interactYield = m_impl->interactionGuard.Update({
				.nowSec = ctx.nowSec,
				.firstPersonPose = firstPersonPose,
				.animObjActive = ctx.animObjActive,
				.powerCastActive = ctx.isPowerCasting,
				.furnitureExit = ctx.isFurnitureExit,
				.pairedAnim = ctx.isPairedAnim,
				.staggered = ctx.isStaggered,
				.paralyzed = paralyzed,
				.bleedingOut = ctx.isBleedingOut,
				.freeArms = freeArms,
				.armsBusy = armsBusy,
				.armsSwinging = armsSwinging,
				.holdSec = 0.20,
				.powerCastHoldSec = 0.12,
			});
			m_impl->curInteractYield = interactYield;

			if (ctx.player) {
				const auto base = ctx.player->GetBaseObject();
				const auto* npc = base ? base->As<RE::TESNPC>() : nullptr;
				if (npc) {
					const auto sex = npc->GetSex();
					if (sex == RE::SEX::kFemale) m_impl->playerAudience = Audience::Female;
					else if (sex == RE::SEX::kMale) m_impl->playerAudience = Audience::Male;
					else m_impl->playerAudience = Audience::Universal;
					m_impl->playerBodyBulk = ArmClearanceController::BodyBulk(npc->morphWeight.muscular, npc->morphWeight.fat);
				}
			}

			// Decide ownership from this frame's winning combat idle, even if we used the travel bank last frame.
			const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
			const PackState packState{ m_impl->playerAudience, ctx.isWearingSpacesuit, ctx.weaponState != 0,
				PackState::LowGravity(ctx.hasGravityScale, ctx.nativeGravityScale, ctx.isZeroG),
				m_impl->primaryWeapon.id, m_impl->primaryWeapon.category.type, surface.context.View() };
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto& packs = m_impl->compareSet.load() == CompareSet::kComparePacks ? m_impl->comparePacks : m_impl->packs;
#else
			const auto& packs = m_impl->packs;
#endif
			const auto selected = status.enabled && feelCfg.enableMotionMatching ? packs.Select(packState) : AnimPacks::Selection{};
			const bool nativeMelee = feelCfg.enableCombatLocomotion && ctx.weaponState == kWeaponDrawn &&
				selected.UsesNativeMelee(packState, thirdPerson);
			const auto* motions = nativeMelee && m_impl->binding.CanHoldWeapon() &&
				m_impl->playerAudience != Audience::Universal ? selected.melee : nullptr;
			std::int32_t blockLock = 0;
			std::int32_t marker = 0;
			if (nativeMelee && ctx.player) {
				static const RE::BSFixedString lockName{ "bDontAllowBlock" };
				if (!ctx.player->GetGraphVariableImplInt(lockName, blockLock)) blockLock = 0;
				if (motions) {
					static const RE::BSFixedString markerName{ "bTailAttack" };
					if (!ctx.player->GetGraphVariableImplInt(markerName, marker)) marker = 0;
				}
			}
			const bool nativeAttack = m_impl->meleeAttack.Update(
				nativeMelee ? packState.weapon : 0u, ctx.nowSec, ctx.isAttacking, blockLock);

			LocomotionGateInput gateIn{
				.driverEnabled = status.enabled,
				.enableMotionMatching = feelCfg.enableMotionMatching,
				.enableCombatLocomotion = feelCfg.enableCombatLocomotion,
				.directionalEnabled = camera.directionalEnabled,
				.loweredWeapon360Active = loweredWeapon360 && !motions,
				.holsteredBankLoaded = m_impl->holsteredBank.loaded,
				.combatBankLoaded = m_impl->combatBank.loaded,
				.hasPlayer = (ctx.player != nullptr),
				.hasAuthVelocity = authMotion.hasVelocity,
				.isThirdPerson = (ctx.cameraState == RE::CameraState::kThirdPerson),
				.isFirstPerson = ctx.isFirstPerson,
				.firstPersonPose = firstPersonPose,
				.weaponState = ctx.weaponState,
				.freeArms = freeArms && !motions,
				.isSittingOrSleeping = ctx.isSittingOrSleeping,
				.furnitureStage = ctx.furnitureStage,
				.starfieldShowsBody = camera.starfieldShowsBody,
				.isScannerOpen = ctx.isScannerOpen,
				.isCarryingObject = ctx.isCarryingObject,
				.isFurnitureExit = ctx.isFurnitureExit,
				.isPairedAnim = ctx.isPairedAnim,
				.isBleedingOut = ctx.isBleedingOut,
				.isStaggered = ctx.isStaggered,
				.isParalyzed = paralyzed,
				.fullBodyActionHeld = interactYield.fullBodyActionHeld,
				.animObjHeld = interactYield.animObjHeld,
				.powerCastHeld = interactYield.powerCastHeld,
				.isPowerTargetAim = ctx.isPowerTargetAim,
				.osfBlocksLocomotion = ctx.osfBlocksLocomotion,
				.externalLeaseMask = ctx.externalLeaseMask,
				.extDriveActive = extDriveActive,
				.rawHasMoveInput = rawHasMoveInput,
				.smoothedSpeedXY = m_impl->trajectory.SmoothedSpeedXY(),
				.isSneaking = ctx.isSneaking,
				.jumpKeyHeld = ctx.input.IsHeld(Input::Action::kJump),
				.activateKeyHeld = ctx.input.IsHeld(Input::Action::kActivate),
				.inJumpState = ctx.inJumpState,
				.isInAir = ctx.isInAir,
				.hasSyncJumpState = ctx.hasSyncJumpState,
				.syncJumpState = ctx.syncJumpState,
				.hasIsTouchingGround = ctx.hasIsTouchingGround,
				.isTouchingGround = ctx.isTouchingGround,
				.isLandingGraph = ctx.isLandingGraph,
				.isMantling = ctx.isMantling,
				.isZeroG = ctx.isZeroG,
				.isSwimming = ctx.isSwimming,
				.isClimbingLadder = ctx.isClimbingLadder,
				.isInCover = ctx.isInCover,
				.isSliding = ctx.isSliding,
				.isGravDashing = ctx.isGravDashing,
				.isExternalGlide = ctx.isExternalGlide,
			};
			const bool meleeAllowed = motions && !interactYield.fullBodyActionHeld &&
				!interactYield.animObjHeld && !interactYield.powerCastHeld &&
				!ctx.isScannerOpen && !ctx.isCarryingObject && !ctx.isSittingOrSleeping &&
				!gateIn.jumpKeyHeld && !ctx.inJumpState && !ctx.isInAir && !ctx.isLandingGraph &&
				!ctx.isZeroG && !ctx.isSwimming && !ctx.isMantling && !ctx.isClimbingLadder &&
				!ctx.isSliding && !ctx.isInCover && !ctx.isGravDashing && !ctx.isExternalGlide &&
				!ctx.osfBlocksLocomotion && !extDriveActive &&
				!(ctx.externalLeaseMask & (kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose |
					kOSFLease_YieldUpperBody | kOSFLease_YieldHeadNeck | kOSFLease_YieldAirbornePose));
			const bool blocking = ctx.isAttackingOrBlocking && !ctx.isAttacking;
			const bool attackAllowed = meleeAllowed && !blocking;
			const bool guardHeld = ctx.input.IsHeld(Input::Action::kSecondaryAttack);
			auto attack = m_impl->meleePlayback.Update(attackAllowed ? motions : nullptr,
				static_cast<unsigned>(packState.player), packState.weapon, marker, blockLock,
				authMotion.hasSimDt ? authMotion.simDt : clampedDt, guardHeld);
			// A v2 light has no block lock. Leave the matcher and the step player
			// running even between combo markers and on the input tick before lead.
			const bool committed = attack.clip && !attack.freeLight;
			const auto* directional = attack.freeLight ? motions->Directional(attack.clip->lead) : nullptr;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (!motions) m_impl->diag.loggedLightWeapon = 0;
#endif
			const bool faceTravel = meleeAllowed && motions->faceTravel && camera.directionalEnabled &&
				!ctx.isSneaking && !ctx.isPowerTargetAim && !ctx.isPowerCasting && !ctx.animObjActive;
			const Math::Vec2 stick{ ctx.input.moveX, ctx.input.moveY };
			const auto facing = m_impl->meleeSteering.Update({
				.weapon = faceTravel ? packState.weapon : 0u,
				.stick = stick, .camera = ctx.cameraYawRad, .heading = ctx.headingRad,
				.moving = rawHasMoveInput, .guarding = guardHeld || blocking,
				.light = attack.freeLight, .atContact = attack.freeLight && attack.frame >= attack.clip->hit,
				.committed = committed,
				.sprintAttack = committed && attack.clip->lead == 17, .entering = attack.entering,
				.spinSign = directional ? directional->spinSign : 0.f,
				.windupSec = directional ? (attack.clip->hit - attack.frame) / attack.clip->fps : 0.f });
			// Keep the original camera-relative controls until free orbit is
			// actually armed. The filter always consumes the unmodified stick.
			const bool independent = facing.active && camera.meleeOrbit;
			// Keep the mover in travel space through a cut. Beginning a light on
			// held strafe must not create a forward-to-side pivot or a second launch.
			const bool travelSteps = independent && !facing.guarding;
			const auto stepStick = travelSteps ? Math::Vec2{ 0.f, rawMoveMag } : stick;
			const float stepYaw = travelSteps ? m_impl->meleeSteering.TravelYaw() : ctx.cameraYawRad;
			// The receiving loop, like the full-body cut, is relative to the
			// turning character. Travel may cross the aim axis in either direction.
			const auto gaitStick = independent && facing.light ?
				Math::Turned(stepStick, stepYaw - ctx.headingRad) : stepStick;
			const bool freeTravel = motions && motions->freeformLights && !committed && blockLock == 0;
			gateIn.fullBodyActionHeld |= committed || (nativeAttack && !freeTravel && !attack.freeLight);
			if (!committed && m_impl->mode == DriveMode::kMelee) m_impl->heldWeapon.reset();
			const BankGateDecision bankGate = EvaluateBankGate(gateIn);
			const BankMode targetBankMode = bankGate.targetBankMode;
			const bool combatMode = bankGate.combatMode;
			const bool lowerBodyOnly = bankGate.lowerBodyOnly;
			const FurniturePose furniturePose = EvaluateFurniturePose(gateIn, bankGate);
			if (furniturePose == FurniturePose::kForget) {
				m_impl->furniturePose.clear();
			} else if (furniturePose == FurniturePose::kCapture) {
				m_impl->CaptureLivePose(localBuf);
				m_impl->furniturePose = m_impl->livePose;
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (std::exchange(m_impl->diag.loggedFurniturePose, furniturePose) != furniturePose) {
				static constexpr std::array kNames{ "forget", "keep", "capture", "hold" };
				REX::INFO("[Locomotion] Furniture pose: {} (stage={}, cam={}, recorded={}, action={}, scene={})",
					kNames[static_cast<std::size_t>(furniturePose)], static_cast<unsigned>(ctx.furnitureStage), ctx.cameraState,
					!m_impl->furniturePose.empty(), interactYield.fullBodyActionHeld, ctx.osfBlocksLocomotion);
			}
#endif
			const DriveMode prevMode = m_impl->mode;
			const bool prevStampedUpper = m_impl->lastStampedUpperBody;

			const auto  saberBody = m_impl->SaberBody(ctx, lowerBodyOnly && !firstPersonPose, clampedDt);
			const auto* cutSteps = authMotion.hasVelocity && authMotion.cutSteps ? &*authMotion.cutSteps : nullptr;
			const bool  takesLegsBack = targetBankMode != BankMode::kNone && m_impl->TakeLegsBack(saberBody, cutSteps);

			const auto* nextBank = !combatMode ? selected.holstered : firstPersonPose ? selected.firstPerson : selected.combat;
			const bool packChanged = targetBankMode != BankMode::kNone &&
				ActivatePlayerBank(nextBank, packState, combatMode, firstPersonPose);
			if (targetBankMode != BankMode::kNone && (takesLegsBack || packChanged || targetBankMode != m_impl->activeBankMode)) {
				HandleBankModeTransition(*m_impl, ctx, localBuf, targetBankMode, prevStampedUpper, takesLegsBack);
			}

			// Start smooth upper-body yield/reacquire before SelectClip overwrites displayedPose.
			if (targetBankMode != BankMode::kNone && !lowerBodyOnly && prevMode == DriveMode::kActive) {
				const bool leaseYieldUpperNow = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool vanillaUpperYieldNow = interactYield.YieldsUpperBody();
				// A punch needs the arms at once. Coming to rest or setting off can take its time.
				const bool easeArms = freeArms && !armsBusy;
				const bool wantsUpperYieldNow = leaseYieldUpperNow || vanillaUpperYieldNow;
				if (!leaseYieldUpperNow && vanillaUpperYieldNow && prevStampedUpper && !m_impl->upperBodyRelease.IsReleasing()) {
					m_impl->upperBodyRelease.Start(m_impl->displayedPose, easeArms ? 0.25f : 0.09f);
				} else if (!wantsUpperYieldNow && !m_impl->upperBodyRelease.IsReacquiring()) {
					const float reacquireSec = easeArms ? 0.25f : 0.16f;
					if (m_impl->upperBodyRelease.IsReleasing()) {
						m_impl->upperBodyRelease.StartReacquire(m_impl->displayedPose, reacquireSec);
					} else if (!prevStampedUpper) {
						CaptureCompositePose(*m_impl, localBuf);
						m_impl->upperBodyRelease.StartReacquire(m_impl->livePose, reacquireSec);
					}
				}
			}

			void* cachedPhysWorld = nullptr;
			bool physWorldResolved = false;
			auto resolvePhysWorld = [&]() noexcept -> void* {
				if (!physWorldResolved) {
					cachedPhysWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
					physWorldResolved = true;
				}
				return cachedPhysWorld;
			};

			auto& activeBank = m_impl->ActiveBank();
			const bool allowWall = EvaluateWallProbeAllowed(
				gateIn, bankGate, activeBank.airborne.IsAirborneOrLanding());
			// Blocked movement feeds back the capsule velocity before wall projection.
			const float capsuleVelX = authMotion.velX;
			const float capsuleVelY = authMotion.velY;
			UpdateWallResponseProbe(*m_impl, ctx, feelCfg, clampedDt, allowWall, resolvePhysWorld);

			const bool blocked = m_impl->wall.Blocked();
			const float matchMoveMag = blocked ? Math::FastHypot(ctx.input.moveX, ctx.input.moveY) : rawMoveMag;
			const bool inReversalPivot = !combatMode && !blocked && steering.reversalPivot;
			const float committedTurnSign = !combatMode && !blocked ? steering.committedTurnSign : 0.0f;
			const float activeTurnSign = !combatMode && !blocked ? steering.activeTurnSign : 0.0f;
			const bool walkMode = steering.walkMode;
			const float liveSpeedScale = steering.speedScale;
			const float desiredPhysSpeed = blocked ? Math::FastHypot(authMotion.velX, authMotion.velY) : steering.targetSpeedMps;
			const bool effectiveSprint = !ctx.isSneaking && Movement::HasActiveMoveInput(matchMoveMag) && !walkMode &&
			                             (ctx.isSprinting || (!combatMode && steering.sprinting));
			const bool likelyStationaryCombat = combatMode && (m_impl->mode == DriveMode::kActive) &&
			                                    !rawHasMoveInput &&
			                                    (m_impl->trajectory.SmoothedSpeedXY() < 0.30f);
			if (firstPersonPose) {
				m_impl->travelFacing.Update(ctx.input.moveX, ctx.input.moveY, activeBank.airborne.Phase());
			} else {
				m_impl->travelFacing = {};
			}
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
			const float combatRun = motions && combatMode && !ctx.isSneaking && !effectiveSprint && !walkMode &&
				rawHasMoveInput ? activeBank.Motion().CombatRunSpeed(gaitStick.x, gaitStick.y) : 0.0f;
			auto trajCfg = feelCfg.trajectory;
			surface.motion.ApplyTo(trajCfg.mover);
			trajCfg.walkClipSpeedMps = bankClipSpeeds.walk;
			trajCfg.jogClipSpeedMps = bankClipSpeeds.jog;
			trajCfg.sprintClipSpeedMps = bankClipSpeeds.sprint;
			trajCfg.walkStrideScale *= bankClipSpeeds.walkStride;
			trajCfg.forwardClips = activeBank.Motion().ForwardClips();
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
							.camYawRad = independent && !rawHasMoveInput ? ctx.headingRad : ctx.cameraYawRad,
							.moveX = ctx.input.moveX,
							.moveY = ctx.input.moveY,
							.sprintHeld = effectiveSprint,
							.walkMode = walkMode,
							.isCrouching = ctx.isSneaking,
							.hasNativeSpeed = ctx.hasNativeSpeed,
							.nativeSpeedMps = combatRun > 0.0f ? std::min(ctx.nativeSpeed, combatRun) : ctx.nativeSpeed,
							.runClipSpeedMps = combatRun,
							.offsetRootYawCw = m_impl->StrafeQueryOffsetCw(ctx.headingRad, firstPersonPose, likelyStationaryCombat),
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
			Movement::AnimationFeedback feedback{
				.rigCompatible = true,
				.capsuleVelX = blocked ? capsuleVelX : m_impl->trajectory.SmoothedVelX(),
				.capsuleVelY = blocked ? capsuleVelY : m_impl->trajectory.SmoothedVelY(),
			};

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
			    !extDriveActive && !bankGate.leaseYieldMovement && !bankGate.leaseYieldAirborne && !bankGate.leaseYieldFullBody) {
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
			airIn.jumpAnimations = feelCfg.enableMotionMatching && feelCfg.jumpAnimations;
			airIn.firstPersonPose = firstPersonPose;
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
			airIn.isSliding = ctx.isSliding;
			airIn.isGravDashing = ctx.isGravDashing;
			airIn.isExternalGlide = ctx.isExternalGlide;
			airIn.externalYieldAirborne = bankGate.leaseYieldAirborne || bankGate.leaseYieldFullBody;
			airIn.liveLFootY = liveLFoot[1];
			airIn.liveRFootY = liveRFoot[1];
			airIn.hasLiveFeet3D = hasLiveFeet3D;
			std::memcpy(airIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
			std::memcpy(airIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));

			if (activeBank.airborne.IsAirborneOrLanding() || ctx.inJumpState || ctx.isInAir ||
			    (ctx.hasSyncJumpState && ctx.syncJumpState != 0)) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneGroundRay);
				float probeDistM = 0.0f;
				float probePenM = 0.0f;
				if (m_impl->ProbeAirborneGroundDistance(ctx, resolvePhysWorld(), probeDistM, probePenM)) {
					airIn.hasGroundDistance = true;
					airIn.groundDistanceM = probeDistM;
					airIn.groundPenetrationM = probePenM;
				}
			}

			const float projLocalTime = m_impl->localTimeSec + clampedDt * m_impl->playRate;
			AirborneStepResult airStep{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneUpdate);
				airStep = activeBank.airborne.Update(
					activeDb, airIn, m_impl->currentClip, projLocalTime, {}, &m_impl->jumpHandoff);
			}

			const std::int8_t rawSlopeState = m_impl->UpdateSlopeGrade(
				ctx, clampedDt, airStep.phase != AirbornePhase::kSlide && (airStep.isAirbornePose || airStep.isLandingPose));
			query.slopeState = combatMode ? 0 : rawSlopeState;
			// Keep the pack's carry through a strafe and back into its idle.
			// This also releases the draw pose's pins as the stance settles.
			const bool meleeIdle = attackAllowed && combatMode && !rawHasMoveInput && !ctx.isSneaking && !airStep.ownsPose;
			query.loopsOnly = firstPersonPose || meleeIdle || travelSteps || (combatRun > 0.0f && gaitStick.y < 0.5f * rawMoveMag);

			const LocomotionGateDecision gate = EvaluateLocomotionGate(
				gateIn, bankGate, airStep, blocked, activeDb.hasDirectionalStops);

			PopulateBaseTelemetryStatus(
				*m_impl, ctx, query, airIn, airStep,
				inReversalPivot, effectiveSprint, walkMode, liveSpeedScale, status);

			feedback.smoothMoverAllowed = gate.allow360Smooth;
			feedback.combatSmoothAllowed = gate.allowCombatSmooth;
			if (gate.allowCombatSmooth) feedback.combatRunMps = combatRun;
			feedback.nativeMovementOverride = gate.realNativeOverride;
			feedback.powerTargetAimActive = gate.allowPowerTargetAim;
			feedback.loweredWeapon360Blocked = gate.blockLowered360Special || motions;
			feedback.loweredArmsRun = m_impl->primaryWeapon.category.type == WeaponType::Pistol;
			// The assist steers the five stock Genesis cuts using their own timing and stride.
			feedback.oneHandedMelee = !nativeMelee && packState.weaponType == WeaponType::Melee && m_impl->primaryWeapon.category.swings;
			feedback.facingBlockers = gate.facingBlockers;
			// Only the attack's own hold can coexist with orbit. Real
			// interactions have already denied meleeAllowed above.
			if (facing.active && !airStep.ownsPose && !airStep.shouldYieldToVanilla) {
				if (gateIn.fullBodyActionHeld) feedback.facingBlockers &= ~Movement::kBlockInteractionEnd;
				if (!feedback.facingBlockers) feedback.meleeFacing = facing;
			}
			if (!gate.allowDirectionalStops) {
				query.stopFacing = {};
				query.crouchPivotHeading.reset();
				m_impl->stopRotation = {};
			}

			// Keep the combat matcher, terrain adaptation and footsteps live
			// throughout a step. The step owns just one planar delta per tick.
			const bool lightCarry = attack.freeLight || (freeTravel && !ctx.isPowerCasting && !ctx.animObjActive &&
				!guardHeld);
			const bool carry = attackAllowed && combatMode && !ctx.isSneaking && !airStep.ownsPose &&
				m_impl->primaryWeapon.category.swings && (lightCarry || (!nativeAttack && !attack.clip && !armsBusy));
			const bool useSteps = carry && gate.wantsActive && gate.allowCombatSmooth && !blocked &&
				!gate.realNativeOverride && !gate.facingBlockers && !motions->steps.clips.empty();
			// The matcher history intentionally excludes overlays. During an
			// interruption, choose support from the outgoing full-body pose.
			const auto& feet = m_impl->stepFeet.valid ? m_impl->stepFeet : m_impl->poseHistory;
			const float stepDt = authMotion.hasSimDt ? authMotion.simDt : clampedDt;
			StepPlayer::Input stepInput{
				.tracks = useSteps ? &motions->steps : nullptr,
				.weapon = packState.weapon,
				.stick = stepStick,
				.moving = rawHasMoveInput,
				.walk = walkMode || rawMoveMag < .55f,
				.sprint = effectiveSprint || steering.sprinting,
				.dt = stepDt,
				.speed = query.actualSpeedXY,
				.leftZ = feet.valid ? feet.lFoot.z : 0.f,
				.rightZ = feet.valid ? feet.rFoot.z : 0.f,
				.ankleSpan = feet.valid ? std::optional{ Math::Vec2{
					feet.rFoot.x - feet.lFoot.x, feet.rFoot.y - feet.lFoot.y } } : std::nullopt,
				.midpoint = feet.valid ? std::optional{ std::array{
					(feet.lFoot.x + feet.rFoot.x) * .5f - feet.hips.x,
					(feet.lFoot.y + feet.rFoot.y) * .5f - feet.hips.y,
					(feet.lFoot.z + feet.rFoot.z) * .5f - feet.hips.z } } : std::nullopt,
				.capsule = { ctx.capsulePos.x, ctx.capsulePos.y },
				.cameraYaw = stepYaw,
			};
			// A held attack can precede its graph marker. Yield immediately
			// so a departing pivot never drives the opening of a cut.
			TravelPivot::Output pivot{};
			if (useSteps && travelSteps && motions->travelPivots && !armsBusy && !nativeAttack && !attack.clip) {
				pivot = m_impl->travelPivot.Update(stepInput, ctx.headingRad,
					{ authMotion.velX, authMotion.velY }, m_impl->footLock.SingleSupportRight());
			} else {
				m_impl->travelPivot.Reset();
			}
			auto step = pivot.step.a ? pivot.step : m_impl->stepPlayer.Update(stepInput);
			if (pivot.heading && step.entering) m_impl->stepPlayer.ResumeStride(stepInput);
			const bool redirect = !pivot.step.a && step.a && travelSteps &&
				m_impl->meleeSteering.RedirectsLaunch(step.entering, rawHasMoveInput) && authMotion.hasVelocity;
			if (redirect) step.velocity = Math::Turned({ authMotion.velX, authMotion.velY }, -stepYaw);
			const bool supportRight = feet.valid && feet.rFoot.z < feet.lFoot.z;
			m_impl->stepFeet.valid = false;
			if (!step.a) m_impl->stepHandoff.Reset();
			if (!step.a) m_impl->handbackFeet.CancelStep();
			query.loopsOnly |= directional || (step.a && !step.settling);
			const bool allowGuard = motions && !motions->guard.frames.empty() && gate.wantsActive &&
				combatMode && !firstPersonPose && !committed && !blocked && blockLock == 0 && !airStep.ownsPose &&
				!ctx.isSneaking && !ctx.isPowerCasting && !ctx.animObjActive && !extDriveActive &&
				!ctx.osfBlocksLocomotion && !interactYield.fullBodyActionHeld &&
				!(ctx.externalLeaseMask & (kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose |
					kOSFLease_YieldUpperBody | kOSFLease_YieldHeadNeck | kOSFLease_YieldAirbornePose));
			const bool guardEntry = m_impl->guardBlend.Update(allowGuard ? packState.weapon : 0,
				directional != nullptr, guardHeld || blocking, clampedDt, m_impl->displayedPose, m_impl->meleeJoints,
				m_impl->leftLegChain, m_impl->rightLegChain);
			if (!directional || attack.entering) m_impl->strikeSupport.CancelStep();
			const Matching::ClipEntry* sampledClip = nullptr;
			if (gate.wantsActive) {
				Impl::PosePassInput pass{
					.modelNode = modelNode,
					.localBuf = localBuf,
					.ctx = ctx,
					.feelCfg = feelCfg,
					.airStep = airStep,
					.physWorld = cachedPhysWorld,
					.hasPhysWorld = physWorldResolved,
					.deltaTime = clampedDt,
					.moveMag = matchMoveMag,
					.preVisualHeading = preVisualHeading,
					.impactPenetrationM = airIn.groundPenetrationM,
					.effectiveSprint = effectiveSprint,
					.walkMode = walkMode,
					.inReversalPivot = inReversalPivot,
					.combatMode = combatMode,
					.combatSnapAlign = independent || (camera.combatSnapAlign && gate.facingBlockers == 0u),
					.lowerBodyOnly = lowerBodyOnly,
					.isFemalePlayer = (m_impl->playerAudience == Audience::Female),
					.bodyBulk = m_impl->playerBodyBulk,
					.guard = guardEntry ? &motions->guard : nullptr,
					.saberBody = saberBody,
					.cutSteps = cutSteps,
				};
				// Keep the walk loop while the stick stays held. A new search
				// after a light can select a base turn and drop the saber carry.
				if (useSteps && step.a && !rawHasMoveInput) {
					pass.landingLoop = activeBank.Motion().CombatIdleLoop(motions->provider);
				} else if (useSteps && walkMode && rawHasMoveInput) {
					pass.landingLoop = activeBank.Motion().CombatWalkLoop(gaitStick.x, gaitStick.y);
					query.loopsOnly |= pass.landingLoop >= 0;
				} else if (useSteps && travelSteps && combatRun > 0.f) {
					pass.landingLoop = activeBank.Motion().CombatRunLoop(gaitStick.x, gaitStick.y);
				} else if (directional && carry && !blocked && !gate.facingBlockers && combatRun > 0.f &&
					attack.frame >= attack.clip->hit + 3.f && query.actualSpeedXY > .65f * combatRun) {
					// A reversal can leave a running player on a walk. Switch under cover of the cut.
					pass.landingLoop = activeBank.Motion().CombatRunLoop(gaitStick.x, gaitStick.y);
				}
				SampledFrame sampled{};
				sampledClip = m_impl->SelectClip(pass, query, sampled);
				if (sampledClip) {
					// The pack supplies its own saber carry on travel loops. Preserve
					// the native grip, guard and any replacement owned by another set.
					if (carry) {
						const auto bindings = activeBank.Motion().Bindings();
						const auto index = static_cast<std::size_t>(m_impl->currentClip);
						if (index < bindings.size() && bindings[index].provider == motions->provider) {
							pass.lowerBodyOnly = false;
							pass.turnOnBall = independent && !committed && !firstPersonPose;
							if (attack.freeLight) pass.light = attack;
							StepFrame footwork;
							StepSample strike;
							if (directional) {
								// The cut samples the actual direction under the rotating
								// body, even partway through a reversal.
								const float body = independent ? ctx.headingRad : ctx.cameraYawRad;
								const auto travel = step.a && !step.settling ? Math::Turned(step.velocity, stepYaw - body) :
									Math::Turned({ authMotion.velX, authMotion.velY }, -body);
								// A planted interval still uses the running footwork.
								// Undo only the scale that travelled with this filter sample.
								const bool authoredStep = step.a && !step.settling && !redirect;
								const float scale = authoredStep ? 1.f : authMotion.strideScale;
								const auto stride = m_impl->lightTravel.Update(travel * (1.f / scale), stepDt);
								const auto entry = pass.turnOnBall ? motions->LightEntry(attack.clip->lead, attack.previous) :
									DirectionalLight::Entry::kNormal;
								strike = directional->Sample(stride, attack.frame, footwork,
									attack.previous, attack.previousFrame, entry);
								// The wrist-relative grip follows the same phase as the hand.
								pass.light.frame = DirectionalLight::PoseFrame(entry, attack.frame, attack.previousFrame);
								if (strike.a) {
									pass.fullBodyLight = directional;
#if OSF_LOCOMOTION_DEV_TELEMETRY
									// Verify the first actual full-body cut after each
									// equipment change, including switches while drawn.
									if (m_impl->diag.loggedLightWeapon != packState.weapon) {
										m_impl->diag.loggedLightWeapon = packState.weapon;
										REX::INFO("[Locomotion] Light pose weapon={:08X} pack={} lead={} hit={} second={}",
											packState.weapon, motions->provider, attack.clip->lead, attack.clip->hit, directional->secondHit);
									}
#endif
									if (rawHasMoveInput && !firstPersonPose && !effectiveSprint && !steering.sprinting &&
										!step.matchedBrake && !step.settling && gate.allowCombatSmooth && !blocked) {
										feedback.lightPace = directional->TravelPace(pass.light.frame, stepDt);
									}
								}
								if (attack.entering && !pass.turnOnBall) m_impl->footLock.SoftReleasePins();
							}
							if (step.a || strike.a) {
								if (step.entering && !pass.turnOnBall) {
									m_impl->handbackFeet.CancelStep();
									if (step.matchedBrake) {
										m_impl->footLock.Restart(m_impl->footLock.HipsM());
									} else {
										m_impl->footLock.SoftReleasePins();
										if (step.movingEntry) m_impl->handbackFeet.BeginStep(supportRight);
									}
								}
								for (auto& slot : m_impl->blendStack.MutableSlots()) {
									if (!slot.active || !slot.isPrimary || !slot.isLoop ||
									    slot.poseIndex != m_impl->currentClip) continue;
									const auto& landing = strike.a ? strike : step;
									if (const auto time = landing.LoopTime(bindings[index].slot, slot.durationSec, slot.playRate)) {
										slot.localTimeSec = *time;
									}
								}
								if (step.a) m_impl->stepHandoff.Apply(step, stepDt, m_impl->displayedPose,
									m_impl->meleeJoints, m_impl->comOzzIndex, sampled.contactL, sampled.contactR);
								if (strike.a) strike.Blend(m_impl->displayedPose, m_impl->meleeJoints,
									m_impl->comOzzIndex, sampled.contactL, sampled.contactR);
								m_impl->stepFeet.Update(m_impl->displayedPose, m_impl->leftLegChain,
									m_impl->rightLegChain, stepDt);
								const float pace = strike.a ? strike.velocity.Length() * feedback.lightPace : step.velocity.Length();
								sampled.matchedBrake = step.matchedBrake;
								sampled.effectiveRootSpeed = pace;
								sampled.clipRootSpeed = pace;
								sampled.orientWarpCw = 0.f;
								sampled.disableAdditiveLeans = 1.f;
								sampled.rootMotion = {};
								if (step.a && !step.settling && !redirect) {
									// The strafe mover can still be braking the old heading when
									// the pivot has already pushed off into the receiving stride.
									const bool carryVelocity = pivot.heading || (strike.a && rawHasMoveInput &&
										step.remainingSec <= std::max(.05f, clampedDt));
									if (pivot.heading) {
										feedback.meleeFacing.target = pivot.heading;
										feedback.meleeFacing.pivot = true;
									}
									// The paired roots have already been turned into world space.
									feedback.meleeStep = { true, step.velocity.x, step.velocity.y,
										pivot.heading ? 0.f : stepInput.cameraYaw, carryVelocity };
								}
							}
						}
					}
					pendingFootstep = m_impl->ApplyPoseWarpingAndIK(pass, query, *sampledClip, sampled);
					if (pass.fullBodyLight && pass.light.clip && thirdPerson) {
						// Publish the actual hand and grip phase, including spin entry.
						status.meleePose = pass.light.ContactPose(packState.weapon);
						status.enteringAttack = attack.entering;
					}
					if (!firstPersonPose) feedback.rootMotion = sampled.rootMotion;  // Starfield still owns first-person travel.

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
			if (!m_impl->stepFeet.valid) m_impl->stepHandoff.Reset();
			// Ordinary loops have no step overlay. Keep their movement
			// history unless the selected pack failed to show a pivot.
			if (pivot.step.a && !m_impl->stepFeet.valid) m_impl->travelPivot.Reset();
			if (!directional || !m_impl->stepFeet.valid) m_impl->lightTravel.Reset();
			if (committed && m_impl->StampAttack(modelNode, localBuf, ctx, attack, clampedDt)) {
				status.meleePose = attack.ContactPose(packState.weapon);
				status.enteringAttack = attack.entering;
				feedback.meleeStep = { true, attack.rightMps, attack.forwardMps };
				Audio::Footsteps::SetLocomotionActive(false);
				m_impl->footstepCtrl.Reset();
				status.active = true;
				status.localFrame = attack.frame;
				status.localTimeSec = attack.frame / attack.clip->fps;
				status.playRate = attack.rate;
				status.bankMode = ToPublicBankMode(BankMode::kCombatLowerBody);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				status.lowerOwner = status.upperOwner = "melee";
				status.yieldReason = "none";
#endif
			} else if (!sampledClip) {
				if (gate.wantsActive) {
					if (m_impl->mode != DriveMode::kActive) {
						m_impl->blendStack.Reset();
						m_impl->currentClip = -1;
					}
					feedback.smoothMoverAllowed = false;
					feedback.combatSmoothAllowed = false;
				}
				// The saber carry and lights stamp the whole body even when
				// the underlying combat bank normally drives only the legs.
				// Carry the shoulders into a native dodge on the same clock.
				const bool releaseCombatPose = meleeAllowed && motions->timedLights &&
					nativeAttack && !committed && !freeTravel;
				m_impl->HandleYieldAndRelease(modelNode, localBuf, ctx, clampedDt, airStep, gate,
					releaseCombatPose, query, status);
				if (furniturePose == FurniturePose::kHold) {
					status.active = m_impl->HoldFurniturePose(modelNode, localBuf, ctx.externalLeaseMask);
				}
				status.bankMode = ToPublicBankMode(m_impl->activeBankMode);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				status.lowerOwner = m_impl->ActiveLowerOwnerName();
				status.upperOwner = m_impl->ActiveUpperOwnerName(ctx, IsLowerBodyOnlyBankMode(m_impl->releaseBankMode));
#endif
			}
			Movement::Directional::PublishAnimation(feedback);
			Movement::Directional::EndSettingsCompose(
				ctx.movement.settings, HoldsMovementSettings(sampledClip, airStep.isLandingPose));
#if OSF_LOCOMOTION_VISUALS
			Telemetry::MovementView::Capture(*m_impl, rawCtx, status, query, sampledClip,
				gate.wantsActive ? "no sample" : gate.yieldReason);
#endif
			Telemetry::DiagLog::Count(Telemetry::DiagLog::kPoseDriven, sampledClip != nullptr);
			Telemetry::DiagLog::Count(Telemetry::DiagLog::kPoseWithoutClip, gate.wantsActive && !sampledClip);
			if (Telemetry::DiagLog::Detailed()) {
				Telemetry::DiagLog::RecordDriver({
					.active = status.active,
					.mode = static_cast<std::uint8_t>(m_impl->mode),
					.bankMode = static_cast<std::uint8_t>(m_impl->activeBankMode),
					.clipIndex = status.clipIndex,
					.cameraState = ctx.cameraState,
					.firstPersonGraph = ctx.isFirstPerson,
					.weaponState = ctx.weaponState,
					.weaponLowered = ctx.isWeaponLowered,
					.allow360Smooth = gate.allow360Smooth,
					.allowCombatSmooth = gate.allowCombatSmooth,
					.nativeOverride = gate.realNativeOverride,
					.hasVelocity = authMotion.hasVelocity,
					.gravityG = airStep.effectiveGravityG,
					.actualSpeed = query.actualSpeedXY,
					.desiredSpeed = query.desiredSpeedXY,
					.leaseMask = ctx.externalLeaseMask,
					.yieldReason = gate.yieldReason,
					.airYieldReason = AirborneController::YieldReasonName(airStep.yieldReason),
				});
			}
		}

		// Dispatch native BGSFootstepManager outside m_impl->lock.
		if (pendingFootstep != Audio::FootstepKind::kNone && ctx.player) {
			Audio::Footsteps::EmitFootstep(ctx.player, pendingFootstep);
		}
		return status;
	}
}
