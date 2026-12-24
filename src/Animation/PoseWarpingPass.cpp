#include "Animation/LocomotionDriverInternal.h"

#include "API/CharacterBus.h"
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

		[[nodiscard]] GroundContactInput GroundContactFor(const PosePassInput& pass) noexcept
		{
			return {
				.feelCfg = pass.feelCfg,
				.airStep = pass.airStep,
				.capsulePos = pass.ctx.capsulePos,
				.headingRad = pass.ctx.headingRad,
				.deltaTime = pass.deltaTime,
				.isSneaking = pass.ctx.isSneaking,
				.combatMode = pass.combatMode,
				.lowerBodyOnly = pass.lowerBodyOnly,
				.wearingSpacesuit = pass.ctx.isWearingSpacesuit,
			};
		}

		// Starfield's armed upper body rides on our hips.
		[[nodiscard]] bool CarriesArmedUpperBody(const Impl& self, const PosePassInput& pass) noexcept
		{
			return pass.lowerBodyOnly || self.curInteractYield.armsHeld;
		}

		[[nodiscard]] float LiveComHeight(const Impl& self, const PosePassInput& pass) noexcept
		{
			return pass.localBuf[static_cast<std::size_t>(self.binding.comRig) * 16u + 14u];
		}

		// Syncs live non-COM local translations, calibrates leg height scale once per rig,
		// captures kPostBlend trace, and returns applied touchdown penetration compensation.
		[[nodiscard]] float SyncLiveBoneTranslationsAndHeightScale(
			Impl&                self,
			const PosePassInput& pass) noexcept
		{
			const float* const localBuf = pass.localBuf;
			const std::size_t syncCount =
				(pass.lowerBodyOnly && self.heightScaleComputed && !self.upperBodyRelease.IsReleasing())
					? self.binding.lowerWaistEnd
					: self.binding.bones.size();
			const std::size_t poseSize = self.displayedPose.size();
			for (std::size_t i = 0u; i < syncCount; ++i) {
				const auto& b = self.binding.bones[i];
				if (!b.writeTranslation && b.ozzIndex < poseSize) {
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

		// Tilts the body around the ground under the player. Positive raises what is ahead.
		void PitchBody(Math::PoseJoint& com, float pitchRad) noexcept
		{
			if (std::abs(pitchRad) < 1e-4f) return;
			const float s = std::sin(pitchRad);
			const float c = std::cos(pitchRad);
			const float y = com.pos[1];
			const float z = com.pos[2];
			com.pos[1] = y * c - z * s;
			com.pos[2] = y * s + z * c;
			const float pitch[4]{ std::sin(0.5f * pitchRad), 0.0f, 0.0f, std::cos(0.5f * pitchRad) };
			float turned[4]{};
			Math::QuatMul(pitch, com.rot, turned);
			std::ranges::copy(turned, com.rot);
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
			const auto& airStep = pass.airStep;

			// Clamp world pelvis yaw including authored hip lag so 135/180 turns cannot over-twist the spine.
			outOffsetRootCw = sampled.offsetRootCw;
			if (pass.combatMode && !pass.combatSnapAlign && !sampled.entering && !sampled.combatFreeOrbit &&
			    !airStep.ownsPose && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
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

			// A sliding body lies along the slope. Its legs reach too far ahead for the feet alone to follow it.
			const float slidePitch = airStep.phase == AirbornePhase::kSlide ? self.slopeEstimator.SmoothedSlopeRad() : 0.0f;
			self.slidePitchRad += (slidePitch - self.slidePitchRad) * Math::ExpAlpha(pass.deltaTime, 0.055f);
			if (self.comOzzIndex < self.displayedPose.size()) {
				PitchBody(self.displayedPose[self.comOzzIndex], self.slidePitchRad);
				self.offsetRoot.ApplyToPose(self.displayedPose, static_cast<int>(self.comOzzIndex));
			}

			outOffsetRootPosM = ApplyRootTranslation(self, GroundContactFor(pass), query, activeClip, sampled);
		}

		void ApplyAdditiveLeansAndLook(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled,
			float                          postVisualHeading,
			float                          offsetRootCw) noexcept
		{
			if (pass.combatMode) return;
			if (pass.lowerBodyOnly) {
				self.leanAndLook.Reset();
				return;
			}
			const auto& ctx = pass.ctx;
			auto leanCfg = pass.feelCfg.leanAndLook;
			const bool leaseYieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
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
			if (pass.airStep.isAirbornePose) {
				leanWeight = 0.0f;
			} else if (pass.airStep.isLandingPose) {
				leanWeight *= 0.35f;
			} else if (activeClip.isStop || activeClip.isMicroStep ||
			           (!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f)) {
				leanWeight = 0.0f;
			} else if (activeClip.isArcLoop && activeClip.gait != Matching::ClipGait::kWalk) {
				leanWeight *= 0.40f;  // Running curves carry most of the lean. Walking ones are built level.
			} else if (activeClip.isTurn) {
				const float turnFloor = activeClip.isTurn180 ? 0.15f : 0.25f;
				const float turnCap = turnFloor + (1.0f - turnFloor) * std::clamp(sampled.enableWarping, 0.0f, 1.0f);
				leanWeight = std::min(leanWeight, turnCap);
			}
			const float postDesiredWorldYaw = sampled.hasMoveInput ? sampled.desiredWorldYaw : postVisualHeading;
			const float aoWeight = leaseYieldHeadNeck
				? 0.0f
				: (pass.airStep.isAirbornePose ? 0.45f : 1.0f);

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAdditiveLeanAndLook);
			const bool lookTargetAllowed =
				!pass.combatMode && !pass.lowerBodyOnly &&
				!leaseYieldHeadNeck && !self.YieldsUpperBody(ctx.externalLeaseMask);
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
				lookOut.weight,
				offsetRootCw);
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
			const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;

			outGbd = {};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverGroundedBodyDyn);
				const bool externalUpperYield = self.YieldsUpperBody(ctx.externalLeaseMask);

				GroundedBodyDynamicsInput gbdIn{};
				gbdIn.dt = pass.deltaTime;
				gbdIn.groundedActive = !pass.lowerBodyOnly && !externalUpperYield && !airStep.isAirbornePose;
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
				if (gbdIn.groundedActive && !airStep.ownsPose && self.wall.Brace() > 0.0f) {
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
				auto armCfg = pass.isFemalePlayer ? ArmClearanceController::Config::Female() : ArmClearanceController::Config{};
				armCfg.userAbductDeg = feelCfg.armCarriageDeg;
				armCfg.suitClearanceScale = feelCfg.suitClearanceScale;
				armCfg.bodyBulk = pass.bodyBulk;
				self.armClearance.UpdateAndApply(self.displayedPose, self.armClearanceChain, ctx.isWearingSpacesuit, pass.deltaTime, armCfg, query.actualSpeedXY);
				if (!airStep.ownsPose) {
					self.wall.ApplyArms(self.displayedPose, self.armClearanceChain, ctx.headingRad, ctx.isWearingSpacesuit);
				}
			}

			// Fade aerial banking and leg trail out at touchdown before foot IK.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAerialBodyDyn);
				AerialDynamicsInput airDynIn{};
				airDynIn.mode = airStep.isAirbornePose && airStep.phase != AirbornePhase::kSlide ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				airDynIn.dt = pass.deltaTime;
				airDynIn.headingRad = pass.combatMode ? ctx.headingRad : postVisualHeading;
				airDynIn.offsetRootYawCw = pass.combatMode ? 0.0f : offsetRootCw;
				airDynIn.cameraYawRad = ctx.cameraYawRad;
				airDynIn.cameraPitchRad = ctx.cameraPitchRad;
				airDynIn.velX = self.trajectory.SmoothedVelX();
				airDynIn.velY = self.trajectory.SmoothedVelY();
				airDynIn.velZ = airStep.verticalVelMps;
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
				self.footRayCache = {};
				return terrain;
			}

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTerrainFootRays);
			void* physWorld = pass.hasPhysWorld
				? pass.physWorld
				: StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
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
				if (!allowFootRayCache || entry.physWorld != physWorld) {
					entry.resting = {};
				}
				const TerrainProbeHit hit = entry.resting.Choose(
					probeW, StarfieldTerrainProbe::CastFootRay(ctx.player, physWorld, probeW, rayUp), ctx.nowSec);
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

			FootLockController::DebugState ikDbg{};
			if (airStep.isAirbornePose) {
				self.brake.Reset();
				self.footLock.ApplyAirborneRelease(self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot, pass.deltaTime);
				return ikDbg;
			}
			if (!ctx.hasPreRoot || !self.leftLegChain.Valid() || !self.rightLegChain.Valid()) {
				return ikDbg;
			}

			const auto contact = GroundContactFor(pass);
			auto ikCfg = MakeFootLockConfig(self, contact, query, activeClip, sampled);
			ikCfg.slopeClipWeight = slopeClipWeight;
			ikCfg.uphillSlopeClipWeight = uphillSlopeClipWeight;
			ikCfg.downhillSlopeClipWeight = downhillSlopeClipWeight;
			ikCfg.travelSlopeRad = self.slopeEstimator.SmoothedSlopeRad();

			// Match Starfield's live crouched COM height in lower-body combat crouch to avoid vertical bob.
			const float wantCombatCrouchLift = (CarriesArmedUpperBody(self, pass) && ctx.isSneaking) ? 1.0f : 0.0f;
			if (sampled.entering) {
				self.combatCrouchLiftAlpha = wantCombatCrouchLift;
			} else if (wantCombatCrouchLift != self.combatCrouchLiftAlpha) {
				self.combatCrouchLiftAlpha += (wantCombatCrouchLift - self.combatCrouchLiftAlpha) * Math::ExpAlpha(pass.deltaTime, 0.045f);
				if (std::abs(wantCombatCrouchLift - self.combatCrouchLiftAlpha) < 1e-3f) {
					self.combatCrouchLiftAlpha = wantCombatCrouchLift;
				}
			}
			if (self.combatCrouchLiftAlpha > 1e-3f && ctx.isSneaking) {
				(void)ApplyCombatCrouchComHeightLift(
					self.displayedPose, self.leftLegChain, self.rightLegChain, LiveComHeight(self, pass), self.combatCrouchLiftAlpha);
			}

			const LegFkSnapshot preL = ComputeLegFk(self.displayedPose, self.leftLegChain);
			const LegFkSnapshot preR = ComputeLegFk(self.displayedPose, self.rightLegChain);

			const RigMath::Vec3 unitStrideLocal = StrideDirection(self, ctx.headingRad, query, offsetRootCw);
			const TerrainInput terrain = ProbeFootTerrain(
				self, pass, query, sampled, preL, preR, unitStrideLocal, appliedPenCompM);

			self.brake.Update(query.actualSpeedXY, pass.deltaTime);
			const auto pelDyn = MakePelvisInput(contact, query, activeClip, sampled, self.brake.DecelMps2());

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
						.strideDirLocal = unitStrideLocal,
						.terrain = &terrain,
						.preFkL = &preL,
						.preFkR = &preR,
						.dyn = &pelDyn,
					});
			}
			return ikDbg;
		}

		// Runs after foot IK, so the hips settle over boots that are already placed.
		void MatchHipBounce(Impl& self, const PosePassInput& pass, bool entering) noexcept
		{
			// The blend into a new pose already starts from the lowered hips.
			if (entering) self.hipBounce.Reset();
			// A crouch follows Starfield's hip height already. Jumps and landings keep their full travel.
			const bool wanted = CarriesArmedUpperBody(self, pass) && !pass.ctx.isSneaking &&
				!pass.airStep.isAirbornePose && !pass.airStep.isLandingPose;
			const float offset = self.hipBounce.Update(
				self.displayedPose[self.comOzzIndex].pos[2], LiveComHeight(self, pass), wanted, pass.deltaTime);
			if (offset < -1e-4f) MoveHipsOverFeet(self.displayedPose, self.leftLegChain, self.rightLegChain, offset);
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
			if (pass.airStep.isAirbornePose || !ctx.hasPreRoot || pass.lowerBodyOnly) {
				self.handbackFeet.Begin(0.0f);
			} else {
				self.handbackFeet.Apply(self.displayedPose, self.leftLegChain, self.rightLegChain, ctx.preRoot, pass.deltaTime);
			}

			const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
			const bool externalUpperYield = self.YieldsUpperBody(ctx.externalLeaseMask);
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
				!pass.airStep.ownsPose && !self.upperBodyRelease.IsReacquiring();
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
			const Matching::ClipEntry&     activeClip) noexcept
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootstepDetect);
			Audio::Footsteps::SetLocomotionActive(true);
			if (pass.airStep.isAirbornePose || self.wall.Planted()) {
				self.footstepCtrl.Reset();
				return Audio::FootstepKind::kNone;
			}
			if (pass.airStep.justTouchedDown) {
				self.footstepCtrl.ResetWithGrace(0.15f);
				return Audio::FootstepKind::kNone;
			}
			const auto& ctx = pass.ctx;
			if (!Audio::Footsteps::IsEnabled() || !ctx.player || !ctx.hasPreRoot ||
			    !self.leftLegChain.Valid() || !self.rightLegChain.Valid()) {
				self.footstepCtrl.Reset();
				return Audio::FootstepKind::kNone;
			}
			const auto motionOf = [&](std::size_t idx, const LegChainIndices& leg) {
				const auto fk = ComputeLegFk(self.displayedPose, leg);
				const auto ankle = RigMath::TransformPoint(ctx.preRoot, fk.footPos);
				return Audio::FootMotion{ ankle.x, ankle.y, self.footLock.SoleHeight(idx, self.displayedPose, leg, fk) };
			};
			// A standing player shifts the feet in these clips without taking a step.
			const bool fidgeting = (activeClip.isIdleBreak || activeClip.isStanceTransition) && query.actualSpeedXY < 0.25f;
			return self.footstepCtrl.Update(
				{ motionOf(0u, self.leftLegChain), motionOf(1u, self.rightLegChain) },
				pass.deltaTime, ctx.isSneaking, ctx.isSprinting, fidgeting);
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
		ApplyAdditiveLeansAndLook(*this, pass, query, activeClip, sampled, postVisualHeading, offsetRootCw);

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
			*this, pass, query, activeClip, sampled,
			offsetRootCw, appliedPenCompM,
			slopeClipWeight, uphillSlopeClipWeight, downhillSlopeClipWeight);
		MatchHipBounce(*this, pass, sampled.entering);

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
		HoldWeapon(pass.ctx, pass.localBuf, stampUpperBody);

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
			if (sampled.SwitchedClip())       bt.flags |= Telemetry::BoneTraceFlags::kSwitchedClip;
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
		return DetectPendingFootstep(*this, pass, query, activeClip);
	}
}
