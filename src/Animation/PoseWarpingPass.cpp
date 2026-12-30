#include "Animation/LocomotionDriverInternal.h"

#include "API/CharacterBus.h"
#include "Animation/FootGround.h"
#include "Audio/FootstepAudioBridge.h"
#include "Matching/MotionMatcher.h"
#include "Movement/DirectionalController.h"
#include "Telemetry/DiagLog.h"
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

		[[nodiscard]] GroundContactInput GroundContactFor(const Impl& self, const PosePassInput& pass) noexcept
		{
			return {
				.feelCfg = pass.feelCfg,
				.airStep = pass.airStep,
				.capsulePos = pass.ctx.capsulePos,
				.headingRad = pass.ctx.headingRad,
				.deltaTime = pass.deltaTime,
				.travelSlopeRad = self.slopeEstimator.SmoothedSlopeRad(),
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
			    !self.offsetRoot.TurnedByTravel() && !airStep.ownsPose && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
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

			outOffsetRootPosM = ApplyRootTranslation(self, GroundContactFor(self, pass), query, activeClip, sampled);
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
			if (ctx.isSneaking) leanCfg = leanCfg.Crouched();
			const float leanWeight = LeanWeight(pass.airStep, query, activeClip, sampled, self.wall.Brace());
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

		void ApplyBodyDynamicsAndArmClearance(
			Impl&                          self,
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			float                          postVisualHeading,
			float                          offsetRootCw,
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
				const bool facesView = pass.combatMode && !self.lastStampedFirstPerson;
				airDynIn.headingRad = facesView ? ctx.headingRad : postVisualHeading;
				airDynIn.offsetRootYawCw = facesView ? 0.0f : offsetRootCw;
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
			const auto& ctx = pass.ctx;
			if (!ctx.player) {
				self.footRayCache = {};
				return {};
			}

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTerrainFootRays);
			void* physWorld = pass.hasPhysWorld
				? pass.physWorld
				: StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
			if (!physWorld) {
				return {};
			}

			const bool isGrounded = !pass.airStep.isAirbornePose && !pass.airStep.isLandingPose;
			const auto cast = [&](const FootRay& ray) noexcept -> TerrainProbeHit {
				if (ray.isAhead) {
					return StarfieldTerrainProbe::CastFootRay(ctx.player, physWorld, ray.from, ray.upM, 0.55f, /*allowMultiRay=*/false);
				}
				auto& entry = self.footRayCache[ray.foot];
				if (isGrounded && entry.valid && entry.hit.valid && entry.physWorld == physWorld) {
					const double age = ctx.nowSec - entry.timeSec;
					if (age >= 0.0 && age < 0.12) {
						const float dx = ray.from.x - entry.probeWorld.x;
						const float dy = ray.from.y - entry.probeWorld.y;
						const float dz = std::abs(ray.from.z - entry.probeWorld.z);
						if ((dx * dx + dy * dy) < (0.015f * 0.015f) &&
						    dz < 0.005f &&
						    std::abs(ray.upM - entry.rayUp) < 0.04f) {
							return entry.hit;
						}
					}
				}
				if (!isGrounded || entry.physWorld != physWorld) {
					entry.resting = {};
				}
				const TerrainProbeHit hit = entry.resting.Choose(
					ray.from, StarfieldTerrainProbe::CastFootRay(ctx.player, physWorld, ray.from, ray.upM), ctx.nowSec);
				entry.valid = hit.valid;
				entry.physWorld = physWorld;
				entry.timeSec = ctx.nowSec;
				entry.probeWorld = ray.from;
				entry.rayUp = ray.upM;
				entry.hit = hit;
				return hit;
			};
			std::array<Math::Vec2, 2> plannedFeet{};
			const bool planned = self.saberFootwork && self.saberFootwork->Legs().Active();
			if (planned) {
				for (std::size_t i = 0; i < plannedFeet.size(); ++i) plannedFeet[i] = self.saberFootwork->Legs().FootAt(i);
			}
			const auto ground = FindFootGround(self.footLock, {
				.actorWorld = ctx.preRoot,
				.left = preL,
				.right = preR,
				.strideDirLocal = unitStrideLocal,
				.contactL = sampled.contactL,
				.contactR = sampled.contactR,
				.speedMps = query.actualSpeedXY,
				.travelSlopeRad = self.slopeEstimator.SmoothedSlopeRad(),
				.penetrationM = appliedPenCompM,
				.isGrounded = isGrounded,
				.ownFeet = planned ? &plannedFeet : nullptr,
			}, cast);
			if (ground.hasNormal) {
				self.lastGroundNormalWorld = ground.normalWorld;
				self.hasLastGroundNormal = true;
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto& [left, right] = ground.terrain;
			if (!self.diag.loggedTerrain && ground.hasNormal) {
				self.diag.loggedTerrain = true;
				REX::INFO("[TerrainIK] Native Starfield CastFootIKRay active (L={:.3f}m nZ={:.2f}, R={:.3f}m nZ={:.2f})",
					left.groundLocalZ, left.normalLocal.z, right.groundLocalZ, right.normalLocal.z);
			}
#endif
			return ground.terrain;
		}

		[[nodiscard]] FootLockController::DebugState SolveFootIK(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::QueryFeatures&  query,
			const Matching::ClipEntry&      activeClip,
			const SampledFrame&             sampled,
			float                           offsetRootCw,
			float                           appliedPenCompM) noexcept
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

			const auto contact = GroundContactFor(self, pass);
			auto ikCfg = MakeFootLockConfig(self, contact, query, activeClip, sampled);
			// The final carry, step or whole-body cut supplies the contacts.
			if (pass.turnOnBall) ikCfg.EnableBallPivots();
			if (self.meleePlayback.ReturningFromSprint()) {
				ikCfg.minAnkleFloorZ = std::max(ikCfg.minAnkleFloorZ, .115f);
				ikCfg.pivotToeClearance = std::max(ikCfg.pivotToeClearance, .014f);
			}

			// Match Starfield's live crouched COM height in lower-body combat crouch to avoid vertical bob.
			const float crouchLift = self.crouchLift.Update(
				CarriesArmedUpperBody(self, pass) && ctx.isSneaking, sampled.entering, pass.deltaTime);
			(void)ApplyCombatCrouchComHeightLift(
				self.displayedPose, self.leftLegChain, self.rightLegChain, LiveComHeight(self, pass), crouchLift);

			const auto [preL, preR] = ComputeLegPairFk(self.displayedPose, self.leftLegChain, self.rightLegChain);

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

		// The planned steps of a cut take the place of the legs that the clips and the foot lock have posed. Those go on unseen.
		void PoseSaberSteps(Impl& self, const PosePassInput& pass) noexcept
		{
			if (!self.saberFootwork) return;
			auto& legs = self.saberFootwork->Legs();
			if (pass.airStep.isAirbornePose) legs.Release();
			legs.StandOn(self.footLock.Terrain(0u), self.footLock.Terrain(1u));
			if (!legs.Active()) return;
			self.CaptureWaistLivePose(pass.localBuf);
			legs.Apply(self.displayedPose, self.livePose, pass.saberBody.at, pass.saberBody.heading, pass.deltaTime);
		}

		void PlanSaberSteps(Impl& self, const PosePassInput& pass) noexcept
		{
			if (!self.saberFootwork) return;
			if (!pass.lowerBodyOnly || self.lastStampedFirstPerson) {
				self.ForgetSaberSteps();
				return;
			}
			const auto begins = self.saberFootwork->Plan(self.displayedPose, pass.saberBody, pass.cutSteps);
			if (begins != SaberFootwork::Begin::kNone) Telemetry::DiagLog::SaberStepsBegin(begins, *pass.cutSteps);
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
			if (pass.airStep.isAirbornePose || !ctx.hasPreRoot || pass.lowerBodyOnly || pass.turnOnBall) {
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
				const auto& history = outStampUpperBody ? self.binding.fullHistory : self.binding.lowerHistory;
				self.inertializer.RecordFinalDisplayedPose(self.displayedPose, pass.deltaTime, &history);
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
			const auto feet = ComputeLegPairFk(self.displayedPose, self.leftLegChain, self.rightLegChain);
			const auto motionOf = [&](std::size_t idx, const LegChainIndices& leg) {
				const auto& fk = feet[idx];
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
		const float appliedPenCompM = SyncLiveBoneTranslationsAndHeightScale(*this, pass);

		float offsetRootCw = 0.0f;
		float postVisualHeading = 0.0f;
		float offsetRootPosM = 0.0f;
		ApplyRootPoseAndTranslationWarp(*this, pass, query, activeClip, sampled, offsetRootCw, postVisualHeading, offsetRootPosM);
		ApplyAdditiveLeansAndLook(*this, pass, query, activeClip, sampled, postVisualHeading, offsetRootCw);

		GroundedBodyDynamicsOutput gbdOut{};
		ApplyBodyDynamicsAndArmClearance(*this, pass, query, activeClip, postVisualHeading, offsetRootCw, gbdOut);

#if OSF_LOCOMOTION_DEV_TELEMETRY
		CaptureBoneTraceStage(pass.ctx.boneTrace, Telemetry::BoneTraceStage::kPostWarp);
#endif
		const FootLockController::DebugState ikDbg = SolveFootIK(
			*this, pass, query, activeClip, sampled,
			offsetRootCw, appliedPenCompM);
		MatchHipBounce(*this, pass, sampled.entering);
		PoseSaberSteps(*this, pass);
		if (!pass.turnOnBall && pass.fullBodyLight && pass.ctx.hasPreRoot) {
			const auto foot = pass.fullBodyLight->StrikeFoot(pass.light.frame, pass.light.clip->hit,
				sampled.contactL, sampled.contactR);
			strikeSupport.TrackStrike(foot != DirectionalLight::Support::kNone, foot == DirectionalLight::Support::kRight);
			strikeSupport.Apply(displayedPose, leftLegChain, rightLegChain, pass.ctx.preRoot, pass.deltaTime);
		}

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
		if (pass.guard) {
			if (!stampUpperBody) {
				CaptureLivePose(pass.localBuf);
				for (const auto joint : binding.upperOnlyOzzIndices) {
					if (joint < displayedPose.size()) displayedPose[joint] = livePose[joint];
				}
			}
			guardBlend.Apply(*pass.guard, displayedPose, meleeJoints, comOzzIndex, leftLegChain, rightLegChain);
			stampUpperBody = true;
		}
		if (stampUpperBody && pass.light.freeLight) {
			if (!pass.fullBodyLight) pass.light.LayerLight(displayedPose, meleeJoints);
			const auto grip = pass.light.Grip();
			HoldWeapon(pass.ctx, pass.localBuf, true, &grip);
		} else {
			HoldWeapon(pass.ctx, pass.localBuf, stampUpperBody);
		}
		PlanSaberSteps(*this, pass);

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
