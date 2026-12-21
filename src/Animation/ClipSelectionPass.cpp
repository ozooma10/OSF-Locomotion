#include "Animation/LocomotionDriverInternal.h"

#include "API/CharacterBus.h"
#include "Animation/StopFootLock.h"
#include "Matching/MotionMatcher.h"
#include "Movement/DirectionalController.h"
#include "Telemetry/RuntimeProfiler.h"

#include "ozz/animation/runtime/blending_job.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Impl = LocomotionDriver::Impl;
		using PosePassInput = Impl::PosePassInput;
		using SampledFrame = Impl::SampledFrame;

		struct SelectionSignals
		{
			const Matching::ClipEntry* curClipPtr = nullptr;
			float desiredWorldYaw = 0.0f;
			float trajVx = 0.0f;
			float trajVy = 0.0f;
			float velDotDesired = 1.0f;
			bool  hasMoveIntent = false;
			bool  isMovingRisingEdge = false;
			bool  inputMoveChanged = false;
			bool  stopReady = false;
			bool  gaitChanged = false;
			bool  trackedSprint = false;
			bool  curIsIdleLoop = false;
			bool  curIsIdleBreak = false;
			bool  curIsStanceTrans = false;
			bool  curIsIdleOrStand = false;
			bool  curIsStandTurn = false;
			bool  resumeStop = false;
			bool  turn180Cancelled = false;
			bool  curCommittedTurn180 = false;
			bool  effectiveReversal = false;
			bool  reversalTriggered = false;
			bool  strafeRevTriggered = false;
			bool  strafeCut90Triggered = false;
			bool  cut90Triggered = false;
			bool  entering = false;
			bool  stanceChanged = false;
			bool  stanceTransDone = false;
			bool  cancelIdleBreak = false;
			bool  cancelStanceTrans = false;
			bool  loweredWeapon = false;
			bool  combatNoBodyTwist = false;
		};

		struct SlotFeatures
		{
			const Matching::ClipEntry* movement = nullptr;
			float rootSpeed = 0.0f;
			float yawRateCcw = 0.0f;
			float dispX = 0.0f;
			float dispY = 0.0f;
			float enableWarping = 0.0f;
		};

		struct SampledSlots
		{
			ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
			SlotFeatures                       slotFeat[BlendStack::kMaxSlots]{};
			std::size_t                        singleSlotIdx = 0;
			std::size_t                        sampledCount = 0;
			float                              featureWeightSum = 0.0f;
			bool                               useBlendProfile = false;
		};

		void PopulateFootPoseFeatures(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			bool                            useExternalHandback,
			Matching::QueryFeatures&        query) noexcept
		{
			if (self.mode == DriveMode::kActive && self.poseHistory.valid) {
				self.poseHistory.CopyTo(query);
				self.hasPrevLiveFk = false;
			} else if (useExternalHandback && self.handback.feet.valid) {
				self.handback.feet.CopyTo(query);
				self.hasPrevLiveFk = false;
			} else if (self.mode == DriveMode::kActive && self.currentClip >= 0 &&
			           static_cast<std::size_t>(self.currentClip) < db.clips.size()) {
				const auto& curClip = db.clips[static_cast<std::size_t>(self.currentClip)];
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(self.localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1));
				const auto& mf = db.frames[curClip.startFrameIndex + curF];
				std::memcpy(query.lFootLocal, mf.lFootLocal, sizeof(query.lFootLocal));
				std::memcpy(query.rFootLocal, mf.rFootLocal, sizeof(query.rFootLocal));
				std::memcpy(query.lFootVel, mf.lFootVel, sizeof(query.lFootVel));
				std::memcpy(query.rFootVel, mf.rFootVel, sizeof(query.rFootVel));
				std::memcpy(query.hipsVel, mf.hipsVel, sizeof(query.hipsVel));
				self.hasPrevLiveFk = false;
			} else {
				self.ComputeLiveFootFeatures(pass.modelNode, pass.ctx, pass.deltaTime, query);
			}
		}

		[[nodiscard]] bool AdvanceBlendStack(
			Impl&                           self,
			const Matching::MotionDatabase& db,
			const Matching::QueryFeatures&  query,
			float                           deltaTime,
			std::int32_t&                   outLocalFrame,
			bool&                           outNearClipEnd) noexcept
		{
			outLocalFrame = 0;
			outNearClipEnd = false;
			if (self.mode != DriveMode::kActive || self.blendStack.Empty()) {
				return true;
			}
			const auto* outgoing = db.FindPlayableClip(self.currentClip);
			self.blendStack.AdvanceSlots(deltaTime, query.stopFacing.ContinuesReversal(outgoing));
			if (const auto* primary = self.blendStack.PrimarySlot()) {
				const auto* primaryClip = db.FindPlayableClip(primary->clipIndex);
				if (!primaryClip) return false;
				self.currentClip = primary->clipIndex;
				self.localTimeSec = primary->localTimeSec;
				self.playRate = primary->playRate;
				const auto& curClip = *primaryClip;
				outLocalFrame = std::clamp<std::int32_t>(
					static_cast<std::int32_t>(std::lround(self.localTimeSec * curClip.fps)),
					0, static_cast<std::int32_t>(curClip.frameCount) - 1);
				if (!curClip.isLoop &&
				    (self.localTimeSec >= curClip.DurationSec() ||
				     outLocalFrame + 4 >= static_cast<std::int32_t>(curClip.frameCount))) {
					outNearClipEnd = true;
				}
			}
			return true;
		}

		[[nodiscard]] SelectionSignals EvaluateSelectionSignals(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			std::int32_t                    curLocalFrame,
			Matching::QueryFeatures&        query,
			bool&                           ioFuturePredicted) noexcept
		{
			const auto& ctx = pass.ctx;
			const auto& feelCfg = pass.feelCfg;
			const bool combatMode = pass.combatMode;
			const float deltaTime = pass.deltaTime;

			SelectionSignals sig{};
			const bool inputChanged = (ctx.input.lastChangeNs != self.lastInputChangeNs);
			self.lastInputChangeNs = ctx.input.lastChangeNs;
			sig.hasMoveIntent = query.isMoving;
			// Entry selection and rate calculation share the same pre-warp velocity and heading.
			sig.desiredWorldYaw = sig.hasMoveIntent
				? Math::Wrap2Pi(ctx.cameraYawRad + std::atan2(ctx.input.moveX, ctx.input.moveY))
				: pass.preVisualHeading;
			sig.trajVx = self.trajectory.SmoothedVelX();
			sig.trajVy = self.trajectory.SmoothedVelY();
			const float trajSpd = Math::FastHypot(sig.trajVx, sig.trajVy);
			sig.velDotDesired = (trajSpd > 0.25f && sig.hasMoveIntent)
				? std::clamp((sig.trajVx * std::sin(sig.desiredWorldYaw) + sig.trajVy * std::cos(sig.desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
				: 1.0f;
			sig.isMovingRisingEdge = sig.hasMoveIntent && !self.prevIsMoving;
			self.prevIsMoving = sig.hasMoveIntent;

			sig.curClipPtr = db.FindPlayableClip(self.currentClip);
			const bool curIsTurn180 = sig.curClipPtr && sig.curClipPtr->isTurn && sig.curClipPtr->isTurn180;

			const bool curFromStandOrStart = !sig.curClipPtr ||
			                                 (sig.curClipPtr->gait == Matching::ClipGait::kIdle) ||
			                                 sig.curClipPtr->isStart;
			const double stopDebounceSec = (combatMode || (!ctx.isSneaking && curFromStandOrStart && db.hasMicroStepClips))
				? std::min(0.035, static_cast<double>(feelCfg.stopDebounceSec))
				: static_cast<double>(feelCfg.stopDebounceSec);
			const bool stoppingInput = (!sig.hasMoveIntent && pass.moveMag <= 0.08f) || (!combatMode && query.desiredSpeedXY < 0.15f);
			if (stoppingInput) {
				if (self.zeroInputSinceSec < 0.0) {
					self.zeroInputSinceSec = ctx.nowSec;
					if (query.actualSpeedXY > 0.25f || curIsTurn180 || query.stopFacing.style != Matching::StopStyle::kForward) {
						self.stopDebouncePending = true;
					}
				}
				if (self.stopDebouncePending && Matching::MotionMatcher::StopReady(query, sig.curClipPtr,
				    ctx.nowSec - self.zeroInputSinceSec, stopDebounceSec, deltaTime)) {
					sig.stopReady = true;
					self.stopDebouncePending = false;
				}
			} else if (sig.hasMoveIntent) {
				self.zeroInputSinceSec = -1.0;
				self.stopDebouncePending = false;
			}

			// Use ADS/nativeSpeed-aware query flags in Combat mode so holding RMB never trips gaitChanged.
			sig.trackedSprint = combatMode ? query.sprintHeld : pass.effectiveSprint;
			const bool trackedWalk = combatMode ? query.walkMode : pass.walkMode;
			if (sig.hasMoveIntent) {
				sig.gaitChanged = (sig.trackedSprint != self.prevEffectiveSprint) || (trackedWalk != self.prevWalkMode);
				self.prevEffectiveSprint = sig.trackedSprint;
				self.prevWalkMode = trackedWalk;
			} else if (!self.stopDebouncePending) {
				self.prevEffectiveSprint = false;
				self.prevWalkMode = false;
			}

			sig.curIsIdleLoop = sig.curClipPtr &&
			                    (sig.curClipPtr->gait == Matching::ClipGait::kIdle) &&
			                    sig.curClipPtr->isLoop && !sig.curClipPtr->isIdleBreak;
			sig.curIsIdleBreak = sig.curClipPtr && sig.curClipPtr->isIdleBreak;
			sig.curIsStanceTrans = sig.curClipPtr && sig.curClipPtr->isStanceTransition;
			sig.curIsIdleOrStand = sig.curClipPtr &&
				(sig.curClipPtr->gait == Matching::ClipGait::kIdle ||
				 sig.curClipPtr->gait == Matching::ClipGait::kStandTurn ||
				 sig.curClipPtr->isMicroStep ||
				 sig.curIsStanceTrans);
			sig.resumeStop = sig.isMovingRisingEdge && sig.curClipPtr && !combatMode &&
				sig.curClipPtr->isStop && sig.curClipPtr->stopStyle == Matching::StopStyle::kForward;

			std::uint32_t curTurn180LockEnd = 0u;
			if (curIsTurn180) {
				std::uint32_t lockStartUnused = 0u;
				Matching::MotionMatcher::Turn180LockWindow(*sig.curClipPtr, query, lockStartUnused, curTurn180LockEnd);
			}
			if (curIsTurn180 && sig.hasMoveIntent) {
				self.trajectory.PredictFuture(query);
				ioFuturePredicted = true;
			}
			sig.turn180Cancelled = curIsTurn180 && sig.hasMoveIntent &&
				Matching::MotionMatcher::IsTurn180Cancelled(
					*sig.curClipPtr, query, static_cast<std::uint32_t>(std::max(0, curLocalFrame)));
			sig.curCommittedTurn180 = curIsTurn180 && sig.hasMoveIntent &&
				(curLocalFrame <= static_cast<std::int32_t>(curTurn180LockEnd)) && !sig.turn180Cancelled;

			sig.inputMoveChanged = inputChanged && sig.hasMoveIntent;
			sig.effectiveReversal = !combatMode && (pass.inReversalPivot || query.inReversal);
			sig.reversalTriggered = sig.effectiveReversal && !self.prevEffectiveReversal;
			self.prevEffectiveReversal = sig.effectiveReversal;
			sig.strafeRevTriggered = combatMode && query.strafeReversal && !self.prevStrafeReversal;
			self.prevStrafeReversal = combatMode && query.strafeReversal;
			sig.strafeCut90Triggered = combatMode && query.strafeCut90 && !self.prevStrafeCut90;
			self.prevStrafeCut90 = combatMode && query.strafeCut90;
			sig.cut90Triggered = !combatMode && query.sustainedCut90 && !self.prevSustainedCut90;
			self.prevSustainedCut90 = !combatMode && query.sustainedCut90;

			sig.entering = (self.mode != DriveMode::kActive);
			sig.stanceChanged = !sig.entering && (ctx.isSneaking != self.prevIsSneaking);
			self.prevIsSneaking = ctx.isSneaking;

			const std::int32_t stanceExitFrame = (sig.curIsStanceTrans && sig.curClipPtr->isCrouch) ? 32 : 34;
			sig.stanceTransDone = sig.curIsStanceTrans && (curLocalFrame >= stanceExitFrame);
			sig.cancelIdleBreak = sig.curIsIdleBreak && (sig.hasMoveIntent || query.actualSpeedXY >= 0.25f || sig.stanceChanged);
			sig.cancelStanceTrans = sig.curIsStanceTrans && (sig.hasMoveIntent || query.actualSpeedXY >= 0.30f || sig.stanceChanged);

			sig.curIsStandTurn = sig.curClipPtr && sig.curClipPtr->isStandTurn;
			sig.loweredWeapon = (ctx.weaponState != 0u) && ctx.isWeaponLowered;
			const bool stationaryGroundedForGate =
				!sig.hasMoveIntent && (query.actualSpeedXY < 0.30f) && !pass.airStep.ownsPose && !pass.slideStep.ownsPose &&
				!(sig.curClipPtr && (sig.curClipPtr->isStop || sig.curClipPtr->isMicroStep));
			if (sig.entering) {
				self.combatTurnGate.SyncHeading(ctx.headingRad);
			}
			sig.combatNoBodyTwist = combatMode && self.combatTurnGate.UpdateSuppressTwist(
				ctx.headingRad,
				deltaTime,
				Movement::Directional::IsCameraFreeOrbiting(),
				sig.loweredWeapon,
				stationaryGroundedForGate,
				sig.curIsStandTurn);
			return sig;
		}

		[[nodiscard]] bool ApplyAirborneClip(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			bool                            entering,
			bool&                           ioSwitchedClip) noexcept
		{
			const auto& airStep = pass.airStep;
			const auto& ctx = pass.ctx;
			if (airStep.switchedClip) {
				const auto* selected = db.FindPlayableClip(airStep.clipIndex);
				if (!selected) return false;
				self.currentClip = airStep.clipIndex;
				const auto& nextClip = *selected;
				self.localTimeSec = std::clamp(airStep.entryTimeSec, 0.0f, nextClip.DurationSec());
				self.playRate = airStep.playRate;
				self.lastSwitchSec = ctx.nowSec;
				ioSwitchedClip = true;
				// Takeoff, StepOff, and PreLand keep crisp C1 frame-0 response; Landing uses C2 kQuintic
				// so touchdown stacks smoothly with PelvisDynamics's frame-0 vertical impulse.
				const bool ballisticTakeoff =
					(airStep.phase == AirbornePhase::kJumpStart) ||
					(airStep.phase == AirbornePhase::kStepOff) ||
					(airStep.phase == AirbornePhase::kPreLand);
				const float airBlend = entering
					? 0.05f
					: std::clamp(airStep.blendDurationSec * (0.90f + 0.10f * pass.feelCfg.blendScale), 0.08f, 0.42f);
				self.blendStack.PushClip(
					self.currentClip, self.localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
					airStep.playRate, airBlend, 0.0f,
					ballisticTakeoff ? BlendCurve::kNatural : BlendCurve::kQuintic,
					ballisticTakeoff ? pass.deltaTime : 0.0f);
				if (!entering && !self.inertializer.IsActive() && self.blendStack.LastEvictedWeight() >= 0.03f) {
					self.stackInertializer.TriggerTransition(self.displayedPose, 0.09f);
				}
				self.footLock.SoftReleasePins();
				self.idleBreak.Reset();
				self.turnPhase.Reset();
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (airStep.phase != self.diag.prevAirPhase && self.diag.airborneCount < 24u) {
				++self.diag.airborneCount;
				const char* clipName = (self.currentClip >= 0 && static_cast<std::size_t>(self.currentClip) < db.clips.size())
					? db.clips[static_cast<std::size_t>(self.currentClip)].name.c_str()
					: "<none>";
				REX::INFO("[Airborne] {} -> clip='{}' (js={}, inJ={}, air={}, gnd={}, lnd={}, g={:.2f}G, rate={:.2f}x, vz={:+.2f}, imp={:.2f}, drop={:.2f}m, heavy={})",
					AirborneController::PhaseName(airStep.phase),
					clipName,
					ctx.hasSyncJumpState ? ctx.syncJumpState : -1,
					ctx.inJumpState ? 1 : 0,
					ctx.isInAir ? 1 : 0,
					ctx.isTouchingGround ? 1 : 0,
					ctx.isLandingGraph ? 1 : 0,
					airStep.effectiveGravityG,
					airStep.playRate,
					airStep.verticalVelMps,
					airStep.peakImpactSpeedMps,
					airStep.fallDropM,
					airStep.isHeavyLanding ? 1 : 0);
			}
			self.diag.prevAirPhase = airStep.phase;
			self.diag.prevSlidePhase = SlidePhase::kInactive;
#endif
			return true;
		}

		[[nodiscard]] bool ApplySlideClip(
			Impl&                                         self,
			const PosePassInput&                          pass,
			const Matching::MotionDatabase&               db,
			[[maybe_unused]] const Matching::QueryFeatures& query,
			bool                                          entering,
			bool&                                         ioSwitchedClip) noexcept
		{
			const auto& slideStep = pass.slideStep;
			const auto& ctx = pass.ctx;
			if (slideStep.switchedClip) {
				const auto* selected = db.FindPlayableClip(slideStep.clipIndex);
				if (!selected) return false;
				self.currentClip = slideStep.clipIndex;
				const auto& nextClip = *selected;
				self.localTimeSec = std::clamp(slideStep.entryTimeSec, 0.0f, nextClip.DurationSec());
				self.playRate = slideStep.playRate;
				self.lastSwitchSec = ctx.nowSec;
				ioSwitchedClip = true;
				const bool snappyDrop = (slideStep.phase == SlidePhase::kInto);
				const float slideBlend = entering
					? 0.05f
					: std::clamp(slideStep.blendDurationSec * (0.90f + 0.10f * pass.feelCfg.blendScale), 0.07f, 0.28f);
				self.blendStack.PushClip(
					self.currentClip, self.localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
					slideStep.playRate, slideBlend, 0.0f,
					snappyDrop ? BlendCurve::kNatural : BlendCurve::kQuintic,
					snappyDrop ? pass.deltaTime : 0.0f);
				if (!entering && !self.inertializer.IsActive() && self.blendStack.LastEvictedWeight() >= 0.03f) {
					self.stackInertializer.TriggerTransition(self.displayedPose, 0.09f);
				}
				self.footLock.SoftReleasePins();
				self.idleBreak.Reset();
				self.turnPhase.Reset();
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			self.diag.prevAirPhase = AirbornePhase::kGrounded;
			if (slideStep.phase != self.diag.prevSlidePhase && self.diag.slideCount < 24u) {
				++self.diag.slideCount;
				const char* clipName = (self.currentClip >= 0 && static_cast<std::size_t>(self.currentClip) < db.clips.size())
					? db.clips[static_cast<std::size_t>(self.currentClip)].name.c_str()
					: "<none>";
				REX::INFO("[Slide] {} -> clip='{}' (sliding={}, sneak={}, spd={:.2f} m/s, rate={:.2f}x, slopePitch={:+.1f}d)",
					SlideController::PhaseName(slideStep.phase),
					clipName,
					ctx.isSliding ? 1 : 0,
					ctx.isSneaking ? 1 : 0,
					query.actualSpeedXY,
					slideStep.playRate,
					slideStep.slopePitchRad * Math::kRadToDeg);
			}
			self.diag.prevSlidePhase = slideStep.phase;
#endif
			return true;
		}

		[[nodiscard]] float ComputeGroundedBlendDuration(
			const PosePassInput&           pass,
			const SelectionSignals&        sig,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     nextClip,
			bool                           wasIdleBreak,
			bool                           wasStanceTrans,
			bool                           forceImmediateSwitch,
			bool                           directEntry,
			bool                           hasTransfer,
			bool                           leavingDirected) noexcept
		{
			const bool combatMode = pass.combatMode;
			float blendDur = combatMode ? 0.20f : 0.27f;
			if (sig.entering) {
				blendDur = 0.05f;
			} else if (pass.airStep.justFinishedLanding) {
				blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.28f : 0.24f;
			} else if (pass.slideStep.justFinishedSlideExit) {
				blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.24f : 0.20f;
			} else if (wasIdleBreak && pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = 0.45f;
			} else if (wasStanceTrans && pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = 0.32f;
			} else if (sig.curClipPtr && (sig.curClipPtr->isStop || sig.curClipPtr->isMicroStep) &&
			           pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = Matching::MotionMatcher::StopToIdleBlendSec(*sig.curClipPtr, query);
			} else if (sig.stanceChanged) {
				blendDur = 0.28f;
			} else if (nextClip.isPivot || nextClip.isBoxCut) {
				blendDur = 0.14f;
			} else if (nextClip.isStandTurn) {
				blendDur = combatMode ? 0.11f : 0.20f;
			} else if (sig.curIsStandTurn && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = 0.20f;
			} else if (nextClip.isTurn) {
				blendDur = Matching::MotionMatcher::TurnEntryBlendSec(nextClip, query);
			} else if (nextClip.isStop) {
				blendDur = combatMode ? 0.16f : Matching::MotionMatcher::StopEntryBlendSec(nextClip, query);
			} else if (nextClip.isMicroStep) {
				blendDur = 0.14f;
			} else if (nextClip.isTransition || nextClip.isStart) {
				blendDur = 0.16f;
			} else if (forceImmediateSwitch) {
				blendDur = combatMode ? 0.16f : 0.20f;
			}
			if (!sig.entering && !wasIdleBreak) {
				blendDur = Matching::MotionMatcher::ScaledBlendSec(nextClip, query, blendDur, pass.feelCfg.blendScale);
			}
			if (directEntry) {
				blendDur = hasTransfer ? 0.090f : (nextClip.isLoop ? 0.16f : 0.105f);
			} else if (leavingDirected && nextClip.isLoop) {
				blendDur = sig.curClipPtr->isLoop ? 0.16f : 0.115f;
			}
			return blendDur;
		}

		[[nodiscard]] bool CommitGroundedMatch(
			Impl&                                    self,
			const PosePassInput&                     pass,
			const Matching::MotionDatabase&          db,
			const SelectionSignals&                  sig,
			const Matching::QueryFeatures&           query,
			const Matching::MatchResult&             match,
			const Matching::SprintCurve::Pick&       curve,
			bool                                     hasTransfer,
			bool                                     directEntry,
			bool                                     leavingDirected,
			bool                                     forceImmediateSwitch,
			bool                                     standTurnRevCancel,
			bool&                                    ioSwitchedClip) noexcept
		{
			const bool wasIdleBreak = !sig.entering && sig.curIsIdleBreak;
			const bool wasStanceTrans = !sig.entering && sig.curIsStanceTrans;
			const auto* selected = match.Resolve(db);
			if (!selected) return false;
			self.currentClip = match.clipIndex;
			const auto& nextClip = *selected;
			self.localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
			self.lastSwitchSec = pass.ctx.nowSec;
			ioSwitchedClip = true;
			if (nextClip.isStandTurn) {
				self.standTurnStartHeading = pass.ctx.headingRad;
				self.standTurnStartVisualHeading = pass.preVisualHeading;
			}

			const float blendDur = ComputeGroundedBlendDuration(
				pass, sig, query, nextClip, wasIdleBreak, wasStanceTrans,
				forceImmediateSwitch, directEntry, hasTransfer, leavingDirected);
			const bool matchedTurn = query.matchPivotTiming && nextClip.isTurn && !directEntry;

			const auto& entryMf = db.frames[nextClip.startFrameIndex + match.localFrame];
			const float entryVelDot = !pass.combatMode && nextClip.isStart ? sig.velDotDesired : 1.0f;
			const float standTurnUrgency = std::max(
				std::abs(query.camYawRateCw) / 2.20f,
				std::abs(query.camErrCw) / 1.40f);
			const bool useDistMatchedStopEntry =
				nextClip.isStop && !nextClip.isMicroStep && !sig.hasMoveIntent &&
				query.predictedStopDistM >= 0.0f && nextClip.stopZeroSpeedFrame > 0u;
			const float entryRemTurnCw = Math::WrapPi(sig.desiredWorldYaw - pass.preVisualHeading);
			const bool entryIsRefacePivot =
				nextClip.isStart && nextClip.turnDir != 0 &&
				(std::abs(entryRemTurnCw) > 0.30f || (match.localFrame < 14u && query.actualSpeedXY >= 0.08f));
			const float standRate = pass.combatMode
				? std::clamp(0.95f + std::max(0.0f, standTurnUrgency - 0.85f) * 0.45f, 0.95f, 1.85f)
				: 1.0f;
			const float initRate = curve.clip >= 0 ? curve.rate : nextClip.isStandTurn
				? standRate
				: ((nextClip.isTurn && nextClip.isTurn180)
					? pass.feelCfg.turn180SpeedScale
					: (useDistMatchedStopEntry
						? Matching::MotionMatcher::StopPlayRate(db, nextClip, self.localTimeSec, pass.deltaTime, query, pass.combatMode)
						: Matching::MotionMatcher::ComputeGroundedPlayRate(
							query.actualSpeedXY, entryMf.rootSpeedXY, query.speedScale,
							pass.combatMode, nextClip.isStart, nextClip.isLoop, sig.hasMoveIntent, entryVelDot,
							/*isFadingOut=*/false, nextClip.isStop || nextClip.isMicroStep, query.crispStops,
							entryIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(nextClip, query, pass.combatMode))));
			const float initOrientWeight = (nextClip.RefacingStop() || (nextClip.isTurn && nextClip.isTurn180) ||
			                                nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn)
				? 0.0f
				: std::clamp(entryMf.enableWarping, 0.0f, 1.0f);
			OrientationWarper::Config initOrientCfg{};
			if (pass.combatMode) initOrientCfg.maxWarpRad = 0.26f;
			const float initOrientWarpCw = sig.entering
				? 0.0f
				: OrientationWarper::ComputeTargetWarpCw(
					sig.trajVx, sig.trajVy,
					pass.preVisualHeading,
					curve.clip >= 0 ? 0.0f : entryMf.trajPosXY[1][0],
					curve.clip >= 0 ? 1.0f : entryMf.trajPosXY[1][1],
					initOrientWeight, initOrientCfg);
			self.playRate = initRate;

			const bool naturalPlant =
				nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn || nextClip.isMicroStep;
			const bool runningStop = !pass.combatMode && !pass.lowerBodyOnly &&
				Matching::MotionMatcher::IsSpringRunStop(nextClip, query);
			const float upperProfileScale = (pass.combatMode || pass.lowerBodyOnly || matchedTurn)
				? 1.0f
				: ((nextClip.isTurn && nextClip.isTurn180) ? 1.22f : 1.38f);
			const float initElapsed = sig.entering ? 0.0f :
				Matching::MotionMatcher::InitialBlendElapsed(nextClip, query, pass.deltaTime, blendDur);

			InterruptionDeadBlendDecision interruptDec{};
			if (!sig.entering && sig.curClipPtr) {
				interruptDec = self.blendStack.PrepareInterruption(
					db, self.currentClip, sig.turn180Cancelled || standTurnRevCancel, pass.feelCfg.blendScale);
			}
			const bool stopBlend = !sig.entering && !pass.combatMode && !pass.lowerBodyOnly && !self.inertializer.IsActive() &&
				BeginStopBlend(self.blendStack, self.stackInertializer, sig.curClipPtr, nextClip, query,
					self.currentClip, self.localTimeSec, initRate, initOrientWarpCw, blendDur);
			const int poseIndex = (pass.combatMode || pass.lowerBodyOnly)
				? self.currentClip
				: SprintPivotPose(db, self.currentClip, query);

			if (!stopBlend && interruptDec.useDeadBlend && !self.inertializer.IsActive() && self.stackInertializer.HasHistory()) {
				auto& incoming = self.blendStack.ReplaceWithSingleClip(
					self.currentClip, self.localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
					initRate, initOrientWarpCw);
				incoming.poseIndex = poseIndex;
				incoming.sprintPlant = matchedTurn && query.SprintPlant(nextClip);
				Matching::Inertializer::DeadBlendConfig deadCfg{};
				deadCfg.extrapHalfLifeSec = interruptDec.extrapHalfLifeSec;
				deadCfg.interruptionJoints = {
					self.leftLegChain.hips, self.leftLegChain.thigh, self.leftLegChain.calf, self.leftLegChain.foot,
					self.rightLegChain.thigh, self.rightLegChain.calf, self.rightLegChain.foot
				};
				const float duration = (!matchedTurn && poseIndex == self.currentClip)
					? interruptDec.durationSec
					: std::max(interruptDec.durationSec, blendDur);
				self.stackInertializer.TriggerTransition(self.displayedPose, duration, deadCfg);
			} else if (!stopBlend) {
				if (interruptDec.useDeadBlend) {
					self.blendStack.FreezeDemotedBlendIn();
				}
				auto& incoming = self.blendStack.PushClip(
					self.currentClip, self.localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
					initRate, blendDur, initOrientWarpCw,
					matchedTurn ? BlendCurve::kQuadraticInOut : (naturalPlant ? BlendCurve::kNatural : BlendCurve::kQuintic),
					initElapsed, runningStop ? (4.0f / 3.0f) : upperProfileScale,
					Matching::MotionMatcher::RootBlendScale(nextClip, query));
				incoming.poseIndex = poseIndex;
				incoming.sprintPlant = matchedTurn && query.SprintPlant(nextClip);
				if (!pass.combatMode && !pass.lowerBodyOnly) BrakeOutgoingSprint(self.blendStack, db, nextClip, query);
				if (!sig.entering && !self.inertializer.IsActive() && self.blendStack.LastEvictedWeight() >= 0.03f) {
					self.stackInertializer.TriggerTransition(self.displayedPose, 0.09f);
				}
			}
			return true;
		}

		[[nodiscard]] bool SelectGroundedClip(
			Impl&                                             self,
			const PosePassInput&                              pass,
			const LocomotionBank&                             bank,
			const Matching::MotionDatabase&                   db,
			const SelectionSignals&                           sig,
			std::int32_t                                      curLocalFrame,
			bool                                              nearClipEnd,
			const Matching::SprintCurve::Pick&                curve,
			const std::optional<Matching::FootChangeSample>&  transfer,
			int                                               preferred,
			bool                                              leavingDirected,
			Matching::QueryFeatures&                          query,
			bool&                                             ioFuturePredicted,
			bool&                                             ioSwitchedClip,
			bool&                                             outReleasePinsOnSwitch) noexcept
		{
			const auto& ctx = pass.ctx;
			const bool combatMode = pass.combatMode;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			self.diag.prevAirPhase = AirbornePhase::kGrounded;
			self.diag.prevSlidePhase = SlidePhase::kInactive;
#endif
			if (sig.stanceChanged && !sig.hasMoveIntent && query.actualSpeedXY < 0.35f) {
				const std::int32_t transIdx = ctx.isSneaking ? bank.standToCrouchClip : bank.crouchToStandClip;
				if (transIdx >= 0 && static_cast<std::size_t>(transIdx) < db.clips.size()) {
					self.currentClip = transIdx;
					self.localTimeSec = 0.0f;
					self.lastSwitchSec = ctx.nowSec;
					ioSwitchedClip = true;
					const auto& nextClip = db.clips[static_cast<std::size_t>(transIdx)];
					self.blendStack.PushClip(self.currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.14f);
					self.footLock.SoftReleasePins();
					self.idleBreak.Reset();
				}
			}

			if (!combatMode || sig.entering || sig.hasMoveIntent || query.actualSpeedXY >= 0.30f) {
				self.standTurnStalled = false;
			} else if (self.standTurnStalled) {
				if (std::abs(Math::WrapPi(ctx.headingRad - self.standTurnStallHeading)) >= 0.12f ||
				    std::abs(Math::WrapPi(ctx.cameraYawRad - self.standTurnStallCamYaw)) >= 0.20f) {
					self.standTurnStalled = false;
				}
			}

			const std::int32_t curStandTurnSettle = (sig.curIsStandTurn && sig.curClipPtr->standTurnSettleFrame > 0u)
				? static_cast<std::int32_t>(sig.curClipPtr->standTurnSettleFrame)
				: 24;
			const bool standTurnSettled = combatMode && sig.curIsStandTurn && (curLocalFrame >= curStandTurnSettle);
			if (standTurnSettled && !sig.hasMoveIntent && query.actualSpeedXY < 0.30f) {
				// Return to idle if the capsule twist limit prevented progress on a stationary turn.
				const float turnCapDelta = std::abs(Math::WrapPi(ctx.headingRad - self.standTurnStartHeading));
				const float turnVisDelta = std::abs(Math::WrapPi(pass.preVisualHeading - self.standTurnStartVisualHeading));
				if (turnCapDelta < 0.12f && turnVisDelta < 0.15f) {
					self.standTurnStalled = true;
					self.standTurnStallHeading = ctx.headingRad;
					self.standTurnStallCamYaw = ctx.cameraYawRad;
				}
			}
			if (self.standTurnStalled || (sig.combatNoBodyTwist && !sig.hasMoveIntent && query.actualSpeedXY < 0.30f)) {
				query.turnInPlaceDeltaCw = 0.0f;
			}
			const bool standTurnNoTwistExit = combatMode && sig.curIsStandTurn && sig.combatNoBodyTwist && !sig.hasMoveIntent;
			const bool standTurnRevCancel = combatMode && sig.curIsStandTurn && !sig.hasMoveIntent &&
			                                !self.standTurnStalled && !sig.combatNoBodyTwist &&
			                                (std::abs(query.camErrCw) >= 0.66f) &&
			                                (sig.curClipPtr->turnDir != 0) &&
			                                (((query.camErrCw > 0.0f) ? 1 : -1) != sig.curClipPtr->turnDir);
			const std::uint32_t curLocalFrameU = static_cast<std::uint32_t>(std::max(0, curLocalFrame));
			const bool curIsActiveStopSettle = combatMode && sig.curClipPtr && !sig.hasMoveIntent &&
			                                   ((sig.curClipPtr->isStop && curLocalFrameU < Matching::MotionMatcher::StrafeStopSettleFrame(*sig.curClipPtr)) ||
			                                    (sig.curClipPtr->isMicroStep && Matching::MotionMatcher::IsMicroStepStillCommitted(*sig.curClipPtr, query, curLocalFrameU, /*strafeMode=*/true)));
			const bool wantStandTurn = combatMode && !sig.hasMoveIntent && (query.actualSpeedXY < 0.30f) &&
			                           !sig.curIsStandTurn && !curIsActiveStopSettle && !self.standTurnStalled && !sig.combatNoBodyTwist &&
			                           (std::abs(query.turnInPlaceDeltaCw) >= 0.45f);
			const bool curCommittedStrafePivot = combatMode && sig.curClipPtr &&
			                                     (sig.curClipPtr->isPivot || sig.curClipPtr->isBoxCut) && sig.hasMoveIntent &&
			                                     (curLocalFrame < static_cast<std::int32_t>(Matching::MotionMatcher::StrafePivotExitFrame(*sig.curClipPtr)));

			const bool minStartHoldClear = (self.lastSwitchSec < 0.0) || ((ctx.nowSec - self.lastSwitchSec) >= 0.11);
			const bool lowSpeedStart = sig.curClipPtr && sig.curClipPtr->isStart && (query.smoothedSpeedXY < 1.35f);
			const bool sameDirRefaceStart = sig.curClipPtr && sig.curClipPtr->isStart && sig.curClipPtr->turnDir != 0 &&
			                                (query.capsuleTurnDir == 0 || sig.curClipPtr->turnDir == query.capsuleTurnDir) &&
			                                curLocalFrame < 14;
			const bool allowInputForce = sig.curIsIdleOrStand ||
			                             (sig.effectiveReversal && !sig.curCommittedTurn180 && !sameDirRefaceStart &&
			                              (!lowSpeedStart || minStartHoldClear));
			const bool forceImmediateSwitch =
				(!combatMode && self.wall.Planted() && self.wall.CanReach() && !sig.hasMoveIntent &&
				 sig.curClipPtr && sig.curClipPtr->isStart) ||
				leavingDirected || sig.entering || pass.airStep.justFinishedLanding || pass.slideStep.justFinishedSlideExit ||
				nearClipEnd || sig.stopReady || sig.stanceChanged || sig.stanceTransDone ||
				sig.cancelIdleBreak || sig.cancelStanceTrans || sig.turn180Cancelled ||
				standTurnSettled || standTurnNoTwistExit || standTurnRevCancel || wantStandTurn ||
				(!sig.curCommittedTurn180 && (sig.gaitChanged || sig.reversalTriggered)) ||
				(!curCommittedStrafePivot && (sig.strafeRevTriggered || sig.strafeCut90Triggered)) ||
				sig.resumeStop || (sig.isMovingRisingEdge && sig.curIsIdleOrStand) ||
				(sig.inputMoveChanged && allowInputForce);

			// Soft-release FootLockIK pins only on stance/direction/stop discontinuities.
			outReleasePinsOnSwitch =
				sig.entering || sig.stopReady || sig.stanceChanged || sig.stanceTransDone ||
				sig.cancelIdleBreak || sig.cancelStanceTrans || sig.turn180Cancelled ||
				standTurnSettled || standTurnNoTwistExit || standTurnRevCancel || wantStandTurn ||
				(!sig.curCommittedTurn180 && sig.reversalTriggered) ||
				(!curCommittedStrafePivot && (sig.strafeRevTriggered || sig.strafeCut90Triggered)) ||
				sig.resumeStop || (sig.isMovingRisingEdge && sig.curIsIdleOrStand);

			const bool cooldownClear = (self.lastSwitchSec < 0.0) || ((ctx.nowSec - self.lastSwitchSec) >= (combatMode ? 0.08 : 0.10));
			const bool holdSpecialClip = (sig.curIsIdleBreak || sig.curIsStanceTrans) && !forceImmediateSwitch && !sig.inputMoveChanged && !sig.cut90Triggered;
			const bool searchDue = !ioSwitchedClip && preferred < 0 && !holdSpecialClip && (
				forceImmediateSwitch || sig.inputMoveChanged || sig.cut90Triggered ||
				(!self.stopDebouncePending && cooldownClear &&
				 (self.lastSearchSec < 0.0 || (ctx.nowSec - self.lastSearchSec) >= 0.035)));

			const bool directEntry = !ioSwitchedClip && preferred >= 0 && preferred != self.currentClip;
			if (searchDue || directEntry) {
				if (searchDue && !ioFuturePredicted) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryPredict);
					if (combatMode) {
						self.trajectory.PredictFutureStrafe(query);
					} else {
						self.trajectory.PredictFuture(query);
					}
					ioFuturePredicted = true;
				}
				self.lastSearchSec = ctx.nowSec;
				Matching::MatchResult match{};
				if (directEntry) {
					const auto* clip = db.FindPlayableClip(preferred);
					if (!clip) return false;
					match.clipIndex = static_cast<std::uint16_t>(preferred);
					match.localFrame = static_cast<std::uint16_t>(
						transfer ? std::lround(transfer->entrySec * clip->fps) : curve.frame);
					match.globalFrame = clip->startFrameIndex + match.localFrame;
					match.switched = true;
				} else {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverMotionMatcherSearch);
					match = combatMode
						? Matching::MotionMatcher::SearchStrafe(
							db, query,
							sig.entering ? -1 : self.currentClip,
							sig.entering ? 0 : curLocalFrame,
							forceImmediateSwitch)
						: Matching::MotionMatcher::Search(
							db, query,
							sig.entering ? -1 : self.currentClip,
							sig.entering ? 0 : curLocalFrame,
							forceImmediateSwitch);
				}

				if (sig.entering || match.switched) {
					if (!CommitGroundedMatch(
						self, pass, db, sig, query, match, curve,
						transfer.has_value(), directEntry, leavingDirected,
						forceImmediateSwitch, standTurnRevCancel, ioSwitchedClip)) {
						return false;
					}
				}
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (sig.stanceChanged && self.diag.stanceCount < 12) {
				++self.diag.stanceCount;
				const char* clipName = (self.currentClip >= 0 && static_cast<std::size_t>(self.currentClip) < db.clips.size())
					? db.clips[static_cast<std::size_t>(self.currentClip)].name.c_str()
					: "<none>";
				const float clipFrame = (self.currentClip >= 0 && static_cast<std::size_t>(self.currentClip) < db.clips.size())
					? (self.localTimeSec * db.clips[static_cast<std::size_t>(self.currentClip)].fps)
					: 0.0f;
				REX::INFO("[Locomotion] Stance -> {} (mode={}, spd={:.2f} m/s, clip='{}', f={:.1f})",
					ctx.isSneaking ? "CROUCH" : "STAND",
					combatMode ? "combat" : "holstered",
					query.actualSpeedXY, clipName, clipFrame);
			}
#endif

			if (!combatMode && !pass.lowerBodyOnly && !sig.entering && !ioSwitchedClip) {
				std::int32_t breakClip = -1;
				const bool curCrouchIdle = sig.curClipPtr && sig.curClipPtr->isCrouch;
				if (self.idleBreak.Tick(sig.curIsIdleLoop, sig.hasMoveIntent || self.wall.Blocked(), query.actualSpeedXY, pass.deltaTime, breakClip, {}, curCrouchIdle)) {
					const auto* nextClip = db.FindPlayableClip(breakClip);
					if (!nextClip) return false;
					self.currentClip = breakClip;
					self.localTimeSec = 0.0f;
					self.lastSwitchSec = ctx.nowSec;
					ioSwitchedClip = true;
					self.blendStack.PushClip(self.currentClip, 0.0f, false, nextClip->DurationSec(), 1.0f, 0.48f);
					self.footLock.SoftReleasePins();
				}
			}
			return true;
		}

		[[nodiscard]] bool SampleActiveSlots(
			Impl&                           self,
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			const ClipLibrary&              clips,
			SampledSlots&                   outSlots,
			SampledFrame&                   out) noexcept
		{
			outSlots = {};
			out = {};
			auto& slots = self.blendStack.MutableSlots();
			outSlots.useBlendProfile =
				!pass.combatMode && !pass.lowerBodyOnly && self.blendStack.HasSplitUpperWeights() &&
				(self.ozzBlendTierFactor.size() == static_cast<std::size_t>(clips.skeleton->num_soa_joints()));

			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOzzSampleSlots);
			const bool interrupted = self.blendStack.ActiveCount() > 2;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				const auto& slot = slots[slotIdx];
				const float effectiveSlotWeight = outSlots.useBlendProfile ? std::max(slot.weight, slot.upperWeight) : slot.weight;
				if (!slot.active) continue;
				const auto pair = slot.ResolveClips(db);
				if (!pair) return false;
				if (effectiveSlotWeight <= 1e-4f) continue;
				if (!self.SampleClipIntoSoa(slotIdx, slot.poseIndex, slot.localTimeSec, interrupted, self.slotSoa[slotIdx])) {
					return false;
				}
				outSlots.blendLayers[outSlots.sampledCount].transform = ozz::make_span(self.slotSoa[slotIdx]);
				if (outSlots.useBlendProfile) {
					const float wLow = std::max(0.0f, slot.weight);
					const float wUp = std::max(0.0f, slot.upperWeight);
					auto& jw = self.slotJointWeights[slotIdx];
					FillSplitJointWeights(self.ozzBlendTierFactor, wLow, wUp, jw);
					SetRootBlendWeight(jw, self.comOzzIndex, slot.rootWeight);
					outSlots.blendLayers[outSlots.sampledCount].weight = 1.0f;
					outSlots.blendLayers[outSlots.sampledCount].joint_weights = ozz::make_span(jw);
				} else {
					outSlots.blendLayers[outSlots.sampledCount].weight = slot.weight;
					outSlots.blendLayers[outSlots.sampledCount].joint_weights = {};
				}
				outSlots.singleSlotIdx = slotIdx;
				++outSlots.sampledCount;

				const auto& sc = pair->movement;
				const float ef = slot.localTimeSec * sc.fps;
				const auto sf0 = static_cast<std::uint32_t>(
					std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
				const std::uint32_t sf1 = sc.isLoop
					? ((sf0 + 1u) % sc.frameCount)
					: std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
				const float sfrac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
				const auto& m0 = db.frames[sc.startFrameIndex + sf0];
				const auto& m1 = db.frames[sc.startFrameIndex + sf1];

				auto& sf = outSlots.slotFeat[slotIdx];
				sf.movement = &sc;
				sf.rootSpeed = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * sfrac;
				sf.dispX = m0.trajPosXY[1][0] + (m1.trajPosXY[1][0] - m0.trajPosXY[1][0]) * sfrac;
				sf.dispY = m0.trajPosXY[1][1] + (m1.trajPosXY[1][1] - m0.trajPosXY[1][1]) * sfrac;
				sf.enableWarping = m0.enableWarping + (m1.enableWarping - m0.enableWarping) * sfrac;

				const float w = slot.weight;
				out.clipRootSpeed += sf.rootSpeed * w;
				const auto& take = pair->pose;
				const auto& p0 = db.frames[take.startFrameIndex + std::min(sf0, take.frameCount - 1)];
				const auto& p1 = db.frames[take.startFrameIndex + std::min(sf1, take.frameCount - 1)];
				sf.yawRateCcw = p0.rootYawRate + (p1.rootYawRate - p0.rootYawRate) * sfrac;
				out.contactL += (p0.contactL + (p1.contactL - p0.contactL) * sfrac) * w;
				out.contactR += (p0.contactR + (p1.contactR - p0.contactR) * sfrac) * w;
				out.enableWarping += sf.enableWarping * w;
				out.disableAdditiveLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * sfrac) * w;
				outSlots.featureWeightSum += w;
			}
			return outSlots.sampledCount > 0;
		}

		[[nodiscard]] float ComputeStandTurnYawScale(
			const PosePassInput&            pass,
			const Matching::MotionDatabase& db,
			const Matching::ClipEntry&      activeClip,
			const Matching::QueryFeatures&  query,
			float                           localTimeSec) noexcept
		{
			if (!pass.combatMode || !activeClip.isStandTurn || pass.airStep.ownsPose || pass.slideStep.ownsPose) {
				return 1.0f;
			}
			const auto& ctx = pass.ctx;
			const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
				static_cast<int>(std::lround(localTimeSec * activeClip.fps)),
				0, static_cast<int>(activeClip.frameCount) - 1));
			const float remClipCw = -db.frameRemainingYawCcw[activeClip.startFrameIndex + curF];
			const float capCamErr = Math::WrapPi(ctx.cameraYawRad - ctx.headingRad);
			const float targetYaw = (std::abs(capCamErr) > OffsetRootBoneController::kMaxCombatComFromCapRad &&
			                         std::abs(query.headingYawRateCw) < 0.50f &&
			                         std::abs(query.camYawRateCw) < 0.50f)
				? Math::Wrap2Pi(ctx.headingRad + std::clamp(
					capCamErr,
					-OffsetRootBoneController::kMaxCombatComFromCapRad,
					OffsetRootBoneController::kMaxCombatComFromCapRad))
				: ctx.cameraYawRad;
			const float remCamCw = Math::WrapPi(targetYaw - pass.preVisualHeading);
			if (std::abs(remClipCw) <= 0.08f) {
				return 1.0f;
			}
			return (remCamCw * remClipCw > 0.0f)
				? std::clamp(remCamCw / remClipCw, 0.65f, 1.30f)
				: 0.65f;
		}

		void ComputeSlotTargetPlayRate(
			const Impl&                        self,
			const PosePassInput&               pass,
			const Matching::MotionDatabase&    db,
			const Matching::QueryFeatures&     query,
			const BlendStackSlot&              slot,
			const SlotFeatures&                sf,
			const Matching::SprintCurve::Pick& curve,
			const SampledFrame&                out,
			bool                               phaseMatchActive,
			float                              velDotDesired,
			float                              remDesiredTurnCw,
			float&                             outTargetRate,
			float&                             outHalfLife) noexcept
		{
			const auto& sc = *sf.movement;
			const bool isFadingOut = !slot.isPrimary;
			const bool useTurnRate = slot.isPrimary && phaseMatchActive;
			outTargetRate = 1.0f;
			outHalfLife = 0.080f;

			if (!isFadingOut && curve.clip >= 0 && slot.clipIndex == curve.clip) {
				outTargetRate = curve.rate;
				outHalfLife = 0.025f;
			} else if (sc.isJump) {
				if (pass.airStep.isLandingPose && sc.jumpTargetGait >= 1u && sf.rootSpeed > 0.5f) {
					const float speedRate = std::clamp(
						Matching::MotionMatcher::ComputePlayRate(query.actualSpeedXY, sf.rootSpeed),
						0.88f, 1.28f);
					outTargetRate = std::clamp(speedRate * std::clamp(pass.airStep.playRate, 0.85f, 1.12f), 0.85f, 1.28f);
				} else {
					outTargetRate = pass.airStep.ownsPose ? pass.airStep.playRate : 1.0f;
				}
				outHalfLife = 0.050f;
			} else if (sc.isSlide) {
				const bool movingSlideExit =
					pass.slideStep.isExitingPose &&
					(sc.slideKind == Matching::SlideClipKind::kOutWalk ||
					 sc.slideKind == Matching::SlideClipKind::kOutCrouch ||
					 sc.slideKind == Matching::SlideClipKind::kOutRun ||
					 sc.slideKind == Matching::SlideClipKind::kOutSprint);
				if (movingSlideExit && sf.rootSpeed > 0.5f && query.actualSpeedXY > 0.35f) {
					outTargetRate = std::clamp(
						Matching::MotionMatcher::ComputePlayRate(query.actualSpeedXY, sf.rootSpeed, 0.85f, 1.30f),
						0.85f, 1.30f);
				} else {
					outTargetRate = pass.slideStep.ownsPose ? pass.slideStep.playRate : 1.0f;
				}
				outHalfLife = 0.050f;
			} else if (sc.isStandTurn && !pass.combatMode) {
				outTargetRate = 1.0f;
			} else if (sc.isStandTurn) {
				const float urgency = std::max(
					std::abs(query.camYawRateCw) / 2.20f,
					std::abs(query.camErrCw) / 1.40f);
				outTargetRate = std::clamp(0.95f + std::max(0.0f, urgency - 0.85f) * 0.45f, 0.95f, 1.85f);
				outHalfLife = 0.055f;
			} else if (useTurnRate) {
				outTargetRate = out.turnMatch.playRate;
				outHalfLife = 0.045f;
			} else if (slot.isPrimary && sc.isStop && !sc.isMicroStep && !out.hasMoveInput &&
			           query.predictedStopDistM >= 0.0f && sc.stopZeroSpeedFrame > 0u) {
				outTargetRate = Matching::MotionMatcher::StopPlayRate(
					db, sc, slot.localTimeSec, pass.deltaTime, query, pass.combatMode,
					self.stopRotation.plan.SprintPivot());
				outHalfLife = 0.045f;
			} else {
				const float slotF = slot.localTimeSec * sc.fps;
				const bool slotIsRefacePivot =
					sc.isStart && sc.turnDir != 0 &&
					(std::abs(remDesiredTurnCw) > 0.30f || (slotF < 14.0f && query.actualSpeedXY >= 0.08f));
				outTargetRate = Matching::MotionMatcher::ComputeGroundedPlayRate(
					query.actualSpeedXY, sf.rootSpeed, query.speedScale,
					pass.combatMode, sc.isStart, sc.isLoop, out.hasMoveInput, velDotDesired,
					isFadingOut, sc.isStop || sc.isMicroStep, query.crispStops,
					slotIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(sc, query, pass.combatMode));
				if (isFadingOut && outTargetRate < slot.playRate) {
					outHalfLife = 0.035f;
				}
			}
		}

		void PublishRootMotionDrive(
			Impl&                                     self,
			const PosePassInput&                      pass,
			const Matching::MotionDatabase&           db,
			const Matching::ClipEntry&                activeClip,
			const Matching::QueryFeatures&            query,
			const SampledFrame&                       out,
			const Matching::TurnPhaseMatcher::Config& turnCfg,
			bool                                      phaseMatchActive,
			bool                                      sprintPlant,
			bool                                      switchedClip) noexcept
		{
			if ((!activeClip.isStop && !activeClip.isStandTurn) || out.hasMoveInput || pass.combatMode ||
			    pass.airStep.ownsPose || pass.slideStep.ownsPose || pass.ctx.isSneaking) {
				self.stopRotation = {};
			} else if (switchedClip) {
				self.stopRotation.Begin(db, activeClip, query.stopFacing, pass.ctx.headingRad, self.localTimeSec);
			}

			if (pass.airStep.isLandingPose && activeClip.isJump && activeClip.jumpTargetGait == 0u) {
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kLandHold, 0.0f, false);
			} else if (pass.airStep.ownsPose || pass.slideStep.ownsPose || self.wall.Blocked()) {
				// A visual stop against a wall must never drive a physical stop or turn.
				Movement::Directional::ClearRootMotionDrive();
			} else if (phaseMatchActive && turnCfg.finishAtRest) {
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kCrouchStopFacing,
					0.0f, false, -out.effectiveYawRateCcw, true, *query.crouchPivotHeading);
			} else if (phaseMatchActive) {
				const float curClipF = self.localTimeSec * activeClip.fps;
				const bool clipPostApex = curClipF >= static_cast<float>(self.turnPhase.CachedApexFrame());
				Movement::Directional::UpdateRootMotionDrive(
					Movement::RootMotionDrive::TurnMode(query.steerSprint, sprintPlant),
					out.effectiveRootSpeed,
					clipPostApex,
					-out.effectiveYawRateCcw,
					out.turnMatch.remainingClipYawRad >= 0.08f);
			} else if (self.stopRotation.Active()) {
				const float heading = self.stopRotation.HeadingAt(db, activeClip, self.localTimeSec + pass.deltaTime * self.playRate);
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (self.stopDebouncePending && !out.hasMoveInput && query.stopFacing.coastCw != 0.0f) {
				const float heading = pass.ctx.headingRad + query.stopFacing.Coast(pass.deltaTime);
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (activeClip.isMicroStep && !out.hasMoveInput) {
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStop, out.effectiveRootSpeed, false);
			} else if (activeClip.isStop && !out.hasMoveInput &&
			           (activeClip.stopZeroSpeedFrame == 0u || query.predictedStopDistM < 0.0f)) {
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStop, out.effectiveRootSpeed, false);
			} else {
				// SmoothMover controls braking distance; feeding warped stops back would oscillate.
				Movement::Directional::ClearRootMotionDrive();
			}
		}

		void UpdatePlayRatesAndRootMotion(
			Impl&                              self,
			const PosePassInput&               pass,
			const Matching::MotionDatabase&    db,
			const Matching::ClipEntry&         activeClip,
			const SelectionSignals&            sig,
			const Matching::SprintCurve::Pick& curve,
			const Matching::QueryFeatures&     query,
			const SampledSlots&                slotsState,
			bool                               switchedClip,
			SampledFrame&                      out,
			GroundedYawBlend&                  outRootYaw,
			bool&                              outSprintPlant) noexcept
		{
			out.hasMoveInput = sig.hasMoveIntent;
			out.desiredWorldYaw = sig.desiredWorldYaw;
			out.effectiveReversal = sig.effectiveReversal;

			if (sig.entering) {
				self.turnPhase.Reset();
			}
			const std::uint32_t turnExitFrame = activeClip.isTurn
				? Matching::MotionMatcher::TurnExitFrame(activeClip, query)
				: 44u;
			const float remDesiredTurnCw = Math::WrapPi(query.crouchPivotHeading.value_or(sig.desiredWorldYaw) - pass.preVisualHeading);

			const auto* turnSlot = self.blendStack.PrimarySlot();
			outSprintPlant = turnSlot && turnSlot->sprintPlant;
			auto turnCfg = pass.feelCfg.TurnTiming(db, activeClip, outSprintPlant);
			turnCfg.finishAtRest = query.crouchPivotHeading.has_value() && activeClip.isCrouch;
			out.turnMatch = self.turnPhase.Update(
				db, self.currentClip, activeClip, self.localTimeSec, turnExitFrame,
				query.smoothedSpeedXY, sig.velDotDesired, remDesiredTurnCw, pass.deltaTime, turnCfg);

			const bool phaseMatchActive =
				!pass.combatMode && !pass.airStep.ownsPose && !pass.slideStep.ownsPose &&
				out.turnMatch.active && activeClip.isTurn180;
			const float standTurnYawScale = ComputeStandTurnYawScale(pass, db, activeClip, query, self.localTimeSec);

			auto& slots = self.blendStack.MutableSlots();
			float primaryYawRateCcw = 0.0f;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (slotsState.slotFeat[slotIdx].movement && slots[slotIdx].isPrimary) {
					primaryYawRateCcw = slotsState.slotFeat[slotIdx].yawRateCcw;
					break;
				}
			}

			outRootYaw = {};
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotsState.slotFeat[slotIdx].movement) continue;
				const auto& sf = slotsState.slotFeat[slotIdx];
				const auto& sc = *sf.movement;
				const bool isFadingOut = !slots[slotIdx].isPrimary;

				float slotTargetRate = 1.0f;
				float slotSmoothHalfLife = 0.080f;
				ComputeSlotTargetPlayRate(
					self, pass, db, query, slots[slotIdx], sf, curve, out,
					phaseMatchActive, sig.velDotDesired, remDesiredTurnCw,
					slotTargetRate, slotSmoothHalfLife);
				self.blendStack.UpdateSlotPlayRate(slotIdx, slotTargetRate, pass.deltaTime, slotSmoothHalfLife);
				if (slots[slotIdx].isPrimary) {
					self.playRate = slots[slotIdx].playRate;
				}

				const float w = slots[slotIdx].weight;
				const float yawScale = (slots[slotIdx].isPrimary && activeClip.isTurn)
					? out.turnMatch.yawScale
					: ((slots[slotIdx].isPrimary && activeClip.isStandTurn) ? standTurnYawScale : 1.0f);
				out.effectiveRootSpeed += sf.rootSpeed * slots[slotIdx].playRate * w;

				// Prevent fading opposite-direction clips from injecting opposing root yaw.
				float slotYawCcw = sf.yawRateCcw * yawScale * slots[slotIdx].playRate;
				if (sc.RefacingStop() || (sc.isStandTurn && !pass.combatMode)) slotYawCcw = 0.0f;
				if (!pass.combatMode && isFadingOut && std::abs(slotYawCcw) > 0.10f) {
					const bool opposesCapsule = (query.capsuleTurnDir != 0) &&
					                            ((-slotYawCcw) * static_cast<float>(query.capsuleTurnDir) < 0.0f);
					const bool opposesPrimary = (std::abs(primaryYawRateCcw) > 0.35f) &&
					                            (slotYawCcw * primaryYawRateCcw < 0.0f);
					if (opposesCapsule || opposesPrimary) {
						slotYawCcw = 0.0f;
					}
				}
				const float yawWeight = (query.matchPivotTiming && activeClip.isTurn && slotsState.useBlendProfile)
					? slots[slotIdx].rootWeight
					: w;
				out.effectiveYawRateCcw += slotYawCcw * yawWeight;
				outRootYaw.Add(sc, slotsState.useBlendProfile ? slots[slotIdx].rootWeight : w, slotYawCcw,
					slots[slotIdx].localTimeSec, remDesiredTurnCw,
					pass.feelCfg.mover.smoothCamera && !pass.combatMode);
			}
			if (slotsState.featureWeightSum > 1e-4f) {
				const float invW = 1.0f / slotsState.featureWeightSum;
				out.clipRootSpeed *= invW;
				out.effectiveRootSpeed *= invW;
				out.effectiveYawRateCcw *= invW;
				out.contactL *= invW;
				out.contactR *= invW;
				out.enableWarping *= invW;
				out.disableAdditiveLeans *= invW;
			}

			PublishRootMotionDrive(self, pass, db, activeClip, query, out, turnCfg, phaseMatchActive, outSprintPlant, switchedClip);
		}

		void UpdateOffsetRootAndOrientWarp(
			Impl&                          self,
			const PosePassInput&           pass,
			const LocomotionBank&          bank,
			const ClipLibrary&             clips,
			const Matching::ClipEntry&     activeClip,
			const SelectionSignals&        sig,
			const Matching::QueryFeatures& query,
			const SampledSlots&            slotsState,
			GroundedYawBlend&              rootYaw,
			bool                           sprintPlant,
			bool                           switchedClip,
			SampledFrame&                  out) noexcept
		{
			const auto& ctx = pass.ctx;
			// Compute root offset before blending so each slot warps from its own displacement
			// and enable_warping curve. Rotation about COM Z commutes with post-blend root offset.
			out.entering = sig.entering;
			out.combatFreeOrbit = sig.combatNoBodyTwist;
			out.switchedClip = switchedClip;
			if (sig.entering) {
				self.offsetRoot.Reset();
				self.offsetRoot.SyncCapsuleHeading(ctx.headingRad);
				self.offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
				out.offsetRootCw = 0.0f;
			} else if (pass.combatMode) {
				const bool combatSnapAlign = Movement::Directional::IsCombatSnapAlignActive();
				const bool stationaryGrounded = !combatSnapAlign && !out.hasMoveInput && (query.actualSpeedXY < 0.30f) &&
				                                !pass.airStep.ownsPose && !pass.slideStep.ownsPose && !activeClip.isStop && !activeClip.isMicroStep;
				if (stationaryGrounded) {
					out.offsetRootCw = self.offsetRoot.UpdateCombatStationary(
						ctx.headingRad,
						ctx.cameraYawRad,
						activeClip.isStandTurn ? out.effectiveYawRateCcw : 0.0f,
						activeClip.isStandTurn,
						query.camYawRateCw,
						pass.deltaTime,
						1.31f,
						sig.combatNoBodyTwist,
						sig.loweredWeapon);
				} else {
					auto moveCfg = pass.feelCfg.offsetRoot;
					moveCfg.idleHalfLifeSec = 0.075f;
					out.offsetRootCw = self.offsetRoot.Update(
						ctx.headingRad, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false,
						pass.deltaTime, moveCfg, /*isIdleOrStopping=*/true);
				}
			} else if (pass.airStep.isAirbornePose || pass.slideStep.isSlidingPose) {
				out.offsetRootCw = self.offsetRoot.Update(
					ctx.headingRad, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false,
					pass.deltaTime, pass.feelCfg.offsetRoot, /*isIdleOrStopping=*/true);
			} else {
				const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                              activeClip.isStop || activeClip.isStandTurn || activeClip.isMicroStep ||
				                              pass.airStep.isLandingPose || pass.slideStep.isExitingPose;
				rootYaw.Resolve(activeClip, sig.effectiveReversal, out.hasMoveInput, query.actualSpeedXY,
					pass.airStep.isLandingPose || pass.slideStep.isExitingPose, out.effectiveYawRateCcw,
					query.preparingWalkCut, query.steerSprint, sprintPlant);
				const bool allowWideOffset = !pass.airStep.isLandingPose && !pass.slideStep.isExitingPose && (
					sig.effectiveReversal || (activeClip.isTurn && (activeClip.isTurn180 ||
						(query.springStops && activeClip.gait == Matching::ClipGait::kWalk))) || activeClip.isStart);
				const float curveLagFrac = pass.feelCfg.CurveLag(!isIdleOrStopping && out.hasMoveInput, query.actualSpeedXY);
				auto offRootCfg = pass.feelCfg.RootRotation(activeClip, self.stopRotation.plan, sprintPlant, self.localTimeSec - self.stopRotation.startTime);
				if (pass.lowerBodyOnly) {
					offRootCfg.maxOffsetTurnRad = std::min(offRootCfg.maxOffsetTurnRad, 0.88f);
					offRootCfg.maxOffsetNormalRad = std::min(offRootCfg.maxOffsetNormalRad, 0.62f);
				}
				out.offsetRootCw = self.offsetRoot.UpdateBlended(
					ctx.headingRad,
					rootYaw.authoredRateCcw,
					rootYaw.authoredWeight,
					allowWideOffset,
					pass.deltaTime,
					offRootCfg,
					isIdleOrStopping,
					curveLagFrac,
					query.steerSprint || (self.stopRotation.plan.fromTurn && self.stopRotation.Active()) || self.stackInertializer.IsActive(),
					!out.hasMoveInput && (query.stopFacing.cameraBrake || self.stopRotation.plan.cameraBrake));
			}
			out.postVisualHeading = self.offsetRoot.VisualWorldHeading(ctx.headingRad);

			const int numJoints = clips.NumJoints();
			auto& slots = self.blendStack.MutableSlots();
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOffsetRootAndOrientWarp);
			OrientationWarper::Config slotOrientCfg{};
			if (pass.combatMode) slotOrientCfg.maxWarpRad = 0.26f;
			else if (pass.lowerBodyOnly) slotOrientCfg.maxWarpRad = 0.45f;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotsState.slotFeat[slotIdx].movement) continue;
				const auto& sc = *slotsState.slotFeat[slotIdx].movement;
				const bool sprintSlot = sc.RequiresGroundSelector() && bank.sprintCurve.Owns(slots[slotIdx].clipIndex);
				const float slotOrientWeight = (sc.RefacingStop() || (sc.isTurn && sc.isTurn180) || sc.isPivot || sc.isBoxCut || sc.isStandTurn ||
				                                (sc.isJump && pass.airStep.isAirbornePose) || sc.isSlide)
					? 0.0f
					: std::clamp(slotsState.slotFeat[slotIdx].enableWarping, 0.0f, 1.0f);
				const float slotWarpCw = OrientationWarper::StepWarpAngle(
					slots[slotIdx].orientWarpCw,
					sig.trajVx, sig.trajVy,
					out.postVisualHeading,
					sprintSlot ? 0.0f : slotsState.slotFeat[slotIdx].dispX,
					sprintSlot ? 1.0f : slotsState.slotFeat[slotIdx].dispY,
					slotOrientWeight, pass.deltaTime, slotOrientCfg, &slots[slotIdx].hipWarpCw,
					!pass.combatMode && !pass.lowerBodyOnly && !pass.airStep.ownsPose && !pass.slideStep.ownsPose &&
						slots[slotIdx].UseHipWarp(query.cameraSteering, query.steerSprint && sc.isTurn));
				const float tangent = sprintSlot ? bank.sprintCurve.HeadingCw(slots[slotIdx].clipIndex,
					slots[slotIdx].localTimeSec * sc.fps) : 0.0f;
				AlignSprintPivot(self.slotSoa[slotIdx], clips.restPose, self.spineChain, sc, slots[slotIdx].steeredTurn, slots[slotIdx].sprintPlant);
				ApplySteeringWarpToSoa(self.slotSoa[slotIdx], numJoints, self.spineChain, slotWarpCw - tangent,
					*slots[slotIdx].hipWarpCw);
				out.orientWarpCw += slotWarpCw * slots[slotIdx].weight;
			}
			if (slotsState.featureWeightSum > 1e-4f) {
				out.orientWarpCw /= slotsState.featureWeightSum;
			}
		}

		void BlendAndInertializePreWarp(
			Impl&                      self,
			const PosePassInput&       pass,
			const ClipLibrary&         clips,
			const Matching::ClipEntry& activeClip,
			const SampledSlots&        slotsState,
			bool                       entering,
			bool                       useExternalHandback,
			bool                       switchedClip,
			bool                       releasePinsOnSwitch) noexcept
		{
			const int numJoints = clips.NumJoints();
			auto unpackBlendedInto = [&](std::vector<Matching::InertialPoseJoint>& dst) noexcept {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverBlendAndUnpack);
				if (slotsState.sampledCount == 1) {
					UnpackSoaToAoS(self.slotSoa[slotsState.singleSlotIdx], numJoints, dst);
					return;
				}
				ozz::animation::BlendingJob blendJob;
				blendJob.threshold = 0.01f;
				blendJob.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(slotsState.blendLayers, slotsState.sampledCount);
				blendJob.rest_pose = clips.skeleton->joint_rest_poses();
				blendJob.output = ozz::make_span(self.blendedSoa);
				if (blendJob.Run()) {
					UnpackSoaToAoS(self.blendedSoa, numJoints, dst);
				} else {
					UnpackSoaToAoS(self.slotSoa[slotsState.singleSlotIdx], numJoints, dst);
				}
			};

			if (entering) {
				unpackBlendedInto(self.targetPose);
				float entryBlendSec = pass.combatMode ? 0.16f : 0.22f;
				if (self.mode == DriveMode::kInactive) {
					if (useExternalHandback) {
						self.inertializer.SeedDisplayed(self.handback.pose);
						float hintSec = -1.0f;
						if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
							entryBlendSec = hintSec;
						}
					} else {
						self.CaptureLivePose(pass.localBuf);
						self.inertializer.SeedDisplayed(self.livePose);
					}
				} else if (useExternalHandback) {
					float hintSec = -1.0f;
					if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
						entryBlendSec = hintSec;
					}
				}
				self.armClearance.BeginHandback(useExternalHandback && !pass.lowerBodyOnly ? entryBlendSec : 0.0f);
				self.handbackFeet.Begin(useExternalHandback && !pass.lowerBodyOnly ? entryBlendSec : 0.0f);
				self.handback.ClearAvailability();
				self.stackInertializer.Reset();
				self.leanAndLook.Reset();
				self.idleBreak.Reset();
				self.footstepCtrl.Reset();
				self.poseHistory.valid = false;
				self.mode = DriveMode::kActive;
				if (entryBlendSec <= 0.001f) {
					self.inertializer.Reset();
					self.displayedPose = self.targetPose;
				} else {
					self.inertializer.TriggerTransition(self.targetPose, entryBlendSec);
					self.inertializer.Update(self.targetPose, pass.deltaTime, self.displayedPose, /*recordHistory=*/false);
				}
			} else {
				if (switchedClip) {
					if (releasePinsOnSwitch || activeClip.isTurn || activeClip.isStart ||
					    activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
					    activeClip.isStop || activeClip.isMicroStep ||
					    activeClip.gait == Matching::ClipGait::kIdle) {
						self.footLock.SoftReleasePins();
					} else {
						self.footLock.ClearAwaitingLift();
					}
				}
				if (self.inertializer.IsActive()) {
					unpackBlendedInto(self.targetPose);
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerUpdate);
						self.inertializer.Update(self.targetPose, pass.deltaTime, self.displayedPose, /*recordHistory=*/false);
					}
					self.stackInertializer.Reset();
				} else if (self.stackInertializer.IsActive()) {
					unpackBlendedInto(self.targetPose);
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerUpdate);
						self.stackInertializer.Update(self.targetPose, pass.deltaTime, self.displayedPose, /*recordHistory=*/false);
					}
				} else {
					unpackBlendedInto(self.displayedPose);
				}
			}

			// Record pre-warp pose so BlendStack eviction dead-blends never double-warp.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerRecord);
				const auto& preWarpRecordIdx = IsLowerBodyOnlyBankMode(self.activeBankMode)
					? self.binding.lowerAndWaistOzzIndices
					: self.binding.drivenOzzIndices;
				self.stackInertializer.RecordFinalDisplayedPose(
					self.displayedPose, pass.deltaTime, preWarpRecordIdx.data(), preWarpRecordIdx.size());
			}
			if (self.leftLegChain.Valid() && self.rightLegChain.Valid()) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverPoseHistoryFk);
				self.poseHistory.Update(self.displayedPose, self.leftLegChain, self.rightLegChain, pass.deltaTime);
			}
		}
	}

	const Matching::ClipEntry* LocomotionDriver::Impl::SelectAndSampleClips(
		const PosePassInput&     pass,
		Matching::QueryFeatures& query,
		SampledFrame&            out) noexcept
	{
		auto& bank = ActiveBank();
		const auto& db = bank.Motion().Database();
		const auto& clips = bank.Motion().Clips();

		const bool useExternalHandback =
			(mode == DriveMode::kInactive) &&
			handback.hasPose &&
			(handback.timestampSec >= 0.0) &&
			((pass.ctx.nowSec - handback.timestampSec) <= 0.15) &&
			(handback.pose.size() == static_cast<std::size_t>(clips.NumJoints()));

		PopulateFootPoseFeatures(*this, pass, db, useExternalHandback, query);

		std::int32_t curLocalFrame = 0;
		bool nearClipEnd = false;
		if (!AdvanceBlendStack(*this, db, query, pass.deltaTime, curLocalFrame, nearClipEnd)) {
			return nullptr;
		}

		bool futurePredicted = false;
		const SelectionSignals sig = EvaluateSelectionSignals(*this, pass, db, curLocalFrame, query, futurePredicted);

		// Always tick ground selectors so airborne/slide phases decay selector state cleanly.
		const bool grounded = bank.hasGroundSelectors && !sig.entering && !pass.airStep.ownsPose && !pass.airStep.justFinishedLanding &&
			!pass.slideStep.ownsPose && !pass.slideStep.justFinishedSlideExit &&
			!wall.Blocked() && !sig.stanceChanged && !query.slopeState && !sig.effectiveReversal &&
			!sig.curCommittedTurn180 && !sig.curIsStanceTrans && !sig.curIsStandTurn && sig.hasMoveIntent;
		float right = 0.0f, forward = 0.0f, moveX = 0.0f, moveY = 0.0f;
		if (grounded) {
			Math::WorldDeltaToActorLocal(sig.trajVx, sig.trajVy, pass.preVisualHeading, right, forward);
			if (!sig.trackedSprint) {
				Math::WorldDeltaToActorLocal(pass.ctx.input.moveX, pass.ctx.input.moveY,
					pass.preVisualHeading - pass.ctx.cameraYawRad, moveX, moveY);
			}
		}
		const auto curve = bank.sprintCurve.Select(db, query, {
			right, forward, pass.ctx.input.moveX, pass.ctx.input.moveY, query.headingYawRateCw,
			pass.deltaTime, grounded && !pass.combatMode }, currentClip, curLocalFrame);
		const auto transfer = bank.footChange.Update(db, query, {
			grounded && !sig.trackedSprint, pass.deltaTime, right, forward, moveX, moveY, currentClip, localTimeSec });
		const int preferred = transfer ? transfer->clipIndex : curve.clip;
		const bool leavingDirected = sig.curClipPtr && sig.curClipPtr->RequiresGroundSelector() && preferred < 0;

		bool switchedClip = false;
		bool releasePinsOnSwitch = false;
		if (pass.airStep.ownsPose) {
			if (!ApplyAirborneClip(*this, pass, db, sig.entering, switchedClip)) return nullptr;
		} else if (pass.slideStep.ownsPose) {
			if (!ApplySlideClip(*this, pass, db, query, sig.entering, switchedClip)) return nullptr;
		} else {
			if (!SelectGroundedClip(
				*this, pass, bank, db, sig, curLocalFrame, nearClipEnd,
				curve, transfer, preferred, leavingDirected, query,
				futurePredicted, switchedClip, releasePinsOnSwitch)) {
				return nullptr;
			}
		}

		const auto* selectedClip = db.FindPlayableClip(currentClip);
		const auto* selectedSlot = blendStack.PrimarySlot();
		if (!selectedClip || !selectedSlot || selectedSlot->clipIndex != currentClip) {
			return nullptr;
		}

		SampledSlots slotsState{};
		if (!SampleActiveSlots(*this, pass, db, clips, slotsState, out)) {
			return nullptr;
		}

		GroundedYawBlend rootYaw{};
		bool sprintPlant = false;
		UpdatePlayRatesAndRootMotion(
			*this, pass, db, *selectedClip, sig, curve, query, slotsState,
			switchedClip, out, rootYaw, sprintPlant);

		UpdateOffsetRootAndOrientWarp(
			*this, pass, bank, clips, *selectedClip, sig, query, slotsState,
			rootYaw, sprintPlant, switchedClip, out);

		BlendAndInertializePreWarp(
			*this, pass, clips, *selectedClip, slotsState,
			sig.entering, useExternalHandback, switchedClip, releasePinsOnSwitch);

		return selectedClip;
	}
}
