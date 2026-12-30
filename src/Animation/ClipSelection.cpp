#include "Animation/ClipSelection.h"

#include "Animation/LowerBodyMask.h"
#include "Animation/StopFootLock.h"
#include "Math/LocomotionMath.h"
#include "Matching/MotionMatcher.h"
#include "Telemetry/RuntimeProfiler.h"

#include "ozz/animation/runtime/blending_job.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		struct SelectionSignals
		{
			const Matching::ClipEntry* curClipPtr = nullptr;
			float desiredWorldYaw = 0.0f;
			float trajVx = 0.0f;
			float trajVy = 0.0f;
			float velDotDesired = 1.0f;
			bool  hasMoveIntent = false;
			bool  steered = false;  // New input or a held 90 degree cut: look for a better clip now.
			bool  trackedSprint = false;
			bool  curIsIdleLoop = false;
			bool  curIsIdleBreak = false;
			bool  curIsStanceTrans = false;
			bool  curIsStandTurn = false;
			bool  curCommittedTurn180 = false;
			bool  effectiveReversal = false;
			bool  entering = false;
			bool  stanceChanged = false;
			bool  combatNoBodyTwist = false;
			SwitchReason reason = SwitchReason::kNone;  // Why this frame must switch, if it must.
		};

		void Raise(SwitchReason& reason, bool applies, SwitchReason candidate) noexcept
		{
			if (applies) reason = std::max(reason, candidate);
		}

		struct SlotFeatures
		{
			const Matching::ClipEntry* movement = nullptr;
			float rootSpeed = 0.0f;
			float yawRateCcw = 0.0f;
			float dispX = 0.0f;
			float dispY = 0.0f;
			float turnVelX = 0.0f;  // Authored travel of a turning clip at its playback rate (root frame, m/s).
			float turnVelY = 0.0f;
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

		[[nodiscard]] bool SampleClipIntoSoa(
			ClipSelectionState&                   self,
			const ClipLibrary&                    clips,
			std::size_t                           slotIdx,
			std::int32_t                          clipIdx,
			float                                 timeSec,
			bool                                  interrupted,
			std::vector<ozz::math::SoaTransform>& outSoa) noexcept
		{
			if (slotIdx >= BlendStack::kMaxSlots ||
			    clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= clips.animations.size()) {
				return false;
			}
			const auto* anim = clips.animations[static_cast<std::size_t>(clipIdx)].get();
			if (!anim) return false;
			const float dur = anim->duration();

			ozz::animation::SamplingJob job;
			job.animation = anim;
			job.context = &self.samplingCtxs[slotIdx];
			job.ratio = dur > 1e-5f ? std::clamp(timeSec / dur, 0.0f, 1.0f) : 0.0f;
			job.output = ozz::make_span(outSoa);
			return self.sampleCache.Sample(job, interrupted);
		}

		[[nodiscard]] bool AdvanceBlendStack(
			ClipSelectionState&             self,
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
				const auto* primaryClip = primary->clipIndex == self.currentClip ? outgoing : db.FindPlayableClip(primary->clipIndex);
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
			ClipSelectionState&             self,
			const ClipSelectionInput&       pass,
			const Matching::MotionDatabase& db,
			std::int32_t                    curLocalFrame,
			bool                            nearClipEnd,
			Matching::QueryFeatures&        query,
			bool&                           ioFuturePredicted) noexcept
		{
			const auto& feelCfg = pass.feelCfg;
			const bool combatMode = pass.combatMode;
			const float deltaTime = pass.deltaTime;

			SelectionSignals sig{};
			const bool inputChanged = (pass.lastInputChangeNs != self.lastInputChangeNs);
			self.lastInputChangeNs = pass.lastInputChangeNs;
			sig.hasMoveIntent = query.isMoving;
			// Entry selection and rate calculation share the same pre-warp velocity and heading.
			sig.desiredWorldYaw = sig.hasMoveIntent
				? Math::Wrap2Pi(pass.cameraYawRad + std::atan2(pass.moveX, pass.moveY))
				: pass.preVisualHeading;
			sig.trajVx = self.trajectory.SmoothedVelX();
			sig.trajVy = self.trajectory.SmoothedVelY();
			const float trajSpd = Math::FastHypot(sig.trajVx, sig.trajVy);
			sig.velDotDesired = (trajSpd > 0.25f && sig.hasMoveIntent)
				? std::clamp((sig.trajVx * std::sin(sig.desiredWorldYaw) + sig.trajVy * std::cos(sig.desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
				: 1.0f;
			const bool moveStarted = sig.hasMoveIntent && !self.prevIsMoving;
			self.prevIsMoving = sig.hasMoveIntent;

			sig.curClipPtr = db.FindPlayableClip(self.currentClip);
			const bool curIsTurn180 = sig.curClipPtr && sig.curClipPtr->isTurn && sig.curClipPtr->isTurn180;

			const bool curFromStandOrStart = !sig.curClipPtr ||
			                                 (sig.curClipPtr->gait == Matching::ClipGait::kIdle) ||
			                                 sig.curClipPtr->isStart;
			const double stopDebounceSec = (combatMode || (!pass.isSneaking && curFromStandOrStart && db.hasMicroStepClips))
				? std::min(0.035, static_cast<double>(feelCfg.stopDebounceSec))
				: static_cast<double>(feelCfg.stopDebounceSec);
			bool stopReady = false;
			const bool stoppingInput = (!sig.hasMoveIntent && pass.moveMag <= 0.08f) || (!combatMode && query.desiredSpeedXY < 0.15f);
			if (stoppingInput) {
				if (self.zeroInputSinceSec < 0.0) {
					self.zeroInputSinceSec = pass.nowSec;
					if (query.actualSpeedXY > 0.25f || curIsTurn180 || query.stopFacing.style != Matching::StopStyle::kForward) {
						self.stopDebouncePending = true;
					}
				}
				if (self.stopDebouncePending && Matching::MotionMatcher::StopReady(query, sig.curClipPtr,
				    pass.nowSec - self.zeroInputSinceSec, stopDebounceSec, deltaTime)) {
					stopReady = true;
					self.stopDebouncePending = false;
				}
			} else if (sig.hasMoveIntent) {
				self.zeroInputSinceSec = -1.0;
				self.stopDebouncePending = false;
			}

			// Use ADS/nativeSpeed-aware query flags in Combat mode so holding RMB never trips gaitChanged.
			sig.trackedSprint = combatMode ? query.sprintHeld : pass.effectiveSprint;
			const bool trackedWalk = combatMode ? query.walkMode : pass.walkMode;
			bool gaitChanged = false;
			if (sig.hasMoveIntent) {
				gaitChanged = (sig.trackedSprint != self.prevEffectiveSprint) || (trackedWalk != self.prevWalkMode);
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
			const bool curIsIdleOrStand = sig.curClipPtr &&
				(sig.curClipPtr->gait == Matching::ClipGait::kIdle ||
				 sig.curClipPtr->gait == Matching::ClipGait::kStandTurn ||
				 sig.curClipPtr->isMicroStep ||
				 sig.curIsStanceTrans);
			const bool resumeStop = moveStarted && sig.curClipPtr && !combatMode &&
				sig.curClipPtr->isStop && sig.curClipPtr->stopStyle == Matching::StopStyle::kForward;

			bool turn180Cancelled = false;
			if (curIsTurn180 && sig.hasMoveIntent) {
				using Matching::MotionMatcher;
				const auto& turn = *sig.curClipPtr;
				const auto frame = static_cast<std::uint32_t>(std::max(0, curLocalFrame));
				std::uint32_t start = 0, end = 0;
				MotionMatcher::Turn180LockWindow(turn, start, end);
				// Only post-apex cancellation outside a reversal reads future samples.
				// Searches predict on demand below. Keep the forward forecast for combat turns.
				if (combatMode || (!query.inReversal && frame >= MotionMatcher::Turn180PostApexStart(turn))) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryPredict);
					self.trajectory.PredictFuture(query);
					ioFuturePredicted = true;
				}
				turn180Cancelled = MotionMatcher::IsTurn180Cancelled(turn, query, frame);
				sig.curCommittedTurn180 = frame <= end && !turn180Cancelled;
			}

			const bool inputMoveChanged = inputChanged && sig.hasMoveIntent;
			sig.effectiveReversal = !combatMode && (pass.inReversalPivot || query.inReversal);
			const bool reversalTriggered = sig.effectiveReversal && !self.prevEffectiveReversal;
			self.prevEffectiveReversal = sig.effectiveReversal;
			const bool strafeRevTriggered = combatMode && query.strafeReversal && !self.prevStrafeReversal;
			self.prevStrafeReversal = combatMode && query.strafeReversal;
			const bool strafeCut90Triggered = combatMode && query.strafeCut90 && !self.prevStrafeCut90;
			self.prevStrafeCut90 = combatMode && query.strafeCut90;
			const bool cut90Triggered = !combatMode && query.sustainedCut90 && !self.prevSustainedCut90;
			self.prevSustainedCut90 = !combatMode && query.sustainedCut90;
			sig.steered = inputMoveChanged || cut90Triggered;

			sig.entering = (self.mode != DriveMode::kActive);
			sig.stanceChanged = !sig.entering && (pass.isSneaking != self.prevIsSneaking);
			self.prevIsSneaking = pass.isSneaking;

			sig.curIsStandTurn = sig.curClipPtr && sig.curClipPtr->isStandTurn;
			const bool stationaryGroundedForGate =
				!sig.hasMoveIntent && (query.actualSpeedXY < 0.30f) && !pass.airStep.ownsPose &&
				!(sig.curClipPtr && (sig.curClipPtr->isStop || sig.curClipPtr->isMicroStep));
			if (sig.entering) {
				self.combatTurnGate.SyncHeading(pass.headingRad);
			}
			sig.combatNoBodyTwist = combatMode && self.combatTurnGate.UpdateSuppressTwist(
				pass.headingRad,
				deltaTime,
				pass.cameraFreeOrbiting,
				pass.loweredWeapon,
				stationaryGroundedForGate,
				sig.curIsStandTurn);

			const bool committedStrafePivot = combatMode && sig.curClipPtr &&
				(sig.curClipPtr->isPivot || sig.curClipPtr->isBoxCut) && sig.hasMoveIntent &&
				curLocalFrame < static_cast<std::int32_t>(Matching::MotionMatcher::StrafePivotExitFrame(*sig.curClipPtr));
			const bool curIsStart = sig.curClipPtr && sig.curClipPtr->isStart;
			const bool steerNow = curIsIdleOrStand || (sig.effectiveReversal && !sig.curCommittedTurn180);
			const std::int32_t stanceExitFrame = sig.curIsStanceTrans && sig.curClipPtr->isCrouch ? 32 : 34;
			const bool stanceInterrupted = sig.curIsStanceTrans &&
				(sig.hasMoveIntent || query.actualSpeedXY >= 0.30f || sig.stanceChanged);
			const bool breakInterrupted = sig.curIsIdleBreak &&
				(sig.hasMoveIntent || query.actualSpeedXY >= 0.25f || sig.stanceChanged);

			using enum SwitchReason;
			Raise(sig.reason, inputMoveChanged && steerNow, kSteered);
			Raise(sig.reason, gaitChanged && !sig.curCommittedTurn180, kGaitChanged);
			Raise(sig.reason, nearClipEnd, kClipEnded);
			Raise(sig.reason, pass.airStep.justFinishedLanding, kLanded);
			Raise(sig.reason, !combatMode && pass.wallPlanted && !sig.hasMoveIntent && curIsStart, kStoppedAtWall);
			Raise(sig.reason, moveStarted && curIsIdleOrStand, kMoveStarted);
			Raise(sig.reason, resumeStop, kStopResumed);
			Raise(sig.reason, stopReady, kStopped);
			Raise(sig.reason, reversalTriggered && !sig.curCommittedTurn180, kReversed);
			Raise(sig.reason, strafeRevTriggered && !committedStrafePivot, kReversed);
			Raise(sig.reason, strafeCut90Triggered && !committedStrafePivot, kStrafeCut);
			Raise(sig.reason, sig.curIsStanceTrans && curLocalFrame >= stanceExitFrame, kStanceSettled);
			Raise(sig.reason, stanceInterrupted || breakInterrupted, kIdleInterrupted);
			Raise(sig.reason, sig.stanceChanged, kStanceChanged);
			Raise(sig.reason, turn180Cancelled, kTurnCancelled);
			Raise(sig.reason, sig.entering, kEntry);
			return sig;
		}

		struct ClipSwitch
		{
			std::int32_t clipIndex = -1;
			float        startSec = 0.0f;
			float        playRate = 1.0f;
			float        blendSec = 0.20f;
			float        orientWarpCw = 0.0f;
			BlendCurve   curve = BlendCurve::kQuintic;
			float        elapsedSec = 0.0f;
			float        upperBlendScale = 1.0f;

			// Drop the outgoing clips and carry on from the displayed pose instead of crossfading.
			// Uses only the blend time and orientation above.
			std::optional<Matching::Inertializer::DeadBlendConfig> deadBlend;
		};

		// Every clip change goes through here, so the current clip, its clock and the blend
		// stack always agree.
		BlendStackSlot& SwitchClip(
			ClipSelectionState&        self,
			double                     nowSec,
			const Matching::ClipEntry& clip,
			const ClipSwitch&          next,
			SwitchReason               reason,
			SwitchReason&              outSwitched) noexcept
		{
			auto& incoming = next.deadBlend
				? self.blendStack.ReplaceWithSingleClip(
					next.clipIndex, next.startSec, clip.isLoop, clip.DurationSec(), next.playRate, next.orientWarpCw)
				: self.blendStack.PushClip(
					next.clipIndex, next.startSec, clip.isLoop, clip.DurationSec(), next.playRate, next.blendSec,
					next.orientWarpCw, next.curve, next.elapsedSec, next.upperBlendScale);
			if (next.deadBlend) {
				self.stackInertializer.TriggerTransition(self.displayedPose, next.blendSec, *next.deadBlend);
			} else if (self.mode == DriveMode::kActive && !self.inertializer.IsActive() &&
			           self.blendStack.LastEvictedWeight() >= 0.03f) {
				// A full stack drops its faintest clip. Hide the pop if that clip was still visible.
				self.stackInertializer.TriggerTransition(self.displayedPose, 0.09f);
			}
			self.currentClip = incoming.clipIndex;
			self.localTimeSec = incoming.localTimeSec;
			self.playRate = incoming.playRate;
			self.lastSwitchSec = nowSec;
			outSwitched = reason;
			return incoming;
		}

		[[nodiscard]] bool ApplyAirborneClip(
			ClipSelectionState&             self,
			const ClipSelectionInput&       pass,
			const Matching::MotionDatabase& db,
			bool                            entering,
			SwitchReason&                   outSwitched) noexcept
		{
			const auto& step = pass.airStep;
			if (!step.switchedClip) return true;
			const auto* clip = db.FindPlayableClip(step.clipIndex);
			if (!clip) return false;
			// Landing eases in so touchdown stacks smoothly with PelvisDynamics's first-frame impulse.
			const bool crisp = step.phase == AirbornePhase::kJumpStart || step.phase == AirbornePhase::kStepOff ||
				step.phase == AirbornePhase::kPreLand;
			const float blendSec = entering
				? 0.05f
				: std::clamp(step.blendDurationSec * (0.90f + 0.10f * pass.feelCfg.blendScale), 0.08f, 0.42f);
			SwitchClip(self, pass.nowSec, *clip, {
				.clipIndex = step.clipIndex,
				.startSec = step.entryTimeSec,
				.playRate = step.playRate,
				.blendSec = blendSec,
				.curve = crisp ? BlendCurve::kNatural : BlendCurve::kQuintic,
				.elapsedSec = crisp ? pass.deltaTime : 0.0f,
			}, SwitchReason::kAirborne, outSwitched);
			self.footLock.SoftReleasePins();
			// The idle timer only ticks on the ground, so it would resume where it left off.
			self.idleBreak.Reset();
			return true;
		}

		[[nodiscard]] float ComputeGroundedBlendDuration(
			const ClipSelectionInput&      pass,
			const SelectionSignals&        sig,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     nextClip,
			bool                           wasIdleBreak,
			bool                           wasStanceTrans,
			SwitchReason                   reason,
			bool                           directEntry,
			bool                           hasTransfer,
			bool                           leavingDirected,
			bool                           leavingTurn) noexcept
		{
			const bool combatMode = pass.combatMode;
			float blendDur = combatMode ? 0.20f : 0.27f;
			if (sig.entering) {
				blendDur = 0.05f;
			} else if (pass.airStep.justFinishedLanding) {
				blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.28f : 0.24f;
			} else if (query.loopsOnly && !nextClip.isStandTurn) {
				blendDur = 0.30f;  // No start or stop clip bridges the change of pose.
			} else if (wasIdleBreak && pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = 0.45f;
			} else if (wasStanceTrans && pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = 0.32f;
			} else if (sig.curClipPtr && (sig.curClipPtr->isStop || sig.curClipPtr->isMicroStep) &&
			           pass.moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
				blendDur = Matching::MotionMatcher::StopToIdleBlendSec(*sig.curClipPtr, query);
			} else if (sig.stanceChanged) {
				blendDur = 0.42f;  // On the move no clip leads into or out of the crouch, so the hips need the time.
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
			} else if (ForcesSwitch(reason) && !(leavingTurn && reason == SwitchReason::kGaitChanged)) {
				// Leaving a turn keeps the usual time. The hips can still have 60 degrees to go.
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

		// Start a loop where its standing foot meets the one the ground lock is holding, within a few
		// frames of the match. The search weighs both feet alike, but only the standing one can skate.
		[[nodiscard]] float StandingFootEntrySec(
			const ClipSelectionState&       self,
			const ClipSelectionInput&       pass,
			const Matching::MotionDatabase& db,
			const Matching::ClipEntry&      clip,
			std::uint32_t                   matchFrame) noexcept
		{
			const float matchSec = static_cast<float>(matchFrame) / std::max(clip.fps, 1.0f);
			if (!clip.isLoop || clip.frameCount < 2u) return matchSec;

			// With both feet down the leading one stands longest.
			int side = -1;
			float footX = 0.0f, footY = 0.0f;
			for (int i = 0; i < 2; ++i) {
				float worldX = 0.0f, worldY = 0.0f, x = 0.0f, y = 0.0f;
				if (!self.footLock.TryGetLockedFootWorldXY(static_cast<std::size_t>(i), worldX, worldY)) continue;
				Math::WorldDeltaToActorLocal(worldX - pass.capsulePos.x, worldY - pass.capsulePos.y, pass.preVisualHeading, x, y);
				if (side >= 0 && y <= footY) continue;
				side = i;
				footX = x;
				footY = y;
			}
			if (side < 0) return matchSec;

			constexpr int kReachFrames = 4;
			const int span = static_cast<int>(clip.frameCount) - 1;
			float bestSec = matchSec, bestDist2 = std::numeric_limits<float>::max();
			for (int step = -kReachFrames; step < kReachFrames; ++step) {
				const int first = (static_cast<int>(matchFrame) + step + span) % span;
				const auto& from = db.frames[clip.startFrameIndex + first];
				const auto& to = db.frames[clip.startFrameIndex + first + 1];
				if ((side == 0 ? std::min(from.contactL, to.contactL) : std::min(from.contactR, to.contactR)) < 0.5f) continue;
				const float* a = side == 0 ? from.lFootLocal : from.rFootLocal;
				const float* b = side == 0 ? to.lFootLocal : to.rFootLocal;
				const float dx = b[0] - a[0], dy = b[1] - a[1];
				const float t = std::clamp(((footX - a[0]) * dx + (footY - a[1]) * dy) / std::max(dx * dx + dy * dy, 1e-6f), 0.0f, 1.0f);
				const float ex = a[0] + dx * t - footX, ey = a[1] + dy * t - footY;
				if (const float dist2 = ex * ex + ey * ey; dist2 < bestDist2) {
					bestDist2 = dist2;
					bestSec = (static_cast<float>(first) + t) / clip.fps;
				}
			}
			return bestSec;
		}

		[[nodiscard]] bool CommitGroundedMatch(
			ClipSelectionState&                self,
			const ClipSelectionInput&          pass,
			const Matching::MotionDatabase&    db,
			const SelectionSignals&            sig,
			const Matching::QueryFeatures&     query,
			const Matching::MatchResult&       match,
			const Matching::SprintCurve::Pick& curve,
			bool                               hasTransfer,
			bool                               directEntry,
			bool                               leavingDirected,
			SwitchReason                       reason,
			SwitchReason&                      outSwitched) noexcept
		{
			const bool wasIdleBreak = !sig.entering && sig.curIsIdleBreak;
			const bool wasStanceTrans = !sig.entering && sig.curIsStanceTrans;
			const auto* selected = match.Resolve(db);
			if (!selected) return false;
			const auto& nextClip = *selected;
			const float startSec = (pass.airStep.justFinishedLanding && !pass.combatMode)
				? StandingFootEntrySec(self, pass, db, nextClip, match.localFrame)
				: static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
			if (nextClip.isStandTurn) {
				self.standTurnStartHeading = pass.headingRad;
				self.standTurnStartVisualHeading = pass.preVisualHeading;
			}

			const float blendDur = ComputeGroundedBlendDuration(
				pass, sig, query, nextClip, wasIdleBreak, wasStanceTrans,
				reason, directEntry, hasTransfer, leavingDirected,
				!pass.combatMode && self.blendStack.TurnWeight(db) > 0.5f);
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
						? Matching::MotionMatcher::StopPlayRate(db, nextClip, startSec, pass.deltaTime, query, pass.combatMode)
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

			const bool fullBodyTravel = !pass.combatMode && !pass.lowerBodyOnly;
			const bool naturalPlant =
				nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn || nextClip.isMicroStep;
			const float upperProfileScale = (!fullBodyTravel || matchedTurn)
				? 1.0f
				: ((nextClip.isTurn && nextClip.isTurn180) ? 1.22f : 1.38f);
			const int poseIndex = fullBodyTravel ? SprintPivotPose(db, match.clipIndex, query) : match.clipIndex;

			ClipSwitch next{
				.clipIndex = match.clipIndex,
				.startSec = startSec,
				.playRate = initRate,
				.blendSec = blendDur,
				.orientWarpCw = initOrientWarpCw,
				.curve = matchedTurn ? BlendCurve::kQuadraticInOut : (naturalPlant ? BlendCurve::kNatural : BlendCurve::kQuintic),
				.elapsedSec = sig.entering ? 0.0f :
					Matching::MotionMatcher::InitialBlendElapsed(nextClip, query, pass.deltaTime, blendDur),
				.upperBlendScale = upperProfileScale,
			};
			if (!sig.entering && sig.curClipPtr) {
				const auto interrupted = self.blendStack.PrepareInterruption(
					db, next.clipIndex, reason == SwitchReason::kTurnCancelled || reason == SwitchReason::kStandTurnReversed,
					pass.feelCfg.blendScale);
				const bool canDeadBlend = !self.inertializer.IsActive() && self.stackInertializer.HasHistory();
				if (canDeadBlend && fullBodyTravel && CarriesStopMomentum(*sig.curClipPtr, nextClip, query)) {
					next.deadBlend = kStopMomentumBlend;
				} else if (canDeadBlend && interrupted.useDeadBlend) {
					next.deadBlend = {
						.extrapHalfLifeSec = interrupted.extrapHalfLifeSec,
						.interruptionJoints = {
							self.leftLegChain.hips, self.leftLegChain.thigh, self.leftLegChain.calf, self.leftLegChain.foot,
							self.rightLegChain.thigh, self.rightLegChain.calf, self.rightLegChain.foot },
					};
					// The short cancel time suits a return to the same stride. A stop or another gait is
					// a new pose, and reaching it that fast jolts the hips, so it keeps its own blend time.
					const bool newPose = !pass.combatMode && (nextClip.isStop || reason == SwitchReason::kGaitChanged);
					const bool keepBlendTime = matchedTurn || poseIndex != next.clipIndex || newPose;
					next.blendSec = keepBlendTime ? std::max(interrupted.durationSec, blendDur) : interrupted.durationSec;
				} else if (interrupted.useDeadBlend) {
					self.blendStack.FreezeDemotedBlendIn();
				}
			}

			auto& incoming = SwitchClip(self, pass.nowSec, nextClip, next, reason, outSwitched);
			incoming.poseIndex = poseIndex;
			incoming.sprintPlant = matchedTurn && query.SprintPlant(nextClip);
			if (fullBodyTravel) BrakeOutgoingSprint(self.blendStack, db, nextClip, query);
			return true;
		}

		// Updates the standing turn towards the camera in combat and says whether it must start,
		// end or change direction.
		[[nodiscard]] SwitchReason UpdateStandTurn(
			ClipSelectionState&       self,
			const ClipSelectionInput& pass,
			const SelectionSignals&   sig,
			std::int32_t              curLocalFrame,
			Matching::QueryFeatures&  query) noexcept
		{
			const bool standing = !sig.hasMoveIntent && query.actualSpeedXY < 0.30f;
			if (!pass.combatMode || sig.entering || !standing ||
			    std::abs(Math::WrapPi(pass.headingRad - self.standTurnStallHeading)) >= 0.12f ||
			    std::abs(Math::WrapPi(pass.cameraYawRad - self.standTurnStallCamYaw)) >= 0.20f) {
				self.standTurnStalled = false;
			}

			const std::int32_t settleFrame = (sig.curIsStandTurn && sig.curClipPtr->standTurnSettleFrame > 0u)
				? static_cast<std::int32_t>(sig.curClipPtr->standTurnSettleFrame)
				: 24;
			const bool settled = pass.combatMode && sig.curIsStandTurn && curLocalFrame >= settleFrame;
			if (settled && standing) {
				// Return to idle if the capsule twist limit prevented progress on a stationary turn.
				const float turnCapDelta = std::abs(Math::WrapPi(pass.headingRad - self.standTurnStartHeading));
				const float turnVisDelta = std::abs(Math::WrapPi(pass.preVisualHeading - self.standTurnStartVisualHeading));
				if (turnCapDelta < 0.12f && turnVisDelta < 0.15f) {
					self.standTurnStalled = true;
					self.standTurnStallHeading = pass.headingRad;
					self.standTurnStallCamYaw = pass.cameraYawRad;
				}
			}
			if (self.standTurnStalled || (sig.combatNoBodyTwist && standing)) {
				query.turnInPlaceDeltaCw = 0.0f;
			}
			if (!pass.combatMode) return SwitchReason::kNone;

			const bool mayTurn = !sig.hasMoveIntent && !self.standTurnStalled && !sig.combatNoBodyTwist;
			if (sig.curIsStandTurn) {
				const int wantedDir = query.camErrCw > 0.0f ? 1 : -1;
				if (mayTurn && std::abs(query.camErrCw) >= 0.66f && sig.curClipPtr->turnDir != 0 &&
				    wantedDir != sig.curClipPtr->turnDir) {
					return SwitchReason::kStandTurnReversed;
				}
				return settled || (sig.combatNoBodyTwist && !sig.hasMoveIntent) ? SwitchReason::kStandTurnEnded : SwitchReason::kNone;
			}
			if (!mayTurn || !standing || std::abs(query.turnInPlaceDeltaCw) < 0.45f) return SwitchReason::kNone;
			// Let a stop or a small step finish first.
			const auto frame = static_cast<std::uint32_t>(std::max(0, curLocalFrame));
			const bool stopping = sig.curClipPtr &&
				((sig.curClipPtr->isStop && frame < Matching::MotionMatcher::StrafeStopSettleFrame(*sig.curClipPtr)) ||
				 (sig.curClipPtr->isMicroStep &&
				  Matching::MotionMatcher::IsMicroStepStillCommitted(*sig.curClipPtr, query, frame, /*strafeMode=*/true)));
			return stopping ? SwitchReason::kNone : SwitchReason::kStandTurn;
		}

		// Leaving a curved loop freezes its blend, which jolts the hips if it is still coming in.
		// Let it finish before going to another loop of the same gait.
		[[nodiscard]] bool CurveStillBlendingIn(
			const ClipSelectionState&       self,
			const Matching::MotionDatabase& db,
			const SelectionSignals&         sig,
			const Matching::MatchResult&    match) noexcept
		{
			const auto* next = match.Resolve(db);
			const auto* slot = self.blendStack.PrimarySlot();
			return next && slot && sig.curClipPtr && sig.curClipPtr->isArcLoop &&
				next->isLoop && next->gait == sig.curClipPtr->gait &&
				slot->fadeElapsed < slot->fadeDuration;
		}

		[[nodiscard]] bool SelectGroundedClip(
			ClipSelectionState&                              self,
			const ClipSelectionInput&                        pass,
			const LocomotionBank&                            bank,
			const Matching::MotionDatabase&                  db,
			const SelectionSignals&                          sig,
			std::int32_t                                     curLocalFrame,
			const Matching::SprintCurve::Pick&               curve,
			const std::optional<Matching::FootChangeSample>& transfer,
			int                                              preferred,
			bool                                             leavingDirected,
			Matching::QueryFeatures&                         query,
			bool&                                            ioFuturePredicted,
			SwitchReason&                                    outSwitched) noexcept
		{
			const bool combatMode = pass.combatMode;
			if (sig.stanceChanged && !query.loopsOnly && !sig.hasMoveIntent && query.actualSpeedXY < 0.35f) {
				const std::int32_t transIdx = pass.isSneaking ? bank.standToCrouchClip : bank.crouchToStandClip;
				if (const auto* clip = db.FindPlayableClip(transIdx)) {
					SwitchClip(self, pass.nowSec, *clip, { .clipIndex = transIdx, .blendSec = 0.14f },
						SwitchReason::kStanceChanged, outSwitched);
				}
			}

			SwitchReason reason = std::max(sig.reason, UpdateStandTurn(self, pass, sig, curLocalFrame, query));
			Raise(reason, leavingDirected, SwitchReason::kLeftGroundSelector);
			const bool forced = ForcesSwitch(reason);

			const bool cooldownClear = (self.lastSwitchSec < 0.0) || ((pass.nowSec - self.lastSwitchSec) >= (combatMode ? 0.08 : 0.10));
			const bool holdSpecialClip = sig.curIsIdleBreak || sig.curIsStanceTrans;
			const bool switched = outSwitched != SwitchReason::kNone;
			const bool searchDue = !switched && preferred < 0 && (
				forced || sig.steered ||
				(!holdSpecialClip && !self.stopDebouncePending && cooldownClear &&
				 (self.lastSearchSec < 0.0 || (pass.nowSec - self.lastSearchSec) >= 0.035)));

			const bool directEntry = !switched && preferred >= 0 && preferred != self.currentClip;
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
				self.lastSearchSec = pass.nowSec;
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
							forced)
						: Matching::MotionMatcher::Search(
							db, query,
							sig.entering ? -1 : self.currentClip,
							sig.entering ? 0 : curLocalFrame,
							forced);
				}

				if (sig.entering || (match.switched && (forced || directEntry || !CurveStillBlendingIn(self, db, sig, match)))) {
					if (!forced) reason = directEntry ? SwitchReason::kGroundSelector : SwitchReason::kBetterMatch;
					if (!CommitGroundedMatch(
						self, pass, db, sig, query, match, curve,
						transfer.has_value(), directEntry, leavingDirected,
						reason, outSwitched)) {
						return false;
					}
				}
			}

			if (!combatMode && !pass.lowerBodyOnly && !pass.armsHeld && !sig.entering && outSwitched == SwitchReason::kNone) {
				std::int32_t breakClip = -1;
				const bool curCrouchIdle = sig.curClipPtr && sig.curClipPtr->isCrouch;
				if (self.idleBreak.Tick(sig.curIsIdleLoop, sig.hasMoveIntent || pass.wallBlocked, query.actualSpeedXY, pass.deltaTime, breakClip, {}, curCrouchIdle)) {
					const auto* nextClip = db.FindPlayableClip(breakClip);
					if (!nextClip) return false;
					SwitchClip(self, pass.nowSec, *nextClip, { .clipIndex = breakClip, .blendSec = 0.48f },
						SwitchReason::kIdleBreak, outSwitched);
				}
			}
			return true;
		}

		[[nodiscard]] bool SampleActiveSlots(
			ClipSelectionState&             self,
			const ClipSelectionInput&       pass,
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
				if (!SampleClipIntoSoa(self, clips, slotIdx, slot.poseIndex, slot.localTimeSec, interrupted, self.slotSoa[slotIdx])) {
					return false;
				}
				outSlots.blendLayers[outSlots.sampledCount].transform = ozz::make_span(self.slotSoa[slotIdx]);
				if (outSlots.useBlendProfile) {
					const float wLow = std::max(0.0f, slot.weight);
					const float wUp = std::max(0.0f, slot.upperWeight);
					auto& jw = self.slotJointWeights[slotIdx];
					FillSplitJointWeights(self.ozzBlendTierFactor, wLow, wUp, jw);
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
				const std::uint32_t sf1 = sf0 + 1u < sc.frameCount ? sf0 + 1u : (sc.isLoop ? 0u : sf0);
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
				if (TurnTravel::Follows(sc)) {
					// Halfway through the step, so a long frame covers the authored distance.
					const float mid = std::clamp(ef - 0.5f * slot.playRate * pass.deltaTime * sc.fps, 0.0f, static_cast<float>(take.frameCount - 1u));
					const auto i = static_cast<std::uint32_t>(mid);
					const auto& v0 = db.frameRootVelXY[take.startFrameIndex + i];
					const auto& v1 = db.frameRootVelXY[take.startFrameIndex + std::min(i + 1u, take.frameCount - 1u)];
					sf.turnVelX = std::lerp(v0[0], v1[0], mid - static_cast<float>(i)) * slot.playRate;
					sf.turnVelY = std::lerp(v0[1], v1[1], mid - static_cast<float>(i)) * slot.playRate;
				}
				out.contactL += (p0.contactL + (p1.contactL - p0.contactL) * sfrac) * w;
				out.contactR += (p0.contactR + (p1.contactR - p0.contactR) * sfrac) * w;
				out.enableWarping += sf.enableWarping * w;
				out.disableAdditiveLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * sfrac) * w;
				outSlots.featureWeightSum += w;
			}
			return outSlots.sampledCount > 0;
		}

		[[nodiscard]] float ComputeStandTurnYawScale(
			const ClipSelectionInput&       pass,
			const Matching::MotionDatabase& db,
			const Matching::ClipEntry&      activeClip,
			const Matching::QueryFeatures&  query,
			float                           localTimeSec) noexcept
		{
			if (!pass.combatMode || !activeClip.isStandTurn || pass.airStep.ownsPose) {
				return 1.0f;
			}
			const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
				static_cast<int>(std::lround(localTimeSec * activeClip.fps)),
				0, static_cast<int>(activeClip.frameCount) - 1));
			const float remClipCw = -db.frameRemainingYawCcw[activeClip.startFrameIndex + curF];
			const float capCamErr = Math::WrapPi(pass.cameraYawRad - pass.headingRad);
			const float targetYaw = (std::abs(capCamErr) > OffsetRootBoneController::kMaxCombatComFromCapRad &&
			                         std::abs(query.headingYawRateCw) < 0.50f &&
			                         std::abs(query.camYawRateCw) < 0.50f)
				? Math::Wrap2Pi(pass.headingRad + std::clamp(
					capCamErr,
					-OffsetRootBoneController::kMaxCombatComFromCapRad,
					OffsetRootBoneController::kMaxCombatComFromCapRad))
				: pass.cameraYawRad;
			const float remCamCw = Math::WrapPi(targetYaw - pass.preVisualHeading);
			if (std::abs(remClipCw) <= 0.08f) {
				return 1.0f;
			}
			return (remCamCw * remClipCw > 0.0f)
				? std::clamp(remCamCw / remClipCw, 0.65f, 1.30f)
				: 0.65f;
		}

		void ComputeSlotTargetPlayRate(
			const ClipSelectionState&          self,
			const ClipSelectionInput&          pass,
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

		[[nodiscard]] Movement::RootMotionDrive ResolveRootMotionDrive(
			ClipSelectionState&                       self,
			const ClipSelectionInput&                 pass,
			const Matching::MotionDatabase&           db,
			const Matching::ClipEntry&                activeClip,
			const Matching::QueryFeatures&            query,
			const SampledFrame&                       out,
			bool                                      finishAtRest,
			bool                                      phaseMatchActive,
			bool                                      sprintPlant) noexcept
		{
			if ((!activeClip.isStop && !activeClip.isStandTurn) || out.hasMoveInput || pass.combatMode ||
			    pass.airStep.ownsPose || pass.isSneaking) {
				self.stopRotation = {};
			} else if (out.SwitchedClip()) {
				self.stopRotation.Begin(db, activeClip, query.stopFacing, pass.headingRad, self.localTimeSec);
			}

			using Movement::RootMotionMode;
			if (pass.airStep.isLandingPose && activeClip.isJump && activeClip.jumpTargetGait == 0u) {
				return { .mode = RootMotionMode::kLandHold };
			}
			if (pass.airStep.ownsPose || pass.wallBlocked) {
				// A visual stop against a wall must never drive a physical stop or turn.
				return {};
			}
			if (phaseMatchActive && finishAtRest) {
				return {
					.mode = RootMotionMode::kCrouchStopFacing,
					.yawRateCw = -out.effectiveYawRateCcw,
					.hasYawRate = true,
					.stopHeadingRad = *query.crouchPivotHeading,
				};
			}
			if (phaseMatchActive) {
				const float curClipF = self.localTimeSec * activeClip.fps;
				return {
					.mode = Movement::RootMotionDrive::TurnMode(query.steerSprint, sprintPlant),
					.speedMps = out.effectiveRootSpeed,
					.postApex = curClipF >= static_cast<float>(self.turnPhase.CachedApexFrame()),
					.yawRateCw = -out.effectiveYawRateCcw,
					.hasYawRate = out.turnMatch.remainingClipYawRad >= 0.08f,
				};
			}
			if (self.stopRotation.Active()) {
				return {
					.mode = RootMotionMode::kStopFacing,
					.stopHeadingRad = self.stopRotation.HeadingAt(db, activeClip, self.localTimeSec + pass.deltaTime * self.playRate),
				};
			}
			if (self.stopDebouncePending && !out.hasMoveInput && query.stopFacing.coastCw != 0.0f) {
				return {
					.mode = RootMotionMode::kStopFacing,
					.stopHeadingRad = pass.headingRad + query.stopFacing.Coast(pass.deltaTime),
				};
			}
			if (!out.hasMoveInput && (activeClip.isMicroStep ||
			    (activeClip.isStop && (activeClip.stopZeroSpeedFrame == 0u || query.predictedStopDistM < 0.0f)))) {
				return { .mode = RootMotionMode::kStop, .speedMps = out.effectiveRootSpeed };
			}
			// SmoothMover controls braking distance; feeding warped stops back would oscillate.
			return {};
		}

		void UpdatePlayRatesAndRootMotion(
			ClipSelectionState&                self,
			const ClipSelectionInput&          pass,
			const Matching::MotionDatabase&    db,
			const Matching::ClipEntry&         activeClip,
			const SelectionSignals&            sig,
			const Matching::SprintCurve::Pick& curve,
			const Matching::QueryFeatures&     query,
			const SampledSlots&                slotsState,
			SampledFrame&                      out,
			GroundedYawBlend&                  outRootYaw,
			bool                               sprintPlant) noexcept
		{
			out.hasMoveInput = sig.hasMoveIntent;
			out.desiredWorldYaw = sig.desiredWorldYaw;
			out.effectiveReversal = sig.effectiveReversal;

			const float remDesiredTurnCw = Math::WrapPi(query.crouchPivotHeading.value_or(sig.desiredWorldYaw) - pass.preVisualHeading);
			const bool finishAtRest = query.crouchPivotHeading.has_value() && activeClip.isCrouch;
			if (activeClip.isTurn) {
				if (sig.entering) self.turnPhase.Reset();
				auto turnCfg = pass.feelCfg.TurnTiming(activeClip, sprintPlant);
				turnCfg.finishAtRest = finishAtRest;
				out.turnMatch = self.turnPhase.Update(
					db, self.currentClip, activeClip, self.localTimeSec, Matching::MotionMatcher::TurnExitFrame(activeClip),
					query.smoothedSpeedXY, sig.velDotDesired, remDesiredTurnCw, pass.deltaTime, turnCfg);
			} else {
				self.turnPhase.Reset();
				out.turnMatch = {};
			}

			const bool phaseMatchActive =
				!pass.combatMode && !pass.airStep.ownsPose &&
				out.turnMatch.active && activeClip.isTurn180;
			const float standTurnYawScale = ComputeStandTurnYawScale(pass, db, activeClip, query, self.localTimeSec);

			auto& slots = self.blendStack.MutableSlots();
			outRootYaw = {};
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotsState.slotFeat[slotIdx].movement) continue;
				const auto& sf = slotsState.slotFeat[slotIdx];
				const auto& sc = *sf.movement;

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

				float slotYawCcw = sf.yawRateCcw * yawScale * slots[slotIdx].playRate;
				if (sc.RefacingStop() || (sc.isStandTurn && !pass.combatMode)) slotYawCcw = 0.0f;
				out.effectiveYawRateCcw += slotYawCcw * w;
				outRootYaw.Add(sc, w, slotYawCcw,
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

			out.rootMotion = ResolveRootMotionDrive(self, pass, db, activeClip, query, out, finishAtRest, phaseMatchActive, sprintPlant);
		}

		void UpdateOffsetRootAndOrientWarp(
			ClipSelectionState&            self,
			const ClipSelectionInput&      pass,
			const LocomotionBank&          bank,
			const ClipLibrary&             clips,
			const Matching::ClipEntry&     activeClip,
			const SelectionSignals&        sig,
			const Matching::QueryFeatures& query,
			const SampledSlots&            slotsState,
			GroundedYawBlend&              rootYaw,
			bool                           sprintPlant,
			SampledFrame&                  out) noexcept
		{
			// Compute root offset before blending so each slot warps from its own displacement
			// and enable_warping curve. Rotation about COM Z commutes with post-blend root offset.
			out.entering = sig.entering;
			out.combatFreeOrbit = sig.combatNoBodyTwist;
			if (sig.entering) {
				self.offsetRoot.Reset();
				self.offsetRoot.SyncCapsuleHeading(pass.headingRad);
				self.offsetRoot.SyncCapsulePosition(pass.capsulePos.x, pass.capsulePos.y);
				out.offsetRootCw = 0.0f;
			} else if (pass.combatMode) {
				const bool stationaryGrounded = !pass.combatSnapAlign && !out.hasMoveInput && (query.actualSpeedXY < 0.30f) &&
				                                !pass.airStep.ownsPose && !activeClip.isStop && !activeClip.isMicroStep;
				if (pass.firstPersonPose && (!stationaryGrounded || self.offsetRoot.TurnedByTravel())) {
					out.offsetRootCw = self.offsetRoot.UpdateTravel(pass.headingRad, self.travelFacing.OffsetCw(), pass.deltaTime);
				} else if (stationaryGrounded) {
					out.offsetRootCw = self.offsetRoot.UpdateCombatStationary(
						pass.headingRad,
						pass.cameraYawRad,
						activeClip.isStandTurn ? out.effectiveYawRateCcw : 0.0f,
						activeClip.isStandTurn,
						query.camYawRateCw,
						pass.deltaTime,
						1.31f,
						sig.combatNoBodyTwist,
						pass.loweredWeapon);
				} else {
					auto moveCfg = pass.feelCfg.offsetRoot;
					moveCfg.idleHalfLifeSec = 0.075f;
					out.offsetRootCw = self.offsetRoot.Update(
						pass.headingRad, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false,
						pass.deltaTime, moveCfg, /*isIdleOrStopping=*/true);
				}
			} else if (pass.airStep.isAirbornePose) {
				out.offsetRootCw = self.offsetRoot.Update(
					pass.headingRad, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false,
					pass.deltaTime, pass.feelCfg.offsetRoot, /*isIdleOrStopping=*/true);
			} else {
				const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                              activeClip.isStop || activeClip.isStandTurn || activeClip.isMicroStep ||
				                              pass.airStep.isLandingPose;
				rootYaw.Resolve(activeClip, sig.effectiveReversal, out.hasMoveInput, query.actualSpeedXY,
					pass.airStep.isLandingPose, out.effectiveYawRateCcw,
					query.preparingWalkCut, query.steerSprint, sprintPlant);
				const bool allowWideOffset = !pass.airStep.isLandingPose && (
					sig.effectiveReversal || (activeClip.isTurn && (activeClip.isTurn180 ||
						(query.springStops && activeClip.gait == Matching::ClipGait::kWalk))) || activeClip.isStart);
				const float curveLagFrac = pass.feelCfg.CurveLag(!isIdleOrStopping && out.hasMoveInput, query.actualSpeedXY);
				auto offRootCfg = pass.feelCfg.RootRotation(activeClip, self.stopRotation.plan, sprintPlant, self.localTimeSec - self.stopRotation.startTime);
				if (pass.lowerBodyOnly) {
					offRootCfg.maxOffsetTurnRad = std::min(offRootCfg.maxOffsetTurnRad, 0.88f);
					offRootCfg.maxOffsetNormalRad = std::min(offRootCfg.maxOffsetNormalRad, 0.62f);
				}
				out.offsetRootCw = self.offsetRoot.UpdateBlended(
					pass.headingRad,
					rootYaw.authoredRateCcw,
					rootYaw.authoredWeight,
					allowWideOffset,
					pass.deltaTime,
					offRootCfg,
					isIdleOrStopping,
					curveLagFrac,
					query.cameraSteering || (self.stopRotation.plan.fromTurn && self.stopRotation.Active()) || self.stackInertializer.IsActive(),
					!out.hasMoveInput && (query.stopFacing.cameraBrake || self.stopRotation.plan.cameraBrake));
			}
			out.postVisualHeading = self.offsetRoot.VisualWorldHeading(pass.headingRad);

			const int numJoints = clips.NumJoints();
			auto& slots = self.blendStack.MutableSlots();
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOffsetRootAndOrientWarp);
			OrientationWarper::Config slotOrientCfg{};
			// The upper body belongs to the game while a weapon is out, so the body stays close to the capsule.
			const bool followTurns = !sig.entering && !pass.combatMode && !pass.lowerBodyOnly && !pass.airStep.ownsPose && !pass.wallBlocked;
			if (pass.combatMode) slotOrientCfg.maxWarpRad = 0.26f;
			else if (pass.lowerBodyOnly) slotOrientCfg.maxWarpRad = 0.45f;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotsState.slotFeat[slotIdx].movement) continue;
				const auto& sc = *slotsState.slotFeat[slotIdx].movement;
				const bool sprintSlot = sc.RequiresGroundSelector() && bank.sprintCurve.Owns(slots[slotIdx].clipIndex);
				const float slotOrientWeight = (sc.RefacingStop() || (sc.isTurn && sc.isTurn180) || sc.isPivot || sc.isBoxCut || sc.isStandTurn ||
				                                (sc.isJump && pass.airStep.isAirbornePose))
					? 0.0f
					: std::clamp(slotsState.slotFeat[slotIdx].enableWarping, 0.0f, 1.0f);
				const float slotWarpCw = OrientationWarper::StepWarpAngle(
					slots[slotIdx].orientWarpCw,
					sig.trajVx, sig.trajVy,
					out.postVisualHeading,
					sprintSlot ? 0.0f : slotsState.slotFeat[slotIdx].dispX,
					sprintSlot ? 1.0f : slotsState.slotFeat[slotIdx].dispY,
					slotOrientWeight, pass.deltaTime, slotOrientCfg, &slots[slotIdx].hipWarpCw,
					!pass.combatMode && !pass.lowerBodyOnly && !pass.airStep.ownsPose &&
						slots[slotIdx].UseHipWarp(query.cameraSteering, query.steerSprint && sc.isTurn));
				const float tangent = sprintSlot ? bank.sprintCurve.HeadingCw(slots[slotIdx].clipIndex,
					slots[slotIdx].localTimeSec * sc.fps) : 0.0f;
				AlignSprintPivot(self.slotSoa[slotIdx], clips.restPose, self.spineChain, sc, slots[slotIdx].steeredTurn, slots[slotIdx].sprintPlant);
				ApplySteeringWarpToSoa(self.slotSoa[slotIdx], numJoints, self.spineChain, slotWarpCw - tangent,
					*slots[slotIdx].hipWarpCw);
				out.orientWarpCw += slotWarpCw * slots[slotIdx].weight;
				if (followTurns && TurnTravel::Follows(sc) && !slots[slotIdx].TurnsWithCamera(query.camYawRateCw)) {
					out.turnTravel.Add(slotsState.slotFeat[slotIdx].turnVelX, slotsState.slotFeat[slotIdx].turnVelY,
						out.postVisualHeading + slotWarpCw, slots[slotIdx].weight);
				}
			}
			if (slotsState.featureWeightSum > 1e-4f) {
				out.orientWarpCw /= slotsState.featureWeightSum;
				out.turnTravel.Normalize(slotsState.featureWeightSum);
			}
		}

		void BlendAndInertializePreWarp(
			ClipSelectionState&        self,
			const ClipSelectionInput&  pass,
			const ClipLibrary&         clips,
			const Matching::ClipEntry& activeClip,
			const Matching::QueryFeatures& query,
			const SampledSlots&        slotsState,
			bool                       entering,
			SampledFrame&              out) noexcept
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
				const float entryBlendSec = pass.entryBlendSec.value_or(pass.combatMode ? 0.16f : 0.22f);
				out.entryBlendSec = entryBlendSec;
				if (self.mode == DriveMode::kInactive && pass.entryPose) {
					self.inertializer.SeedDisplayed(*pass.entryPose);
				}
				self.stackInertializer.Reset();
				self.idleBreak.Reset();
				self.poseHistory.valid = false;
				self.mode = DriveMode::kActive;
				if (entryBlendSec <= 0.001f) {
					self.inertializer.Reset();
					self.displayedPose = self.targetPose;
				} else {
					const auto& history = pass.entryHistory ? *pass.entryHistory : self.inertializer.History();
					self.inertializer.StartFrom(history, history.Last(), entryBlendSec, {}, pass.entryJoints);
					self.inertializer.Update(self.targetPose, pass.deltaTime, self.displayedPose, /*recordHistory=*/false);
				}
			} else {
				if (out.SwitchedClip()) {
					// Armed legs change clips in mid-step, and the body carries on over the boot that stands.
					if (pass.combatMode && !query.loopsOnly ? pass.airStep.ownsPose :
					    ReleasesFeet(out.switchReason) || activeClip.isTurn || activeClip.isStart ||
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
				self.stackInertializer.RecordFinalDisplayedPose(
					self.displayedPose, pass.deltaTime, pass.recordJoints);
			}
			if (self.leftLegChain.Valid() && self.rightLegChain.Valid()) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverPoseHistoryFk);
				self.poseHistory.Update(self.displayedPose, self.leftLegChain, self.rightLegChain, pass.deltaTime);
			}
		}
	}

	void ClipSelectionState::BindSkeleton(const ClipLibrary& clips)
	{
		const int numJoints = clips.NumJoints();
		const auto jointCount = static_cast<std::size_t>(numJoints);
		const auto numSoaJoints = static_cast<std::size_t>(clips.skeleton->num_soa_joints());
		for (auto& ctx : samplingCtxs) ctx.Resize(numJoints);
		sampleCache.Resize(numSoaJoints);
		for (auto& soa : slotSoa) soa.resize(numSoaJoints);
		for (auto& jw : slotJointWeights) jw.assign(numSoaJoints, ozz::math::simd_float4::one());
		blendedSoa.resize(numSoaJoints);
		targetPose.resize(jointCount);
		displayedPose.resize(jointCount);
		blendStack.Reset();
		inertializer.Resize(jointCount);
		stackInertializer.Resize(jointCount);

		std::unordered_map<std::string, int> joints;
		std::vector<std::uint8_t> blendTiers;
		blendTiers.reserve(jointCount);
		const auto names = clips.skeleton->joint_names();
		for (int i = 0; i < numJoints; ++i) {
			const auto lower = Math::ToLower(names[i]);
			joints[lower] = i;
			blendTiers.push_back(BlendTier(lower));
		}
		BuildBlendTierFactors(blendTiers, numSoaJoints, ozzBlendTierFactor);

		const auto find = [&](const char* name) {
			const auto it = joints.find(name);
			return it != joints.end() ? it->second : -1;
		};
		const int com = find("com");
		const int hips = find("c_hips");
		comOzzIndex = com >= 0 ? static_cast<std::uint16_t>(com) : UINT16_MAX;
		leftLegChain = {
			.com = com,
			.hips = hips,
			.thigh = find("l_thigh"),
			.calf = find("l_calf"),
			.foot = find("l_foot"),
			.toe = find("l_toe"),
		};
		rightLegChain = {
			.com = com,
			.hips = hips,
			.thigh = find("r_thigh"),
			.calf = find("r_calf"),
			.foot = find("r_foot"),
			.toe = find("r_toe"),
		};
		spineChain = {
			.com = com,
			.hips = hips,
			.spine = { find("c_spine"), find("c_spine1"), find("c_spine2"), find("c_chest") },
		};
	}

	bool ClipSelectionState::CopyFootPoseFeatures(Matching::QueryFeatures& query) const noexcept
	{
		if (mode != DriveMode::kActive) return false;
		if (poseHistory.valid) {
			poseHistory.CopyTo(query);
			return true;
		}
		const auto& db = ActiveBank().Motion().Database();
		if (currentClip < 0 || static_cast<std::size_t>(currentClip) >= db.clips.size()) return false;
		const auto& clip = db.clips[static_cast<std::size_t>(currentClip)];
		const auto frame = static_cast<std::uint32_t>(std::clamp<int>(
			static_cast<int>(std::lround(localTimeSec * clip.fps)),
			0, static_cast<int>(clip.frameCount) - 1));
		const auto& mf = db.frames[clip.startFrameIndex + frame];
		std::memcpy(query.lFootLocal, mf.lFootLocal, sizeof(query.lFootLocal));
		std::memcpy(query.rFootLocal, mf.rFootLocal, sizeof(query.rFootLocal));
		std::memcpy(query.lFootVel, mf.lFootVel, sizeof(query.lFootVel));
		std::memcpy(query.rFootVel, mf.rFootVel, sizeof(query.rFootVel));
		std::memcpy(query.hipsVel, mf.hipsVel, sizeof(query.hipsVel));
		return true;
	}

	const Matching::ClipEntry* SelectAndSampleClips(
		ClipSelectionState&       self,
		const ClipSelectionInput& pass,
		Matching::QueryFeatures&  query,
		SampledFrame&             out) noexcept
	{
		auto& bank = self.ActiveBank();
		const auto& db = bank.Motion().Database();
		const auto& clips = bank.Motion().Clips();

		std::int32_t curLocalFrame = 0;
		bool nearClipEnd = false;
		if (!AdvanceBlendStack(self, db, query, pass.deltaTime, curLocalFrame, nearClipEnd)) {
			return nullptr;
		}

		bool futurePredicted = false;
		const SelectionSignals sig = EvaluateSelectionSignals(self, pass, db, curLocalFrame, nearClipEnd, query, futurePredicted);

		// Always tick ground selectors so airborne phases decay selector state cleanly.
		const bool grounded = bank.hasGroundSelectors && !query.loopsOnly && !sig.entering && !pass.airStep.ownsPose && !pass.airStep.justFinishedLanding &&
			!pass.wallBlocked && !sig.stanceChanged && !query.slopeState && !sig.effectiveReversal &&
			!sig.curCommittedTurn180 && !sig.curIsStanceTrans && !sig.curIsStandTurn && sig.hasMoveIntent;
		float right = 0.0f, forward = 0.0f, moveX = 0.0f, moveY = 0.0f;
		if (grounded) {
			Math::WorldDeltaToActorLocal(sig.trajVx, sig.trajVy, pass.preVisualHeading, right, forward);
			if (!sig.trackedSprint) {
				Math::WorldDeltaToActorLocal(pass.moveX, pass.moveY,
					pass.preVisualHeading - pass.cameraYawRad, moveX, moveY);
			}
		}
		const auto curve = bank.sprintCurve.Select(db, query, {
			right, forward, pass.moveX, pass.moveY, query.headingYawRateCw,
			pass.deltaTime, grounded && !pass.combatMode }, self.currentClip, curLocalFrame);
		const auto transfer = bank.footChange.Update(db, query, {
			grounded && !sig.trackedSprint, pass.deltaTime, right, forward, moveX, moveY, self.currentClip, self.localTimeSec,
			std::atan2(-self.poseHistory.hipAxis.y, self.poseHistory.hipAxis.x) });
		const int preferred = transfer ? transfer->clipIndex : curve.clip;
		const bool leavingDirected = sig.curClipPtr && sig.curClipPtr->RequiresGroundSelector() && preferred < 0;

		SwitchReason switchReason = SwitchReason::kNone;
		if (pass.airStep.ownsPose) {
			if (!ApplyAirborneClip(self, pass, db, sig.entering, switchReason)) return nullptr;
		} else {
			if (!SelectGroundedClip(
				self, pass, bank, db, sig, curLocalFrame,
				curve, transfer, preferred, leavingDirected, query,
				futurePredicted, switchReason)) {
				return nullptr;
			}
		}

		const auto* selectedClip = db.FindPlayableClip(self.currentClip);
		const auto* selectedSlot = self.blendStack.PrimarySlot();
		if (!selectedClip || !selectedSlot || selectedSlot->clipIndex != self.currentClip) {
			return nullptr;
		}

		SampledSlots slotsState{};
		if (!SampleActiveSlots(self, pass, db, clips, slotsState, out)) {
			return nullptr;
		}
		out.switchReason = switchReason;

		GroundedYawBlend rootYaw{};
		const bool sprintPlant = selectedSlot->sprintPlant;
		UpdatePlayRatesAndRootMotion(
			self, pass, db, *selectedClip, sig, curve, query, slotsState,
			out, rootYaw, sprintPlant);

		UpdateOffsetRootAndOrientWarp(
			self, pass, bank, clips, *selectedClip, sig, query, slotsState,
			rootYaw, sprintPlant, out);

		BlendAndInertializePreWarp(
			self, pass, clips, *selectedClip, query, slotsState,
			sig.entering, out);

		return selectedClip;
	}
}
