#include "Matching/MotionMatcherInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace OSF::Locomotion::Matching
{
	namespace
	{
		[[nodiscard]] bool AllowHolsteredGaitTransition(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			std::uint32_t                          curFrame,
			float                                  normSpd) noexcept
		{
			// Gait Transitions (Walk <-> Run <-> Sprint):
			//   - Only enter when actively moving forward (no turn/reversal), desired gait != current speed band.
			//   - Immediately yield on stop, turn, reversal, or once the transition handoff frame completes.
			if (!ctx.activelyMoving || ctx.sharpCut90 || ctx.sharpRev180 || q.turnAngleRad >= 0.90f) {
				return false;
			}
			if (clip.transToGait != ctx.desiredGait) {
				return false;
			}
			std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
			MotionMatcher::TransitionWindow(clip, tStart, tEnd, tExit);
			if (isCurrentClip) {
				return curFrame < tExit;
			}
			// Entry requires speed-normalized physical speed to match the source gait band (Amp/debuff safe).
			if (clip.transFromGait == 1) {
				return normSpd >= 0.70f && normSpd < 2.60f;
			}
			// Even the fastest Custom jog must be eligible to enter a sprint.
			const float sprintTransSplit = std::min(
				std::max(Movement::kVanillaJogSpeedMps, q.profileJogSpeedMps) + 0.35f,
				0.5f * (q.profileJogSpeedMps + q.profileSprintSpeedMps));
			if (clip.transFromGait == 2) {
				return normSpd >= 2.60f && normSpd < sprintTransSplit;
			}
			if (clip.transFromGait == 3) {
				return normSpd >= sprintTransSplit;
			}
			return false;
		}

		[[nodiscard]] bool PassesHolsteredGaitGate(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			float                                  normSpd,
			float                                  sprintStopMin) noexcept
		{
			// Sprint clips (Loop / Start / RefaceStart / Turn / Stop):
			//   - Sprint_Stop_F can trigger while decelerating even after Shift release.
			//   - Active Sprint_Turn_180 stays allowed through its brake/pivot exit even if Starfield clears
			//     ActorState::IsSprinting near 0 m/s apex speed or Shift is released mid-pivot.
			//   - Sprint_Turn_* entry / Sprint_Loop / Sprint_Start require sprintHeld.
			if (clip.gait == ClipGait::kSprint) {
				if (clip.isStop) {
					const bool stoppingFromSprint = (q.desiredSpeedXY < 0.15f) &&
					                                (isCurrentClip || normSpd >= sprintStopMin);
					if (!stoppingFromSprint) {
						return false;
					}
				} else if (isCurrentClip && clip.IsTurn180() && ctx.activelyMoving) {
					// Stay committed through Sprint_Turn_180 until its normal cruisingForward exitFrame.
				} else if (!q.sprintHeld) {
					return false;
				}
			}

			// Gait separation:
			//   - When demanding jog/sprint, never enter Walk clips.
			//   - When walking, never enter Run_Loop/Run_Start/Run_Turn.
			//   - When sprinting (Starfield IsSprinting == true), stay in Sprint clips and NEVER drop out
			//     into Run_Loop_F when speed briefly dips on curves, slopes, or obstacle grazing.
			if (ctx.wantsJogOrFaster && clip.gait == ClipGait::kWalk) {
				return false;
			}
			if (ctx.wantsWalk && (clip.gait == ClipGait::kRunLoop || clip.gait == ClipGait::kRunStart || clip.gait == ClipGait::kRunTurn)) {
				return false;
			}
			if (ctx.wantsSprint && clip.gait == ClipGait::kRunLoop && !clip.isArcLoop) {
				return false;
			}
			return true;
		}

		[[nodiscard]] bool AllowHolsteredLoop(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip) noexcept
		{
			// Slope loops (M_Relaxed_{Walk,Run}_Slope_{up,down}_Loop_F):
			//   - Only allowed on genuine uphill/downhill terrain grades while cruising forward in Walk or Run.
			//   - When slopeState != 0 and cruising steadily in Walk/Run, prefer the matching Slope loop.
			if (clip.slopeDir != 0) {
				if (!ctx.activelyMoving || ctx.wantsSprint || ctx.sharpCut90 || ctx.sharpRev180 ||
				    q.slopeState != clip.slopeDir) {
					return false;
				}
			} else if (clip.isLoop && (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kRunLoop)) {
				if (ctx.activelyMoving && !ctx.wantsSprint && q.slopeState != 0 &&
				    !ctx.sharpCut90 && !ctx.sharpRev180 && q.turnAngleRad < 0.90f) {
					return false;
				}
			}

			// Cruise Loop minimum speed floor (UE 5.8 GASP Chooser: Starts own standstill/low-speed launch,
			// Loops only take over once real physical speed builds).
			if (clip.isLoop && clip.gait != ClipGait::kIdle) {
				const bool slowGaitLoop = (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch);
				const bool sprintLoop = (clip.gait == ClipGait::kSprint);
				const float minLoopSpeed = isCurrentClip
					? (slowGaitLoop ? 0.45f : (sprintLoop ? 1.35f : 1.15f))
					: (slowGaitLoop ? 0.80f : (sprintLoop ? 2.10f : 1.60f));
				if (q.smoothedSpeedXY < minLoopSpeed) {
					return false;
				}
			}

			// Curved-Arc Locomotion Loops (M_Neutral_{Walk,Run}_Arc_*_{L,R}):
			//   - Only active while genuinely carving a sustained left/right curve on flat ground.
			if (clip.isArcLoop) {
				const float maxArcTurnRad =
					(q.isCircling || isCurrentClip || std::abs(q.steerYawRateCw) >= 1.80f) ? 1.25f : 0.75f;
				if (!ctx.activelyMoving || q.isCrouching || q.inReversal || ctx.sharpCut90 || ctx.sharpRev180 ||
				    q.slopeState != 0 || q.turnAngleRad >= maxArcTurnRad) {
					return false;
				}
				if (ctx.wantsSprint && q.actualSpeedXY < 4.20f) {
					return false;
				}
				if (clip.gait == ClipGait::kRunLoop && q.actualSpeedXY < (isCurrentClip ? 2.20f : 2.80f)) {
					return false;
				}
				if (clip.gait == ClipGait::kWalk && q.actualSpeedXY < (isCurrentClip ? 1.15f : 1.40f)) {
					return false;
				}
				if (clip.arcDir == 0 || q.sustainedCurveDir != clip.arcDir) {
					return false;
				}
				const float minYawRate = (clip.gait == ClipGait::kWalk)
					? (isCurrentClip ? 0.45f : 0.90f)
					: (isCurrentClip ? 0.35f : 0.65f);
				if ((q.headingYawRateCw * static_cast<float>(clip.arcDir)) < minYawRate) {
					return false;
				}
				const float predDirX = q.trajDirXY[2][0];
				const float minPred = (clip.gait == ClipGait::kWalk && !isCurrentClip)
					? 0.18f
					: (isCurrentClip ? -0.04f : 0.08f);
				if ((predDirX * static_cast<float>(clip.arcDir)) < minPred) {
					return false;
				}
			}
			return true;
		}

		[[nodiscard]] bool AllowHolsteredMicroStep(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			std::uint32_t                          curFrame,
			float                                  normSpd) noexcept
		{
			if (ctx.activelyMoving || q.isCrouching) {
				return false;
			}
			if (isCurrentClip) {
				return MotionMatcher::IsMicroStepStillCommitted(clip, q, curFrame, /*strafeMode=*/false);
			}
			return !ctx.finishWalkStride && normSpd >= 0.25f && normSpd <= 2.35f;
		}

		[[nodiscard]] bool AllowHolsteredStop(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			std::uint32_t                          curFrame,
			float                                  normSpd,
			float                                  sprintStopMin) noexcept
		{
			if (ctx.activelyMoving) {
				return false;
			}
			if (isCurrentClip && q.desiredSpeedXY < 0.15f && q.actualSpeedXY < 0.12f &&
			    curFrame >= MotionMatcher::StopExitFrame(clip, q)) {
				return false;
			}
			if (isCurrentClip) {
				return true;
			}
			if ((normSpd < 0.25f && ctx.stopStyle == StopStyle::kForward && !ctx.finishWalkStride) ||
			    clip.stopStyle != ctx.stopStyle) {
				return false;
			}
			if (q.walkSupport >= 0 && clip.walkSupport >= 0 && clip.walkSupport != q.walkSupport) {
				return false;
			}
			if (!q.isCrouching) {
				const float runStopMin = (ctx.stopStyle != StopStyle::kForward)
					? 1.40f
					: (q.crispStops ? 2.25f : 2.15f);
				// With little braking distance left on a straight stop, even a fast start can fit a walk stop.
				const bool crispShortStop = q.crispStops && ctx.stopStyle == StopStyle::kForward &&
					q.predictedStopDistM >= 0.0f && q.predictedStopDistM < 0.15f;
				// In the first 20 degrees of a reversal the approach foot is
				// still in stride. Let both gaits compete again after the plant.
				const bool overlapSpeed = q.springStops && (q.crispStops || q.stopFacing.fromTurn) && !q.walkMode && !q.brakingFromSprint &&
					normSpd >= 2.30f && normSpd <= 3.60f && !crispShortStop;
				const bool runningApproach = overlapSpeed && q.stopFacing.fromTurn &&
					std::abs(q.stopFacing.turnCw) >= 160.0f * Math::kDegToRad;
				// A push-off carries farther than an equally fast approach.
				// Use remaining travel to choose the braking stride.
				const bool sprintPivot = q.stopFacing.SprintPivot() && q.predictedStopDistM >= 0.f;
				const bool overlap = overlapSpeed && !runningApproach && !sprintPivot;
				const bool wantRunStop = sprintPivot
					? q.predictedStopDistM > (q.stopFacing.approachSpeed < 0.f ? 0.51f : 0.32f) * q.speedScale
					: (runningApproach || (!q.walkMode && normSpd >= runStopMin && !crispShortStop && !ctx.lightJogStop));
				if (clip.gait == ClipGait::kSprint && normSpd < sprintStopMin) {
					return false;
				}
				if (clip.gait != ClipGait::kSprint && normSpd >= sprintStopMin &&
				    !(q.stopFacing.SprintPivot() && clip.RefacingStop())) {
					return false;
				}
				if (clip.gait == ClipGait::kRunStop && !wantRunStop && !overlap) {
					return false;
				}
				if (clip.gait == ClipGait::kWalk && wantRunStop && !overlap) {
					return false;
				}
			}
			return true;
		}

		[[nodiscard]] bool AllowHolsteredTurn(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			std::uint32_t                          curFrame,
			float                                  normSpd) noexcept
		{
			if (!isCurrentClip) {
				const bool sprintSpeedTurn = ctx.wantsSprint && normSpd >= 2.20f;
				if (clip.gait == ClipGait::kSprint && !sprintSpeedTurn) {
					return false;
				}
				if (clip.gait == ClipGait::kRunTurn && sprintSpeedTurn) {
					return false;
				}
				const float minEntrySpeed = (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch)
					? 0.70f
					: (clip.isTurn180 ? 2.05f : 1.45f);
				if (q.smoothedSpeedXY < minEntrySpeed) {
					return false;
				}
				if (clip.isTurn180) {
					// Entering a NEW Turn_180 requires actual opposing momentum (turnAngle >= 106 deg)
					// so a lingering post-apex inReversal flag after Turn_180 exit can NEVER chain a
					// second Turn_180 while already running straight in the desired direction.
					if (!ctx.sharpRev180 || q.turnAngleRad < (q.isCircling ? 2.45f : 1.85f)) {
						return false;
					}
					// Hard-gate Turn_180 direction against committed turn sign.
					if (q.turnDirHint != 0 && clip.turnDir != 0 && clip.turnDir != q.turnDirHint) {
						return false;
					}
				} else {
					if (!ctx.sharpCut90 || q.isCircling) {
						return false;
					}
				}
			}
			const std::uint32_t exitFrame = MotionMatcher::TurnExitFrame(clip, q);
			if (ctx.cruisingForward && (!isCurrentClip || curFrame >= exitFrame)) {
				return false;
			}
			return true;
		}

		[[nodiscard]] bool AllowHolsteredStart(
			const ClipEntry&                       clip,
			const QueryFeatures&                   q,
			const MotionMatcher::QueryEvalContext& ctx,
			bool                                   isCurrentClip,
			std::uint32_t                          curFrame,
			float                                  normSpd) noexcept
		{
			if (!isCurrentClip) {
				if (q.isCircling && normSpd > 1.0f) return false;
				// Hard-gate Reface_Start turn direction against the capsule's live turn sign.
				if (clip.turnDir != 0) {
					const std::int8_t wantTurn = (q.capsuleTurnDir != 0)
						? q.capsuleTurnDir
						: ((std::abs(q.trajDirXY[1][0]) > 0.35f) ? ((q.trajDirXY[1][0] > 0.0f) ? 1 : -1) : 0);
					if (wantTurn != 0 && clip.turnDir != wantTurn) {
						return false;
					}
				}
				const bool slowGaitStart = (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch);
				const float maxStartSpeed = slowGaitStart
					? 1.05f
					: ((clip.gait == ClipGait::kSprint) ? 2.35f : 2.05f);
				const float minRevBlockSpeed = slowGaitStart
					? 0.70f
					: ((clip.gait == ClipGait::kSprint) ? 2.10f : 2.05f);
				if (q.smoothedSpeedXY >= maxStartSpeed ||
				    (q.inReversal && q.smoothedSpeedXY >= minRevBlockSpeed)) {
					return false;
				}
				// When sprinting from standstill, prefer Sprint_Start / Sprint_Reface_Start over Run_Start.
				if (ctx.wantsSprint && clip.gait != ClipGait::kSprint) {
					return false;
				}
			}
			const auto startExitFrame = MotionMatcher::StartExitFrame(clip, q);
			if (ctx.cruisingForward && (!isCurrentClip || curFrame >= startExitFrame)) {
				return false;
			}
			return true;
		}

		struct HolsteredSearchGuards
		{
			bool          currentIsIdle = false;
			bool          currentIsStart = false;
			bool          sprintBrake = false;
			std::uint32_t curFrameU = 0u;
			bool          currentIsActiveStop = false;
			bool          currentIsTransition = false;
			bool          currentIsLockedTurn180 = false;
			std::int8_t   curActiveTurn90Dir = 0;
			std::uint8_t  curLoopGait = 0u;
			bool          lockOtherStarts = false;
			bool          allowSelfStartReset = false;
			float         tapVx = 0.0f;
			float         tapVy = 0.0f;
			float         tapVLen = 0.0f;
			float         futureStopDist = 0.0f;
			bool          useMicroStepTap = false;
		};

		[[nodiscard]] bool TryHoldHolsteredCurrent(
			const MotionDatabase&                  db,
			const QueryFeatures&                   query,
			const MotionMatcher::QueryEvalContext& qCtx,
			const ClipEntry&                       clip,
			std::int32_t                           currentClip,
			std::uint32_t                          clampedF,
			bool                                   forceImmediateSwitch,
			const MatchWeights&                    w,
			MatchResult&                           outHold) noexcept
		{
			// Some jog cuts reach the normal loop handoff in flight. Let the
			// next foot land so the loop can match a real stance.
			if (clip.IsTurn90() && clip.gait == ClipGait::kRunTurn && query.springStops &&
			    qCtx.cruisingForward && qCtx.wantsJogOrFaster && !qCtx.wantsSprint && !forceImmediateSwitch &&
			    !query.slopeState && clampedF + w.nonLoopEndMarginFrames < clip.frameCount &&
			    clampedF >= MotionMatcher::TurnExitFrame(clip, query) &&
			    clampedF < MotionMatcher::TurnExitFrame(clip, query) + 8u) {
				const auto& step = db.frames[clip.startFrameIndex + clampedF];
				if (std::max(step.contactL, step.contactR) < 0.68f) {
					outHold = { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
						clip.startFrameIndex + clampedF, 0.0f, false };
					return true;
				}
			}
			// Finish the crouched plant, then search for idle before the
			// outgoing clip takes another stride. New input cancels the hold.
			if (query.crouchPivotHeading && !query.slopeState && !query.strafeMode && clip.fps > 0.0f &&
			    clip.IsTurn180() && clip.isCrouch && clampedF + 4u < clip.frameCount &&
			    std::abs(TurnPhaseMatcher::RemainingYawCcw(db, clip, clampedF / clip.fps)) > 0.085f) {
				outHold = { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
					clip.startFrameIndex + clampedF, 0.0f, false };
				return true;
			}
			// Mover can finish a planted reversal with Stand_Turn. Only do
			// this when a moving pivot has already chosen the turn side.
			if (!qCtx.activelyMoving && !query.isCrouching && !query.strafeMode) {
				if (clip.isStandTurn && clampedF < clip.standTurnSettleFrame && !forceImmediateSwitch) {
					outHold = { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
						clip.startFrameIndex + clampedF, 0.0f, false };
					return true;
				}
				if (clip.IsTurn180() && query.springStops && !query.slopeState && query.stopFacing.fromTurn &&
				    qCtx.stopStyle != StopStyle::kForward && query.predictedStopDistM >= 0.0f) {
					const bool jog = clip.gait == ClipGait::kRunTurn;
					const auto apex = TurnPhaseMatcher::ApexFrame(db, clip);
					const bool atPlant = !jog || (clampedF >= apex && clampedF - apex < 0.10f * clip.fps);
					if (atPlant && query.predictedStopDistM <= (jog ? 0.12f : 0.05f)) {
						const auto turn = query.stopFacing.turnCw;
						const auto index = db.standingTurns[MotionDatabase::StandingTurnSlot(
							std::abs(turn) >= 135.0f * Math::kDegToRad, turn > 0.0f)];
						if (const auto* turnClip = db.FindPlayableClip(index)) {
							outHold = { static_cast<std::uint16_t>(index), 0, turnClip->startFrameIndex, 0.0f, true };
							return true;
						}
					}
				}
			}
			return false;
		}

		[[nodiscard]] bool EvaluateHolsteredCurrentCost(
			const MotionDatabase&                  db,
			const QueryFeatures&                   query,
			const MotionMatcher::QueryEvalContext& qCtx,
			const ClipEntry&                       clip,
			std::int32_t                           currentClip,
			std::uint32_t                          clampedF,
			bool                                   forceImmediateSwitch,
			const MatchWeights&                    w,
			std::uint32_t&                         outCurrentGlobal,
			float&                                 outBestCost,
			MatchResult&                           outBest) noexcept
		{
			const bool nearEnd = !clip.isLoop &&
			                     (clampedF + w.nonLoopEndMarginFrames >= clip.frameCount);
			const bool stillAllowed =
				MotionMatcher::IsClipAllowedForQueryCtx(clip, query, qCtx, /*isCurrentClip=*/true, clampedF) &&
				!MotionMatcher::IsTurn180Cancelled(clip, query, clampedF);
			if (nearEnd || !stillAllowed) {
				return false;
			}

			outCurrentGlobal = clip.startFrameIndex + clampedF;
			float currentCost = MotionMatcher::ScoreFrame(
				db.frames[outCurrentGlobal], query, w, clip.isLoop,
				/*candIsTurn180Entry=*/false, /*candTurnDir=*/0,
				/*candIsStopEntry=*/false, /*candIsIdle=*/(clip.gait == ClipGait::kIdle), false,
				query.matchPivotTiming ? db.TurnChannels(clip) : nullptr);
			if (!forceImmediateSwitch) {
				float bonus = w.continuationBonus;
				float margin = w.continuationMargin;
				// Strong pivot commitment strictly for 180-deg reversals across their 0 m/s plant apex & exit strides.
				if (clip.IsTurn180() && query.desiredSpeedXY > 0.5f) {
					std::uint32_t lockStart = 0u, lockEnd = 0u;
					MotionMatcher::Turn180LockWindow(clip, query, lockStart, lockEnd);
					if (clampedF >= lockStart && clampedF <= lockEnd) {
						bonus = 0.45f;
						margin = 3.50f;
					}
				}
				// Stop / Micro-Step commitment through trailing-foot settle before crossfading to Idle.
				const bool commitStopOrMicro =
					(clip.isStop && (query.actualSpeedXY > 0.12f || clampedF < MotionMatcher::StopExitFrame(clip, query))) ||
					(clip.isMicroStep && MotionMatcher::IsMicroStepStillCommitted(clip, query, clampedF, /*strafeMode=*/false));
				if (commitStopOrMicro && query.desiredSpeedXY < 0.15f) {
					bonus = 0.50f;
					margin = 3.00f;
				}
				// Gait Transition commitment through push-off before handing off to target Loop_F.
				if (clip.isTransition && query.desiredSpeedXY > 0.5f) {
					bonus = 0.55f;
					margin = 2.00f;
				}
				currentCost = std::max(0.0f, currentCost * bonus - margin);
			}

			outBestCost = currentCost;
			outBest.clipIndex = static_cast<std::uint16_t>(currentClip);
			outBest.localFrame = static_cast<std::uint16_t>(clampedF);
			outBest.globalFrame = outCurrentGlobal;
			outBest.cost = currentCost;
			outBest.switched = false;

			if (!forceImmediateSwitch && clip.isStart && qCtx.cruisingForward &&
			    clampedF < MotionMatcher::StartExitFrame(clip, query) && MotionMatcher::StraightStart(clip, query)) {
				return true;
			}
			return outBestCost <= 0.0f || (!forceImmediateSwitch && clip.isStop &&
				clip.stopStyle != StopStyle::kForward && !qCtx.activelyMoving);
		}

		[[nodiscard]] HolsteredSearchGuards BuildHolsteredSearchGuards(
			const MotionDatabase&                  db,
			const QueryFeatures&                   query,
			const MotionMatcher::QueryEvalContext& qCtx,
			const ClipEntry*                       curClipPtr,
			std::int32_t                           currentFrame,
			std::uint32_t                          currentGlobal,
			bool                                   forceImmediateSwitch) noexcept
		{
			HolsteredSearchGuards g{};
			g.currentIsIdle = curClipPtr && (curClipPtr->gait == ClipGait::kIdle);
			g.currentIsStart = curClipPtr && curClipPtr->isStart;
			g.sprintBrake = curClipPtr && curClipPtr->isStop && curClipPtr->gait == ClipGait::kSprint;
			g.curFrameU = static_cast<std::uint32_t>(std::max(0, currentFrame));
			g.currentIsActiveStop =
				curClipPtr && query.desiredSpeedXY < 0.15f &&
				((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || g.curFrameU < MotionMatcher::StopExitFrame(*curClipPtr, query))) ||
				 (curClipPtr->isMicroStep && MotionMatcher::IsMicroStepStillCommitted(*curClipPtr, query, g.curFrameU, /*strafeMode=*/false)));
			g.currentIsTransition = curClipPtr && curClipPtr->isTransition;

			// Once committed into a 180-deg reversal apex (Walk/Run/Sprint_Turn_180), finish the turn
			// cleanly without mid-pivot swapping to another Turn_180 variant or aborting at 0 m/s.
			if (curClipPtr && curClipPtr->IsTurn180() && query.desiredSpeedXY > 0.5f) {
				std::uint32_t lockStart = 0u, lockEnd = 0u;
				MotionMatcher::Turn180LockWindow(*curClipPtr, query, lockStart, lockEnd);
				g.currentIsLockedTurn180 = (g.curFrameU >= lockStart && g.curFrameU <= lockEnd) &&
				                           !MotionMatcher::IsTurn180Cancelled(*curClipPtr, query, g.curFrameU);
			}

			// Prevent same-direction 90-deg turn variant hopping mid-plant while allowing opposite-direction S-turns.
			if (curClipPtr && curClipPtr->IsTurn90() && query.desiredSpeedXY > 0.5f) {
				const std::uint32_t lockEnd = (curClipPtr->gait == ClipGait::kCrouch)
					? 54u
					: ((curClipPtr->gait == ClipGait::kWalk)
						? 50u
						: ((curClipPtr->gait == ClipGait::kSprint) ? 36u : 40u));
				if (g.curFrameU < lockEnd) {
					g.curActiveTurn90Dir = curClipPtr->turnDir;
				}
			}

			// Source loop gait ID (1=Walk, 2=Run, 3=Sprint, 0=non-loop/turn/start/stop).
			g.curLoopGait = curClipPtr ? curClipPtr->LoopGaitId() : 0u;

			// Prevent double-start hopping during a steady launch or same-direction turn.
			if (g.currentIsStart && !forceImmediateSwitch && currentGlobal != UINT32_MAX && currentFrame < 24) {
				const auto& cf = db.frames[currentGlobal];
				const float cTx = cf.trajPosXY[2][0];
				const float cTy = cf.trajPosXY[2][1];
				const float qTx = query.trajPosXY[2][0];
				const float qTy = query.trajPosXY[2][1];
				const float cLen = std::sqrt(cTx * cTx + cTy * cTy);
				const float qLen = std::sqrt(qTx * qTx + qTy * qTy);
				const bool trajAligned = (cLen < 0.08f || qLen < 0.08f) ||
					(((cTx * qTx + cTy * qTy) / (cLen * qLen)) >= 0.45f);
				const bool speedInSync = (query.smoothedSpeedXY >= 0.85f) ||
					(currentFrame < 12) ||
					(cf.rootSpeedXY <= query.smoothedSpeedXY + 1.45f);
				const bool turnDirMatches =
					(curClipPtr->turnDir == 0) ||
					(query.capsuleTurnDir == 0) ||
					(curClipPtr->turnDir == query.capsuleTurnDir);
				const bool angleOk = (curClipPtr->turnDir != 0)
					? turnDirMatches
					: (query.turnAngleRad < 1.35f);
				const bool trajOk = trajAligned || (curClipPtr->turnDir != 0 && turnDirMatches && currentFrame < 14);
				g.lockOtherStarts = trajOk && speedInSync && angleOk;
			}

			// Only rewind an active Start clip back into standstill entry when near-stationary and outrun.
			g.allowSelfStartReset =
				g.currentIsStart && !g.lockOtherStarts && currentGlobal != UINT32_MAX &&
				(query.smoothedSpeedXY < 0.85f) &&
				(db.frames[currentGlobal].rootSpeedXY > query.smoothedSpeedXY + 0.90f);

			const float normSpd = query.actualSpeedXY / std::max(0.30f, query.speedScale);
			g.tapVx = query.trajPosXY[1][0] - query.trajPosXY[0][0];
			g.tapVy = query.trajPosXY[1][1] - query.trajPosXY[0][1];
			g.tapVLen = std::sqrt(g.tapVx * g.tapVx + g.tapVy * g.tapVy);
			g.futureStopDist = std::sqrt(
				query.trajPosXY[4][0] * query.trajPosXY[4][0] +
				query.trajPosXY[4][1] * query.trajPosXY[4][1]);

			// Holstered 0.6m micro-steps fire ONLY when the capsule genuinely still has >= 0.20 m of coast.
			const bool tapQualifiesFromIdle = g.currentIsIdle && (normSpd >= 0.40f) && (g.tapVLen >= 0.10f);
			const bool tapQualifiesFromStart = g.currentIsStart && (g.curFrameU < 22u) && (normSpd >= 0.25f) && (g.tapVLen >= 0.06f);
			g.useMicroStepTap = db.hasMicroStepClips && !qCtx.activelyMoving && !query.isCrouching &&
			                    (tapQualifiesFromIdle || tapQualifiesFromStart) &&
			                    (normSpd <= 2.35f) && (g.futureStopDist >= 0.20f);
			return g;
		}

		[[nodiscard]] bool PassesHolsteredCandidateGuards(
			const ClipEntry&             clip,
			std::size_t                  c,
			std::int32_t                 currentClip,
			std::uint32_t                currentGlobal,
			const ClipEntry*             curClipPtr,
			const QueryFeatures&         query,
			bool                         forceImmediateSwitch,
			const HolsteredSearchGuards& g,
			bool&                        outSelfStartRewind,
			float&                       outMicroStepDirPenalty) noexcept
		{
			outSelfStartRewind = false;
			outMicroStepDirPenalty = 0.0f;
			const bool isCurrent = (static_cast<std::int32_t>(c) == currentClip);

			if (g.currentIsLockedTurn180 && !forceImmediateSwitch && !isCurrent && currentGlobal != UINT32_MAX) {
				return false;
			}
			if (g.curActiveTurn90Dir != 0 && !forceImmediateSwitch &&
			    clip.IsTurn90() && clip.turnDir == g.curActiveTurn90Dir && !isCurrent) {
				return false;
			}
			if (g.curActiveTurn90Dir != 0 && clip.isStart && clip.turnDir == g.curActiveTurn90Dir &&
			    ((query.springStops && !forceImmediateSwitch && !query.inReversal) ||
			     (query.matchPivotTiming && query.desiredFacingDeltaCw * g.curActiveTurn90Dir > 0.0f))) {
				return false;
			}
			if (clip.isTransition && !isCurrent && curClipPtr && g.curLoopGait != clip.transFromGait) {
				return false;
			}
			if (clip.isMicroStep && !isCurrent) {
				if (!g.useMicroStepTap) {
					return false;
				}
				const float dirDot = (g.tapVx * clip.microStepDirX + g.tapVy * clip.microStepDirY) / g.tapVLen;
				if (dirDot < 0.70f) {
					return false;
				}
				outMicroStepDirPenalty = (1.0f - dirDot) * 16.0f;
			}
			if (clip.isStop && !isCurrent && g.useMicroStepTap) {
				return false;
			}
			// Never enter a Stop skid directly out of stationary Idle on a micro-tap / bump.
			if (g.currentIsIdle && clip.isStop && query.actualSpeedXY < 0.85f) {
				return false;
			}
			// Prevent mid-stop clip hopping through braking AND trailing-foot settle.
			if (g.currentIsActiveStop && (!forceImmediateSwitch || MotionMatcher::FullForwardStop(*curClipPtr, query)) &&
			    !isCurrent && (clip.IsStopOrMicroStep() || clip.gait == ClipGait::kIdle)) {
				return false;
			}
			if (g.lockOtherStarts && clip.isStart && !isCurrent) {
				return false;
			}
			// Never let a standstill Start/Reface_Start clip hijack an active Cruise Loop.
			if (g.curLoopGait != 0u && !forceImmediateSwitch && !query.inReversal &&
			    clip.isStart && currentGlobal != UINT32_MAX) {
				return false;
			}
			if (g.currentIsTransition && !forceImmediateSwitch && clip.isTransition && !isCurrent) {
				return false;
			}

			outSelfStartRewind = g.allowSelfStartReset && isCurrent;
			if (!forceImmediateSwitch && !outSelfStartRewind && isCurrent && currentGlobal != UINT32_MAX) {
				return false;
			}
			return true;
		}

		[[nodiscard]] bool ComputeHolsteredEntryWindow(
			const MotionDatabase&                  db,
			const ClipEntry&                       clip,
			bool                                   isCurrent,
			bool                                   selfStartRewind,
			const ClipEntry*                       curClipPtr,
			const QueryFeatures&                   query,
			const MotionMatcher::QueryEvalContext& qCtx,
			const HolsteredSearchGuards&           g,
			const MatchWeights&                    w,
			std::uint32_t&                         outStart,
			std::uint32_t&                         outEnd) noexcept
		{
			MotionMatcher::EntryFrameWindow(clip, isCurrent && !selfStartRewind, w, outStart, outEnd, query.crispStops);
			if (isCurrent) {
				return true;
			}

			// The late turn spends less time approaching its plant, then rotates through the push-off.
			if (query.SprintPlant(clip) && clip.fps > 0.f) {
				const float approach = clip.turnsAfterPlant ? 0.33f : 0.43f;
				const float speed = std::clamp(query.smoothedSpeedXY / Movement::kSprintSpeedMps, 0.0f, 1.0f);
				const float leadSec = g.sprintBrake ? std::lerp(0.15f, approach, speed) : approach;
				const auto lead = static_cast<std::uint32_t>(std::round(clip.fps * leadSec));
				if (clip.apexFrame >= lead) {
					const auto first = clip.apexFrame - lead;
					if (first >= outStart && first < outEnd) {
						outStart = first;
						outEnd = std::min(outEnd, first + 3u);
					}
				}
			}
			// Mover enters the walk reversal near the end of the authored window, just before the support foot plants.
			if (query.springStops && clip.IsTurn180() && clip.gait == ClipGait::kWalk &&
			    clip.hasBakedEntryWindow && outEnd > 3u) {
				outStart = std::max(outStart, outEnd - 3u);
			}
			if (query.springStops && clip.IsTurn180() && clip.gait == ClipGait::kRunTurn &&
			    clip.hasBakedEntryWindow && outEnd > 0u) {
				const auto apex = TurnPhaseMatcher::ApexFrame(db, clip);
				const auto lead = static_cast<std::uint32_t>(std::round(0.30f * clip.fps));
				if (apex > lead) outStart = std::max(outStart, std::min(apex - lead, outEnd - 1u));
			}
			if (clip.isStop && !clip.isMicroStep && query.desiredSpeedXY < 0.15f && query.predictedStopDistM >= 0.0f) {
				const std::uint32_t origStart = outStart;
				const std::uint32_t origEnd = outEnd;
				StopDistanceMatcher::AdjustStopEntryWindowForDistance(
					db, clip, query.predictedStopDistM, MotionMatcher::StopSettleFrame(clip), outStart, outEnd);
				if (MotionMatcher::IsSpringRunStop(clip, query) && query.predictedStopTimeSec > 0.0f &&
				    outEnd > outStart && clip.stopZeroSpeedFrame > 0u) {
					const float remaining = query.predictedStopTimeSec * clip.fps;
					const float zero = static_cast<float>(clip.stopZeroSpeedFrame);
					const auto first = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 1.18f - 0.25f));
					const auto last = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 0.88f + 1.0f));
					outStart = std::clamp(first, outStart, outEnd - 1u);
					outEnd = std::clamp(last + 1u, outStart + 1u, outEnd);
				}
				if (query.crispStops && clip.gait == ClipGait::kWalk && query.predictedStopTimeSec > 0.0f &&
				    outEnd > outStart && clip.stopZeroSpeedFrame > 0u) {
					const float brakeFrames = query.predictedStopTimeSec * clip.fps;
					const float frames = brakeFrames * (qCtx.lightJogStop ? 1.15f : 1.32f);
					if (frames < clip.stopZeroSpeedFrame) {
						const auto first = clip.stopZeroSpeedFrame - static_cast<std::uint32_t>(frames);
						if (qCtx.lightJogStop && origEnd > origStart) {
							const auto last = clip.stopZeroSpeedFrame - static_cast<std::uint32_t>(brakeFrames * 0.88f);
							outStart = std::clamp(first, origStart, origEnd - 1u);
							outEnd = std::clamp(last + 1u, outStart + 1u, origEnd);
						} else {
							outStart = std::clamp(first, outStart, outEnd - 1u);
						}
					}
				}
			}
			MotionMatcher::AdvanceShortStopEntryWindow(db, clip, query, g.futureStopDist, /*strafeMode=*/false, outStart, outEnd);

			// Search the heel strike even if a short capsule brake would otherwise jump past it.
			if (MotionMatcher::FullForwardStop(clip, query) && clip.gait == ClipGait::kWalk && clip.hasBakedEntryWindow) {
				outEnd = clip.entryEndFrame;
				outStart = std::max(clip.entryStartFrame, outEnd - std::min(4u, outEnd));
			}
			if (curClipPtr && MotionMatcher::FullForwardStop(*curClipPtr, query) && clip.gait == ClipGait::kIdle &&
			    !clip.isIdleBreak && clip.frameCount > 7u && !query.isMoving) {
				outStart = 7u;
				outEnd = 8u;
			}
			// Begin forward starts with both feet on the ground. Score both leads before either leg has swung.
			if ((g.currentIsIdle || (curClipPtr && curClipPtr->isStop && curClipPtr->stopStyle == StopStyle::kForward)) &&
			    clip.isStart && clip.turnDir == 0 && !query.inReversal && !query.strafeMode &&
			    (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kRunStart) && outStart == 0u) {
				if (clip.gait == ClipGait::kWalk && curClipPtr->walkLiftFrame &&
				    g.curFrameU < curClipPtr->stopRecoveryFrame && clip.frameCount > 7) {
					const bool leftPlant = (curClipPtr->walkSupport == 0) == (g.curFrameU < curClipPtr->walkLiftFrame);
					const auto& step = db.frames[clip.startFrameIndex + 7];
					if ((leftPlant ? step.contactL : step.contactR) < 0.42f) {
						return false;
					}
				}
				outEnd = 1u;
			}
			if (clip.RefacingStop() && db.frameRemainingYawCcw.size() == db.frames.size()) {
				const bool pushedOff = query.stopFacing.SprintPivot() &&
					query.stopFacing.approachSpeed < 0.f && clip.gait == ClipGait::kRunStop && clip.hasBakedEntryWindow;
				if (pushedOff) {
					outEnd = std::min(clip.frameCount, clip.entryEndFrame);
				} else if ((query.stopFacing.fromTurn || query.crispStops) && clip.hasBakedEntryWindow) {
					outEnd = std::min(outEnd, clip.entryEndFrame);
				}
				const auto* yaw = db.frameRemainingYawCcw.data() + clip.startFrameIndex;
				const float minimum = 0.72f * std::abs(yaw[0]);
				while (outEnd > 1 && std::abs(yaw[outEnd - 1]) < minimum) --outEnd;
				if (outEnd) outStart = pushedOff ? outEnd - 1u : std::min(outStart, outEnd - 1u);
			}
			return true;
		}

		[[nodiscard]] MotionMatcher::ClipScoreParams BuildHolsteredScoreParams(
			const MotionDatabase&                  db,
			const ClipEntry&                       clip,
			bool                                   isCurrent,
			bool                                   selfStartRewind,
			const QueryFeatures&                   query,
			const MotionMatcher::QueryEvalContext& qCtx,
			const HolsteredSearchGuards&           g,
			float                                  microStepDirPenalty,
			const MatchWeights&                    w) noexcept
		{
			const float transitionBias = clip.isTransition ? -0.85f : 0.0f;
			const bool isTurn180Entry = clip.IsTurn180() && !isCurrent;
			const bool isStopEntry = clip.isStop && !isCurrent && (query.desiredSpeedXY < 0.15f);
			const bool isMicroStepEntry = clip.isMicroStep && !isCurrent && (query.desiredSpeedXY < 0.15f);
			const bool isStartEntry = clip.isStart && (!isCurrent || selfStartRewind);
			const bool revEntry = isTurn180Entry && qCtx.sharpRev180;
			const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && (query.desiredSpeedXY < 0.15f) && (query.actualSpeedXY < 0.25f);
			const bool startTrajBoost = isStartEntry && (query.desiredSpeedXY > 0.5f);

			const bool shortOrStartStop = isStopEntry && (g.currentIsStart || query.actualSpeedXY < 1.80f);
			const float tpScale = idlePoseOnly ? 0.0f : (revEntry ? 0.35f : (isStopEntry ? 0.22f : (isMicroStepEntry ? 0.65f : (startTrajBoost ? 1.35f : 1.0f))));
			const bool  useTrajDir = !revEntry && !idlePoseOnly && !isMicroStepEntry;
			const float fpScale = revEntry ? 3.5f : (shortOrStartStop ? 5.5f : (isStopEntry ? 4.2f : (isMicroStepEntry ? 2.2f : 1.0f)));
			const float fvScale = revEntry ? 2.0f : (shortOrStartStop ? 0.60f : (isStopEntry ? 2.2f : (isMicroStepEntry ? 1.5f : 1.0f)));
			const float rsScale = isStopEntry ? 0.20f : (isMicroStepEntry ? 0.50f : 1.0f);
			const float vol = (!isStopEntry && !isStartEntry && !isMicroStepEntry)
				? std::clamp(query.intentVolatility, 0.0f, 1.0f)
				: 0.0f;
			const float farScale3 = 1.0f - 0.35f * vol;
			const float farScale4 = 1.0f - 0.65f * vol;
			const float futDispVolScale = 1.0f - 0.30f * vol;
			const auto* turn = query.matchPivotTiming ? db.TurnChannels(clip) : nullptr;

			float clipBasePenalty = microStepDirPenalty;
			// Favor a sprint plant on the leading foot. Crouched Mover turns consistently start rotating before the foot lands.
			if (revEntry && query.matchPivotTiming && clip.IsTurn180() && clip.apexFrame < clip.frameCount) {
				const auto& plant = db.frames[clip.startFrameIndex + clip.apexFrame];
				if (query.SprintPlant(clip)) {
					const float lead = query.lFootLocal[1] - query.rFootLocal[1];
					const float mismatch = g.sprintBrake ? (clip.turnsAfterPlant ? 0.f : 1.f) :
						Math::Smoothstep(0.0f, 0.18f, lead * (plant.contactR - plant.contactL));
					clipBasePenalty += 24.0f * mismatch;
				} else if (clip.gait == ClipGait::kCrouch && db.hasPrecomputedMeta) {
					const float remaining = std::abs(db.frameRemainingYawCcw[clip.startFrameIndex + clip.apexFrame]);
					clipBasePenalty += 50.0f * Math::Smoothstep(2.65f, 3.f, remaining);
				}
			}
			if (isStopEntry && query.stopFacing.SprintPivot() && clip.RefacingStop() && clip.stopFoot) {
				const auto& stop = query.stopFacing;
				const float stride = (query.rFootLocal[1] - query.lFootLocal[1]) * std::copysign(1.f, stop.turnCw);
				const bool crossing = stop.approachSpeed > 4.7f ? (stop.turnsAfterPlant ? stride > .32f : stride < -.32f) :
					(stop.turnsAfterPlant && stop.approachSpeed > 0.f && stride < .8f &&
					 std::abs(query.rFootLocal[2] - query.lFootLocal[2]) < 0.16f);
				const bool outside = clip.gait == ClipGait::kRunStop && (stop.turnsAfterPlant != crossing);
				const bool opposite = stop.turnCw * clip.stopFoot < 0.f;
				if (outside != opposite) clipBasePenalty += 24.f;
			}
			if (qCtx.lightJogStop && isStopEntry && clip.gait == ClipGait::kWalk &&
			    clip.stopZeroSpeedFrame > 0u && clip.stopZeroSpeedFrame < clip.frameCount) {
				const auto& plant = db.frames[clip.startFrameIndex + clip.stopZeroSpeedFrame];
				const float swing = query.rFootLocal[2] - query.lFootLocal[2];
				if (swing * (plant.contactR - plant.contactL) < 0.0f) {
					const float bias = query.earlyJogStop
						? Math::Smoothstep(0.02f, 0.12f, std::abs(swing))
						: Math::Smoothstep(0.06f, 0.25f, std::abs(swing));
					clipBasePenalty += 8.0f * bias;
				}
			}
			if (revEntry && clip.turnDir != 0 && qCtx.predTurnDir != 0 && clip.turnDir != qCtx.predTurnDir) {
				clipBasePenalty += 8.0f;
			}
			if (query.desiredSpeedXY < 0.15f) {
				if (query.smoothedSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
					clipBasePenalty += w.stationaryNonLoopPenalty;
				} else if (query.smoothedSpeedXY >= 0.45f && clip.isLoop) {
					clipBasePenalty += w.stoppingLoopPenalty;
				}
			} else if (!clip.isLoop) {
				clipBasePenalty += 0.35f;
			}

			MotionMatcher::ClipScoreParams sp{};
			sp.basePlusBias = clipBasePenalty + transitionBias;
			sp.wTp[0] = w.trajPos[0] * tpScale;
			sp.wTp[1] = w.trajPos[1] * tpScale;
			sp.wTp[2] = w.trajPos[2] * tpScale;
			sp.wTp[3] = w.trajPos[3] * farScale3 * tpScale;
			sp.wTp[4] = w.trajPos[4] * farScale4 * tpScale;
			sp.wTd[0] = w.trajDir[0];
			sp.wTd[1] = w.trajDir[1];
			sp.wTd[2] = w.trajDir[2];
			sp.wTd[3] = w.trajDir[3] * farScale3;
			sp.wTd[4] = w.trajDir[4] * farScale4;
			sp.wFd = w.futureDisp * futDispVolScale * tpScale;
			sp.wRs = w.rootSpeed * rsScale;
			sp.wStopDist = query.springStops ? 4.0f * w.stopDist : w.stopDist;
			sp.relativeFeet = turn != nullptr;
			sp.wFp = w.footPos * (turn ? turn->separation : fpScale);
			sp.wFv = w.footVel * (turn ? turn->velocity : fvScale);
			sp.wHv = w.hipsVel;
			sp.useTrajPos = (tpScale > 0.0f);
			sp.useTrajDir = useTrajDir;
			sp.useStopDist =
				isStopEntry && !clip.isMicroStep && query.predictedStopDistM >= 0.0f &&
				clip.stopZeroSpeedFrame > 0u &&
				db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;
			return sp;
		}
	}

	MotionMatcher::QueryEvalContext MotionMatcher::QueryEvalContext::Build(const QueryFeatures& q) noexcept
	{
		QueryEvalContext ctx{};
		const float walkRatio = std::clamp(q.walkClipSpeedMps / 1.69f, 0.35f, 1.50f);
		const float jogRatio = std::clamp(q.jogClipSpeedMps / 3.83f, 0.35f, 1.50f);
		const float walkJogSplit = 2.40f * jogRatio;
		ctx.activelyMoving = (q.isMoving && q.desiredSpeedXY > 0.15f) || (q.desiredSpeedXY > 0.50f * walkRatio);
		ctx.wantsWalk = !q.isCrouching && ctx.activelyMoving && (q.walkMode || q.desiredSpeedXY <= walkJogSplit);
		ctx.wantsJogOrFaster = !q.isCrouching && q.desiredSpeedXY > walkJogSplit && !q.walkMode;
		ctx.wantsSprint = ctx.wantsJogOrFaster && q.sprintHeld;
		// Snappy keeps its short upright brake. A spring stop preserves the running stride.
		const float speed = q.actualSpeedXY / std::max(0.30f, q.speedScale);
		const float jogCeil = q.profileJogSpeedMps + std::lerp(0.65f, 0.15f, Movement::JogSpeedFraction(q.profileJogSpeedMps));
		const float lightJogMin = std::lerp(1.80f, 2.40f, Movement::JogSpeedFraction(q.profileJogSpeedMps));
		if (!ctx.activelyMoving && !q.isCrouching && !q.strafeMode &&
		    (q.stopFacing.SprintPivot() || (!q.brakingFromSprint && !q.sprintHeld && speed < jogCeil))) {
			ctx.stopStyle = q.stopFacing.style;
		}
		ctx.lightJogStop = q.crispStops && !q.springStops && !ctx.activelyMoving && !q.walkMode &&
			ctx.stopStyle == StopStyle::kForward &&
			!q.isCrouching && !q.strafeMode && !q.inReversal && !q.sprintHeld &&
			!q.brakingFromSprint && speed >= lightJogMin && speed < jogCeil &&
			q.predictedStopDistM >= 0.0f && q.predictedStopDistM <= 0.80f &&
			q.predictedStopTimeSec > 0.0f;
		ctx.desiredGait = !ctx.activelyMoving ? 0u : (ctx.wantsWalk ? 1u : (ctx.wantsSprint ? 3u : 2u));
		// A rapid, continuing camera sweep can pass through the cut
		// band for just one search. Let it reach the reversal first.
		const bool sweepingPastCut = q.matchPivotTiming && std::abs(q.camYawRateCw) > 4.0f &&
			q.camYawRateCw * q.desiredFacingDeltaCw > 0.0f &&
			q.turnAngleRad + 0.075f * std::abs(q.camYawRateCw) >= 2.05f;
		ctx.sharpCut90 = !q.inReversal && q.sustainedCut90 && !sweepingPastCut;
		ctx.sharpRev180 = (q.inReversal || q.turnAngleRad >= 2.05f);
		ctx.cruisingForward = ctx.activelyMoving && !q.inReversal && !ctx.sharpCut90 &&
		                      q.turnAngleRad < 1.15f &&
		                      ((ctx.wantsWalk || q.isCrouching)
			                      ? (q.smoothedSpeedXY >= 0.90f * walkRatio)
			                      : (q.smoothedSpeedXY >= 2.3f * jogRatio));
		ctx.sprintSpeedTurn = ctx.wantsSprint && q.actualSpeedXY >= 2.20f;
		ctx.qDispX = q.trajPosXY[3][0] - q.trajPosXY[2][0];
		ctx.qDispY = q.trajPosXY[3][1] - q.trajPosXY[2][1];
		const float predSin = (std::abs(q.trajDirXY[1][0]) > 0.15f)
			? q.trajDirXY[1][0]
			: q.trajDirXY[2][0];
		if (std::abs(predSin) > 0.15f) {
			ctx.predTurnDir = (predSin > 0.0f) ? 1 : -1;
		}
		return ctx;
	}

	bool MotionMatcher::IsClipAllowedForQueryCtx(
		const ClipEntry&        clip,
		const QueryFeatures&    q,
		const QueryEvalContext& ctx,
		bool                    isCurrentClip,
		std::uint32_t           curFrame) noexcept
	{
		if (clip.IsExcludedFromGroundedSearch() || clip.isCrouch != q.isCrouching) {
			return false;
		}
		if (ctx.stopStyle != StopStyle::kForward && !clip.IsStopOrMicroStep()) {
			return false;
		}

		const float normSpd = q.actualSpeedXY / std::max(0.30f, q.speedScale);
		// Leave room for a sprint that has already slowed during release debounce,
		// while keeping ordinary jogs (and brief jog speed spikes) out of Sprint_Stop.
		const float sprintStopMin = q.brakingFromSprint
			? std::lerp(Movement::kJogSpeedMps - 0.15f, 4.20f, Movement::JogSpeedFraction(q.profileJogSpeedMps))
			: std::max(4.50f, q.profileJogSpeedMps + 0.15f);

		const ClipKind kind = clip.Kind();
		if (kind == ClipKind::kGaitTransition) {
			return AllowHolsteredGaitTransition(clip, q, ctx, isCurrentClip, curFrame, normSpd);
		}
		if (!PassesHolsteredGaitGate(clip, q, ctx, isCurrentClip, normSpd, sprintStopMin)) {
			return false;
		}

		switch (kind) {
		case ClipKind::kStandTurn:
			// Standing turns are only entered explicitly from a planted pivot.
			return false;
		case ClipKind::kIdle:
			return !(ctx.activelyMoving || ctx.finishWalkStride || (!isCurrentClip && q.actualSpeedXY >= 0.35f));
		case ClipKind::kLoop:
			return AllowHolsteredLoop(clip, q, ctx, isCurrentClip);
		case ClipKind::kMicroStep:
			return AllowHolsteredMicroStep(clip, q, ctx, isCurrentClip, curFrame, normSpd);
		case ClipKind::kStop:
			return AllowHolsteredStop(clip, q, ctx, isCurrentClip, curFrame, normSpd, sprintStopMin);
		case ClipKind::kTurn:
			return AllowHolsteredTurn(clip, q, ctx, isCurrentClip, curFrame, normSpd);
		case ClipKind::kStart:
			return AllowHolsteredStart(clip, q, ctx, isCurrentClip, curFrame, normSpd);
		default:
			return true;
		}
	}

	bool MotionMatcher::IsClipAllowedForQuery(
		const ClipEntry&     clip,
		const QueryFeatures& q,
		bool                 isCurrentClip,
		std::uint32_t        curFrame) noexcept
	{
		return IsClipAllowedForQueryCtx(clip, q, QueryEvalContext::Build(q), isCurrentClip, curFrame);
	}

	MatchResult MotionMatcher::Search(
		const MotionDatabase& db,
		const QueryFeatures&  query,
		std::int32_t          currentClip,
		std::int32_t          currentFrame,
		bool                  forceImmediateSwitch,
		const MatchWeights&   w) noexcept
	{
		MatchResult best{};
		if (db.Empty()) {
			return best;
		}

		float bestCost = std::numeric_limits<float>::infinity();
		std::uint32_t currentGlobal = UINT32_MAX;
		auto qCtx = QueryEvalContext::Build(query);
		if (!db.hasDirectionalStops) qCtx.stopStyle = StopStyle::kForward;

		const std::size_t numClips = db.clips.size();
		const ClipEntry* curClipPtr =
			(currentClip >= 0 && static_cast<std::size_t>(currentClip) < numClips)
				? &db.clips[static_cast<std::size_t>(currentClip)]
				: nullptr;

		if (curClipPtr) {
			const auto& clip = *curClipPtr;
			const bool walking = clip.isLoop || (clip.isStart && clip.turnDir == 0 &&
				currentFrame >= static_cast<std::int32_t>(detail::kWalkStrideFrame));
			qCtx.finishWalkStride = query.walkMode && !query.isMoving &&
				!query.isCrouching && !query.strafeMode && !query.brakingFromSprint && !query.inReversal &&
				qCtx.stopStyle == StopStyle::kForward && clip.gait == ClipGait::kWalk && walking &&
				!clip.isArcLoop && !clip.isTurn && db.hasWalkStop[0] && db.hasWalkStop[1];

			const auto clampedF = static_cast<std::uint32_t>(
				std::clamp<std::int32_t>(currentFrame, 0, static_cast<std::int32_t>(clip.frameCount) - 1));
			if (TryHoldHolsteredCurrent(db, query, qCtx, clip, currentClip, clampedF, forceImmediateSwitch, w, best)) {
				return best;
			}
			if (EvaluateHolsteredCurrentCost(db, query, qCtx, clip, currentClip, clampedF, forceImmediateSwitch, w,
			                                 currentGlobal, bestCost, best)) {
				return best;
			}
		}

		const HolsteredSearchGuards guards = BuildHolsteredSearchGuards(
			db, query, qCtx, curClipPtr, currentFrame, currentGlobal, forceImmediateSwitch);
		if (guards.currentIsLockedTurn180 && !forceImmediateSwitch && currentGlobal != UINT32_MAX) {
			return best;
		}

		const bool useSimdIndex = db.hasSearchIndex && !db.soaTrajBlocks.empty();
		const std::vector<std::uint16_t>* clipBucket = nullptr;
		if (useSimdIndex) {
			if (query.isCrouching) {
				clipBucket = qCtx.activelyMoving ? &db.holsteredCrouchMovingClips : &db.holsteredCrouchClips;
			} else {
				clipBucket = qCtx.activelyMoving ? &db.holsteredStandMovingClips : &db.holsteredStandClips;
			}
		}
		const QuerySimd4 qSimd = useSimdIndex
			? QuerySimd4::Build(query, qCtx.qDispX, qCtx.qDispY)
			: QuerySimd4{};
		const std::size_t iterCount = clipBucket ? clipBucket->size() : numClips;

		for (std::size_t idx = 0; idx < iterCount; ++idx) {
			const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
			const auto& clip = db.clips[c];
			if (!IsClipAllowedForQueryCtx(clip, query, qCtx, /*isCurrentClip=*/false, 0u)) {
				continue;
			}

			bool selfStartRewind = false;
			float microStepDirPenalty = 0.0f;
			if (!PassesHolsteredCandidateGuards(clip, c, currentClip, currentGlobal, curClipPtr,
			                                    query, forceImmediateSwitch, guards,
			                                    selfStartRewind, microStepDirPenalty)) {
				continue;
			}

			const bool isCurrent = (static_cast<std::int32_t>(c) == currentClip);
			std::uint32_t startInclusive = 0u;
			std::uint32_t endExclusive = 0u;
			if (!ComputeHolsteredEntryWindow(db, clip, isCurrent, selfStartRewind, curClipPtr,
			                                 query, qCtx, guards, w, startInclusive, endExclusive)) {
				continue;
			}

			const ClipScoreParams sp = BuildHolsteredScoreParams(
				db, clip, isCurrent, selfStartRewind, query, qCtx, guards, microStepDirPenalty, w);
			if (useSimdIndex) {
				ScoreClipWindowSimd4(
					db, c, clip, qSimd, sp,
					startInclusive, endExclusive,
					isCurrent, selfStartRewind,
					currentFrame, w.sameClipMinJumpFrames,
					currentGlobal, bestCost, best);
			} else {
				detail::ScoreClipWindowScalar(
					db, c, clip, query, qCtx.qDispX, qCtx.qDispY, sp,
					startInclusive, endExclusive,
					isCurrent, selfStartRewind,
					currentFrame, w.sameClipMinJumpFrames,
					currentGlobal, bestCost, best);
			}
			if (bestCost <= 0.0f) {
				return best;
			}
		}

		return best;
	}
}
