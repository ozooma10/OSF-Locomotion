#include "Matching/MotionMatcherInternal.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace OSF::Locomotion::Matching
{
	namespace
	{
		constexpr float kStrafeWalkCruiseMps = 1.00f;

		[[nodiscard]] bool PassesStrafeMovingGaitGate(
			const ClipEntry&                        clip,
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx) noexcept
		{
			if (q.isCrouching) {
				return true;
			}
			const bool clipIsWalk = (clip.gait == ClipGait::kWalk);
			const bool clipIsSprint = (clip.gait == ClipGait::kSprint);
			const bool clipIsRun = (clip.gait == ClipGait::kRunLoop ||
			                        clip.gait == ClipGait::kRunStart ||
			                        clip.gait == ClipGait::kRunTurn);
			if (ctx.wantsSprint && !clipIsSprint) return false;
			if (ctx.wantsWalk && !clipIsWalk) return false;
			if (ctx.wantsRun && !clipIsRun) return false;
			return true;
		}

		[[nodiscard]] bool AllowStrafeStandTurn(
			const ClipEntry&                        clip,
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx,
			bool                                    isCurrentClip,
			std::uint32_t                           curFrame) noexcept
		{
			if (ctx.activelyMoving || q.actualSpeedXY >= 0.35f) {
				return false;
			}
			if (isCurrentClip) {
				const std::uint32_t settleF = (clip.standTurnSettleFrame > 0u)
					? static_cast<std::uint32_t>(clip.standTurnSettleFrame)
					: 24u;
				return curFrame < settleF;
			}
			if (std::abs(q.turnInPlaceDeltaCw) < 0.45f) {
				return false;
			}
			if (clip.turnDir != 0 && clip.turnDir != ctx.wantTurnDir) {
				return false;
			}
			return true;
		}

		[[nodiscard]] bool AllowStrafeGaitTransition(
			const ClipEntry&                        clip,
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx,
			bool                                    isCurrentClip,
			std::uint32_t                           curFrame) noexcept
		{
			if (q.isCrouching || !ctx.activelyMoving || q.strafeReversal || q.strafeCut90 || q.moveLocalY <= 0.35f) {
				return false;
			}
			if (clip.transToGait != ctx.desiredGait) {
				return false;
			}
			std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
			MotionMatcher::TransitionWindow(clip, tStart, tEnd, tExit);
			if (isCurrentClip) {
				return curFrame < tExit;
			}
			if (clip.transFromGait == 1) {
				return q.actualSpeedXY >= 0.70f && q.actualSpeedXY < 2.60f;
			}
			const float sprintTransSplit = std::min(5.35f, 0.5f * (q.profileJogSpeedMps + q.profileSprintSpeedMps));
			if (clip.transFromGait == 2) {
				return q.actualSpeedXY >= 2.60f && q.actualSpeedXY < sprintTransSplit;
			}
			if (clip.transFromGait == 3) {
				return q.actualSpeedXY >= sprintTransSplit;
			}
			return false;
		}

		[[nodiscard]] bool AllowStrafeMicroStep(
			const ClipEntry&                        clip,
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx,
			bool                                    isCurrentClip,
			std::uint32_t                           curFrame) noexcept
		{
			if (ctx.activelyMoving || q.isCrouching) {
				return false;
			}
			if (isCurrentClip) {
				return MotionMatcher::IsMicroStepStillCommitted(clip, q, curFrame, /*strafeMode=*/true);
			}
			return q.actualSpeedXY >= 0.28f && q.actualSpeedXY <= 2.35f;
		}

		[[nodiscard]] bool AllowStrafeStop(
			const ClipEntry&                        clip,
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx,
			bool                                    isCurrentClip,
			std::uint32_t                           curFrame) noexcept
		{
			if (ctx.activelyMoving) {
				return false;
			}
			if (isCurrentClip && q.actualSpeedXY < 0.12f && curFrame >= MotionMatcher::StrafeStopSettleFrame(clip)) {
				return false;
			}
			if (!isCurrentClip) {
				if (q.actualSpeedXY < 0.30f) {
					return false;
				}
				if (!q.isCrouching) {
					if (clip.gait == ClipGait::kSprint && q.actualSpeedXY < 4.60f) return false;
					if (clip.gait != ClipGait::kSprint && q.actualSpeedXY >= 4.60f) return false;
					if (clip.gait == ClipGait::kRunStop && q.actualSpeedXY < 2.25f) return false;
					if (clip.gait == ClipGait::kWalk && q.actualSpeedXY >= 2.25f) return false;
				}
			}
			return true;
		}

		[[nodiscard]] bool AllowStrafeStart(
			const QueryFeatures&                    q,
			const MotionMatcher::StrafeEvalContext& ctx,
			bool                                    isCurrentClip,
			std::uint32_t                           curFrame) noexcept
		{
			if (!isCurrentClip) {
				const bool slowGait = q.isCrouching || ctx.wantsWalk;
				// Below Starfield's armed walk of 1.09 m/s, or changing direction would step off from a stand.
				const float maxStartSpd = slowGait ? 0.90f * ctx.slowPace : (ctx.wantsSprint ? 2.50f : 2.00f);
				const bool yieldToPivot = q.strafeReversal && ctx.hasPivotForGait;
				const bool yieldToBoxCut = q.strafeCut90 && ctx.hasBoxCutForGait;
				return !(yieldToPivot || yieldToBoxCut || q.actualSpeedXY >= maxStartSpd);
			}
			const std::uint32_t startExit = (q.isCrouching || ctx.wantsWalk) ? 18u : 22u;
			const float cruiseSpd = (q.isCrouching || ctx.wantsWalk) ? kStrafeWalkCruiseMps * ctx.slowPace : (ctx.wantsSprint ? 4.20f : 2.35f);
			return !(curFrame >= startExit && q.actualSpeedXY >= cruiseSpd);
		}

		[[nodiscard]] float ScoreStrafeCurrentFrame(
			const MmdbFrame&                        cand,
			const ClipEntry&                        clip,
			const QueryFeatures&                    query,
			const MotionMatcher::StrafeEvalContext& sCtx,
			float                                   qDispX,
			float                                   qDispY,
			const MatchWeights&                     w) noexcept
		{
			const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && !sCtx.activelyMoving &&
			                          !sCtx.stationaryTurn && (query.actualSpeedXY < 0.25f);
			const float tpScale = idlePoseOnly ? 0.0f : 1.15f;
			const float tdScale = sCtx.stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);

			float cost = 0.0f;
			if (tpScale > 0.0f) {
				float tp = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float px = cand.trajPosXY[i][0] - query.trajPosXY[i][0];
					const float py = cand.trajPosXY[i][1] - query.trajPosXY[i][1];
					tp += w.trajPos[i] * (px * px + py * py);
				}
				const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - qDispX;
				const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - qDispY;
				tp += w.futureDisp * (ddx * ddx + ddy * ddy);
				cost += tp * tpScale;
			}
			if (tdScale > 0.0f) {
				float td = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float dx = cand.trajDirXY[i][0] - query.trajDirXY[i][0];
					const float dy = cand.trajDirXY[i][1] - query.trajDirXY[i][1];
					td += w.trajDir[i] * (dx * dx + dy * dy);
				}
				cost += td * tdScale;
			}
			const float spdErr = cand.rootSpeedXY - query.smoothedSpeedXY;
			cost += w.rootSpeed * (spdErr * spdErr);
			cost += w.footPos * detail::FootPositionError(cand, query, false);
			cost += w.footVel * (detail::DistanceSquared(cand.lFootVel, query.lFootVel) + detail::DistanceSquared(cand.rFootVel, query.rFootVel));
			cost += w.hipsVel * detail::DistanceSquared(cand.hipsVel, query.hipsVel);

			if (!sCtx.activelyMoving) {
				if (!sCtx.stationaryTurn && query.actualSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
					cost += w.stationaryNonLoopPenalty;
				} else if (query.actualSpeedXY >= 0.45f && clip.isLoop) {
					cost += w.stoppingLoopPenalty;
				}
			} else if (!clip.isLoop && !clip.IsStrafePivotOrCut() && !clip.isStart && !clip.isTransition) {
				cost += 0.35f;
			}
			return cost;
		}

		struct StrafeSearchGuards
		{
			bool         currentIsIdle = false;
			bool         currentIsActiveStop = false;
			bool         holdActiveStandTurn = false;
			bool         holdActivePivot = false;
			std::uint8_t curLoopGait = 0u;
			float        futureStopDist = 0.0f;
			bool         useMicroStepTap = false;
			float        tapVx = 0.0f;
			float        tapVy = 0.0f;
			float        invTapVLen = 0.0f;
		};

		[[nodiscard]] StrafeSearchGuards BuildStrafeSearchGuards(
			const MotionDatabase&                   db,
			const QueryFeatures&                    query,
			const MotionMatcher::StrafeEvalContext& sCtx,
			const ClipEntry*                        curClipPtr,
			std::int32_t                            currentFrame,
			std::uint32_t                           currentGlobal,
			bool                                    forceImmediateSwitch) noexcept
		{
			StrafeSearchGuards g{};
			g.currentIsIdle = curClipPtr && (curClipPtr->gait == ClipGait::kIdle);
			const std::uint32_t curFrameU = static_cast<std::uint32_t>(std::max(0, currentFrame));
			g.currentIsActiveStop =
				curClipPtr && !sCtx.activelyMoving &&
				((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || curFrameU < MotionMatcher::StrafeStopSettleFrame(*curClipPtr))) ||
				 (curClipPtr->isMicroStep && MotionMatcher::IsMicroStepStillCommitted(*curClipPtr, query, curFrameU, /*strafeMode=*/true)));

			const std::uint32_t curStandTurnSettle = (curClipPtr && curClipPtr->isStandTurn)
				? (curClipPtr->standTurnSettleFrame > 0u ? static_cast<std::uint32_t>(curClipPtr->standTurnSettleFrame) : 24u)
				: 0u;
			const bool currentIsActiveStandTurn =
				curClipPtr && curClipPtr->isStandTurn && !sCtx.activelyMoving && curFrameU < curStandTurnSettle;
			const bool standTurnReversed =
				currentIsActiveStandTurn &&
				(std::abs(query.camErrCw) >= 0.66f) &&
				(curClipPtr->turnDir != 0) &&
				(((query.camErrCw > 0.0f) ? 1 : -1) != curClipPtr->turnDir);
			g.holdActiveStandTurn = currentIsActiveStandTurn && !forceImmediateSwitch && !standTurnReversed && currentGlobal != UINT32_MAX;

			const bool currentIsActivePivot =
				curClipPtr && curClipPtr->IsStrafePivotOrCut() && sCtx.activelyMoving &&
				curFrameU < MotionMatcher::StrafePivotExitFrame(*curClipPtr);
			if (currentIsActivePivot && currentGlobal != UINT32_MAX) {
				const auto& cf = db.frames[currentGlobal];
				const float cExX = cf.trajPosXY[4][0] - cf.trajPosXY[3][0];
				const float cExY = cf.trajPosXY[4][1] - cf.trajPosXY[3][1];
				const float cExLen = std::sqrt(cExX * cExX + cExY * cExY);
				bool activePivotOpposesInput = false;
				if (cExLen > 0.10f) {
					const float dot = (cExX * query.moveLocalX + cExY * query.moveLocalY) / cExLen;
					activePivotOpposesInput = (dot < -0.25f);
				}
				g.holdActivePivot = !forceImmediateSwitch && !activePivotOpposesInput;
			}

			g.curLoopGait = curClipPtr ? curClipPtr->LoopGaitId() : 0u;

			const bool curFromStandOrStart = !curClipPtr || g.currentIsIdle || curClipPtr->isStart;
			g.futureStopDist = std::sqrt(
				query.trajPosXY[4][0] * query.trajPosXY[4][0] +
				query.trajPosXY[4][1] * query.trajPosXY[4][1]);
			// Only enter a 0.6m Avoidance micro-step when the capsule still has >= 0.20 m of coast.
			g.useMicroStepTap = db.hasMicroStepClips && !sCtx.activelyMoving && !query.isCrouching &&
			                    curFromStandOrStart &&
			                    query.actualSpeedXY >= 0.28f && query.actualSpeedXY <= 2.35f &&
			                    g.futureStopDist >= 0.20f;
			if (g.useMicroStepTap) {
				g.tapVx = query.trajPosXY[1][0] - query.trajPosXY[0][0];
				g.tapVy = query.trajPosXY[1][1] - query.trajPosXY[0][1];
				const float tapVLen = std::sqrt(g.tapVx * g.tapVx + g.tapVy * g.tapVy);
				if (tapVLen > 0.02f) {
					g.invTapVLen = 1.0f / tapVLen;
				}
			}
			return g;
		}

		[[nodiscard]] bool PassesStrafeCandidateGuards(
			const ClipEntry&          clip,
			bool                      isCurrent,
			std::uint32_t             currentGlobal,
			const ClipEntry*          curClipPtr,
			const QueryFeatures&      query,
			bool                      forceImmediateSwitch,
			const StrafeSearchGuards& g,
			float&                    outMicroStepDirPenalty) noexcept
		{
			outMicroStepDirPenalty = 0.0f;
			if (clip.isTransition && !isCurrent && curClipPtr && g.curLoopGait != clip.transFromGait) {
				return false;
			}
			if (clip.isMicroStep && !isCurrent) {
				if (!g.useMicroStepTap) {
					return false;
				}
				// Match exact 8-way tap velocity direction via (traj[+0.2s] - traj[-0.2s]).
				if (g.invTapVLen > 0.0f) {
					const float dirDot = (g.tapVx * clip.microStepDirX + g.tapVy * clip.microStepDirY) * g.invTapVLen;
					if (dirDot < 0.70f) {
						return false;
					}
					outMicroStepDirPenalty = (1.0f - dirDot) * 16.0f;
				}
			}
			if (clip.isStop && !isCurrent && g.useMicroStepTap) {
				return false;
			}
			if (g.currentIsIdle && clip.isStop && query.actualSpeedXY < 0.70f) {
				return false;
			}
			if (g.currentIsActiveStop && !forceImmediateSwitch && !isCurrent &&
			    (clip.IsStopOrMicroStep() || clip.gait == ClipGait::kIdle)) {
				return false;
			}
			if (!forceImmediateSwitch && isCurrent && currentGlobal != UINT32_MAX) {
				return false;
			}
			return true;
		}

		[[nodiscard]] MotionMatcher::ClipScoreParams BuildStrafeScoreParams(
			const MotionDatabase&                   db,
			const ClipEntry&                        clip,
			bool                                    isCurrent,
			const QueryFeatures&                    query,
			const MotionMatcher::StrafeEvalContext& sCtx,
			float                                   microStepDirPenalty,
			const MatchWeights&                     w) noexcept
		{
			const bool isEntry = !isCurrent;
			float clipBias = 0.0f;
			if (clip.isPivot && query.strafeReversal && isEntry) {
				clipBias = -1.60f;
			} else if (clip.isBoxCut && query.strafeCut90 && isEntry) {
				clipBias = -1.25f;
			} else if (clip.isTransition && isEntry) {
				clipBias = -0.85f;
			}
			clipBias += microStepDirPenalty;

			const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && !sCtx.activelyMoving &&
			                          !sCtx.stationaryTurn && (query.actualSpeedXY < 0.25f);
			const bool isCutOrPivotEntry = clip.IsStrafePivotOrCut() && isEntry;
			const bool isStopLikeEntry = clip.IsStopOrMicroStep() && isEntry;
			const float tpScale = idlePoseOnly ? 0.0f : (isCutOrPivotEntry ? 0.90f : (isStopLikeEntry ? 0.65f : 1.15f));
			const float tdScale = sCtx.stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);
			const float fpScale = (isCutOrPivotEntry || isStopLikeEntry) ? 2.2f : 1.0f;

			float clipBasePenalty = 0.0f;
			if (!sCtx.activelyMoving) {
				if (!sCtx.stationaryTurn && query.actualSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
					clipBasePenalty = w.stationaryNonLoopPenalty;
				} else if (query.actualSpeedXY >= 0.45f && clip.isLoop) {
					clipBasePenalty = w.stoppingLoopPenalty;
				}
			} else if (!clip.isLoop && !clip.IsStrafePivotOrCut() && !clip.isStart && !clip.isTransition) {
				clipBasePenalty = 0.35f;
			}

			MotionMatcher::ClipScoreParams sp{};
			sp.basePlusBias = clipBasePenalty + clipBias;
			for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
				sp.wTp[i] = w.trajPos[i] * tpScale;
				sp.wTd[i] = w.trajDir[i] * tdScale;
			}
			sp.wFd = w.futureDisp * tpScale;
			sp.wRs = w.rootSpeed;
			sp.wStopDist = w.strafeStopDist;
			sp.wFp = w.footPos * fpScale;
			sp.wFv = w.footVel;
			sp.wHv = w.hipsVel;
			sp.useTrajPos = (tpScale > 0.0f);
			sp.useTrajDir = (tdScale > 0.0f);
			sp.useStopDist =
				clip.isStop && !clip.isMicroStep && isEntry &&
				query.predictedStopDistM >= 0.0f && clip.stopZeroSpeedFrame > 0u &&
				db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;
			return sp;
		}
	}

	MotionMatcher::StrafeEvalContext MotionMatcher::StrafeEvalContext::Build(
		const QueryFeatures&  q,
		const MotionDatabase* db) noexcept
	{
		StrafeEvalContext ctx{};
		ctx.activelyMoving = q.isMoving && (q.desiredSpeedXY > 0.15f);
		ctx.wantsSprint = !q.isCrouching && ctx.activelyMoving && q.sprintHeld && (q.moveLocalY > 0.25f);
		ctx.wantsWalk = !q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint &&
		                (q.walkMode || q.desiredSpeedXY <= 2.35f);
		ctx.wantsRun = !q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint && !ctx.wantsWalk;
		if (q.strafePaceMps > 0.0f) {
			// Starfield's armed walk of 1.09 m/s keeps the full limits.
			ctx.slowPace = std::min(1.0f, 0.92f * q.strafePaceMps / kStrafeWalkCruiseMps);
		}
		ctx.desiredGait = !ctx.activelyMoving ? 0u : (ctx.wantsWalk ? 1u : (ctx.wantsSprint ? 3u : 2u));
		ctx.stationaryTurn = !ctx.activelyMoving && (q.actualSpeedXY < 0.30f) &&
		                     (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
		ctx.wantTurnDir = (q.turnInPlaceDeltaCw > 0.0f) ? 1 : -1;
		const std::size_t capIdx = q.isCrouching ? 0u : static_cast<std::size_t>(ctx.desiredGait);
		if (db && db->hasSearchIndex && capIdx < 4u) {
			ctx.hasBoxCutForGait = db->hasStrafeBoxCutByGait[capIdx];
			ctx.hasPivotForGait = db->hasStrafePivotByGait[capIdx];
		} else if (db && !db->clips.empty() && capIdx < 4u) {
			bool foundBox = false;
			bool foundPivot = false;
			for (const auto& c : db->clips) {
				if (c.isCrouch != q.isCrouching) continue;
				if (!PassesStrafeMovingGaitGate(c, q, ctx)) continue;
				if (c.isBoxCut) foundBox = true;
				if (c.isPivot)  foundPivot = true;
			}
			ctx.hasBoxCutForGait = foundBox;
			ctx.hasPivotForGait = foundPivot;
		} else {
			// Standalone fallback without DB handle: GASP Combat Sprint has no BoxCut/Pivot clips.
			ctx.hasBoxCutForGait = !ctx.wantsSprint;
			ctx.hasPivotForGait = !ctx.wantsSprint;
		}
		return ctx;
	}

	bool MotionMatcher::IsClipAllowedForStrafeCtx(
		const ClipEntry&         clip,
		const QueryFeatures&     q,
		const StrafeEvalContext& ctx,
		bool                     isCurrentClip,
		std::uint32_t            curFrame) noexcept
	{
		if (clip.IsExcludedFromGroundedSearch() || clip.isArcLoop || clip.isTurn) {
			return false;
		}
		if (clip.isCrouch != q.isCrouching) {
			return false;
		}
		if (q.loopsOnly && !clip.PlaysInFirstPerson()) {
			return false;
		}

		const ClipKind kind = clip.Kind();
		switch (kind) {
		case ClipKind::kStandTurn:
			return AllowStrafeStandTurn(clip, q, ctx, isCurrentClip, curFrame);
		case ClipKind::kIdle:
			return !(ctx.activelyMoving || (!isCurrentClip && !q.loopsOnly && q.actualSpeedXY >= 0.35f));
		case ClipKind::kGaitTransition:
			return AllowStrafeGaitTransition(clip, q, ctx, isCurrentClip, curFrame);
		case ClipKind::kMicroStep:
			return AllowStrafeMicroStep(clip, q, ctx, isCurrentClip, curFrame);
		case ClipKind::kStop:
			return AllowStrafeStop(clip, q, ctx, isCurrentClip, curFrame);
		default:
			break;
		}

		// Remaining clip types (Loops, Starts, Pivots, BoxCuts) require active movement input and gait match.
		if (!ctx.activelyMoving || !PassesStrafeMovingGaitGate(clip, q, ctx)) {
			return false;
		}

		switch (kind) {
		case ClipKind::kPivot: {
			if (isCurrentClip) return curFrame < StrafePivotExitFrame(clip);
			const float minPivotSpd = (q.isCrouching || ctx.wantsWalk) ? 1.05f : 1.45f;
			return q.strafeReversal && (q.actualSpeedXY >= minPivotSpd);
		}
		case ClipKind::kBoxCut: {
			if (isCurrentClip) return curFrame < StrafePivotExitFrame(clip);
			const float minCutSpd = (q.isCrouching || ctx.wantsWalk) ? 1.00f : 1.45f;
			return q.strafeCut90 && (q.actualSpeedXY >= minCutSpd);
		}
		case ClipKind::kStart:
			return AllowStrafeStart(q, ctx, isCurrentClip, curFrame);
		case ClipKind::kLoop:
			// Starts normally cover the slow part.
			if (clip.isLoop && !q.loopsOnly) {
				const bool slowGait = q.isCrouching || ctx.wantsWalk;
				const float minLoopSpd = isCurrentClip
					? (slowGait ? 0.35f * ctx.slowPace : (ctx.wantsSprint ? 1.35f : 0.85f))
					: (slowGait ? 0.70f * ctx.slowPace : (ctx.wantsSprint ? 2.00f : 1.50f));
				return q.actualSpeedXY >= minLoopSpd;
			}
			return true;
		default:
			return true;
		}
	}

	bool MotionMatcher::IsClipAllowedForStrafe(
		const ClipEntry&      clip,
		const QueryFeatures&  q,
		bool                  isCurrentClip,
		std::uint32_t         curFrame,
		const MotionDatabase* db) noexcept
	{
		return IsClipAllowedForStrafeCtx(clip, q, StrafeEvalContext::Build(q, db), isCurrentClip, curFrame);
	}

	MatchResult MotionMatcher::SearchStrafe(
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

		const StrafeEvalContext sCtx = StrafeEvalContext::Build(query, &db);
		const float qDispX = query.trajPosXY[3][0] - query.trajPosXY[2][0];
		const float qDispY = query.trajPosXY[3][1] - query.trajPosXY[2][1];

		float bestCost = std::numeric_limits<float>::infinity();
		std::uint32_t currentGlobal = UINT32_MAX;

		const std::size_t numClips = db.clips.size();
		const ClipEntry* curClipPtr =
			(currentClip >= 0 && static_cast<std::size_t>(currentClip) < numClips)
				? &db.clips[static_cast<std::size_t>(currentClip)]
				: nullptr;

		if (curClipPtr) {
			const auto clampedF = static_cast<std::uint32_t>(
				std::clamp<std::int32_t>(currentFrame, 0, static_cast<std::int32_t>(curClipPtr->frameCount) - 1));
			const bool nearEnd = !curClipPtr->isLoop &&
			                     (clampedF + w.nonLoopEndMarginFrames >= curClipPtr->frameCount);
			const bool stillAllowed = IsClipAllowedForStrafeCtx(*curClipPtr, query, sCtx, /*isCurrentClip=*/true, clampedF);
			if (!nearEnd && stillAllowed) {
				currentGlobal = curClipPtr->startFrameIndex + clampedF;
				float curCost = ScoreStrafeCurrentFrame(db.frames[currentGlobal], *curClipPtr, query, sCtx, qDispX, qDispY, w);
				if (!forceImmediateSwitch) {
					float bonus = w.continuationBonus;
					float margin = w.continuationMargin;
					if (curClipPtr->IsStrafePivotOrCut() && sCtx.activelyMoving && clampedF < StrafePivotExitFrame(*curClipPtr)) {
						bonus = 0.55f;
						margin = 2.50f;
					} else if (!sCtx.activelyMoving &&
					           ((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || clampedF < StrafeStopSettleFrame(*curClipPtr))) ||
					            (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, query, clampedF, /*strafeMode=*/true)))) {
						bonus = 0.50f;
						margin = 3.00f;
					} else if (curClipPtr->isStandTurn && !sCtx.activelyMoving) {
						bonus = 0.60f;
						margin = 1.50f;
					}
					curCost = std::max(0.0f, curCost * bonus - margin);
				}
				bestCost = curCost;
				best.clipIndex = static_cast<std::uint16_t>(currentClip);
				best.localFrame = static_cast<std::uint16_t>(clampedF);
				best.globalFrame = currentGlobal;
				best.cost = curCost;
				best.switched = false;
				if (bestCost <= 0.0f) {
					return best;
				}
			}
		}

		const StrafeSearchGuards guards = BuildStrafeSearchGuards(
			db, query, sCtx, curClipPtr, currentFrame, currentGlobal, forceImmediateSwitch);
		if (guards.holdActiveStandTurn || guards.holdActivePivot) {
			return best;
		}

		const bool useSimdIndex = db.hasSearchIndex && !db.soaTrajBlocks.empty();
		const std::vector<std::uint16_t>* clipBucket = nullptr;
		if (useSimdIndex) {
			if (query.isCrouching) {
				clipBucket = sCtx.activelyMoving ? &db.strafeCrouchMovingClips : &db.strafeCrouchIdleStopClips;
			} else if (!sCtx.activelyMoving) {
				clipBucket = &db.strafeStandIdleStopClips;
			} else {
				clipBucket = &db.strafeStandMovingByGait[sCtx.desiredGait];
			}
		}
		const QuerySimd4 qSimd = useSimdIndex
			? QuerySimd4::Build(query, qDispX, qDispY)
			: QuerySimd4{};
		const std::size_t iterCount = clipBucket ? clipBucket->size() : numClips;

		for (std::size_t idx = 0; idx < iterCount; ++idx) {
			const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
			const auto& clip = db.clips[c];
			if (!IsClipAllowedForStrafeCtx(clip, query, sCtx, /*isCurrentClip=*/false, 0u)) {
				continue;
			}

			const bool isCurrent = (static_cast<std::int32_t>(c) == currentClip);
			float microStepDirPenalty = 0.0f;
			if (!PassesStrafeCandidateGuards(clip, isCurrent, currentGlobal, curClipPtr,
			                                 query, forceImmediateSwitch, guards, microStepDirPenalty)) {
				continue;
			}

			std::uint32_t startInclusive = 0u;
			std::uint32_t endExclusive = 0u;
			StrafeEntryFrameWindow(clip, isCurrent, w, startInclusive, endExclusive);
			if (!isCurrent) {
				if (clip.isStop && !clip.isMicroStep && !sCtx.activelyMoving && query.predictedStopDistM >= 0.0f) {
					StopDistanceMatcher::AdjustStopEntryWindowForDistance(
						db, clip, query.predictedStopDistM, StrafeStopSettleFrame(clip), startInclusive, endExclusive);
				}
				AdvanceShortStopEntryWindow(db, clip, query, guards.futureStopDist, /*strafeMode=*/true, startInclusive, endExclusive);
			}

			const ClipScoreParams sp = BuildStrafeScoreParams(db, clip, isCurrent, query, sCtx, microStepDirPenalty, w);
			if (useSimdIndex) {
				ScoreClipWindowSimd4(
					db, c, clip, qSimd, sp,
					startInclusive, endExclusive,
					isCurrent, /*selfStartRewind=*/false,
					currentFrame, w.sameClipMinJumpFrames,
					currentGlobal, bestCost, best);
			} else {
				detail::ScoreClipWindowScalar(
					db, c, clip, query, qDispX, qDispY, sp,
					startInclusive, endExclusive,
					isCurrent, /*selfStartRewind=*/false,
					currentFrame, w.sameClipMinJumpFrames,
					currentGlobal, bestCost, best);
			}
			if (bestCost <= 0.0f) {
				return best;
			}
		}

		// Safety net: if a moving strafe query ever yields 0 eligible clips in its primary bucket
		// (e.g. a custom or partial DB), fall back to gait-matched Loops/Starts instead of returning
		// uninitialized clip 0 (standing idle).
		if (!std::isfinite(bestCost) && sCtx.activelyMoving) {
			for (std::size_t idx = 0; idx < iterCount; ++idx) {
				const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
				const auto& clip = db.clips[c];
				if (clip.IsExcludedFromGroundedSearch() || clip.isArcLoop ||
				    clip.isTurn || clip.IsStopOrMicroStep() || clip.isStandTurn ||
				    clip.gait == ClipGait::kIdle || clip.isCrouch != query.isCrouching) {
					continue;
				}
				if (!clip.isLoop && !clip.isStart) {
					continue;
				}
				if (!PassesStrafeMovingGaitGate(clip, query, sCtx)) {
					continue;
				}
				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = 0u;
				StrafeEntryFrameWindow(clip, /*isCurrentClip=*/false, w, startInclusive, endExclusive);
				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					const std::uint32_t gf = clip.startFrameIndex + f;
					const float cost = ScoreStrafeCurrentFrame(db.frames[gf], clip, query, sCtx, qDispX, qDispY, w);
					if (cost < bestCost) {
						bestCost = cost;
						best.clipIndex = static_cast<std::uint16_t>(c);
						best.localFrame = static_cast<std::uint16_t>(f);
						best.globalFrame = gf;
						best.cost = cost;
						best.switched = (gf != currentGlobal);
					}
				}
			}
		}

		return best;
	}
}
