#include "Matching/MotionMatcherInternal.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Matching
{
	std::uint32_t MotionMatcher::StopSettleFrame(const ClipEntry& clip) noexcept
	{
		if (clip.isMicroStep) {
			return (clip.microStepSettleFrame > 0u)
				? static_cast<std::uint32_t>(clip.microStepSettleFrame)
				: 24u;
		}
		if (clip.gait == ClipGait::kCrouch) return 96u;  // Crouch_Stop_F hits 0 m/s @ f=70, settles pelZ=0.43m @ f=95
		if (clip.stopSettleFrame > 0u) return static_cast<std::uint32_t>(clip.stopSettleFrame);
		if (clip.gait == ClipGait::kWalk) return 60u;
		if (clip.gait == ClipGait::kSprint) return 60u;
		return 62u;
	}

	bool MotionMatcher::IsSpringRunStop(const ClipEntry& clip, const QueryFeatures& query) noexcept
	{
		return query.springStops && !query.strafeMode && clip.isStop && clip.gait == ClipGait::kRunStop;
	}

	bool MotionMatcher::FullForwardStop(const ClipEntry& clip, const QueryFeatures& query) noexcept
	{
		return clip.isStop && !clip.isMicroStep && !query.strafeMode && clip.stopStyle == StopStyle::kForward &&
			((clip.gait == ClipGait::kWalk && (query.walkMode || query.walkSupport >= 0)) || IsSpringRunStop(clip, query));
	}

	std::uint32_t MotionMatcher::StopExitFrame(const ClipEntry& clip, const QueryFeatures& query) noexcept
	{
		const auto settle = StopSettleFrame(clip);
		if (!FullForwardStop(clip, query) || clip.fps <= 0.0f) return settle;
		const auto tail = 1u + static_cast<std::uint32_t>(std::lround(0.70f * clip.fps));
		return clip.frameCount > tail ? std::max(settle, clip.frameCount - tail) : settle;
	}

	float MotionMatcher::StopPlayRate(
		const MotionDatabase& db,
		const ClipEntry&      clip,
		float                 time,
		float                 dt,
		const QueryFeatures&  q,
		bool                  combat,
		bool                  sprintBrake) noexcept
	{
		if (!combat && clip.RefacingStop() && (sprintBrake || q.stopFacing.SprintPivot()) &&
		    std::abs(q.speedScale - 1.0f) < 0.01f) {
			return 1.f;
		}
		if (!combat && FullForwardStop(clip, q) && std::abs(q.speedScale - 1.0f) < 0.01f &&
		    (clip.gait == ClipGait::kWalk || time * clip.fps >= clip.stopZeroSpeedFrame)) {
			return 1.0f;
		}
		return StopDistanceMatcher::ComputeCursorPlayRate(
			db, clip, time, dt, q.actualSpeedXY, q.predictedStopDistM, q.speedScale,
			q.crispStops, combat, q.predictedStopTimeSec, q.profileWalkSpeedMps).playRate;
	}

	bool MotionMatcher::StraightStart(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		return clip.isStart && clip.turnDir == 0 && !q.isCrouching && !q.strafeMode && !q.sprintHeld &&
			!q.inReversal && !q.isCircling && q.turnAngleRad < 0.20f && !q.sustainedCurveDir && !q.slopeState &&
			((q.walkMode && clip.gait == ClipGait::kWalk) || (!q.walkMode && clip.gait == ClipGait::kRunStart));
	}

	std::uint32_t MotionMatcher::StartExitFrame(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		// Hand off to the loop near frames 83 to 85 for walks and frame 67
		// for jogs. A release can interrupt any frame.
		if (StraightStart(clip, q) && clip.fps > 0.0f) {
			const auto tail = 1u + static_cast<std::uint32_t>(std::lround(0.75f * clip.fps));
			if (clip.frameCount > tail) return clip.frameCount - tail;
		}
		return (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch) ? detail::kWalkStrideFrame : 24u;
	}

	float MotionMatcher::TurnEntryBlendSec(const ClipEntry& clip, const QueryFeatures& query) noexcept
	{
		if (query.matchPivotTiming) {
			// At sprint speed the stance can arrive before a 300 ms
			// crossfade finishes. Leave time for the boot to take weight.
			if (clip.isTurn180 && (clip.gait == ClipGait::kSprint ||
			    query.actualSpeedXY > (query.profileJogSpeedMps + 0.25f) * query.speedScale)) {
				return 0.25f;
			}
			return 0.30f;
		}
		// Give the swinging leg time to reach the incoming plant.
		if (clip.gait == ClipGait::kSprint && query.steerSprint) {
			return clip.isTurn180 ? 0.21f : 0.22f;
		}
		return clip.isTurn180 ? 0.17f : 0.14f;
	}

	float MotionMatcher::ScaledBlendSec(
		const ClipEntry&     clip,
		const QueryFeatures& query,
		float                duration,
		float                scale) noexcept
	{
		if (query.stopFacing.SprintPivot() && clip.RefacingStop()) {
			return std::clamp(duration * scale, 0.08f, 0.60f);
		}
		if (clip.isStandTurn && query.stopFacing.SprintPivot()) {
			return std::clamp(0.31f * scale, 0.08f, 0.45f);
		}
		const float limit = clip.isStandTurn ? 0.14f :
			(!query.matchPivotTiming && clip.IsTurn180() ? 0.21f : 0.45f);
		return std::clamp(duration * scale, 0.08f, limit);
	}

	float MotionMatcher::StopEntryBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		// The running and walking brakes take over from the sprint
		// after roughly 13 and 18 ticks respectively at 60 Hz.
		if (q.stopFacing.SprintPivot() && clip.RefacingStop()) {
			return clip.gait == ClipGait::kWalk ? 0.60f : 0.43f;
		}
		if (clip.RefacingStop() && clip.gait == ClipGait::kRunStop) {
			return !q.crispStops ? 0.39f : (q.springStops ? 0.34f : 0.38f);
		}
		if (IsSpringRunStop(clip, q)) return 0.30f;
		const float lightJogMin = std::lerp(1.80f, 2.40f, Movement::JogSpeedFraction(q.profileJogSpeedMps));
		if (clip.gait == ClipGait::kWalk && !clip.isMicroStep && q.crispStops &&
		    !q.walkMode && !q.brakingFromSprint && q.predictedStopTimeSec > 0.0f &&
		    q.predictedStopTimeSec < 0.18f && q.actualSpeedXY >= lightJogMin * q.speedScale) {
			const float descent = -q.hipsVel[2];
			const float blend = 0.22f + 0.04f * Math::Smoothstep(0.0f, 0.9f, descent);
			// A fast jog can still be dropping steeply at the match. Ease that
			// plant without relying on the secondary pelvis dip to mask the jerk.
			if (!q.earlyJogStop) {
				return blend + 0.012f * Movement::JogSpeedFraction(q.profileJogSpeedMps) * Math::Smoothstep(0.8f, 0.9f, descent);
			}
			return blend;
		}
		return 0.25f;
	}

	float MotionMatcher::RootBlendScale(const ClipEntry& clip, const QueryFeatures& query) noexcept
	{
		// Start steering during the approach, leaving the entire
		// crossfade for the legs to carry through to the next stance.
		if (query.matchPivotTiming && clip.isTurn && clip.gait == ClipGait::kRunTurn) {
			return 0.65f;
		}
		return !clip.RefacingStop() && IsSpringRunStop(clip, query) ? 0.80f : 1.0f;
	}

	bool MotionMatcher::IsUprightJogStop(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		return clip.isStop && !clip.isMicroStep && clip.gait == ClipGait::kWalk &&
			q.crispStops && !q.strafeMode && !q.walkMode && q.walkSupport < 0;
	}

	float MotionMatcher::StopToIdleBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		return IsUprightJogStop(clip, q) ? 0.22f : 0.32f;
	}

	bool MotionMatcher::IsMicroStepStillCommitted(
		const ClipEntry&     clip,
		const QueryFeatures& q,
		std::uint32_t        curFrame,
		bool                 strafeMode) noexcept
	{
		const std::uint32_t settleF = strafeMode ? StrafeStopSettleFrame(clip) : StopSettleFrame(clip);
		if (q.actualSpeedXY > 0.12f) {
			return true;
		}
		const std::uint32_t zeroF = clip.microStepZeroSpeedFrame;
		return (curFrame >= zeroF) && (curFrame < settleF);
	}

	void MotionMatcher::TransitionWindow(
		const ClipEntry& clip,
		std::uint32_t&   entryStart,
		std::uint32_t&   entryEnd,
		std::uint32_t&   exitFrame) noexcept
	{
		if (clip.transFromGait == 2 && clip.transToGait == 3) {        // Run -> Sprint
			entryStart = 24u; entryEnd = 40u; exitFrame = 48u;
		} else if (clip.transFromGait == 3 && clip.transToGait == 2) { // Sprint -> Run
			entryStart = 20u; entryEnd = 34u; exitFrame = 42u;
		} else if (clip.transFromGait == 1 && clip.transToGait == 2) { // Walk -> Run
			entryStart = 32u; entryEnd = 43u; exitFrame = 49u;
		} else if (clip.transFromGait == 2 && clip.transToGait == 1) { // Run -> Walk
			entryStart = 26u; entryEnd = 42u; exitFrame = 50u;
		} else if (clip.transFromGait == 1 && clip.transToGait == 3) { // Walk -> Sprint
			entryStart = 36u; entryEnd = 54u; exitFrame = 64u;
		} else {                                                       // Sprint -> Walk
			entryStart = 20u; entryEnd = 52u; exitFrame = 64u;
		}
	}

	std::uint32_t MotionMatcher::TurnExitFrame(const ClipEntry& clip, const QueryFeatures& q) noexcept
	{
		if (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch) {
			return clip.isTurn180 ? 72u : 56u;
		}
		if (clip.gait == ClipGait::kSprint) {
			return clip.isTurn180 ? 54u : 44u;
		}
		const bool sprintExitReady = clip.isTurn180 && q.sprintHeld &&
		                             q.actualSpeedXY >= 3.80f && q.turnAngleRad < 0.45f;
		return (clip.isTurn180 && !sprintExitReady) ? 54u : 44u;
	}

	void MotionMatcher::Turn180LockWindow(
		const ClipEntry&     clip,
		const QueryFeatures& q,
		std::uint32_t&       outStart,
		std::uint32_t&       outEnd) noexcept
	{
		const bool slowTurn = (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch);
		outStart = clip.hasBakedEntryWindow
			? clip.entryStartFrame
			: (slowTurn ? 38u : ((clip.gait == ClipGait::kSprint) ? 17u : 22u));
		if (slowTurn) {
			outEnd = 68u;
		} else if (clip.gait == ClipGait::kSprint) {
			outEnd = 52u;
		} else if (q.sprintHeld && q.actualSpeedXY >= 3.80f && q.turnAngleRad < 0.45f) {
			outEnd = 44u;
		} else {
			outEnd = 54u;
		}
	}

	void MotionMatcher::EntryFrameWindow(
		const ClipEntry&    clip,
		bool                isCurrentClip,
		const MatchWeights& w,
		std::uint32_t&      outStart,
		std::uint32_t&      outEnd,
		bool                crispStops) noexcept
	{
		outStart = 0u;
		outEnd = clip.isLoop
			? clip.frameCount
			: (clip.frameCount > w.nonLoopEntryMarginFrames
				? clip.frameCount - w.nonLoopEntryMarginFrames
				: 1u);
		if (isCurrentClip) {
			return;
		}
		const ClipKind kind = clip.Kind();
		if (kind == ClipKind::kMicroStep) {
			outStart = 0u;
			outEnd = std::min<std::uint32_t>(outEnd, 12u);
			return;
		}
		if (clip.hasBakedEntryWindow && clip.frameCount > 0u) {
			outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
			outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, clip.frameCount);
			if (crispStops && kind == ClipKind::kStop && clip.gait == ClipGait::kWalk &&
			    outEnd > outStart + 6u) {
				// Trim earliest steady-cruise walk prefix and extend slightly into the final
				// braking plant so Natural / brief-tap stops enter directly at the matching
				// remaining travel distance instead of taking an extra 1.7 m/s walk stride at 0 m/s.
				const std::uint32_t origEnd = outEnd;
				outStart = origEnd - 6u;
				outEnd = std::min<std::uint32_t>(clip.frameCount, origEnd + 6u);
			}
			return;
		}

		const auto clampStart = [&](std::uint32_t s) noexcept {
			return std::min<std::uint32_t>(s, outEnd > 0u ? outEnd - 1u : 0u);
		};
		switch (kind) {
		case ClipKind::kStart:
			outEnd = std::min<std::uint32_t>(outEnd, 15u);
			break;
		case ClipKind::kTurn: {
			std::uint32_t turnStart = 22u;
			std::uint32_t turnEnd = clip.isTurn180 ? 34u : 41u;
			if (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch) {
				turnStart = 36u;
				turnEnd = clip.isTurn180 ? 46u : 57u;
			} else if (clip.gait == ClipGait::kSprint) {
				turnStart = clip.isTurn180 ? 17u : 18u;
				turnEnd = clip.isTurn180 ? 31u : 36u;
			}
			outStart = clampStart(turnStart);
			outEnd = std::min<std::uint32_t>(outEnd, turnEnd);
			break;
		}
		case ClipKind::kStop: {
			// Crouch_Stop_F cruises at 1.69 m/s through f=55 and brakes f=58..70 (+18f vs Walk_Stop_F).
			const std::uint32_t stopStart = (clip.gait == ClipGait::kCrouch)
				? 52u
				: ((clip.gait == ClipGait::kWalk)
					? 34u
					: ((clip.gait == ClipGait::kSprint) ? 18u : 22u));
			const std::uint32_t stopEnd = (clip.gait == ClipGait::kCrouch)
				? 72u
				: ((clip.gait == ClipGait::kWalk)
					? 55u
					: ((clip.gait == ClipGait::kSprint) ? 40u : 43u));
			outStart = clampStart(stopStart);
			outEnd = std::min<std::uint32_t>(outEnd, stopEnd);
			break;
		}
		case ClipKind::kGaitTransition: {
			std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
			TransitionWindow(clip, tStart, tEnd, tExit);
			outStart = clampStart(tStart);
			outEnd = std::min<std::uint32_t>(outEnd, tEnd + 1u);
			break;
		}
		default:
			break;
		}
	}

	void MotionMatcher::AdvanceShortStopEntryWindow(
		const MotionDatabase& db,
		const ClipEntry&      clip,
		const QueryFeatures&  q,
		float                 futureStopDist,
		bool                  strafeMode,
		std::uint32_t&        ioStart,
		std::uint32_t&        ioEnd) noexcept
	{
		const bool crouch = q.matchPivotTiming && clip.isCrouch && !strafeMode;
		if (!clip.isStop || clip.isMicroStep || clip.frameCount == 0u ||
		    q.desiredSpeedXY >= 0.15f || futureStopDist >= (crouch ? 0.36f : 0.20f)) {
			return;
		}
		// A crouch brake sheds about one third of its entry speed by
		// the middle of the blend. Avoid entering on a full-speed stride.
		const float maxEntrySpd = std::max(0.30f, q.actualSpeedXY * (crouch ? 0.70f : 1.15f));
		if (maxEntrySpd >= 1.85f) {
			return;
		}
		const std::uint32_t settleF = std::min<std::uint32_t>(
			strafeMode ? StrafeStopSettleFrame(clip) : StopSettleFrame(clip),
			clip.frameCount - 1u);
		if (ioStart >= settleF) {
			return;
		}
		const MmdbFrame* const frames = db.frames.data() + clip.startFrameIndex;
		if (frames[ioStart].rootSpeedXY <= maxEntrySpd) {
			return;
		}
		std::uint32_t matched = ioStart;
		while (matched < settleF && frames[matched].rootSpeedXY > maxEntrySpd) {
			++matched;
		}
		ioStart = std::min<std::uint32_t>(matched, settleF > 0u ? settleF - 1u : 0u);
		ioEnd = std::max<std::uint32_t>(ioEnd, std::min<std::uint32_t>(clip.frameCount, ioStart + 6u));
		if (ioEnd <= ioStart) {
			ioEnd = std::min<std::uint32_t>(clip.frameCount, ioStart + 1u);
		}
	}

	bool MotionMatcher::IsTurn180Cancelled(
		const ClipEntry&     clip,
		const QueryFeatures& q,
		std::uint32_t        curFrame) noexcept
	{
		if (!clip.IsTurn180() || q.desiredSpeedXY <= 0.5f) {
			return false;
		}
		const bool slowTurn = (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch);
		const std::uint32_t postApexStart = slowTurn
			? 50u
			: std::max<std::uint32_t>((clip.gait == ClipGait::kSprint) ? 37u : 36u, clip.apexFrame + 4u);
		if (curFrame >= postApexStart) {
			const bool sameActiveReversal =
				q.inReversal &&
				(q.turnDirHint == 0 || clip.turnDir == 0 || q.turnDirHint == clip.turnDir);
			if (q.turnAngleRad > 1.75f && (!sameActiveReversal || curFrame >= postApexStart + 6u)) {
				return true;
			}
			// On a walk reversal the feet can have pushed off while the
			// visible root is still turning toward the new direction.
			const bool finishingWalkTurn = q.springStops && clip.gait == ClipGait::kWalk &&
				q.trajDirXY[4][0] * clip.turnDir > 0.25f && q.turnAngleRad < 0.70f;
			if (!q.inReversal && q.trajPosXY[2][1] < -0.10f && !finishingWalkTurn) {
				return true;
			}
			// Sustained post-apex wall-block: clip is well past apex trying to sprint away,
			// yet capsule is pinned against a wall/cliff (< 0.20 m/s smoothed, < 0.10 m/s actual).
			if (!q.inReversal && curFrame >= postApexStart + 5u &&
			    q.smoothedSpeedXY < 0.20f && q.actualSpeedXY < 0.10f) {
				return true;
			}
		} else if (curFrame < clip.apexFrame) {
			// Travel can already point into the exit while the body still
			// has most of the turn left. Don't restart from a standing pose.
			if (q.matchPivotTiming && q.desiredFacingDeltaCw * clip.turnDir > 0.70f) {
				return false;
			}
			if (!q.inReversal && q.actualSpeedXY > 0.75f && q.turnAngleRad < 0.70f) {
				return true;
			}
		}
		return false;
	}

	bool MotionMatcher::StopReady(
		QueryFeatures&   q,
		const ClipEntry* current,
		double           neutralSec,
		double           debounceSec,
		float            dt) noexcept
	{
		q.earlyJogStop = false;
		if (neutralSec >= debounceSec || q.stopFacing.ContinuesReversal(current)) return true;

		// Require a second neutral sample, even on a long frame. Keep the
		// full timer when it already spans more than two simulation steps.
		q.earlyJogStop = neutralSec > 0.0 && 2.0 * dt >= debounceSec && neutralSec + 0.5 * dt >= debounceSec &&
			current && current->gait == ClipGait::kRunLoop && !current->isArcLoop &&
			!q.isMoving && QueryEvalContext::Build(q).lightJogStop;
		return q.earlyJogStop;
	}

	float MotionMatcher::InitialBlendElapsed(
		const ClipEntry&     clip,
		const QueryFeatures& q,
		float                dt,
		float                duration) noexcept
	{
		// Center the short brake on the incoming sample without speeding
		// up the rest of the fade. Cap the initial quintic weight at 21%.
		if (q.earlyJogStop && IsUprightJogStop(clip, q)) {
			return std::min(1.5f * dt, duration / 3.0f);
		}
		return std::min(dt, duration * 0.25f);
	}

	std::uint32_t MotionMatcher::StrafeStopSettleFrame(const ClipEntry& clip) noexcept
	{
		if (clip.isMicroStep) {
			return (clip.microStepSettleFrame > 0u)
				? static_cast<std::uint32_t>(clip.microStepSettleFrame)
				: 30u;
		}
		const std::uint32_t endCap = (clip.frameCount > 4u) ? (clip.frameCount - 4u) : clip.frameCount;
		const std::uint32_t base = (clip.apexFrame > 0u) ? clip.apexFrame : 28u;
		return std::min<std::uint32_t>(endCap, base + 22u);
	}

	std::uint32_t MotionMatcher::StrafePivotExitFrame(const ClipEntry& clip) noexcept
	{
		const std::uint32_t endCap = (clip.frameCount > 6u) ? (clip.frameCount - 6u) : clip.frameCount;
		const std::uint32_t base = (clip.apexFrame > 0u) ? clip.apexFrame : 28u;
		return std::min<std::uint32_t>(endCap, base + 18u);
	}

	void MotionMatcher::StrafeEntryFrameWindow(
		const ClipEntry&    clip,
		bool                isCurrentClip,
		const MatchWeights& w,
		std::uint32_t&      outStart,
		std::uint32_t&      outEnd) noexcept
	{
		outStart = 0u;
		outEnd = clip.isLoop
			? clip.frameCount
			: (clip.frameCount > w.nonLoopEntryMarginFrames
				? clip.frameCount - w.nonLoopEntryMarginFrames
				: 1u);
		if (clip.frameCount == 0u) {
			return;
		}
		const ClipKind kind = clip.Kind();
		if (kind == ClipKind::kStandTurn) {
			// Always enter (or re-chain after settle) Stand_Turn / Crouch_Idle_Turn at frame 0
			// (idle stance and full authored yaw). Entering at f=4..5 skipped half of 045's
			// root yaw and popped the feet sideways.
			outStart = 0u;
			outEnd = 1u;
			return;
		}
		if (isCurrentClip) {
			return;
		}

		const auto clampStart = [&](std::uint32_t s) noexcept {
			return std::min<std::uint32_t>(s, outEnd > 0u ? outEnd - 1u : 0u);
		};
		switch (kind) {
		case ClipKind::kStart:
			if (clip.hasBakedEntryWindow && (clip.entryEndFrame > clip.entryStartFrame)) {
				outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
				outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, std::min<std::uint32_t>(outEnd, outStart + 14u));
			} else {
				outStart = 0u;
				outEnd = std::min<std::uint32_t>(outEnd, 12u);
			}
			break;
		case ClipKind::kPivot:
		case ClipKind::kBoxCut:
			// Use baked entry window when tight (Run_Pivot / Run_Box); otherwise center tightly around apexFrame
			// (Walk_Pivot / Crouch_Pivot have wide baked windows starting 60-80f before the braking plant).
			if (clip.hasBakedEntryWindow &&
			    clip.entryEndFrame > clip.entryStartFrame &&
			    (clip.entryEndFrame - clip.entryStartFrame) <= 24u) {
				outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
				outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, clip.frameCount);
			} else {
				const std::uint32_t apex = (clip.apexFrame > 0u) ? clip.apexFrame : 24u;
				const std::uint32_t lo = (apex > 18u) ? (apex - 18u) : 0u;
				const std::uint32_t hi = std::min<std::uint32_t>(outEnd, apex + 3u);
				outStart = clampStart(lo);
				outEnd = std::max<std::uint32_t>(outStart + 1u, hi);
			}
			break;
		case ClipKind::kMicroStep:
			outStart = 0u;
			outEnd = std::min<std::uint32_t>(outEnd, 12u);
			break;
		case ClipKind::kStop:
			if (clip.hasBakedEntryWindow &&
			    clip.entryEndFrame > clip.entryStartFrame &&
			    (clip.entryEndFrame - clip.entryStartFrame) <= 32u) {
				outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
				outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, clip.frameCount);
			} else {
				const std::uint32_t apex = (clip.apexFrame > 0u) ? clip.apexFrame : 26u;
				const std::uint32_t lo = (apex > 16u) ? (apex - 16u) : 0u;
				const std::uint32_t hi = std::min<std::uint32_t>(outEnd, apex + 2u);
				outStart = clampStart(lo);
				outEnd = std::max<std::uint32_t>(outStart + 1u, hi);
			}
			break;
		case ClipKind::kGaitTransition: {
			std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
			TransitionWindow(clip, tStart, tEnd, tExit);
			outStart = clampStart(tStart);
			outEnd = std::min<std::uint32_t>(outEnd, tEnd + 1u);
			break;
		}
		default:
			break;
		}
	}

	float MotionMatcher::ComputePlayRate(
		float actualSpeedMps,
		float clipRootSpeedMps,
		float minRate,
		float maxRate) noexcept
	{
		if (clipRootSpeedMps < 0.35f) {
			return 1.0f;
		}
		return std::clamp(actualSpeedMps / clipRootSpeedMps, minRate, maxRate);
	}

	GroundedLimits MotionMatcher::GetGroundedLimits(
		const ClipEntry&     clip,
		const QueryFeatures& query,
		bool                 combatMode) noexcept
	{
		GroundedLimits limits{};
		if (combatMode) return limits;

		const bool run = clip.gait == ClipGait::kRunLoop || clip.gait == ClipGait::kRunStart;
		const bool sprint = clip.gait == ClipGait::kSprint;
		if ((run || sprint) && (clip.isLoop || clip.isStart)) limits.maxRate = 1.31f;

		const bool straight = clip.isLoop && !clip.isArcLoop &&
			query.turnAngleRad < 0.20f && query.intentVolatility < 0.10f;
		limits.followToeRoll = straight && (run || sprint);
		if (!straight || !query.isMoving || query.inReversal || query.isCircling ||
		    query.strafeMode || query.isCrouching || clip.isCrouch ||
		    query.sustainedCurveDir != 0 || query.slopeState != 0 || clip.slopeDir != 0 ||
		    clip.isTurn || clip.isPivot || clip.isJump || clip.isSlide || clip.isTransition) {
			return limits;
		}

		// Calibrated against the game-queue foot traces (85 / 186 / 241 steps/min).
		// Above vanilla jog/sprint speed, increase cadence in proportion
		// to the target so the same stride can still cover the distance.
		if (clip.gait == ClipGait::kWalk) {
			limits.minRate = 0.729f;
		} else if (clip.gait == ClipGait::kRunLoop || sprint) {
			const float relativeSpeed = sprint
				? query.profileSprintSpeedMps / Movement::kVanillaSprintSpeedMps
				: query.profileJogSpeedMps / Movement::kVanillaJogSpeedMps;
			limits.maxRate = std::min(GroundedLimits::kMaxPlaybackRate,
				(sprint ? 1.16f : 1.135f) * std::max(1.0f, relativeSpeed));
			// Keep the jogging rhythm at slower targets and shorten the stride.
			if (!sprint && query.profileJogSpeedMps < Movement::kJogSpeedMps) {
				limits.slowJogMps = query.profileJogSpeedMps;
			}
			limits.maxStrideScale = 1.16f;
		}
		return limits;
	}

	float MotionMatcher::ComputeGroundedPlayRate(
		float          actualSpeedMps,
		float          clipRootSpeedMps,
		float          speedScale,
		bool           combatMode,
		bool           isStart,
		bool           isLoop,
		bool           hasMoveIntent,
		float          velDotDesired,
		bool           isFadingOut,
		bool           isStop,
		bool           crispStops,
		bool           isRefacePivot,
		GroundedLimits limits) noexcept
	{
		if (isStop && !isFadingOut) {
			// On a Stop clip rootSpeedXY decreases monotonically toward 0:
			//   - Never drop into 0.72x slow-motion when the capsule has already braked faster than the clip.
			//   - If the capsule is ahead in braking (actualSpeed < clipRootSpeed), accelerate playRate up to
			//     1.32x (Natural) / 1.12x (Smooth) so the braking plant catches up to the stopped capsule
			//     instead of walking/lunging in place at 0 m/s.
			const float scaleLo = std::clamp(speedScale, 0.75f, 1.25f);
			const float maxStopRate = std::clamp((crispStops ? 1.32f : 1.18f) * std::max(1.0f, speedScale), 1.18f, 1.50f);
			if (clipRootSpeedMps < 0.35f) {
				return crispStops ? std::clamp(1.08f * scaleLo, 0.85f, 1.20f) : 1.0f;
			}
			if (actualSpeedMps < clipRootSpeedMps) {
				const float lagT = 1.0f - Math::Smoothstep(0.15f, 0.85f, actualSpeedMps / clipRootSpeedMps);
				const float catchUp = crispStops ? (1.06f + 0.26f * lagT) : (1.00f + 0.10f * lagT);
				return std::clamp(catchUp * std::min(1.0f, speedScale), 0.85f, maxStopRate);
			}
			return std::clamp(actualSpeedMps / clipRootSpeedMps, 1.00f, maxStopRate);
		}
		const float baseMinRate = combatMode ? 0.65f : limits.minRate;
		const float baseMaxRate = (isStart && isRefacePivot) ? 1.18f : limits.maxRate;
		const float maxPlayRate = std::min(baseMaxRate * std::max(1.0f, speedScale), GroundedLimits::kMaxPlaybackRate);
		const float matchSpeed = (!combatMode && isStart && hasMoveIntent)
			? (actualSpeedMps * std::clamp((velDotDesired + 0.15f) / 0.65f, 0.0f, 1.0f))
			: actualSpeedMps;
		float minPlayRate = std::clamp(baseMinRate * std::min(1.0f, speedScale), 0.45f, baseMinRate);
		if (!combatMode && isFadingOut && clipRootSpeedMps > 0.80f) {
			const float mismatchT = 1.0f - Math::Smoothstep(0.20f, 0.65f, matchSpeed / clipRootSpeedMps);
			minPlayRate = std::min(minPlayRate, std::max(0.20f, baseMinRate - mismatchT * (baseMinRate - 0.20f)));
		} else if (!combatMode && isStart && isRefacePivot && hasMoveIntent && velDotDesired >= 0.35f) {
			// Active standstill 90/180-deg Reface_Start turnaround: capsule horizontal speed is
			// naturally low (0.2..0.6 m/s) while pivoting before accelerating out; keep a crisp
			// ~0.85x floor so turn-around starts never stall into 0.57x slow-motion.
			minPlayRate = std::max(minPlayRate, std::clamp(0.85f * std::min(1.0f, speedScale), 0.70f, 0.85f));
		} else if (!combatMode && (isStart || isLoop) && clipRootSpeedMps > 0.90f) {
			const float mismatchT = 1.0f - Math::Smoothstep(0.30f, 0.65f, matchSpeed / clipRootSpeedMps);
			minPlayRate = std::min(minPlayRate, std::max(0.45f, baseMinRate - mismatchT * 0.24f));
		}
		const float cadenceSpeed = limits.slowJogMps > 0.0f
			? matchSpeed / limits.slowJogMps * Movement::kJogSpeedMps
			: matchSpeed;
		return ComputePlayRate(cadenceSpeed, clipRootSpeedMps, minPlayRate, maxPlayRate);
	}
}
