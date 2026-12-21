#pragma once

// Score candidate frames against the current pose and predicted trajectory.

#include "Matching/MotionDatabase.h"
#include "Matching/StopDistanceMatcher.h"
#include "Matching/TrajectoryPredictor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <immintrin.h>
#include <limits>

namespace OSF::Locomotion::Matching
{
	// Keep playback and foot reach paired. The driver samples each slot at
	// its own rate, then applies stride warp to the blended pose.
	struct GroundedLimits
	{
		static constexpr float kMaxPlaybackRate = 1.48f;

		float minRate = 0.72f;
		float maxRate = 1.18f;
		float maxStrideScale = 1.05f;
		float slowJogMps = 0.0f;
		bool  followToeRoll = false;

		// The distance deliberately covered by longer steps must not also
		// accumulate as a backward pelvis offset. IK still needs the raw speed.
		[[nodiscard]] float TranslationSpeed(float clipSpeed, float actualSpeed) const noexcept
		{
			if (maxStrideScale <= 1.05f || actualSpeed <= clipSpeed) return clipSpeed;
			return std::min(actualSpeed, clipSpeed * maxStrideScale);
		}
	};

	struct MatchWeights
	{
		float trajPos[kMmdbTrajSamples]{ 2.5f, 3.5f, 5.0f, 4.0f, 3.0f };
		float trajDir[kMmdbTrajSamples]{ 0.5f, 1.2f, 1.8f, 1.5f, 1.2f };
		float futureDisp = 8.0f;       // matches (trajPos[3] - trajPos[2]) -> separates Stop vs Walk vs Pivot cleanly
		float rootSpeed = 0.50f;       // matches current clip rootSpeedXY to actual capsule speed
		float footPos = 1.8f;          // meters^2 (std ~0.3m) -> picks Lfoot vs Rfoot cleanly
		float footVel = 0.06f;         // (m/s)^2 (std ~3.5m/s) -> variance-normalized so swing speed never overrides trajectory
		float hipsVel = 0.20f;         // (m/s)^2 (std ~0.8m/s)
		float stopDist = 3.5f;         // m^2 weight matching Stop entry remaining distance to predictedStopDistM
		float strafeStopDist = 2.8f;   // m^2 weight for 8-way Combat Strafe Stop entry distance matching
		// Prefer looping Idle over the static tail of non-looping Stop clips once stationary.
		float stationaryNonLoopPenalty = 0.5f;
		// Penalize endless Loop clips when the player has released input and is decelerating to rest.
		float stoppingLoopPenalty = 2.5f;
		// Multiplicative + additive hysteresis on currently playing frame to prevent thrashing.
		float continuationBonus = 0.78f;
		float continuationMargin = 0.50f;
		// Do not jump to a frame within +/- this many frames in the same clip (when forced).
		std::int32_t sameClipMinJumpFrames = 8;
		// Do not enter a non-looping clip with fewer than N frames of runway remaining.
		std::uint32_t nonLoopEntryMarginFrames = 10;
		// Force a new search when a currently playing non-looping clip reaches its final N frames.
		std::uint32_t nonLoopEndMarginFrames = 4;
	};

	struct MatchResult
	{
		std::uint16_t clipIndex = 0;
		std::uint16_t localFrame = 0;
		std::uint32_t globalFrame = 0;
		float         cost = 0.0f;
		bool          switched = false;

		[[nodiscard]] const ClipEntry* Resolve(const MotionDatabase& db) const noexcept
		{
			const auto* clip = db.FindPlayableClip(clipIndex);
			return clip && localFrame < clip->frameCount ? clip : nullptr;
		}
	};

	class MotionMatcher
	{
		static constexpr std::uint32_t kWalkStrideFrame = 18u;

		[[nodiscard]] static float DistanceSquared(const float a[3], const float b[3]) noexcept
		{
			const float dx = a[0] - b[0];
			const float dy = a[1] - b[1];
			const float dz = a[2] - b[2];
			return dx * dx + dy * dy + dz * dz;
		}

		[[nodiscard]] static float FootPositionError(const MmdbFrame& frame, const QueryFeatures& query, bool relative) noexcept
		{
			if (!relative)
				return DistanceSquared(frame.lFootLocal, query.lFootLocal) + DistanceSquared(frame.rFootLocal, query.rFootLocal);
			float error = 0.0f;
			for (unsigned i = 0; i < 3; ++i) {
				const float l = frame.lFootLocal[i] - query.lFootLocal[i];
				const float r = frame.rFootLocal[i] - query.rFootLocal[i];
				error += (l - r) * (l - r);
			}
			return error;
		}

	public:
		[[nodiscard]] static float ScoreFrame(
			const MmdbFrame&     cand,
			const QueryFeatures& q,
			const MatchWeights&  w,
			bool                 candIsLoop = false,
			bool                 candIsTurn180Entry = false,
			std::int8_t          candTurnDir = 0,
			bool                 candIsStopEntry = false,
			bool                 candIsIdle = false,
			bool                 candIsStartEntry = false,
			const TurnNormalization* turn = nullptr) noexcept
		{
			// Per-state UE 5.8 PSS_Relaxed_* schema weighting:
			//   - Idle (< 0.25 m/s): 0.0 trajectory weight (pure pose continuity).
			//   - Pivots (Turn_180 entry): prioritize foot-phase continuity + turn-sign consistency.
			//   - Stops (Stop entry): emphasize foot phase + full +1.0s deceleration curve.
			//   - Starts (Start / Reface_Start entry): elevated trajectory weight (UE 5.8 PSS_Relaxed_Starts)
			//     for crisp Start_F vs Reface_Start_090 vs Reface_Start_180 separation.
			const bool revEntry = candIsTurn180Entry && (q.inReversal || q.turnAngleRad >= 2.05f);
			const bool idlePoseOnly = candIsIdle && (q.desiredSpeedXY < 0.15f) && (q.actualSpeedXY < 0.25f);
			const bool startTrajBoost = candIsStartEntry && (q.desiredSpeedXY > 0.5f);
			const float tpScale = idlePoseOnly ? 0.0f : (revEntry ? 0.35f : (candIsStopEntry ? 0.22f : (startTrajBoost ? 1.35f : 1.0f)));
			const float tdScale = (revEntry || idlePoseOnly) ? 0.0f : 1.0f;
			const float fpScale = turn ? turn->separation : revEntry ? 3.5f : (candIsStopEntry ? 4.2f : 1.0f);
			const float fvScale = turn ? turn->velocity : revEntry ? 2.0f : (candIsStopEntry ? 2.2f : 1.0f);
			const float rsScale = candIsStopEntry ? 0.20f : 1.0f;
			// Soften distant (+0.6s / +1.0s) trajectory importance when player intent is volatile
			// (rapid zigzags / abrupt cuts / steering reversals) so near-term pose & direction lead.
			const float vol = (!candIsStopEntry && !candIsStartEntry)
				? std::clamp(q.intentVolatility, 0.0f, 1.0f)
				: 0.0f;
			const float farScale[kMmdbTrajSamples]{ 1.0f, 1.0f, 1.0f, 1.0f - 0.35f * vol, 1.0f - 0.65f * vol };
			const float futDispVolScale = 1.0f - 0.30f * vol;

			float cost = 0.0f;
			if (tpScale > 0.0f) {
				float trajPosCost = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float px = cand.trajPosXY[i][0] - q.trajPosXY[i][0];
					const float py = cand.trajPosXY[i][1] - q.trajPosXY[i][1];
					trajPosCost += (w.trajPos[i] * farScale[i]) * (px * px + py * py);
				}
				// Future displacement between +0.4s and +0.6s cleanly distinguishes stopping vs steady walk/run loops.
				const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - (q.trajPosXY[3][0] - q.trajPosXY[2][0]);
				const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - (q.trajPosXY[3][1] - q.trajPosXY[2][1]);
				trajPosCost += (w.futureDisp * futDispVolScale) * (ddx * ddx + ddy * ddy);
				cost += tpScale * trajPosCost;
			}
			if (tdScale > 0.0f) {
				float trajDirCost = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float dx = cand.trajDirXY[i][0] - q.trajDirXY[i][0];
					const float dy = cand.trajDirXY[i][1] - q.trajDirXY[i][1];
					trajDirCost += (w.trajDir[i] * farScale[i]) * (dx * dx + dy * dy);
				}
				cost += tdScale * trajDirCost;
			}

			// Preserve turn-sign consistency (Left _L_ vs Right _R_) with TrajectoryPredictor/SmoothMover
			// during 180-deg reversal entry without biasing early-pivot vs apex-pivot foot variants.
			// Prefer +0.2s (where heading has rotated ~45-75 deg with large |sin|) and fall back to +0.4s.
			if (revEntry && candTurnDir != 0) {
				const float predSin = (std::abs(q.trajDirXY[1][0]) > 0.15f)
					? q.trajDirXY[1][0]
					: q.trajDirXY[2][0];
				if (std::abs(predSin) > 0.15f) {
					const std::int8_t wantDir = (predSin > 0.0f) ? 1 : -1;
					if (candTurnDir != wantDir) {
						cost += 8.0f;
					}
				}
			}

			const float spdErr = cand.rootSpeedXY - q.smoothedSpeedXY;
			cost += (w.rootSpeed * rsScale) * (spdErr * spdErr);

			cost += (w.footPos * fpScale) * FootPositionError(cand, q, turn != nullptr);
			cost += (w.footVel * fvScale) * (DistanceSquared(cand.lFootVel, q.lFootVel) + DistanceSquared(cand.rFootVel, q.rFootVel));
			cost += w.hipsVel * DistanceSquared(cand.hipsVel, q.hipsVel);

			if (q.desiredSpeedXY < 0.15f) {
				if (q.smoothedSpeedXY < 0.30f && !candIsLoop) {
					cost += w.stationaryNonLoopPenalty;
				} else if (q.smoothedSpeedXY >= 0.45f && candIsLoop) {
					cost += w.stoppingLoopPenalty;
				}
			} else if (!candIsLoop) {
				// Mild tie-breaker preferring steady Loop clips over the straight run-out tail
				// of non-looping Start/Turn clips when cruising at constant speed/direction.
				cost += 0.35f;
			}
			return cost;
		}

		[[nodiscard]] static std::uint32_t StopSettleFrame(const ClipEntry& clip) noexcept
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

		[[nodiscard]] static bool IsSpringRunStop(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			return query.springStops && !query.strafeMode && clip.isStop && clip.gait == ClipGait::kRunStop;
		}

		// The relaxed forward stops in both banks have the same 30 Hz source
		// timeline. Switch to idle about 0.70 s before the last sample,
		// after the braking foot has taken its return step.
		[[nodiscard]] static bool FullForwardStop(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			return clip.isStop && !clip.isMicroStep && !query.strafeMode && clip.stopStyle == StopStyle::kForward &&
				((clip.gait == ClipGait::kWalk && (query.walkMode || query.walkSupport >= 0)) || IsSpringRunStop(clip, query));
		}

		[[nodiscard]] static std::uint32_t StopExitFrame(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			const auto settle = StopSettleFrame(clip);
			if (!FullForwardStop(clip, query) || clip.fps <= 0.0f) return settle;
			const auto tail = 1u + static_cast<std::uint32_t>(std::lround(0.70f * clip.fps));
			return clip.frameCount > tail ? std::max(settle, clip.frameCount - tail) : settle;
		}

		// Keep the authored stride clock through the plant and return. Other
		// stops and modified movement speeds still follow the capsule brake.
		[[nodiscard]] static float StopPlayRate(const MotionDatabase& db, const ClipEntry& clip,
			float time, float dt, const QueryFeatures& q, bool combat, bool sprintBrake = false) noexcept
		{
			if (!combat && clip.RefacingStop() && (sprintBrake || q.stopFacing.SprintPivot()) &&
			    std::abs(q.speedScale - 1.0f) < 0.01f) return 1.f;
			if (!combat && FullForwardStop(clip, q) && std::abs(q.speedScale - 1.0f) < 0.01f &&
			    (clip.gait == ClipGait::kWalk || time * clip.fps >= clip.stopZeroSpeedFrame)) return 1.0f;
			return StopDistanceMatcher::ComputeCursorPlayRate(db, clip, time, dt, q.actualSpeedXY,
				q.predictedStopDistM, q.speedScale, q.crispStops, combat, q.predictedStopTimeSec, q.profileWalkSpeedMps).playRate;
		}

		[[nodiscard]] static bool StraightStart(const ClipEntry& clip, const QueryFeatures& q) noexcept
		{
			return clip.isStart && clip.turnDir == 0 && !q.isCrouching && !q.strafeMode && !q.sprintHeld &&
				!q.inReversal && !q.isCircling && q.turnAngleRad < 0.20f && !q.sustainedCurveDir && !q.slopeState &&
				((q.walkMode && clip.gait == ClipGait::kWalk) || (!q.walkMode && clip.gait == ClipGait::kRunStart));
		}

		[[nodiscard]] static std::uint32_t StartExitFrame(const ClipEntry& clip, const QueryFeatures& q) noexcept
		{
			// Hand off to the loop near frames 83 to 85 for walks and frame 67
			// for jogs. A release can interrupt any frame.
			if (StraightStart(clip, q) && clip.fps > 0.0f) {
				const auto tail = 1u + static_cast<std::uint32_t>(std::lround(0.75f * clip.fps));
				if (clip.frameCount > tail) return clip.frameCount - tail;
			}
			return (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch) ? kWalkStrideFrame : 24u;
		}

		[[nodiscard]] static float TurnEntryBlendSec(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			if (query.matchPivotTiming) {
				// At sprint speed the stance can arrive before a 300 ms
				// crossfade finishes. Leave time for the boot to take weight.
				if (clip.isTurn180 && (clip.gait == ClipGait::kSprint ||
				    query.actualSpeedXY > (query.profileJogSpeedMps + 0.25f) * query.speedScale))
					return 0.25f;
				return 0.30f;
			}
			// Give the swinging leg time to reach the incoming plant.
			if (clip.gait == ClipGait::kSprint && query.steerSprint)
				return clip.isTurn180 ? 0.21f : 0.22f;
			return clip.isTurn180 ? 0.17f : 0.14f;
		}

		[[nodiscard]] static float ScaledBlendSec(const ClipEntry& clip, const QueryFeatures& query, float duration, float scale) noexcept
		{
			if (query.stopFacing.SprintPivot() && clip.RefacingStop())
				return std::clamp(duration * scale, 0.08f, 0.60f);
			if (clip.isStandTurn && query.stopFacing.SprintPivot()) return std::clamp(0.31f * scale, 0.08f, 0.45f);
			const float limit = clip.isStandTurn ? 0.14f :
				(!query.matchPivotTiming && clip.isTurn && clip.isTurn180 ? 0.21f : 0.45f);
			return std::clamp(duration * scale, 0.08f, limit);
		}

		// Fade a short jog brake before the capsule stops. Allow more time
		// when the hips are dropping into a plant to avoid a vertical jerk.
		[[nodiscard]] static float StopEntryBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept
		{
			// The running and walking brakes take over from the sprint
			// after roughly 13 and 18 ticks respectively at 60 Hz.
			if (q.stopFacing.SprintPivot() && clip.RefacingStop())
				return clip.gait == ClipGait::kWalk ? 0.60f : 0.43f;
			if (clip.RefacingStop() && clip.gait == ClipGait::kRunStop)
				return !q.crispStops ? 0.39f : (q.springStops ? 0.34f : 0.38f);
			if (IsSpringRunStop(clip, q)) return 0.30f;
			const float lightJogMin = std::lerp(1.80f, 2.40f, Movement::JogSpeedFraction(q.profileJogSpeedMps));
			if (clip.gait == ClipGait::kWalk && !clip.isMicroStep && q.crispStops &&
			    !q.walkMode && !q.brakingFromSprint && q.predictedStopTimeSec > 0.0f &&
			    q.predictedStopTimeSec < 0.18f && q.actualSpeedXY >= lightJogMin * q.speedScale) {
				const float descent = -q.hipsVel[2];
				const float blend = 0.22f + 0.04f * Math::Smoothstep(0.0f, 0.9f, descent);
				// A fast jog can still be dropping steeply at the match. Ease that
				// plant without relying on the secondary pelvis dip to mask the jerk.
				if (!q.earlyJogStop)
					return blend + 0.012f * Movement::JogSpeedFraction(q.profileJogSpeedMps) * Math::Smoothstep(0.8f, 0.9f, descent);
				return blend;
			}
			return 0.25f;
		}

		// Keep the hips on the full blend during a pivot. The shortened root
		// fade on a straight run stop would rush the weight transfer.
		[[nodiscard]] static float RootBlendScale(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			// Start steering during the approach, leaving the entire
			// crossfade for the legs to carry through to the next stance.
			if (query.matchPivotTiming && clip.isTurn && clip.gait == ClipGait::kRunTurn)
				return 0.65f;
			return !clip.RefacingStop() && IsSpringRunStop(clip, query) ? 0.80f : 1.0f;
		}

		[[nodiscard]] static bool IsUprightJogStop(const ClipEntry& clip, const QueryFeatures& q) noexcept
		{
			return clip.isStop && !clip.isMicroStep && clip.gait == ClipGait::kWalk &&
				q.crispStops && !q.strafeMode && !q.walkMode && q.walkSupport < 0;
		}

		// Keep both feet committed to the authored settle. Once planted, an
		// upright jog stop needs less time to ease the remaining pose into idle.
		[[nodiscard]] static float StopToIdleBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept
		{
			return IsUprightJogStop(clip, q) ? 0.22f : 0.32f;
		}

		// Returns true while an active 0.6m micro-step clip should stay committed.
		// Once the capsule has come to rest (actualSpeedXY <= 0.12 m/s), only stay committed
		// if the clip has already finished its forward travel stride (>= microStepZeroSpeedFrame)
		// and is merely planting its trailing foot — never swing a 0.6m step in place on a stopped capsule.
		[[nodiscard]] static bool IsMicroStepStillCommitted(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			std::uint32_t        curFrame,
			bool                 strafeMode = false) noexcept
		{
			const std::uint32_t settleF = strafeMode ? StrafeStopSettleFrame(clip) : StopSettleFrame(clip);
			if (q.actualSpeedXY > 0.12f) {
				return true;
			}
			const std::uint32_t zeroF = clip.microStepZeroSpeedFrame;
			return (curFrame >= zeroF) && (curFrame < settleF);
		}

		static void TransitionWindow(const ClipEntry& clip, std::uint32_t& entryStart, std::uint32_t& entryEnd, std::uint32_t& exitFrame) noexcept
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
			} else {                                                            // Sprint -> Walk
				entryStart = 20u; entryEnd = 52u; exitFrame = 64u;
			}
		}

		[[nodiscard]] static std::uint32_t TurnExitFrame(const ClipEntry& clip, const QueryFeatures& q) noexcept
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

		static void Turn180LockWindow(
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

		// Single source of truth for allowed candidate entry frame range [outStart, outEnd)
		// when switching into a clip. Uses exact UE 5.8 baked PoseSearchExcludeFromDatabase +
		// PoseSearchBlockTransition windows when present (mmdb v3), with legacy fallback for v1/v2.
		static void EntryFrameWindow(
			const ClipEntry&    clip,
			bool                isCurrentClip,
			const MatchWeights& w,
			std::uint32_t&      outStart,
			std::uint32_t&      outEnd,
			bool                crispStops = false) noexcept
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
			if (clip.isMicroStep) {
				outStart = 0u;
				outEnd = std::min<std::uint32_t>(outEnd, 12u);
				return;
			}
			if (clip.hasBakedEntryWindow && clip.frameCount > 0u) {
				outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
				outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, clip.frameCount);
				if (crispStops && clip.isStop && clip.gait == ClipGait::kWalk &&
				    outEnd > outStart + 6u) {
					// Trim earliest steady-cruise walk prefix and extend slightly into the final
					// braking plant so Responsive / brief-tap stops enter directly at the matching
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
			if (clip.isStart) {
				outEnd = std::min<std::uint32_t>(outEnd, 15u);
			} else if (clip.isTurn) {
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
			} else if (clip.isStop) {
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
			} else if (clip.isTransition) {
				std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
				TransitionWindow(clip, tStart, tEnd, tExit);
				outStart = clampStart(tStart);
				outEnd = std::min<std::uint32_t>(outEnd, tEnd + 1u);
			}
		}

		// When falling back to a normal Stop clip on a brief tap (low remaining coast < 0.20 m and
		// low capsule speed), advance entry past the high-speed cruise prefix of the stop clip right
		// to the speed-matched deceleration plant so the character never takes an extra 1.7-2.0 m/s
		// stride in place on an already-stopping capsule.
		static void AdvanceShortStopEntryWindow(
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

		// Returns true when a currently playing Turn_180 clip has been invalidated by a deliberate
		// opposite-direction flip (e.g. rapid A<->D alternating mid-pivot or mid-exit).
		[[nodiscard]] static bool IsTurn180Cancelled(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			std::uint32_t        curFrame) noexcept
		{
			if (!clip.isTurn || !clip.isTurn180 || q.desiredSpeedXY <= 0.5f) {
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
				if (q.matchPivotTiming && q.desiredFacingDeltaCw * clip.turnDir > 0.70f)
					return false;
				if (!q.inReversal && q.actualSpeedXY > 0.75f && q.turnAngleRad < 0.70f) {
					return true;
				}
			}
			return false;
		}

		struct QueryEvalContext
		{
			bool         activelyMoving = false;
			bool         wantsWalk = false;
			bool         wantsJogOrFaster = false;
			bool         wantsSprint = false;
			bool         lightJogStop = false;
			bool         finishWalkStride = false;
			StopStyle    stopStyle = StopStyle::kForward;
			std::uint8_t desiredGait = 0u;
			bool         sharpCut90 = false;
			bool         sharpRev180 = false;
			bool         cruisingForward = false;
			bool         sprintSpeedTurn = false;
			float        qDispX = 0.0f;
			float        qDispY = 0.0f;
			std::int8_t  predTurnDir = 0;

			[[nodiscard]] static QueryEvalContext Build(const QueryFeatures& q) noexcept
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
				    (q.stopFacing.SprintPivot() || (!q.brakingFromSprint && !q.sprintHeld && speed < jogCeil)))
					ctx.stopStyle = q.stopFacing.style;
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
				                      ((ctx.wantsWalk || q.isCrouching) ? (q.smoothedSpeedXY >= 0.90f * walkRatio) : (q.smoothedSpeedXY >= 2.3f * jogRatio));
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
		};

		// Sample a short upright brake on the nearer side of the debounce
		// deadline. At 30 Hz waiting two intervals turns 35 ms into 67 ms,
		// too late to match the swing foot before the capsule stops.
		[[nodiscard]] static bool StopReady(QueryFeatures& q, const ClipEntry* current,
			double neutralSec, double debounceSec, float dt) noexcept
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

		[[nodiscard]] static float InitialBlendElapsed(const ClipEntry& clip, const QueryFeatures& q,
			float dt, float duration) noexcept
		{
			// Center the short brake on the incoming sample without speeding
			// up the rest of the fade. Cap the initial quintic weight at 21%.
			if (q.earlyJogStop && IsUprightJogStop(clip, q))
				return std::min(1.5f * dt, duration / 3.0f);
			return std::min(dt, duration * 0.25f);
		}

		[[nodiscard]] static bool IsClipAllowedForQueryCtx(
			const ClipEntry&        clip,
			const QueryFeatures&    q,
			const QueryEvalContext& ctx,
			bool                    isCurrentClip = false,
			std::uint32_t           curFrame = 0) noexcept
		{
			if (clip.RequiresGroundSelector() || clip.isIdleBreak || clip.isStanceTransition || clip.isJump || clip.isSlide) {
				return false;
			}
			if (clip.isCrouch != q.isCrouching) {
				return false;
			}

			const bool activelyMoving = ctx.activelyMoving;
			const bool wantsWalk = ctx.wantsWalk;
			const bool wantsJogOrFaster = ctx.wantsJogOrFaster;
			const bool wantsSprint = ctx.wantsSprint;
			const std::uint8_t desiredGait = ctx.desiredGait;
			const bool sharpCut90 = ctx.sharpCut90;
			const bool sharpRev180 = ctx.sharpRev180;
			const bool cruisingForward = ctx.cruisingForward;

			const float normSpd = q.actualSpeedXY / std::max(0.30f, q.speedScale);
			// Leave room for a sprint that has already slowed during release debounce,
			// while keeping ordinary jogs (and brief jog speed spikes) out of Sprint_Stop.
			const float sprintStopMin = q.brakingFromSprint
				? std::lerp(Movement::kJogSpeedMps - 0.15f, 4.20f, Movement::JogSpeedFraction(q.profileJogSpeedMps))
				: std::max(4.50f, q.profileJogSpeedMps + 0.15f);
			if (ctx.stopStyle != StopStyle::kForward && !clip.isStop && !clip.isMicroStep)
				return false;

			// 1. Gait Transitions (Walk <-> Run <-> Sprint):
			//    - Only enter when actively moving forward (no turn/reversal), desired gait != current speed band.
			//    - Immediately yield on stop, turn, reversal, or once the transition handoff frame completes.
			if (clip.isTransition) {
				if (!activelyMoving || sharpCut90 || sharpRev180 || q.turnAngleRad >= 0.90f) {
					return false;
				}
				if (clip.transToGait != desiredGait) {
					return false;
				}
				std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
				TransitionWindow(clip, tStart, tEnd, tExit);
				if (isCurrentClip) {
					return curFrame < tExit;
				}
				// Entry requires speed-normalized physical speed to match the source gait band (Amp/debuff safe).
				if (clip.transFromGait == 1) {
					return normSpd >= 0.70f && normSpd < 2.60f;
				}
				// Even the fastest Custom jog must be eligible to enter a sprint.
				const float sprintTransSplit = std::min(std::max(Movement::kVanillaJogSpeedMps, q.profileJogSpeedMps) + 0.35f,
					0.5f * (q.profileJogSpeedMps + q.profileSprintSpeedMps));
				if (clip.transFromGait == 2) {
					return normSpd >= 2.60f && normSpd < sprintTransSplit;
				}
				if (clip.transFromGait == 3) {
					return normSpd >= sprintTransSplit;
				}
				return false;
			}

			// 2. Sprint clips (Loop / Start / RefaceStart / Turn / Stop):
			//    - Sprint_Stop_F can trigger while decelerating even after Shift release.
			//    - Active Sprint_Turn_180 stays allowed through its brake/pivot exit even if Starfield clears
			//      ActorState::IsSprinting near 0 m/s apex speed or Shift is released mid-pivot.
			//    - Sprint_Turn_* entry / Sprint_Loop / Sprint_Start require sprintHeld.
			if (clip.gait == ClipGait::kSprint) {
				if (clip.isStop) {
					const bool stoppingFromSprint = (q.desiredSpeedXY < 0.15f) &&
					                                (isCurrentClip || normSpd >= sprintStopMin);
					if (!stoppingFromSprint) {
						return false;
					}
				} else if (isCurrentClip && clip.isTurn && clip.isTurn180 && activelyMoving) {
					// Stay committed through Sprint_Turn_180 until its normal cruisingForward exitFrame.
				} else if (!q.sprintHeld) {
					return false;
				}
			}

			// 3. Standing turns are only entered explicitly from a planted pivot. Never Idle while moving,
			//    and never skip Stop clips straight into Idle while still carrying >= 0.35 m/s momentum.
			if (clip.gait == ClipGait::kStandTurn) {
				return false;
			}
			if (clip.gait == ClipGait::kIdle &&
			    (activelyMoving || ctx.finishWalkStride || (!isCurrentClip && q.actualSpeedXY >= 0.35f))) {
				return false;
			}

			// 4. Gait separation:
			//    - When demanding jog/sprint, never enter Walk clips.
			//    - When walking, never enter Run_Loop/Run_Start/Run_Turn.
			//    - When sprinting (Starfield IsSprinting == true), stay in Sprint clips (Sprint_Loop /
			//      Sprint_Start / Sprint_Turn / Transition_*_to_Sprint) and NEVER drop out into Run_Loop_F
			//      when speed briefly dips on curves, slopes, or obstacle grazing.
			if (wantsJogOrFaster && clip.gait == ClipGait::kWalk) {
				return false;
			}
			if (wantsWalk && (clip.gait == ClipGait::kRunLoop || clip.gait == ClipGait::kRunStart || clip.gait == ClipGait::kRunTurn)) {
				return false;
			}
			if (wantsSprint && clip.gait == ClipGait::kRunLoop && !clip.isArcLoop) {
				return false;
			}

			// 4b. Slope loops (M_Relaxed_{Walk,Run}_Slope_{up,down}_Loop_F):
			//     - Only allowed on genuine uphill/downhill terrain grades (slopeState == +-1) while cruising
			//       forward in Walk or Run (never during Sprint, sharp turns, reversals, or flat ground).
			//     - When slopeState != 0 and cruising steadily in Walk/Run, prefer the matching Slope loop
			//       over the flat Walk_Loop_F / Run_Loop_F.
			if (clip.slopeDir != 0) {
				if (!activelyMoving || wantsSprint || sharpCut90 || sharpRev180 ||
				    q.slopeState != clip.slopeDir) {
					return false;
				}
			} else if (clip.isLoop && (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kRunLoop)) {
				if (activelyMoving && !wantsSprint && q.slopeState != 0 &&
				    !sharpCut90 && !sharpRev180 && q.turnAngleRad < 0.90f) {
					return false;
				}
			}

			// 4c. Cruise Loop minimum speed floor (UE 5.8 GASP Chooser: Starts own standstill/low-speed launch,
			//     Loops only take over once real physical speed builds — eliminates skating Run_Loop_F in place
			//     during rapid A/D spamming or wall-blocked movement).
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

			// 4d. Curved-Arc Locomotion Loops (M_Neutral_{Walk,Run}_Arc_*_{L,R}):
			//     - Only active while genuinely carving a sustained left/right curve on flat ground
			//       (sustainedCurveDir held >= 0.20s in one direction -> zero 100ms A/D tap flicker and
			//       zero Wide->Tight->Small ramp-up hops, while excluding crouch, slopes, reversals & pivots).
			//     - M_Neutral_Run_Arc_* (5.11..5.86 m/s) covers running and sprinting turns.
			if (clip.isArcLoop) {
				const float maxArcTurnRad =
					(q.isCircling || isCurrentClip || std::abs(q.steerYawRateCw) >= 1.80f) ? 1.25f : 0.75f;
				if (!activelyMoving || q.isCrouching || q.inReversal || sharpCut90 || sharpRev180 ||
				    q.slopeState != 0 || q.turnAngleRad >= maxArcTurnRad) {
					return false;
				}
				if (wantsSprint && q.actualSpeedXY < 4.20f) {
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
				// Require active live turning yaw rate in the arc direction so lingering sustainedCurveDir
				// from a completed standstill Reface_Start_180 pivot never flashes Walk_Arc while walking straight.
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

			// 4e. Holstered 0.6m Precision Micro-Steps (brief WASD/stick nudges released from Idle/Start):
			//     - Immediately yield on active movement input or crouch.
			//     - Once entered, stay committed only while still moving OR already in the post-travel
			//       settle tail (>= microStepZeroSpeedFrame); never step 0.6m in place on a stopped capsule.
			if (clip.isMicroStep) {
				if (activelyMoving || q.isCrouching) {
					return false;
				}
				if (isCurrentClip) {
					return IsMicroStepStillCommitted(clip, q, curFrame, /*strafeMode=*/false);
				}
				return !ctx.finishWalkStride && normSpd >= 0.25f && normSpd <= 2.35f;
			}

			// Allow new stop clips after input release. Select the gait from speed
			// and predicted stopping distance. Keep an active stop eligible until
			// the trailing foot settles.
			if (clip.isStop) {
				if (activelyMoving) {
					return false;
				}
				if (isCurrentClip && q.desiredSpeedXY < 0.15f && q.actualSpeedXY < 0.12f &&
				    curFrame >= StopExitFrame(clip, q)) {
					return false;
				}
				if (!isCurrentClip) {
					if ((normSpd < 0.25f && ctx.stopStyle == StopStyle::kForward && !ctx.finishWalkStride) ||
					    clip.stopStyle != ctx.stopStyle) {
						return false;
					}
					if (q.walkSupport >= 0 && clip.walkSupport >= 0 && clip.walkSupport != q.walkSupport)
						return false;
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
						const bool wantRunStop = sprintPivot ? q.predictedStopDistM > (q.stopFacing.approachSpeed < 0.f ? 0.51f : 0.32f) * q.speedScale :
							runningApproach || (!q.walkMode && normSpd >= runStopMin && !crispShortStop && !ctx.lightJogStop);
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
				}
			}

			// 6. Moving Turn / Pivot clips across ALL 3 gaits (Walk_Turn / Run_Turn / Sprint_Turn):
			//    - NEVER trigger during mouse-steered curved running or brief A/D taps.
			//    - 90-deg turns require a sustained cut from the trajectory predictor.
			//    - 180-deg turns require genuine reversal (inReversal or turnAngle >= 2.05 rad).
			//    - Gait-matched so Sprint uses Sprint_Turn_*, Run uses Run_Turn_*, Walk uses Walk_Turn_*.
			if (clip.isTurn) {
				if (!isCurrentClip) {
					const bool sprintSpeedTurn = wantsSprint && normSpd >= 2.20f;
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
						// While circling continuously (UE 5.8 Trj_CirclingTime), require a deep > 140 deg reverse.
						if (!sharpRev180 || q.turnAngleRad < (q.isCircling ? 2.45f : 1.85f)) return false;
						// Hard-gate Turn_180 direction against committed turn sign so a Left (_L_) clip
						// can NEVER be picked for a Right (+1) reversal or vice versa.
						if (q.turnDirHint != 0 && clip.turnDir != 0 && clip.turnDir != q.turnDirHint) {
							return false;
						}
					} else {
						if (!sharpCut90 || q.isCircling) return false;
					}
				}
				const std::uint32_t exitFrame = TurnExitFrame(clip, q);
				if (cruisingForward && (!isCurrentClip || curFrame >= exitFrame)) {
					return false;
				}
			}

			// 7. Standing Start / Reface_Start clips across Walk, Run, Sprint, Crouch:
			//    - Own the entire low-speed launch & rapid A/D oscillation band up to Cruise Loop entry
			//      (zero speed dead-zone between Start, Turn_180, and Loop_F).
			//    - Never enter when already cruising at speed or during a genuine high-speed 180-deg reversal.
			//    - Hand off cleanly to the corresponding Loop_F once accelerated.
			if (clip.isStart) {
				if (!isCurrentClip) {
					if (q.isCircling && normSpd > 1.0f) return false;
					// Hard-gate Reface_Start turn direction against the capsule's live turn sign so a Left
					// (_L_) clip can NEVER fight a Right (+1) capsule turn (or vice versa) when OffsetRootBone
					// lags behind capsule heading during rapid back-and-forth spamming.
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
					if (wantsSprint && clip.gait != ClipGait::kSprint) {
						return false;
					}
				}
				const auto startExitFrame = StartExitFrame(clip, q);
				if (cruisingForward && (!isCurrentClip || curFrame >= startExitFrame)) {
					return false;
				}
			}

			return true;
		}

		[[nodiscard]] static bool IsClipAllowedForQuery(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			bool                 isCurrentClip = false,
			std::uint32_t        curFrame = 0) noexcept
		{
			return IsClipAllowedForQueryCtx(clip, q, QueryEvalContext::Build(q), isCurrentClip, curFrame);
		}

		struct QuerySimd4
		{
			__m128 trajPosX[kMmdbTrajSamples];
			__m128 trajPosY[kMmdbTrajSamples];
			__m128 trajDirX[kMmdbTrajSamples];
			__m128 trajDirY[kMmdbTrajSamples];
			__m128 futDispX;
			__m128 futDispY;
			__m128 smoothedSpeedXY;
			__m128 predictedStopDistM;
			__m128 lFootX, lFootY, lFootZ;
			__m128 rFootX, rFootY, rFootZ;
			__m128 lFootVelX, lFootVelY, lFootVelZ;
			__m128 rFootVelX, rFootVelY, rFootVelZ;
			__m128 hipsVelX, hipsVelY, hipsVelZ;

			[[nodiscard]] static QuerySimd4 Build(const QueryFeatures& q, float qDispX, float qDispY) noexcept
			{
				QuerySimd4 qs{};
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					qs.trajPosX[i] = _mm_set1_ps(q.trajPosXY[i][0]);
					qs.trajPosY[i] = _mm_set1_ps(q.trajPosXY[i][1]);
					qs.trajDirX[i] = _mm_set1_ps(q.trajDirXY[i][0]);
					qs.trajDirY[i] = _mm_set1_ps(q.trajDirXY[i][1]);
				}
				qs.futDispX = _mm_set1_ps(qDispX);
				qs.futDispY = _mm_set1_ps(qDispY);
				qs.smoothedSpeedXY = _mm_set1_ps(q.smoothedSpeedXY);
				qs.predictedStopDistM = _mm_set1_ps(q.predictedStopDistM);
				qs.lFootX = _mm_set1_ps(q.lFootLocal[0]);
				qs.lFootY = _mm_set1_ps(q.lFootLocal[1]);
				qs.lFootZ = _mm_set1_ps(q.lFootLocal[2]);
				qs.rFootX = _mm_set1_ps(q.rFootLocal[0]);
				qs.rFootY = _mm_set1_ps(q.rFootLocal[1]);
				qs.rFootZ = _mm_set1_ps(q.rFootLocal[2]);
				qs.lFootVelX = _mm_set1_ps(q.lFootVel[0]);
				qs.lFootVelY = _mm_set1_ps(q.lFootVel[1]);
				qs.lFootVelZ = _mm_set1_ps(q.lFootVel[2]);
				qs.rFootVelX = _mm_set1_ps(q.rFootVel[0]);
				qs.rFootVelY = _mm_set1_ps(q.rFootVel[1]);
				qs.rFootVelZ = _mm_set1_ps(q.rFootVel[2]);
				qs.hipsVelX = _mm_set1_ps(q.hipsVel[0]);
				qs.hipsVelY = _mm_set1_ps(q.hipsVel[1]);
				qs.hipsVelZ = _mm_set1_ps(q.hipsVel[2]);
				return qs;
			}
		};

		struct ClipScoreParams
		{
			float basePlusBias = 0.0f;
			float wTp[kMmdbTrajSamples]{};
			float wTd[kMmdbTrajSamples]{};
			float wFd = 0.0f;
			float wRs = 0.0f;
			float wStopDist = 0.0f;
			float wFp = 0.0f;
			float wFv = 0.0f;
			float wHv = 0.0f;
			bool  relativeFeet = false;
			bool  useTrajPos = true;
			bool  useTrajDir = true;
			bool  useStopDist = false;
		};

		// Shared 4-wide SSE2 AoSoA clip window scorer with 3-tier exact branchless early-out.
		// Preserves exact ascending (clip, frame) strict-'<' tie-breaking identical to the scalar loop.
		static void ScoreClipWindowSimd4(
			const MotionDatabase&  database,
			std::size_t            clipIdx,
			const ClipEntry&       clip,
			const QuerySimd4&      q,
			const ClipScoreParams& p,
			std::uint32_t          startInclusive,
			std::uint32_t          endExclusive,
			bool                   checkSelfSkip,
			bool                   selfStartRewind,
			std::int32_t           currentFrame,
			std::int32_t           sameClipMinJumpFrames,
			std::uint32_t          currentGlobal,
			float&                 ioBestCost,
			MatchResult&           ioBest) noexcept
		{
			if (startInclusive >= endExclusive || ioBestCost <= 0.0f) {
				return;
			}

			const SoaTrajBlock4* const trajBase = database.soaTrajBlocks.data() + clip.soaBlockStart;
			const SoaDirBlock4* const  dirBase  = database.soaDirBlocks.data() + clip.soaBlockStart;
			const SoaPoseBlock4* const poseBase = database.soaPoseBlocks.data() + clip.soaBlockStart;

			const __m128 vBase = _mm_set1_ps(p.basePlusBias);
			const __m128 vZero = _mm_setzero_ps();
			__m128       vBest = _mm_set1_ps(ioBestCost);

			const __m128 vWTp0 = _mm_set1_ps(p.wTp[0]);
			const __m128 vWTp1 = _mm_set1_ps(p.wTp[1]);
			const __m128 vWTp2 = _mm_set1_ps(p.wTp[2]);
			const __m128 vWTp3 = _mm_set1_ps(p.wTp[3]);
			const __m128 vWTp4 = _mm_set1_ps(p.wTp[4]);
			const __m128 vWFd  = _mm_set1_ps(p.wFd);
			const __m128 vWRs  = _mm_set1_ps(p.wRs);
			const __m128 vWStopDist = _mm_set1_ps(p.wStopDist);

			const __m128 vWTd0 = _mm_set1_ps(p.wTd[0]);
			const __m128 vWTd1 = _mm_set1_ps(p.wTd[1]);
			const __m128 vWTd2 = _mm_set1_ps(p.wTd[2]);
			const __m128 vWTd3 = _mm_set1_ps(p.wTd[3]);
			const __m128 vWTd4 = _mm_set1_ps(p.wTd[4]);

			const __m128 vWFp = _mm_set1_ps(p.wFp);
			const __m128 vWFv = _mm_set1_ps(p.wFv);
			const __m128 vWHv = _mm_set1_ps(p.wHv);

			auto sqDiff1 = [](__m128 a, __m128 b) noexcept {
				const __m128 d = _mm_sub_ps(a, b);
				return _mm_mul_ps(d, d);
			};
			auto sqDiff2 = [](__m128 ax, __m128 ay, __m128 bx, __m128 by) noexcept {
				const __m128 dx = _mm_sub_ps(ax, bx);
				const __m128 dy = _mm_sub_ps(ay, by);
				return _mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy));
			};
			const auto lengthSq3 = [](__m128 dx, __m128 dy, __m128 dz) noexcept {
				return _mm_add_ps(_mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy)), _mm_mul_ps(dz, dz));
			};
			const auto sqDiff3 = [lengthSq3](__m128 ax, __m128 ay, __m128 az, __m128 bx, __m128 by, __m128 bz) noexcept {
				return lengthSq3(_mm_sub_ps(ax, bx), _mm_sub_ps(ay, by), _mm_sub_ps(az, bz));
			};

			const std::uint32_t bStart = startInclusive >> 2u;
			const std::uint32_t bEnd = (endExclusive + 3u) >> 2u;

			for (std::uint32_t b = bStart; b < bEnd; ++b) {
				const std::uint32_t f0 = b << 2u;
				int validMask = 0xF;
				if (f0 < startInclusive) {
					validMask &= (0xF << (startInclusive - f0)) & 0xF;
				}
				if (f0 + 4u > endExclusive) {
					validMask &= (1 << (endExclusive - f0)) - 1;
				}
				if (checkSelfSkip) {
					for (int lane = 0; lane < 4; ++lane) {
						if (validMask & (1 << lane)) {
							const std::int32_t fi = static_cast<std::int32_t>(f0 + static_cast<std::uint32_t>(lane));
							const bool skip = selfStartRewind
								? (fi >= currentFrame - 1)
								: (std::abs(fi - currentFrame) <= sameClipMinJumpFrames);
							if (skip) {
								validMask &= ~(1 << lane);
							}
						}
					}
					if (validMask == 0) {
						continue;
					}
				}

				const SoaTrajBlock4& tb = trajBase[b];
				__m128 acc = vBase;
				if (p.useTrajPos) {
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp0, sqDiff2(_mm_load_ps(tb.trajPosX[0]), _mm_load_ps(tb.trajPosY[0]), q.trajPosX[0], q.trajPosY[0])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp1, sqDiff2(_mm_load_ps(tb.trajPosX[1]), _mm_load_ps(tb.trajPosY[1]), q.trajPosX[1], q.trajPosY[1])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp2, sqDiff2(_mm_load_ps(tb.trajPosX[2]), _mm_load_ps(tb.trajPosY[2]), q.trajPosX[2], q.trajPosY[2])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp3, sqDiff2(_mm_load_ps(tb.trajPosX[3]), _mm_load_ps(tb.trajPosY[3]), q.trajPosX[3], q.trajPosY[3])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp4, sqDiff2(_mm_load_ps(tb.trajPosX[4]), _mm_load_ps(tb.trajPosY[4]), q.trajPosX[4], q.trajPosY[4])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWFd, sqDiff2(_mm_load_ps(tb.futDispX), _mm_load_ps(tb.futDispY), q.futDispX, q.futDispY)));
				}
				acc = _mm_add_ps(acc, _mm_mul_ps(vWRs, sqDiff1(_mm_load_ps(tb.rootSpeedXY), q.smoothedSpeedXY)));
				if (p.useStopDist) {
					acc = _mm_add_ps(acc, _mm_mul_ps(vWStopDist, sqDiff1(_mm_load_ps(tb.remStopDistM), q.predictedStopDistM)));
				}

				// Exact Early-Out #1: skip SoaDirBlock4 + SoaPoseBlock4 cache lines if all 4 lanes already >= bestCost.
				int alive = _mm_movemask_ps(_mm_cmplt_ps(acc, vBest)) & validMask;
				if (alive == 0) {
					continue;
				}

				if (p.useTrajDir) {
					const SoaDirBlock4& db = dirBase[b];
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd0, sqDiff2(_mm_load_ps(db.trajDirX[0]), _mm_load_ps(db.trajDirY[0]), q.trajDirX[0], q.trajDirY[0])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd1, sqDiff2(_mm_load_ps(db.trajDirX[1]), _mm_load_ps(db.trajDirY[1]), q.trajDirX[1], q.trajDirY[1])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd2, sqDiff2(_mm_load_ps(db.trajDirX[2]), _mm_load_ps(db.trajDirY[2]), q.trajDirX[2], q.trajDirY[2])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd3, sqDiff2(_mm_load_ps(db.trajDirX[3]), _mm_load_ps(db.trajDirY[3]), q.trajDirX[3], q.trajDirY[3])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd4, sqDiff2(_mm_load_ps(db.trajDirX[4]), _mm_load_ps(db.trajDirY[4]), q.trajDirX[4], q.trajDirY[4])));
					// Exact Early-Out #2: skip SoaPoseBlock4 cache lines if all surviving lanes now >= bestCost.
					alive &= _mm_movemask_ps(_mm_cmplt_ps(acc, vBest));
					if (alive == 0) {
						continue;
					}
				}

				const SoaPoseBlock4& pb = poseBase[b];
				const __m128 lx = _mm_sub_ps(_mm_load_ps(pb.lFootX), q.lFootX);
				const __m128 ly = _mm_sub_ps(_mm_load_ps(pb.lFootY), q.lFootY);
				const __m128 lz = _mm_sub_ps(_mm_load_ps(pb.lFootZ), q.lFootZ);
				const __m128 rx = _mm_sub_ps(_mm_load_ps(pb.rFootX), q.rFootX);
				const __m128 ry = _mm_sub_ps(_mm_load_ps(pb.rFootY), q.rFootY);
				const __m128 rz = _mm_sub_ps(_mm_load_ps(pb.rFootZ), q.rFootZ);
				const __m128 footSq = p.relativeFeet ? sqDiff3(lx, ly, lz, rx, ry, rz) :
					_mm_add_ps(lengthSq3(lx, ly, lz), lengthSq3(rx, ry, rz));
				acc = _mm_add_ps(acc, _mm_mul_ps(vWFp, footSq));

				// Exact Early-Out #3: skip footVel + hipsVel if footPos alone eliminated all lanes.
				alive &= _mm_movemask_ps(_mm_cmplt_ps(acc, vBest));
				if (alive == 0) {
					continue;
				}

				const __m128 lVelSq = sqDiff3(_mm_load_ps(pb.lFootVelX), _mm_load_ps(pb.lFootVelY), _mm_load_ps(pb.lFootVelZ), q.lFootVelX, q.lFootVelY, q.lFootVelZ);
				const __m128 rVelSq = sqDiff3(_mm_load_ps(pb.rFootVelX), _mm_load_ps(pb.rFootVelY), _mm_load_ps(pb.rFootVelZ), q.rFootVelX, q.rFootVelY, q.rFootVelZ);
				const __m128 hVelSq = sqDiff3(_mm_load_ps(pb.hipsVelX), _mm_load_ps(pb.hipsVelY), _mm_load_ps(pb.hipsVelZ), q.hipsVelX, q.hipsVelY, q.hipsVelZ);
				acc = _mm_add_ps(acc, _mm_mul_ps(vWFv, _mm_add_ps(lVelSq, rVelSq)));
				acc = _mm_add_ps(acc, _mm_mul_ps(vWHv, hVelSq));

				const __m128 final4 = _mm_max_ps(vZero, acc);
				const int winMask = _mm_movemask_ps(_mm_cmplt_ps(final4, vBest)) & alive;
				if (winMask != 0) {
					alignas(16) float c4[4];
					_mm_store_ps(c4, final4);
					for (int lane = 0; lane < 4; ++lane) {
						if ((winMask & (1 << lane)) && c4[lane] < ioBestCost) {
							const std::uint32_t f = f0 + static_cast<std::uint32_t>(lane);
							const std::uint32_t g = clip.startFrameIndex + f;
							ioBestCost = c4[lane];
							ioBest.clipIndex = static_cast<std::uint16_t>(clipIdx);
							ioBest.localFrame = static_cast<std::uint16_t>(f);
							ioBest.globalFrame = g;
							ioBest.cost = ioBestCost;
							ioBest.switched = (g != currentGlobal);
							vBest = _mm_set1_ps(ioBestCost);
							if (ioBestCost <= 0.0f) {
								return;
							}
						}
					}
				}
			}
		}

		[[nodiscard]] static MatchResult Search(
			const MotionDatabase& db,
			const QueryFeatures&  query,
			std::int32_t          currentClip,
			std::int32_t          currentFrame,
			bool                  forceImmediateSwitch = false,
			const MatchWeights&   w = {}) noexcept
		{
			MatchResult best{};
			if (db.Empty()) {
				return best;
			}

			float bestCost = std::numeric_limits<float>::infinity();
			std::uint32_t currentGlobal = UINT32_MAX;
			float currentCost = std::numeric_limits<float>::infinity();
			auto qCtx = QueryEvalContext::Build(query);
			if (!db.hasDirectionalStops) qCtx.stopStyle = StopStyle::kForward;

			if (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size()) {
				const auto& clip = db.clips[static_cast<std::size_t>(currentClip)];
				// A short walk brake can finish during input debounce. At native
				// walk speed even a 3.4 s approach can still be in Walk_Start.
				// Leave short taps and refacing starts on the ordinary path.
				const bool walking = clip.isLoop || (clip.isStart && clip.turnDir == 0 &&
					currentFrame >= static_cast<std::int32_t>(kWalkStrideFrame));
				qCtx.finishWalkStride = query.walkMode && !query.isMoving &&
					!query.isCrouching && !query.strafeMode && !query.brakingFromSprint && !query.inReversal &&
					qCtx.stopStyle == StopStyle::kForward && clip.gait == ClipGait::kWalk && walking &&
					!clip.isArcLoop && !clip.isTurn && db.hasWalkStop[0] && db.hasWalkStop[1];
				const auto  clampedF = static_cast<std::uint32_t>(
					std::clamp<std::int32_t>(currentFrame, 0, static_cast<std::int32_t>(clip.frameCount) - 1));
				// Some jog cuts reach the normal loop handoff in flight. Let the
				// next foot land so the loop can match a real stance.
				if (clip.isTurn && !clip.isTurn180 && clip.gait == ClipGait::kRunTurn && query.springStops &&
				    qCtx.cruisingForward && qCtx.wantsJogOrFaster && !qCtx.wantsSprint && !forceImmediateSwitch &&
				    !query.slopeState && clampedF + w.nonLoopEndMarginFrames < clip.frameCount &&
				    clampedF >= TurnExitFrame(clip, query) && clampedF < TurnExitFrame(clip, query) + 8u) {
					const auto& step = db.frames[clip.startFrameIndex + clampedF];
					if (std::max(step.contactL, step.contactR) < 0.68f)
						return { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
							clip.startFrameIndex + clampedF, 0.0f, false };
				}
				// Finish the crouched plant, then search for idle before the
				// outgoing clip takes another stride. New input cancels the hold.
				if (query.crouchPivotHeading && !query.slopeState && !query.strafeMode && clip.fps > 0.0f &&
				    clip.isTurn && clip.isTurn180 && clip.isCrouch && clampedF + 4u < clip.frameCount &&
				    std::abs(TurnPhaseMatcher::RemainingYawCcw(db, clip, clampedF / clip.fps)) > 0.085f)
					return { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
						clip.startFrameIndex + clampedF, 0.0f, false };
				// Mover can finish a planted reversal with Stand_Turn. Only do
				// this when a moving pivot has already chosen the turn side.
				if (!qCtx.activelyMoving && !query.isCrouching && !query.strafeMode) {
					if (clip.isStandTurn && clampedF < clip.standTurnSettleFrame && !forceImmediateSwitch)
						return { static_cast<std::uint16_t>(currentClip), static_cast<std::uint16_t>(clampedF),
							clip.startFrameIndex + clampedF, 0.0f, false };
					if (clip.isTurn && clip.isTurn180 && query.springStops && !query.slopeState && query.stopFacing.fromTurn &&
					    qCtx.stopStyle != StopStyle::kForward && query.predictedStopDistM >= 0.0f) {
						// A short stop distance alone can also describe a jog
						// approaching the plant or already pushing off again.
						const bool jog = clip.gait == ClipGait::kRunTurn;
						const auto apex = TurnPhaseMatcher::ApexFrame(db, clip);
						const bool atPlant = !jog || (clampedF >= apex && clampedF - apex < 0.10f * clip.fps);
						if (atPlant && query.predictedStopDistM <= (jog ? 0.12f : 0.05f)) {
							const auto turn = query.stopFacing.turnCw;
							const auto index = db.standingTurns[MotionDatabase::StandingTurnSlot(
								std::abs(turn) >= 135.0f * Math::kDegToRad, turn > 0.0f)];
							if (const auto* turnClip = db.FindPlayableClip(index))
								return { static_cast<std::uint16_t>(index), 0, turnClip->startFrameIndex, 0.0f, true };
						}
					}
				}
				const bool nearEnd = !clip.isLoop &&
				                     (clampedF + w.nonLoopEndMarginFrames >= clip.frameCount);
				const bool stillAllowed =
					IsClipAllowedForQueryCtx(clip, query, qCtx, /*isCurrentClip=*/true, clampedF) &&
					!IsTurn180Cancelled(clip, query, clampedF);

				if (!nearEnd && stillAllowed) {
					currentGlobal = clip.startFrameIndex + clampedF;
					currentCost = ScoreFrame(
						db.frames[currentGlobal], query, w, clip.isLoop,
						/*candIsTurn180Entry=*/false, /*candTurnDir=*/0,
						/*candIsStopEntry=*/false, /*candIsIdle=*/(clip.gait == ClipGait::kIdle), false,
						query.matchPivotTiming ? db.TurnChannels(clip) : nullptr);
					if (!forceImmediateSwitch) {
						float bonus = w.continuationBonus;
						float margin = w.continuationMargin;
						// Strong pivot commitment strictly for 180-deg reversals across their 0 m/s plant
						// apex & exit strides (Walk/Run/Sprint_Turn_180); 90-deg cuts keep normal hysteresis.
						if (clip.isTurn && clip.isTurn180 && query.desiredSpeedXY > 0.5f) {
							std::uint32_t lockStart = 0u, lockEnd = 0u;
							Turn180LockWindow(clip, query, lockStart, lockEnd);
							if (clampedF >= lockStart && clampedF <= lockEnd) {
								bonus = 0.45f;
								margin = 3.50f;
							}
						}
						// Stop / Micro-Step commitment: once decelerating in a Stop or 0.6m Micro-Step clip,
						// stay committed cleanly through the trailing-foot weight-recovery settle frame so the
						// clip visibly lands & settles before crossfading smoothly to Stand_Idle_Loop.
						const bool commitStopOrMicro =
							(clip.isStop && (query.actualSpeedXY > 0.12f || clampedF < StopExitFrame(clip, query))) ||
							(clip.isMicroStep && IsMicroStepStillCommitted(clip, query, clampedF, /*strafeMode=*/false));
						if (commitStopOrMicro && query.desiredSpeedXY < 0.15f) {
							bonus = 0.50f;
							margin = 3.00f;
						}
						// Gait Transition commitment: finish the active acceleration/deceleration push-off
						// smoothly before handing off to the target gait's Loop_F.
						if (clip.isTransition && query.desiredSpeedXY > 0.5f) {
							bonus = 0.55f;
							margin = 2.00f;
						}
						currentCost = std::max(0.0f, currentCost * bonus - margin);
					}
					bestCost = currentCost;
					best.clipIndex = static_cast<std::uint16_t>(currentClip);
					best.localFrame = static_cast<std::uint16_t>(clampedF);
					best.globalFrame = currentGlobal;
					best.cost = currentCost;
					best.switched = false;
					// Every candidate cost is clamped to >= 0.0f and tested with strict '<';
					// when continuation hysteresis already yields 0.0f, no candidate can beat it.
					if (!forceImmediateSwitch && clip.isStart && qCtx.cruisingForward &&
					    clampedF < StartExitFrame(clip, query) && StraightStart(clip, query))
						return best;
					if (bestCost <= 0.0f || (!forceImmediateSwitch && clip.isStop &&
					    clip.stopStyle != StopStyle::kForward && !qCtx.activelyMoving)) {
						return best;
					}
				}
			}

			const std::size_t numClips = db.clips.size();
			const ClipEntry* curClipPtr =
				(currentClip >= 0 && static_cast<std::size_t>(currentClip) < numClips)
					? &db.clips[static_cast<std::size_t>(currentClip)]
					: nullptr;
			const bool currentIsIdle = curClipPtr && (curClipPtr->gait == ClipGait::kIdle);
			const bool currentIsStart = curClipPtr && curClipPtr->isStart;
			const bool sprintBrake = curClipPtr && curClipPtr->isStop && curClipPtr->gait == ClipGait::kSprint;
			const std::uint32_t curFrameU = static_cast<std::uint32_t>(std::max(0, currentFrame));
			const bool currentIsActiveStop =
				curClipPtr && query.desiredSpeedXY < 0.15f &&
				((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || curFrameU < StopExitFrame(*curClipPtr, query))) ||
				 (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, query, curFrameU, /*strafeMode=*/false)));
			const bool currentIsTransition = curClipPtr && curClipPtr->isTransition;
			// Once committed into a 180-deg reversal apex (Walk/Run/Sprint_Turn_180), finish the turn
			// cleanly without mid-pivot swapping to another Turn_180 variant or aborting at 0 m/s.
			bool currentIsLockedTurn180 = false;
			if (curClipPtr && curClipPtr->isTurn && curClipPtr->isTurn180 && query.desiredSpeedXY > 0.5f) {
				const auto cf = static_cast<std::uint32_t>(std::max(0, currentFrame));
				std::uint32_t lockStart = 0u, lockEnd = 0u;
				Turn180LockWindow(*curClipPtr, query, lockStart, lockEnd);
				currentIsLockedTurn180 = (cf >= lockStart && cf <= lockEnd) &&
				                         !IsTurn180Cancelled(*curClipPtr, query, cf);
				if (currentIsLockedTurn180 && !forceImmediateSwitch && currentGlobal != UINT32_MAX) {
					return best;
				}
			}
			// Prevent same-direction 90-deg turn variant hopping mid-plant (e.g. Sprint_Turn_090_R_Lfoot ->
			// Sprint_Turn_090_R_Rfoot when steering with mouse during a right cut), while still allowing
			// opposite-direction S-turns (R -> L), 180-deg reversals, or straightening back into Loop_F.
			std::int8_t curActiveTurn90Dir = 0;
			if (curClipPtr && curClipPtr->isTurn && !curClipPtr->isTurn180 && query.desiredSpeedXY > 0.5f) {
				const auto cf = static_cast<std::uint32_t>(std::max(0, currentFrame));
				const std::uint32_t lockEnd = (curClipPtr->gait == ClipGait::kCrouch)
					? 54u
					: ((curClipPtr->gait == ClipGait::kWalk)
						? 50u
						: ((curClipPtr->gait == ClipGait::kSprint) ? 36u : 40u));
				if (cf < lockEnd) {
					curActiveTurn90Dir = curClipPtr->turnDir;
				}
			}
			// Source loop gait ID (1=Walk loop, 2=Run loop, 3=Sprint loop, 0=non-loop/turn/start/stop):
			// Gait Transition clips ONLY fire out of their matching source cruise loop (UE 5.8 Chooser edge),
			// preventing false Walk_to_Run triggers on A/D tap dips or Run_to_Sprint hijacking Sprint_Turn_180.
			std::uint8_t curLoopGait = 0u;
			if (curClipPtr && curClipPtr->isLoop) {
				if (curClipPtr->gait == ClipGait::kWalk) curLoopGait = 1u;
				else if (curClipPtr->gait == ClipGait::kRunLoop) curLoopGait = 2u;
				else if (curClipPtr->gait == ClipGait::kSprint) curLoopGait = 3u;
			}

			// Prevent double-start hopping (e.g. Reface_Start_180 -> Reface_Start_090 -> Start_F, or
			// Rfoot <-> Lfoot ping-pong mid-turn) during a steady launch or same-direction turn, while
			// releasing immediately when the player flips turn direction or a near-stationary character's
			// Start clip genuinely outruns them past frame 12.
			bool lockOtherStarts = false;
			if (currentIsStart && !forceImmediateSwitch && currentGlobal != UINT32_MAX && currentFrame < 24) {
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
				lockOtherStarts = trajOk && speedInSync && angleOk;
			}
			// Only rewind an active Start clip back into its standstill entry window when the capsule is
			// genuinely near-stationary (< 0.85 mocap speed) AND the clip has outrun it — NEVER rewind a
			// moving 1.2..2.1 m/s character back to frame 0..2 standstill.
			const bool allowSelfStartReset =
				currentIsStart && !lockOtherStarts && currentGlobal != UINT32_MAX &&
				(query.smoothedSpeedXY < 0.85f) &&
				(db.frames[currentGlobal].rootSpeedXY > query.smoothedSpeedXY + 0.90f);

			const float normSpd = query.actualSpeedXY / std::max(0.30f, query.speedScale);
			const float tapVx = query.trajPosXY[1][0] - query.trajPosXY[0][0];
			const float tapVy = query.trajPosXY[1][1] - query.trajPosXY[0][1];
			const float tapVLen = std::sqrt(tapVx * tapVx + tapVy * tapVy);
			const float futureStopDist = std::sqrt(
				query.trajPosXY[4][0] * query.trajPosXY[4][0] +
				query.trajPosXY[4][1] * query.trajPosXY[4][1]);
			// Holstered 0.6m micro-steps fire ONLY when the capsule genuinely still has >= 0.20 m
			// of remaining stopping coast (never on quick Responsive taps that stop within 2-9 cm,
			// which fall back cleanly to normal Walk_Stop / Idle instead of stepping 0.6m in place).
			// Brief standstill taps qualify only early in a Start clip (< 0.37 s),
			// never after a sustained walk/run stride has already developed inside Walk_Start_F.
			const bool tapQualifiesFromIdle = currentIsIdle && (normSpd >= 0.40f) && (tapVLen >= 0.10f);
			const bool tapQualifiesFromStart = currentIsStart && (curFrameU < 22u) && (normSpd >= 0.25f) && (tapVLen >= 0.06f);
			const bool useMicroStepTap = db.hasMicroStepClips && !qCtx.activelyMoving && !query.isCrouching &&
			                             (tapQualifiesFromIdle || tapQualifiesFromStart) &&
			                             (normSpd <= 2.35f) && (futureStopDist >= 0.20f);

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
				if (currentIsLockedTurn180 && !forceImmediateSwitch &&
				    static_cast<std::int32_t>(c) != currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				if (curActiveTurn90Dir != 0 && !forceImmediateSwitch &&
				    clip.isTurn && !clip.isTurn180 &&
				    clip.turnDir == curActiveTurn90Dir &&
				    static_cast<std::int32_t>(c) != currentClip) {
					continue;
				}
				if (curActiveTurn90Dir != 0 && clip.isStart && clip.turnDir == curActiveTurn90Dir &&
				    ((query.springStops && !forceImmediateSwitch && !query.inReversal) ||
				     (query.matchPivotTiming && query.desiredFacingDeltaCw * curActiveTurn90Dir > 0.0f)))
					continue;
				if (clip.isTransition && static_cast<std::int32_t>(c) != currentClip) {
					if (curClipPtr && curLoopGait != clip.transFromGait) {
						continue;
					}
				}
				float microStepDirPenalty = 0.0f;
				if (clip.isMicroStep && static_cast<std::int32_t>(c) != currentClip) {
					if (!useMicroStepTap) {
						continue;
					}
					const float dirDot = (tapVx * clip.microStepDirX + tapVy * clip.microStepDirY) / tapVLen;
					if (dirDot < 0.70f) {
						continue;
					}
					microStepDirPenalty = (1.0f - dirDot) * 16.0f;
				}
				if (clip.isStop && static_cast<std::int32_t>(c) != currentClip && useMicroStepTap) {
					continue;
				}
				// Never enter a Stop skid directly out of stationary Idle on a micro-tap / bump.
				if (currentIsIdle && clip.isStop && query.actualSpeedXY < 0.85f) {
					continue;
				}
				// Prevent mid-stop clip hopping (e.g. Sprint_Stop -> Run_Stop -> Walk_Stop -> premature Idle):
				// finish the committed stop or micro-step clip smoothly through braking AND trailing-foot settle.
				if (currentIsActiveStop && (!forceImmediateSwitch || FullForwardStop(*curClipPtr, query)) &&
				    static_cast<std::int32_t>(c) != currentClip &&
				    (clip.isStop || clip.isMicroStep || clip.gait == ClipGait::kIdle)) {
					continue;
				}
				// Prevent double-start hopping (e.g. Reface_Start_090 -> Start_F -> Loop_F) during steady launches.
				if (lockOtherStarts && clip.isStart && static_cast<std::int32_t>(c) != currentClip) {
					continue;
				}
				// Never let a standstill Start/Reface_Start clip hijack an active Cruise Loop while still
				// moving above the loop's sustain floor (eliminates 1.8..2.2 m/s Run_Loop -> Reface_Start snaps).
				if (curLoopGait != 0u && !forceImmediateSwitch && !query.inReversal &&
				    clip.isStart && currentGlobal != UINT32_MAX) {
					continue;
				}
				// Prevent transition-to-transition hopping on the same gait switch.
				if (currentIsTransition && !forceImmediateSwitch &&
				    clip.isTransition && static_cast<std::int32_t>(c) != currentClip) {
					continue;
				}
				// During steady periodic searches, never jump between strides inside the same clip
				// (eliminates multi-cycle loop ping-pong like Run_Loop f45 <-> f64), except when an
				// active Start clip reversed or outran the capsule and needs to rewind into f=0..14.
				const bool selfStartRewind = allowSelfStartReset && (static_cast<std::int32_t>(c) == currentClip);
				if (!forceImmediateSwitch && !selfStartRewind &&
				    static_cast<std::int32_t>(c) == currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = 0u;
				EntryFrameWindow(clip, (static_cast<std::int32_t>(c) == currentClip) && !selfStartRewind, w, startInclusive, endExclusive, query.crispStops);
				if (static_cast<std::int32_t>(c) != currentClip) {
					// The late turn spends less time approaching its plant,
					// then rotates through the push-off. Keep a small search
					// window so pose cost can still choose the entry frame.
					if (query.SprintPlant(clip) && clip.fps > 0.f) {
						const float approach = clip.turnsAfterPlant ? 0.33f : 0.43f;
						const float speed = std::clamp(query.smoothedSpeedXY / Movement::kSprintSpeedMps, 0.0f, 1.0f);
						const float leadSec = sprintBrake ? std::lerp(0.15f, approach, speed) : approach;
						const auto lead = static_cast<std::uint32_t>(std::round(clip.fps * leadSec));
						if (clip.apexFrame >= lead) {
							const auto first = clip.apexFrame - lead;
							if (first >= startInclusive && first < endExclusive) {
								startInclusive = first;
								endExclusive = std::min(endExclusive, first + 3u);
							}
						}
					}
					// Mover enters the walk reversal near the end of the
					// authored window, just before the support foot plants.
					if (query.springStops && clip.isTurn && clip.isTurn180 && clip.gait == ClipGait::kWalk &&
					    clip.hasBakedEntryWindow && endExclusive > 3u)
						startInclusive = std::max(startInclusive, endExclusive - 3u);
					if (query.springStops && clip.isTurn && clip.isTurn180 && clip.gait == ClipGait::kRunTurn &&
					    clip.hasBakedEntryWindow && endExclusive > 0u) {
						// Leave up to one approach step before the planted foot.
						const auto apex = TurnPhaseMatcher::ApexFrame(db, clip);
						const auto lead = static_cast<std::uint32_t>(std::round(0.30f * clip.fps));
						if (apex > lead) startInclusive = std::max(startInclusive, std::min(apex - lead, endExclusive - 1u));
					}
					if (clip.isStop && !clip.isMicroStep && query.desiredSpeedXY < 0.15f && query.predictedStopDistM >= 0.0f) {
						const std::uint32_t origStart = startInclusive;
						const std::uint32_t origEnd = endExclusive;
						StopDistanceMatcher::AdjustStopEntryWindowForDistance(
							db, clip, query.predictedStopDistM, StopSettleFrame(clip), startInclusive, endExclusive);
						// Stay within one or two frames of a playable stride. A late
						// pose match can already be planted before the incoming jog lifts.
						if (IsSpringRunStop(clip, query) && query.predictedStopTimeSec > 0.0f &&
						    endExclusive > startInclusive && clip.stopZeroSpeedFrame > 0u) {
							const float remaining = query.predictedStopTimeSec * clip.fps;
							const float zero = static_cast<float>(clip.stopZeroSpeedFrame);
							const auto first = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 1.18f - 0.25f));
							const auto last = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 0.88f + 1.0f));
							startInclusive = std::clamp(first, startInclusive, endExclusive - 1u);
							endExclusive = std::clamp(last + 1u, startInclusive + 1u, endExclusive);
						}
						// A short, hard brake can cover the same distance as a long
						// walking plant. Skip frames too early to finish at the rate cap.
						if (query.crispStops && clip.gait == ClipGait::kWalk && query.predictedStopTimeSec > 0.0f &&
						    endExclusive > startInclusive && clip.stopZeroSpeedFrame > 0u) {
							const float brakeFrames = query.predictedStopTimeSec * clip.fps;
							const float frames = brakeFrames * (qCtx.lightJogStop ? 1.15f : 1.32f);
							if (frames < clip.stopZeroSpeedFrame) {
								const auto first = clip.stopZeroSpeedFrame - static_cast<std::uint32_t>(frames);
								if (qCtx.lightJogStop && origEnd > origStart) {
									// Keep enough frames for the swing to land with the capsule
									// even when a crisp jog stop travels less distance than Walk_Stop's
									// authored prefix at mocap jog speed.
									const auto last = clip.stopZeroSpeedFrame - static_cast<std::uint32_t>(brakeFrames * 0.88f);
									startInclusive = std::clamp(first, origStart, origEnd - 1u);
									endExclusive = std::clamp(last + 1u, startInclusive + 1u, origEnd);
								} else {
									startInclusive = std::clamp(first, startInclusive, endExclusive - 1u);
								}
							}
						}
					}
					AdvanceShortStopEntryWindow(db, clip, query, futureStopDist, /*strafeMode=*/false, startInclusive, endExclusive);
					// Search the heel strike even if a short capsule brake would
					// otherwise jump past it. Both feet can still compete mid-swing.
					if (FullForwardStop(clip, query) && clip.gait == ClipGait::kWalk && clip.hasBakedEntryWindow) {
						endExclusive = clip.entryEndFrame;
						startInclusive = std::max(clip.entryStartFrame, endExclusive - std::min(4u, endExclusive));
					}
					if (curClipPtr && FullForwardStop(*curClipPtr, query) && clip.gait == ClipGait::kIdle &&
					    !clip.isIdleBreak && clip.frameCount > 7u && !query.isMoving) {
						startInclusive = 7u;
						endExclusive = 8u;
					}
					// Begin forward starts with both feet on the ground.
					// Score both leads before either leg has swung.
					if ((currentIsIdle || (curClipPtr && curClipPtr->isStop && curClipPtr->stopStyle == StopStyle::kForward)) &&
					    clip.isStart && clip.turnDir == 0 && !query.inReversal && !query.strafeMode &&
					    (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kRunStart) && startInclusive == 0u) {
						if (clip.gait == ClipGait::kWalk && curClipPtr->walkLiftFrame &&
						    curFrameU < curClipPtr->stopRecoveryFrame && clip.frameCount > 7) {
							// Frame zero is nearly identical for the two starts. Look
							// ahead to the first step to avoid lifting the support foot.
							const bool leftPlant = (curClipPtr->walkSupport == 0) == (curFrameU < curClipPtr->walkLiftFrame);
							const auto& step = db.frames[clip.startFrameIndex + 7];
							if ((leftPlant ? step.contactL : step.contactR) < 0.42f) continue;
						}
						endExclusive = 1u;
					}
					if (clip.RefacingStop() && db.frameRemainingYawCcw.size() == db.frames.size()) {
						// Distance matching can push a short brake past the authored
						// entry window and skip the pivot's weight shift.
						// After push-off the sprint has already covered the approach.
						// Enter as late as the baked window and remaining yaw allow.
						const bool pushedOff = query.stopFacing.SprintPivot() &&
							query.stopFacing.approachSpeed < 0.f && clip.gait == ClipGait::kRunStop && clip.hasBakedEntryWindow;
						if (pushedOff) {
							endExclusive = std::min(clip.frameCount, clip.entryEndFrame);
						} else if ((query.stopFacing.fromTurn || query.crispStops) && clip.hasBakedEntryWindow) {
							endExclusive = std::min(endExclusive, clip.entryEndFrame);
						}
						// A short brake can otherwise enter after the turn has already
						// happened. Leave enough yaw for the planted pivot to play.
						const auto* yaw = db.frameRemainingYawCcw.data() + clip.startFrameIndex;
						const float minimum = 0.72f * std::abs(yaw[0]);
						while (endExclusive > 1 && std::abs(yaw[endExclusive - 1]) < minimum) --endExclusive;
						if (endExclusive) startInclusive = pushedOff ? endExclusive - 1u : std::min(startInclusive, endExclusive - 1u);
					}
				}

				// Hoist all clip-constant scoring weights and base penalties outside the per-frame loop.
				const float transitionBias = clip.isTransition ? -0.85f : 0.0f;
				const bool isTurn180Entry = clip.isTurn && clip.isTurn180 && (static_cast<std::int32_t>(c) != currentClip);
				const bool isStopEntry = clip.isStop && (static_cast<std::int32_t>(c) != currentClip) && (query.desiredSpeedXY < 0.15f);
				const bool isMicroStepEntry = clip.isMicroStep && (static_cast<std::int32_t>(c) != currentClip) && (query.desiredSpeedXY < 0.15f);
				const bool isStartEntry = clip.isStart && (static_cast<std::int32_t>(c) != currentClip || selfStartRewind);
				const bool revEntry = isTurn180Entry && qCtx.sharpRev180;
				const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && (query.desiredSpeedXY < 0.15f) && (query.actualSpeedXY < 0.25f);
				const bool startTrajBoost = isStartEntry && (query.desiredSpeedXY > 0.5f);

				const bool shortOrStartStop = isStopEntry && (currentIsStart || query.actualSpeedXY < 1.80f);
				const float tpScale = idlePoseOnly ? 0.0f : (revEntry ? 0.35f : (isStopEntry ? 0.22f : (isMicroStepEntry ? 0.65f : (startTrajBoost ? 1.35f : 1.0f))));
				const bool  useTrajDir = !revEntry && !idlePoseOnly && !isMicroStepEntry;
				const float fpScale = revEntry ? 3.5f : (shortOrStartStop ? 5.5f : (isStopEntry ? 4.2f : (isMicroStepEntry ? 2.2f : 1.0f)));
				// During short Start -> Stop releases, foot velocities are about to decelerate/plant rather
				// than continue accelerating; prioritize foot position continuity so MotionMatcher never
				// picks the opposite leg 40 cm away just to match outgoing Start swing velocity.
				const float fvScale = revEntry ? 2.0f : (shortOrStartStop ? 0.60f : (isStopEntry ? 2.2f : (isMicroStepEntry ? 1.5f : 1.0f)));
				const float rsScale = isStopEntry ? 0.20f : (isMicroStepEntry ? 0.50f : 1.0f);
				const float vol = (!isStopEntry && !isStartEntry && !isMicroStepEntry)
					? std::clamp(query.intentVolatility, 0.0f, 1.0f)
					: 0.0f;
				const float farScale3 = 1.0f - 0.35f * vol;
				const float farScale4 = 1.0f - 0.65f * vol;
				const float futDispVolScale = 1.0f - 0.30f * vol;

				const float wTp0 = w.trajPos[0] * tpScale;
				const float wTp1 = w.trajPos[1] * tpScale;
				const float wTp2 = w.trajPos[2] * tpScale;
				const float wTp3 = w.trajPos[3] * farScale3 * tpScale;
				const float wTp4 = w.trajPos[4] * farScale4 * tpScale;
				const float wTd0 = w.trajDir[0];
				const float wTd1 = w.trajDir[1];
				const float wTd2 = w.trajDir[2];
				const float wTd3 = w.trajDir[3] * farScale3;
				const float wTd4 = w.trajDir[4] * farScale4;
				const float wFd = w.futureDisp * futDispVolScale * tpScale;
				// Use the same gait's pivot distribution for cuts, half-turns
				// and refacing starts. Both ankles share a velocity channel.
				const auto* turn = query.matchPivotTiming ? db.TurnChannels(clip) : nullptr;
				const float wFp = w.footPos * (turn ? turn->separation : fpScale);
				const float wFv = w.footVel * (turn ? turn->velocity : fvScale);
				const float wHv = w.hipsVel;
				const float wRs = w.rootSpeed * rsScale;

				float clipBasePenalty = microStepDirPenalty;
				// Favor a sprint plant on the leading foot. Crouched Mover
				// turns consistently start rotating before the foot lands.
				if (revEntry && query.matchPivotTiming && clip.isTurn && clip.isTurn180 && clip.apexFrame < clip.frameCount) {
					const auto& plant = db.frames[clip.startFrameIndex + clip.apexFrame];
					if (query.SprintPlant(clip)) {
						const float lead = query.lFootLocal[1] - query.rFootLocal[1];
						// While already braking, finish the forward step first.
						const float mismatch = sprintBrake ? (clip.turnsAfterPlant ? 0.f : 1.f) :
							Math::Smoothstep(0.0f, 0.18f, lead * (plant.contactR - plant.contactL));
						clipBasePenalty += 24.0f * mismatch;
					} else if (clip.gait == ClipGait::kCrouch && db.hasPrecomputedMeta) {
						const float remaining = std::abs(db.frameRemainingYawCcw[clip.startFrameIndex + clip.apexFrame]);
						clipBasePenalty += 50.0f * Math::Smoothstep(2.65f, 3.f, remaining);
					}
				}
				if (isStopEntry && query.stopFacing.SprintPivot() && clip.RefacingStop() && clip.stopFoot) {
					const auto& stop = query.stopFacing;
					// Mirror the stance into turn space. At speed the leading
					// foot decides the plant. As the feet come level the other
					// foot can take the next braking step.
					const float stride = (query.rFootLocal[1] - query.lFootLocal[1]) * std::copysign(1.f, stop.turnCw);
					const bool crossing = stop.approachSpeed > 4.7f ? (stop.turnsAfterPlant ? stride > .32f : stride < -.32f) :
						(stop.turnsAfterPlant && stop.approachSpeed > 0.f && stride < .8f &&
						 std::abs(query.rFootLocal[2] - query.lFootLocal[2]) < 0.16f);
					const bool outside = clip.gait == ClipGait::kRunStop && (stop.turnsAfterPlant != crossing);
					const bool opposite = stop.turnCw * clip.stopFoot < 0.f;
					if (outside != opposite) clipBasePenalty += 24.f;
				}
				// A raised swing foot may still be behind the stance foot at release.
				// Prefer its upcoming plant, using the contact at the end of braking.
				if (qCtx.lightJogStop && isStopEntry && clip.gait == ClipGait::kWalk &&
				    clip.stopZeroSpeedFrame > 0u && clip.stopZeroSpeedFrame < clip.frameCount) {
					const auto& plant = db.frames[clip.startFrameIndex + clip.stopZeroSpeedFrame];
					const float swing = query.rFootLocal[2] - query.lFootLocal[2];
					if (swing * (plant.contactR - plant.contactL) < 0.0f) {
						// One tick earlier the incoming foot is still low. Distinguish
						// the two leads before the trailing leg starts its next swing.
						const float bias = query.earlyJogStop ? Math::Smoothstep(0.02f, 0.12f, std::abs(swing)) :
							Math::Smoothstep(0.06f, 0.25f, std::abs(swing));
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

				const bool checkSelfSkip = (static_cast<std::int32_t>(c) == currentClip);
				const bool useStopDistCost =
					isStopEntry && !clip.isMicroStep && query.predictedStopDistM >= 0.0f &&
					clip.stopZeroSpeedFrame > 0u &&
					db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;

				const float stopDistanceWeight = query.springStops ? 4.0f * w.stopDist : w.stopDist;
				if (useSimdIndex) {
					ClipScoreParams sp{};
					sp.basePlusBias = clipBasePenalty + transitionBias;
					sp.wTp[0] = wTp0;
					sp.wTp[1] = wTp1;
					sp.wTp[2] = wTp2;
					sp.wTp[3] = wTp3;
					sp.wTp[4] = wTp4;
					sp.wTd[0] = wTd0;
					sp.wTd[1] = wTd1;
					sp.wTd[2] = wTd2;
					sp.wTd[3] = wTd3;
					sp.wTd[4] = wTd4;
					sp.wFd = wFd;
					sp.wRs = wRs;
					sp.wStopDist = stopDistanceWeight;
					sp.relativeFeet = turn != nullptr;
					sp.wFp = wFp;
					sp.wFv = wFv;
					sp.wHv = wHv;
					sp.useTrajPos = (tpScale > 0.0f);
					sp.useTrajDir = useTrajDir;
					sp.useStopDist = useStopDistCost;

					ScoreClipWindowSimd4(
						db, c, clip, qSimd, sp,
						startInclusive, endExclusive,
						checkSelfSkip, selfStartRewind,
						currentFrame, w.sameClipMinJumpFrames,
						currentGlobal, bestCost, best);
					if (bestCost <= 0.0f) {
						return best;
					}
					continue;
				}

				const MmdbFrame* const clipFrames = db.frames.data() + clip.startFrameIndex;
				const float* const clipRemStopDist = useStopDistCost
					? (db.frameRemainingStopDistM.data() + clip.startFrameIndex)
					: nullptr;

				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					if (checkSelfSkip) {
						if (selfStartRewind) {
							if (static_cast<std::int32_t>(f) >= currentFrame - 1) {
								continue;
							}
						} else if (std::abs(static_cast<std::int32_t>(f) - currentFrame) <= w.sameClipMinJumpFrames) {
							continue;
						}
					}
					const MmdbFrame& cand = clipFrames[f];

					// The remaining foot and hip costs are nonnegative, so the partial
					// cost plus transition bias is a lower bound.
					float partial = clipBasePenalty;
					{
						const float px0 = cand.trajPosXY[0][0] - query.trajPosXY[0][0];
						const float py0 = cand.trajPosXY[0][1] - query.trajPosXY[0][1];
						const float px1 = cand.trajPosXY[1][0] - query.trajPosXY[1][0];
						const float py1 = cand.trajPosXY[1][1] - query.trajPosXY[1][1];
						const float px2 = cand.trajPosXY[2][0] - query.trajPosXY[2][0];
						const float py2 = cand.trajPosXY[2][1] - query.trajPosXY[2][1];
						const float px3 = cand.trajPosXY[3][0] - query.trajPosXY[3][0];
						const float py3 = cand.trajPosXY[3][1] - query.trajPosXY[3][1];
						const float px4 = cand.trajPosXY[4][0] - query.trajPosXY[4][0];
						const float py4 = cand.trajPosXY[4][1] - query.trajPosXY[4][1];
						partial += wTp0 * (px0 * px0 + py0 * py0)
						         + wTp1 * (px1 * px1 + py1 * py1)
						         + wTp2 * (px2 * px2 + py2 * py2)
						         + wTp3 * (px3 * px3 + py3 * py3)
						         + wTp4 * (px4 * px4 + py4 * py4);
					}
					if (useTrajDir) {
						const float dx0 = cand.trajDirXY[0][0] - query.trajDirXY[0][0];
						const float dy0 = cand.trajDirXY[0][1] - query.trajDirXY[0][1];
						const float dx1 = cand.trajDirXY[1][0] - query.trajDirXY[1][0];
						const float dy1 = cand.trajDirXY[1][1] - query.trajDirXY[1][1];
						const float dx2 = cand.trajDirXY[2][0] - query.trajDirXY[2][0];
						const float dy2 = cand.trajDirXY[2][1] - query.trajDirXY[2][1];
						const float dx3 = cand.trajDirXY[3][0] - query.trajDirXY[3][0];
						const float dy3 = cand.trajDirXY[3][1] - query.trajDirXY[3][1];
						const float dx4 = cand.trajDirXY[4][0] - query.trajDirXY[4][0];
						const float dy4 = cand.trajDirXY[4][1] - query.trajDirXY[4][1];
						partial += wTd0 * (dx0 * dx0 + dy0 * dy0)
						         + wTd1 * (dx1 * dx1 + dy1 * dy1)
						         + wTd2 * (dx2 * dx2 + dy2 * dy2)
						         + wTd3 * (dx3 * dx3 + dy3 * dy3)
						         + wTd4 * (dx4 * dx4 + dy4 * dy4);
					}
					{
						const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - qCtx.qDispX;
						const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - qCtx.qDispY;
						partial += wFd * (ddx * ddx + ddy * ddy);
					}
					{
						const float spdErr = cand.rootSpeedXY - query.smoothedSpeedXY;
						partial += wRs * (spdErr * spdErr);
					}
					if (clipRemStopDist) {
						const float distErr = clipRemStopDist[f] - query.predictedStopDistM;
						partial += stopDistanceWeight * (distErr * distErr);
					}

					if (partial + transitionBias >= bestCost) {
						continue;
					}

					partial += wFp * FootPositionError(cand, query, turn != nullptr);
					partial += wFv * (DistanceSquared(cand.lFootVel, query.lFootVel) + DistanceSquared(cand.rFootVel, query.rFootVel));
					partial += wHv * DistanceSquared(cand.hipsVel, query.hipsVel);

					const float cost = std::max(0.0f, partial + transitionBias);
					if (cost < bestCost) {
						const std::uint32_t g = clip.startFrameIndex + f;
						bestCost = cost;
						best.clipIndex = static_cast<std::uint16_t>(c);
						best.localFrame = static_cast<std::uint16_t>(f);
						best.globalFrame = g;
						best.cost = cost;
						best.switched = (g != currentGlobal);
					}
				}
			}

			return best;
		}

		// =========================================================================
		// Weapon-Drawn / Combat 8-Way Camera-Facing Strafe Motion Matcher
		// (Operates on combat.mmdb M_Neutral_* clips; leaves holstered Search() unchanged.)
		// =========================================================================

		[[nodiscard]] static std::uint32_t StrafeStopSettleFrame(const ClipEntry& clip) noexcept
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

		[[nodiscard]] static std::uint32_t StrafePivotExitFrame(const ClipEntry& clip) noexcept
		{
			const std::uint32_t endCap = (clip.frameCount > 6u) ? (clip.frameCount - 6u) : clip.frameCount;
			const std::uint32_t base = (clip.apexFrame > 0u) ? clip.apexFrame : 28u;
			return std::min<std::uint32_t>(endCap, base + 18u);
		}

		static void StrafeEntryFrameWindow(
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
			if (clip.isStandTurn) {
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
			if (clip.isStart) {
				if (clip.hasBakedEntryWindow && (clip.entryEndFrame > clip.entryStartFrame)) {
					outStart = std::min<std::uint32_t>(clip.entryStartFrame, clip.frameCount - 1u);
					outEnd = std::clamp<std::uint32_t>(clip.entryEndFrame, outStart + 1u, std::min<std::uint32_t>(outEnd, outStart + 14u));
				} else {
					outStart = 0u;
					outEnd = std::min<std::uint32_t>(outEnd, 12u);
				}
				return;
			}
			if (clip.isPivot || clip.isBoxCut) {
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
				return;
			}
			if (clip.isMicroStep) {
				outStart = 0u;
				outEnd = std::min<std::uint32_t>(outEnd, 12u);
				return;
			}
			if (clip.isStop) {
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
				return;
			}
			if (clip.isTransition) {
				std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
				TransitionWindow(clip, tStart, tEnd, tExit);
				outStart = clampStart(tStart);
				outEnd = std::min<std::uint32_t>(outEnd, tEnd + 1u);
			}
		}

		struct StrafeEvalContext
		{
			bool         activelyMoving = false;
			bool         wantsSprint = false;
			bool         wantsWalk = false;
			bool         wantsRun = false;
			std::uint8_t desiredGait = 0u;
			bool         stationaryTurn = false;
			std::int8_t  wantTurnDir = 0;
			bool         hasBoxCutForGait = true;
			bool         hasPivotForGait = true;

			[[nodiscard]] static StrafeEvalContext Build(
				const QueryFeatures&  q,
				const MotionDatabase* db = nullptr) noexcept
			{
				StrafeEvalContext ctx{};
				ctx.activelyMoving = q.isMoving && (q.desiredSpeedXY > 0.15f);
				ctx.wantsSprint = !q.isCrouching && ctx.activelyMoving && q.sprintHeld && (q.moveLocalY > 0.25f);
				ctx.wantsWalk = !q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint &&
				                (q.walkMode || q.desiredSpeedXY <= 2.35f);
				ctx.wantsRun = !q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint && !ctx.wantsWalk;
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
						if (!q.isCrouching) {
							const bool matchGait =
								(ctx.wantsWalk && c.gait == ClipGait::kWalk) ||
								(ctx.wantsSprint && c.gait == ClipGait::kSprint) ||
								(ctx.wantsRun && (c.gait == ClipGait::kRunLoop || c.gait == ClipGait::kRunStart || c.gait == ClipGait::kRunTurn));
							if (!matchGait) continue;
						}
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
		};

		[[nodiscard]] static bool IsClipAllowedForStrafeCtx(
			const ClipEntry&         clip,
			const QueryFeatures&     q,
			const StrafeEvalContext& ctx,
			bool                     isCurrentClip = false,
			std::uint32_t            curFrame = 0) noexcept
		{
			if (clip.RequiresGroundSelector() || clip.isIdleBreak || clip.isStanceTransition || clip.isJump || clip.isSlide || clip.isArcLoop || clip.isTurn) {
				return false;
			}
			if (clip.isCrouch != q.isCrouching) {
				return false;
			}

			const bool activelyMoving = ctx.activelyMoving;
			const bool wantsSprint = ctx.wantsSprint;
			const bool wantsWalk = ctx.wantsWalk;
			const bool wantsRun = ctx.wantsRun;
			const std::uint8_t desiredGait = ctx.desiredGait;

			// 1. Stationary Turn-In-Place (Stand_Turn / Crouch_Idle_Turn):
			//    Triggered strictly by true camera-to-visual-feet yaw gap (`turnInPlaceDeltaCw`,
			//    immune to Starfield's -27 deg capsule counter-windup), commits through full 2-foot
			//    standTurnSettleFrame, then hands cleanly to Idle with zero phantom extra steps.
			if (clip.isStandTurn) {
				if (activelyMoving || q.actualSpeedXY >= 0.35f) {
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

			// 2. Idle Loops (Stand_Idle_Loop / Crouch_Idle_Loop):
			if (clip.gait == ClipGait::kIdle) {
				if (activelyMoving || (!isCurrentClip && q.actualSpeedXY >= 0.35f)) {
					return false;
				}
				return true;
			}

			// 3. Gait Transitions (Walk <-> Run for moving ADS toggle, Run <-> Sprint):
			if (clip.isTransition) {
				if (q.isCrouching || !activelyMoving || q.strafeReversal || q.strafeCut90 || q.moveLocalY <= 0.35f) {
					return false;
				}
				if (clip.transToGait != desiredGait) {
					return false;
				}
				std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
				TransitionWindow(clip, tStart, tEnd, tExit);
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

			// 4a. Avoidance 0.6m Micro-Steps (brief WASD sub-step taps released from standstill Idle/Start):
			//     Never hijack sustained movement (yield immediately on WASD); never step in place once
			//     stopped before the clip finishes its forward travel stride.
			if (clip.isMicroStep) {
				if (activelyMoving || q.isCrouching) {
					return false;
				}
				if (isCurrentClip) {
					return IsMicroStepStillCommitted(clip, q, curFrame, /*strafeMode=*/true);
				}
				return q.actualSpeedXY >= 0.28f && q.actualSpeedXY <= 2.35f;
			}

			// 4. 8-Way Stops (Walk_Stop / Run_Stop / Sprint_Stop / Crouch_Stop):
			if (clip.isStop) {
				if (activelyMoving) {
					return false;
				}
				if (isCurrentClip && q.actualSpeedXY < 0.12f && curFrame >= StrafeStopSettleFrame(clip)) {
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

			// Remaining clip types (Loops, Starts, Pivots) require active movement input.
			if (!activelyMoving) {
				return false;
			}

			// 5. Strict Gait Bucket Separation (Walk/ADS vs Run/Hipfire vs Sprint vs Crouch):
			if (!q.isCrouching) {
				const bool clipIsWalk = (clip.gait == ClipGait::kWalk);
				const bool clipIsSprint = (clip.gait == ClipGait::kSprint);
				const bool clipIsRun = (clip.gait == ClipGait::kRunLoop ||
				                        clip.gait == ClipGait::kRunStart ||
				                        clip.gait == ClipGait::kRunTurn);
				if (wantsSprint && !clipIsSprint) return false;
				if (wantsWalk && !clipIsWalk) return false;
				if (wantsRun && !clipIsRun) return false;
			}

			// 6. 8-Way 180-deg Pivots (F_B, B_F, LL_RL, RL_LL, FL_BR, BR_FL, FR_BL, BL_FR)
			//    & 90-deg Strafe Box Cuts (F_LL, F_RL, LL_F, RL_F, B_LL, B_RL, LL_B, RL_B):
			if (clip.isPivot) {
				if (isCurrentClip) {
					return curFrame < StrafePivotExitFrame(clip);
				}
				const float minPivotSpd = (q.isCrouching || wantsWalk) ? 1.05f : 1.45f;
				return q.strafeReversal && (q.actualSpeedXY >= minPivotSpd);
			}
			if (clip.isBoxCut) {
				if (isCurrentClip) {
					return curFrame < StrafePivotExitFrame(clip);
				}
				const float minCutSpd = (q.isCrouching || wantsWalk) ? 1.00f : 1.45f;
				return q.strafeCut90 && (q.actualSpeedXY >= minCutSpd);
			}

			// 7. 8-Way Starts: own low-speed launch from standstill up to loop handoff.
			//    Only yield to BoxCut/Pivot when the desired gait actually has those clips in the DB
			//    (e.g. Combat Sprint has no Sprint_Box_* / Sprint_Pivot_* clips, so sideways-to-sprint
			//    transitions at 1.45..1.99 m/s stay smoothly eligible for Sprint Starts instead of 0 clips).
			if (clip.isStart) {
				if (!isCurrentClip) {
					const bool slowGait = q.isCrouching || wantsWalk;
					const float maxStartSpd = slowGait ? 1.10f : (wantsSprint ? 2.50f : 2.00f);
					const bool yieldToPivot = q.strafeReversal && ctx.hasPivotForGait;
					const bool yieldToBoxCut = q.strafeCut90 && ctx.hasBoxCutForGait;
					if (yieldToPivot || yieldToBoxCut || q.actualSpeedXY >= maxStartSpd) {
						return false;
					}
				} else {
					const std::uint32_t startExit = (q.isCrouching || wantsWalk) ? 18u : 22u;
					const float cruiseSpd = (q.isCrouching || wantsWalk) ? 1.15f : (wantsSprint ? 4.20f : 2.35f);
					if (curFrame >= startExit && q.actualSpeedXY >= cruiseSpd) {
						return false;
					}
				}
				return true;
			}

			// 8. 8-Way Loops (F, FL, FR, LL, LR, RL, RR, B, BL, BR):
			if (clip.isLoop) {
				const bool slowGait = q.isCrouching || wantsWalk;
				const float minLoopSpd = isCurrentClip
					? (slowGait ? 0.35f : (wantsSprint ? 1.35f : 0.85f))
					: (slowGait ? 0.70f : (wantsSprint ? 2.00f : 1.50f));
				if (q.actualSpeedXY < minLoopSpd) {
					return false;
				}
				return true;
			}

			return true;
		}

		[[nodiscard]] static bool IsClipAllowedForStrafe(
			const ClipEntry&      clip,
			const QueryFeatures&  q,
			bool                  isCurrentClip = false,
			std::uint32_t         curFrame = 0,
			const MotionDatabase* db = nullptr) noexcept
		{
			return IsClipAllowedForStrafeCtx(clip, q, StrafeEvalContext::Build(q, db), isCurrentClip, curFrame);
		}

		[[nodiscard]] static MatchResult SearchStrafe(
			const MotionDatabase& db,
			const QueryFeatures&  query,
			std::int32_t          currentClip,
			std::int32_t          currentFrame,
			bool                  forceImmediateSwitch = false,
			const MatchWeights&   w = {}) noexcept
		{
			MatchResult best{};
			if (db.Empty()) {
				return best;
			}

			const StrafeEvalContext sCtx = StrafeEvalContext::Build(query, &db);
			const bool activelyMoving = sCtx.activelyMoving;
			const bool stationaryTurn = sCtx.stationaryTurn;
			const float qDispX = query.trajPosXY[3][0] - query.trajPosXY[2][0];
			const float qDispY = query.trajPosXY[3][1] - query.trajPosXY[2][1];

			auto scoreStrafeCurrent = [&](const MmdbFrame& cand, const ClipEntry& clip) noexcept {
				const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && !activelyMoving &&
				                          !stationaryTurn && (query.actualSpeedXY < 0.25f);
				const float tpScale = idlePoseOnly ? 0.0f : 1.15f;
				const float tdScale = stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);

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
				cost += w.footPos * FootPositionError(cand, query, false);
				cost += w.footVel * (DistanceSquared(cand.lFootVel, query.lFootVel) + DistanceSquared(cand.rFootVel, query.rFootVel));
				cost += w.hipsVel * DistanceSquared(cand.hipsVel, query.hipsVel);

				if (!activelyMoving) {
					if (!stationaryTurn && query.actualSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
						cost += w.stationaryNonLoopPenalty;
					} else if (query.actualSpeedXY >= 0.45f && clip.isLoop) {
						cost += w.stoppingLoopPenalty;
					}
				} else if (!clip.isLoop && !clip.isPivot && !clip.isBoxCut && !clip.isStart && !clip.isTransition) {
					cost += 0.35f;
				}
				return cost;
			};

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
					float curCost = scoreStrafeCurrent(db.frames[currentGlobal], *curClipPtr);
					if (!forceImmediateSwitch) {
						float bonus = w.continuationBonus;
						float margin = w.continuationMargin;
						if ((curClipPtr->isPivot || curClipPtr->isBoxCut) && activelyMoving && clampedF < StrafePivotExitFrame(*curClipPtr)) {
							bonus = 0.55f;
							margin = 2.50f;
						} else if (!activelyMoving &&
						           ((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || clampedF < StrafeStopSettleFrame(*curClipPtr))) ||
						            (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, query, clampedF, /*strafeMode=*/true)))) {
							bonus = 0.50f;
							margin = 3.00f;
						} else if (curClipPtr->isStandTurn && !activelyMoving) {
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

			const bool currentIsIdle = curClipPtr && (curClipPtr->gait == ClipGait::kIdle);
			const std::uint32_t curStrafeFrameU = static_cast<std::uint32_t>(std::max(0, currentFrame));
			const bool currentIsActiveStop =
				curClipPtr && !activelyMoving &&
				((curClipPtr->isStop && (query.actualSpeedXY > 0.12f || curStrafeFrameU < StrafeStopSettleFrame(*curClipPtr))) ||
				 (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, query, curStrafeFrameU, /*strafeMode=*/true)));
			const std::uint32_t curStandTurnSettle = (curClipPtr && curClipPtr->isStandTurn)
				? (curClipPtr->standTurnSettleFrame > 0u ? static_cast<std::uint32_t>(curClipPtr->standTurnSettleFrame) : 24u)
				: 0u;
			const bool currentIsActiveStandTurn =
				curClipPtr && curClipPtr->isStandTurn && !activelyMoving &&
				curStrafeFrameU < curStandTurnSettle;
			const bool standTurnReversed =
				currentIsActiveStandTurn &&
				(std::abs(query.camErrCw) >= 0.66f) &&
				(curClipPtr->turnDir != 0) &&
				(((query.camErrCw > 0.0f) ? 1 : -1) != curClipPtr->turnDir);
			if (currentIsActiveStandTurn && !forceImmediateSwitch && !standTurnReversed && currentGlobal != UINT32_MAX) {
				return best;
			}
			const bool currentIsActivePivot =
				curClipPtr && (curClipPtr->isPivot || curClipPtr->isBoxCut) && activelyMoving &&
				curStrafeFrameU < StrafePivotExitFrame(*curClipPtr);
			bool activePivotOpposesInput = false;
			if (currentIsActivePivot && currentGlobal != UINT32_MAX) {
				const auto& cf = db.frames[currentGlobal];
				const float cExX = cf.trajPosXY[4][0] - cf.trajPosXY[3][0];
				const float cExY = cf.trajPosXY[4][1] - cf.trajPosXY[3][1];
				const float cExLen = std::sqrt(cExX * cExX + cExY * cExY);
				if (cExLen > 0.10f) {
					const float dot = (cExX * query.moveLocalX + cExY * query.moveLocalY) / cExLen;
					activePivotOpposesInput = (dot < -0.25f);
				}
				if (!forceImmediateSwitch && !activePivotOpposesInput) {
					return best;
				}
			}
			std::uint8_t curLoopGait = 0u;
			if (curClipPtr && curClipPtr->isLoop) {
				if (curClipPtr->gait == ClipGait::kWalk) curLoopGait = 1u;
				else if (curClipPtr->gait == ClipGait::kRunLoop) curLoopGait = 2u;
				else if (curClipPtr->gait == ClipGait::kSprint) curLoopGait = 3u;
			}

			// Hoist query-constant stop/micro-step metrics once outside the clip loop.
			const bool curFromStandOrStart = !curClipPtr || currentIsIdle || curClipPtr->isStart;
			const float strafeFutureStopDist = std::sqrt(
				query.trajPosXY[4][0] * query.trajPosXY[4][0] +
				query.trajPosXY[4][1] * query.trajPosXY[4][1]);
			// Only enter a 0.6m Avoidance micro-step when the capsule still has >= 0.20 m of
			// remaining stopping coast; short/already-stopped taps fall back cleanly to 8-way
			// Walk_Stop or Stand_Idle_Loop instead of stepping 0.6m in place.
			const bool useMicroStepTap = db.hasMicroStepClips && !activelyMoving && !query.isCrouching &&
			                             curFromStandOrStart &&
			                             query.actualSpeedXY >= 0.28f && query.actualSpeedXY <= 2.35f &&
			                             strafeFutureStopDist >= 0.20f;
			float tapVx = 0.0f;
			float tapVy = 0.0f;
			float tapVLen = 0.0f;
			float invTapVLen = 0.0f;
			if (useMicroStepTap) {
				tapVx = query.trajPosXY[1][0] - query.trajPosXY[0][0];
				tapVy = query.trajPosXY[1][1] - query.trajPosXY[0][1];
				tapVLen = std::sqrt(tapVx * tapVx + tapVy * tapVy);
				if (tapVLen > 0.02f) {
					invTapVLen = 1.0f / tapVLen;
				}
			}

			const bool useSimdIndex = db.hasSearchIndex && !db.soaTrajBlocks.empty();
			const std::vector<std::uint16_t>* clipBucket = nullptr;
			if (useSimdIndex) {
				if (query.isCrouching) {
					clipBucket = activelyMoving ? &db.strafeCrouchMovingClips : &db.strafeCrouchIdleStopClips;
				} else if (!activelyMoving) {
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
				if (clip.isTransition && !isCurrent) {
					if (curClipPtr && curLoopGait != clip.transFromGait) {
						continue;
					}
				}
				float microStepDirPenalty = 0.0f;
				if (clip.isMicroStep && !isCurrent) {
					if (!useMicroStepTap) {
						continue;
					}
					// Match exact 8-way tap velocity direction via (traj[+0.2s] - traj[-0.2s]) so
					// lateral/diagonal micro-taps never get pulled into an orthogonal clip by foot pose.
					if (invTapVLen > 0.0f) {
						const float dirDot = (tapVx * clip.microStepDirX + tapVy * clip.microStepDirY) * invTapVLen;
						if (dirDot < 0.70f) {
							continue;
						}
						microStepDirPenalty = (1.0f - dirDot) * 16.0f;
					}
				}
				if (clip.isStop && !isCurrent && useMicroStepTap) {
					continue;
				}
				if (currentIsIdle && clip.isStop && query.actualSpeedXY < 0.70f) {
					continue;
				}
				if (currentIsActiveStop && !forceImmediateSwitch &&
				    !isCurrent &&
				    (clip.isStop || clip.isMicroStep || clip.gait == ClipGait::kIdle)) {
					continue;
				}
				if (!forceImmediateSwitch && isCurrent && currentGlobal != UINT32_MAX) {
					continue;
				}

				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = 0u;
				StrafeEntryFrameWindow(clip, isCurrent, w, startInclusive, endExclusive);
				if (!isCurrent) {
					if (clip.isStop && !clip.isMicroStep && !activelyMoving && query.predictedStopDistM >= 0.0f) {
						StopDistanceMatcher::AdjustStopEntryWindowForDistance(
							db, clip, query.predictedStopDistM, StrafeStopSettleFrame(clip), startInclusive, endExclusive);
					}
					AdvanceShortStopEntryWindow(db, clip, query, strafeFutureStopDist, /*strafeMode=*/true, startInclusive, endExclusive);
				}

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

				// Hoist all clip-constant scoring scales and base penalties once outside the frame loop.
				const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && !activelyMoving &&
				                          !stationaryTurn && (query.actualSpeedXY < 0.25f);
				const bool isCutOrPivotEntry = (clip.isPivot || clip.isBoxCut) && isEntry;
				const bool isStopLikeEntry = (clip.isStop || clip.isMicroStep) && isEntry;
				const float tpScale = idlePoseOnly ? 0.0f : (isCutOrPivotEntry ? 0.90f : (isStopLikeEntry ? 0.65f : 1.15f));
				const float tdScale = stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);
				const float fpScale = (isCutOrPivotEntry || isStopLikeEntry) ? 2.2f : 1.0f;

				float clipBasePenalty = 0.0f;
				if (!activelyMoving) {
					if (!stationaryTurn && query.actualSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
						clipBasePenalty = w.stationaryNonLoopPenalty;
					} else if (query.actualSpeedXY >= 0.45f && clip.isLoop) {
						clipBasePenalty = w.stoppingLoopPenalty;
					}
				} else if (!clip.isLoop && !clip.isPivot && !clip.isBoxCut && !clip.isStart && !clip.isTransition) {
					clipBasePenalty = 0.35f;
				}

				const bool useStopDistCost =
					clip.isStop && !clip.isMicroStep && isEntry &&
					query.predictedStopDistM >= 0.0f && clip.stopZeroSpeedFrame > 0u &&
					db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;

				if (useSimdIndex) {
					ClipScoreParams sp{};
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
					sp.useStopDist = useStopDistCost;

					ScoreClipWindowSimd4(
						db, c, clip, qSimd, sp,
						startInclusive, endExclusive,
						isCurrent, /*selfStartRewind=*/false,
						currentFrame, w.sameClipMinJumpFrames,
						currentGlobal, bestCost, best);
					if (bestCost <= 0.0f) {
						return best;
					}
					continue;
				}

				// Scalar fallback for synthetic in-memory databases without BuildSearchIndex().
				const float wTp0 = w.trajPos[0] * tpScale;
				const float wTp1 = w.trajPos[1] * tpScale;
				const float wTp2 = w.trajPos[2] * tpScale;
				const float wTp3 = w.trajPos[3] * tpScale;
				const float wTp4 = w.trajPos[4] * tpScale;
				const float wTd0 = w.trajDir[0] * tdScale;
				const float wTd1 = w.trajDir[1] * tdScale;
				const float wTd2 = w.trajDir[2] * tdScale;
				const float wTd3 = w.trajDir[3] * tdScale;
				const float wTd4 = w.trajDir[4] * tdScale;
				const float wFd = w.futureDisp * tpScale;
				const float wFp = w.footPos * fpScale;
				const float basePlusBias = clipBasePenalty + clipBias;

				const MmdbFrame* const clipFrames = db.frames.data() + clip.startFrameIndex;
				const float* const clipRemStopDist = useStopDistCost
					? (db.frameRemainingStopDistM.data() + clip.startFrameIndex)
					: nullptr;

				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					if (isCurrent && std::abs(static_cast<std::int32_t>(f) - currentFrame) <= w.sameClipMinJumpFrames) {
						continue;
					}
					const MmdbFrame& cand = clipFrames[f];
					float partial = basePlusBias;
					if (tpScale > 0.0f) {
						const float px0 = cand.trajPosXY[0][0] - query.trajPosXY[0][0];
						const float py0 = cand.trajPosXY[0][1] - query.trajPosXY[0][1];
						const float px1 = cand.trajPosXY[1][0] - query.trajPosXY[1][0];
						const float py1 = cand.trajPosXY[1][1] - query.trajPosXY[1][1];
						const float px2 = cand.trajPosXY[2][0] - query.trajPosXY[2][0];
						const float py2 = cand.trajPosXY[2][1] - query.trajPosXY[2][1];
						const float px3 = cand.trajPosXY[3][0] - query.trajPosXY[3][0];
						const float py3 = cand.trajPosXY[3][1] - query.trajPosXY[3][1];
						const float px4 = cand.trajPosXY[4][0] - query.trajPosXY[4][0];
						const float py4 = cand.trajPosXY[4][1] - query.trajPosXY[4][1];
						const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - qDispX;
						const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - qDispY;
						partial += wTp0 * (px0 * px0 + py0 * py0)
						         + wTp1 * (px1 * px1 + py1 * py1)
						         + wTp2 * (px2 * px2 + py2 * py2)
						         + wTp3 * (px3 * px3 + py3 * py3)
						         + wTp4 * (px4 * px4 + py4 * py4)
						         + wFd * (ddx * ddx + ddy * ddy);
					}
					const float spdErr = cand.rootSpeedXY - query.smoothedSpeedXY;
					partial += w.rootSpeed * (spdErr * spdErr);
					if (clipRemStopDist) {
						const float distErr = clipRemStopDist[f] - query.predictedStopDistM;
						partial += w.strafeStopDist * (distErr * distErr);
					}
					if (partial >= bestCost) {
						continue;
					}
					if (tdScale > 0.0f) {
						const float dx0 = cand.trajDirXY[0][0] - query.trajDirXY[0][0];
						const float dy0 = cand.trajDirXY[0][1] - query.trajDirXY[0][1];
						const float dx1 = cand.trajDirXY[1][0] - query.trajDirXY[1][0];
						const float dy1 = cand.trajDirXY[1][1] - query.trajDirXY[1][1];
						const float dx2 = cand.trajDirXY[2][0] - query.trajDirXY[2][0];
						const float dy2 = cand.trajDirXY[2][1] - query.trajDirXY[2][1];
						const float dx3 = cand.trajDirXY[3][0] - query.trajDirXY[3][0];
						const float dy3 = cand.trajDirXY[3][1] - query.trajDirXY[3][1];
						const float dx4 = cand.trajDirXY[4][0] - query.trajDirXY[4][0];
						const float dy4 = cand.trajDirXY[4][1] - query.trajDirXY[4][1];
						partial += wTd0 * (dx0 * dx0 + dy0 * dy0)
						         + wTd1 * (dx1 * dx1 + dy1 * dy1)
						         + wTd2 * (dx2 * dx2 + dy2 * dy2)
						         + wTd3 * (dx3 * dx3 + dy3 * dy3)
						         + wTd4 * (dx4 * dx4 + dy4 * dy4);
						if (partial >= bestCost) {
							continue;
						}
					}
					partial += wFp * FootPositionError(cand, query, false);
					if (partial >= bestCost) {
						continue;
					}
					partial += w.footVel * (DistanceSquared(cand.lFootVel, query.lFootVel) + DistanceSquared(cand.rFootVel, query.rFootVel));
					partial += w.hipsVel * DistanceSquared(cand.hipsVel, query.hipsVel);

					const float cost = std::max(0.0f, partial);
					if (cost < bestCost) {
						const std::uint32_t g = clip.startFrameIndex + f;
						bestCost = cost;
						best.clipIndex = static_cast<std::uint16_t>(c);
						best.localFrame = static_cast<std::uint16_t>(f);
						best.globalFrame = g;
						best.cost = cost;
						best.switched = (g != currentGlobal);
						if (bestCost <= 0.0f) {
							return best;
						}
					}
				}
			}

			// Safety net: if a moving strafe query ever yields 0 eligible clips in its primary bucket
			// (e.g. a custom or partial DB), fall back to gait-matched Loops/Starts instead of returning
			// uninitialized clip 0 (standing idle).
			if (!std::isfinite(bestCost) && activelyMoving) {
				for (std::size_t idx = 0; idx < iterCount; ++idx) {
					const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
					const auto& clip = db.clips[c];
					if (clip.RequiresGroundSelector() || clip.isIdleBreak || clip.isStanceTransition || clip.isJump || clip.isSlide || clip.isArcLoop ||
					    clip.isTurn || clip.isStop || clip.isMicroStep || clip.isStandTurn ||
					    clip.gait == ClipGait::kIdle || clip.isCrouch != query.isCrouching) {
						continue;
					}
					if (!clip.isLoop && !clip.isStart) {
						continue;
					}
					if (!query.isCrouching) {
						const bool clipIsWalk = (clip.gait == ClipGait::kWalk);
						const bool clipIsSprint = (clip.gait == ClipGait::kSprint);
						const bool clipIsRun = (clip.gait == ClipGait::kRunLoop ||
						                        clip.gait == ClipGait::kRunStart ||
						                        clip.gait == ClipGait::kRunTurn);
						if ((sCtx.wantsSprint && !clipIsSprint) ||
						    (sCtx.wantsWalk && !clipIsWalk) ||
						    (sCtx.wantsRun && !clipIsRun)) {
							continue;
						}
					}
					std::uint32_t startInclusive = 0u;
					std::uint32_t endExclusive = 0u;
					StrafeEntryFrameWindow(clip, /*isCurrentClip=*/false, w, startInclusive, endExclusive);
					for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
						const std::uint32_t gf = clip.startFrameIndex + f;
						const float cost = scoreStrafeCurrent(db.frames[gf], clip);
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

		// Speed warping multiplier so clip stride velocity tracks actual capsule velocity smoothly.
		[[nodiscard]] static float ComputePlayRate(
			float actualSpeedMps,
			float clipRootSpeedMps,
			float minRate = 0.72f,
			float maxRate = 1.18f) noexcept
		{
			if (clipRootSpeedMps < 0.35f) {
				return 1.0f;
			}
			return std::clamp(actualSpeedMps / clipRootSpeedMps, minRate, maxRate);
		}

		[[nodiscard]] static GroundedLimits GetGroundedLimits(
			const ClipEntry& clip, const QueryFeatures& query, bool combatMode) noexcept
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
				const float relativeSpeed = sprint ? query.profileSprintSpeedMps / Movement::kVanillaSprintSpeedMps :
					query.profileJogSpeedMps / Movement::kVanillaJogSpeedMps;
				limits.maxRate = std::min(GroundedLimits::kMaxPlaybackRate,
					(sprint ? 1.16f : 1.135f) * std::max(1.0f, relativeSpeed));
				// Keep the jogging rhythm at slower targets and shorten the stride.
				if (!sprint && query.profileJogSpeedMps < Movement::kJogSpeedMps)
					limits.slowJogMps = query.profileJogSpeedMps;
				limits.maxStrideScale = 1.16f;
			}
			return limits;
		}

		// Use forward speed on starts so braking in the opposite direction
		// cannot accelerate the new clip. Reduce the minimum playback rate
		// when blocked, especially on outgoing slots that still show a fast stride.
		[[nodiscard]] static float ComputeGroundedPlayRate(
			float actualSpeedMps,
			float clipRootSpeedMps,
			float speedScale,
			bool  combatMode,
			bool  isStart,
			bool  isLoop,
			bool  hasMoveIntent,
			float velDotDesired,
			bool  isFadingOut = false,
			bool  isStop = false,
			bool  crispStops = false,
			bool  isRefacePivot = false,
			GroundedLimits limits = {}) noexcept
		{
			if (isStop && !isFadingOut) {
				// On a Stop clip rootSpeedXY decreases monotonically toward 0:
				//   - Never drop into 0.72x slow-motion when the capsule has already braked faster than the clip.
				//   - If the capsule is ahead in braking (actualSpeed < clipRootSpeed), accelerate playRate up to
				//     1.32x (Responsive) / 1.12x (Smooth) so the braking plant catches up to the stopped capsule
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
			const float cadenceSpeed = limits.slowJogMps > 0.0f ? matchSpeed / limits.slowJogMps * Movement::kJogSpeedMps : matchSpeed;
			return ComputePlayRate(cadenceSpeed, clipRootSpeedMps, minPlayRate, maxPlayRate);
		}
	};
}
