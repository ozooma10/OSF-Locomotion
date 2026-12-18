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
		float minRate = 0.72f;
		float maxRate = 1.18f;
		float maxStrideScale = 1.05f;
		bool  followToeRoll = false;

		// The distance deliberately covered by longer steps must not also
		// accumulate as a backward pelvis offset. IK still needs the raw speed.
		[[nodiscard]] float TranslationSpeed(float a_clipSpeed, float a_actualSpeed) const noexcept
		{
			if (maxStrideScale <= 1.05f || a_actualSpeed <= a_clipSpeed) return a_clipSpeed;
			return std::min(a_actualSpeed, a_clipSpeed * maxStrideScale);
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
	};

	class MotionMatcher
	{
	public:
		[[nodiscard]] static float ScoreFrame(
			const MmdbFrame&     a_cand,
			const QueryFeatures& a_q,
			const MatchWeights&  a_w,
			bool                 a_candIsLoop = false,
			bool                 a_candIsTurn180Entry = false,
			std::int8_t          a_candTurnDir = 0,
			bool                 a_candIsStopEntry = false,
			bool                 a_candIsIdle = false,
			bool                 a_candIsStartEntry = false) noexcept
		{
			auto sq3 = [](const float a[3], const float b[3]) noexcept {
				const float dx = a[0] - b[0];
				const float dy = a[1] - b[1];
				const float dz = a[2] - b[2];
				return dx * dx + dy * dy + dz * dz;
			};

			// Per-state UE 5.8 PSS_Relaxed_* schema weighting:
			//   - Idle (< 0.25 m/s): 0.0 trajectory weight (pure pose continuity).
			//   - Pivots (Turn_180 entry): prioritize foot-phase continuity + turn-sign consistency.
			//   - Stops (Stop entry): emphasize foot phase + full +1.0s deceleration curve.
			//   - Starts (Start / Reface_Start entry): elevated trajectory weight (UE 5.8 PSS_Relaxed_Starts)
			//     for crisp Start_F vs Reface_Start_090 vs Reface_Start_180 separation.
			const bool revEntry = a_candIsTurn180Entry && (a_q.inReversal || a_q.turnAngleRad >= 2.05f);
			const bool idlePoseOnly = a_candIsIdle && (a_q.desiredSpeedXY < 0.15f) && (a_q.actualSpeedXY < 0.25f);
			const bool startTrajBoost = a_candIsStartEntry && (a_q.desiredSpeedXY > 0.5f);
			const float tpScale = idlePoseOnly ? 0.0f : (revEntry ? 0.35f : (a_candIsStopEntry ? 0.22f : (startTrajBoost ? 1.35f : 1.0f)));
			const float tdScale = (revEntry || idlePoseOnly) ? 0.0f : 1.0f;
			const float fpScale = revEntry ? 3.5f : (a_candIsStopEntry ? 4.2f : 1.0f);
			const float fvScale = revEntry ? 2.0f : (a_candIsStopEntry ? 2.2f : 1.0f);
			const float rsScale = a_candIsStopEntry ? 0.20f : 1.0f;
			// Soften distant (+0.6s / +1.0s) trajectory importance when player intent is volatile
			// (rapid zigzags / abrupt cuts / steering reversals) so near-term pose & direction lead.
			const float vol = (!a_candIsStopEntry && !a_candIsStartEntry)
				? std::clamp(a_q.intentVolatility, 0.0f, 1.0f)
				: 0.0f;
			const float farScale[kMmdbTrajSamples]{ 1.0f, 1.0f, 1.0f, 1.0f - 0.35f * vol, 1.0f - 0.65f * vol };
			const float futDispVolScale = 1.0f - 0.30f * vol;

			float cost = 0.0f;
			if (tpScale > 0.0f) {
				float trajPosCost = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float px = a_cand.trajPosXY[i][0] - a_q.trajPosXY[i][0];
					const float py = a_cand.trajPosXY[i][1] - a_q.trajPosXY[i][1];
					trajPosCost += (a_w.trajPos[i] * farScale[i]) * (px * px + py * py);
				}
				// Future displacement between +0.4s and +0.6s cleanly distinguishes stopping vs steady walk/run loops.
				const float ddx = (a_cand.trajPosXY[3][0] - a_cand.trajPosXY[2][0]) - (a_q.trajPosXY[3][0] - a_q.trajPosXY[2][0]);
				const float ddy = (a_cand.trajPosXY[3][1] - a_cand.trajPosXY[2][1]) - (a_q.trajPosXY[3][1] - a_q.trajPosXY[2][1]);
				trajPosCost += (a_w.futureDisp * futDispVolScale) * (ddx * ddx + ddy * ddy);
				cost += tpScale * trajPosCost;
			}
			if (tdScale > 0.0f) {
				float trajDirCost = 0.0f;
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					const float dx = a_cand.trajDirXY[i][0] - a_q.trajDirXY[i][0];
					const float dy = a_cand.trajDirXY[i][1] - a_q.trajDirXY[i][1];
					trajDirCost += (a_w.trajDir[i] * farScale[i]) * (dx * dx + dy * dy);
				}
				cost += tdScale * trajDirCost;
			}

			// Preserve turn-sign consistency (Left _L_ vs Right _R_) with TrajectoryPredictor/SmoothMover
			// during 180-deg reversal entry without biasing early-pivot vs apex-pivot foot variants.
			// Prefer +0.2s (where heading has rotated ~45-75 deg with large |sin|) and fall back to +0.4s.
			if (revEntry && a_candTurnDir != 0) {
				const float predSin = (std::abs(a_q.trajDirXY[1][0]) > 0.15f)
					? a_q.trajDirXY[1][0]
					: a_q.trajDirXY[2][0];
				if (std::abs(predSin) > 0.15f) {
					const std::int8_t wantDir = (predSin > 0.0f) ? 1 : -1;
					if (a_candTurnDir != wantDir) {
						cost += 8.0f;
					}
				}
			}

			const float spdErr = a_cand.rootSpeedXY - a_q.smoothedSpeedXY;
			cost += (a_w.rootSpeed * rsScale) * (spdErr * spdErr);

			cost += (a_w.footPos * fpScale) * (sq3(a_cand.lFootLocal, a_q.lFootLocal) + sq3(a_cand.rFootLocal, a_q.rFootLocal));
			cost += (a_w.footVel * fvScale) * (sq3(a_cand.lFootVel, a_q.lFootVel) + sq3(a_cand.rFootVel, a_q.rFootVel));
			cost += a_w.hipsVel * sq3(a_cand.hipsVel, a_q.hipsVel);

			if (a_q.desiredSpeedXY < 0.15f) {
				if (a_q.smoothedSpeedXY < 0.30f && !a_candIsLoop) {
					cost += a_w.stationaryNonLoopPenalty;
				} else if (a_q.smoothedSpeedXY >= 0.45f && a_candIsLoop) {
					cost += a_w.stoppingLoopPenalty;
				}
			} else if (!a_candIsLoop) {
				// Mild tie-breaker preferring steady Loop clips over the straight run-out tail
				// of non-looping Start/Turn clips when cruising at constant speed/direction.
				cost += 0.35f;
			}
			return cost;
		}

		[[nodiscard]] static std::uint32_t StopSettleFrame(const ClipEntry& a_clip) noexcept
		{
			if (a_clip.isMicroStep) {
				return (a_clip.microStepSettleFrame > 0u)
					? static_cast<std::uint32_t>(a_clip.microStepSettleFrame)
					: 24u;
			}
			if (a_clip.gait == ClipGait::kCrouch) return 96u;  // Crouch_Stop_F hits 0 m/s @ f=70, settles pelZ=0.43m @ f=95
			if (a_clip.stopSettleFrame > 0u) return static_cast<std::uint32_t>(a_clip.stopSettleFrame);
			if (a_clip.gait == ClipGait::kWalk) return 60u;
			if (a_clip.gait == ClipGait::kSprint) return 60u;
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
			float time, float dt, const QueryFeatures& q, bool combat) noexcept
		{
			if (!combat && FullForwardStop(clip, q) && std::abs(q.speedScale - 1.0f) < 0.01f &&
			    (clip.gait == ClipGait::kWalk || time * clip.fps >= clip.stopZeroSpeedFrame)) return 1.0f;
			return StopDistanceMatcher::ComputeCursorPlayRate(db, clip, time, dt, q.actualSpeedXY,
				q.predictedStopDistM, q.speedScale, q.crispStops, combat, q.predictedStopTimeSec).playRate;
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
			return (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kCrouch) ? 18u : 24u;
		}

		[[nodiscard]] static float TurnEntryBlendSec(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			// Give the swinging leg time to reach the incoming plant.
			if (clip.gait == ClipGait::kSprint && query.steerSprint)
				return clip.isTurn180 ? 0.21f : 0.22f;
			return clip.isTurn180 ? 0.17f : 0.14f;
		}

		// Fade a short jog brake before the capsule stops. Allow more time
		// when the hips are dropping into a plant to avoid a vertical jerk.
		[[nodiscard]] static float StopEntryBlendSec(const ClipEntry& a_clip, const QueryFeatures& a_q) noexcept
		{
			if (a_clip.RefacingStop() && a_clip.gait == ClipGait::kRunStop)
				return a_q.springStops ? 0.34f : (a_q.crispStops ? 0.38f : 0.30f);
			if (IsSpringRunStop(a_clip, a_q)) return 0.30f;
			const float lightJogMin = (a_q.profileJogSpeedMps < 4.5f) ? 1.80f : 2.40f;
			if (a_clip.gait == ClipGait::kWalk && !a_clip.isMicroStep && a_q.crispStops &&
			    !a_q.walkMode && !a_q.brakingFromSprint && a_q.predictedStopTimeSec > 0.0f &&
			    a_q.predictedStopTimeSec < 0.18f && a_q.actualSpeedXY >= lightJogMin * a_q.speedScale) {
				return 0.22f + 0.04f * Math::Smoothstep(0.0f, 0.9f, -a_q.hipsVel[2]);
			}
			return 0.25f;
		}

		// Keep the hips on the full blend during a pivot. The shortened root
		// fade on a straight run stop would rush the weight transfer.
		[[nodiscard]] static float StopRootBlendScale(const ClipEntry& clip, const QueryFeatures& query) noexcept
		{
			return !clip.RefacingStop() && IsSpringRunStop(clip, query) ? 0.80f : 1.0f;
		}

		[[nodiscard]] static bool IsUprightJogStop(const ClipEntry& a_clip, const QueryFeatures& a_q) noexcept
		{
			return a_clip.isStop && !a_clip.isMicroStep && a_clip.gait == ClipGait::kWalk &&
				a_q.crispStops && !a_q.strafeMode && !a_q.walkMode && a_q.walkSupport < 0;
		}

		// Keep both feet committed to the authored settle. Once planted, an
		// upright jog stop needs less time to ease the remaining pose into idle.
		[[nodiscard]] static float StopToIdleBlendSec(const ClipEntry& a_clip, const QueryFeatures& a_q) noexcept
		{
			return IsUprightJogStop(a_clip, a_q) ? 0.22f : 0.32f;
		}

		// Returns true while an active 0.6m micro-step clip should stay committed.
		// Once the capsule has come to rest (actualSpeedXY <= 0.12 m/s), only stay committed
		// if the clip has already finished its forward travel stride (>= microStepZeroSpeedFrame)
		// and is merely planting its trailing foot — never swing a 0.6m step in place on a stopped capsule.
		[[nodiscard]] static bool IsMicroStepStillCommitted(
			const ClipEntry&     a_clip,
			const QueryFeatures& a_q,
			std::uint32_t        a_curFrame,
			bool                 a_strafeMode = false) noexcept
		{
			const std::uint32_t settleF = a_strafeMode ? StrafeStopSettleFrame(a_clip) : StopSettleFrame(a_clip);
			if (a_q.actualSpeedXY > 0.12f) {
				return true;
			}
			const std::uint32_t zeroF = a_clip.microStepZeroSpeedFrame;
			return (a_curFrame >= zeroF) && (a_curFrame < settleF);
		}

		static void TransitionWindow(const ClipEntry& a_clip, std::uint32_t& a_entryStart, std::uint32_t& a_entryEnd, std::uint32_t& a_exitFrame) noexcept
		{
			if (a_clip.transFromGait == 2 && a_clip.transToGait == 3) {        // Run -> Sprint
				a_entryStart = 24u; a_entryEnd = 40u; a_exitFrame = 48u;
			} else if (a_clip.transFromGait == 3 && a_clip.transToGait == 2) { // Sprint -> Run
				a_entryStart = 20u; a_entryEnd = 34u; a_exitFrame = 42u;
			} else if (a_clip.transFromGait == 1 && a_clip.transToGait == 2) { // Walk -> Run
				a_entryStart = 32u; a_entryEnd = 43u; a_exitFrame = 49u;
			} else if (a_clip.transFromGait == 2 && a_clip.transToGait == 1) { // Run -> Walk
				a_entryStart = 26u; a_entryEnd = 42u; a_exitFrame = 50u;
			} else if (a_clip.transFromGait == 1 && a_clip.transToGait == 3) { // Walk -> Sprint
				a_entryStart = 36u; a_entryEnd = 54u; a_exitFrame = 64u;
			} else {                                                            // Sprint -> Walk
				a_entryStart = 20u; a_entryEnd = 52u; a_exitFrame = 64u;
			}
		}

		[[nodiscard]] static std::uint32_t TurnExitFrame(const ClipEntry& a_clip, const QueryFeatures& a_q) noexcept
		{
			if (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch) {
				return a_clip.isTurn180 ? 72u : 56u;
			}
			if (a_clip.gait == ClipGait::kSprint) {
				return a_clip.isTurn180 ? 54u : 44u;
			}
			const bool sprintExitReady = a_clip.isTurn180 && a_q.sprintHeld &&
			                             a_q.actualSpeedXY >= 3.80f && a_q.turnAngleRad < 0.45f;
			return (a_clip.isTurn180 && !sprintExitReady) ? 54u : 44u;
		}

		static void Turn180LockWindow(
			const ClipEntry&     a_clip,
			const QueryFeatures& a_q,
			std::uint32_t&       a_outStart,
			std::uint32_t&       a_outEnd) noexcept
		{
			const bool slowTurn = (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch);
			a_outStart = a_clip.hasBakedEntryWindow
				? a_clip.entryStartFrame
				: (slowTurn ? 38u : ((a_clip.gait == ClipGait::kSprint) ? 17u : 22u));
			if (slowTurn) {
				a_outEnd = 68u;
			} else if (a_clip.gait == ClipGait::kSprint) {
				a_outEnd = 52u;
			} else if (a_q.sprintHeld && a_q.actualSpeedXY >= 3.80f && a_q.turnAngleRad < 0.45f) {
				a_outEnd = 44u;
			} else {
				a_outEnd = 54u;
			}
		}

		// Single source of truth for allowed candidate entry frame range [a_outStart, a_outEnd)
		// when switching into a clip. Uses exact UE 5.8 baked PoseSearchExcludeFromDatabase +
		// PoseSearchBlockTransition windows when present (mmdb v3), with legacy fallback for v1/v2.
		static void EntryFrameWindow(
			const ClipEntry&    a_clip,
			bool                a_isCurrentClip,
			const MatchWeights& a_w,
			std::uint32_t&      a_outStart,
			std::uint32_t&      a_outEnd,
			bool                a_crispStops = false) noexcept
		{
			a_outStart = 0u;
			a_outEnd = a_clip.isLoop
				? a_clip.frameCount
				: (a_clip.frameCount > a_w.nonLoopEntryMarginFrames
					? a_clip.frameCount - a_w.nonLoopEntryMarginFrames
					: 1u);
			if (a_isCurrentClip) {
				return;
			}
			if (a_clip.isMicroStep) {
				a_outStart = 0u;
				a_outEnd = std::min<std::uint32_t>(a_outEnd, 12u);
				return;
			}
			if (a_clip.hasBakedEntryWindow && a_clip.frameCount > 0u) {
				a_outStart = std::min<std::uint32_t>(a_clip.entryStartFrame, a_clip.frameCount - 1u);
				a_outEnd = std::clamp<std::uint32_t>(a_clip.entryEndFrame, a_outStart + 1u, a_clip.frameCount);
				if (a_crispStops && a_clip.isStop && a_clip.gait == ClipGait::kWalk &&
				    a_outEnd > a_outStart + 6u) {
					// Trim earliest steady-cruise walk prefix and extend slightly into the final
					// braking plant so Responsive / brief-tap stops enter directly at the matching
					// remaining travel distance instead of taking an extra 1.7 m/s walk stride at 0 m/s.
					const std::uint32_t origEnd = a_outEnd;
					a_outStart = origEnd - 6u;
					a_outEnd = std::min<std::uint32_t>(a_clip.frameCount, origEnd + 6u);
				}
				return;
			}
			const auto clampStart = [&](std::uint32_t s) noexcept {
				return std::min<std::uint32_t>(s, a_outEnd > 0u ? a_outEnd - 1u : 0u);
			};
			if (a_clip.isStart) {
				a_outEnd = std::min<std::uint32_t>(a_outEnd, 15u);
			} else if (a_clip.isTurn) {
				std::uint32_t turnStart = 22u;
				std::uint32_t turnEnd = a_clip.isTurn180 ? 34u : 41u;
				if (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch) {
					turnStart = 36u;
					turnEnd = a_clip.isTurn180 ? 46u : 57u;
				} else if (a_clip.gait == ClipGait::kSprint) {
					turnStart = a_clip.isTurn180 ? 17u : 18u;
					turnEnd = a_clip.isTurn180 ? 31u : 36u;
				}
				a_outStart = clampStart(turnStart);
				a_outEnd = std::min<std::uint32_t>(a_outEnd, turnEnd);
			} else if (a_clip.isStop) {
				// Crouch_Stop_F cruises at 1.69 m/s through f=55 and brakes f=58..70 (+18f vs Walk_Stop_F).
				const std::uint32_t stopStart = (a_clip.gait == ClipGait::kCrouch)
					? 52u
					: ((a_clip.gait == ClipGait::kWalk)
						? 34u
						: ((a_clip.gait == ClipGait::kSprint) ? 18u : 22u));
				const std::uint32_t stopEnd = (a_clip.gait == ClipGait::kCrouch)
					? 72u
					: ((a_clip.gait == ClipGait::kWalk)
						? 55u
						: ((a_clip.gait == ClipGait::kSprint) ? 40u : 43u));
				a_outStart = clampStart(stopStart);
				a_outEnd = std::min<std::uint32_t>(a_outEnd, stopEnd);
			} else if (a_clip.isTransition) {
				std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
				TransitionWindow(a_clip, tStart, tEnd, tExit);
				a_outStart = clampStart(tStart);
				a_outEnd = std::min<std::uint32_t>(a_outEnd, tEnd + 1u);
			}
		}

		// When falling back to a normal Stop clip on a brief tap (low remaining coast < 0.20 m and
		// low capsule speed), advance entry past the high-speed cruise prefix of the stop clip right
		// to the speed-matched deceleration plant so the character never takes an extra 1.7-2.0 m/s
		// stride in place on an already-stopping capsule.
		static void AdvanceShortStopEntryWindow(
			const MotionDatabase& a_db,
			const ClipEntry&      a_clip,
			const QueryFeatures&  a_q,
			float                 a_futureStopDist,
			bool                  a_strafeMode,
			std::uint32_t&        a_ioStart,
			std::uint32_t&        a_ioEnd) noexcept
		{
			if (!a_clip.isStop || a_clip.isMicroStep || a_clip.frameCount == 0u ||
			    a_q.desiredSpeedXY >= 0.15f || a_futureStopDist >= 0.20f) {
				return;
			}
			const float maxEntrySpd = std::max(0.30f, a_q.actualSpeedXY * 1.15f);
			if (maxEntrySpd >= 1.85f) {
				return;
			}
			const std::uint32_t settleF = std::min<std::uint32_t>(
				a_strafeMode ? StrafeStopSettleFrame(a_clip) : StopSettleFrame(a_clip),
				a_clip.frameCount - 1u);
			if (a_ioStart >= settleF) {
				return;
			}
			const MmdbFrame* const frames = a_db.frames.data() + a_clip.startFrameIndex;
			if (frames[a_ioStart].rootSpeedXY <= maxEntrySpd) {
				return;
			}
			std::uint32_t matched = a_ioStart;
			while (matched < settleF && frames[matched].rootSpeedXY > maxEntrySpd) {
				++matched;
			}
			a_ioStart = std::min<std::uint32_t>(matched, settleF > 0u ? settleF - 1u : 0u);
			a_ioEnd = std::max<std::uint32_t>(a_ioEnd, std::min<std::uint32_t>(a_clip.frameCount, a_ioStart + 6u));
			if (a_ioEnd <= a_ioStart) {
				a_ioEnd = std::min<std::uint32_t>(a_clip.frameCount, a_ioStart + 1u);
			}
		}

		// Returns true when a currently playing Turn_180 clip has been invalidated by a deliberate
		// opposite-direction flip (e.g. rapid A<->D alternating mid-pivot or mid-exit).
		[[nodiscard]] static bool IsTurn180Cancelled(
			const ClipEntry&     a_clip,
			const QueryFeatures& a_q,
			std::uint32_t        a_curFrame) noexcept
		{
			if (!a_clip.isTurn || !a_clip.isTurn180 || a_q.desiredSpeedXY <= 0.5f) {
				return false;
			}
			const bool slowTurn = (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch);
			const std::uint32_t postApexStart = slowTurn
				? 50u
				: std::max<std::uint32_t>((a_clip.gait == ClipGait::kSprint) ? 37u : 36u, a_clip.apexFrame + 4u);
			if (a_curFrame >= postApexStart) {
				const bool sameActiveReversal =
					a_q.inReversal &&
					(a_q.turnDirHint == 0 || a_clip.turnDir == 0 || a_q.turnDirHint == a_clip.turnDir);
				if (a_q.turnAngleRad > 1.75f && (!sameActiveReversal || a_curFrame >= postApexStart + 6u)) {
					return true;
				}
				// On a walk reversal the feet can have pushed off while the
				// visible root is still turning toward the new direction.
				const bool finishingWalkTurn = a_q.springStops && a_clip.gait == ClipGait::kWalk &&
					a_q.trajDirXY[4][0] * a_clip.turnDir > 0.25f && a_q.turnAngleRad < 0.70f;
				if (!a_q.inReversal && a_q.trajPosXY[2][1] < -0.10f && !finishingWalkTurn) {
					return true;
				}
				// Sustained post-apex wall-block: clip is well past apex trying to sprint away,
				// yet capsule is pinned against a wall/cliff (< 0.20 m/s smoothed, < 0.10 m/s actual).
				if (!a_q.inReversal && a_curFrame >= postApexStart + 5u &&
				    a_q.smoothedSpeedXY < 0.20f && a_q.actualSpeedXY < 0.10f) {
					return true;
				}
			} else if (a_curFrame < a_clip.apexFrame) {
				if (!a_q.inReversal && a_q.actualSpeedXY > 0.75f && a_q.turnAngleRad < 0.70f) {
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
			StopStyle    stopStyle = StopStyle::kForward;
			std::uint8_t desiredGait = 0u;
			bool         sharpCut90 = false;
			bool         sharpRev180 = false;
			bool         cruisingForward = false;
			bool         sprintSpeedTurn = false;
			float        qDispX = 0.0f;
			float        qDispY = 0.0f;
			std::int8_t  predTurnDir = 0;

			[[nodiscard]] static QueryEvalContext Build(const QueryFeatures& a_q) noexcept
			{
				QueryEvalContext ctx{};
				const float walkRatio = std::clamp(a_q.walkClipSpeedMps / 1.69f, 0.35f, 1.50f);
				const float jogRatio = std::clamp(a_q.jogClipSpeedMps / 3.83f, 0.35f, 1.50f);
				const float walkJogSplit = 2.40f * jogRatio;
				ctx.activelyMoving = (a_q.isMoving && a_q.desiredSpeedXY > 0.15f) || (a_q.desiredSpeedXY > 0.50f * walkRatio);
				ctx.wantsWalk = !a_q.isCrouching && ctx.activelyMoving && (a_q.walkMode || a_q.desiredSpeedXY <= walkJogSplit);
				ctx.wantsJogOrFaster = !a_q.isCrouching && a_q.desiredSpeedXY > walkJogSplit && !a_q.walkMode;
				ctx.wantsSprint = ctx.wantsJogOrFaster && a_q.sprintHeld;
				// Snappy keeps its short upright brake. A spring stop preserves the running stride.
				const float speed = a_q.actualSpeedXY / std::max(0.30f, a_q.speedScale);
				const float jogCeil = a_q.profileJogSpeedMps + (a_q.profileJogSpeedMps < 4.5f ? 0.65f : 0.15f);
				const float lightJogMin = (a_q.profileJogSpeedMps < 4.5f) ? 1.80f : 2.40f;
				if (!ctx.activelyMoving && !a_q.isCrouching && !a_q.strafeMode && !a_q.brakingFromSprint &&
				    !a_q.sprintHeld && speed < jogCeil)
					ctx.stopStyle = a_q.stopFacing.style;
				ctx.lightJogStop = a_q.crispStops && !a_q.springStops && !ctx.activelyMoving && !a_q.walkMode &&
					ctx.stopStyle == StopStyle::kForward &&
					!a_q.isCrouching && !a_q.strafeMode && !a_q.inReversal && !a_q.sprintHeld &&
					!a_q.brakingFromSprint && speed >= lightJogMin && speed < jogCeil &&
					a_q.predictedStopDistM >= 0.0f && a_q.predictedStopDistM <= 0.80f &&
					a_q.predictedStopTimeSec > 0.0f;
				ctx.desiredGait = !ctx.activelyMoving ? 0u : (ctx.wantsWalk ? 1u : (ctx.wantsSprint ? 3u : 2u));
				ctx.sharpCut90 = (!a_q.inReversal && a_q.sustainedCut90);
				ctx.sharpRev180 = (a_q.inReversal || a_q.turnAngleRad >= 2.05f);
				ctx.cruisingForward = ctx.activelyMoving && !a_q.inReversal && !ctx.sharpCut90 &&
				                      a_q.turnAngleRad < 1.15f &&
				                      ((ctx.wantsWalk || a_q.isCrouching) ? (a_q.smoothedSpeedXY >= 0.90f * walkRatio) : (a_q.smoothedSpeedXY >= 2.3f * jogRatio));
				ctx.sprintSpeedTurn = ctx.wantsSprint && a_q.actualSpeedXY >= 2.20f;
				ctx.qDispX = a_q.trajPosXY[3][0] - a_q.trajPosXY[2][0];
				ctx.qDispY = a_q.trajPosXY[3][1] - a_q.trajPosXY[2][1];
				const float predSin = (std::abs(a_q.trajDirXY[1][0]) > 0.15f)
					? a_q.trajDirXY[1][0]
					: a_q.trajDirXY[2][0];
				if (std::abs(predSin) > 0.15f) {
					ctx.predTurnDir = (predSin > 0.0f) ? 1 : -1;
				}
				return ctx;
			}
		};

		[[nodiscard]] static bool IsClipAllowedForQueryCtx(
			const ClipEntry&        a_clip,
			const QueryFeatures&    a_q,
			const QueryEvalContext& a_ctx,
			bool                    a_isCurrentClip = false,
			std::uint32_t           a_curFrame = 0) noexcept
		{
			if (a_clip.requiresGroundSelector || a_clip.isIdleBreak || a_clip.isStanceTransition || a_clip.isJump) {
				return false;
			}
			if (a_clip.isCrouch != a_q.isCrouching) {
				return false;
			}

			const bool activelyMoving = a_ctx.activelyMoving;
			const bool wantsWalk = a_ctx.wantsWalk;
			const bool wantsJogOrFaster = a_ctx.wantsJogOrFaster;
			const bool wantsSprint = a_ctx.wantsSprint;
			const std::uint8_t desiredGait = a_ctx.desiredGait;
			const bool sharpCut90 = a_ctx.sharpCut90;
			const bool sharpRev180 = a_ctx.sharpRev180;
			const bool cruisingForward = a_ctx.cruisingForward;

			const float normSpd = a_q.actualSpeedXY / std::max(0.30f, a_q.speedScale);
			// Leave room for a sprint that has already slowed during release debounce,
			// while keeping ordinary jogs (and brief jog speed spikes) out of Sprint_Stop.
			const float sprintStopMin = a_q.brakingFromSprint
				? (a_q.profileJogSpeedMps < 4.5f ? (a_q.profileJogSpeedMps - 0.15f) : 4.20f)
				: std::max(4.50f, a_q.profileJogSpeedMps + 0.15f);
			if (a_ctx.stopStyle != StopStyle::kForward && !a_clip.isStop && !a_clip.isMicroStep)
				return false;

			// 1. Gait Transitions (Walk <-> Run <-> Sprint):
			//    - Only enter when actively moving forward (no turn/reversal), desired gait != current speed band.
			//    - Immediately yield on stop, turn, reversal, or once the transition handoff frame completes.
			if (a_clip.isTransition) {
				if (!activelyMoving || sharpCut90 || sharpRev180 || a_q.turnAngleRad >= 0.90f) {
					return false;
				}
				if (a_clip.transToGait != desiredGait) {
					return false;
				}
				std::uint32_t tStart = 24u, tEnd = 42u, tExit = 50u;
				TransitionWindow(a_clip, tStart, tEnd, tExit);
				if (a_isCurrentClip) {
					return a_curFrame < tExit;
				}
				// Entry requires speed-normalized physical speed to match the source gait band (Amp/debuff safe).
				if (a_clip.transFromGait == 1) {
					return normSpd >= 0.70f && normSpd < 2.60f;
				}
				const float sprintTransSplit = std::min(5.35f, 0.5f * (a_q.profileJogSpeedMps + a_q.profileSprintSpeedMps));
				if (a_clip.transFromGait == 2) {
					return normSpd >= 2.60f && normSpd < sprintTransSplit;
				}
				if (a_clip.transFromGait == 3) {
					return normSpd >= sprintTransSplit;
				}
				return false;
			}

			// 2. Sprint clips (Loop / Start / RefaceStart / Turn / Stop):
			//    - Sprint_Stop_F can trigger while decelerating even after Shift release.
			//    - Active Sprint_Turn_180 stays allowed through its brake/pivot exit even if Starfield clears
			//      ActorState::IsSprinting near 0 m/s apex speed or Shift is released mid-pivot.
			//    - Sprint_Turn_* entry / Sprint_Loop / Sprint_Start require sprintHeld.
			if (a_clip.gait == ClipGait::kSprint) {
				if (a_clip.isStop) {
					const bool stoppingFromSprint = (a_q.desiredSpeedXY < 0.15f) &&
					                                (a_isCurrentClip || normSpd >= sprintStopMin);
					if (!stoppingFromSprint) {
						return false;
					}
				} else if (a_isCurrentClip && a_clip.isTurn && a_clip.isTurn180 && activelyMoving) {
					// Stay committed through Sprint_Turn_180 until its normal cruisingForward exitFrame.
				} else if (!a_q.sprintHeld) {
					return false;
				}
			}

			// 3. Standing turns are only entered explicitly from a planted pivot. Never Idle while moving,
			//    and never skip Stop clips straight into Idle while still carrying >= 0.35 m/s momentum.
			if (a_clip.gait == ClipGait::kStandTurn) {
				return false;
			}
			if (a_clip.gait == ClipGait::kIdle &&
			    (activelyMoving || (!a_isCurrentClip && a_q.actualSpeedXY >= 0.35f))) {
				return false;
			}

			// 4. Gait separation:
			//    - When demanding jog/sprint, never enter Walk clips.
			//    - When walking, never enter Run_Loop/Run_Start/Run_Turn.
			//    - When sprinting (Starfield IsSprinting == true), stay in Sprint clips (Sprint_Loop /
			//      Sprint_Start / Sprint_Turn / Transition_*_to_Sprint) and NEVER drop out into Run_Loop_F
			//      when speed briefly dips on curves, slopes, or obstacle grazing.
			if (wantsJogOrFaster && a_clip.gait == ClipGait::kWalk) {
				return false;
			}
			if (wantsWalk && (a_clip.gait == ClipGait::kRunLoop || a_clip.gait == ClipGait::kRunStart || a_clip.gait == ClipGait::kRunTurn)) {
				return false;
			}
			if (wantsSprint && a_clip.gait == ClipGait::kRunLoop && !a_clip.isArcLoop) {
				return false;
			}

			// 4b. Slope loops (M_Relaxed_{Walk,Run}_Slope_{up,down}_Loop_F):
			//     - Only allowed on genuine uphill/downhill terrain grades (slopeState == +-1) while cruising
			//       forward in Walk or Run (never during Sprint, sharp turns, reversals, or flat ground).
			//     - When slopeState != 0 and cruising steadily in Walk/Run, prefer the matching Slope loop
			//       over the flat Walk_Loop_F / Run_Loop_F.
			if (a_clip.slopeDir != 0) {
				if (!activelyMoving || wantsSprint || sharpCut90 || sharpRev180 ||
				    a_q.slopeState != a_clip.slopeDir) {
					return false;
				}
			} else if (a_clip.isLoop && (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kRunLoop)) {
				if (activelyMoving && !wantsSprint && a_q.slopeState != 0 &&
				    !sharpCut90 && !sharpRev180 && a_q.turnAngleRad < 0.90f) {
					return false;
				}
			}

			// 4c. Cruise Loop minimum speed floor (UE 5.8 GASP Chooser: Starts own standstill/low-speed launch,
			//     Loops only take over once real physical speed builds — eliminates skating Run_Loop_F in place
			//     during rapid A/D spamming or wall-blocked movement).
			if (a_clip.isLoop && a_clip.gait != ClipGait::kIdle) {
				const bool slowGaitLoop = (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch);
				const bool sprintLoop = (a_clip.gait == ClipGait::kSprint);
				const float minLoopSpeed = a_isCurrentClip
					? (slowGaitLoop ? 0.45f : (sprintLoop ? 1.35f : 1.15f))
					: (slowGaitLoop ? 0.80f : (sprintLoop ? 2.10f : 1.60f));
				if (a_q.smoothedSpeedXY < minLoopSpeed) {
					return false;
				}
			}

			// 4d. Curved-Arc Locomotion Loops (M_Neutral_{Walk,Run}_Arc_*_{L,R}):
			//     - Only active while genuinely carving a sustained left/right curve on flat ground
			//       (sustainedCurveDir held >= 0.20s in one direction -> zero 100ms A/D tap flicker and
			//       zero Wide->Tight->Small ramp-up hops, while excluding crouch, slopes, reversals & pivots).
			//     - M_Neutral_Run_Arc_* (5.11..5.86 m/s) covers running and sprinting turns.
			if (a_clip.isArcLoop) {
				const float maxArcTurnRad =
					(a_q.isCircling || a_isCurrentClip || std::abs(a_q.steerYawRateCw) >= 1.80f) ? 1.25f : 0.75f;
				if (!activelyMoving || a_q.isCrouching || a_q.inReversal || sharpCut90 || sharpRev180 ||
				    a_q.slopeState != 0 || a_q.turnAngleRad >= maxArcTurnRad) {
					return false;
				}
				if (wantsSprint && a_q.actualSpeedXY < 4.20f) {
					return false;
				}
				if (a_clip.gait == ClipGait::kRunLoop && a_q.actualSpeedXY < (a_isCurrentClip ? 2.20f : 2.80f)) {
					return false;
				}
				if (a_clip.gait == ClipGait::kWalk && a_q.actualSpeedXY < (a_isCurrentClip ? 1.15f : 1.40f)) {
					return false;
				}
				if (a_clip.arcDir == 0 || a_q.sustainedCurveDir != a_clip.arcDir) {
					return false;
				}
				// Require active live turning yaw rate in the arc direction so lingering sustainedCurveDir
				// from a completed standstill Reface_Start_180 pivot never flashes Walk_Arc while walking straight.
				const float minYawRate = (a_clip.gait == ClipGait::kWalk)
					? (a_isCurrentClip ? 0.45f : 0.90f)
					: (a_isCurrentClip ? 0.35f : 0.65f);
				if ((a_q.headingYawRateCw * static_cast<float>(a_clip.arcDir)) < minYawRate) {
					return false;
				}
				const float predDirX = a_q.trajDirXY[2][0];
				const float minPred = (a_clip.gait == ClipGait::kWalk && !a_isCurrentClip)
					? 0.18f
					: (a_isCurrentClip ? -0.04f : 0.08f);
				if ((predDirX * static_cast<float>(a_clip.arcDir)) < minPred) {
					return false;
				}
			}

			// 4e. Holstered 0.6m Precision Micro-Steps (brief WASD/stick nudges released from Idle/Start):
			//     - Immediately yield on active movement input or crouch.
			//     - Once entered, stay committed only while still moving OR already in the post-travel
			//       settle tail (>= microStepZeroSpeedFrame); never step 0.6m in place on a stopped capsule.
			if (a_clip.isMicroStep) {
				if (activelyMoving || a_q.isCrouching) {
					return false;
				}
				if (a_isCurrentClip) {
					return IsMicroStepStillCommitted(a_clip, a_q, a_curFrame, /*a_strafeMode=*/false);
				}
				return normSpd >= 0.25f && normSpd <= 2.35f;
			}

			// Allow new stop clips after input release. Select the gait from speed
			// and predicted stopping distance. Keep an active stop eligible until
			// the trailing foot settles.
			if (a_clip.isStop) {
				if (activelyMoving) {
					return false;
				}
				if (a_isCurrentClip && a_q.desiredSpeedXY < 0.15f && a_q.actualSpeedXY < 0.12f &&
				    a_curFrame >= StopExitFrame(a_clip, a_q)) {
					return false;
				}
				if (!a_isCurrentClip) {
					if ((normSpd < 0.25f && a_ctx.stopStyle == StopStyle::kForward) || a_clip.stopStyle != a_ctx.stopStyle) {
						return false;
					}
					if (a_q.walkSupport >= 0 && a_clip.walkSupport >= 0 && a_clip.walkSupport != a_q.walkSupport)
						return false;
					if (!a_q.isCrouching) {
						const float runStopMin = (a_ctx.stopStyle != StopStyle::kForward)
							? 1.40f
							: (a_q.crispStops ? 2.25f : 2.15f);
						// With little braking distance left on a straight stop, even a fast start can fit a walk stop.
						const bool crispShortStop = a_q.crispStops && a_ctx.stopStyle == StopStyle::kForward &&
							a_q.predictedStopDistM >= 0.0f && a_q.predictedStopDistM < 0.15f;
						// In the first 20 degrees of a reversal the approach foot is
						// still in stride. Let both gaits compete again after the plant.
						const bool overlapSpeed = a_q.springStops && !a_q.walkMode && !a_q.brakingFromSprint &&
							normSpd >= 2.30f && normSpd <= 3.60f && !crispShortStop;
						const bool runningApproach = overlapSpeed && a_q.stopFacing.fromTurn &&
							std::abs(a_q.stopFacing.turnCw) >= 160.0f * Math::kDegToRad;
						const bool overlap = overlapSpeed && !runningApproach;
						const bool wantRunStop = runningApproach || (!a_q.walkMode && normSpd >= runStopMin && !crispShortStop && !a_ctx.lightJogStop);
						if (a_clip.gait == ClipGait::kSprint && normSpd < sprintStopMin) {
							return false;
						}
						if (a_clip.gait != ClipGait::kSprint && normSpd >= sprintStopMin) {
							return false;
						}
						if (a_clip.gait == ClipGait::kRunStop && !wantRunStop && !overlap) {
							return false;
						}
						if (a_clip.gait == ClipGait::kWalk && wantRunStop && !overlap) {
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
			if (a_clip.isTurn) {
				if (!a_isCurrentClip) {
					const bool sprintSpeedTurn = wantsSprint && normSpd >= 2.20f;
					if (a_clip.gait == ClipGait::kSprint && !sprintSpeedTurn) {
						return false;
					}
					if (a_clip.gait == ClipGait::kRunTurn && sprintSpeedTurn) {
						return false;
					}
					const float minEntrySpeed = (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch)
						? 0.70f
						: (a_clip.isTurn180 ? 2.05f : 1.45f);
					if (a_q.smoothedSpeedXY < minEntrySpeed) {
						return false;
					}
					if (a_clip.isTurn180) {
						// Entering a NEW Turn_180 requires actual opposing momentum (turnAngle >= 106 deg)
						// so a lingering post-apex inReversal flag after Turn_180 exit can NEVER chain a
						// second Turn_180 while already running straight in the desired direction.
						// While circling continuously (UE 5.8 Trj_CirclingTime), require a deep > 140 deg reverse.
						if (!sharpRev180 || a_q.turnAngleRad < (a_q.isCircling ? 2.45f : 1.85f)) return false;
						// Hard-gate Turn_180 direction against committed turn sign so a Left (_L_) clip
						// can NEVER be picked for a Right (+1) reversal or vice versa.
						if (a_q.turnDirHint != 0 && a_clip.turnDir != 0 && a_clip.turnDir != a_q.turnDirHint) {
							return false;
						}
					} else {
						if (!sharpCut90 || a_q.isCircling) return false;
					}
				}
				const std::uint32_t exitFrame = TurnExitFrame(a_clip, a_q);
				if (cruisingForward && (!a_isCurrentClip || a_curFrame >= exitFrame)) {
					return false;
				}
			}

			// 7. Standing Start / Reface_Start clips across Walk, Run, Sprint, Crouch:
			//    - Own the entire low-speed launch & rapid A/D oscillation band up to Cruise Loop entry
			//      (zero speed dead-zone between Start, Turn_180, and Loop_F).
			//    - Never enter when already cruising at speed or during a genuine high-speed 180-deg reversal.
			//    - Hand off cleanly to the corresponding Loop_F once accelerated.
			if (a_clip.isStart) {
				if (!a_isCurrentClip) {
					if (a_q.isCircling && normSpd > 1.0f) return false;
					// Hard-gate Reface_Start turn direction against the capsule's live turn sign so a Left
					// (_L_) clip can NEVER fight a Right (+1) capsule turn (or vice versa) when OffsetRootBone
					// lags behind capsule heading during rapid back-and-forth spamming.
					if (a_clip.turnDir != 0) {
						const std::int8_t wantTurn = (a_q.capsuleTurnDir != 0)
							? a_q.capsuleTurnDir
							: ((std::abs(a_q.trajDirXY[1][0]) > 0.35f) ? ((a_q.trajDirXY[1][0] > 0.0f) ? 1 : -1) : 0);
						if (wantTurn != 0 && a_clip.turnDir != wantTurn) {
							return false;
						}
					}
					const bool slowGaitStart = (a_clip.gait == ClipGait::kWalk || a_clip.gait == ClipGait::kCrouch);
					const float maxStartSpeed = slowGaitStart
						? 1.05f
						: ((a_clip.gait == ClipGait::kSprint) ? 2.35f : 2.05f);
					const float minRevBlockSpeed = slowGaitStart
						? 0.70f
						: ((a_clip.gait == ClipGait::kSprint) ? 2.10f : 2.05f);
					if (a_q.smoothedSpeedXY >= maxStartSpeed ||
					    (a_q.inReversal && a_q.smoothedSpeedXY >= minRevBlockSpeed)) {
						return false;
					}
					// When sprinting from standstill, prefer Sprint_Start / Sprint_Reface_Start over Run_Start.
					if (wantsSprint && a_clip.gait != ClipGait::kSprint) {
						return false;
					}
				}
				const auto startExitFrame = StartExitFrame(a_clip, a_q);
				if (cruisingForward && (!a_isCurrentClip || a_curFrame >= startExitFrame)) {
					return false;
				}
			}

			return true;
		}

		[[nodiscard]] static bool IsClipAllowedForQuery(
			const ClipEntry&     a_clip,
			const QueryFeatures& a_q,
			bool                 a_isCurrentClip = false,
			std::uint32_t        a_curFrame = 0) noexcept
		{
			return IsClipAllowedForQueryCtx(a_clip, a_q, QueryEvalContext::Build(a_q), a_isCurrentClip, a_curFrame);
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

			[[nodiscard]] static QuerySimd4 Build(const QueryFeatures& a_q, float a_qDispX, float a_qDispY) noexcept
			{
				QuerySimd4 qs{};
				for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
					qs.trajPosX[i] = _mm_set1_ps(a_q.trajPosXY[i][0]);
					qs.trajPosY[i] = _mm_set1_ps(a_q.trajPosXY[i][1]);
					qs.trajDirX[i] = _mm_set1_ps(a_q.trajDirXY[i][0]);
					qs.trajDirY[i] = _mm_set1_ps(a_q.trajDirXY[i][1]);
				}
				qs.futDispX = _mm_set1_ps(a_qDispX);
				qs.futDispY = _mm_set1_ps(a_qDispY);
				qs.smoothedSpeedXY = _mm_set1_ps(a_q.smoothedSpeedXY);
				qs.predictedStopDistM = _mm_set1_ps(a_q.predictedStopDistM);
				qs.lFootX = _mm_set1_ps(a_q.lFootLocal[0]);
				qs.lFootY = _mm_set1_ps(a_q.lFootLocal[1]);
				qs.lFootZ = _mm_set1_ps(a_q.lFootLocal[2]);
				qs.rFootX = _mm_set1_ps(a_q.rFootLocal[0]);
				qs.rFootY = _mm_set1_ps(a_q.rFootLocal[1]);
				qs.rFootZ = _mm_set1_ps(a_q.rFootLocal[2]);
				qs.lFootVelX = _mm_set1_ps(a_q.lFootVel[0]);
				qs.lFootVelY = _mm_set1_ps(a_q.lFootVel[1]);
				qs.lFootVelZ = _mm_set1_ps(a_q.lFootVel[2]);
				qs.rFootVelX = _mm_set1_ps(a_q.rFootVel[0]);
				qs.rFootVelY = _mm_set1_ps(a_q.rFootVel[1]);
				qs.rFootVelZ = _mm_set1_ps(a_q.rFootVel[2]);
				qs.hipsVelX = _mm_set1_ps(a_q.hipsVel[0]);
				qs.hipsVelY = _mm_set1_ps(a_q.hipsVel[1]);
				qs.hipsVelZ = _mm_set1_ps(a_q.hipsVel[2]);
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
			bool  useTrajPos = true;
			bool  useTrajDir = true;
			bool  useStopDist = false;
		};

		// Shared 4-wide SSE2 AoSoA clip window scorer with 3-tier exact branchless early-out.
		// Preserves exact ascending (clip, frame) strict-'<' tie-breaking identical to the scalar loop.
		static void ScoreClipWindowSimd4(
			const MotionDatabase&  a_db,
			std::size_t            a_clipIdx,
			const ClipEntry&       a_clip,
			const QuerySimd4&      a_q,
			const ClipScoreParams& a_p,
			std::uint32_t          a_startInclusive,
			std::uint32_t          a_endExclusive,
			bool                   a_checkSelfSkip,
			bool                   a_selfStartRewind,
			std::int32_t           a_currentFrame,
			std::int32_t           a_sameClipMinJumpFrames,
			std::uint32_t          a_currentGlobal,
			float&                 a_ioBestCost,
			MatchResult&           a_ioBest) noexcept
		{
			if (a_startInclusive >= a_endExclusive || a_ioBestCost <= 0.0f) {
				return;
			}

			const SoaTrajBlock4* const trajBase = a_db.soaTrajBlocks.data() + a_clip.soaBlockStart;
			const SoaDirBlock4* const  dirBase  = a_db.soaDirBlocks.data() + a_clip.soaBlockStart;
			const SoaPoseBlock4* const poseBase = a_db.soaPoseBlocks.data() + a_clip.soaBlockStart;

			const __m128 vBase = _mm_set1_ps(a_p.basePlusBias);
			const __m128 vZero = _mm_setzero_ps();
			__m128       vBest = _mm_set1_ps(a_ioBestCost);

			const __m128 vWTp0 = _mm_set1_ps(a_p.wTp[0]);
			const __m128 vWTp1 = _mm_set1_ps(a_p.wTp[1]);
			const __m128 vWTp2 = _mm_set1_ps(a_p.wTp[2]);
			const __m128 vWTp3 = _mm_set1_ps(a_p.wTp[3]);
			const __m128 vWTp4 = _mm_set1_ps(a_p.wTp[4]);
			const __m128 vWFd  = _mm_set1_ps(a_p.wFd);
			const __m128 vWRs  = _mm_set1_ps(a_p.wRs);
			const __m128 vWStopDist = _mm_set1_ps(a_p.wStopDist);

			const __m128 vWTd0 = _mm_set1_ps(a_p.wTd[0]);
			const __m128 vWTd1 = _mm_set1_ps(a_p.wTd[1]);
			const __m128 vWTd2 = _mm_set1_ps(a_p.wTd[2]);
			const __m128 vWTd3 = _mm_set1_ps(a_p.wTd[3]);
			const __m128 vWTd4 = _mm_set1_ps(a_p.wTd[4]);

			const __m128 vWFp = _mm_set1_ps(a_p.wFp);
			const __m128 vWFv = _mm_set1_ps(a_p.wFv);
			const __m128 vWHv = _mm_set1_ps(a_p.wHv);

			auto sqDiff1 = [](__m128 a, __m128 b) noexcept {
				const __m128 d = _mm_sub_ps(a, b);
				return _mm_mul_ps(d, d);
			};
			auto sqDiff2 = [](__m128 ax, __m128 ay, __m128 bx, __m128 by) noexcept {
				const __m128 dx = _mm_sub_ps(ax, bx);
				const __m128 dy = _mm_sub_ps(ay, by);
				return _mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy));
			};
			auto sqDiff3 = [](__m128 ax, __m128 ay, __m128 az, __m128 bx, __m128 by, __m128 bz) noexcept {
				const __m128 dx = _mm_sub_ps(ax, bx);
				const __m128 dy = _mm_sub_ps(ay, by);
				const __m128 dz = _mm_sub_ps(az, bz);
				return _mm_add_ps(_mm_add_ps(_mm_mul_ps(dx, dx), _mm_mul_ps(dy, dy)), _mm_mul_ps(dz, dz));
			};

			const std::uint32_t bStart = a_startInclusive >> 2u;
			const std::uint32_t bEnd = (a_endExclusive + 3u) >> 2u;

			for (std::uint32_t b = bStart; b < bEnd; ++b) {
				const std::uint32_t f0 = b << 2u;
				int validMask = 0xF;
				if (f0 < a_startInclusive) {
					validMask &= (0xF << (a_startInclusive - f0)) & 0xF;
				}
				if (f0 + 4u > a_endExclusive) {
					validMask &= (1 << (a_endExclusive - f0)) - 1;
				}
				if (a_checkSelfSkip) {
					for (int lane = 0; lane < 4; ++lane) {
						if (validMask & (1 << lane)) {
							const std::int32_t fi = static_cast<std::int32_t>(f0 + static_cast<std::uint32_t>(lane));
							const bool skip = a_selfStartRewind
								? (fi >= a_currentFrame - 1)
								: (std::abs(fi - a_currentFrame) <= a_sameClipMinJumpFrames);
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
				if (a_p.useTrajPos) {
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp0, sqDiff2(_mm_load_ps(tb.trajPosX[0]), _mm_load_ps(tb.trajPosY[0]), a_q.trajPosX[0], a_q.trajPosY[0])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp1, sqDiff2(_mm_load_ps(tb.trajPosX[1]), _mm_load_ps(tb.trajPosY[1]), a_q.trajPosX[1], a_q.trajPosY[1])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp2, sqDiff2(_mm_load_ps(tb.trajPosX[2]), _mm_load_ps(tb.trajPosY[2]), a_q.trajPosX[2], a_q.trajPosY[2])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp3, sqDiff2(_mm_load_ps(tb.trajPosX[3]), _mm_load_ps(tb.trajPosY[3]), a_q.trajPosX[3], a_q.trajPosY[3])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTp4, sqDiff2(_mm_load_ps(tb.trajPosX[4]), _mm_load_ps(tb.trajPosY[4]), a_q.trajPosX[4], a_q.trajPosY[4])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWFd, sqDiff2(_mm_load_ps(tb.futDispX), _mm_load_ps(tb.futDispY), a_q.futDispX, a_q.futDispY)));
				}
				acc = _mm_add_ps(acc, _mm_mul_ps(vWRs, sqDiff1(_mm_load_ps(tb.rootSpeedXY), a_q.smoothedSpeedXY)));
				if (a_p.useStopDist) {
					acc = _mm_add_ps(acc, _mm_mul_ps(vWStopDist, sqDiff1(_mm_load_ps(tb.remStopDistM), a_q.predictedStopDistM)));
				}

				// Exact Early-Out #1: skip SoaDirBlock4 + SoaPoseBlock4 cache lines if all 4 lanes already >= bestCost.
				int alive = _mm_movemask_ps(_mm_cmplt_ps(acc, vBest)) & validMask;
				if (alive == 0) {
					continue;
				}

				if (a_p.useTrajDir) {
					const SoaDirBlock4& db = dirBase[b];
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd0, sqDiff2(_mm_load_ps(db.trajDirX[0]), _mm_load_ps(db.trajDirY[0]), a_q.trajDirX[0], a_q.trajDirY[0])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd1, sqDiff2(_mm_load_ps(db.trajDirX[1]), _mm_load_ps(db.trajDirY[1]), a_q.trajDirX[1], a_q.trajDirY[1])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd2, sqDiff2(_mm_load_ps(db.trajDirX[2]), _mm_load_ps(db.trajDirY[2]), a_q.trajDirX[2], a_q.trajDirY[2])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd3, sqDiff2(_mm_load_ps(db.trajDirX[3]), _mm_load_ps(db.trajDirY[3]), a_q.trajDirX[3], a_q.trajDirY[3])));
					acc = _mm_add_ps(acc, _mm_mul_ps(vWTd4, sqDiff2(_mm_load_ps(db.trajDirX[4]), _mm_load_ps(db.trajDirY[4]), a_q.trajDirX[4], a_q.trajDirY[4])));
					// Exact Early-Out #2: skip SoaPoseBlock4 cache lines if all surviving lanes now >= bestCost.
					alive &= _mm_movemask_ps(_mm_cmplt_ps(acc, vBest));
					if (alive == 0) {
						continue;
					}
				}

				const SoaPoseBlock4& pb = poseBase[b];
				const __m128 lFootSq = sqDiff3(_mm_load_ps(pb.lFootX), _mm_load_ps(pb.lFootY), _mm_load_ps(pb.lFootZ), a_q.lFootX, a_q.lFootY, a_q.lFootZ);
				const __m128 rFootSq = sqDiff3(_mm_load_ps(pb.rFootX), _mm_load_ps(pb.rFootY), _mm_load_ps(pb.rFootZ), a_q.rFootX, a_q.rFootY, a_q.rFootZ);
				acc = _mm_add_ps(acc, _mm_mul_ps(vWFp, _mm_add_ps(lFootSq, rFootSq)));

				// Exact Early-Out #3: skip footVel + hipsVel if footPos alone eliminated all lanes.
				alive &= _mm_movemask_ps(_mm_cmplt_ps(acc, vBest));
				if (alive == 0) {
					continue;
				}

				const __m128 lVelSq = sqDiff3(_mm_load_ps(pb.lFootVelX), _mm_load_ps(pb.lFootVelY), _mm_load_ps(pb.lFootVelZ), a_q.lFootVelX, a_q.lFootVelY, a_q.lFootVelZ);
				const __m128 rVelSq = sqDiff3(_mm_load_ps(pb.rFootVelX), _mm_load_ps(pb.rFootVelY), _mm_load_ps(pb.rFootVelZ), a_q.rFootVelX, a_q.rFootVelY, a_q.rFootVelZ);
				const __m128 hVelSq = sqDiff3(_mm_load_ps(pb.hipsVelX), _mm_load_ps(pb.hipsVelY), _mm_load_ps(pb.hipsVelZ), a_q.hipsVelX, a_q.hipsVelY, a_q.hipsVelZ);
				acc = _mm_add_ps(acc, _mm_mul_ps(vWFv, _mm_add_ps(lVelSq, rVelSq)));
				acc = _mm_add_ps(acc, _mm_mul_ps(vWHv, hVelSq));

				const __m128 final4 = _mm_max_ps(vZero, acc);
				const int winMask = _mm_movemask_ps(_mm_cmplt_ps(final4, vBest)) & alive;
				if (winMask != 0) {
					alignas(16) float c4[4];
					_mm_store_ps(c4, final4);
					for (int lane = 0; lane < 4; ++lane) {
						if ((winMask & (1 << lane)) && c4[lane] < a_ioBestCost) {
							const std::uint32_t f = f0 + static_cast<std::uint32_t>(lane);
							const std::uint32_t g = a_clip.startFrameIndex + f;
							a_ioBestCost = c4[lane];
							a_ioBest.clipIndex = static_cast<std::uint16_t>(a_clipIdx);
							a_ioBest.localFrame = static_cast<std::uint16_t>(f);
							a_ioBest.globalFrame = g;
							a_ioBest.cost = a_ioBestCost;
							a_ioBest.switched = (g != a_currentGlobal);
							vBest = _mm_set1_ps(a_ioBestCost);
							if (a_ioBestCost <= 0.0f) {
								return;
							}
						}
					}
				}
			}
		}

		[[nodiscard]] static MatchResult Search(
			const MotionDatabase& a_db,
			const QueryFeatures&  a_query,
			std::int32_t          a_currentClip,
			std::int32_t          a_currentFrame,
			bool                  a_forceImmediateSwitch = false,
			const MatchWeights&   a_w = {}) noexcept
		{
			MatchResult best{};
			if (a_db.Empty()) {
				return best;
			}

			float bestCost = std::numeric_limits<float>::infinity();
			std::uint32_t currentGlobal = UINT32_MAX;
			float currentCost = std::numeric_limits<float>::infinity();
			auto qCtx = QueryEvalContext::Build(a_query);
			if (!a_db.hasDirectionalStops) qCtx.stopStyle = StopStyle::kForward;

			if (a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < a_db.clips.size()) {
				const auto& clip = a_db.clips[static_cast<std::size_t>(a_currentClip)];
				const auto  clampedF = static_cast<std::uint32_t>(
					std::clamp<std::int32_t>(a_currentFrame, 0, static_cast<std::int32_t>(clip.frameCount) - 1));
				// Some jog cuts reach the normal loop handoff in flight. Let the
				// next foot land so the loop can match a real stance.
				if (clip.isTurn && !clip.isTurn180 && clip.gait == ClipGait::kRunTurn && a_query.springStops &&
				    qCtx.cruisingForward && qCtx.wantsJogOrFaster && !qCtx.wantsSprint && !a_forceImmediateSwitch &&
				    !a_query.slopeState && clampedF + a_w.nonLoopEndMarginFrames < clip.frameCount &&
				    clampedF >= TurnExitFrame(clip, a_query) && clampedF < TurnExitFrame(clip, a_query) + 8u) {
					const auto& step = a_db.frames[clip.startFrameIndex + clampedF];
					if (std::max(step.contactL, step.contactR) < 0.68f)
						return { static_cast<std::uint16_t>(a_currentClip), static_cast<std::uint16_t>(clampedF),
							clip.startFrameIndex + clampedF, 0.0f, false };
				}
				// Mover can finish a planted reversal with Stand_Turn. Only do
				// this when a moving pivot has already chosen the turn side.
				if (!qCtx.activelyMoving && !a_query.isCrouching && !a_query.strafeMode) {
					if (clip.isStandTurn && clampedF < clip.standTurnSettleFrame && !a_forceImmediateSwitch)
						return { static_cast<std::uint16_t>(a_currentClip), static_cast<std::uint16_t>(clampedF),
							clip.startFrameIndex + clampedF, 0.0f, false };
					if (clip.isTurn && clip.isTurn180 && a_query.springStops && !a_query.slopeState && a_query.stopFacing.fromTurn &&
					    qCtx.stopStyle != StopStyle::kForward && a_query.predictedStopDistM >= 0.0f) {
						// A short stop distance alone can also describe a jog
						// approaching the plant or already pushing off again.
						const bool jog = clip.gait == ClipGait::kRunTurn;
						const auto apex = TurnPhaseMatcher::ApexFrame(a_db, clip);
						const bool atPlant = !jog || (clampedF >= apex && clampedF - apex < 0.10f * clip.fps);
						if (atPlant && a_query.predictedStopDistM <= (jog ? 0.12f : 0.05f)) {
							const auto turn = a_query.stopFacing.turnCw;
							const auto index = a_db.standingTurns[MotionDatabase::StandingTurnSlot(
								std::abs(turn) >= 135.0f * Math::kDegToRad, turn > 0.0f)];
							if (index >= 0)
								return { static_cast<std::uint16_t>(index), 0, a_db.clips[index].startFrameIndex, 0.0f, true };
						}
					}
				}
				const bool nearEnd = !clip.isLoop &&
				                     (clampedF + a_w.nonLoopEndMarginFrames >= clip.frameCount);
				const bool stillAllowed =
					IsClipAllowedForQueryCtx(clip, a_query, qCtx, /*a_isCurrentClip=*/true, clampedF) &&
					!IsTurn180Cancelled(clip, a_query, clampedF);

				if (!nearEnd && stillAllowed) {
					currentGlobal = clip.startFrameIndex + clampedF;
					currentCost = ScoreFrame(
						a_db.frames[currentGlobal], a_query, a_w, clip.isLoop,
						/*a_candIsTurn180Entry=*/false, /*a_candTurnDir=*/0,
						/*a_candIsStopEntry=*/false, /*a_candIsIdle=*/(clip.gait == ClipGait::kIdle));
					if (!a_forceImmediateSwitch) {
						float bonus = a_w.continuationBonus;
						float margin = a_w.continuationMargin;
						// Strong pivot commitment strictly for 180-deg reversals across their 0 m/s plant
						// apex & exit strides (Walk/Run/Sprint_Turn_180); 90-deg cuts keep normal hysteresis.
						if (clip.isTurn && clip.isTurn180 && a_query.desiredSpeedXY > 0.5f) {
							std::uint32_t lockStart = 0u, lockEnd = 0u;
							Turn180LockWindow(clip, a_query, lockStart, lockEnd);
							if (clampedF >= lockStart && clampedF <= lockEnd) {
								bonus = 0.45f;
								margin = 3.50f;
							}
						}
						// Stop / Micro-Step commitment: once decelerating in a Stop or 0.6m Micro-Step clip,
						// stay committed cleanly through the trailing-foot weight-recovery settle frame so the
						// clip visibly lands & settles before crossfading smoothly to Stand_Idle_Loop.
						const bool commitStopOrMicro =
							(clip.isStop && (a_query.actualSpeedXY > 0.12f || clampedF < StopExitFrame(clip, a_query))) ||
							(clip.isMicroStep && IsMicroStepStillCommitted(clip, a_query, clampedF, /*a_strafeMode=*/false));
						if (commitStopOrMicro && a_query.desiredSpeedXY < 0.15f) {
							bonus = 0.50f;
							margin = 3.00f;
						}
						// Gait Transition commitment: finish the active acceleration/deceleration push-off
						// smoothly before handing off to the target gait's Loop_F.
						if (clip.isTransition && a_query.desiredSpeedXY > 0.5f) {
							bonus = 0.55f;
							margin = 2.00f;
						}
						currentCost = std::max(0.0f, currentCost * bonus - margin);
					}
					bestCost = currentCost;
					best.clipIndex = static_cast<std::uint16_t>(a_currentClip);
					best.localFrame = static_cast<std::uint16_t>(clampedF);
					best.globalFrame = currentGlobal;
					best.cost = currentCost;
					best.switched = false;
					// Every candidate cost is clamped to >= 0.0f and tested with strict '<';
					// when continuation hysteresis already yields 0.0f, no candidate can beat it.
					if (!a_forceImmediateSwitch && clip.isStart && qCtx.cruisingForward &&
					    clampedF < StartExitFrame(clip, a_query) && StraightStart(clip, a_query))
						return best;
					if (bestCost <= 0.0f || (!a_forceImmediateSwitch && clip.isStop &&
					    clip.stopStyle != StopStyle::kForward && !qCtx.activelyMoving)) {
						return best;
					}
				}
			}

			const std::size_t numClips = a_db.clips.size();
			const ClipEntry* curClipPtr =
				(a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < numClips)
					? &a_db.clips[static_cast<std::size_t>(a_currentClip)]
					: nullptr;
			const bool currentIsIdle = curClipPtr && (curClipPtr->gait == ClipGait::kIdle);
			const bool currentIsStart = curClipPtr && curClipPtr->isStart;
			const std::uint32_t curFrameU = static_cast<std::uint32_t>(std::max(0, a_currentFrame));
			const bool currentIsActiveStop =
				curClipPtr && a_query.desiredSpeedXY < 0.15f &&
				((curClipPtr->isStop && (a_query.actualSpeedXY > 0.12f || curFrameU < StopExitFrame(*curClipPtr, a_query))) ||
				 (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, a_query, curFrameU, /*a_strafeMode=*/false)));
			const bool currentIsTransition = curClipPtr && curClipPtr->isTransition;
			// Once committed into a 180-deg reversal apex (Walk/Run/Sprint_Turn_180), finish the turn
			// cleanly without mid-pivot swapping to another Turn_180 variant or aborting at 0 m/s.
			bool currentIsLockedTurn180 = false;
			if (curClipPtr && curClipPtr->isTurn && curClipPtr->isTurn180 && a_query.desiredSpeedXY > 0.5f) {
				const auto cf = static_cast<std::uint32_t>(std::max(0, a_currentFrame));
				std::uint32_t lockStart = 0u, lockEnd = 0u;
				Turn180LockWindow(*curClipPtr, a_query, lockStart, lockEnd);
				currentIsLockedTurn180 = (cf >= lockStart && cf <= lockEnd) &&
				                         !IsTurn180Cancelled(*curClipPtr, a_query, cf);
				if (currentIsLockedTurn180 && !a_forceImmediateSwitch && currentGlobal != UINT32_MAX) {
					return best;
				}
			}
			// Prevent same-direction 90-deg turn variant hopping mid-plant (e.g. Sprint_Turn_090_R_Lfoot ->
			// Sprint_Turn_090_R_Rfoot when steering with mouse during a right cut), while still allowing
			// opposite-direction S-turns (R -> L), 180-deg reversals, or straightening back into Loop_F.
			std::int8_t curActiveTurn90Dir = 0;
			if (curClipPtr && curClipPtr->isTurn && !curClipPtr->isTurn180 && a_query.desiredSpeedXY > 0.5f) {
				const auto cf = static_cast<std::uint32_t>(std::max(0, a_currentFrame));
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
			if (currentIsStart && !a_forceImmediateSwitch && currentGlobal != UINT32_MAX && a_currentFrame < 24) {
				const auto& cf = a_db.frames[currentGlobal];
				const float cTx = cf.trajPosXY[2][0];
				const float cTy = cf.trajPosXY[2][1];
				const float qTx = a_query.trajPosXY[2][0];
				const float qTy = a_query.trajPosXY[2][1];
				const float cLen = std::sqrt(cTx * cTx + cTy * cTy);
				const float qLen = std::sqrt(qTx * qTx + qTy * qTy);
				const bool trajAligned = (cLen < 0.08f || qLen < 0.08f) ||
					(((cTx * qTx + cTy * qTy) / (cLen * qLen)) >= 0.45f);
				const bool speedInSync = (a_query.smoothedSpeedXY >= 0.85f) ||
					(a_currentFrame < 12) ||
					(cf.rootSpeedXY <= a_query.smoothedSpeedXY + 1.45f);
				const bool turnDirMatches =
					(curClipPtr->turnDir == 0) ||
					(a_query.capsuleTurnDir == 0) ||
					(curClipPtr->turnDir == a_query.capsuleTurnDir);
				const bool angleOk = (curClipPtr->turnDir != 0)
					? turnDirMatches
					: (a_query.turnAngleRad < 1.35f);
				const bool trajOk = trajAligned || (curClipPtr->turnDir != 0 && turnDirMatches && a_currentFrame < 14);
				lockOtherStarts = trajOk && speedInSync && angleOk;
			}
			// Only rewind an active Start clip back into its standstill entry window when the capsule is
			// genuinely near-stationary (< 0.85 mocap speed) AND the clip has outrun it — NEVER rewind a
			// moving 1.2..2.1 m/s character back to frame 0..2 standstill.
			const bool allowSelfStartReset =
				currentIsStart && !lockOtherStarts && currentGlobal != UINT32_MAX &&
				(a_query.smoothedSpeedXY < 0.85f) &&
				(a_db.frames[currentGlobal].rootSpeedXY > a_query.smoothedSpeedXY + 0.90f);

			const float normSpd = a_query.actualSpeedXY / std::max(0.30f, a_query.speedScale);
			const float tapVx = a_query.trajPosXY[1][0] - a_query.trajPosXY[0][0];
			const float tapVy = a_query.trajPosXY[1][1] - a_query.trajPosXY[0][1];
			const float tapVLen = std::sqrt(tapVx * tapVx + tapVy * tapVy);
			const float futureStopDist = std::sqrt(
				a_query.trajPosXY[4][0] * a_query.trajPosXY[4][0] +
				a_query.trajPosXY[4][1] * a_query.trajPosXY[4][1]);
			// Holstered 0.6m micro-steps fire ONLY when the capsule genuinely still has >= 0.20 m
			// of remaining stopping coast (never on quick Responsive taps that stop within 2-9 cm,
			// which fall back cleanly to normal Walk_Stop / Idle instead of stepping 0.6m in place).
			// Brief standstill taps qualify only early in a Start clip (< 0.37 s),
			// never after a sustained walk/run stride has already developed inside Walk_Start_F.
			const bool tapQualifiesFromIdle = currentIsIdle && (normSpd >= 0.40f) && (tapVLen >= 0.10f);
			const bool tapQualifiesFromStart = currentIsStart && (curFrameU < 22u) && (normSpd >= 0.25f) && (tapVLen >= 0.06f);
			const bool useMicroStepTap = a_db.hasMicroStepClips && !qCtx.activelyMoving && !a_query.isCrouching &&
			                             (tapQualifiesFromIdle || tapQualifiesFromStart) &&
			                             (normSpd <= 2.35f) && (futureStopDist >= 0.20f);

			const bool useSimdIndex = a_db.hasSearchIndex && !a_db.soaTrajBlocks.empty();
			const std::vector<std::uint16_t>* clipBucket = nullptr;
			if (useSimdIndex) {
				if (a_query.isCrouching) {
					clipBucket = qCtx.activelyMoving ? &a_db.holsteredCrouchMovingClips : &a_db.holsteredCrouchClips;
				} else {
					clipBucket = qCtx.activelyMoving ? &a_db.holsteredStandMovingClips : &a_db.holsteredStandClips;
				}
			}
			const QuerySimd4 qSimd = useSimdIndex
				? QuerySimd4::Build(a_query, qCtx.qDispX, qCtx.qDispY)
				: QuerySimd4{};
			const std::size_t iterCount = clipBucket ? clipBucket->size() : numClips;

			for (std::size_t idx = 0; idx < iterCount; ++idx) {
				const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
				const auto& clip = a_db.clips[c];
				if (!IsClipAllowedForQueryCtx(clip, a_query, qCtx, /*a_isCurrentClip=*/false, 0u)) {
					continue;
				}
				if (currentIsLockedTurn180 && !a_forceImmediateSwitch &&
				    static_cast<std::int32_t>(c) != a_currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				if (curActiveTurn90Dir != 0 && !a_forceImmediateSwitch &&
				    clip.isTurn && !clip.isTurn180 &&
				    clip.turnDir == curActiveTurn90Dir &&
				    static_cast<std::int32_t>(c) != a_currentClip) {
					continue;
				}
				if (a_query.springStops && curActiveTurn90Dir != 0 && !a_forceImmediateSwitch &&
				    !a_query.inReversal && clip.isStart && clip.turnDir == curActiveTurn90Dir)
					continue;
				if (clip.isTransition && static_cast<std::int32_t>(c) != a_currentClip) {
					if (curClipPtr && curLoopGait != clip.transFromGait) {
						continue;
					}
				}
				float microStepDirPenalty = 0.0f;
				if (clip.isMicroStep && static_cast<std::int32_t>(c) != a_currentClip) {
					if (!useMicroStepTap) {
						continue;
					}
					const float dirDot = (tapVx * clip.microStepDirX + tapVy * clip.microStepDirY) / tapVLen;
					if (dirDot < 0.70f) {
						continue;
					}
					microStepDirPenalty = (1.0f - dirDot) * 16.0f;
				}
				if (clip.isStop && static_cast<std::int32_t>(c) != a_currentClip && useMicroStepTap) {
					continue;
				}
				// Never enter a Stop skid directly out of stationary Idle on a micro-tap / bump.
				if (currentIsIdle && clip.isStop && a_query.actualSpeedXY < 0.85f) {
					continue;
				}
				// Prevent mid-stop clip hopping (e.g. Sprint_Stop -> Run_Stop -> Walk_Stop -> premature Idle):
				// finish the committed stop or micro-step clip smoothly through braking AND trailing-foot settle.
				if (currentIsActiveStop && (!a_forceImmediateSwitch || FullForwardStop(*curClipPtr, a_query)) &&
				    static_cast<std::int32_t>(c) != a_currentClip &&
				    (clip.isStop || clip.isMicroStep || clip.gait == ClipGait::kIdle)) {
					continue;
				}
				// Prevent double-start hopping (e.g. Reface_Start_090 -> Start_F -> Loop_F) during steady launches.
				if (lockOtherStarts && clip.isStart && static_cast<std::int32_t>(c) != a_currentClip) {
					continue;
				}
				// Never let a standstill Start/Reface_Start clip hijack an active Cruise Loop while still
				// moving above the loop's sustain floor (eliminates 1.8..2.2 m/s Run_Loop -> Reface_Start snaps).
				if (curLoopGait != 0u && !a_forceImmediateSwitch && !a_query.inReversal &&
				    clip.isStart && currentGlobal != UINT32_MAX) {
					continue;
				}
				// Prevent transition-to-transition hopping on the same gait switch.
				if (currentIsTransition && !a_forceImmediateSwitch &&
				    clip.isTransition && static_cast<std::int32_t>(c) != a_currentClip) {
					continue;
				}
				// During steady periodic searches, never jump between strides inside the same clip
				// (eliminates multi-cycle loop ping-pong like Run_Loop f45 <-> f64), except when an
				// active Start clip reversed or outran the capsule and needs to rewind into f=0..14.
				const bool selfStartRewind = allowSelfStartReset && (static_cast<std::int32_t>(c) == a_currentClip);
				if (!a_forceImmediateSwitch && !selfStartRewind &&
				    static_cast<std::int32_t>(c) == a_currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = 0u;
				EntryFrameWindow(clip, (static_cast<std::int32_t>(c) == a_currentClip) && !selfStartRewind, a_w, startInclusive, endExclusive, a_query.crispStops);
				if (static_cast<std::int32_t>(c) != a_currentClip) {
					// Mover enters the walk reversal near the end of the
					// authored window, just before the support foot plants.
					if (a_query.springStops && clip.isTurn && clip.isTurn180 && clip.gait == ClipGait::kWalk &&
					    clip.hasBakedEntryWindow && endExclusive > 3u)
						startInclusive = std::max(startInclusive, endExclusive - 3u);
					if (a_query.springStops && clip.isTurn && clip.isTurn180 && clip.gait == ClipGait::kRunTurn &&
					    clip.hasBakedEntryWindow && endExclusive > 0u) {
						// Leave up to one approach step before the planted foot.
						const auto apex = TurnPhaseMatcher::ApexFrame(a_db, clip);
						const auto lead = static_cast<std::uint32_t>(std::round(0.30f * clip.fps));
						if (apex > lead) startInclusive = std::max(startInclusive, std::min(apex - lead, endExclusive - 1u));
					}
					if (clip.isStop && !clip.isMicroStep && a_query.desiredSpeedXY < 0.15f && a_query.predictedStopDistM >= 0.0f) {
						const std::uint32_t origStart = startInclusive;
						const std::uint32_t origEnd = endExclusive;
						StopDistanceMatcher::AdjustStopEntryWindowForDistance(
							a_db, clip, a_query.predictedStopDistM, StopSettleFrame(clip), startInclusive, endExclusive);
						// Stay within one or two frames of a playable stride. A late
						// pose match can already be planted before the incoming jog lifts.
						if (IsSpringRunStop(clip, a_query) && a_query.predictedStopTimeSec > 0.0f &&
						    endExclusive > startInclusive && clip.stopZeroSpeedFrame > 0u) {
							const float remaining = a_query.predictedStopTimeSec * clip.fps;
							const float zero = static_cast<float>(clip.stopZeroSpeedFrame);
							const auto first = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 1.18f - 0.25f));
							const auto last = static_cast<std::uint32_t>(std::max(0.0f, zero - remaining * 0.88f + 1.0f));
							startInclusive = std::clamp(first, startInclusive, endExclusive - 1u);
							endExclusive = std::clamp(last + 1u, startInclusive + 1u, endExclusive);
						}
						// A short, hard brake can cover the same distance as a long
						// walking plant. Skip frames too early to finish at the rate cap.
						if (a_query.crispStops && clip.gait == ClipGait::kWalk && a_query.predictedStopTimeSec > 0.0f &&
						    endExclusive > startInclusive && clip.stopZeroSpeedFrame > 0u) {
							const float brakeFrames = a_query.predictedStopTimeSec * clip.fps;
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
					AdvanceShortStopEntryWindow(a_db, clip, a_query, futureStopDist, /*a_strafeMode=*/false, startInclusive, endExclusive);
					// Search the heel strike even if a short capsule brake would
					// otherwise jump past it. Both feet can still compete mid-swing.
					if (FullForwardStop(clip, a_query) && clip.gait == ClipGait::kWalk && clip.hasBakedEntryWindow) {
						endExclusive = clip.entryEndFrame;
						startInclusive = std::max(clip.entryStartFrame, endExclusive - std::min(4u, endExclusive));
					}
					if (curClipPtr && FullForwardStop(*curClipPtr, a_query) && clip.gait == ClipGait::kIdle &&
					    !clip.isIdleBreak && clip.frameCount > 7u && !a_query.isMoving) {
						startInclusive = 7u;
						endExclusive = 8u;
					}
					// Begin forward starts with both feet on the ground.
					// Score both leads before either leg has swung.
					if ((currentIsIdle || (curClipPtr && curClipPtr->isStop && curClipPtr->stopStyle == StopStyle::kForward)) &&
					    clip.isStart && clip.turnDir == 0 && !a_query.inReversal && !a_query.strafeMode &&
					    (clip.gait == ClipGait::kWalk || clip.gait == ClipGait::kRunStart) && startInclusive == 0u) {
						if (clip.gait == ClipGait::kWalk && curClipPtr->walkLiftFrame &&
						    curFrameU < curClipPtr->stopRecoveryFrame && clip.frameCount > 7) {
							// Frame zero is nearly identical for the two starts. Look
							// ahead to the first step to avoid lifting the support foot.
							const bool leftPlant = (curClipPtr->walkSupport == 0) == (curFrameU < curClipPtr->walkLiftFrame);
							const auto& step = a_db.frames[clip.startFrameIndex + 7];
							if ((leftPlant ? step.contactL : step.contactR) < 0.42f) continue;
						}
						endExclusive = 1u;
					}
					if (clip.RefacingStop() && a_db.frameRemainingYawCcw.size() == a_db.frames.size()) {
						// Distance matching can push a short brake past the authored
						// entry window and skip the pivot's weight shift.
						if ((a_query.stopFacing.fromTurn || a_query.crispStops) && clip.hasBakedEntryWindow) {
							endExclusive = std::min(endExclusive, clip.entryEndFrame);
						}
						// A short brake can otherwise enter after the turn has already
						// happened. Leave enough yaw for the planted pivot to play.
						const auto* yaw = a_db.frameRemainingYawCcw.data() + clip.startFrameIndex;
						const float minimum = 0.72f * std::abs(yaw[0]);
						while (endExclusive > 1 && std::abs(yaw[endExclusive - 1]) < minimum) --endExclusive;
						if (endExclusive) startInclusive = std::min(startInclusive, endExclusive - 1);
					}
				}

				// Hoist all clip-constant scoring weights and base penalties outside the per-frame loop.
				const float transitionBias = clip.isTransition ? -0.85f : 0.0f;
				const bool isTurn180Entry = clip.isTurn && clip.isTurn180 && (static_cast<std::int32_t>(c) != a_currentClip);
				const bool isStopEntry = clip.isStop && (static_cast<std::int32_t>(c) != a_currentClip) && (a_query.desiredSpeedXY < 0.15f);
				const bool isMicroStepEntry = clip.isMicroStep && (static_cast<std::int32_t>(c) != a_currentClip) && (a_query.desiredSpeedXY < 0.15f);
				const bool isStartEntry = clip.isStart && (static_cast<std::int32_t>(c) != a_currentClip || selfStartRewind);
				const bool revEntry = isTurn180Entry && qCtx.sharpRev180;
				const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && (a_query.desiredSpeedXY < 0.15f) && (a_query.actualSpeedXY < 0.25f);
				const bool startTrajBoost = isStartEntry && (a_query.desiredSpeedXY > 0.5f);

				const bool shortOrStartStop = isStopEntry && (currentIsStart || a_query.actualSpeedXY < 1.80f);
				const float tpScale = idlePoseOnly ? 0.0f : (revEntry ? 0.35f : (isStopEntry ? 0.22f : (isMicroStepEntry ? 0.65f : (startTrajBoost ? 1.35f : 1.0f))));
				const bool  useTrajDir = !revEntry && !idlePoseOnly && !isMicroStepEntry;
				const float fpScale = revEntry ? 3.5f : (shortOrStartStop ? 5.5f : (isStopEntry ? 4.2f : (isMicroStepEntry ? 2.2f : 1.0f)));
				// During short Start -> Stop releases, foot velocities are about to decelerate/plant rather
				// than continue accelerating; prioritize foot position continuity so MotionMatcher never
				// picks the opposite leg 40 cm away just to match outgoing Start swing velocity.
				const float fvScale = revEntry ? 2.0f : (shortOrStartStop ? 0.60f : (isStopEntry ? 2.2f : (isMicroStepEntry ? 1.5f : 1.0f)));
				const float rsScale = isStopEntry ? 0.20f : (isMicroStepEntry ? 0.50f : 1.0f);
				const float vol = (!isStopEntry && !isStartEntry && !isMicroStepEntry)
					? std::clamp(a_query.intentVolatility, 0.0f, 1.0f)
					: 0.0f;
				const float farScale3 = 1.0f - 0.35f * vol;
				const float farScale4 = 1.0f - 0.65f * vol;
				const float futDispVolScale = 1.0f - 0.30f * vol;

				const float wTp0 = a_w.trajPos[0] * tpScale;
				const float wTp1 = a_w.trajPos[1] * tpScale;
				const float wTp2 = a_w.trajPos[2] * tpScale;
				const float wTp3 = a_w.trajPos[3] * farScale3 * tpScale;
				const float wTp4 = a_w.trajPos[4] * farScale4 * tpScale;
				const float wTd0 = a_w.trajDir[0];
				const float wTd1 = a_w.trajDir[1];
				const float wTd2 = a_w.trajDir[2];
				const float wTd3 = a_w.trajDir[3] * farScale3;
				const float wTd4 = a_w.trajDir[4] * farScale4;
				const float wFd = a_w.futureDisp * futDispVolScale * tpScale;
				const float wFp = a_w.footPos * fpScale;
				const float wFv = a_w.footVel * fvScale;
				const float wHv = a_w.hipsVel;
				const float wRs = a_w.rootSpeed * rsScale;

				float clipBasePenalty = microStepDirPenalty;
				// A raised swing foot may still be behind the stance foot at release.
				// Prefer its upcoming plant, using the contact at the end of braking.
				if (qCtx.lightJogStop && isStopEntry && clip.gait == ClipGait::kWalk &&
				    clip.stopZeroSpeedFrame > 0u && clip.stopZeroSpeedFrame < clip.frameCount) {
					const auto& plant = a_db.frames[clip.startFrameIndex + clip.stopZeroSpeedFrame];
					const float swing = a_query.rFootLocal[2] - a_query.lFootLocal[2];
					if (swing * (plant.contactR - plant.contactL) < 0.0f) {
						clipBasePenalty += 8.0f * Math::Smoothstep(0.06f, 0.25f, std::abs(swing));
					}
				}
				if (revEntry && clip.turnDir != 0 && qCtx.predTurnDir != 0 && clip.turnDir != qCtx.predTurnDir) {
					clipBasePenalty += 8.0f;
				}
				if (a_query.desiredSpeedXY < 0.15f) {
					if (a_query.smoothedSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
						clipBasePenalty += a_w.stationaryNonLoopPenalty;
					} else if (a_query.smoothedSpeedXY >= 0.45f && clip.isLoop) {
						clipBasePenalty += a_w.stoppingLoopPenalty;
					}
				} else if (!clip.isLoop) {
					clipBasePenalty += 0.35f;
				}

				const bool checkSelfSkip = (static_cast<std::int32_t>(c) == a_currentClip);
				const bool useStopDistCost =
					isStopEntry && !clip.isMicroStep && a_query.predictedStopDistM >= 0.0f &&
					clip.stopZeroSpeedFrame > 0u &&
					a_db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;

				const float stopDistanceWeight = a_query.springStops ? 4.0f * a_w.stopDist : a_w.stopDist;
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
					sp.wFp = wFp;
					sp.wFv = wFv;
					sp.wHv = wHv;
					sp.useTrajPos = (tpScale > 0.0f);
					sp.useTrajDir = useTrajDir;
					sp.useStopDist = useStopDistCost;

					ScoreClipWindowSimd4(
						a_db, c, clip, qSimd, sp,
						startInclusive, endExclusive,
						checkSelfSkip, selfStartRewind,
						a_currentFrame, a_w.sameClipMinJumpFrames,
						currentGlobal, bestCost, best);
					if (bestCost <= 0.0f) {
						return best;
					}
					continue;
				}

				const MmdbFrame* const clipFrames = a_db.frames.data() + clip.startFrameIndex;
				const float* const clipRemStopDist = useStopDistCost
					? (a_db.frameRemainingStopDistM.data() + clip.startFrameIndex)
					: nullptr;

				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					if (checkSelfSkip) {
						if (selfStartRewind) {
							if (static_cast<std::int32_t>(f) >= a_currentFrame - 1) {
								continue;
							}
						} else if (std::abs(static_cast<std::int32_t>(f) - a_currentFrame) <= a_w.sameClipMinJumpFrames) {
							continue;
						}
					}
					const MmdbFrame& cand = clipFrames[f];

					// The remaining foot and hip costs are nonnegative, so the partial
					// cost plus transition bias is a lower bound.
					float partial = clipBasePenalty;
					{
						const float px0 = cand.trajPosXY[0][0] - a_query.trajPosXY[0][0];
						const float py0 = cand.trajPosXY[0][1] - a_query.trajPosXY[0][1];
						const float px1 = cand.trajPosXY[1][0] - a_query.trajPosXY[1][0];
						const float py1 = cand.trajPosXY[1][1] - a_query.trajPosXY[1][1];
						const float px2 = cand.trajPosXY[2][0] - a_query.trajPosXY[2][0];
						const float py2 = cand.trajPosXY[2][1] - a_query.trajPosXY[2][1];
						const float px3 = cand.trajPosXY[3][0] - a_query.trajPosXY[3][0];
						const float py3 = cand.trajPosXY[3][1] - a_query.trajPosXY[3][1];
						const float px4 = cand.trajPosXY[4][0] - a_query.trajPosXY[4][0];
						const float py4 = cand.trajPosXY[4][1] - a_query.trajPosXY[4][1];
						partial += wTp0 * (px0 * px0 + py0 * py0)
						         + wTp1 * (px1 * px1 + py1 * py1)
						         + wTp2 * (px2 * px2 + py2 * py2)
						         + wTp3 * (px3 * px3 + py3 * py3)
						         + wTp4 * (px4 * px4 + py4 * py4);
					}
					if (useTrajDir) {
						const float dx0 = cand.trajDirXY[0][0] - a_query.trajDirXY[0][0];
						const float dy0 = cand.trajDirXY[0][1] - a_query.trajDirXY[0][1];
						const float dx1 = cand.trajDirXY[1][0] - a_query.trajDirXY[1][0];
						const float dy1 = cand.trajDirXY[1][1] - a_query.trajDirXY[1][1];
						const float dx2 = cand.trajDirXY[2][0] - a_query.trajDirXY[2][0];
						const float dy2 = cand.trajDirXY[2][1] - a_query.trajDirXY[2][1];
						const float dx3 = cand.trajDirXY[3][0] - a_query.trajDirXY[3][0];
						const float dy3 = cand.trajDirXY[3][1] - a_query.trajDirXY[3][1];
						const float dx4 = cand.trajDirXY[4][0] - a_query.trajDirXY[4][0];
						const float dy4 = cand.trajDirXY[4][1] - a_query.trajDirXY[4][1];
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
						const float spdErr = cand.rootSpeedXY - a_query.smoothedSpeedXY;
						partial += wRs * (spdErr * spdErr);
					}
					if (clipRemStopDist) {
						const float distErr = clipRemStopDist[f] - a_query.predictedStopDistM;
						partial += stopDistanceWeight * (distErr * distErr);
					}

					if (partial + transitionBias >= bestCost) {
						continue;
					}

					auto sq3 = [](const float a[3], const float b[3]) noexcept {
						const float dx = a[0] - b[0];
						const float dy = a[1] - b[1];
						const float dz = a[2] - b[2];
						return dx * dx + dy * dy + dz * dz;
					};
					partial += wFp * (sq3(cand.lFootLocal, a_query.lFootLocal) + sq3(cand.rFootLocal, a_query.rFootLocal));
					partial += wFv * (sq3(cand.lFootVel, a_query.lFootVel) + sq3(cand.rFootVel, a_query.rFootVel));
					partial += wHv * sq3(cand.hipsVel, a_query.hipsVel);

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

		[[nodiscard]] static std::uint32_t StrafeStopSettleFrame(const ClipEntry& a_clip) noexcept
		{
			if (a_clip.isMicroStep) {
				return (a_clip.microStepSettleFrame > 0u)
					? static_cast<std::uint32_t>(a_clip.microStepSettleFrame)
					: 30u;
			}
			const std::uint32_t endCap = (a_clip.frameCount > 4u) ? (a_clip.frameCount - 4u) : a_clip.frameCount;
			const std::uint32_t base = (a_clip.apexFrame > 0u) ? a_clip.apexFrame : 28u;
			return std::min<std::uint32_t>(endCap, base + 22u);
		}

		[[nodiscard]] static std::uint32_t StrafePivotExitFrame(const ClipEntry& a_clip) noexcept
		{
			const std::uint32_t endCap = (a_clip.frameCount > 6u) ? (a_clip.frameCount - 6u) : a_clip.frameCount;
			const std::uint32_t base = (a_clip.apexFrame > 0u) ? a_clip.apexFrame : 28u;
			return std::min<std::uint32_t>(endCap, base + 18u);
		}

		static void StrafeEntryFrameWindow(
			const ClipEntry&    a_clip,
			bool                a_isCurrentClip,
			const MatchWeights& a_w,
			std::uint32_t&      a_outStart,
			std::uint32_t&      a_outEnd) noexcept
		{
			a_outStart = 0u;
			a_outEnd = a_clip.isLoop
				? a_clip.frameCount
				: (a_clip.frameCount > a_w.nonLoopEntryMarginFrames
					? a_clip.frameCount - a_w.nonLoopEntryMarginFrames
					: 1u);
			if (a_clip.frameCount == 0u) {
				return;
			}
			if (a_clip.isStandTurn) {
				// Always enter (or re-chain after settle) Stand_Turn / Crouch_Idle_Turn at frame 0
				// (idle stance and full authored yaw). Entering at f=4..5 skipped half of 045's
				// root yaw and popped the feet sideways.
				a_outStart = 0u;
				a_outEnd = 1u;
				return;
			}
			if (a_isCurrentClip) {
				return;
			}
			const auto clampStart = [&](std::uint32_t s) noexcept {
				return std::min<std::uint32_t>(s, a_outEnd > 0u ? a_outEnd - 1u : 0u);
			};
			if (a_clip.isStart) {
				if (a_clip.hasBakedEntryWindow && (a_clip.entryEndFrame > a_clip.entryStartFrame)) {
					a_outStart = std::min<std::uint32_t>(a_clip.entryStartFrame, a_clip.frameCount - 1u);
					a_outEnd = std::clamp<std::uint32_t>(a_clip.entryEndFrame, a_outStart + 1u, std::min<std::uint32_t>(a_outEnd, a_outStart + 14u));
				} else {
					a_outStart = 0u;
					a_outEnd = std::min<std::uint32_t>(a_outEnd, 12u);
				}
				return;
			}
			if (a_clip.isPivot || a_clip.isBoxCut) {
				// Use baked entry window when tight (Run_Pivot / Run_Box); otherwise center tightly around apexFrame
				// (Walk_Pivot / Crouch_Pivot have wide baked windows starting 60-80f before the braking plant).
				if (a_clip.hasBakedEntryWindow &&
				    a_clip.entryEndFrame > a_clip.entryStartFrame &&
				    (a_clip.entryEndFrame - a_clip.entryStartFrame) <= 24u) {
					a_outStart = std::min<std::uint32_t>(a_clip.entryStartFrame, a_clip.frameCount - 1u);
					a_outEnd = std::clamp<std::uint32_t>(a_clip.entryEndFrame, a_outStart + 1u, a_clip.frameCount);
				} else {
					const std::uint32_t apex = (a_clip.apexFrame > 0u) ? a_clip.apexFrame : 24u;
					const std::uint32_t lo = (apex > 18u) ? (apex - 18u) : 0u;
					const std::uint32_t hi = std::min<std::uint32_t>(a_outEnd, apex + 3u);
					a_outStart = clampStart(lo);
					a_outEnd = std::max<std::uint32_t>(a_outStart + 1u, hi);
				}
				return;
			}
			if (a_clip.isMicroStep) {
				a_outStart = 0u;
				a_outEnd = std::min<std::uint32_t>(a_outEnd, 12u);
				return;
			}
			if (a_clip.isStop) {
				if (a_clip.hasBakedEntryWindow &&
				    a_clip.entryEndFrame > a_clip.entryStartFrame &&
				    (a_clip.entryEndFrame - a_clip.entryStartFrame) <= 32u) {
					a_outStart = std::min<std::uint32_t>(a_clip.entryStartFrame, a_clip.frameCount - 1u);
					a_outEnd = std::clamp<std::uint32_t>(a_clip.entryEndFrame, a_outStart + 1u, a_clip.frameCount);
				} else {
					const std::uint32_t apex = (a_clip.apexFrame > 0u) ? a_clip.apexFrame : 26u;
					const std::uint32_t lo = (apex > 16u) ? (apex - 16u) : 0u;
					const std::uint32_t hi = std::min<std::uint32_t>(a_outEnd, apex + 2u);
					a_outStart = clampStart(lo);
					a_outEnd = std::max<std::uint32_t>(a_outStart + 1u, hi);
				}
				return;
			}
			if (a_clip.isTransition) {
				std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
				TransitionWindow(a_clip, tStart, tEnd, tExit);
				a_outStart = clampStart(tStart);
				a_outEnd = std::min<std::uint32_t>(a_outEnd, tEnd + 1u);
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
				const QueryFeatures&  a_q,
				const MotionDatabase* a_db = nullptr) noexcept
			{
				StrafeEvalContext ctx{};
				ctx.activelyMoving = a_q.isMoving && (a_q.desiredSpeedXY > 0.15f);
				ctx.wantsSprint = !a_q.isCrouching && ctx.activelyMoving && a_q.sprintHeld && (a_q.moveLocalY > 0.25f);
				ctx.wantsWalk = !a_q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint &&
				                (a_q.walkMode || a_q.desiredSpeedXY <= 2.35f);
				ctx.wantsRun = !a_q.isCrouching && ctx.activelyMoving && !ctx.wantsSprint && !ctx.wantsWalk;
				ctx.desiredGait = !ctx.activelyMoving ? 0u : (ctx.wantsWalk ? 1u : (ctx.wantsSprint ? 3u : 2u));
				ctx.stationaryTurn = !ctx.activelyMoving && (a_q.actualSpeedXY < 0.30f) &&
				                     (std::abs(a_q.turnInPlaceDeltaCw) >= 0.45f);
				ctx.wantTurnDir = (a_q.turnInPlaceDeltaCw > 0.0f) ? 1 : -1;
				const std::size_t capIdx = a_q.isCrouching ? 0u : static_cast<std::size_t>(ctx.desiredGait);
				if (a_db && a_db->hasSearchIndex && capIdx < 4u) {
					ctx.hasBoxCutForGait = a_db->hasStrafeBoxCutByGait[capIdx];
					ctx.hasPivotForGait = a_db->hasStrafePivotByGait[capIdx];
				} else if (a_db && !a_db->clips.empty() && capIdx < 4u) {
					bool foundBox = false;
					bool foundPivot = false;
					for (const auto& c : a_db->clips) {
						if (c.isCrouch != a_q.isCrouching) continue;
						if (!a_q.isCrouching) {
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
			const ClipEntry&         a_clip,
			const QueryFeatures&     a_q,
			const StrafeEvalContext& a_ctx,
			bool                     a_isCurrentClip = false,
			std::uint32_t            a_curFrame = 0) noexcept
		{
			if (a_clip.requiresGroundSelector || a_clip.isIdleBreak || a_clip.isStanceTransition || a_clip.isJump || a_clip.isArcLoop || a_clip.isTurn) {
				return false;
			}
			if (a_clip.isCrouch != a_q.isCrouching) {
				return false;
			}

			const bool activelyMoving = a_ctx.activelyMoving;
			const bool wantsSprint = a_ctx.wantsSprint;
			const bool wantsWalk = a_ctx.wantsWalk;
			const bool wantsRun = a_ctx.wantsRun;
			const std::uint8_t desiredGait = a_ctx.desiredGait;

			// 1. Stationary Turn-In-Place (Stand_Turn / Crouch_Idle_Turn):
			//    Triggered strictly by true camera-to-visual-feet yaw gap (`turnInPlaceDeltaCw`,
			//    immune to Starfield's -27 deg capsule counter-windup), commits through full 2-foot
			//    standTurnSettleFrame, then hands cleanly to Idle with zero phantom extra steps.
			if (a_clip.isStandTurn) {
				if (activelyMoving || a_q.actualSpeedXY >= 0.35f) {
					return false;
				}
				if (a_isCurrentClip) {
					const std::uint32_t settleF = (a_clip.standTurnSettleFrame > 0u)
						? static_cast<std::uint32_t>(a_clip.standTurnSettleFrame)
						: 24u;
					return a_curFrame < settleF;
				}
				if (std::abs(a_q.turnInPlaceDeltaCw) < 0.45f) {
					return false;
				}
				if (a_clip.turnDir != 0 && a_clip.turnDir != a_ctx.wantTurnDir) {
					return false;
				}
				return true;
			}

			// 2. Idle Loops (Stand_Idle_Loop / Crouch_Idle_Loop):
			if (a_clip.gait == ClipGait::kIdle) {
				if (activelyMoving || (!a_isCurrentClip && a_q.actualSpeedXY >= 0.35f)) {
					return false;
				}
				return true;
			}

			// 3. Gait Transitions (Walk <-> Run for moving ADS toggle, Run <-> Sprint):
			if (a_clip.isTransition) {
				if (a_q.isCrouching || !activelyMoving || a_q.strafeReversal || a_q.strafeCut90 || a_q.moveLocalY <= 0.35f) {
					return false;
				}
				if (a_clip.transToGait != desiredGait) {
					return false;
				}
				std::uint32_t tStart = 20u, tEnd = 38u, tExit = 46u;
				TransitionWindow(a_clip, tStart, tEnd, tExit);
				if (a_isCurrentClip) {
					return a_curFrame < tExit;
				}
				if (a_clip.transFromGait == 1) {
					return a_q.actualSpeedXY >= 0.70f && a_q.actualSpeedXY < 2.60f;
				}
				const float sprintTransSplit = std::min(5.35f, 0.5f * (a_q.profileJogSpeedMps + a_q.profileSprintSpeedMps));
				if (a_clip.transFromGait == 2) {
					return a_q.actualSpeedXY >= 2.60f && a_q.actualSpeedXY < sprintTransSplit;
				}
				if (a_clip.transFromGait == 3) {
					return a_q.actualSpeedXY >= sprintTransSplit;
				}
				return false;
			}

			// 4a. Avoidance 0.6m Micro-Steps (brief WASD sub-step taps released from standstill Idle/Start):
			//     Never hijack sustained movement (yield immediately on WASD); never step in place once
			//     stopped before the clip finishes its forward travel stride.
			if (a_clip.isMicroStep) {
				if (activelyMoving || a_q.isCrouching) {
					return false;
				}
				if (a_isCurrentClip) {
					return IsMicroStepStillCommitted(a_clip, a_q, a_curFrame, /*a_strafeMode=*/true);
				}
				return a_q.actualSpeedXY >= 0.28f && a_q.actualSpeedXY <= 2.35f;
			}

			// 4. 8-Way Stops (Walk_Stop / Run_Stop / Sprint_Stop / Crouch_Stop):
			if (a_clip.isStop) {
				if (activelyMoving) {
					return false;
				}
				if (a_isCurrentClip && a_q.actualSpeedXY < 0.12f && a_curFrame >= StrafeStopSettleFrame(a_clip)) {
					return false;
				}
				if (!a_isCurrentClip) {
					if (a_q.actualSpeedXY < 0.30f) {
						return false;
					}
					if (!a_q.isCrouching) {
						if (a_clip.gait == ClipGait::kSprint && a_q.actualSpeedXY < 4.60f) return false;
						if (a_clip.gait != ClipGait::kSprint && a_q.actualSpeedXY >= 4.60f) return false;
						if (a_clip.gait == ClipGait::kRunStop && a_q.actualSpeedXY < 2.25f) return false;
						if (a_clip.gait == ClipGait::kWalk && a_q.actualSpeedXY >= 2.25f) return false;
					}
				}
				return true;
			}

			// Remaining clip types (Loops, Starts, Pivots) require active movement input.
			if (!activelyMoving) {
				return false;
			}

			// 5. Strict Gait Bucket Separation (Walk/ADS vs Run/Hipfire vs Sprint vs Crouch):
			if (!a_q.isCrouching) {
				const bool clipIsWalk = (a_clip.gait == ClipGait::kWalk);
				const bool clipIsSprint = (a_clip.gait == ClipGait::kSprint);
				const bool clipIsRun = (a_clip.gait == ClipGait::kRunLoop ||
				                        a_clip.gait == ClipGait::kRunStart ||
				                        a_clip.gait == ClipGait::kRunTurn);
				if (wantsSprint && !clipIsSprint) return false;
				if (wantsWalk && !clipIsWalk) return false;
				if (wantsRun && !clipIsRun) return false;
			}

			// 6. 8-Way 180-deg Pivots (F_B, B_F, LL_RL, RL_LL, FL_BR, BR_FL, FR_BL, BL_FR)
			//    & 90-deg Strafe Box Cuts (F_LL, F_RL, LL_F, RL_F, B_LL, B_RL, LL_B, RL_B):
			if (a_clip.isPivot) {
				if (a_isCurrentClip) {
					return a_curFrame < StrafePivotExitFrame(a_clip);
				}
				const float minPivotSpd = (a_q.isCrouching || wantsWalk) ? 1.05f : 1.45f;
				return a_q.strafeReversal && (a_q.actualSpeedXY >= minPivotSpd);
			}
			if (a_clip.isBoxCut) {
				if (a_isCurrentClip) {
					return a_curFrame < StrafePivotExitFrame(a_clip);
				}
				const float minCutSpd = (a_q.isCrouching || wantsWalk) ? 1.00f : 1.45f;
				return a_q.strafeCut90 && (a_q.actualSpeedXY >= minCutSpd);
			}

			// 7. 8-Way Starts: own low-speed launch from standstill up to loop handoff.
			//    Only yield to BoxCut/Pivot when the desired gait actually has those clips in the DB
			//    (e.g. Combat Sprint has no Sprint_Box_* / Sprint_Pivot_* clips, so sideways-to-sprint
			//    transitions at 1.45..1.99 m/s stay smoothly eligible for Sprint Starts instead of 0 clips).
			if (a_clip.isStart) {
				if (!a_isCurrentClip) {
					const bool slowGait = a_q.isCrouching || wantsWalk;
					const float maxStartSpd = slowGait ? 1.10f : (wantsSprint ? 2.50f : 2.00f);
					const bool yieldToPivot = a_q.strafeReversal && a_ctx.hasPivotForGait;
					const bool yieldToBoxCut = a_q.strafeCut90 && a_ctx.hasBoxCutForGait;
					if (yieldToPivot || yieldToBoxCut || a_q.actualSpeedXY >= maxStartSpd) {
						return false;
					}
				} else {
					const std::uint32_t startExit = (a_q.isCrouching || wantsWalk) ? 18u : 22u;
					const float cruiseSpd = (a_q.isCrouching || wantsWalk) ? 1.15f : (wantsSprint ? 4.20f : 2.35f);
					if (a_curFrame >= startExit && a_q.actualSpeedXY >= cruiseSpd) {
						return false;
					}
				}
				return true;
			}

			// 8. 8-Way Loops (F, FL, FR, LL, LR, RL, RR, B, BL, BR):
			if (a_clip.isLoop) {
				const bool slowGait = a_q.isCrouching || wantsWalk;
				const float minLoopSpd = a_isCurrentClip
					? (slowGait ? 0.35f : (wantsSprint ? 1.35f : 0.85f))
					: (slowGait ? 0.70f : (wantsSprint ? 2.00f : 1.50f));
				if (a_q.actualSpeedXY < minLoopSpd) {
					return false;
				}
				return true;
			}

			return true;
		}

		[[nodiscard]] static bool IsClipAllowedForStrafe(
			const ClipEntry&      a_clip,
			const QueryFeatures&  a_q,
			bool                  a_isCurrentClip = false,
			std::uint32_t         a_curFrame = 0,
			const MotionDatabase* a_db = nullptr) noexcept
		{
			return IsClipAllowedForStrafeCtx(a_clip, a_q, StrafeEvalContext::Build(a_q, a_db), a_isCurrentClip, a_curFrame);
		}

		[[nodiscard]] static MatchResult SearchStrafe(
			const MotionDatabase& a_db,
			const QueryFeatures&  a_query,
			std::int32_t          a_currentClip,
			std::int32_t          a_currentFrame,
			bool                  a_forceImmediateSwitch = false,
			const MatchWeights&   a_w = {}) noexcept
		{
			MatchResult best{};
			if (a_db.Empty()) {
				return best;
			}

			const StrafeEvalContext sCtx = StrafeEvalContext::Build(a_query, &a_db);
			const bool activelyMoving = sCtx.activelyMoving;
			const bool stationaryTurn = sCtx.stationaryTurn;
			const float qDispX = a_query.trajPosXY[3][0] - a_query.trajPosXY[2][0];
			const float qDispY = a_query.trajPosXY[3][1] - a_query.trajPosXY[2][1];

			auto sq3 = [](const float a[3], const float b[3]) noexcept {
				const float dx = a[0] - b[0];
				const float dy = a[1] - b[1];
				const float dz = a[2] - b[2];
				return dx * dx + dy * dy + dz * dz;
			};

			auto scoreStrafeCurrent = [&](const MmdbFrame& a_cand, const ClipEntry& a_clip) noexcept {
				const bool idlePoseOnly = (a_clip.gait == ClipGait::kIdle) && !activelyMoving &&
				                          !stationaryTurn && (a_query.actualSpeedXY < 0.25f);
				const float tpScale = idlePoseOnly ? 0.0f : 1.15f;
				const float tdScale = stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);

				float cost = 0.0f;
				if (tpScale > 0.0f) {
					float tp = 0.0f;
					for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
						const float px = a_cand.trajPosXY[i][0] - a_query.trajPosXY[i][0];
						const float py = a_cand.trajPosXY[i][1] - a_query.trajPosXY[i][1];
						tp += a_w.trajPos[i] * (px * px + py * py);
					}
					const float ddx = (a_cand.trajPosXY[3][0] - a_cand.trajPosXY[2][0]) - qDispX;
					const float ddy = (a_cand.trajPosXY[3][1] - a_cand.trajPosXY[2][1]) - qDispY;
					tp += a_w.futureDisp * (ddx * ddx + ddy * ddy);
					cost += tp * tpScale;
				}
				if (tdScale > 0.0f) {
					float td = 0.0f;
					for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
						const float dx = a_cand.trajDirXY[i][0] - a_query.trajDirXY[i][0];
						const float dy = a_cand.trajDirXY[i][1] - a_query.trajDirXY[i][1];
						td += a_w.trajDir[i] * (dx * dx + dy * dy);
					}
					cost += td * tdScale;
				}
				const float spdErr = a_cand.rootSpeedXY - a_query.smoothedSpeedXY;
				cost += a_w.rootSpeed * (spdErr * spdErr);
				cost += a_w.footPos * (sq3(a_cand.lFootLocal, a_query.lFootLocal) + sq3(a_cand.rFootLocal, a_query.rFootLocal));
				cost += a_w.footVel * (sq3(a_cand.lFootVel, a_query.lFootVel) + sq3(a_cand.rFootVel, a_query.rFootVel));
				cost += a_w.hipsVel * sq3(a_cand.hipsVel, a_query.hipsVel);

				if (!activelyMoving) {
					if (!stationaryTurn && a_query.actualSpeedXY < 0.30f && !a_clip.isLoop && !a_clip.isMicroStep) {
						cost += a_w.stationaryNonLoopPenalty;
					} else if (a_query.actualSpeedXY >= 0.45f && a_clip.isLoop) {
						cost += a_w.stoppingLoopPenalty;
					}
				} else if (!a_clip.isLoop && !a_clip.isPivot && !a_clip.isBoxCut && !a_clip.isStart && !a_clip.isTransition) {
					cost += 0.35f;
				}
				return cost;
			};

			float bestCost = std::numeric_limits<float>::infinity();
			std::uint32_t currentGlobal = UINT32_MAX;

			const std::size_t numClips = a_db.clips.size();
			const ClipEntry* curClipPtr =
				(a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < numClips)
					? &a_db.clips[static_cast<std::size_t>(a_currentClip)]
					: nullptr;

			if (curClipPtr) {
				const auto clampedF = static_cast<std::uint32_t>(
					std::clamp<std::int32_t>(a_currentFrame, 0, static_cast<std::int32_t>(curClipPtr->frameCount) - 1));
				const bool nearEnd = !curClipPtr->isLoop &&
				                     (clampedF + a_w.nonLoopEndMarginFrames >= curClipPtr->frameCount);
				const bool stillAllowed = IsClipAllowedForStrafeCtx(*curClipPtr, a_query, sCtx, /*a_isCurrentClip=*/true, clampedF);
				if (!nearEnd && stillAllowed) {
					currentGlobal = curClipPtr->startFrameIndex + clampedF;
					float curCost = scoreStrafeCurrent(a_db.frames[currentGlobal], *curClipPtr);
					if (!a_forceImmediateSwitch) {
						float bonus = a_w.continuationBonus;
						float margin = a_w.continuationMargin;
						if ((curClipPtr->isPivot || curClipPtr->isBoxCut) && activelyMoving && clampedF < StrafePivotExitFrame(*curClipPtr)) {
							bonus = 0.55f;
							margin = 2.50f;
						} else if (!activelyMoving &&
						           ((curClipPtr->isStop && (a_query.actualSpeedXY > 0.12f || clampedF < StrafeStopSettleFrame(*curClipPtr))) ||
						            (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, a_query, clampedF, /*a_strafeMode=*/true)))) {
							bonus = 0.50f;
							margin = 3.00f;
						} else if (curClipPtr->isStandTurn && !activelyMoving) {
							bonus = 0.60f;
							margin = 1.50f;
						}
						curCost = std::max(0.0f, curCost * bonus - margin);
					}
					bestCost = curCost;
					best.clipIndex = static_cast<std::uint16_t>(a_currentClip);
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
			const std::uint32_t curStrafeFrameU = static_cast<std::uint32_t>(std::max(0, a_currentFrame));
			const bool currentIsActiveStop =
				curClipPtr && !activelyMoving &&
				((curClipPtr->isStop && (a_query.actualSpeedXY > 0.12f || curStrafeFrameU < StrafeStopSettleFrame(*curClipPtr))) ||
				 (curClipPtr->isMicroStep && IsMicroStepStillCommitted(*curClipPtr, a_query, curStrafeFrameU, /*a_strafeMode=*/true)));
			const std::uint32_t curStandTurnSettle = (curClipPtr && curClipPtr->isStandTurn)
				? (curClipPtr->standTurnSettleFrame > 0u ? static_cast<std::uint32_t>(curClipPtr->standTurnSettleFrame) : 24u)
				: 0u;
			const bool currentIsActiveStandTurn =
				curClipPtr && curClipPtr->isStandTurn && !activelyMoving &&
				curStrafeFrameU < curStandTurnSettle;
			const bool standTurnReversed =
				currentIsActiveStandTurn &&
				(std::abs(a_query.camErrCw) >= 0.66f) &&
				(curClipPtr->turnDir != 0) &&
				(((a_query.camErrCw > 0.0f) ? 1 : -1) != curClipPtr->turnDir);
			if (currentIsActiveStandTurn && !a_forceImmediateSwitch && !standTurnReversed && currentGlobal != UINT32_MAX) {
				return best;
			}
			const bool currentIsActivePivot =
				curClipPtr && (curClipPtr->isPivot || curClipPtr->isBoxCut) && activelyMoving &&
				curStrafeFrameU < StrafePivotExitFrame(*curClipPtr);
			bool activePivotOpposesInput = false;
			if (currentIsActivePivot && currentGlobal != UINT32_MAX) {
				const auto& cf = a_db.frames[currentGlobal];
				const float cExX = cf.trajPosXY[4][0] - cf.trajPosXY[3][0];
				const float cExY = cf.trajPosXY[4][1] - cf.trajPosXY[3][1];
				const float cExLen = std::sqrt(cExX * cExX + cExY * cExY);
				if (cExLen > 0.10f) {
					const float dot = (cExX * a_query.moveLocalX + cExY * a_query.moveLocalY) / cExLen;
					activePivotOpposesInput = (dot < -0.25f);
				}
				if (!a_forceImmediateSwitch && !activePivotOpposesInput) {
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
				a_query.trajPosXY[4][0] * a_query.trajPosXY[4][0] +
				a_query.trajPosXY[4][1] * a_query.trajPosXY[4][1]);
			// Only enter a 0.6m Avoidance micro-step when the capsule still has >= 0.20 m of
			// remaining stopping coast; short/already-stopped taps fall back cleanly to 8-way
			// Walk_Stop or Stand_Idle_Loop instead of stepping 0.6m in place.
			const bool useMicroStepTap = a_db.hasMicroStepClips && !activelyMoving && !a_query.isCrouching &&
			                             curFromStandOrStart &&
			                             a_query.actualSpeedXY >= 0.28f && a_query.actualSpeedXY <= 2.35f &&
			                             strafeFutureStopDist >= 0.20f;
			float tapVx = 0.0f;
			float tapVy = 0.0f;
			float tapVLen = 0.0f;
			float invTapVLen = 0.0f;
			if (useMicroStepTap) {
				tapVx = a_query.trajPosXY[1][0] - a_query.trajPosXY[0][0];
				tapVy = a_query.trajPosXY[1][1] - a_query.trajPosXY[0][1];
				tapVLen = std::sqrt(tapVx * tapVx + tapVy * tapVy);
				if (tapVLen > 0.02f) {
					invTapVLen = 1.0f / tapVLen;
				}
			}

			const bool useSimdIndex = a_db.hasSearchIndex && !a_db.soaTrajBlocks.empty();
			const std::vector<std::uint16_t>* clipBucket = nullptr;
			if (useSimdIndex) {
				if (a_query.isCrouching) {
					clipBucket = activelyMoving ? &a_db.strafeCrouchMovingClips : &a_db.strafeCrouchIdleStopClips;
				} else if (!activelyMoving) {
					clipBucket = &a_db.strafeStandIdleStopClips;
				} else {
					clipBucket = &a_db.strafeStandMovingByGait[sCtx.desiredGait];
				}
			}
			const QuerySimd4 qSimd = useSimdIndex
				? QuerySimd4::Build(a_query, qDispX, qDispY)
				: QuerySimd4{};
			const std::size_t iterCount = clipBucket ? clipBucket->size() : numClips;

			for (std::size_t idx = 0; idx < iterCount; ++idx) {
				const std::size_t c = clipBucket ? static_cast<std::size_t>((*clipBucket)[idx]) : idx;
				const auto& clip = a_db.clips[c];
				if (!IsClipAllowedForStrafeCtx(clip, a_query, sCtx, /*a_isCurrentClip=*/false, 0u)) {
					continue;
				}
				const bool isCurrent = (static_cast<std::int32_t>(c) == a_currentClip);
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
				if (currentIsIdle && clip.isStop && a_query.actualSpeedXY < 0.70f) {
					continue;
				}
				if (currentIsActiveStop && !a_forceImmediateSwitch &&
				    !isCurrent &&
				    (clip.isStop || clip.isMicroStep || clip.gait == ClipGait::kIdle)) {
					continue;
				}
				if (!a_forceImmediateSwitch && isCurrent && currentGlobal != UINT32_MAX) {
					continue;
				}

				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = 0u;
				StrafeEntryFrameWindow(clip, isCurrent, a_w, startInclusive, endExclusive);
				if (!isCurrent) {
					if (clip.isStop && !clip.isMicroStep && !activelyMoving && a_query.predictedStopDistM >= 0.0f) {
						StopDistanceMatcher::AdjustStopEntryWindowForDistance(
							a_db, clip, a_query.predictedStopDistM, StrafeStopSettleFrame(clip), startInclusive, endExclusive);
					}
					AdvanceShortStopEntryWindow(a_db, clip, a_query, strafeFutureStopDist, /*a_strafeMode=*/true, startInclusive, endExclusive);
				}

				const bool isEntry = !isCurrent;
				float clipBias = 0.0f;
				if (clip.isPivot && a_query.strafeReversal && isEntry) {
					clipBias = -1.60f;
				} else if (clip.isBoxCut && a_query.strafeCut90 && isEntry) {
					clipBias = -1.25f;
				} else if (clip.isTransition && isEntry) {
					clipBias = -0.85f;
				}
				clipBias += microStepDirPenalty;

				// Hoist all clip-constant scoring scales and base penalties once outside the frame loop.
				const bool idlePoseOnly = (clip.gait == ClipGait::kIdle) && !activelyMoving &&
				                          !stationaryTurn && (a_query.actualSpeedXY < 0.25f);
				const bool isCutOrPivotEntry = (clip.isPivot || clip.isBoxCut) && isEntry;
				const bool isStopLikeEntry = (clip.isStop || clip.isMicroStep) && isEntry;
				const float tpScale = idlePoseOnly ? 0.0f : (isCutOrPivotEntry ? 0.90f : (isStopLikeEntry ? 0.65f : 1.15f));
				const float tdScale = stationaryTurn ? 4.5f : (idlePoseOnly ? 0.0f : 0.60f);
				const float fpScale = (isCutOrPivotEntry || isStopLikeEntry) ? 2.2f : 1.0f;

				float clipBasePenalty = 0.0f;
				if (!activelyMoving) {
					if (!stationaryTurn && a_query.actualSpeedXY < 0.30f && !clip.isLoop && !clip.isMicroStep) {
						clipBasePenalty = a_w.stationaryNonLoopPenalty;
					} else if (a_query.actualSpeedXY >= 0.45f && clip.isLoop) {
						clipBasePenalty = a_w.stoppingLoopPenalty;
					}
				} else if (!clip.isLoop && !clip.isPivot && !clip.isBoxCut && !clip.isStart && !clip.isTransition) {
					clipBasePenalty = 0.35f;
				}

				const bool useStopDistCost =
					clip.isStop && !clip.isMicroStep && isEntry &&
					a_query.predictedStopDistM >= 0.0f && clip.stopZeroSpeedFrame > 0u &&
					a_db.frameRemainingStopDistM.size() >= clip.startFrameIndex + clip.frameCount;

				if (useSimdIndex) {
					ClipScoreParams sp{};
					sp.basePlusBias = clipBasePenalty + clipBias;
					for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
						sp.wTp[i] = a_w.trajPos[i] * tpScale;
						sp.wTd[i] = a_w.trajDir[i] * tdScale;
					}
					sp.wFd = a_w.futureDisp * tpScale;
					sp.wRs = a_w.rootSpeed;
					sp.wStopDist = a_w.strafeStopDist;
					sp.wFp = a_w.footPos * fpScale;
					sp.wFv = a_w.footVel;
					sp.wHv = a_w.hipsVel;
					sp.useTrajPos = (tpScale > 0.0f);
					sp.useTrajDir = (tdScale > 0.0f);
					sp.useStopDist = useStopDistCost;

					ScoreClipWindowSimd4(
						a_db, c, clip, qSimd, sp,
						startInclusive, endExclusive,
						isCurrent, /*a_selfStartRewind=*/false,
						a_currentFrame, a_w.sameClipMinJumpFrames,
						currentGlobal, bestCost, best);
					if (bestCost <= 0.0f) {
						return best;
					}
					continue;
				}

				// Scalar fallback for synthetic in-memory databases without BuildSearchIndex().
				const float wTp0 = a_w.trajPos[0] * tpScale;
				const float wTp1 = a_w.trajPos[1] * tpScale;
				const float wTp2 = a_w.trajPos[2] * tpScale;
				const float wTp3 = a_w.trajPos[3] * tpScale;
				const float wTp4 = a_w.trajPos[4] * tpScale;
				const float wTd0 = a_w.trajDir[0] * tdScale;
				const float wTd1 = a_w.trajDir[1] * tdScale;
				const float wTd2 = a_w.trajDir[2] * tdScale;
				const float wTd3 = a_w.trajDir[3] * tdScale;
				const float wTd4 = a_w.trajDir[4] * tdScale;
				const float wFd = a_w.futureDisp * tpScale;
				const float wFp = a_w.footPos * fpScale;
				const float basePlusBias = clipBasePenalty + clipBias;

				const MmdbFrame* const clipFrames = a_db.frames.data() + clip.startFrameIndex;
				const float* const clipRemStopDist = useStopDistCost
					? (a_db.frameRemainingStopDistM.data() + clip.startFrameIndex)
					: nullptr;

				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					if (isCurrent && std::abs(static_cast<std::int32_t>(f) - a_currentFrame) <= a_w.sameClipMinJumpFrames) {
						continue;
					}
					const MmdbFrame& cand = clipFrames[f];
					float partial = basePlusBias;
					if (tpScale > 0.0f) {
						const float px0 = cand.trajPosXY[0][0] - a_query.trajPosXY[0][0];
						const float py0 = cand.trajPosXY[0][1] - a_query.trajPosXY[0][1];
						const float px1 = cand.trajPosXY[1][0] - a_query.trajPosXY[1][0];
						const float py1 = cand.trajPosXY[1][1] - a_query.trajPosXY[1][1];
						const float px2 = cand.trajPosXY[2][0] - a_query.trajPosXY[2][0];
						const float py2 = cand.trajPosXY[2][1] - a_query.trajPosXY[2][1];
						const float px3 = cand.trajPosXY[3][0] - a_query.trajPosXY[3][0];
						const float py3 = cand.trajPosXY[3][1] - a_query.trajPosXY[3][1];
						const float px4 = cand.trajPosXY[4][0] - a_query.trajPosXY[4][0];
						const float py4 = cand.trajPosXY[4][1] - a_query.trajPosXY[4][1];
						const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - qDispX;
						const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - qDispY;
						partial += wTp0 * (px0 * px0 + py0 * py0)
						         + wTp1 * (px1 * px1 + py1 * py1)
						         + wTp2 * (px2 * px2 + py2 * py2)
						         + wTp3 * (px3 * px3 + py3 * py3)
						         + wTp4 * (px4 * px4 + py4 * py4)
						         + wFd * (ddx * ddx + ddy * ddy);
					}
					const float spdErr = cand.rootSpeedXY - a_query.smoothedSpeedXY;
					partial += a_w.rootSpeed * (spdErr * spdErr);
					if (clipRemStopDist) {
						const float distErr = clipRemStopDist[f] - a_query.predictedStopDistM;
						partial += a_w.strafeStopDist * (distErr * distErr);
					}
					if (partial >= bestCost) {
						continue;
					}
					if (tdScale > 0.0f) {
						const float dx0 = cand.trajDirXY[0][0] - a_query.trajDirXY[0][0];
						const float dy0 = cand.trajDirXY[0][1] - a_query.trajDirXY[0][1];
						const float dx1 = cand.trajDirXY[1][0] - a_query.trajDirXY[1][0];
						const float dy1 = cand.trajDirXY[1][1] - a_query.trajDirXY[1][1];
						const float dx2 = cand.trajDirXY[2][0] - a_query.trajDirXY[2][0];
						const float dy2 = cand.trajDirXY[2][1] - a_query.trajDirXY[2][1];
						const float dx3 = cand.trajDirXY[3][0] - a_query.trajDirXY[3][0];
						const float dy3 = cand.trajDirXY[3][1] - a_query.trajDirXY[3][1];
						const float dx4 = cand.trajDirXY[4][0] - a_query.trajDirXY[4][0];
						const float dy4 = cand.trajDirXY[4][1] - a_query.trajDirXY[4][1];
						partial += wTd0 * (dx0 * dx0 + dy0 * dy0)
						         + wTd1 * (dx1 * dx1 + dy1 * dy1)
						         + wTd2 * (dx2 * dx2 + dy2 * dy2)
						         + wTd3 * (dx3 * dx3 + dy3 * dy3)
						         + wTd4 * (dx4 * dx4 + dy4 * dy4);
						if (partial >= bestCost) {
							continue;
						}
					}
					partial += wFp * (sq3(cand.lFootLocal, a_query.lFootLocal) + sq3(cand.rFootLocal, a_query.rFootLocal));
					if (partial >= bestCost) {
						continue;
					}
					partial += a_w.footVel * (sq3(cand.lFootVel, a_query.lFootVel) + sq3(cand.rFootVel, a_query.rFootVel));
					partial += a_w.hipsVel * sq3(cand.hipsVel, a_query.hipsVel);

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
					const auto& clip = a_db.clips[c];
					if (clip.requiresGroundSelector || clip.isIdleBreak || clip.isStanceTransition || clip.isJump || clip.isArcLoop ||
					    clip.isTurn || clip.isStop || clip.isMicroStep || clip.isStandTurn ||
					    clip.gait == ClipGait::kIdle || clip.isCrouch != a_query.isCrouching) {
						continue;
					}
					if (!clip.isLoop && !clip.isStart) {
						continue;
					}
					if (!a_query.isCrouching) {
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
					StrafeEntryFrameWindow(clip, /*a_isCurrentClip=*/false, a_w, startInclusive, endExclusive);
					for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
						const std::uint32_t gf = clip.startFrameIndex + f;
						const float cost = scoreStrafeCurrent(a_db.frames[gf], clip);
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
			float a_actualSpeedMps,
			float a_clipRootSpeedMps,
			float a_minRate = 0.72f,
			float a_maxRate = 1.18f) noexcept
		{
			if (a_clipRootSpeedMps < 0.35f) {
				return 1.0f;
			}
			return std::clamp(a_actualSpeedMps / a_clipRootSpeedMps, a_minRate, a_maxRate);
		}

		[[nodiscard]] static GroundedLimits GetGroundedLimits(
			const ClipEntry& a_clip, const QueryFeatures& a_query, bool a_combatMode) noexcept
		{
			GroundedLimits limits{};
			if (a_combatMode) return limits;

			const bool run = a_clip.gait == ClipGait::kRunLoop || a_clip.gait == ClipGait::kRunStart;
			const bool sprint = a_clip.gait == ClipGait::kSprint;
			if ((run || sprint) && (a_clip.isLoop || a_clip.isStart)) limits.maxRate = 1.31f;

			const bool straight = a_clip.isLoop && !a_clip.isArcLoop &&
				a_query.turnAngleRad < 0.20f && a_query.intentVolatility < 0.10f;
			limits.followToeRoll = straight && (run || sprint);
			if (!straight || !a_query.isMoving || a_query.inReversal || a_query.isCircling ||
			    a_query.strafeMode || a_query.isCrouching || a_clip.isCrouch ||
			    a_query.sustainedCurveDir != 0 || a_query.slopeState != 0 || a_clip.slopeDir != 0 ||
			    a_clip.isTurn || a_clip.isPivot || a_clip.isJump || a_clip.isTransition) {
				return limits;
			}

			// Calibrated against the game-queue foot traces (85 / 186 / 241 steps/min).
			// Cap cadence only above the authored pace. The solver covers the
			// remaining distance at ground contact, preserving the swing arc.
			if (a_clip.gait == ClipGait::kWalk) {
				limits.minRate = 0.729f;
			} else if (a_clip.gait == ClipGait::kRunLoop || sprint) {
				limits.maxRate = sprint ? 1.16f : 1.135f;
				limits.maxStrideScale = 1.16f;
			}
			return limits;
		}

		// Use forward speed on starts so braking in the opposite direction
		// cannot accelerate the new clip. Reduce the minimum playback rate
		// when blocked, especially on outgoing slots that still show a fast stride.
		[[nodiscard]] static float ComputeGroundedPlayRate(
			float a_actualSpeedMps,
			float a_clipRootSpeedMps,
			float a_speedScale,
			bool  a_combatMode,
			bool  a_isStart,
			bool  a_isLoop,
			bool  a_hasMoveIntent,
			float a_velDotDesired,
			bool  a_isFadingOut = false,
			bool  a_isStop = false,
			bool  a_crispStops = false,
			bool  a_isRefacePivot = false,
			GroundedLimits a_limits = {}) noexcept
		{
			if (a_isStop && !a_isFadingOut) {
				// On a Stop clip rootSpeedXY decreases monotonically toward 0:
				//   - Never drop into 0.72x slow-motion when the capsule has already braked faster than the clip.
				//   - If the capsule is ahead in braking (actualSpeed < clipRootSpeed), accelerate playRate up to
				//     1.32x (Responsive) / 1.12x (Smooth) so the braking plant catches up to the stopped capsule
				//     instead of walking/lunging in place at 0 m/s.
				const float scaleLo = std::clamp(a_speedScale, 0.75f, 1.25f);
				const float maxStopRate = std::clamp((a_crispStops ? 1.32f : 1.18f) * std::max(1.0f, a_speedScale), 1.18f, 1.50f);
				if (a_clipRootSpeedMps < 0.35f) {
					return a_crispStops ? std::clamp(1.08f * scaleLo, 0.85f, 1.20f) : 1.0f;
				}
				if (a_actualSpeedMps < a_clipRootSpeedMps) {
					const float lagT = 1.0f - Math::Smoothstep(0.15f, 0.85f, a_actualSpeedMps / a_clipRootSpeedMps);
					const float catchUp = a_crispStops ? (1.06f + 0.26f * lagT) : (1.00f + 0.10f * lagT);
					return std::clamp(catchUp * std::min(1.0f, a_speedScale), 0.85f, maxStopRate);
				}
				return std::clamp(a_actualSpeedMps / a_clipRootSpeedMps, 1.00f, maxStopRate);
			}
			const float baseMinRate = a_combatMode ? 0.65f : a_limits.minRate;
			const float baseMaxRate = (a_isStart && a_isRefacePivot) ? 1.18f : a_limits.maxRate;
			const float maxPlayRate = std::min(baseMaxRate * std::max(1.0f, a_speedScale), 1.48f);
			const float matchSpeed = (!a_combatMode && a_isStart && a_hasMoveIntent)
				? (a_actualSpeedMps * std::clamp((a_velDotDesired + 0.15f) / 0.65f, 0.0f, 1.0f))
				: a_actualSpeedMps;
			float minPlayRate = std::clamp(baseMinRate * std::min(1.0f, a_speedScale), 0.45f, baseMinRate);
			if (!a_combatMode && a_isFadingOut && a_clipRootSpeedMps > 0.80f) {
				const float mismatchT = 1.0f - Math::Smoothstep(0.20f, 0.65f, matchSpeed / a_clipRootSpeedMps);
				minPlayRate = std::min(minPlayRate, std::max(0.20f, baseMinRate - mismatchT * (baseMinRate - 0.20f)));
			} else if (!a_combatMode && a_isStart && a_isRefacePivot && a_hasMoveIntent && a_velDotDesired >= 0.35f) {
				// Active standstill 90/180-deg Reface_Start turnaround: capsule horizontal speed is
				// naturally low (0.2..0.6 m/s) while pivoting before accelerating out; keep a crisp
				// ~0.85x floor so turn-around starts never stall into 0.57x slow-motion.
				minPlayRate = std::max(minPlayRate, std::clamp(0.85f * std::min(1.0f, a_speedScale), 0.70f, 0.85f));
			} else if (!a_combatMode && (a_isStart || a_isLoop) && a_clipRootSpeedMps > 0.90f) {
				const float mismatchT = 1.0f - Math::Smoothstep(0.30f, 0.65f, matchSpeed / a_clipRootSpeedMps);
				minPlayRate = std::min(minPlayRate, std::max(0.45f, baseMinRate - mismatchT * 0.24f));
			}
			return ComputePlayRate(matchSpeed, a_clipRootSpeedMps, minPlayRate, maxPlayRate);
		}
	};
}
