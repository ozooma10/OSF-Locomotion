#pragma once

// Engine-free flat motion-matching search over MotionDatabase (~0.03 ms for 3k frames).

#include "Matching/MotionDatabase.h"
#include "Matching/TrajectoryPredictor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace OSF::Locomotion::Matching
{
	struct MatchWeights
	{
		float trajPos[kMmdbTrajSamples]{ 2.5f, 3.5f, 5.0f, 4.0f };
		float trajDir[kMmdbTrajSamples]{ 0.5f, 1.2f, 1.8f, 1.5f };
		float futureDisp = 8.0f;       // matches (trajPos[3] - trajPos[2]) -> separates Stop vs Walk vs Pivot cleanly
		float rootSpeed = 0.50f;       // matches current clip rootSpeedXY to actual capsule speed
		float footPos = 1.8f;          // meters^2 (std ~0.3m) -> picks Lfoot vs Rfoot cleanly
		float footVel = 0.06f;         // (m/s)^2 (std ~3.5m/s) -> variance-normalized so swing speed never overrides trajectory
		float hipsVel = 0.20f;         // (m/s)^2 (std ~0.8m/s)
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
			bool                 a_candIsLoop = false) noexcept
		{
			auto sq3 = [](const float a[3], const float b[3]) noexcept {
				const float dx = a[0] - b[0];
				const float dy = a[1] - b[1];
				const float dz = a[2] - b[2];
				return dx * dx + dy * dy + dz * dz;
			};

			float cost = 0.0f;
			for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
				const float px = a_cand.trajPosXY[i][0] - a_q.trajPosXY[i][0];
				const float py = a_cand.trajPosXY[i][1] - a_q.trajPosXY[i][1];
				cost += a_w.trajPos[i] * (px * px + py * py);

				const float dx = a_cand.trajDirXY[i][0] - a_q.trajDirXY[i][0];
				const float dy = a_cand.trajDirXY[i][1] - a_q.trajDirXY[i][1];
				cost += a_w.trajDir[i] * (dx * dx + dy * dy);
			}

			// Future displacement between +0.4s and +0.6s cleanly distinguishes stopping vs steady walk/run loops.
			const float cDispX = a_cand.trajPosXY[3][0] - a_cand.trajPosXY[2][0];
			const float cDispY = a_cand.trajPosXY[3][1] - a_cand.trajPosXY[2][1];
			const float qDispX = a_q.trajPosXY[3][0] - a_q.trajPosXY[2][0];
			const float qDispY = a_q.trajPosXY[3][1] - a_q.trajPosXY[2][1];
			const float ddx = cDispX - qDispX;
			const float ddy = cDispY - qDispY;
			cost += a_w.futureDisp * (ddx * ddx + ddy * ddy);

			const float spdErr = a_cand.rootSpeedXY - a_q.smoothedSpeedXY;
			cost += a_w.rootSpeed * (spdErr * spdErr);

			cost += a_w.footPos * (sq3(a_cand.lFootLocal, a_q.lFootLocal) + sq3(a_cand.rFootLocal, a_q.rFootLocal));
			cost += a_w.footVel * (sq3(a_cand.lFootVel, a_q.lFootVel) + sq3(a_cand.rFootVel, a_q.rFootVel));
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

		[[nodiscard]] static bool IsClipAllowedForQuery(
			const ClipEntry&     a_clip,
			const QueryFeatures& a_q,
			bool                 a_isCurrentClip = false,
			std::uint32_t        a_curFrame = 0) noexcept
		{
			// UE5 GASP Chooser-style phase & gait gating:

			// 1. Sprint_Loop / Sprint_Start only when sprinting; Sprint_Stop_F is selected when
			//    decelerating from sprint speed (>= 4.45 m/s physical, even after Shift is released!),
			//    while normal jog stops (< 4.45 m/s) use Run_Stop_F cleanly.
			if (a_clip.gait == ClipGait::kSprint) {
				if (a_clip.isStop) {
					const bool stoppingFromSprint = (a_q.desiredSpeedXY < 0.15f) &&
					                                (a_isCurrentClip || a_q.actualSpeedXY >= 4.45f);
					if (!stoppingFromSprint) {
						return false;
					}
				} else if (!a_q.sprintHeld) {
					return false;
				}
			}

			const bool activelyMoving = a_q.desiredSpeedXY > 0.5f;
			const bool wantsJogOrFaster = a_q.desiredSpeedXY > 2.4f && !a_q.walkMode;
			const bool cruisingForward = wantsJogOrFaster && !a_q.inReversal &&
			                             a_q.smoothedSpeedXY >= 2.3f && a_q.turnAngleRad < 1.15f;

			// 2. Never enter StandTurn-in-place in Orient-to-Movement 360 mode (character stays planted
			//    in Idle during mouse orbit, and launches into Reface_Start when moving), and never drop
			//    into Idle while holding movement input.
			if (a_clip.gait == ClipGait::kStandTurn) {
				return false;
			}
			if (activelyMoving && a_clip.gait == ClipGait::kIdle) {
				return false;
			}

			// 3. When demanding full jog/sprint speed, never sidetrack through Walk clips.
			if (wantsJogOrFaster && a_clip.gait == ClipGait::kWalk) {
				return false;
			}

			// 4. Never enter ANY Stop clip (Walk/Run/Sprint_Stop) while actively holding movement input,
			//    and when stopping from sprint speed (>= 4.45 m/s), prefer Sprint_Stop_F over slower Run/Walk_Stop.
			if (a_clip.isStop) {
				if (activelyMoving) {
					return false;
				}
				if (!a_isCurrentClip && a_clip.gait != ClipGait::kSprint && a_q.actualSpeedXY >= 4.45f) {
					return false;
				}
			}

			// 5. Run_Turn clips (hard brake-and-plant cuts/reversals):
			//    - NEVER trigger during smooth mouse-steered curved running or brief A/D taps while running
			//      forward! Curved running and W+A/W+D weaves stay fluidly in Run_Loop_F + banking lean.
			//    - Run_Turn_090 requires a deliberate >= 85 deg cut held >= 75 ms (sustainedCut90).
			//    - Run_Turn_180 requires a genuine >= 117 deg reversal (inReversal or turnAngle >= 2.05 rad).
			//    - Once entered, keep Run_Turn_180 unbroken through its 0 m/s plant apex (f=54); exit
			//      Run_Turn_090 promptly once straightened out (or after its turn completes at f=44).
			if (a_clip.gait == ClipGait::kRunTurn) {
				const bool sharpCut90 = (!a_q.inReversal && a_q.sustainedCut90);
				const bool sharpRev180 = (a_q.inReversal || a_q.turnAngleRad >= 2.05f);
				if (!a_isCurrentClip) {
					if (a_q.smoothedSpeedXY < 1.40f && !a_q.inReversal) {
						return false;
					}
					if (a_clip.isTurn180) {
						if (!sharpRev180) return false;
					} else {
						if (!sharpCut90) return false;
					}
				}
				// Exit Run_Turn_090 promptly once straightened out (f=44); keep Run_Turn_180 unbroken
				// through its 0 m/s plant apex, handing smoothly to Sprint_Loop_F at f=44 when sprinting
				// out of the reversal (or Run_Loop_F by f=54 at jog speed).
				const bool sprintExitReady = a_clip.isTurn180 && a_q.sprintHeld &&
				                             a_q.actualSpeedXY >= 3.80f && a_q.turnAngleRad < 0.45f;
				const std::uint32_t exitFrame = (a_clip.isTurn180 && !sprintExitReady) ? 54u : 44u;
				if (cruisingForward && !sharpCut90 && !sharpRev180 && (!a_isCurrentClip || a_curFrame >= exitFrame)) {
					return false;
				}
			}

			// 6. Never enter standing Start/Reface_Start clips when already running at speed (>= 1.85 m/s
			//    mocap) or during an active 180-deg reversal (keeps Run_Loop_F smooth during fast mouse
			//    sweeps and Run_Turn_180 unbroken through the 0 m/s apex!), and hand off cleanly into
			//    Run_Loop_F once cruising.
			if (a_clip.isStart) {
				if (!a_isCurrentClip && (a_q.inReversal || a_q.smoothedSpeedXY >= 1.85f)) {
					return false;
				}
				if (a_clip.gait == ClipGait::kRunStart && cruisingForward && (!a_isCurrentClip || a_curFrame >= 24u)) {
					return false;
				}
			}

			return true;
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

			if (a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < a_db.clips.size()) {
				const auto& clip = a_db.clips[static_cast<std::size_t>(a_currentClip)];
				const auto  clampedF = static_cast<std::uint32_t>(
					std::clamp<std::int32_t>(a_currentFrame, 0, static_cast<std::int32_t>(clip.frameCount) - 1));
				const bool nearEnd = !clip.isLoop &&
				                     (clampedF + a_w.nonLoopEndMarginFrames >= clip.frameCount);
				const bool stillAllowed = IsClipAllowedForQuery(clip, a_query, /*a_isCurrentClip=*/true, clampedF);

				if (!nearEnd && stillAllowed) {
					currentGlobal = clip.startFrameIndex + clampedF;
					currentCost = ScoreFrame(a_db.frames[currentGlobal], a_query, a_w, clip.isLoop);
					if (!a_forceImmediateSwitch) {
						float bonus = a_w.continuationBonus;
						float margin = a_w.continuationMargin;
						// Strong pivot commitment strictly for 180-deg reversals across their 0 m/s plant
						// apex & exit strides (f=22..54, or f=22..44 when accelerating out into sprint);
						// 90-deg cuts keep normal hysteresis so straightening back to W flows straight back!
						const std::uint32_t lockEnd = (a_query.sprintHeld && a_query.actualSpeedXY >= 3.80f && a_query.turnAngleRad < 0.45f)
							? 44u : 54u;
						if (clip.gait == ClipGait::kRunTurn && clip.isTurn180 &&
						    clampedF >= 22u && clampedF <= lockEnd && a_query.desiredSpeedXY > 0.5f) {
							bonus = 0.45f;
							margin = 3.50f;
						}
						// Stop commitment: once decelerating in a Stop clip (Sprint_Stop / Run_Stop / Walk_Stop),
						// finish it cleanly to rest instead of thrashing Sprint_Stop -> Run_Stop -> Walk_Stop!
						if (clip.isStop && a_query.desiredSpeedXY < 0.15f && a_query.actualSpeedXY > 0.12f) {
							bonus = 0.55f;
							margin = 2.50f;
						}
						currentCost = std::max(0.0f, currentCost * bonus - margin);
					}
					bestCost = currentCost;
					best.clipIndex = static_cast<std::uint16_t>(a_currentClip);
					best.localFrame = static_cast<std::uint16_t>(clampedF);
					best.globalFrame = currentGlobal;
					best.cost = currentCost;
					best.switched = false;
				}
			}

			const std::size_t numClips = a_db.clips.size();
			const bool currentIsRunStart =
				(a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < numClips &&
				 a_db.clips[static_cast<std::size_t>(a_currentClip)].gait == ClipGait::kRunStart);
			const bool currentIsActiveStop =
				(a_currentClip >= 0 && static_cast<std::size_t>(a_currentClip) < numClips &&
				 a_db.clips[static_cast<std::size_t>(a_currentClip)].isStop &&
				 a_query.desiredSpeedXY < 0.15f && a_query.actualSpeedXY > 0.12f);

			for (std::size_t c = 0; c < numClips; ++c) {
				const auto& clip = a_db.clips[c];
				if (!IsClipAllowedForQuery(clip, a_query, /*a_isCurrentClip=*/false, 0u)) {
					continue;
				}
				// Prevent mid-stop clip hopping (e.g. Sprint_Stop -> Run_Stop -> Walk_Stop):
				// finish the committed stop clip smoothly down to rest.
				if (currentIsActiveStop && !a_forceImmediateSwitch &&
				    clip.isStop && static_cast<std::int32_t>(c) != a_currentClip) {
					continue;
				}
				// Prevent double-start hopping (e.g. Reface_Start_090 -> Run_Start_F -> Run_Loop_F):
				// once committed to a Run_Start / Reface_Start clip, finish it cleanly into Run_Loop_F.
				if (currentIsRunStart && !a_forceImmediateSwitch &&
				    clip.gait == ClipGait::kRunStart && static_cast<std::int32_t>(c) != a_currentClip &&
				    a_currentFrame < 24) {
					continue;
				}
				// During steady periodic searches, never jump between strides inside the same clip
				// (eliminates multi-cycle loop ping-pong like Run_Loop f45 <-> f64).
				if (!a_forceImmediateSwitch && static_cast<std::int32_t>(c) == a_currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				std::uint32_t startInclusive = 0u;
				std::uint32_t endExclusive = clip.isLoop
					? clip.frameCount
					: (clip.frameCount > a_w.nonLoopEntryMarginFrames
						? clip.frameCount - a_w.nonLoopEntryMarginFrames
						: 1u);
				// Only enter Run_Start / Run_Reface_Start in its initial launch window (f=0..14), never mid-tail.
				if (clip.gait == ClipGait::kRunStart && static_cast<std::int32_t>(c) != a_currentClip) {
					endExclusive = std::min<std::uint32_t>(endExclusive, 15u);
				}
				// Only enter Run_Turn in its brake/plant entry window (f=22..40), never the straight run-in/run-out tails.
				if (clip.gait == ClipGait::kRunTurn && static_cast<std::int32_t>(c) != a_currentClip) {
					startInclusive = std::min<std::uint32_t>(22u, endExclusive > 0u ? endExclusive - 1u : 0u);
					endExclusive = std::min<std::uint32_t>(endExclusive, 41u);
				}
				// Only enter Stop clips right at braking onset (never the 1s constant-speed run-in prefix).
				if (clip.isStop && static_cast<std::int32_t>(c) != a_currentClip) {
					const std::uint32_t stopStart = (clip.gait == ClipGait::kWalk) ? 34u : 22u;
					const std::uint32_t stopEnd = (clip.gait == ClipGait::kWalk) ? 55u : 43u;
					startInclusive = std::min<std::uint32_t>(stopStart, endExclusive > 0u ? endExclusive - 1u : 0u);
					endExclusive = std::min<std::uint32_t>(endExclusive, stopEnd);
				}

				for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
					if (static_cast<std::int32_t>(c) == a_currentClip &&
						std::abs(static_cast<std::int32_t>(f) - a_currentFrame) <= a_w.sameClipMinJumpFrames) {
						continue;
					}
					const std::uint32_t g = clip.startFrameIndex + f;
					const float cost = ScoreFrame(a_db.frames[g], a_query, a_w, clip.isLoop);
					if (cost < bestCost) {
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

		// Speed warping multiplier so clip stride velocity tracks actual capsule velocity smoothly.
		[[nodiscard]] static float ComputePlayRate(float a_actualSpeedMps, float a_clipRootSpeedMps) noexcept
		{
			if (a_actualSpeedMps < 0.35f || a_clipRootSpeedMps < 0.35f) {
				return 1.0f;
			}
			return std::clamp(a_actualSpeedMps / a_clipRootSpeedMps, 0.84f, 1.18f);
		}
	};
}
