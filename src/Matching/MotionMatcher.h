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
				if (!nearEnd) {
					currentGlobal = clip.startFrameIndex + clampedF;
					currentCost = ScoreFrame(a_db.frames[currentGlobal], a_query, a_w, clip.isLoop);
					if (!a_forceImmediateSwitch) {
						currentCost = std::max(0.0f, currentCost * a_w.continuationBonus - a_w.continuationMargin);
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
			for (std::size_t c = 0; c < numClips; ++c) {
				// During steady periodic searches, never jump between strides inside the same clip
				// (eliminates multi-cycle loop ping-pong like Run_Loop f45 <-> f64).
				if (!a_forceImmediateSwitch && static_cast<std::int32_t>(c) == a_currentClip && currentGlobal != UINT32_MAX) {
					continue;
				}
				const auto& clip = a_db.clips[c];
				const std::uint32_t endExclusive = clip.isLoop
					? clip.frameCount
					: (clip.frameCount > a_w.nonLoopEntryMarginFrames
						? clip.frameCount - a_w.nonLoopEntryMarginFrames
						: 1u);

				for (std::uint32_t f = 0; f < endExclusive; ++f) {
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
			return std::clamp(a_actualSpeedMps / a_clipRootSpeedMps, 0.78f, 1.32f);
		}
	};
}
