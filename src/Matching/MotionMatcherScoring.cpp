#include "Matching/MotionMatcherInternal.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Matching
{
	float MotionMatcher::ScoreFrame(
		const MmdbFrame&         cand,
		const QueryFeatures&     q,
		const MatchWeights&      w,
		bool                     candIsLoop,
		bool                     candIsTurn180Entry,
		std::int8_t              candTurnDir,
		bool                     candIsStopEntry,
		bool                     candIsIdle,
		bool                     candIsStartEntry,
		const TurnNormalization* turn) noexcept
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

		cost += (w.footPos * fpScale) * detail::FootPositionError(cand, q, turn != nullptr);
		cost += (w.footVel * fvScale) * (detail::DistanceSquared(cand.lFootVel, q.lFootVel) + detail::DistanceSquared(cand.rFootVel, q.rFootVel));
		cost += w.hipsVel * detail::DistanceSquared(cand.hipsVel, q.hipsVel);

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

	MotionMatcher::QuerySimd4 MotionMatcher::QuerySimd4::Build(
		const QueryFeatures& q,
		float                qDispX,
		float                qDispY) noexcept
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

	void MotionMatcher::ScoreClipWindowSimd4(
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
			const __m128 footSq = p.relativeFeet
				? sqDiff3(lx, ly, lz, rx, ry, rz)
				: _mm_add_ps(lengthSq3(lx, ly, lz), lengthSq3(rx, ry, rz));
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

	namespace detail
	{
		void ScoreClipWindowScalar(
			const MotionDatabase&                 database,
			std::size_t                           clipIdx,
			const ClipEntry&                      clip,
			const QueryFeatures&                  query,
			float                                 qDispX,
			float                                 qDispY,
			const MotionMatcher::ClipScoreParams& p,
			std::uint32_t                         startInclusive,
			std::uint32_t                         endExclusive,
			bool                                  checkSelfSkip,
			bool                                  selfStartRewind,
			std::int32_t                          currentFrame,
			std::int32_t                          sameClipMinJumpFrames,
			std::uint32_t                         currentGlobal,
			float&                                ioBestCost,
			MatchResult&                          ioBest) noexcept
		{
			if (startInclusive >= endExclusive || ioBestCost <= 0.0f) {
				return;
			}

			const MmdbFrame* const clipFrames = database.frames.data() + clip.startFrameIndex;
			const float* const clipRemStopDist = p.useStopDist
				? (database.frameRemainingStopDistM.data() + clip.startFrameIndex)
				: nullptr;

			for (std::uint32_t f = startInclusive; f < endExclusive; ++f) {
				if (checkSelfSkip) {
					const std::int32_t fi = static_cast<std::int32_t>(f);
					const bool skip = selfStartRewind
						? (fi >= currentFrame - 1)
						: (std::abs(fi - currentFrame) <= sameClipMinJumpFrames);
					if (skip) {
						continue;
					}
				}

				const MmdbFrame& cand = clipFrames[f];
				float partial = p.basePlusBias;
				if (p.useTrajPos) {
					for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
						const float px = cand.trajPosXY[i][0] - query.trajPosXY[i][0];
						const float py = cand.trajPosXY[i][1] - query.trajPosXY[i][1];
						partial += p.wTp[i] * (px * px + py * py);
					}
					const float ddx = (cand.trajPosXY[3][0] - cand.trajPosXY[2][0]) - qDispX;
					const float ddy = (cand.trajPosXY[3][1] - cand.trajPosXY[2][1]) - qDispY;
					partial += p.wFd * (ddx * ddx + ddy * ddy);
				}
				const float spdErr = cand.rootSpeedXY - query.smoothedSpeedXY;
				partial += p.wRs * (spdErr * spdErr);
				if (clipRemStopDist) {
					const float distErr = clipRemStopDist[f] - query.predictedStopDistM;
					partial += p.wStopDist * (distErr * distErr);
				}
				if (partial >= ioBestCost) {
					continue;
				}

				if (p.useTrajDir) {
					for (std::uint32_t i = 0; i < kMmdbTrajSamples; ++i) {
						const float dx = cand.trajDirXY[i][0] - query.trajDirXY[i][0];
						const float dy = cand.trajDirXY[i][1] - query.trajDirXY[i][1];
						partial += p.wTd[i] * (dx * dx + dy * dy);
					}
					if (partial >= ioBestCost) {
						continue;
					}
				}

				partial += p.wFp * FootPositionError(cand, query, p.relativeFeet);
				if (partial >= ioBestCost) {
					continue;
				}
				partial += p.wFv * (DistanceSquared(cand.lFootVel, query.lFootVel) + DistanceSquared(cand.rFootVel, query.rFootVel));
				partial += p.wHv * DistanceSquared(cand.hipsVel, query.hipsVel);

				const float cost = std::max(0.0f, partial);
				if (cost < ioBestCost) {
					const std::uint32_t g = clip.startFrameIndex + f;
					ioBestCost = cost;
					ioBest.clipIndex = static_cast<std::uint16_t>(clipIdx);
					ioBest.localFrame = static_cast<std::uint16_t>(f);
					ioBest.globalFrame = g;
					ioBest.cost = cost;
					ioBest.switched = (g != currentGlobal);
					if (ioBestCost <= 0.0f) {
						return;
					}
				}
			}
		}
	}
}
