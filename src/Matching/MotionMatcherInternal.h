#pragma once

// Internal helpers shared across the MotionMatcher implementation units.

#include "Matching/MotionMatcher.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Matching::detail
{
	inline constexpr std::uint32_t kWalkStrideFrame = 18u;
	inline constexpr float kFullJogStopSpeedMps = 3.50f;

	// A slow jog can already be below the normal stop thresholds when input release is confirmed.
	[[nodiscard]] inline float JogStopScale(float jogSpeedMps) noexcept
	{
		return std::min(1.0f, jogSpeedMps / kFullJogStopSpeedMps);
	}

	[[nodiscard]] inline float LightJogStopMin(float jogSpeedMps) noexcept
	{
		return std::lerp(1.80f, 2.40f, Movement::JogSpeedFraction(jogSpeedMps)) * JogStopScale(jogSpeedMps);
	}

	[[nodiscard]] inline float DistanceSquared(const float a[3], const float b[3]) noexcept
	{
		const float dx = a[0] - b[0];
		const float dy = a[1] - b[1];
		const float dz = a[2] - b[2];
		return dx * dx + dy * dy + dz * dz;
	}

	[[nodiscard]] inline float FootPositionError(
		const MmdbFrame&     frame,
		const QueryFeatures& query,
		bool                 relative) noexcept
	{
		if (!relative) {
			return DistanceSquared(frame.lFootLocal, query.lFootLocal) +
			       DistanceSquared(frame.rFootLocal, query.rFootLocal);
		}
		float error = 0.0f;
		for (unsigned i = 0; i < 3; ++i) {
			const float l = frame.lFootLocal[i] - query.lFootLocal[i];
			const float r = frame.rFootLocal[i] - query.rFootLocal[i];
			error += (l - r) * (l - r);
		}
		return error;
	}

	// Shared scalar fallback scorer for databases without BuildSearchIndex().
	// Evaluates the exact same ClipScoreParams terms and 3-tier early-outs as ScoreClipWindowSimd4.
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
		MatchResult&                          ioBest) noexcept;
}
