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
		// The trailing leg cannot reach a longer walking step without dragging its toe.
		static constexpr float kMaxWalkStride = 1.05f;

		float minRate = 0.72f;
		float maxRate = 1.18f;
		float maxStrideScale = 1.05f;
		float strideScale = 1.0f;  // chosen step length, made up for by cadence
		float slowJogMps = 0.0f;
		bool  followToeRoll = false;

		// The distance deliberately covered by longer steps must not also
		// accumulate as a backward pelvis offset. IK still needs the raw speed.
		[[nodiscard]] float TranslationSpeed(float clipSpeed, float actualSpeed) const noexcept
		{
			if (strideScale != 1.0f) return clipSpeed * strideScale;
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
	public:
		// ── Frame scoring & SSE2 AoSoA kernel (MotionMatcherScoring.cpp) ──────
		[[nodiscard]] static float ScoreFrame(
			const MmdbFrame&         cand,
			const QueryFeatures&     q,
			const MatchWeights&      w,
			bool                     candIsLoop = false,
			bool                     candIsTurn180Entry = false,
			std::int8_t              candTurnDir = 0,
			bool                     candIsStopEntry = false,
			bool                     candIsIdle = false,
			bool                     candIsStartEntry = false,
			const TurnNormalization* turn = nullptr) noexcept;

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

			[[nodiscard]] static QuerySimd4 Build(const QueryFeatures& q, float qDispX, float qDispY) noexcept;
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
			MatchResult&           ioBest) noexcept;

		// ── Timing, entry windows, blend durations & play rates (MotionMatcherRules.cpp) ──
		[[nodiscard]] static std::uint32_t StopSettleFrame(const ClipEntry& clip) noexcept;
		[[nodiscard]] static bool          IsSpringRunStop(const ClipEntry& clip, const QueryFeatures& query) noexcept;
		[[nodiscard]] static bool          FullForwardStop(const ClipEntry& clip, const QueryFeatures& query) noexcept;
		[[nodiscard]] static std::uint32_t StopExitFrame(const ClipEntry& clip, const QueryFeatures& query) noexcept;
		[[nodiscard]] static float         StopPlayRate(
			const MotionDatabase& db,
			const ClipEntry&      clip,
			float                 time,
			float                 dt,
			const QueryFeatures&  q,
			bool                  combat,
			bool                  sprintBrake = false) noexcept;

		[[nodiscard]] static bool          StraightStart(const ClipEntry& clip, const QueryFeatures& q) noexcept;
		[[nodiscard]] static std::uint32_t StartExitFrame(const ClipEntry& clip, const QueryFeatures& q) noexcept;
		[[nodiscard]] static float         TurnEntryBlendSec(const ClipEntry& clip, const QueryFeatures& query) noexcept;
		[[nodiscard]] static float         ScaledBlendSec(const ClipEntry& clip, const QueryFeatures& query, float duration, float scale) noexcept;
		[[nodiscard]] static float         StopEntryBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept;
		[[nodiscard]] static bool          IsUprightJogStop(const ClipEntry& clip, const QueryFeatures& q) noexcept;
		[[nodiscard]] static float         StopToIdleBlendSec(const ClipEntry& clip, const QueryFeatures& q) noexcept;
		[[nodiscard]] static bool          IsMicroStepStillCommitted(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			std::uint32_t        curFrame,
			bool                 strafeMode = false) noexcept;

		static void TransitionWindow(
			const ClipEntry& clip,
			std::uint32_t&   entryStart,
			std::uint32_t&   entryEnd,
			std::uint32_t&   exitFrame) noexcept;
		[[nodiscard]] static std::uint32_t TurnExitFrame(const ClipEntry& clip) noexcept;
		static void Turn180LockWindow(
			const ClipEntry& clip,
			std::uint32_t&   outStart,
			std::uint32_t&   outEnd) noexcept;
		static void EntryFrameWindow(
			const ClipEntry&    clip,
			bool                isCurrentClip,
			const MatchWeights& w,
			std::uint32_t&      outStart,
			std::uint32_t&      outEnd,
			bool                crispStops = false) noexcept;
		static void AdvanceShortStopEntryWindow(
			const MotionDatabase& db,
			const ClipEntry&      clip,
			const QueryFeatures&  q,
			float                 futureStopDist,
			bool                  strafeMode,
			std::uint32_t&        ioStart,
			std::uint32_t&        ioEnd) noexcept;
		[[nodiscard]] static std::uint32_t Turn180PostApexStart(const ClipEntry& clip) noexcept;
		[[nodiscard]] static bool IsTurn180Cancelled(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			std::uint32_t        curFrame) noexcept;
		[[nodiscard]] static bool StopReady(
			QueryFeatures&   q,
			const ClipEntry* current,
			double           neutralSec,
			double           debounceSec,
			float            dt) noexcept;
		[[nodiscard]] static float InitialBlendElapsed(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			float                dt,
			float                duration) noexcept;

		[[nodiscard]] static std::uint32_t StrafeStopSettleFrame(const ClipEntry& clip) noexcept;
		[[nodiscard]] static std::uint32_t StrafePivotExitFrame(const ClipEntry& clip) noexcept;
		static void StrafeEntryFrameWindow(
			const ClipEntry&    clip,
			bool                isCurrentClip,
			const MatchWeights& w,
			std::uint32_t&      outStart,
			std::uint32_t&      outEnd) noexcept;

		[[nodiscard]] static float ComputePlayRate(
			float actualSpeedMps,
			float clipRootSpeedMps,
			float minRate = 0.72f,
			float maxRate = 1.18f) noexcept;
		[[nodiscard]] static GroundedLimits GetGroundedLimits(
			const ClipEntry&     clip,
			const QueryFeatures& query,
			bool                 combatMode) noexcept;
		[[nodiscard]] static float ComputeGroundedPlayRate(
			float          actualSpeedMps,
			float          clipRootSpeedMps,
			float          speedScale,
			bool           combatMode,
			bool           isStart,
			bool           isLoop,
			bool           hasMoveIntent,
			float          velDotDesired,
			bool           isFadingOut = false,
			bool           isStop = false,
			bool           crispStops = false,
			bool           isRefacePivot = false,
			GroundedLimits limits = {}) noexcept;

		// ── Holstered 360 grounded search (MotionMatcherHolstered.cpp) ────────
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
			// Below 1 when a stick asks for less than the usual walking speed. The limits for a walk that is under
			// way shrink with it, or the player would set off again at every step.
			float        slowPace = 1.0f;
			bool         sprintSpeedTurn = false;
			float        qDispX = 0.0f;
			float        qDispY = 0.0f;
			std::int8_t  predTurnDir = 0;

			[[nodiscard]] static QueryEvalContext Build(const QueryFeatures& q) noexcept;
		};

		[[nodiscard]] static bool IsClipAllowedForQueryCtx(
			const ClipEntry&        clip,
			const QueryFeatures&    q,
			const QueryEvalContext& ctx,
			bool                    isCurrentClip = false,
			std::uint32_t           curFrame = 0) noexcept;
		[[nodiscard]] static bool IsClipAllowedForQuery(
			const ClipEntry&     clip,
			const QueryFeatures& q,
			bool                 isCurrentClip = false,
			std::uint32_t        curFrame = 0) noexcept;
		[[nodiscard]] static MatchResult Search(
			const MotionDatabase& db,
			const QueryFeatures&  query,
			std::int32_t          currentClip,
			std::int32_t          currentFrame,
			bool                  forceImmediateSwitch = false,
			const MatchWeights&   w = {}) noexcept;

		// ── Weapon-drawn / combat 8-way strafe search (MotionMatcherStrafe.cpp) ─
		struct StrafeEvalContext
		{
			bool         activelyMoving = false;
			bool         wantsSprint = false;
			bool         wantsWalk = false;
			bool         wantsRun = false;
			float        slowPace = 1.0f;  // as in QueryEvalContext, for walking and sneaking
			std::uint8_t desiredGait = 0u;
			bool         stationaryTurn = false;
			std::int8_t  wantTurnDir = 0;
			bool         hasBoxCutForGait = true;
			bool         hasPivotForGait = true;

			[[nodiscard]] static StrafeEvalContext Build(
				const QueryFeatures&  q,
				const MotionDatabase* db = nullptr) noexcept;
		};

		[[nodiscard]] static bool IsClipAllowedForStrafeCtx(
			const ClipEntry&         clip,
			const QueryFeatures&     q,
			const StrafeEvalContext& ctx,
			bool                     isCurrentClip = false,
			std::uint32_t            curFrame = 0) noexcept;
		[[nodiscard]] static bool IsClipAllowedForStrafe(
			const ClipEntry&      clip,
			const QueryFeatures&  q,
			bool                  isCurrentClip = false,
			std::uint32_t         curFrame = 0,
			const MotionDatabase* db = nullptr) noexcept;
		[[nodiscard]] static MatchResult SearchStrafe(
			const MotionDatabase& db,
			const QueryFeatures&  query,
			std::int32_t          currentClip,
			std::int32_t          currentFrame,
			bool                  forceImmediateSwitch = false,
			const MatchWeights&   w = {}) noexcept;
	};
}
