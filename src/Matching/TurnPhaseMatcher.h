#pragma once

// Engine-free UE 5.8 GASP-style Distance/Phase Matching for moving Turn clips.
//
// SmoothMover drives the capsule with its own reversal physics (brake -> apex -> push-off) and
// rotates the capsule toward the live camera-relative desired yaw. Mocap Turn clips have their
// own fixed braking apex (planted pivot foot at ~0 m/s) and a fixed authored yaw (90 / 180 deg).
// Without synchronization the capsule reaches its apex early / late and accelerates out while
// the clip's pivot foot is still planted (1-2 m foot skate), and a 120-150 deg diagonal mouselook
// turn plays a full 180 deg of authored yaw (40-60 deg visual over-rotation that unwinds while
// running = "skate rotation").
//
// This module:
//   1. Phase-matches playback rate to the capsule's actual speed along the clip's monotonic
//      braking segment (pre-apex) and push-off segment (post-apex), so the clip's 0 m/s pivot
//      plant lands exactly on the capsule's real speed minimum and push-off speeds agree.
//   2. Scales the clip's authored root yaw so the remaining visual turn converges exactly onto the
//      remaining live desired turn (e.g. 0.70x for a 125 deg diagonal-backwards turn).
//
// Conventions: MmdbFrame::rootYawRate is CCW rad/s (+Z). Starfield heading is CW.

#include "Matching/MotionDatabase.h"
#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Matching
{
	namespace turn_detail
	{
		using Math::kPi;
		using Math::kTwoPi;
		using Math::WrapPi;

		[[nodiscard]] inline float FrameSpeed(const MotionDatabase& db, const ClipEntry& clip, std::uint32_t frame) noexcept
		{
			const std::uint32_t f = std::min(frame, clip.frameCount - 1u);
			return db.frames[clip.startFrameIndex + f].rootSpeedXY;
		}
	}

	class TurnPhaseMatcher
	{
	public:
		struct Config
		{
			float catchUpTauSec = 0.10f;    // converge clip phase onto capsule phase within ~100 ms
			bool finishAtRest = false;
			float baseRate = 1.0f;          // nominal playback rate (1.0=Weighted/Responsive, 1.20=Snappy)
			float minRate = 0.35f;          // clip ahead of capsule -> slow down (never reverse)
			bool restorePushOffCadence = false;
			float maxRate = 2.40f;          // clip behind capsule -> catch up quickly through the plant
			float postApexVelDot = 0.25f;   // capsule moving >= 25% along new direction -> post-apex
			float postApexMinSpeed = 0.30f; // mocap-space speed at which capsule is effectively at apex
			float minYawScale = 0.0f;       // stop adding authored yaw once visual heading reaches/passes target
			float maxYawScale = 2.10f;      // scale up cleanly on >180-deg abrupt back-diagonal mouse flicks
			float yawScaleHalfLifeSec = 0.04f;
			float minRemainingClipYawRad = 0.25f;  // ~14 deg: finish the authored tail unscaled
			bool matchPushOffYaw = false;
		};

		void Reset() noexcept
		{
			m_clip = -1;
			m_postApex = false;
			m_yawScale = 1.0f;
			m_yawGain = 1.0f;
		}

		// Frame index of the clip's braking apex (minimum root speed in its central plant window).
		[[nodiscard]] static std::uint32_t ApexFrame(const MotionDatabase& db, const ClipEntry& clip) noexcept
		{
			if (clip.frameCount < 4u) return 0u;
			if (db.hasPrecomputedMeta) {
				return clip.apexFrame;
			}
			const std::uint32_t lo = std::min<std::uint32_t>(10u, clip.frameCount - 1u);
			const std::uint32_t hi = (clip.frameCount > 20u) ? clip.frameCount - 10u : clip.frameCount;
			std::uint32_t best = lo;
			float bestSpd = 1e9f;
			for (std::uint32_t f = lo; f < hi; ++f) {
				const float s = turn_detail::FrameSpeed(db, clip, f);
				if (s < bestSpd) {
					bestSpd = s;
					best = f;
				}
			}
			return best;
		}

		// Remaining authored CCW yaw (rad) from timeSec to the end of the clip (O(1) when precomputed).
		[[nodiscard]] static float RemainingYawCcw(const MotionDatabase& db, const ClipEntry& clip, float timeSec) noexcept
		{
			if (clip.frameCount == 0u || clip.fps <= 0.0f) return 0.0f;
			const float ef = std::clamp(timeSec * clip.fps, 0.0f, static_cast<float>(clip.frameCount - 1u));
			const auto f0 = static_cast<std::uint32_t>(std::floor(ef));
			if (f0 + 1u >= clip.frameCount) {
				return 0.0f;
			}
			const float frac = ef - static_cast<float>(f0);
			if (db.hasPrecomputedMeta && db.frameRemainingYawCcw.size() == db.frames.size()) {
				const float s0 = db.frameRemainingYawCcw[clip.startFrameIndex + f0];
				const float s1 = db.frameRemainingYawCcw[clip.startFrameIndex + f0 + 1u];
				return s1 + (s0 - s1) * (1.0f - frac);
			}
			const float invFps = 1.0f / clip.fps;
			float sum = 0.0f;
			for (std::uint32_t f = f0; f + 1u < clip.frameCount; ++f) {
				const float r = db.frames[clip.startFrameIndex + f].rootYawRate * invFps;
				sum += (f == f0) ? r * (1.0f - frac) : r;
			}
			return sum;
		}

		// Clip time (sec) whose authored root speed matches the capsule's mocap-space speed on the
		// requested monotonic segment (pre-apex braking or post-apex push-off).
		[[nodiscard]] static float MatchedTimeSec(
			const MotionDatabase& db,
			const ClipEntry&      clip,
			std::uint32_t         apexFrame,
			std::uint32_t         exitFrame,
			float                 capMocapSpeed,
			bool                  postApex) noexcept
		{
			const float invFps = 1.0f / std::max(clip.fps, 1.0f);
			const std::uint32_t apex = std::min(apexFrame, clip.frameCount - 1u);
			if (!postApex) {
				// Braking segment: find the LAST frame in [apex-30, apex] whose speed >= capsule speed.
				const std::uint32_t lo = (apex > 30u) ? apex - 30u : 0u;
				std::int32_t last = -1;
				for (std::uint32_t f = lo; f <= apex; ++f) {
					if (turn_detail::FrameSpeed(db, clip, f) >= capMocapSpeed) {
						last = static_cast<std::int32_t>(f);
					}
				}
				if (last < 0) {
					return static_cast<float>(lo) * invFps;  // capsule faster than whole segment -> clip far ahead
				}
				const auto f = static_cast<std::uint32_t>(last);
				if (f >= apex) {
					return static_cast<float>(apex) * invFps;
				}
				const float s0 = turn_detail::FrameSpeed(db, clip, f);
				const float s1 = turn_detail::FrameSpeed(db, clip, f + 1u);
				const float denom = s0 - s1;
				const float t = (denom > 1e-4f) ? std::clamp((s0 - capMocapSpeed) / denom, 0.0f, 1.0f) : 0.0f;
				return (static_cast<float>(f) + t) * invFps;
			}

			// Push-off segment: find the FIRST frame in [apex, exit] whose speed >= capsule speed.
			const std::uint32_t exitF = std::clamp(exitFrame, apex, clip.frameCount - 1u);
			for (std::uint32_t f = apex; f <= exitF; ++f) {
				const float s1 = turn_detail::FrameSpeed(db, clip, f);
				if (s1 >= capMocapSpeed) {
					if (f == apex) {
						return static_cast<float>(apex) * invFps;
					}
					const float s0 = turn_detail::FrameSpeed(db, clip, f - 1u);
					const float denom = s1 - s0;
					const float t = (denom > 1e-4f) ? std::clamp((capMocapSpeed - s0) / denom, 0.0f, 1.0f) : 1.0f;
					return (static_cast<float>(f - 1u) + t) * invFps;
				}
			}
			return static_cast<float>(exitF) * invFps;
		}

		struct Output
		{
			bool  active = false;
			float playRate = 1.0f;
			float yawScale = 1.0f;
			float remainingClipYawRad = 0.0f;
			bool  postApex = false;
		};

		// Per-frame update while a moving Turn clip is the primary clip.
		//   clipIndex / clip     : active primary Turn clip
		//   timeSec                : primary slot local time
		//   exitFrame              : turn commit/exit frame (beyond this, normal playback resumes)
		//   capMocapSpeed          : capsule speed scaled into mocap space (QueryFeatures::smoothedSpeedXY)
		//   velDotDesired          : normalized dot(capsule velocity, desired direction) in [-1, 1]
		//   remDesiredTurnCw       : WrapPi(desiredWorldYaw - visualHeading) (CW rad)
		Output Update(
			const MotionDatabase& db,
			std::int32_t          clipIndex,
			const ClipEntry&      clip,
			float                 timeSec,
			std::uint32_t         exitFrame,
			float                 capMocapSpeed,
			float                 velDotDesired,
			float                 remDesiredTurnCw,
			float                 deltaTime,
			const Config&         cfg = {}) noexcept
		{
			Output out{};
			if (!clip.isTurn || clip.frameCount < 4u) {
				Reset();
				return out;
			}
			if (clipIndex != m_clip) {
				m_clip = clipIndex;
				m_postApex = false;
				m_yawScale = 1.0f;
				m_apexFrame = ApexFrame(db, clip);
				m_yawGain = 1.0f;
				if (cfg.matchPushOffYaw && clip.isTurn180 && clip.fps > 0.0f) {
					// Some leads have up to 128 degrees left at push-off. Keep
					// their step timing and steer toward half the turn by then.
					// Proportional yaw matching raises the remaining clip fraction
					// to the gain, so solve fraction^gain = 0.5 with gain in [1, 2].
					const float pushOff = m_apexFrame / clip.fps + 0.10f;
					const float left = std::abs(RemainingYawCcw(db, clip, pushOff));
					const float fraction = std::clamp(left / Math::kPi, 0.5f, std::sqrt(0.5f));
					m_yawGain = std::log(0.5f) / std::log(fraction);
				}
			}

			const float curFrame = timeSec * clip.fps;
			out.active = cfg.finishAtRest || curFrame < static_cast<float>(exitFrame);

			// 1. Yaw scaling toward the live remaining desired turn (applies through the whole clip).
			const float remClipCw = -RemainingYawCcw(db, clip, timeSec);
			out.remainingClipYawRad = std::abs(remClipCw);
			float targetScale = 1.0f;
			if (std::abs(remClipCw) >= cfg.minRemainingClipYawRad) {
				float remDes = remDesiredTurnCw;
				if (remDes * remClipCw < 0.0f && std::abs(remDes) > 1.35f) {
					remDes += (remClipCw > 0.0f ? 1.0f : -1.0f) * turn_detail::kTwoPi;  // +-180 mouse-sweep wrap (matches SmoothMover)
				}
				targetScale = std::clamp(m_yawGain * remDes / remClipCw, cfg.minYawScale, cfg.maxYawScale);
			}
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float yawAlpha = Math::ExpAlpha(dt, cfg.yawScaleHalfLifeSec);
			m_yawScale += (targetScale - m_yawScale) * yawAlpha;
			out.yawScale = m_yawScale;

			// 2. Speed-phase matching (Turn_180 only: 90-deg cuts never decelerate to a 0 m/s plant).
			if (!out.active || !clip.isTurn180) {
				out.postApex = m_postApex;
				return out;
			}
			if (!m_postApex &&
			    (curFrame >= static_cast<float>(m_apexFrame) ||
			     velDotDesired > cfg.postApexVelDot ||
			     capMocapSpeed < cfg.postApexMinSpeed)) {
				m_postApex = true;
			}
			const float baseRate = std::isfinite(cfg.baseRate) ? std::clamp(cfg.baseRate, 0.50f, 2.00f) : 1.0f;
			const float matched = MatchedTimeSec(db, clip, m_apexFrame, exitFrame, capMocapSpeed / baseRate, m_postApex);
			const float err = matched - timeSec;
			float effMinRate = cfg.minRate;
			// Leave the plant and its initial rotation alone. As the free foot
			// accelerates, ease back to authored cadence instead of feeding
			// the slower capsule speed back into the next push-off sample.
			if (m_postApex && cfg.restorePushOffCadence)
				effMinRate = std::lerp(cfg.minRate, baseRate, Math::Smoothstep(1.8f, 3.5f, capMocapSpeed));
			// A blocked push-off can still slow to 0.35x against a wall.
			if (m_postApex && curFrame >= static_cast<float>(m_apexFrame) + 5.0f && capMocapSpeed < 0.45f) {
				const float blockT = 1.0f - Math::Smoothstep(0.10f, 0.45f, capMocapSpeed);
				effMinRate = std::min(effMinRate, cfg.minRate + (0.35f - cfg.minRate) * blockT);
			}
			// A released crouch pivot finishes at the authored rate even at zero speed.
			out.playRate = cfg.finishAtRest ? baseRate : std::clamp(baseRate + err / std::max(0.02f, cfg.catchUpTauSec), effMinRate, cfg.maxRate);
			out.postApex = m_postApex;
			return out;
		}

		[[nodiscard]] std::uint32_t CachedApexFrame() const noexcept { return m_apexFrame; }

	private:
		std::int32_t  m_clip = -1;
		bool          m_postApex = false;
		float         m_yawScale = 1.0f;
		float         m_yawGain = 1.0f;
		std::uint32_t m_apexFrame = 0u;
	};
}
