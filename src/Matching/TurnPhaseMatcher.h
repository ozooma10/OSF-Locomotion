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

		[[nodiscard]] inline float FrameSpeed(const MotionDatabase& a_db, const ClipEntry& a_clip, std::uint32_t a_f) noexcept
		{
			const std::uint32_t f = std::min(a_f, a_clip.frameCount - 1u);
			return a_db.frames[a_clip.startFrameIndex + f].rootSpeedXY;
		}
	}

	class TurnPhaseMatcher
	{
	public:
		struct Config
		{
			float catchUpTauSec = 0.10f;    // converge clip phase onto capsule phase within ~100 ms
			float baseRate = 1.0f;          // nominal playback rate (1.0=Smooth/Responsive, ~1.25=Snappy)
			float minRate = 0.35f;          // clip ahead of capsule -> slow down (never reverse)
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
			_clip = -1;
			_postApex = false;
			_yawScale = 1.0f;
			_yawGain = 1.0f;
		}

		// Frame index of the clip's braking apex (minimum root speed in its central plant window).
		[[nodiscard]] static std::uint32_t ApexFrame(const MotionDatabase& a_db, const ClipEntry& a_clip) noexcept
		{
			if (a_clip.frameCount < 4u) return 0u;
			if (a_db.hasPrecomputedMeta) {
				return a_clip.apexFrame;
			}
			const std::uint32_t lo = std::min<std::uint32_t>(10u, a_clip.frameCount - 1u);
			const std::uint32_t hi = (a_clip.frameCount > 20u) ? a_clip.frameCount - 10u : a_clip.frameCount;
			std::uint32_t best = lo;
			float bestSpd = 1e9f;
			for (std::uint32_t f = lo; f < hi; ++f) {
				const float s = turn_detail::FrameSpeed(a_db, a_clip, f);
				if (s < bestSpd) {
					bestSpd = s;
					best = f;
				}
			}
			return best;
		}

		// Remaining authored CCW yaw (rad) from a_timeSec to the end of the clip (O(1) when precomputed).
		[[nodiscard]] static float RemainingYawCcw(const MotionDatabase& a_db, const ClipEntry& a_clip, float a_timeSec) noexcept
		{
			if (a_clip.frameCount == 0u || a_clip.fps <= 0.0f) return 0.0f;
			const float ef = std::clamp(a_timeSec * a_clip.fps, 0.0f, static_cast<float>(a_clip.frameCount - 1u));
			const auto f0 = static_cast<std::uint32_t>(std::floor(ef));
			if (f0 + 1u >= a_clip.frameCount) {
				return 0.0f;
			}
			const float frac = ef - static_cast<float>(f0);
			if (a_db.hasPrecomputedMeta && a_db.frameRemainingYawCcw.size() == a_db.frames.size()) {
				const float s0 = a_db.frameRemainingYawCcw[a_clip.startFrameIndex + f0];
				const float s1 = a_db.frameRemainingYawCcw[a_clip.startFrameIndex + f0 + 1u];
				return s1 + (s0 - s1) * (1.0f - frac);
			}
			const float invFps = 1.0f / a_clip.fps;
			float sum = 0.0f;
			for (std::uint32_t f = f0; f + 1u < a_clip.frameCount; ++f) {
				const float r = a_db.frames[a_clip.startFrameIndex + f].rootYawRate * invFps;
				sum += (f == f0) ? r * (1.0f - frac) : r;
			}
			return sum;
		}

		// Clip time (sec) whose authored root speed matches the capsule's mocap-space speed on the
		// requested monotonic segment (pre-apex braking or post-apex push-off).
		[[nodiscard]] static float MatchedTimeSec(
			const MotionDatabase& a_db,
			const ClipEntry&      a_clip,
			std::uint32_t         a_apexFrame,
			std::uint32_t         a_exitFrame,
			float                 a_capMocapSpeed,
			bool                  a_postApex) noexcept
		{
			const float invFps = 1.0f / std::max(a_clip.fps, 1.0f);
			const std::uint32_t apex = std::min(a_apexFrame, a_clip.frameCount - 1u);
			if (!a_postApex) {
				// Braking segment: find the LAST frame in [apex-30, apex] whose speed >= capsule speed.
				const std::uint32_t lo = (apex > 30u) ? apex - 30u : 0u;
				std::int32_t last = -1;
				for (std::uint32_t f = lo; f <= apex; ++f) {
					if (turn_detail::FrameSpeed(a_db, a_clip, f) >= a_capMocapSpeed) {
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
				const float s0 = turn_detail::FrameSpeed(a_db, a_clip, f);
				const float s1 = turn_detail::FrameSpeed(a_db, a_clip, f + 1u);
				const float denom = s0 - s1;
				const float t = (denom > 1e-4f) ? std::clamp((s0 - a_capMocapSpeed) / denom, 0.0f, 1.0f) : 0.0f;
				return (static_cast<float>(f) + t) * invFps;
			}

			// Push-off segment: find the FIRST frame in [apex, exit] whose speed >= capsule speed.
			const std::uint32_t exitF = std::clamp(a_exitFrame, apex, a_clip.frameCount - 1u);
			for (std::uint32_t f = apex; f <= exitF; ++f) {
				const float s1 = turn_detail::FrameSpeed(a_db, a_clip, f);
				if (s1 >= a_capMocapSpeed) {
					if (f == apex) {
						return static_cast<float>(apex) * invFps;
					}
					const float s0 = turn_detail::FrameSpeed(a_db, a_clip, f - 1u);
					const float denom = s1 - s0;
					const float t = (denom > 1e-4f) ? std::clamp((a_capMocapSpeed - s0) / denom, 0.0f, 1.0f) : 1.0f;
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
		//   a_clipIndex / a_clip     : active primary Turn clip
		//   a_timeSec                : primary slot local time
		//   a_exitFrame              : turn commit/exit frame (beyond this, normal playback resumes)
		//   a_capMocapSpeed          : capsule speed scaled into mocap space (QueryFeatures::smoothedSpeedXY)
		//   a_velDotDesired          : normalized dot(capsule velocity, desired direction) in [-1, 1]
		//   a_remDesiredTurnCw       : WrapPi(desiredWorldYaw - visualHeading) (CW rad)
		Output Update(
			const MotionDatabase& a_db,
			std::int32_t          a_clipIndex,
			const ClipEntry&      a_clip,
			float                 a_timeSec,
			std::uint32_t         a_exitFrame,
			float                 a_capMocapSpeed,
			float                 a_velDotDesired,
			float                 a_remDesiredTurnCw,
			float                 a_dt,
			const Config&         a_cfg = {}) noexcept
		{
			Output out{};
			if (!a_clip.isTurn || a_clip.frameCount < 4u) {
				Reset();
				return out;
			}
			if (a_clipIndex != _clip) {
				_clip = a_clipIndex;
				_postApex = false;
				_yawScale = 1.0f;
				_apexFrame = ApexFrame(a_db, a_clip);
				_yawGain = 1.0f;
				if (a_cfg.matchPushOffYaw && a_clip.isTurn180 && a_clip.fps > 0.0f) {
					// Some leads have up to 128 degrees left at push-off. Keep
					// their step timing and steer toward half the turn by then.
					// Proportional yaw matching raises the remaining clip fraction
					// to the gain, so solve fraction^gain = 0.5 with gain in [1, 2].
					const float pushOff = _apexFrame / a_clip.fps + 0.10f;
					const float left = std::abs(RemainingYawCcw(a_db, a_clip, pushOff));
					const float fraction = std::clamp(left / Math::kPi, 0.5f, std::sqrt(0.5f));
					_yawGain = std::log(0.5f) / std::log(fraction);
				}
			}

			const float curFrame = a_timeSec * a_clip.fps;
			out.active = curFrame < static_cast<float>(a_exitFrame);

			// 1. Yaw scaling toward the live remaining desired turn (applies through the whole clip).
			const float remClipCw = -RemainingYawCcw(a_db, a_clip, a_timeSec);
			out.remainingClipYawRad = std::abs(remClipCw);
			float targetScale = 1.0f;
			if (std::abs(remClipCw) >= a_cfg.minRemainingClipYawRad) {
				float remDes = a_remDesiredTurnCw;
				if (remDes * remClipCw < 0.0f && std::abs(remDes) > 1.35f) {
					remDes += (remClipCw > 0.0f ? 1.0f : -1.0f) * turn_detail::kTwoPi;  // +-180 mouse-sweep wrap (matches SmoothMover)
				}
				targetScale = std::clamp(_yawGain * remDes / remClipCw, a_cfg.minYawScale, a_cfg.maxYawScale);
			}
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float yawAlpha = Math::ExpAlpha(dt, a_cfg.yawScaleHalfLifeSec);
			_yawScale += (targetScale - _yawScale) * yawAlpha;
			out.yawScale = _yawScale;

			// 2. Speed-phase matching (Turn_180 only: 90-deg cuts never decelerate to a 0 m/s plant).
			if (!out.active || !a_clip.isTurn180) {
				out.postApex = _postApex;
				return out;
			}
			if (!_postApex &&
			    (curFrame >= static_cast<float>(_apexFrame) ||
			     a_velDotDesired > a_cfg.postApexVelDot ||
			     a_capMocapSpeed < a_cfg.postApexMinSpeed)) {
				_postApex = true;
			}
			const float baseRate = std::isfinite(a_cfg.baseRate) ? std::clamp(a_cfg.baseRate, 0.50f, 2.00f) : 1.0f;
			const float matched = MatchedTimeSec(a_db, a_clip, _apexFrame, a_exitFrame, a_capMocapSpeed / baseRate, _postApex);
			const float err = matched - a_timeSec;
			// If post-apex push-off is wall-blocked (clip well past apex trying to accelerate out, yet
			// capsule stays pinned < 0.45 m/s against a cliff/wall), relax minRate smoothly down to 0.35x
			// so Turn_180 never churns full-speed strides in place at 0.90x against solid geometry.
			float effMinRate = a_cfg.minRate;
			if (_postApex && curFrame >= static_cast<float>(_apexFrame) + 5.0f && a_capMocapSpeed < 0.45f) {
				const float blockT = 1.0f - Math::Smoothstep(0.10f, 0.45f, a_capMocapSpeed);
				effMinRate = std::min(effMinRate, a_cfg.minRate + (0.35f - a_cfg.minRate) * blockT);
			}
			out.playRate = std::clamp(baseRate + err / std::max(0.02f, a_cfg.catchUpTauSec), effMinRate, a_cfg.maxRate);
			out.postApex = _postApex;
			return out;
		}

		[[nodiscard]] std::uint32_t CachedApexFrame() const noexcept { return _apexFrame; }

	private:
		std::int32_t  _clip = -1;
		bool          _postApex = false;
		float         _yawScale = 1.0f;
		float         _yawGain = 1.0f;
		std::uint32_t _apexFrame = 0u;
	};
}
