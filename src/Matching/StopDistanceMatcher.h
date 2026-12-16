#pragma once

// Engine-free Distance-Matched Stops (UE 5.8 GASP closed-form braking distance + monotonic
// rate-clamped cursor warping) for OSF Locomotion.
//
// Models SmoothMover's exact viscous+linear braking ODE:
//   dv/dt = -(c * v + a0)
// whose closed-form stopping distance from v1 down to v0 is:
//   d(v1 -> v0; c, a0) = (v1 - v0) / c - (a0 / c^2) * ln((c * v1 + a0) / (c * v0 + a0))
// reducing smoothly to the constant-decel limit (v1^2 - v0^2) / (2 * a0) as c -> 0.
//
// Shared across Holstered 360°, Weapon-Lowered Free-360°, and 8-Way Combat Strafe stops
// (including Responsive vs. Smooth presets, partial starts, crouch stops, and Amp SpeedMult).

#include "Matching/MotionDatabase.h"
#include "Movement/DirectionalMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Matching
{
	struct StopBrakingParams
	{
		float speedMps = 0.0f;
		float speedScale = 1.0f;           // live Starfield SpeedMult ratio (1.0 normal, >1.0 Amp, <1.0 slowed)
		float stopDragRate = 1.9f;         // SmoothMover viscous drag rate (1/s)
		float stopLinearDecelMps2 = 5.0f;  // SmoothMover linear kinetic friction (m/s^2)
		bool  combatStrafeMode = false;    // matches SmoothMover::StepStrafe 2-piece braking profile
		bool  isCrouching = false;
		float discreteDtSec = 1.0f / 60.0f;// compensates SmoothMover's discrete Euler step (~0.5 * v * dt)
	};

	struct StopDistanceCursorOutput
	{
		float playRate = 1.0f;
		float clipRemainingDistM = 0.0f;
		float targetTimeSec = 0.0f;
		bool  inBrakingPhase = false;
	};

	class StopDistanceMatcher
	{
	public:
		static constexpr float kStopSnapSpeedMps = 0.04f;
		static constexpr float kStrafeCrispSpeedMps = 2.35f;

		// Closed-form stopping distance (m) for dv/dt = -(c * v + a0) integrating speed from a_vHi down to a_vLo.
		// Smoothly reduces to (vHi^2 - vLo^2) / (2 * a0) when viscous drag c -> 0.
		[[nodiscard]] static float ComputeSegmentStopDistM(
			float a_vHi,
			float a_vLo,
			float a_dragRate,
			float a_linearDecelMps2) noexcept
		{
			if (!std::isfinite(a_vHi) || !std::isfinite(a_vLo) || a_vHi <= a_vLo || a_vHi <= 0.0f) {
				return 0.0f;
			}
			const float v1 = a_vHi;
			const float v0 = std::max(0.0f, a_vLo);
			const float c = std::isfinite(a_dragRate) ? std::max(0.0f, a_dragRate) : 0.0f;
			const float a0 = std::isfinite(a_linearDecelMps2) ? std::max(0.0f, a_linearDecelMps2) : 0.0f;
			if (a0 <= 1e-4f) {
				return (c > 1e-4f) ? ((v1 - v0) / c) : 0.0f;
			}
			if (c <= 1e-4f || (c * v1 / a0) < 1e-3f) {
				return (v1 * v1 - v0 * v0) / (2.0f * a0);
			}
			const float ratio = (c * v1 + a0) / (c * v0 + a0);
			const float dist = (v1 - v0) / c - (a0 / (c * c)) * std::log(std::max(1.0f, ratio));
			return std::max(0.0f, dist);
		}

		// Closed-form stopping time (s) for dv/dt = -(c * v + a0) integrating speed from a_vHi down to a_vLo.
		// Smoothly reduces to (vHi - vLo) / a0 when viscous drag c -> 0.
		[[nodiscard]] static float ComputeSegmentStopTimeSec(
			float a_vHi,
			float a_vLo,
			float a_dragRate,
			float a_linearDecelMps2) noexcept
		{
			if (!std::isfinite(a_vHi) || !std::isfinite(a_vLo) || a_vHi <= a_vLo || a_vHi <= 0.0f) {
				return 0.0f;
			}
			const float v1 = a_vHi;
			const float v0 = std::max(0.0f, a_vLo);
			const float c = std::isfinite(a_dragRate) ? std::max(0.0f, a_dragRate) : 0.0f;
			const float a0 = std::isfinite(a_linearDecelMps2) ? std::max(0.0f, a_linearDecelMps2) : 0.0f;
			if (a0 <= 1e-4f) {
				return (c > 1e-4f && v0 > 1e-4f) ? (std::log(v1 / v0) / c) : 0.0f;
			}
			if (c <= 1e-4f || (c * v1 / a0) < 1e-3f) {
				return (v1 - v0) / a0;
			}
			const float ratio = (c * v1 + a0) / (c * v0 + a0);
			return std::max(0.0f, std::log(std::max(1.0f, ratio)) / c);
		}

		// Predicts exact remaining physical stopping time (s) matching SmoothMover::Step / StepStrafe.
		[[nodiscard]] static float PredictRemainingStopTimeSec(const StopBrakingParams& a_in) noexcept
		{
			if (!std::isfinite(a_in.speedMps) || a_in.speedMps <= kStopSnapSpeedMps) {
				return 0.0f;
			}
			const float v = std::clamp(a_in.speedMps, 0.0f, 14.0f);
			const float dt = (std::isfinite(a_in.discreteDtSec) && a_in.discreteDtSec > 0.0f)
				? std::clamp(a_in.discreteDtSec, 0.0f, 0.05f)
				: 0.0f;
			auto eulerScale = [dt](float a_c) noexcept {
				return std::max(0.5f, 1.0f - 0.5f * a_c * dt);
			};
			if (a_in.combatStrafeMode) {
				const float crispDrag = std::max(2.6f, a_in.stopDragRate);
				const float crispLin = std::max(6.8f, a_in.stopLinearDecelMps2);
				if (a_in.isCrouching || v <= kStrafeCrispSpeedMps) {
					return ComputeSegmentStopTimeSec(v, kStopSnapSpeedMps, crispDrag, crispLin) * eulerScale(crispDrag);
				}
				const float hiDrag = std::max(0.0f, a_in.stopDragRate) + 0.3f;
				const float hiLin = std::max(0.5f, a_in.stopLinearDecelMps2) + 0.8f;
				return ComputeSegmentStopTimeSec(v, kStrafeCrispSpeedMps, hiDrag, hiLin) * eulerScale(hiDrag) +
				       ComputeSegmentStopTimeSec(kStrafeCrispSpeedMps, kStopSnapSpeedMps, crispDrag, crispLin) * eulerScale(crispDrag);
			}
			const float effScale = std::isfinite(a_in.speedScale)
				? std::clamp(a_in.speedScale, 0.0f, 2.25f)
				: 1.0f;
			const float accelScale = std::clamp(effScale, 0.55f, 1.65f);
			const float c = std::max(0.0f, a_in.stopDragRate);
			const float a0 = std::max(0.5f, a_in.stopLinearDecelMps2) * accelScale;
			return ComputeSegmentStopTimeSec(v, kStopSnapSpeedMps, c, a0) * eulerScale(c);
		}

		// Predicts exact remaining physical stopping distance (m) matching SmoothMover::Step / StepStrafe.
		[[nodiscard]] static float PredictRemainingStopDistM(const StopBrakingParams& a_in) noexcept
		{
			if (!std::isfinite(a_in.speedMps) || a_in.speedMps <= kStopSnapSpeedMps) {
				return 0.0f;
			}
			const float v = std::clamp(a_in.speedMps, 0.0f, 14.0f);
			const float dt = (std::isfinite(a_in.discreteDtSec) && a_in.discreteDtSec > 0.0f)
				? std::clamp(a_in.discreteDtSec, 0.0f, 0.05f)
				: 0.0f;
			auto eulerScale = [dt](float a_c) noexcept {
				return std::max(0.5f, 1.0f - 0.5f * a_c * dt);
			};
			float dist = 0.0f;
			if (a_in.combatStrafeMode) {
				// Matches SmoothMover::StepStrafe 2-piece braking across 2.35 m/s exactly.
				const float crispDrag = std::max(2.6f, a_in.stopDragRate);
				const float crispLin = std::max(6.8f, a_in.stopLinearDecelMps2);
				if (a_in.isCrouching || v <= kStrafeCrispSpeedMps) {
					dist = ComputeSegmentStopDistM(v, 0.0f, crispDrag, crispLin) * eulerScale(crispDrag);
				} else {
					const float hiDrag = std::max(0.0f, a_in.stopDragRate) + 0.3f;
					const float hiLin = std::max(0.5f, a_in.stopLinearDecelMps2) + 0.8f;
					dist = ComputeSegmentStopDistM(v, kStrafeCrispSpeedMps, hiDrag, hiLin) * eulerScale(hiDrag) +
					       ComputeSegmentStopDistM(kStrafeCrispSpeedMps, 0.0f, crispDrag, crispLin) * eulerScale(crispDrag);
				}
			} else {
				// Matches SmoothMover::Step lines 265 & 297 exactly.
				const float effScale = std::isfinite(a_in.speedScale)
					? std::clamp(a_in.speedScale, 0.0f, 2.25f)
					: 1.0f;
				const float accelScale = std::clamp(effScale, 0.55f, 1.65f);
				const float c = std::max(0.0f, a_in.stopDragRate);
				const float a0 = std::max(0.5f, a_in.stopLinearDecelMps2) * accelScale;
				dist = ComputeSegmentStopDistM(v, 0.0f, c, a0) * eulerScale(c);
			}
			const float dtComp = 0.5f * v * dt;
			return std::max(0.0f, dist - dtComp);
		}

		// Adjusts a candidate Stop clip's entry frame window [a_ioStart, a_ioEnd) around the frame whose
		// authored remaining stopping distance matches a_predictedStopDistM, while keeping a full stride
		// cycle (~12-16 frames) open so MotionMatcher still picks the exact matching L/R foot phase.
		static void AdjustStopEntryWindowForDistance(
			const MotionDatabase& a_db,
			const ClipEntry&      a_clip,
			float                 a_predictedStopDistM,
			std::uint32_t         a_settleFrame,
			std::uint32_t&        a_ioStart,
			std::uint32_t&        a_ioEnd) noexcept
		{
			if (!a_clip.isStop || a_clip.isMicroStep || a_clip.stopZeroSpeedFrame == 0u ||
			    a_clip.frameCount < 4u || a_clip.fps <= 0.0f ||
			    !std::isfinite(a_predictedStopDistM) || a_predictedStopDistM < 0.0f ||
			    a_db.frameRemainingStopDistM.size() < a_clip.startFrameIndex + a_clip.frameCount) {
				return;
			}
			const std::uint32_t zeroF = std::min<std::uint32_t>(a_clip.stopZeroSpeedFrame, a_clip.frameCount - 1u);
			const std::uint32_t maxEndCap = std::min<std::uint32_t>(
				a_clip.frameCount,
				std::min<std::uint32_t>(zeroF + 1u, std::max<std::uint32_t>(1u, a_settleFrame)));
			if (maxEndCap <= 1u) {
				return;
			}

			const float matchTimeSec = a_db.FindStopTimeForRemainingDist(a_clip, a_predictedStopDistM, 0.0f);
			const std::uint32_t matchF = std::min<std::uint32_t>(
				static_cast<std::uint32_t>(std::lround(matchTimeSec * a_clip.fps)),
				zeroF);
			const float* const rem = a_db.frameRemainingStopDistM.data() + a_clip.startFrameIndex;

			// 1. If the baked window ends BEFORE the clip slows down to a_predictedStopDistM
			//    (e.g. Sprint_Stop_F baked [13,22) still has 1.89 m left while Responsive sprint stops in 1.01 m),
			//    extend a_ioEnd past matchF (never past stopZeroSpeedFrame) so MotionMatcher can enter at the
			//    matching remaining distance + foot phase without slipping into static post-zero frames.
			const std::uint32_t curLast = (a_ioEnd > 0u) ? std::min<std::uint32_t>(a_ioEnd - 1u, a_clip.frameCount - 1u) : 0u;
			if (rem[curLast] > a_predictedStopDistM + 0.12f && matchF >= a_ioEnd) {
				const std::uint32_t targetEnd = std::min<std::uint32_t>(maxEndCap, matchF + 4u);
				a_ioEnd = std::max<std::uint32_t>(a_ioEnd, targetEnd);
			}

			// 2. If the start of the window has vastly more authored distance than the capsule will travel
			//    (e.g. Responsive ~0.41 m or short-tap ~0.08 m stop entering a cruise prefix), trim the
			//    earliest cruise frames while preserving enough pre-matchF phase frames (5 for jog/sprint
			//    stops so MotionMatcher always matches the exact live foot phase without opposite-leg
			//    crossfades, 2-3 for short < 0.25 m stops so taps never enter 3x too early).
			const float startTrimThresh = (a_predictedStopDistM < 0.20f)
				? std::max(0.14f, a_predictedStopDistM * 1.85f + 0.08f)
				: std::max(0.38f, a_predictedStopDistM * 1.85f + 0.16f);
			const std::uint32_t backMargin = (a_predictedStopDistM < 0.12f)
				? 2u
				: ((a_predictedStopDistM < 0.25f) ? 3u : 5u);
			if (a_ioStart < matchF && rem[a_ioStart] > startTrimThresh) {
				const std::uint32_t trimmedStart = (matchF > backMargin) ? (matchF - backMargin) : 0u;
				if (trimmedStart > a_ioStart) {
					a_ioStart = std::min<std::uint32_t>(trimmedStart, (a_ioEnd > 1u) ? (a_ioEnd - 1u) : 0u);
				}
			}

			// 3. Conversely, if the baked window extends well past matchF into tiny-distance tail frames
			//    (< 55% of predicted stopping distance), trim a_ioEnd near matchF + 4 while preserving at
			//    least 10 frames for L/R foot-phase selection so stops never enter too late and stall.
			const std::uint32_t curLast2 = (a_ioEnd > 0u) ? std::min<std::uint32_t>(a_ioEnd - 1u, a_clip.frameCount - 1u) : 0u;
			if (a_predictedStopDistM >= 0.18f && a_ioEnd > matchF + 5u && rem[curLast2] < a_predictedStopDistM * 0.55f) {
				const std::uint32_t minEndForPhase = std::min<std::uint32_t>(maxEndCap, a_ioStart + 10u);
				const std::uint32_t desiredEnd = std::max<std::uint32_t>(minEndForPhase, std::min<std::uint32_t>(maxEndCap, matchF + 4u));
				if (desiredEnd < a_ioEnd) {
					a_ioEnd = desiredEnd;
				}
			}

			// Ensure valid non-empty window [a_ioStart, a_ioEnd).
			if (a_ioStart >= a_clip.frameCount) {
				a_ioStart = a_clip.frameCount - 1u;
			}
			if (a_ioEnd <= a_ioStart) {
				a_ioEnd = std::min<std::uint32_t>(a_clip.frameCount, a_ioStart + 1u);
			}
		}

		// Monotonic, constant-rate time-to-stop cursor warping for an active primary Stop clip:
		//   - Braking phase (localTime < stopZeroSpeedFrame/fps, speed > snap):
		//       tracks the exact ODE time-to-stop invariant `T_clip / T_phys` where T_clip is
		//       remaining clip time to stopZeroSpeedFrame and T_phys is SmoothMover's closed-form
		//       remaining braking time. Unlike differentiating the nonlinear mocap root-speed tail,
		//       T_clip / T_phys stays rock-steady from entry to 0.0 m/s with ZERO slow-motion early
		//       freeze (minRate >= 0.88x) and ZERO mid-stop rate oscillation.
		//   - Just-stopped catch-up (speed <= snap, localTime < stopZeroSpeedFrame/fps):
		//       briskly finishes the braking stride into stopZeroSpeedFrame without sliding in place.
		//   - Settle phase (localTime >= stopZeroSpeedFrame/fps):
		//       plays the trailing-foot gather smoothly at ~1.04-1.22x (never drags in slow-mo).
		[[nodiscard]] static StopDistanceCursorOutput ComputeCursorPlayRate(
			const MotionDatabase& a_db,
			const ClipEntry&      a_clip,
			float                 a_localTimeSec,
			float                 a_dt,
			float                 a_actualSpeedMps,
			float                 a_predictedRemainingDistM,
			float                 a_speedScale = 1.0f,
			bool                  a_crispStops = false,
			bool                  a_combatMode = false,
			float                 a_predictedRemainingTimeSec = -1.0f) noexcept
		{
			StopDistanceCursorOutput out{};
			const float scale = std::isfinite(a_speedScale) ? std::clamp(a_speedScale, 0.50f, 2.00f) : 1.0f;
			const float settleScale = std::clamp(scale, 0.85f, 1.20f);
			const float settleRate = a_crispStops
				? std::clamp(1.08f * settleScale, 0.98f, 1.22f)
				: std::clamp(1.02f * settleScale, 0.92f, 1.14f);

			if (!a_clip.isStop || a_clip.isMicroStep || a_clip.stopZeroSpeedFrame == 0u ||
			    a_clip.frameCount < 4u || a_clip.fps <= 0.0f ||
			    a_db.frameRemainingStopDistM.size() < a_clip.startFrameIndex + a_clip.frameCount) {
				out.playRate = settleRate;
				out.targetTimeSec = a_localTimeSec;
				return out;
			}

			const std::uint32_t zeroF = std::min<std::uint32_t>(a_clip.stopZeroSpeedFrame, a_clip.frameCount - 1u);
			const float zeroTimeSec = static_cast<float>(zeroF) / a_clip.fps;
			const float curTime = std::max(0.0f, a_localTimeSec);
			const float dt = std::clamp(a_dt, 0.004f, 0.050f);
			out.clipRemainingDistM = a_db.SampleRemainingStopDistM(a_clip, curTime);

			// Regime C: already past braking zero-speed -> brisk trailing-foot settle into Idle.
			if (curTime >= zeroTimeSec - 1e-4f) {
				out.playRate = settleRate;
				out.targetTimeSec = curTime + settleRate * dt;
				out.inBrakingPhase = false;
				return out;
			}

			out.inBrakingPhase = true;
			// Run and sprint stops already swing at 5.5 to 6.2 m/s. Limit their playback
			// rate more tightly than walk and crouch stops during the crossfade.
			const float minRate = std::clamp((a_combatMode ? 0.86f : 0.88f) * std::min(1.0f, scale), 0.72f, 0.90f);
			const bool highSpeedStop = (a_clip.gait == ClipGait::kRunStop || a_clip.gait == ClipGait::kSprint);
			// A walk stop also handles short jog brakes. Only the latter
			// needs the higher rate to catch up to a fast-moving capsule.
			const bool slowWalk = !a_combatMode && a_clip.gait == ClipGait::kWalk &&
				a_actualSpeedMps <= (Movement::kWalkSpeedMps + 0.15f) * scale;
			const float baseMaxRate = highSpeedStop
				? (a_crispStops ? 1.18f : 1.15f)
				: (a_crispStops && !slowWalk ? 1.32f : 1.20f);
			const float maxRate = std::clamp(baseMaxRate * std::max(1.0f, scale), 1.15f, 1.75f);

			const float remClipTime = std::max(0.0f, zeroTimeSec - curTime);
			const float spd = std::isfinite(a_actualSpeedMps) ? std::max(0.0f, a_actualSpeedMps) : 0.0f;
			const float remDist = std::isfinite(a_predictedRemainingDistM) ? std::max(0.0f, a_predictedRemainingDistM) : 0.0f;
			const float remPhysTime = (std::isfinite(a_predictedRemainingTimeSec) && a_predictedRemainingTimeSec >= 0.0f)
				? a_predictedRemainingTimeSec
				: ((spd > kStopSnapSpeedMps && remDist > 1e-4f) ? (2.0f * remDist / spd) : 0.0f);

			// Regime B: capsule already hit 0 m/s (or wall-stopped) before clip reached stopZeroSpeedFrame.
			if (spd <= kStopSnapSpeedMps || remPhysTime <= 0.012f) {
				const float finishRate = std::clamp(remClipTime / std::max(dt, 0.075f), settleRate, maxRate);
				out.playRate = finishRate;
				out.targetTimeSec = std::min(zeroTimeSec, curTime + finishRate * dt);
				return out;
			}

			// Regime A: exact time-to-stop invariant (T_clip / T_phys) with smooth tail damping (< 65 ms)
			// so the final 3 frames before 0 m/s glide cleanly into stopZeroSpeedFrame with zero 0/0 jitter.
			float targetRate = settleRate;
			if (remPhysTime >= 0.065f) {
				targetRate = remClipTime / remPhysTime;
			} else {
				const float blend = std::clamp(remPhysTime / 0.065f, 0.0f, 1.0f);
				const float ratioRate = remClipTime / std::max(remPhysTime, 0.045f);
				const float tailRate = std::max(settleRate, remClipTime / 0.075f);
				targetRate = tailRate + (ratioRate - tailRate) * blend;
			}
			out.playRate = std::clamp(targetRate, minRate, maxRate);
			out.targetTimeSec = std::min(zeroTimeSec, curTime + out.playRate * dt);
			return out;
		}
	};
}
