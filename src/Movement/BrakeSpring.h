#pragma once

#include "Movement/DirectionalMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Movement
{
	// A critically damped speed spring follows a linear ramp to zero. Leading
	// the ramp by one time constant compensates half the smoothing delay.
	// Integrate remaining distance analytically so even uneven frames land at
	// the same point, and trajectory snapshots need no extra simulation.
	struct BrakeSpring
	{
		float decel = 0.0f;
		float tau = 0.0f;
		float rampEnd = 0.0f;
		float elapsed = 0.0f;

		// A sprint reversal already has longitudinal acceleration on release.
		// The approach is braking hard. On push-off the new stride still
		// carries momentum before the trailing foot catches up.
		enum class Phase { kCruise, kApproach, kPushOff };

		[[nodiscard]] static BrakeSpring Begin(
			float speed,
			float scale,
			float smoothingSec,
			float jogSpeedMps = kJogSpeedMps,
			float sprintSpeedMps = kSprintSpeedMps,
			float braking = 1.0f,
			float distanceScale = 1.0f,
			Phase phase = Phase::kCruise) noexcept
		{
			if (!(speed > 0.0f && scale > 0.0f && smoothingSec > 0.0f)) return {};
			// Mover is still braking from a sprint across a brief key gap.
			// Keep that momentum available to the incoming turn.
			const float jogRef = std::max(1.0f, jogSpeedMps) * scale;
			const float sprintSpan = std::max(0.5f, sprintSpeedMps - jogSpeedMps) * scale;
			const float extra = std::max(0.0f, speed - jogRef);
			const float sprint = std::min(1.0f, extra / sprintSpan);
			float deceleration = std::lerp(3.5f * scale + 1.54f * speed, 4.9f * scale + 0.85f * speed, sprint);
			float smoothing = std::lerp(0.5f * smoothingSec, 0.082f, sprint);
			if (phase == Phase::kApproach) {
				deceleration = 14.0f * scale;
				smoothing = 0.012f;
			} else if (phase == Phase::kPushOff) {
				deceleration = 2.4f * scale + 1.18f * speed;
				smoothing = 0.10f;
			}
			const float a = braking * deceleration;
			const float t = std::min(smoothing, 0.35f * speed / a);
			// Stretch time without changing entry speed. The integral scales with it.
			return { a / distanceScale, t * distanceScale, (speed / a - t) * distanceScale, 0.0f };
		}

		[[nodiscard]] float TimeLeft() const noexcept
		{
			return std::max(0.0f, rampEnd + 4.0f * tau - elapsed);
		}

		[[nodiscard]] float DistanceLeft() const noexcept
		{
			if (tau <= 0.0f || TimeLeft() <= 0.0f) return 0.0f;
			const float u = elapsed / tau;
			const float r = (rampEnd - elapsed) / tau;
			// Integrals of the ramp response and exponential tail in units of
			// decel * tau^2. Trim the last ~3 mm at four time constants.
			const float dist = r >= 0.0f ? 0.5f * r * r + 2.0f * r + 3.0f : (3.0f - r) * std::exp(r);
			const float tail = 0.018315639f * (7.0f - std::exp(-rampEnd / tau));
			return decel * tau * tau * std::max(0.0f, dist - std::exp(-u) - tail);
		}

		[[nodiscard]] float Advance(float dt) noexcept
		{
			const float before = DistanceLeft();
			elapsed += dt;
			return (before - DistanceLeft()) / dt;
		}
	};
}
