#pragma once

// Where a body goes in the next moments. SaberAssist plans it, and the legs under a cut step along it.

#include "Math/Vec2.h"

#include <algorithm>
#include <cstdint>

namespace OSF::Locomotion::Movement
{
	// The smoothest way to a place at a set moment, without acceleration left there.
	struct StepPath
	{
		struct State
		{
			Math::Vec2 at, velocity, acceleration;
		};

		State      from{};
		Math::Vec2 to{};
		Math::Vec2 velocity{};  // At the end, and from then on.
		float      sec = 0.0f;

		[[nodiscard]] State After(float passed) const noexcept
		{
			if (passed >= sec) return { to + velocity * (passed - sec), velocity, {} };
			const float s = std::max(passed, 0.0f) / sec, t = sec;
			const auto  way = to - from.at, v = from.velocity, w = velocity, a = from.acceleration;
			const auto  c3 = way * 10.0f - (v * 6.0f + w * 4.0f) * t - a * (1.5f * t * t);
			const auto  c4 = way * -15.0f + (v * 8.0f + w * 7.0f) * t + a * (1.5f * t * t);
			const auto  c5 = way * 6.0f - (v + w) * (3.0f * t) - a * (0.5f * t * t);
			return {
				from.at + v * (t * s) + a * (0.5f * t * t * s * s) + (c3 + (c4 + c5 * s) * s) * (s * s * s),
				v + a * (t * s) + (c3 * 3.0f + (c4 * 4.0f + c5 * (5.0f * s)) * s) * (s * s / t),
				a + (c3 * 6.0f + (c4 * 12.0f + c5 * (20.0f * s)) * s) * (s / (t * t)),
			};
		}
	};

	// What the legs have to know about a steered cut. All times are from now.
	struct CutSteps
	{
		std::uint32_t cut = 0;         // Another number means another cut.
		bool          plants = false;  // The body comes to a stand at the end of `way`, where it faces this way.
		StepPath      way{};
		float         facing = 0.0f;
		float         hitSec = -1.0f;  // Negative once the blade has struck.
		float         nextSec = 0.0f;  // From here on another cut may follow.
		float         endSec = 0.0f;   // Of the clip.
		StepPath      onward{};        // Where the stick leads.
	};
}
