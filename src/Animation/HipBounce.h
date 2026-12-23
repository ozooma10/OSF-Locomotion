#pragma once

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// Starfield animated its armed upper bodies for its own hip travel, which is often half of ours. Carried on
	// our hips, arms it holds still bob with every step. This brings the high points of our stride down until
	// both hips travel alike. The low points stay, because the planted leg is nearly straight there.
	class HipBounce
	{
	public:
		void Reset() noexcept { *this = {}; }

		// Returns how far to move our hips, in metres. Never positive.
		[[nodiscard]] float Update(float hipZ, float starfieldHipZ, bool wanted, float deltaTime) noexcept
		{
			if (!std::isfinite(hipZ) || !std::isfinite(starfieldHipZ)) {
				Reset();
				return 0.0f;
			}
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			if (!m_tracking) {
				m_ours.mean = hipZ;
				m_starfield.mean = starfieldHipZ;
				m_tracking = true;
			}
			const float alpha = Math::ExpAlpha(dt, kTravelHalfLifeSec);
			m_ours.Track(hipZ, alpha);
			m_starfield.Track(starfieldHipZ, alpha);
			m_weight += ((wanted ? 1.0f : 0.0f) - m_weight) * Math::ExpAlpha(dt, kFadeHalfLifeSec);

			// The noise floor leaves breathing and other small movement alone.
			const float share = std::sqrt((m_starfield.variance + kNoiseVariance) / (m_ours.variance + kNoiseVariance));
			const float low = m_ours.mean - std::sqrt(2.0f * m_ours.variance);
			const float excess = (hipZ - low) * (1.0f - std::clamp(share, kMinShare, 1.0f));
			return -std::clamp(excess, 0.0f, kMaxDropM) * m_weight;
		}

	private:
		static constexpr float kTravelHalfLifeSec = 0.28f;  // About one step of a walk.
		static constexpr float kFadeHalfLifeSec = 0.08f;
		static constexpr float kNoiseVariance = 0.004f * 0.004f;
		static constexpr float kMinShare = 0.35f;
		static constexpr float kMaxDropM = 0.06f;

		// Exponentially weighted mean and variance. A sine reaches sqrt(2 * variance) either side of its mean.
		struct Travel
		{
			float mean = 0.0f;
			float variance = 0.0f;

			void Track(float z, float alpha) noexcept
			{
				const float offset = z - mean;
				const float step = offset * alpha;
				mean += step;
				variance = (1.0f - alpha) * (variance + offset * step);
			}
		};

		Travel m_ours{};
		Travel m_starfield{};
		float  m_weight = 0.0f;
		bool   m_tracking = false;
	};
}
