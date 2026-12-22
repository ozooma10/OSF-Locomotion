#pragma once

// Engine-free framerate-independent travel slope & flat-tread stair detector.
// Combines live CastFootIKRay ground normals with a time-decimated rolling capsule Z history
// (0.28 s lookback) so stair detection works identically at 30, 60, 120, 144, and 240+ FPS.

#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Animation
{
	class SlopeEstimator
	{
	public:
		static constexpr std::size_t kHistoryCapacity = 48u;
		static constexpr double      kMinSampleSpacingSec = 0.015;  // >= 47 * 0.015 = 0.705 s span at any FPS
		static constexpr double      kLookbackSec = 0.28;

		void Reset() noexcept
		{
			m_head = 0u;
			m_count = 0u;
			m_smoothedSlopeRad = 0.0f;
			m_slopeState = 0;
		}

		void ClearHistory() noexcept
		{
			m_head = 0u;
			m_count = 0u;
		}

		void PushSample(double nowSec, float capsuleZ) noexcept
		{
			if (m_count > 0u) {
				const std::size_t prevIdx = (m_head + kHistoryCapacity - 1u) % kHistoryCapacity;
				const auto& prevS = m_history[prevIdx];
				const double dt = nowSec - prevS.t;
				if (dt < 0.0 || dt > 0.5 || std::abs(capsuleZ - prevS.z) > 2.5f) {
					m_count = 0u;
					m_head = 0u;
				} else if (dt < kMinSampleSpacingSec) {
					// Time-decimate at > 66 Hz so the ring buffer always covers >= 0.70 s of history.
					return;
				}
			}
			m_history[m_head] = { nowSec, capsuleZ };
			m_head = (m_head + 1u) % kHistoryCapacity;
			if (m_count < kHistoryCapacity) {
				++m_count;
			}
		}

		// Computes Schmitt-trigger filtered travel slope grade (+1 uphill, -1 downhill, 0 flat)
		// from native ground normal AND capsule elevation velocity (catches flat-tread stairs).
		[[nodiscard]] std::int8_t Update(
			double               nowSec,
			float                capsuleZ,
			float                velX,
			float                velY,
			bool                 hasGroundNormal,
			const RigMath::Vec3& groundNormalWorld,
			float                deltaTime,
			bool                 suppressSlope) noexcept
		{
			if (suppressSlope) {
				ClearHistory();
				if (m_smoothedSlopeRad != 0.0f) {
					m_smoothedSlopeRad *= Math::ExpDecay(deltaTime, 0.05f);
					if (std::abs(m_smoothedSlopeRad) < 0.01f) {
						m_smoothedSlopeRad = 0.0f;
					}
				}
				m_slopeState = 0;
				return 0;
			}

			const float spd = Math::FastHypot(velX, velY);
			float rawSlopeRad = 0.0f;
			if (spd > 0.65f) {
				const float dx = velX / spd;
				const float dy = velY / spd;
				float normalSlope = 0.0f;
				if (hasGroundNormal && groundNormalWorld.z > 0.45f &&
				    (std::abs(groundNormalWorld.x) > 1e-6f || std::abs(groundNormalWorld.y) > 1e-6f)) {
					normalSlope = std::atan2(
						-(dx * groundNormalWorld.x + dy * groundNormalWorld.y),
						std::max(0.25f, groundNormalWorld.z));
				}

				float capSlope = 0.0f;
				if (m_count >= 2u) {
					// 0.28 s lookback averages smoothly across individual stair risers/open-tread steps.
					const double targetT = nowSec - kLookbackSec;
					const ZSample* chosen = nullptr;
					const ZSample* oldest = nullptr;
					for (std::size_t age = 0u; age < m_count; ++age) {
						const std::size_t idx = (m_head + kHistoryCapacity - 1u - age) % kHistoryCapacity;
						const auto& oldS = m_history[idx];
						oldest = &oldS;
						if (oldS.t <= targetT) {
							chosen = &oldS;
							break;
						}
					}
					if (!chosen && oldest) {
						const double oldestDt = nowSec - oldest->t;
						if (oldestDt >= 0.14 && oldestDt < 0.65) {
							chosen = oldest;
						}
					}
					if (chosen) {
						const float elDt = static_cast<float>(nowSec - chosen->t);
						if (elDt > 0.10f && elDt < 0.65f) {
							const float dz = capsuleZ - chosen->z;
							if (std::abs(dz) > 1e-5f) {
								capSlope = std::atan2(dz / elDt, spd);
							}
						}
					}
				}

				rawSlopeRad = (std::abs(capSlope) > std::abs(normalSlope) && std::abs(capSlope) > 0.16f)
					? capSlope
					: normalSlope;
				rawSlopeRad = std::clamp(rawSlopeRad, -0.70f, 0.70f);
			}

			// Asymmetric hysteresis smoothing: brisk 0.16 s entry onto stairs/ramps, steadier 0.26 s release.
			if (rawSlopeRad != m_smoothedSlopeRad) {
				const bool decayingOutOfSlope = (m_slopeState != 0) &&
					((m_slopeState > 0 && rawSlopeRad < m_smoothedSlopeRad) ||
					 (m_slopeState < 0 && rawSlopeRad > m_smoothedSlopeRad));
				const float slopeHl = decayingOutOfSlope ? 0.26f : 0.16f;
				m_smoothedSlopeRad += (rawSlopeRad - m_smoothedSlopeRad) * Math::ExpAlpha(deltaTime, slopeHl);
				if (rawSlopeRad == 0.0f && std::abs(m_smoothedSlopeRad) < 1e-5f) {
					m_smoothedSlopeRad = 0.0f;
				}
			}

			if (m_slopeState == 0) {
				if (m_smoothedSlopeRad >= 0.25f) m_slopeState = 1;
				else if (m_smoothedSlopeRad <= -0.25f) m_slopeState = -1;
			} else if (m_slopeState > 0) {
				if (m_smoothedSlopeRad <= 0.15f) m_slopeState = 0;
			} else {
				if (m_smoothedSlopeRad >= -0.15f) m_slopeState = 0;
			}
			return m_slopeState;
		}

		[[nodiscard]] float       SmoothedSlopeRad() const noexcept { return m_smoothedSlopeRad; }

	private:
		struct ZSample
		{
			double t = 0.0;
			float  z = 0.0f;
		};

		std::array<ZSample, kHistoryCapacity> m_history{};
		std::size_t                           m_head = 0u;
		std::size_t                           m_count = 0u;
		float                                 m_smoothedSlopeRad = 0.0f;
		std::int8_t                           m_slopeState = 0;
	};
}
