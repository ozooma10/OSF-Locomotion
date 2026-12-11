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
			_head = 0u;
			_count = 0u;
			_smoothedSlopeRad = 0.0f;
			_slopeState = 0;
		}

		void ClearHistory() noexcept
		{
			_head = 0u;
			_count = 0u;
		}

		void PushSample(double a_nowSec, float a_capsuleZ) noexcept
		{
			if (_count > 0u) {
				const std::size_t prevIdx = (_head + kHistoryCapacity - 1u) % kHistoryCapacity;
				const auto& prevS = _history[prevIdx];
				const double dt = a_nowSec - prevS.t;
				if (dt < 0.0 || dt > 0.5 || std::abs(a_capsuleZ - prevS.z) > 2.5f) {
					_count = 0u;
					_head = 0u;
				} else if (dt < kMinSampleSpacingSec) {
					// Time-decimate at > 66 Hz so the ring buffer always covers >= 0.70 s of history.
					return;
				}
			}
			_history[_head] = { a_nowSec, a_capsuleZ };
			_head = (_head + 1u) % kHistoryCapacity;
			if (_count < kHistoryCapacity) {
				++_count;
			}
		}

		// Computes Schmitt-trigger filtered travel slope grade (+1 uphill, -1 downhill, 0 flat)
		// from native ground normal AND capsule elevation velocity (catches flat-tread stairs).
		[[nodiscard]] std::int8_t Update(
			double               a_nowSec,
			float                a_capsuleZ,
			float                a_velX,
			float                a_velY,
			bool                 a_hasGroundNormal,
			const RigMath::Vec3& a_groundNormalWorld,
			float                a_dt,
			bool                 a_suppressSlope) noexcept
		{
			if (a_suppressSlope) {
				ClearHistory();
				_smoothedSlopeRad *= Math::ExpDecay(a_dt, 0.05f);
				if (std::abs(_smoothedSlopeRad) < 0.01f) {
					_smoothedSlopeRad = 0.0f;
				}
				_slopeState = 0;
				return 0;
			}

			const float spd = Math::FastHypot(a_velX, a_velY);
			float rawSlopeRad = 0.0f;
			if (spd > 0.65f) {
				const float dx = a_velX / spd;
				const float dy = a_velY / spd;
				float normalSlope = 0.0f;
				if (a_hasGroundNormal && a_groundNormalWorld.z > 0.45f) {
					normalSlope = std::atan2(
						-(dx * a_groundNormalWorld.x + dy * a_groundNormalWorld.y),
						std::max(0.25f, a_groundNormalWorld.z));
				}

				float capSlope = 0.0f;
				if (_count >= 2u) {
					// 0.28 s lookback averages smoothly across individual stair risers/open-tread steps.
					const double targetT = a_nowSec - kLookbackSec;
					const ZSample* chosen = nullptr;
					const ZSample* oldest = nullptr;
					for (std::size_t age = 0u; age < _count; ++age) {
						const std::size_t idx = (_head + kHistoryCapacity - 1u - age) % kHistoryCapacity;
						const auto& oldS = _history[idx];
						oldest = &oldS;
						if (oldS.t <= targetT) {
							chosen = &oldS;
							break;
						}
					}
					if (!chosen && oldest) {
						const double oldestDt = a_nowSec - oldest->t;
						if (oldestDt >= 0.14 && oldestDt < 0.65) {
							chosen = oldest;
						}
					}
					if (chosen) {
						const float elDt = static_cast<float>(a_nowSec - chosen->t);
						if (elDt > 0.10f && elDt < 0.65f) {
							const float vz = (a_capsuleZ - chosen->z) / elDt;
							capSlope = std::atan2(vz, spd);
						}
					}
				}

				rawSlopeRad = (std::abs(capSlope) > std::abs(normalSlope) && std::abs(capSlope) > 0.16f)
					? capSlope
					: normalSlope;
				rawSlopeRad = std::clamp(rawSlopeRad, -0.70f, 0.70f);
			}

			// Asymmetric hysteresis smoothing: brisk 0.16 s entry onto stairs/ramps, steadier 0.26 s release.
			const bool decayingOutOfSlope = (_slopeState != 0) &&
				((_slopeState > 0 && rawSlopeRad < _smoothedSlopeRad) ||
				 (_slopeState < 0 && rawSlopeRad > _smoothedSlopeRad));
			const float slopeHl = decayingOutOfSlope ? 0.26f : 0.16f;
			_smoothedSlopeRad += (rawSlopeRad - _smoothedSlopeRad) * Math::ExpAlpha(a_dt, slopeHl);

			if (_slopeState == 0) {
				if (_smoothedSlopeRad >= 0.25f) _slopeState = 1;
				else if (_smoothedSlopeRad <= -0.25f) _slopeState = -1;
			} else if (_slopeState > 0) {
				if (_smoothedSlopeRad <= 0.15f) _slopeState = 0;
			} else {
				if (_smoothedSlopeRad >= -0.15f) _slopeState = 0;
			}
			return _slopeState;
		}

		[[nodiscard]] float       SmoothedSlopeRad() const noexcept { return _smoothedSlopeRad; }
		[[nodiscard]] std::int8_t SlopeState() const noexcept { return _slopeState; }
		[[nodiscard]] std::size_t SampleCount() const noexcept { return _count; }

	private:
		struct ZSample
		{
			double t = 0.0;
			float  z = 0.0f;
		};

		std::array<ZSample, kHistoryCapacity> _history{};
		std::size_t                           _head = 0u;
		std::size_t                           _count = 0u;
		float                                 _smoothedSlopeRad = 0.0f;
		std::int8_t                           _slopeState = 0;
	};
}
