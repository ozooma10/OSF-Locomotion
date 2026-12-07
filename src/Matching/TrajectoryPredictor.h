#pragma once

// Engine-free rolling capsule history & future trajectory predictor in Starfield RH Z-up space.
// Starfield heading H: forward = (sin H, cos H), right = (cos H, -sin H).
// World delta (dx, dy) -> actor-local: lx = dx*cosH - dy*sinH, ly = dx*sinH + dy*cosH.

#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Matching
{
	inline constexpr float kTrajOffsetsSec[kMmdbTrajSamples] = { -0.2f, 0.2f, 0.4f, 0.6f };

	struct QueryFeatures
	{
		float lFootLocal[3]{};
		float rFootLocal[3]{};
		float lFootVel[3]{};
		float rFootVel[3]{};
		float hipsVel[3]{};
		float trajPosXY[kMmdbTrajSamples][2]{};
		float trajDirXY[kMmdbTrajSamples][2]{};
		float smoothedSpeedXY = 0.0f;
		float desiredSpeedXY = 0.0f;
	};

	class TrajectoryPredictor
	{
	public:
		// Tuned from live Starfield 1.16.244 telemetry (jog ~5.2 m/s, walk ~1.8 m/s, sprint ~7.0 m/s).
		struct Config
		{
			float walkSpeedMps = 1.85f;
			float jogSpeedMps = 5.15f;
			float sprintSpeedMps = 7.00f;
			float accelHalfLifeSec = 0.08f;
			float decelHalfLifeSec = 0.12f;
			float velWindowSec = 0.08f;  // smooths frame-pacing / Havok tick jitter
		};

		void Reset() noexcept
		{
			_count = 0;
			_head = 0;
			_velX = 0.0f;
			_velY = 0.0f;
			_speedXY = 0.0f;
		}

		// Record current frame's capsule world position & heading, and build actor-local trajectory.
		void UpdateAndPredict(
			double         a_timeSec,
			float          a_capX,
			float          a_capY,
			float          a_headingRad,
			float          a_camYawRad,
			float          a_moveX,
			float          a_moveY,
			bool           a_sprintHeld,
			bool           a_walkMode,
			QueryFeatures& a_ioQuery,
			const Config&  a_cfg = {}) noexcept
		{
			// Reset history on large time jump or teleport.
			if (_count > 0) {
				const auto& prev = At(0);
				const double dt = a_timeSec - prev.t;
				const float  dist = std::hypot(a_capX - prev.x, a_capY - prev.y);
				if (dt < -0.05 || dt > 1.0 || dist > 2.5f) {
					Reset();
				}
			}

			Push({ a_timeSec, a_capX, a_capY, a_headingRad });

			// Compute jitter-free velocity over a rolling ~80ms window.
			Sample pastVel = SamplePast(a_timeSec - a_cfg.velWindowSec);
			const double velDt = a_timeSec - pastVel.t;
			if (velDt > 0.01) {
				_velX = static_cast<float>((a_capX - pastVel.x) / velDt);
				_velY = static_cast<float>((a_capY - pastVel.y) / velDt);
				_speedXY = std::hypot(_velX, _velY);
			} else {
				_velX = 0.0f;
				_velY = 0.0f;
				_speedXY = 0.0f;
			}

			const float cosH = std::cos(a_headingRad);
			const float sinH = std::sin(a_headingRad);
			const auto  worldDeltaToLocal = [cosH, sinH](float dx, float dy, float& outX, float& outY) noexcept {
				outX = dx * cosH - dy * sinH;
				outY = dx * sinH + dy * cosH;
			};

			// 1. Past trajectory point (-0.2s) from recorded capsule history.
			const Sample past02 = SamplePast(a_timeSec + kTrajOffsetsSec[0]);
			worldDeltaToLocal(past02.x - a_capX, past02.y - a_capY,
				a_ioQuery.trajPosXY[0][0], a_ioQuery.trajPosXY[0][1]);
			{
				const float pFwdX = std::sin(past02.heading);
				const float pFwdY = std::cos(past02.heading);
				worldDeltaToLocal(pFwdX, pFwdY, a_ioQuery.trajDirXY[0][0], a_ioQuery.trajDirXY[0][1]);
			}

			// 2. Desired world velocity from live input + camera yaw.
			const float mag = std::min(1.0f, std::hypot(a_moveX, a_moveY));
			float targetSpeed = 0.0f;
			if (mag > 0.08f) {
				const float maxSpd = a_sprintHeld ? a_cfg.sprintSpeedMps :
				                     (a_walkMode ? a_cfg.walkSpeedMps : a_cfg.jogSpeedMps);
				targetSpeed = maxSpd * mag;
			}
			const float cosC = std::cos(a_camYawRad);
			const float sinC = std::sin(a_camYawRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			if (mag > 0.08f) {
				const float nx = a_moveX / mag;
				const float ny = a_moveY / mag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
			}
			const float desVelX = desDirX * targetSpeed;
			const float desVelY = desDirY * targetSpeed;

			// 3. Simulate future trajectory (+0.2s, +0.4s, +0.6s) at 60 Hz substeps.
			constexpr float kStep = 1.0f / 60.0f;
			constexpr float kLn2 = 0.69314718f;
			const bool      accelerating = targetSpeed >= _speedXY - 0.1f;
			const float     halfLife = accelerating ? a_cfg.accelHalfLifeSec : a_cfg.decelHalfLifeSec;
			const float     alpha = 1.0f - std::exp(-kLn2 * kStep / std::max(halfLife, 0.01f));

			float simX = a_capX;
			float simY = a_capY;
			float simVx = _velX;
			float simVy = _velY;
			float simFwdX = std::sin(a_headingRad);
			float simFwdY = std::cos(a_headingRad);

			float simT = 0.0f;
			for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
				const float targetT = kTrajOffsetsSec[s];
				while (simT + 1e-4f < targetT) {
					const float dt = std::min(kStep, targetT - simT);
					const float a = (dt == kStep) ? alpha : (1.0f - std::exp(-kLn2 * dt / std::max(halfLife, 0.01f)));
					simVx += (desVelX - simVx) * a;
					simVy += (desVelY - simVy) * a;
					simX += simVx * dt;
					simY += simVy * dt;
					const float sp = std::hypot(simVx, simVy);
					if (targetSpeed > 0.25f) {
						// Predict directional facing toward desired/travel vector.
						const float fx = sp > 0.5f ? (simVx / sp) : desDirX;
						const float fy = sp > 0.5f ? (simVy / sp) : desDirY;
						const float fa = 1.0f - std::exp(-kLn2 * dt / 0.09f);
						simFwdX += (fx - simFwdX) * fa;
						simFwdY += (fy - simFwdY) * fa;
						const float fn = std::hypot(simFwdX, simFwdY);
						if (fn > 1e-4f) {
							simFwdX /= fn;
							simFwdY /= fn;
						}
					}
					simT += dt;
				}
				worldDeltaToLocal(simX - a_capX, simY - a_capY,
					a_ioQuery.trajPosXY[s][0], a_ioQuery.trajPosXY[s][1]);
				worldDeltaToLocal(simFwdX, simFwdY,
					a_ioQuery.trajDirXY[s][0], a_ioQuery.trajDirXY[s][1]);
			}

			a_ioQuery.smoothedSpeedXY = _speedXY;
			a_ioQuery.desiredSpeedXY = targetSpeed;
		}

		[[nodiscard]] float SmoothedVelX() const noexcept { return _velX; }
		[[nodiscard]] float SmoothedVelY() const noexcept { return _velY; }
		[[nodiscard]] float SmoothedSpeedXY() const noexcept { return _speedXY; }

	private:
		struct Sample
		{
			double t = 0.0;
			float  x = 0.0f;
			float  y = 0.0f;
			float  heading = 0.0f;
		};

		static constexpr std::size_t kCapacity = 128;

		void Push(const Sample& a_s) noexcept
		{
			_ring[_head] = a_s;
			_head = (_head + 1) % kCapacity;
			if (_count < kCapacity) ++_count;
		}

		// Index 0 = most recent, _count - 1 = oldest.
		[[nodiscard]] const Sample& At(std::size_t a_ageIdx) const noexcept
		{
			const std::size_t idx = (_head + kCapacity - 1 - a_ageIdx) % kCapacity;
			return _ring[idx];
		}

		[[nodiscard]] Sample SamplePast(double a_targetTime) const noexcept
		{
			if (_count == 0) return {};
			if (_count == 1 || a_targetTime >= At(0).t) return At(0);
			for (std::size_t i = 1; i < _count; ++i) {
				const auto& older = At(i);
				const auto& newer = At(i - 1);
				if (older.t <= a_targetTime) {
					const double span = newer.t - older.t;
					const float  a = span > 1e-6 ? static_cast<float>((a_targetTime - older.t) / span) : 0.0f;
					// Shortest-arc heading interpolation
					float dh = newer.heading - older.heading;
					constexpr float kPi = 3.14159265f;
					constexpr float kTwoPi = 6.28318530f;
					while (dh > kPi) dh -= kTwoPi;
					while (dh < -kPi) dh += kTwoPi;
					return {
						a_targetTime,
						older.x + (newer.x - older.x) * a,
						older.y + (newer.y - older.y) * a,
						older.heading + dh * a,
					};
				}
			}
			return At(_count - 1);
		}

		std::array<Sample, kCapacity> _ring{};
		std::size_t                   _head = 0;
		std::size_t                   _count = 0;
		float                         _velX = 0.0f;
		float                         _velY = 0.0f;
		float                         _speedXY = 0.0f;
	};
}
