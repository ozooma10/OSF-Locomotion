#pragma once

// Engine-free rolling capsule history & future trajectory predictor in Starfield RH Z-up space.
// Starfield heading H: forward = (sin H, cos H), right = (cos H, -sin H).
// World delta (dx, dy) -> actor-local: lx = dx*cosH - dy*sinH, ly = dx*sinH + dy*cosH.

#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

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
		float smoothedSpeedXY = 0.0f;  // mocap-space speed for database matching
		float actualSpeedXY = 0.0f;    // true physical Starfield capsule speed (m/s)
		float desiredSpeedXY = 0.0f;   // mocap-space desired speed
		float turnAngleRad = 0.0f;     // unsigned angle between live velocity dir and desired move dir [0..pi]
		bool  sustainedCut90 = false;  // true after a deliberate sharp cut is sustained (blocks brief A/D taps & gentle weaves)
		bool  sprintHeld = false;
		bool  walkMode = false;
		bool  isCrouching = false;
		bool  inReversal = false;
		// Hysteresis-filtered terrain slope along travel direction: +1 = uphill, -1 = downhill, 0 = flat.
		std::int8_t slopeState = 0;
		// Committed 180-deg reversal turn sign synced with SmoothMover: -1 = left (_L_), +1 = right (_R_), 0 = auto.
		std::int8_t turnDirHint = 0;
	};

	class TrajectoryPredictor
	{
	public:
		// Matched 1:1 to SmoothMover physical gait speeds (1.70 / 4.25 / 6.35 m/s) and
		// UE 5.8 GASP M_Relaxed mocap speeds (1.65 / 3.75 / 5.85 m/s -> 1.03..1.13x playRate, 1.00x stride).
		struct Config
		{
			float walkSpeedMps = 1.70f;
			float crouchSpeedMps = 2.00f;
			float jogSpeedMps = 4.25f;
			float sprintSpeedMps = 6.35f;
			float walkClipSpeedMps = 1.65f;
			float crouchClipSpeedMps = 1.65f;
			float jogClipSpeedMps = 3.75f;
			float sprintClipSpeedMps = 5.85f;
			float velWindowSec = 0.055f;  // crisp low-lag rolling velocity window on smooth capsule motion

			// Physics parameters synced to SmoothMover::Config (defaults match Responsive preset).
			float accelRate = 5.5f;
			float maxStartAccelMps2 = 9.5f;
			float maxExitAccelMps2 = 11.0f;
			float lateralFrictionRate = 8.5f;
			float maxLateralDecelMps2 = 16.5f;
			float reversalBrakeDecelMps2 = 19.5f;
			float stopDragRate = 1.9f;
			float stopLinearDecelMps2 = 5.0f;
			float brakeTurnRateRadS = 3.6f;
			float exitTurnRateRadS = 7.6f;
			float jogTurnRateRadS = 6.5f;
			float sprintTurnRateRadS = 5.4f;
			float yawGain = 8.5f;
		};

		void Reset() noexcept
		{
			_count = 0;
			_head = 0;
			_velX = 0.0f;
			_velY = 0.0f;
			_speedXY = 0.0f;
			_lastTurnSign = -1.0f;
			_wasReversing = false;
			_sharpCutSinceSec = -1.0;
			_sharpCutSign = 0.0f;
			_sharpCutPeakRad = 0.0f;
		}

		// Record current frame's capsule world position & visual heading (OffsetRootBone world heading),
		// and build actor-local trajectory aligned with UE 5.8 GASP's straight-line Mover dynamics.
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
			const Config&  a_cfg = {},
			bool           a_inReversalHint = false,
			bool           a_isCrouching = false,
			float          a_committedTurnSign = 0.0f) noexcept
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

			// Compute jitter-free physical capsule velocity over a rolling ~80ms window.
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

			// Smoothly scale trajectory positions/speeds into M_Relaxed mocap speed space so
			// releasing Shift while stopping from 6.35 m/s sprint never creates a discontinuous jump
			// and Sprint_Stop_F (5.85 -> 0 m/s) matches 1:1!
			const bool effSprint = a_sprintHeld && !a_isCrouching;
			const float sprintScale = a_cfg.sprintClipSpeedMps / std::max(a_cfg.sprintSpeedMps, 0.1f);
			const float jogScale = a_cfg.jogClipSpeedMps / std::max(a_cfg.jogSpeedMps, 0.1f);
			const float walkScale = a_cfg.walkClipSpeedMps / std::max(a_cfg.walkSpeedMps, 0.1f);
			const float crouchScale = a_cfg.crouchClipSpeedMps / std::max(a_cfg.crouchSpeedMps, 0.1f);
			float mocapScale = jogScale;
			if (a_isCrouching) {
				mocapScale = crouchScale;
			} else if (effSprint) {
				mocapScale = sprintScale;
			} else if (a_walkMode) {
				mocapScale = walkScale;
			} else if (_speedXY > a_cfg.jogSpeedMps) {
				const float tSpr = std::clamp(
					(_speedXY - a_cfg.jogSpeedMps) / std::max(0.25f, a_cfg.sprintSpeedMps - a_cfg.jogSpeedMps),
					0.0f, 1.0f);
				mocapScale = jogScale + (sprintScale - jogScale) * tSpr;
			}

			const float cosH = std::cos(a_headingRad);
			const float sinH = std::sin(a_headingRad);
			const auto  worldDeltaToLocal = [cosH, sinH](float dx, float dy, float& outX, float& outY) noexcept {
				outX = dx * cosH - dy * sinH;
				outY = dx * sinH + dy * cosH;
			};

			// 1. Past trajectory point (-0.2s) from recorded capsule history (in mocap-speed scale).
			const Sample past02 = SamplePast(a_timeSec + kTrajOffsetsSec[0]);
			worldDeltaToLocal(
				(past02.x - a_capX) * mocapScale,
				(past02.y - a_capY) * mocapScale,
				a_ioQuery.trajPosXY[0][0],
				a_ioQuery.trajPosXY[0][1]);
			{
				const float pFwdX = std::sin(past02.heading);
				const float pFwdY = std::cos(past02.heading);
				worldDeltaToLocal(pFwdX, pFwdY, a_ioQuery.trajDirXY[0][0], a_ioQuery.trajDirXY[0][1]);
			}

			// 2. Desired world velocity (mocap-space) from live input + camera yaw.
			const float mag = std::min(1.0f, std::hypot(a_moveX, a_moveY));
			float targetClipSpeed = 0.0f;
			if (mag > 0.08f) {
				const float maxClipSpd = a_isCrouching ? a_cfg.crouchClipSpeedMps :
				                         (effSprint ? a_cfg.sprintClipSpeedMps :
				                         (a_walkMode ? a_cfg.walkClipSpeedMps : a_cfg.jogClipSpeedMps));
				targetClipSpeed = maxClipSpd * mag;
			}
			const float cosC = std::cos(a_camYawRad);
			const float sinC = std::sin(a_camYawRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			float desiredWorldYaw = a_headingRad;
			if (mag > 0.08f) {
				const float nx = a_moveX / mag;
				const float ny = a_moveY / mag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
				desiredWorldYaw = std::atan2(desDirX, desDirY);
			}

			const float curClipSpeed = _speedXY * mocapScale;
			float velDot = 1.0f;
			float turnAngleRad = 0.0f;
			if (_speedXY > 0.45f && mag > 0.08f) {
				velDot = std::clamp((_velX * desDirX + _velY * desDirY) / _speedXY, -1.0f, 1.0f);
				turnAngleRad = std::acos(velDot);
			}
			const float minRevSpd = (a_isCrouching || a_walkMode) ? 1.20f : 2.30f;
			const bool reversingNow = a_inReversalHint || (mag > 0.08f && _speedXY > minRevSpd && velDot < -0.45f);

			constexpr float kPi = 3.14159265358979323846f;
			constexpr float kTwoPi = 6.28318530717958647692f;
			auto wrapPi = [](float a) noexcept {
				float r = std::fmod(a + kPi, kTwoPi);
				if (r < 0.0f) r += kTwoPi;
				return r - kPi;
			};

			if (std::abs(a_committedTurnSign) > 0.5f) {
				// Adopt SmoothMover's exact committed reversal sign directly so Turn_180 clip direction
				// and capsule rotation can NEVER disagree (even after a stale pre-reversal key tap!).
				_lastTurnSign = (a_committedTurnSign >= 0.0f) ? 1.0f : -1.0f;
			} else if (mag > 0.08f) {
				const float initErr = wrapPi(desiredWorldYaw - a_headingRad);
				const bool keepCommittedSign =
					_wasReversing &&
					a_inReversalHint &&
					(initErr * _lastTurnSign < 0.0f) &&
					(std::abs(initErr) > 1.35f);
				if (!keepCommittedSign && std::abs(initErr) > 0.15f && std::abs(initErr) < kPi - 0.12f) {
					_lastTurnSign = (initErr >= 0.0f) ? 1.0f : -1.0f;
				}
			}

			// Track deliberate sharp 90-deg cuts across keyboard (including W->W+D->D overlaps and
			// mouse-assisted turns), stick sweeps, and fast mouse flicks, while keeping smooth curves
			// (<= 240 deg/s S-weaves), 45-deg diagonals, 50ms taps, and 100ms W+D->W+A counter-taps clean:
			//   - Sprint momentum is 50% higher than jog, so cuts >= 62 deg (1.08 rad) enter tracking
			//     (vs >= 80 deg / 1.40 rad in jog/walk).
			//   - Resets only if the player reverses turn sign or straightens out below keepAngle —
			//     turning camera/stick FURTHER in the same direction never cancels an active cut!
			//   - Sharp cuts (>= 78 deg) latch in 65ms (Sprint) / 75ms (Jog/Walk); medium-sharp Sprint
			//     cuts (62..78 deg) require 105ms so brief 100ms W+D->W+A counter-taps never stumble.
			bool sustainedCut90 = false;
			const bool slowGait = a_walkMode || a_isCrouching;
			const float minCutSpeed = slowGait ? 0.85f : 1.0f;
			if (mag > 0.08f && !reversingNow && _speedXY > minCutSpeed) {
				const float velYaw = std::atan2(_velX, _velY);
				const float signedTurnCw = wrapPi(desiredWorldYaw - velYaw);
				const float turnSign = (signedTurnCw >= 0.0f) ? 1.0f : -1.0f;
				const float startAngle = effSprint ? 1.08f : 1.40f;   // 62 deg Sprint, 80 deg Jog/Walk/Crouch
				const float keepAngle = slowGait ? 0.70f : 0.85f;     // 40 deg Walk/Crouch, 49 deg Jog/Sprint
				const float minEntrySpeed = slowGait ? 0.90f : 1.40f;
				if (_sharpCutSinceSec < 0.0) {
					if (_speedXY > minEntrySpeed && turnAngleRad >= startAngle) {
						_sharpCutSinceSec = a_timeSec;
						_sharpCutSign = turnSign;
						_sharpCutPeakRad = turnAngleRad;
					}
				} else {
					if (turnSign != _sharpCutSign || turnAngleRad < keepAngle) {
						_sharpCutSinceSec = -1.0;
						_sharpCutPeakRad = 0.0f;
					} else {
						_sharpCutPeakRad = std::max(_sharpCutPeakRad, turnAngleRad);
						const double reqHoldSec = effSprint
							? ((_sharpCutPeakRad >= 1.36f) ? 0.065 : 0.105)
							: 0.075;
						if ((a_timeSec - _sharpCutSinceSec) >= reqHoldSec) {
							sustainedCut90 = true;
						}
					}
				}
			} else {
				_sharpCutSinceSec = -1.0;
				_sharpCutPeakRad = 0.0f;
			}

			// 3. Simulate future trajectory (+0.2s, +0.4s, +0.6s) at 60 Hz substeps using the EXACT
			//    SmoothMover 2D physics law (scaled into mocap speed space) so predicted starts,
			//    90-deg arcs, 180-deg straight-line reversals, and stops match actual future motion 1:1!
			constexpr float kStep = 1.0f / 60.0f;
			const float     startAccelMps2 = a_cfg.maxStartAccelMps2 * mocapScale;
			const float     exitAccelMps2 = a_cfg.maxExitAccelMps2 * mocapScale;
			const float     latMaxDecelMps2 = a_cfg.maxLateralDecelMps2 * mocapScale;
			const float     revBrakeDecelMps2 = a_cfg.reversalBrakeDecelMps2 * mocapScale;
			const float     stopLinearDecelMps2 = a_cfg.stopLinearDecelMps2 * mocapScale;
			const float     normalTurnRate = effSprint ? a_cfg.sprintTurnRateRadS : a_cfg.jogTurnRateRadS;

			float simX = 0.0f;  // relative to a_capX/Y in mocap-scaled world meters
			float simY = 0.0f;
			float simVx = _velX * mocapScale;
			float simVy = _velY * mocapScale;
			float simHeading = a_headingRad;

			float simT = 0.0f;
			for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
				const float targetT = kTrajOffsetsSec[s];
				while (simT + 1e-4f < targetT) {
					const float dt = std::min(kStep, targetT - simT);
					if (targetClipSpeed <= 0.10f) {
						const float sp = std::hypot(simVx, simVy);
						if (sp > 0.05f) {
							const float decel = sp * a_cfg.stopDragRate + stopLinearDecelMps2;
							const float newSp = std::max(0.0f, sp - decel * dt);
							const float sc = newSp / sp;
							simVx *= sc;
							simVy *= sc;
						} else {
							simVx = 0.0f;
							simVy = 0.0f;
						}
					} else {
						float vFwd = simVx * desDirX + simVy * desDirY;
						float vLatX = simVx - desDirX * vFwd;
						float vLatY = simVy - desDirY * vFwd;
						const float vLatMag = std::hypot(vLatX, vLatY);
						if (vLatMag > 1e-4f) {
							const float expDrop = vLatMag * (1.0f - std::exp(-a_cfg.lateralFrictionRate * dt));
							const float newLat = std::max(0.0f, vLatMag - std::min(expDrop, latMaxDecelMps2 * dt));
							const float sc = newLat / vLatMag;
							vLatX *= sc;
							vLatY *= sc;
						} else {
							vLatX = 0.0f;
							vLatY = 0.0f;
						}
						if (vFwd < -0.05f) {
							const float brakeDecel = revBrakeDecelMps2 + std::max(0.0f, -vFwd - 3.6f * mocapScale) * 1.4f;
							vFwd = std::min(0.0f, vFwd + brakeDecel * dt);
						} else if (vFwd < targetClipSpeed) {
							float rawDv = (targetClipSpeed - vFwd) * (1.0f - std::exp(-a_cfg.accelRate * dt));
							float maxA = (reversingNow || vLatMag > 0.4f) ? exitAccelMps2 : startAccelMps2;
							if (reversingNow) {
								const float absFaceErr = std::abs(wrapPi(desiredWorldYaw - simHeading));
								const float faceAlign = std::clamp(1.0f - (absFaceErr - 0.65f) / 1.40f, 0.22f, 1.0f);
								rawDv *= faceAlign;
								maxA *= faceAlign;
							}
							vFwd = std::min(targetClipSpeed, vFwd + std::min(rawDv, maxA * dt));
						} else if (vFwd > targetClipSpeed) {
							const float decel = (vFwd - targetClipSpeed) * a_cfg.stopDragRate + stopLinearDecelMps2 * 0.7f;
							vFwd = std::max(targetClipSpeed, vFwd - decel * dt);
						}
						simVx = desDirX * vFwd + vLatX;
						simVy = desDirY * vFwd + vLatY;
					}

					simX += simVx * dt;
					simY += simVy * dt;
					if (targetClipSpeed > 0.25f) {
						const float sp = std::hypot(simVx, simVy);
						const float simVelDot = (sp > 0.25f) ? ((simVx * desDirX + simVy * desDirY) / sp) : 1.0f;
						float err = wrapPi(desiredWorldYaw - simHeading);
						if (std::abs(err) > kPi - 0.12f) {
							err = std::copysign(std::abs(err), _lastTurnSign);
						} else if (reversingNow && err * _lastTurnSign < 0.0f && std::abs(err) > 1.35f) {
							err += _lastTurnSign * kTwoPi;
						}
						// Match SmoothMover reversal turn curve:
						// ~3.6 rad/s while braking to apex, ~7.6 rad/s athletic apex pivot, preset rate normal.
						float turnRate = normalTurnRate;
						if (reversingNow) {
							turnRate = (simVelDot < -0.1f && sp > 0.45f * mocapScale)
								? a_cfg.brakeTurnRateRadS
								: a_cfg.exitTurnRateRadS;
						}
						const float maxStep = turnRate * dt;
						simHeading += std::clamp(err * std::min(1.0f, dt * a_cfg.yawGain), -maxStep, maxStep);
					}
					simT += dt;
				}
				worldDeltaToLocal(simX, simY,
					a_ioQuery.trajPosXY[s][0], a_ioQuery.trajPosXY[s][1]);
				worldDeltaToLocal(std::sin(simHeading), std::cos(simHeading),
					a_ioQuery.trajDirXY[s][0], a_ioQuery.trajDirXY[s][1]);
			}

			a_ioQuery.smoothedSpeedXY = curClipSpeed;
			a_ioQuery.actualSpeedXY = _speedXY;
			a_ioQuery.desiredSpeedXY = targetClipSpeed;
			a_ioQuery.turnAngleRad = turnAngleRad;
			a_ioQuery.sustainedCut90 = sustainedCut90;
			a_ioQuery.sprintHeld = effSprint;
			a_ioQuery.walkMode = a_walkMode;
			a_ioQuery.isCrouching = a_isCrouching;
			a_ioQuery.inReversal = reversingNow;
			a_ioQuery.turnDirHint = reversingNow ? ((_lastTurnSign >= 0.0f) ? 1 : -1) : 0;
			_wasReversing = reversingNow;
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
		float                         _lastTurnSign = -1.0f;
		bool                          _wasReversing = false;
		double                        _sharpCutSinceSec = -1.0;
		float                         _sharpCutSign = 0.0f;
		float                         _sharpCutPeakRad = 0.0f;
	};
}
