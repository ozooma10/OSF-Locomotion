#pragma once

// Engine-free UE 5.8 GASP-style pose warping modules:
//   1. OffsetRootBoneController (AnimNode_OffsetRootBone equivalent):
//      Decouples visual mesh root yaw (COM yaw) from capsule heading so turns, 180-deg pivots,
//      and reface starts rotate with the mocap clip's authored rootYawRate around the planted foot,
//      rather than spinning mechanically with capsule angular velocity.
//   2. OrientationWarper (AnimNode_OrientationWarping equivalent):
//      Aligns lower-body stride direction (COM/legs) toward actual capsule travel direction relative
//      to the clip's authored root-motion travel direction, while counter-rotating the spine chain
//      in actor-space +Z so torso/head remain naturally oriented.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Actor-local +Y = forward, +X = right, +Z = up.
//   - Starfield heading H is CLOCKWISE from +Y: forward(H) = (sin H, cos H).
//   - RH quaternion q_z(theta) = (0, 0, sin(theta/2), cos(theta/2)) rotates CCW (+Z).
//     Therefore a CLOCKWISE heading offset `yawCw` corresponds to RH Z-angle `-yawCw`.
//   - retarget_starfield.py stores MmdbFrame::rootYawRate as CCW rad/s (+Z):
//     left turn => rootYawRate > 0 => clipDeltaHeadingCw = -rootYawRate * playRate * dt < 0.

#include "Matching/Inertializer.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace warp_detail
	{
		inline constexpr float kPi = 3.14159265358979323846f;
		inline constexpr float kTwoPi = 6.28318530717958647692f;
		inline constexpr float kLn2 = 0.69314718056f;

		[[nodiscard]] inline float FastHypot(float a_x, float a_y) noexcept
		{
			return std::sqrt(a_x * a_x + a_y * a_y);
		}

		[[nodiscard]] inline float WrapPi(float a_rad) noexcept
		{
			float r = std::fmod(a_rad + kPi, kTwoPi);
			if (r < 0.0f) r += kTwoPi;
			return r - kPi;
		}

		[[nodiscard]] inline float Wrap2Pi(float a_rad) noexcept
		{
			float r = std::fmod(a_rad, kTwoPi);
			if (r < 0.0f) r += kTwoPi;
			return r;
		}

		// Unit quaternion rotating by `a_angleCcwRad` counter-clockwise around +Z.
		inline void QuatYawZ(float a_angleCcwRad, float a_out[4]) noexcept
		{
			const float h = 0.5f * a_angleCcwRad;
			a_out[0] = 0.0f;
			a_out[1] = 0.0f;
			a_out[2] = std::sin(h);
			a_out[3] = std::cos(h);
		}

		// Unit quaternion rotating by `a_angleRad` around +X (right axis):
		// Negative angle pitches +Z (up) toward +Y (forward); positive leans back.
		inline void QuatPitchX(float a_angleRad, float a_out[4]) noexcept
		{
			const float h = 0.5f * a_angleRad;
			a_out[0] = std::sin(h);
			a_out[1] = 0.0f;
			a_out[2] = 0.0f;
			a_out[3] = std::cos(h);
		}

		// Unit quaternion rotating by `a_angleRad` around +Y (forward axis):
		// Positive angle banks +Z (up) toward +X (right); negative banks left.
		inline void QuatRollY(float a_angleRad, float a_out[4]) noexcept
		{
			const float h = 0.5f * a_angleRad;
			a_out[0] = 0.0f;
			a_out[1] = std::sin(h);
			a_out[2] = 0.0f;
			a_out[3] = std::cos(h);
		}

		inline void DecayCriticallyDamped(float& x, float& v, float a_halfLife, float a_dt) noexcept
		{
			const float y = (2.0f * kLn2) / std::max(0.01f, a_halfLife);
			const float j1 = v + x * y;
			const float e = std::exp(-y * a_dt);
			x = e * (x + j1 * a_dt);
			v = e * (v - j1 * y * a_dt);
		}

		inline void RotateXY(float a_angleCcwRad, float a_ioPos[3]) noexcept
		{
			const float c = std::cos(a_angleCcwRad);
			const float s = std::sin(a_angleCcwRad);
			const float x = a_ioPos[0];
			const float y = a_ioPos[1];
			a_ioPos[0] = x * c - y * s;
			a_ioPos[1] = x * s + y * c;
		}

		// Soft saturation: linear near 0, smoothly approaches +/-a_limit without a hard wall kink.
		[[nodiscard]] inline float SoftClamp(float a_val, float a_limit) noexcept
		{
			if (a_limit <= 1e-4f) return 0.0f;
			return a_limit * std::tanh(a_val / a_limit);
		}

		// C1-continuous soft-knee clamp: exact identity for |x| <= a_knee, then smoothly
		// saturates toward +/-a_limit with slope 1 at the knee (zero step jump, zero kink).
		[[nodiscard]] inline float SoftClampKnee(float a_val, float a_knee, float a_limit) noexcept
		{
			if (a_limit <= 1e-4f) return 0.0f;
			const float absV = std::abs(a_val);
			const float knee = std::clamp(a_knee, 0.0f, a_limit * 0.99f);
			if (absV <= knee) {
				return a_val;
			}
			const float span = std::max(1e-4f, a_limit - knee);
			const float clamped = knee + span * std::tanh((absV - knee) / span);
			return std::copysign(clamped, a_val);
		}

		[[nodiscard]] inline float Smoothstep(float a_edge0, float a_edge1, float a_x) noexcept
		{
			if (a_edge1 <= a_edge0) return (a_x >= a_edge1) ? 1.0f : 0.0f;
			const float t = std::clamp((a_x - a_edge0) / (a_edge1 - a_edge0), 0.0f, 1.0f);
			return t * t * (3.0f - 2.0f * t);
		}

		inline void QuatAxisAngle(const float a_axis[3], float a_angleRad, float a_out[4]) noexcept
		{
			const float len = std::sqrt(a_axis[0] * a_axis[0] + a_axis[1] * a_axis[1] + a_axis[2] * a_axis[2]);
			if (len < 1e-6f || std::abs(a_angleRad) < 1e-7f) {
				a_out[0] = 0.0f;
				a_out[1] = 0.0f;
				a_out[2] = 0.0f;
				a_out[3] = 1.0f;
				return;
			}
			const float inv = 1.0f / len;
			const float h = 0.5f * a_angleRad;
			const float s = std::sin(h);
			a_out[0] = a_axis[0] * inv * s;
			a_out[1] = a_axis[1] * inv * s;
			a_out[2] = a_axis[2] * inv * s;
			a_out[3] = std::cos(h);
		}

		inline void QuatRotVec(const float a_q[4], const float a_v[3], float a_out[3]) noexcept
		{
			const float tx = 2.0f * (a_q[1] * a_v[2] - a_q[2] * a_v[1]);
			const float ty = 2.0f * (a_q[2] * a_v[0] - a_q[0] * a_v[2]);
			const float tz = 2.0f * (a_q[0] * a_v[1] - a_q[1] * a_v[0]);
			a_out[0] = a_v[0] + a_q[3] * tx + (a_q[1] * tz - a_q[2] * ty);
			a_out[1] = a_v[1] + a_q[3] * ty + (a_q[2] * tx - a_q[0] * tz);
			a_out[2] = a_v[2] + a_q[3] * tz + (a_q[0] * ty - a_q[1] * tx);
		}

		// Shortest-arc unit quaternion slerp (exact nlerp fallback when angle < ~1.8 deg).
		inline void QuatSlerpShort(const float a_a[4], const float a_b[4], float a_t, float a_out[4]) noexcept
		{
			const float t = std::clamp(a_t, 0.0f, 1.0f);
			float bx = a_b[0], by = a_b[1], bz = a_b[2], bw = a_b[3];
			float dot = a_a[0] * bx + a_a[1] * by + a_a[2] * bz + a_a[3] * bw;
			if (dot < 0.0f) {
				dot = -dot;
				bx = -bx; by = -by; bz = -bz; bw = -bw;
			}
			if (dot > 0.9995f) {
				a_out[0] = a_a[0] + (bx - a_a[0]) * t;
				a_out[1] = a_a[1] + (by - a_a[1]) * t;
				a_out[2] = a_a[2] + (bz - a_a[2]) * t;
				a_out[3] = a_a[3] + (bw - a_a[3]) * t;
				Matching::detail::QuatNormalize(a_out);
				return;
			}
			const float theta0 = std::acos(std::clamp(dot, -1.0f, 1.0f));
			const float invSin0 = 1.0f / std::sin(theta0);
			const float s0 = std::sin((1.0f - t) * theta0) * invSin0;
			const float s1 = std::sin(t * theta0) * invSin0;
			a_out[0] = a_a[0] * s0 + bx * s1;
			a_out[1] = a_a[1] * s0 + by * s1;
			a_out[2] = a_a[2] * s0 + bz * s1;
			a_out[3] = a_a[3] * s0 + bw * s1;
			Matching::detail::QuatNormalize(a_out);
		}
	}

	enum class OffsetRootMode : std::uint8_t
	{
		kInterpolate = 0,  // Cruise/stop: smoothly bleed offset back toward capsule heading
		kAccumulate = 1,   // Turns/pivots/starts/idle: follow clip's rootYawRate, absorb capsule delta
	};

	class OffsetRootBoneController
	{
	public:
		struct Config
		{
			float maxOffsetTurnRad = 1.35f;           // ~77 deg max visual yaw offset during 180-deg pivots
			float maxOffsetNormalRad = 0.78f;         // ~45 deg max visual yaw offset during starts/idle
			float accumulateHalfLifeSec = 0.26f;      // gentle elastic yaw convergence toward capsule during turns
			float interpolateHalfLifeSec = 0.11f;     // smooth yaw release back to 0 during straight/curved cruise
			float idleHalfLifeSec = 0.18f;            // settle yaw cleanly when standing still
			// UE 5.8 AnimNode_OffsetRootBone XY translation decoupling parameters:
			float maxPosOffsetTurnM = 0.22f;          // 22 cm max soft-clamped XY offset during turns/starts/stops
			float maxPosOffsetNormalM = 0.14f;        // 14 cm max soft-clamped XY offset during steady cruise/transitions
			float posAccumulateHalfLifeSec = 0.14f;   // critically-damped elastic catch-up during transitions (0 overshoot)
			float posInterpolateHalfLifeSec = 0.09f;  // crisp spring release back to capsule center on steady cruise/idle/Turn_180
		};

		void Reset() noexcept
		{
			_visualYawOffsetCw = 0.0f;
			_prevCapsuleHeading = 0.0f;
			_hasPrevHeading = false;
			_worldPosOffX = 0.0f;
			_worldPosOffY = 0.0f;
			_worldPosVelX = 0.0f;
			_worldPosVelY = 0.0f;
			_prevCapX = 0.0f;
			_prevCapY = 0.0f;
			_hasPrevPos = false;
		}

		void SyncCapsuleHeading(float a_capsuleHeadingRad) noexcept
		{
			_prevCapsuleHeading = warp_detail::Wrap2Pi(a_capsuleHeadingRad);
			_hasPrevHeading = true;
		}

		void SyncCapsulePosition(float a_capX, float a_capY) noexcept
		{
			_prevCapX = a_capX;
			_prevCapY = a_capY;
			_hasPrevPos = true;
		}

		// Advances visual yaw offset (CW rad relative to capsule heading) for this frame.
		//   a_capsuleHeadingRad : current Starfield actor heading (CW rad)
		//   a_clipYawRateCcw    : MmdbFrame::rootYawRate (CCW rad/s around +Z)
		//   a_playRate          : current clip playback speed multiplier
		//   a_mode              : Accumulate during pivots/turns/starts, Interpolate while cruising
		//   a_allowWideLimit    : true during 180-deg turns so visual mesh can lead/lag naturally
		//   a_dt                : smoothed frame delta seconds
		float Update(
			float          a_capsuleHeadingRad,
			float          a_clipYawRateCcw,
			float          a_playRate,
			OffsetRootMode a_mode,
			bool           a_allowWideLimit,
			float          a_dt,
			const Config&  a_cfg = {}) noexcept
		{
			const float curHeading = warp_detail::Wrap2Pi(a_capsuleHeadingRad);
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!_hasPrevHeading) {
				_prevCapsuleHeading = curHeading;
				_hasPrevHeading = true;
				return _visualYawOffsetCw;
			}

			const float dCapsuleCw = warp_detail::WrapPi(curHeading - _prevCapsuleHeading);
			_prevCapsuleHeading = curHeading;

			// Guard against sudden teleports / cutscene snaps (> 60 deg in one frame).
			if (std::abs(dCapsuleCw) > 1.05f) {
				_visualYawOffsetCw = 0.0f;
				return 0.0f;
			}

			// Clip's authored clockwise heading delta for this frame.
			const float clipDeltaCw = -a_clipYawRateCcw * a_playRate * dt;

			if (a_mode == OffsetRootMode::kAccumulate) {
				// Absorb capsule turn and advance visual facing by the mocap clip's authored root yaw.
				_visualYawOffsetCw = warp_detail::WrapPi(_visualYawOffsetCw + clipDeltaCw - dCapsuleCw);
				const float decay = std::exp(-warp_detail::kLn2 * dt / std::max(0.02f, a_cfg.accumulateHalfLifeSec));
				_visualYawOffsetCw *= decay;
				const float limit = a_allowWideLimit ? a_cfg.maxOffsetTurnRad : a_cfg.maxOffsetNormalRad;
				_visualYawOffsetCw = warp_detail::SoftClampKnee(_visualYawOffsetCw, limit * 0.75f, limit);
			} else {
				// Cruise/stop (Interpolate mode): track capsule heading cleanly without injecting
				// artificial drag during continuous mouse-steered curves — just bleed any residual
				// post-pivot yaw offset smoothly back to 0!
				const float decay = std::exp(-warp_detail::kLn2 * dt / std::max(0.02f, a_cfg.interpolateHalfLifeSec));
				_visualYawOffsetCw *= decay;
				_visualYawOffsetCw = std::clamp(_visualYawOffsetCw, -a_cfg.maxOffsetNormalRad, a_cfg.maxOffsetNormalRad);
				if (std::abs(_visualYawOffsetCw) < 1e-4f) {
					_visualYawOffsetCw = 0.0f;
				}
			}
			return _visualYawOffsetCw;
		}

		// Advances world-space horizontal XY translation decoupling (UE 5.8 AnimNode_OffsetRootBone
		// translation mode). Absorbs residual speed differences between capsule motion and clip root
		// speed into a critically-damped world-space root offset so planted feet stay locked instead
		// of sliding, while never pushing the mesh forward into solid walls when the capsule is blocked.
		float UpdateTranslation(
			float          a_capX,
			float          a_capY,
			float          a_clipRootSpeedMps,
			float          a_playRate,
			OffsetRootMode a_mode,
			bool           a_allowWideLimit,
			float          a_dt,
			const Config&  a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!std::isfinite(a_capX) || !std::isfinite(a_capY)) {
				return PosOffsetMagnitude();
			}
			if (!_hasPrevPos) {
				_prevCapX = a_capX;
				_prevCapY = a_capY;
				_hasPrevPos = true;
				return PosOffsetMagnitude();
			}

			const float dCapX = a_capX - _prevCapX;
			const float dCapY = a_capY - _prevCapY;
			_prevCapX = a_capX;
			_prevCapY = a_capY;

			const float capDist = warp_detail::FastHypot(dCapX, dCapY);
			// Guard against teleports / cell transitions (> 2.0 m in one frame).
			if (!std::isfinite(capDist) || capDist > 2.0f) {
				_worldPosOffX = 0.0f;
				_worldPosOffY = 0.0f;
				_worldPosVelX = 0.0f;
				_worldPosVelY = 0.0f;
				return 0.0f;
			}

			if (a_mode == OffsetRootMode::kAccumulate && dt > 1e-5f) {
				// Wall-safe accumulation: only absorb clip-vs-capsule speed difference while the
				// capsule is actually translating, so blocking against a wall never pushes the mesh through it.
				if (capDist > 1e-4f && std::isfinite(a_clipRootSpeedMps) && std::isfinite(a_playRate)) {
					const float clipDist = std::max(0.0f, a_clipRootSpeedMps * a_playRate) * dt;
					const float deltaDist = clipDist - capDist;
					const float invCap = 1.0f / capDist;
					_worldPosOffX += dCapX * invCap * deltaDist;
					_worldPosOffY += dCapY * invCap * deltaDist;
				}
				warp_detail::DecayCriticallyDamped(_worldPosOffX, _worldPosVelX, a_cfg.posAccumulateHalfLifeSec, dt);
				warp_detail::DecayCriticallyDamped(_worldPosOffY, _worldPosVelY, a_cfg.posAccumulateHalfLifeSec, dt);
			} else if (dt > 1e-5f) {
				// Steady cruise / idle (Interpolate mode): bleed any residual offset cleanly to (0, 0).
				warp_detail::DecayCriticallyDamped(_worldPosOffX, _worldPosVelX, a_cfg.posInterpolateHalfLifeSec, dt);
				warp_detail::DecayCriticallyDamped(_worldPosOffY, _worldPosVelY, a_cfg.posInterpolateHalfLifeSec, dt);
			}

			// Radial C1-continuous soft-knee clamp so the visual root never wanders far from the Havok capsule
			// and never jumps backward when crossing the knee boundary.
			const float limit = a_allowWideLimit ? a_cfg.maxPosOffsetTurnM : a_cfg.maxPosOffsetNormalM;
			const float mag = warp_detail::FastHypot(_worldPosOffX, _worldPosOffY);
			if (mag > limit * 0.75f && mag > 1e-5f) {
				const float clamped = warp_detail::SoftClampKnee(mag, limit * 0.75f, limit);
				const float scale = clamped / mag;
				_worldPosOffX *= scale;
				_worldPosOffY *= scale;
				_worldPosVelX *= scale;
				_worldPosVelY *= scale;
			} else if (mag < 1e-4f && warp_detail::FastHypot(_worldPosVelX, _worldPosVelY) < 1e-3f) {
				_worldPosOffX = 0.0f;
				_worldPosOffY = 0.0f;
				_worldPosVelX = 0.0f;
				_worldPosVelY = 0.0f;
			}
			return warp_detail::FastHypot(_worldPosOffX, _worldPosOffY);
		}

		// Applies visual yaw offset to COM (before OrientationWarper so lower-body warp rotates around pelvis).
		void ApplyToPose(std::vector<Matching::InertialPoseJoint>& a_ioPose, int a_comJoint) const noexcept
		{
			if (a_comJoint < 0 || static_cast<std::size_t>(a_comJoint) >= a_ioPose.size()) {
				return;
			}
			if (std::abs(_visualYawOffsetCw) >= 1e-5f) {
				auto& com = a_ioPose[static_cast<std::size_t>(a_comJoint)];
				const float zAngleCcw = -_visualYawOffsetCw;
				float qOff[4];
				warp_detail::QuatYawZ(zAngleCcw, qOff);

				warp_detail::RotateXY(zAngleCcw, com.pos);
				float newRot[4];
				Matching::detail::QuatMul(qOff, com.rot, newRot);
				for (int k = 0; k < 4; ++k) {
					com.rot[k] = newRot[k];
				}
			}
		}

		// Applies decoupled world-space XY translation offset to COM in capsule actor-local space.
		// Call AFTER OrientationWarper and BEFORE TerrainProbe & FootLockIK so pelvis warp never swings
		// the offset laterally and terrain/foot pins track the exact visual foot locations.
		void ApplyTranslationToPose(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			int                                       a_comJoint,
			float                                     a_capsuleHeadingRad) const noexcept
		{
			if (a_comJoint < 0 || static_cast<std::size_t>(a_comJoint) >= a_ioPose.size()) {
				return;
			}
			if (std::abs(_worldPosOffX) < 1e-5f && std::abs(_worldPosOffY) < 1e-5f) {
				return;
			}
			const float c = std::cos(a_capsuleHeadingRad);
			const float s = std::sin(a_capsuleHeadingRad);
			auto& com = a_ioPose[static_cast<std::size_t>(a_comJoint)];
			com.pos[0] += _worldPosOffX * c - _worldPosOffY * s;
			com.pos[1] += _worldPosOffX * s + _worldPosOffY * c;
		}

		[[nodiscard]] float VisualYawOffsetCw() const noexcept { return _visualYawOffsetCw; }
		[[nodiscard]] float WorldPosOffsetX() const noexcept { return _worldPosOffX; }
		[[nodiscard]] float WorldPosOffsetY() const noexcept { return _worldPosOffY; }
		[[nodiscard]] float PosOffsetMagnitude() const noexcept { return warp_detail::FastHypot(_worldPosOffX, _worldPosOffY); }

		[[nodiscard]] float VisualWorldHeading(float a_capsuleHeadingRad) const noexcept
		{
			return warp_detail::Wrap2Pi(a_capsuleHeadingRad + _visualYawOffsetCw);
		}

	private:
		float _visualYawOffsetCw = 0.0f;
		float _prevCapsuleHeading = 0.0f;
		bool  _hasPrevHeading = false;
		float _worldPosOffX = 0.0f;
		float _worldPosOffY = 0.0f;
		float _worldPosVelX = 0.0f;
		float _worldPosVelY = 0.0f;
		float _prevCapX = 0.0f;
		float _prevCapY = 0.0f;
		bool  _hasPrevPos = false;
	};

	struct SpineChainIndices
	{
		int com = -1;
		int hips = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && spine[0] >= 0;
		}
	};

	class OrientationWarper
	{
	public:
		struct Config
		{
			float minSpeedMps = 0.65f;          // fade orientation warp in smoothly above walk threshold
			float fullSpeedMps = 1.60f;         // full warp alpha above this speed
			float maxWarpRad = 0.44f;           // ~25 deg max subtle lower-body orientation warp (no sideways twist)
			float spineCounterFraction = 0.80f; // counter-rotate spine by 80% so chest/head stay facing target
			float interpHalfLifeSec = 0.085f;   // silky-smooth lower-body warp tracking without stepiness
		};

		void Reset() noexcept
		{
			_warpAngleCw = 0.0f;
		}

		// Computes and applies lower-body orientation warping + actor-space Z spine counter-rotation.
		//   a_actualVelX/Y       : smoothed world capsule velocity (m/s)
		//   a_visualWorldHeading : capsuleHeading + OffsetRootBone::VisualYawOffsetCw()
		//   a_clipLocalVelX/Y    : clip's own authored root displacement vector in actor-local space
		//   a_enableWeight       : [0..1] gate (e.g. attenuated near zero-speed plant apex)
		float UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const SpineChainIndices&                  a_chain,
			float                                     a_actualVelX,
			float                                     a_actualVelY,
			float                                     a_visualWorldHeading,
			float                                     a_clipLocalVelX,
			float                                     a_clipLocalVelY,
			float                                     a_enableWeight,
			float                                     a_dt,
			const Config&                             a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float speed = warp_detail::FastHypot(a_actualVelX, a_actualVelY);
			const float clipDisp = warp_detail::FastHypot(a_clipLocalVelX, a_clipLocalVelY);

			float targetWarpCw = 0.0f;
			if (a_enableWeight > 0.01f && speed > a_cfg.minSpeedMps && clipDisp > 0.06f) {
				const float speedAlpha = std::clamp(
					(speed - a_cfg.minSpeedMps) / std::max(0.05f, a_cfg.fullSpeedMps - a_cfg.minSpeedMps),
					0.0f, 1.0f);
				// Starfield CW heading of actual world velocity -> actor-local angle relative to visual facing.
				const float actualVelYaw = std::atan2(a_actualVelX, a_actualVelY);
				const float actualLocalCw = warp_detail::WrapPi(actualVelYaw - a_visualWorldHeading);
				// Clip's authored travel direction in actor-local space (+X right, +Y forward => CW atan2(x, y)).
				const float clipLocalCw = std::atan2(a_clipLocalVelX, a_clipLocalVelY);
				const float rawErrCw = warp_detail::WrapPi(actualLocalCw - clipLocalCw);

				// Fade out near exact +-180 deg opposing error so we never snap left/right across the seam.
				const float absErr = std::abs(rawErrCw);
				const float seamFade = (absErr > 2.2f)
					? std::clamp((warp_detail::kPi - absErr) / (warp_detail::kPi - 2.2f), 0.0f, 1.0f)
					: 1.0f;

				targetWarpCw = std::clamp(rawErrCw, -a_cfg.maxWarpRad, a_cfg.maxWarpRad) *
				               speedAlpha * seamFade * std::clamp(a_enableWeight, 0.0f, 1.0f);
			}

			const float alpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.01f, a_cfg.interpHalfLifeSec));
			_warpAngleCw += (targetWarpCw - _warpAngleCw) * alpha;
			if (std::abs(_warpAngleCw) < 1e-4f) {
				_warpAngleCw = 0.0f;
				return 0.0f;
			}

			if (!a_chain.Valid() || static_cast<std::size_t>(a_chain.com) >= a_ioPose.size()) {
				return _warpAngleCw;
			}

			// Count valid spine bones in chain so counter-rotation distributes evenly across them.
			int validSpines[4]{};
			int spineCount = 0;
			for (int idx : a_chain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < a_ioPose.size()) {
					validSpines[spineCount++] = idx;
				}
			}

			// Snapshot pre-warp actor-space world rotations along COM -> C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest.
			// CRITICAL (Starfield skeleton_female.rig): C_Spine's parent is COM, NOT C_Hips!
			// C_Hips is a sibling branch under COM with a 180-deg flipped bind pose pointing downward (-Z).
			float comW[4];
			for (int k = 0; k < 4; ++k) comW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];

			float oldSpineW[4][4]{};
			float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < spineCount; ++i) {
				Matching::detail::QuatMul(curW, a_ioPose[static_cast<std::size_t>(validSpines[i])].rot, oldSpineW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldSpineW[i][k];
			}

			// 1. Rotate COM (pelvis + legs) toward actual travel direction around actor +Z.
			const float warpCcw = -_warpAngleCw;
			float qWarp[4];
			warp_detail::QuatYawZ(warpCcw, qWarp);

			auto& com = a_ioPose[static_cast<std::size_t>(a_chain.com)];
			warp_detail::RotateXY(warpCcw, com.pos);
			float newComW[4];
			Matching::detail::QuatMul(qWarp, comW, newComW);
			for (int k = 0; k < 4; ++k) com.rot[k] = newComW[k];

			// 2. Counter-rotate spine chain evenly in actor-space +Z so upper torso & head stay facing forward.
			// After warping COM by `warpCcw`, each spine bone's desired actor-space world rotation is:
			//   newSpineW[i] = q_z(warpCcw * (1 - spineCounterFraction * (i+1)/spineCount)) * oldSpineW[i]
			// Because C_Spine's direct parent is COM, converting back via inv(newComW) applies exact +Z yaw!
			float newParentW[4]{ newComW[0], newComW[1], newComW[2], newComW[3] };
			for (int i = 0; i < spineCount; ++i) {
				const float frac = static_cast<float>(i + 1) / static_cast<float>(spineCount);
				const float residualCcw = warpCcw * (1.0f - a_cfg.spineCounterFraction * frac);
				float qRes[4];
				warp_detail::QuatYawZ(residualCcw, qRes);
				float desiredW[4];
				Matching::detail::QuatMul(qRes, oldSpineW[i], desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Matching::detail::QuatMul(invParent, desiredW, a_ioPose[static_cast<std::size_t>(validSpines[i])].rot);
				for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
			}

			return _warpAngleCw;
		}

		[[nodiscard]] float WarpAngleCw() const noexcept { return _warpAngleCw; }

	private:
		float _warpAngleCw = 0.0f;
	};

	// Engine-free loader & mesh-space additive blender for UE 5.8 GASP M_Relaxed_{Walk,Run}_Pose_Lean_*
	// binary pose libraries (.mmlp v1, generated by tools/retarget_gasp/build_holstered_set.py).
	// Applies exact UE 5.8 AAT_RotationOffsetMeshSpace rotation deltas across the 16 Starfield upper-body
	// bones rooted under COM (C_Waist, C_Spine..C_Head, L/R_Clavicle..Wrist), leaving lower-body
	// Foot-Lock IK & Terrain IK 100% untouched!
	class AdditiveLeanLibrary
	{
	public:
		static constexpr std::uint32_t kPoseCount = 8u;
		enum PoseSlot : std::uint32_t
		{
			kWalkL = 0u,
			kWalkR = 1u,
			kWalkF = 2u,
			kWalkB = 3u,
			kRunL = 4u,
			kRunR = 5u,
			kRunF = 6u,
			kRunB = 7u,
		};

		struct BoneEntry
		{
			std::string  name;
			std::int32_t parentEntry = -1;  // -1 => direct child of COM; otherwise index into _bones
			int          ozzIndex = -1;     // resolved runtime skeleton index
		};

		void Clear() noexcept
		{
			_bones.clear();
			_deltas.clear();
			_loaded = false;
			_boundCount = 0;
		}

		bool LoadFromFile(const std::filesystem::path& a_path, std::string& a_outError)
		{
			Clear();
			std::ifstream in(a_path, std::ios::binary);
			if (!in) {
				a_outError = "failed to open " + a_path.string();
				return false;
			}

			char magic[4]{};
			std::uint32_t version = 0, poseCount = 0, boneCount = 0;
			in.read(magic, 4);
			in.read(reinterpret_cast<char*>(&version), sizeof(version));
			in.read(reinterpret_cast<char*>(&poseCount), sizeof(poseCount));
			in.read(reinterpret_cast<char*>(&boneCount), sizeof(boneCount));
			if (!in || std::memcmp(magic, "MMLP", 4) != 0 || version != 1u) {
				a_outError = "invalid MMLP header or version";
				return false;
			}
			if (poseCount != kPoseCount || boneCount == 0u || boneCount > 64u) {
				a_outError = "unexpected MMLP poseCount or boneCount";
				return false;
			}

			_bones.resize(boneCount);
			for (std::uint32_t b = 0; b < boneCount; ++b) {
				char rawName[32]{};
				std::int32_t parentEntry = -1;
				in.read(rawName, sizeof(rawName));
				in.read(reinterpret_cast<char*>(&parentEntry), sizeof(parentEntry));
				if (!in || parentEntry < -1 || parentEntry >= static_cast<std::int32_t>(b)) {
					Clear();
					a_outError = "corrupt MMLP bone table (must be topological parent-first)";
					return false;
				}
				rawName[31] = '\0';
				_bones[b].name = rawName;
				_bones[b].parentEntry = parentEntry;
				_bones[b].ozzIndex = -1;
			}

			_deltas.resize(static_cast<std::size_t>(poseCount) * boneCount);
			in.read(reinterpret_cast<char*>(_deltas.data()),
				static_cast<std::streamsize>(_deltas.size() * sizeof(std::array<float, 4>)));
			if (!in) {
				Clear();
				a_outError = "truncated MMLP delta table";
				return false;
			}

			for (auto& q : _deltas) {
				const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
				if (!std::isfinite(n2) || n2 < 0.5f) {
					Clear();
					a_outError = "non-unit quaternion in MMLP";
					return false;
				}
				Matching::detail::QuatNormalize(q.data());
				if (q[3] < 0.0f) {
					for (float& c : q) c = -c;
				}
			}

			_loaded = true;
			return true;
		}

		// Resolves MMLP bone names against the live skeleton joint list (case-insensitive).
		std::size_t BindSkeleton(const std::vector<std::string>& a_jointNames)
		{
			auto toLower = [](const std::string& s) {
				std::string out;
				out.reserve(s.size());
				for (unsigned char ch : s) out.push_back(static_cast<char>(std::tolower(ch)));
				return out;
			};
			_boundCount = 0;
			for (auto& b : _bones) {
				b.ozzIndex = -1;
				const std::string want = toLower(b.name);
				for (std::size_t i = 0; i < a_jointNames.size(); ++i) {
					if (toLower(a_jointNames[i]) == want) {
						b.ozzIndex = static_cast<int>(i);
						++_boundCount;
						break;
					}
				}
			}
			return _boundCount;
		}

		[[nodiscard]] bool IsLoaded() const noexcept { return _loaded; }
		[[nodiscard]] bool IsReady() const noexcept { return _loaded && _boundCount >= 5; }
		[[nodiscard]] std::size_t BoneCount() const noexcept { return _bones.size(); }
		[[nodiscard]] std::size_t BoundBoneCount() const noexcept { return _boundCount; }

		// Applies 2D diamond-blended UE 5.8 Mesh-Space Rotation Additive leans across all bound upper-body bones:
		//   a_leanX     : [-1, +1] (-1 = full Left curve bank, +1 = full Right curve bank)
		//   a_leanY     : [-1, +1] (+1 = full Forward accel lean, -1 = full Backward brake lean)
		//   a_gaitAlpha : [ 0,  1] (0 = M_Relaxed_Walk_Pose_Lean_*, 1 = M_Relaxed_Run_Pose_Lean_*)
		void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			int                                       a_comOzzIndex,
			float                                     a_leanX,
			float                                     a_leanY,
			float                                     a_gaitAlpha) const noexcept
		{
			if (!IsReady() || a_comOzzIndex < 0 || static_cast<std::size_t>(a_comOzzIndex) >= a_ioPose.size()) {
				return;
			}
			const float lx = std::clamp(a_leanX, -1.0f, 1.0f);
			const float ly = std::clamp(a_leanY, -1.0f, 1.0f);
			const float absX = std::abs(lx);
			const float absY = std::abs(ly);
			if (absX < 1e-4f && absY < 1e-4f) {
				return;
			}
			const float ga = std::clamp(a_gaitAlpha, 0.0f, 1.0f);
			const std::size_t n = _bones.size();
			if (n > 64) {
				return;
			}

			constexpr float kIdent[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			const auto& comRot = a_ioPose[static_cast<std::size_t>(a_comOzzIndex)].rot;

			// 1. Snapshot pre-additive actor-space world rotations for every entry in topological order.
			float oldW[64][4]{};
			float newW[64][4]{};
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = _bones[i];
				const float* parentOld = (b.parentEntry < 0) ? comRot : oldW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < a_ioPose.size()) {
					Matching::detail::QuatMul(parentOld, a_ioPose[static_cast<std::size_t>(b.ozzIndex)].rot, oldW[i]);
				} else {
					for (int k = 0; k < 4; ++k) oldW[i][k] = parentOld[k];
				}
			}

			const std::uint32_t latWalkSlot = (lx < 0.0f) ? kWalkL : kWalkR;
			const std::uint32_t latRunSlot = (lx < 0.0f) ? kRunL : kRunR;
			const std::uint32_t lonWalkSlot = (ly > 0.0f) ? kWalkF : kWalkB;
			const std::uint32_t lonRunSlot = (ly > 0.0f) ? kRunF : kRunB;

			// 2. Blend Walk <-> Run 2D mesh-space deltas and convert cleanly back to joint-local space.
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = _bones[i];
				const float* parentNew = (b.parentEntry < 0) ? comRot : newW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= a_ioPose.size()) {
					for (int k = 0; k < 4; ++k) newW[i][k] = parentNew[k];
					continue;
				}

				float dqLat[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				if (absX >= 1e-4f) {
					float dqGait[4];
					warp_detail::QuatSlerpShort(
						_deltas[static_cast<std::size_t>(latWalkSlot) * n + i].data(),
						_deltas[static_cast<std::size_t>(latRunSlot) * n + i].data(),
						ga, dqGait);
					warp_detail::QuatSlerpShort(kIdent, dqGait, absX, dqLat);
				}

				float dqLon[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				if (absY >= 1e-4f) {
					float dqGait[4];
					warp_detail::QuatSlerpShort(
						_deltas[static_cast<std::size_t>(lonWalkSlot) * n + i].data(),
						_deltas[static_cast<std::size_t>(lonRunSlot) * n + i].data(),
						ga, dqGait);
					warp_detail::QuatSlerpShort(kIdent, dqGait, absY, dqLon);
				}

				float dqMesh[4];
				Matching::detail::QuatMul(dqLon, dqLat, dqMesh);
				Matching::detail::QuatMul(dqMesh, oldW[i], newW[i]);

				const float invParent[4]{ -parentNew[0], -parentNew[1], -parentNew[2], parentNew[3] };
				Matching::detail::QuatMul(invParent, newW[i], a_ioPose[static_cast<std::size_t>(b.ozzIndex)].rot);
			}
		}

	private:
		std::vector<BoneEntry>            _bones;
		std::vector<std::array<float, 4>> _deltas;  // [poseSlot * boneCount + boneIdx]
		bool                              _loaded = false;
		std::size_t                       _boundCount = 0;
	};

	struct UpperBodyChainIndices
	{
		int com = -1;
		int hips = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		std::array<int, 3> head{ -1, -1, -1 };       // C_Neck, C_Neck1, C_Head

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && spine[0] >= 0;
		}
	};

	// UE 5.8 GASP-style Additive Banking/Acceleration Leans (BS_Relaxed_Run_Leans + BS_Relaxed_Lean_Head)
	// and smooth Head/Chest Look-Ahead (AimOffset equivalent). Operates strictly in actor-space
	// above C_Hips so lower-body Foot-Lock IK & Stride Warping are completely unaffected!
	class AdditiveLeanAndLookController
	{
	public:
		struct Config
		{
			float maxBankRollRad = 0.155f;       // ~8.9 deg athletic banking into smooth mouse-steered curves
			float bankGain = 0.0110f;            // rad per (rad/s * m/s) centripetal turn acceleration
			float maxAccelPitchRad = 0.070f;     // ~4.0 deg subtle forward lean (M_Relaxed_Run_Start already has authored lean)
			float maxBrakePitchRad = 0.065f;     // ~3.7 deg subtle brake lean-back (Run_Stop/Turn already have authored lean)
			float accelPitchGain = 0.0085f;      // rad per (m/s^2)
			float maxLookYawRad = 0.62f;         // ~35.5 deg smooth head+chest look-ahead
			float maxLookPitchUpRad = 0.72f;     // ~41 deg upward camera pitch (looking up at ships/buildings)
			float maxLookPitchDownRad = 0.58f;   // ~33 deg downward camera pitch (looking down at loot/consoles)
			float lookPitchGain = 0.85f;         // camera pitch tracking gain before smooth soft-clamp
			float leanHalfLifeSec = 0.095f;      // silky spring inertia on banking & pitch
			float lookHalfLifeSec = 0.090f;      // responsive yet natural head gaze anticipation
			float headCounterRollFrac = 0.50f;   // keeps head horizon-level while torso banks (BS_Relaxed_Lean_Head)
			// UE 5.8 mocap additive lean blendspace scaling (used when AdditiveLeanLibrary is bound):
			float mocapLatBaseGain = 0.28f;      // Walk-speed lateral turn sensitivity (rad/s -> BlendSpace X)
			float mocapLatSpeedGain = 0.055f;    // Additional lateral turn sensitivity per m/s up through Sprint
			float mocapLonAccelGain = 0.055f;    // Longitudinal accel/brake sensitivity (m/s^2 -> BlendSpace Y)
			float mocapMaxLonWeight = 0.55f;     // Cap so Start/Stop/Turn_180 authored leans aren't doubled
		};

		void Reset() noexcept
		{
			_bankRoll = 0.0f;
			_accelPitch = 0.0f;
			_mocapLeanX = 0.0f;
			_mocapLeanY = 0.0f;
			_mocapGaitAlpha = 0.0f;
			_lookYawCw = 0.0f;
			_lookPitch = 0.0f;
			_prevHeading = 0.0f;
			_prevFwdSpeed = 0.0f;
			_hasPrev = false;
		}

		// Updates and applies actor-space banking roll (+Y), accel/brake + camera look pitch (+X),
		// and look-ahead yaw (+Z) across upper body. When a_leanLib is loaded and bound, uses real
		// UE 5.8 M_Relaxed_{Walk,Run}_Pose_Lean_{L,R,F,B} mesh-space additive poses for organic
		// banking/shoulders/arms/head-stabilization beneath live 2D camera look-ahead!
		//   a_camPitchRad : live camera vertical pitch in radians (+ = looking up, - = looking down)
		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const UpperBodyChainIndices&              a_chain,
			float                                     a_visualWorldHeading,
			float                                     a_velX,
			float                                     a_velY,
			float                                     a_camWorldYaw,
			float                                     a_camPitchRad,
			float                                     a_desiredWorldYaw,
			bool                                      a_hasMoveInput,
			float                                     a_dt,
			const Config&                             a_cfg = {},
			const AdditiveLeanLibrary*                a_leanLib = nullptr) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float speed = warp_detail::FastHypot(a_velX, a_velY);
			const float fwdSpeed = a_velX * std::sin(a_visualWorldHeading) + a_velY * std::cos(a_visualWorldHeading);

			float targetBank = 0.0f;
			float targetPitch = 0.0f;
			float targetLeanX = 0.0f;
			float targetLeanY = 0.0f;
			float targetLookCw = 0.0f;
			const float targetGaitAlpha = std::clamp((speed - 1.75f) / 1.95f, 0.0f, 1.0f);

			if (_hasPrev && dt > 1e-4f) {
				const float dH = warp_detail::WrapPi(a_visualWorldHeading - _prevHeading);
				const float angVelCw = std::clamp(dH / dt, -8.0f, 8.0f);
				const float fwdAccel = std::clamp((fwdSpeed - _prevFwdSpeed) / dt, -14.0f, 14.0f);

				// 1. Centripetal banking lean into turns (scales smoothly with speed so standing turns never tilt).
				const float speedFactor = std::clamp((speed - 0.8f) / 3.0f, 0.0f, 1.5f);
				targetBank = std::clamp(angVelCw * speed * a_cfg.bankGain * speedFactor,
					-a_cfg.maxBankRollRad, a_cfg.maxBankRollRad);

				// 2. Forward acceleration lean / braking lean-back.
				const float rawPitch = fwdAccel * a_cfg.accelPitchGain;
				targetPitch = std::clamp(rawPitch, -a_cfg.maxBrakePitchRad, a_cfg.maxAccelPitchRad);

				// 2b. UE 5.8 2D Lean BlendSpace coordinates (covers Walk 1.7 m/s, Run 4.25 m/s, and Sprint 6.35 m/s).
				const float leanSpeedGate = std::clamp((speed - 0.50f) / 0.85f, 0.0f, 1.0f);
				targetLeanX = std::clamp(
					angVelCw * (a_cfg.mocapLatBaseGain + a_cfg.mocapLatSpeedGain * speed) * leanSpeedGate,
					-1.0f, 1.0f);
				targetLeanY = std::clamp(
					fwdAccel * a_cfg.mocapLonAccelGain * leanSpeedGate,
					-a_cfg.mocapMaxLonWeight, a_cfg.mocapMaxLonWeight);
			}
			_prevHeading = a_visualWorldHeading;
			_prevFwdSpeed = fwdSpeed;
			_hasPrev = true;

			// 3. Smooth head + upper-chest look-ahead:
			//    - While moving: anticipate desired travel direction (turns/180s), or gently look toward
			//      camera when cruising straight & orbiting camera.
			//    - While standing idle: subtle glance toward camera when camera is within +-105 deg of front.
			if (a_hasMoveInput) {
				const float desErrCw = warp_detail::WrapPi(a_desiredWorldYaw - a_visualWorldHeading);
				const float camErrCw = warp_detail::WrapPi(a_camWorldYaw - a_visualWorldHeading);
				if (std::abs(desErrCw) > 0.14f) {
					// Turning/pivoting: look strongly into the turn (fade gracefully near exact 180 deg).
					const float seamFade = (std::abs(desErrCw) > 2.4f)
						? std::clamp((warp_detail::kPi - std::abs(desErrCw)) / (warp_detail::kPi - 2.4f), 0.25f, 1.0f)
						: 1.0f;
					targetLookCw = std::clamp(desErrCw * 0.75f, -a_cfg.maxLookYawRad, a_cfg.maxLookYawRad) * seamFade;
				} else if (std::abs(camErrCw) < 1.85f) {
					// Cruising straight: gentle natural gaze bias toward camera view.
					targetLookCw = std::clamp(camErrCw * 0.30f, -0.35f, 0.35f);
				}
			} else if (speed < 0.35f) {
				// Standing idle: subtle glance toward camera forward when in front hemisphere (no owl-neck!).
				const float camErrCw = warp_detail::WrapPi(a_camWorldYaw - a_visualWorldHeading);
				const float absCam = std::abs(camErrCw);
				if (absCam < 1.85f) {
					const float frontFade = (absCam > 1.20f)
						? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
						: 1.0f;
					targetLookCw = std::clamp(camErrCw * 0.45f, -a_cfg.maxLookYawRad * 0.85f, a_cfg.maxLookYawRad * 0.85f) * frontFade;
				}
			}

			// 4. Camera-pitch tracking (2D AimOffset pitch equivalent): upper chest, neck, and head
			//    follow vertical camera tilt when the camera is in the front hemisphere (fades smoothly
			//    to 0 when running toward or inspecting the front of the character), with subtle sprint
			//    and sharp-turn attenuation so high-speed movement stays athletic.
			float targetLookPitch = 0.0f;
			if (std::isfinite(a_camPitchRad)) {
				const float camErrCw = warp_detail::WrapPi(a_camWorldYaw - a_visualWorldHeading);
				const float absCam = std::abs(camErrCw);
				if (absCam < 1.85f) {
					const float frontFade = (absCam > 1.20f)
						? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
						: 1.0f;
					const float sprintAtten = 1.0f - 0.35f * std::clamp((speed - 3.0f) / 3.2f, 0.0f, 1.0f);
					float turnAtten = 1.0f;
					if (a_hasMoveInput) {
						const float absDes = std::abs(warp_detail::WrapPi(a_desiredWorldYaw - a_visualWorldHeading));
						if (absDes > 1.05f) {
							turnAtten = std::clamp(1.0f - (absDes - 1.05f) * 0.45f, 0.35f, 1.0f);
						}
					}
					const float rawPitch = a_camPitchRad * a_cfg.lookPitchGain;
					const float clampedPitch = (rawPitch >= 0.0f)
						? warp_detail::SoftClamp(rawPitch, a_cfg.maxLookPitchUpRad)
						: -warp_detail::SoftClamp(-rawPitch, a_cfg.maxLookPitchDownRad);
					targetLookPitch = clampedPitch * frontFade * sprintAtten * turnAtten;
				}
			}

			const float leanAlpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.015f, a_cfg.leanHalfLifeSec));
			const float lookAlpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.015f, a_cfg.lookHalfLifeSec));
			_bankRoll += (targetBank - _bankRoll) * leanAlpha;
			_accelPitch += (targetPitch - _accelPitch) * leanAlpha;
			_mocapLeanX += (targetLeanX - _mocapLeanX) * leanAlpha;
			_mocapLeanY += (targetLeanY - _mocapLeanY) * leanAlpha;
			_mocapGaitAlpha += (targetGaitAlpha - _mocapGaitAlpha) * leanAlpha;
			_lookYawCw += (targetLookCw - _lookYawCw) * lookAlpha;
			_lookPitch += (targetLookPitch - _lookPitch) * lookAlpha;

			if (!a_chain.Valid() || static_cast<std::size_t>(a_chain.com) >= a_ioPose.size()) {
				return;
			}

			const bool useMocapLeans = (a_leanLib != nullptr) && a_leanLib->IsReady();
			if (useMocapLeans) {
				a_leanLib->ApplyToPose(a_ioPose, a_chain.com, _mocapLeanX, _mocapLeanY, _mocapGaitAlpha);
			}

			const float effBankRoll = useMocapLeans ? 0.0f : _bankRoll;
			const float effAccelPitch = useMocapLeans ? 0.0f : _accelPitch;
			if (std::abs(effBankRoll) < 1e-4f && std::abs(effAccelPitch) < 1e-4f &&
			    std::abs(_lookYawCw) < 1e-4f && std::abs(_lookPitch) < 1e-4f) {
				return;
			}

			// Snapshot pre-lean actor-space world rotations along COM -> Spine[0..3] -> Head[0..2].
			// CRITICAL (Starfield skeleton_female.rig): C_Spine's direct parent is COM, NOT C_Hips!
			// Multiplying C_Hips (which is rotated 90/180 deg downward for legs) would swap +Z yaw into X pitch!
			float comW[4];
			for (int k = 0; k < 4; ++k) comW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];

			// Build ordered upper-body chain (up to 4 spine + 3 neck/head bones).
			int chainIdx[7]{};
			float spineFrac[7]{};
			float lookFrac[7]{};
			float pitchLookFrac[7]{};
			float headCounterFrac[7]{};
			int count = 0;

			constexpr float kSpineW[4]{ 0.22f, 0.48f, 0.76f, 1.00f };
			constexpr float kSpineLookW[4]{ 0.00f, 0.04f, 0.10f, 0.22f };
			constexpr float kSpinePitchLookW[4]{ 0.00f, 0.05f, 0.13f, 0.24f };
			for (int i = 0; i < 4; ++i) {
				if (a_chain.spine[i] >= 0 && static_cast<std::size_t>(a_chain.spine[i]) < a_ioPose.size()) {
					chainIdx[count] = a_chain.spine[i];
					spineFrac[count] = kSpineW[i];
					lookFrac[count] = kSpineLookW[i];
					pitchLookFrac[count] = kSpinePitchLookW[i];
					headCounterFrac[count] = 0.0f;
					++count;
				}
			}
			constexpr float kHeadLookW[3]{ 0.50f, 0.76f, 1.00f };
			constexpr float kHeadPitchLookW[3]{ 0.52f, 0.78f, 1.00f };
			constexpr float kHeadCounterW[3]{ 0.35f, 0.70f, 1.00f };
			for (int i = 0; i < 3; ++i) {
				if (a_chain.head[i] >= 0 && static_cast<std::size_t>(a_chain.head[i]) < a_ioPose.size()) {
					chainIdx[count] = a_chain.head[i];
					spineFrac[count] = 1.0f;
					lookFrac[count] = kHeadLookW[i];
					pitchLookFrac[count] = kHeadPitchLookW[i];
					headCounterFrac[count] = kHeadCounterW[i];
					++count;
				}
			}

			float oldW[7][4]{};
			float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < count; ++i) {
				Matching::detail::QuatMul(curW, a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
			}

			// Apply cumulative actor-space pitch (+X), roll (+Y), and look-ahead yaw (+Z) in
			// qYaw * qRoll * qPitch order (pitch first in sagittal plane, then yaw around vertical +Z
			// so combined yaw+pitch gaze keeps a level horizon with zero unintended head roll),
			// converting cleanly back into each bone's local frame via inv(newParentW).
			float newParentW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < count; ++i) {
				const float roll = effBankRoll * (spineFrac[i] - a_cfg.headCounterRollFrac * headCounterFrac[i]);
				const float pitch = -effAccelPitch * (spineFrac[i] - 0.55f * headCounterFrac[i]) +
				                    _lookPitch * pitchLookFrac[i];
				const float yawCcw = -_lookYawCw * lookFrac[i];

				float qRoll[4], qPitch[4], qYaw[4], qRP[4], qAdd[4];
				warp_detail::QuatRollY(roll, qRoll);
				warp_detail::QuatPitchX(pitch, qPitch);
				warp_detail::QuatYawZ(yawCcw, qYaw);
				Matching::detail::QuatMul(qRoll, qPitch, qRP);
				Matching::detail::QuatMul(qYaw, qRP, qAdd);

				float desiredW[4];
				Matching::detail::QuatMul(qAdd, oldW[i], desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Matching::detail::QuatMul(invParent, desiredW, a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot);
				for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
			}
		}

		[[nodiscard]] float BankRollRad() const noexcept { return _bankRoll; }
		[[nodiscard]] float AccelPitchRad() const noexcept { return _accelPitch; }
		[[nodiscard]] float MocapLeanX() const noexcept { return _mocapLeanX; }
		[[nodiscard]] float MocapLeanY() const noexcept { return _mocapLeanY; }
		[[nodiscard]] float LookYawCwRad() const noexcept { return _lookYawCw; }
		[[nodiscard]] float LookPitchRad() const noexcept { return _lookPitch; }

	private:
		float _bankRoll = 0.0f;
		float _accelPitch = 0.0f;
		float _mocapLeanX = 0.0f;
		float _mocapLeanY = 0.0f;
		float _mocapGaitAlpha = 0.0f;
		float _lookYawCw = 0.0f;
		float _lookPitch = 0.0f;
		float _prevHeading = 0.0f;
		float _prevFwdSpeed = 0.0f;
		bool  _hasPrev = false;
	};

	struct ArmClearanceChainIndices
	{
		int com = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		int lClavicle = -1;
		int lBiceps = -1;
		int lForearm = -1;
		int rClavicle = -1;
		int rBiceps = -1;
		int rForearm = -1;
		float chestBindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // actor-space bind world rotation of C_Chest

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && spine[0] >= 0 &&
			       lClavicle >= 0 && lBiceps >= 0 && lForearm >= 0 &&
			       rClavicle >= 0 && rBiceps >= 0 && rForearm >= 0;
		}
	};

	// Runtime adaptive spacesuit arm-clearance controller:
	// Leaves regular clothing poses 100% untouched (weight = 0.0) while smoothly applying tapered
	// chest-space shoulder abduction (+4.5 deg on top of the +2.0 deg offline clothing baseline =
	// +6.5 deg total) and subtle pauldron clavicle lift when a spacesuit is visibly worn.
	// Elbow/forearm/wrist/finger local rotations remain verbatim (0.0 deg elbow varus) and Run/Sprint
	// swings taper smoothly back to 0 deg above 44 deg abduction so there is zero chicken-winging.
	class ArmClearanceController
	{
	public:
		struct Config
		{
			float extraAbductDeg = 4.5f;     // additional shoulder abduction for bulky spacesuits
			float clavicleLiftDeg = 1.5f;    // gentle upward pauldron lift in spacesuits
			float taperLoDeg = 16.0f;        // full boost below 16 deg (preserves 100% of Idle sway)
			float taperHiDeg = 44.0f;        // fades smoothly to 0 deg by 44 deg (athletic Run/Sprint)
			float blendHalfLifeSec = 0.10f;  // smooth transition on equip/hide-spacesuit toggle
		};

		void Reset() noexcept
		{
			_weight = 0.0f;
			_initialized = false;
		}

		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const ArmClearanceChainIndices&           a_chain,
			bool                                      a_wearingSpacesuit,
			float                                     a_dt,
			const Config&                             a_cfg = {}) noexcept
		{
			const float target = a_wearingSpacesuit ? 1.0f : 0.0f;
			if (!_initialized) {
				_weight = target;
				_initialized = true;
			} else {
				const float dt = std::clamp(a_dt, 0.0f, 0.1f);
				const float alpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.01f, a_cfg.blendHalfLifeSec));
				_weight += (target - _weight) * alpha;
				if (std::abs(_weight - target) < 1e-4f) {
					_weight = target;
				}
			}

			if (_weight < 1e-4f || !a_chain.Valid()) {
				return;
			}
			const auto poseSize = a_ioPose.size();
			if (static_cast<std::size_t>(a_chain.com) >= poseSize ||
				static_cast<std::size_t>(a_chain.lForearm) >= poseSize ||
				static_cast<std::size_t>(a_chain.rForearm) >= poseSize) {
				return;
			}

			// Compute C_Chest current actor-space world rotation along COM -> C_Spine..C_Chest.
			float chestW[4];
			for (int k = 0; k < 4; ++k) chestW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];
			for (int idx : a_chain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < poseSize) {
					float nextW[4];
					Matching::detail::QuatMul(chestW, a_ioPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) chestW[k] = nextW[k];
				}
			}

			// Extract chest-local Right (+X), Forward (+Y), Down (-Z) axes in actor space.
			const float invChestBind[4]{
				-a_chain.chestBindW[0], -a_chain.chestBindW[1], -a_chain.chestBindW[2], a_chain.chestBindW[3]
			};
			float dChest[4];
			Matching::detail::QuatMul(chestW, invChestBind, dChest);

			constexpr float kAxisX[3]{ 1.0f, 0.0f, 0.0f };
			constexpr float kAxisY[3]{ 0.0f, 1.0f, 0.0f };
			constexpr float kAxisNegZ[3]{ 0.0f, 0.0f, -1.0f };
			float cRight[3], cFwd[3], cDown[3];
			warp_detail::QuatRotVec(dChest, kAxisX, cRight);
			warp_detail::QuatRotVec(dChest, kAxisY, cFwd);
			warp_detail::QuatRotVec(dChest, kAxisNegZ, cDown);

			constexpr float kDegToRad = warp_detail::kPi / 180.0f;
			constexpr float kRadToDeg = 180.0f / warp_detail::kPi;

			const auto applySide = [&](int a_clavIdx, int a_biIdx, int a_faIdx, float a_sign) noexcept {
				if (static_cast<std::size_t>(a_clavIdx) >= poseSize ||
					static_cast<std::size_t>(a_biIdx) >= poseSize ||
					static_cast<std::size_t>(a_faIdx) >= poseSize) {
					return;
				}
				float clavW[4], biW[4];
				Matching::detail::QuatMul(chestW, a_ioPose[static_cast<std::size_t>(a_clavIdx)].rot, clavW);
				Matching::detail::QuatMul(clavW, a_ioPose[static_cast<std::size_t>(a_biIdx)].rot, biW);

				// 1. Subtle upward clavicle lift for bulky spacesuit pauldrons.
				float newClavW[4]{ clavW[0], clavW[1], clavW[2], clavW[3] };
				const float liftRad = a_cfg.clavicleLiftDeg * _weight * kDegToRad;
				if (liftRad > 1e-6f) {
					float qLift[4];
					warp_detail::QuatAxisAngle(cFwd, -a_sign * liftRad, qLift);
					Matching::detail::QuatMul(qLift, clavW, newClavW);
					const float invChestW[4]{ -chestW[0], -chestW[1], -chestW[2], chestW[3] };
					Matching::detail::QuatMul(invChestW, newClavW, a_ioPose[static_cast<std::size_t>(a_clavIdx)].rot);
				}

				// 2. Measure current upper-arm abduction in chest space from actual live Forearm offset.
				float uRaw[3];
				warp_detail::QuatRotVec(biW, a_ioPose[static_cast<std::size_t>(a_faIdx)].pos, uRaw);
				const float uLen = std::sqrt(uRaw[0] * uRaw[0] + uRaw[1] * uRaw[1] + uRaw[2] * uRaw[2]);
				if (uLen < 1e-4f) {
					return;
				}
				const float invLen = 1.0f / uLen;
				const float u[3]{ uRaw[0] * invLen, uRaw[1] * invLen, uRaw[2] * invLen };

				const float uOut = a_sign * (u[0] * cRight[0] + u[1] * cRight[1] + u[2] * cRight[2]);
				const float uDn = u[0] * cDown[0] + u[1] * cDown[1] + u[2] * cDown[2];
				const float dnGate = warp_detail::Smoothstep(0.15f, 0.60f, uDn);
				const float abdDeg = std::atan2(uOut, std::max(1e-4f, uDn)) * kRadToDeg;
				const float taper = 1.0f - warp_detail::Smoothstep(a_cfg.taperLoDeg, a_cfg.taperHiDeg, abdDeg);
				const float boostRad = (a_cfg.extraAbductDeg * _weight * taper * dnGate) * kDegToRad;

				float newBiW[4]{ biW[0], biW[1], biW[2], biW[3] };
				if (boostRad > 1e-6f) {
					float qAbd[4];
					warp_detail::QuatAxisAngle(cFwd, -a_sign * boostRad, qAbd);
					Matching::detail::QuatMul(qAbd, biW, newBiW);
				}

				// Convert final upper-arm world rotation back into newClavW-local frame.
				// Forearm, wrist, and finger local rotations stay 100% verbatim!
				const float invNewClav[4]{ -newClavW[0], -newClavW[1], -newClavW[2], newClavW[3] };
				Matching::detail::QuatMul(invNewClav, newBiW, a_ioPose[static_cast<std::size_t>(a_biIdx)].rot);
			};

			applySide(a_chain.lClavicle, a_chain.lBiceps, a_chain.lForearm, -1.0f);
			applySide(a_chain.rClavicle, a_chain.rBiceps, a_chain.rForearm, +1.0f);
		}

		[[nodiscard]] float Weight() const noexcept { return _weight; }

	private:
		float _weight = 0.0f;
		bool  _initialized = false;
	};
}
