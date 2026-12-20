#pragma once

// OffsetRootBoneController lets the mesh follow a clip's turn around a
// planted foot while the capsule rotates independently. OrientationWarper
// aligns the stride to actual travel and counter-rotates the spine.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Actor-local +Y = forward, +X = right, +Z = up.
//   - Starfield heading H is CLOCKWISE from +Y: forward(H) = (sin H, cos H).
//   - RH quaternion q_z(theta) = (0, 0, sin(theta/2), cos(theta/2)) rotates CCW (+Z).
//     Therefore a CLOCKWISE heading offset `yawCw` corresponds to RH Z-angle `-yawCw`.
//   - retarget_starfield.py stores MmdbFrame::rootYawRate as CCW rad/s (+Z):
//     left turn => rootYawRate > 0 => clipDeltaHeadingCw = -rootYawRate * playRate * dt < 0.

#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"

#include <immintrin.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace warp_detail
	{
		using Math::kPi;
		using Math::kTwoPi;
		using Math::kLn2;
		using Math::FastHypot;
		using Math::WrapPi;
		using Math::Wrap2Pi;
		using Math::QuatYawZ;
		using Math::QuatPitchX;
		using Math::QuatRollY;
		using Math::DecayCriticallyDamped;
		using Math::RotateXY;
		using Math::SoftClamp;
		using Math::SoftClampKnee;
		using Math::Smoothstep;
		using Math::QuatAxisAngle;
		using Math::QuatRotVec;

		inline void QuatSlerpShort(const float a[4], const float b[4], float t, float out[4]) noexcept
		{
			Math::QuatSlerp(a, b, t, out);
		}

		// Full 23-bit precision reciprocal square root via SSE rsqrtss + 1 Newton-Raphson step (~4x lower latency than 1/sqrt).
		[[nodiscard]] inline float FastInvSqrt(float x) noexcept
		{
			const __m128 vx = _mm_set_ss(x);
			const __m128 est = _mm_rsqrt_ss(vx);
			const float r = _mm_cvtss_f32(est);
			return r * (1.5f - 0.5f * x * r * r);
		}

		// SSE2 4-lane horizontal dot product broadcast to all 4 lanes.
		[[nodiscard]] inline __m128 SimdDot4(__m128 a, __m128 b) noexcept
		{
			const __m128 p = _mm_mul_ps(a, b);
			const __m128 s = _mm_add_ps(p, _mm_shuffle_ps(p, p, _MM_SHUFFLE(2, 3, 0, 1)));
			return _mm_add_ps(s, _mm_shuffle_ps(s, s, _MM_SHUFFLE(1, 0, 3, 2)));
		}

		[[nodiscard]] inline __m128 QuatConjSimd(__m128 q) noexcept
		{
			return _mm_xor_ps(q, _mm_setr_ps(-0.0f, -0.0f, -0.0f, 0.0f));
		}

		// Exact SSE2 Hamilton product for unit quaternions (x, y, z, w) without per-step 1/sqrt.
		[[nodiscard]] inline __m128 QuatMulSimd(__m128 a, __m128 b) noexcept
		{
			const __m128 aW = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 3, 3, 3));
			const __m128 aX = _mm_shuffle_ps(a, a, _MM_SHUFFLE(0, 0, 0, 0));
			const __m128 aY = _mm_shuffle_ps(a, a, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 aZ = _mm_shuffle_ps(a, a, _MM_SHUFFLE(2, 2, 2, 2));

			const __m128 t0 = _mm_mul_ps(aW, b);
			const __m128 t1 = _mm_xor_ps(
				_mm_mul_ps(aX, _mm_shuffle_ps(b, b, _MM_SHUFFLE(0, 1, 2, 3))),
				_mm_setr_ps(0.0f, -0.0f, 0.0f, -0.0f));
			const __m128 t2 = _mm_xor_ps(
				_mm_mul_ps(aY, _mm_shuffle_ps(b, b, _MM_SHUFFLE(1, 0, 3, 2))),
				_mm_setr_ps(0.0f, 0.0f, -0.0f, -0.0f));
			const __m128 t3 = _mm_xor_ps(
				_mm_mul_ps(aZ, _mm_shuffle_ps(b, b, _MM_SHUFFLE(2, 3, 0, 1))),
				_mm_setr_ps(-0.0f, 0.0f, 0.0f, -0.0f));
			return _mm_add_ps(_mm_add_ps(t0, t1), _mm_add_ps(t2, t3));
		}

		// 23-bit precision SSE2 quaternion normalization via rsqrtps + 1 Newton-Raphson step.
		[[nodiscard]] inline __m128 QuatNormalizeFastSimd(__m128 q) noexcept
		{
			const __m128 n2 = _mm_max_ps(SimdDot4(q, q), _mm_set1_ps(1e-12f));
			const __m128 r = _mm_rsqrt_ps(n2);
			const __m128 invN = _mm_mul_ps(
				r,
				_mm_sub_ps(
					_mm_set1_ps(1.5f),
					_mm_mul_ps(_mm_mul_ps(_mm_set1_ps(0.5f), n2), _mm_mul_ps(r, r))));
			return _mm_mul_ps(q, invN);
		}

		// Trig-free SSE2 cubic-reparameterized hemisphere NLERP (< 0.005 deg error for angles <= 60 deg,
		// falling back to exact SLERP only past 120 deg). Eliminates acos/sin in additive pose tables.
		[[nodiscard]] inline __m128 QuatFastSlerpShortSimd(__m128 a, __m128 b, float t) noexcept
		{
			if (t <= 1e-6f) {
				return a;
			}
			if (t >= 1.0f - 1e-6f) {
				return b;
			}
			float dot = _mm_cvtss_f32(SimdDot4(a, b));
			float sgn = 1.0f;
			if (dot < 0.0f) {
				dot = -dot;
				sgn = -1.0f;
			}
			if (dot < 0.5f) {
				alignas(16) float qa[4], qb[4], qout[4];
				_mm_store_ps(qa, a);
				_mm_store_ps(qb, b);
				Math::QuatSlerp(qa, qb, t, qout);
				return _mm_load_ps(qout);
			}
			const float s = 1.0f - dot;
			const float u = t + (0.3333333f * s * (1.0f + 0.45f * s)) * t * (1.0f - t) * (1.0f - 2.0f * t);
			const __m128 sum = _mm_add_ps(
				_mm_mul_ps(_mm_set1_ps(1.0f - u), a),
				_mm_mul_ps(_mm_set1_ps(u * sgn), b));
			return QuatNormalizeFastSimd(sum);
		}

		inline void QuatFastSlerpShort(const float a[4], const float b[4], float t, float out[4]) noexcept
		{
			_mm_storeu_ps(out, QuatFastSlerpShortSimd(_mm_loadu_ps(a), _mm_loadu_ps(b), t));
		}

		// Specialized SSE2 fast SLERP from identity (0,0,0,1) -> b with weight t in [0, 1].
		[[nodiscard]] inline __m128 QuatFastSlerpFromIdentSimd(__m128 b, float t) noexcept
		{
			if (t <= 1e-6f) {
				return _mm_setr_ps(0.0f, 0.0f, 0.0f, 1.0f);
			}
			if (t >= 1.0f - 1e-6f) {
				return b;
			}
			float dot = _mm_cvtss_f32(_mm_shuffle_ps(b, b, _MM_SHUFFLE(3, 3, 3, 3)));
			float sgn = 1.0f;
			if (dot < 0.0f) {
				dot = -dot;
				sgn = -1.0f;
			}
			if (dot < 0.5f) {
				constexpr float kId[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				alignas(16) float qb[4], qout[4];
				_mm_store_ps(qb, b);
				Math::QuatSlerp(kId, qb, t, qout);
				return _mm_load_ps(qout);
			}
			const float s = 1.0f - dot;
			const float u = t + (0.3333333f * s * (1.0f + 0.45f * s)) * t * (1.0f - t) * (1.0f - 2.0f * t);
			const __m128 sum = _mm_add_ps(
				_mm_mul_ps(_mm_set1_ps(u * sgn), b),
				_mm_setr_ps(0.0f, 0.0f, 0.0f, 1.0f - u));
			return QuatNormalizeFastSimd(sum);
		}

		inline void QuatFastSlerpFromIdent(const float b[4], float t, float out[4]) noexcept
		{
			_mm_storeu_ps(out, QuatFastSlerpFromIdentSimd(_mm_loadu_ps(b), t));
		}

		// Single-pass SSE2 3-corner NLERP: blend (1-scale)*Ident + scale*((1-gait)*qW + gait*qR).
		// Inputs are pre-canonicalized (w >= 0) additive lean deltas (< 25 deg), so 1 rsqrtps replaces 2 SLERPs.
		[[nodiscard]] inline __m128 QuatLeanBlendFromIdentSimd(
			const float qW[4], const float qR[4],
			float gait, float scale) noexcept
		{
			const float wW = scale * (1.0f - gait);
			const float wR = scale * gait;
			const __m128 acc = _mm_add_ps(
				_mm_add_ps(
					_mm_mul_ps(_mm_set1_ps(wW), _mm_loadu_ps(qW)),
					_mm_mul_ps(_mm_set1_ps(wR), _mm_loadu_ps(qR))),
				_mm_setr_ps(0.0f, 0.0f, 0.0f, 1.0f - scale));
			return QuatNormalizeFastSimd(acc);
		}

		inline void QuatLeanBlendFromIdent(
			const float qW[4], const float qR[4],
			float gait, float scale, float out[4]) noexcept
		{
			_mm_storeu_ps(out, QuatLeanBlendFromIdentSimd(qW, qR, gait, scale));
		}

		// Single-pass branchless SSE2 hemisphere-safe bilinear NLERP across 4 adjacent AimOffset grid corners.
		[[nodiscard]] inline __m128 QuatBilinearNlerp4Simd(
			const float q00Data[4], const float q01Data[4],
			const float q10Data[4], const float q11Data[4],
			float w00, float w01, float w10, float w11) noexcept
		{
			const __m128 q00 = _mm_loadu_ps(q00Data);
			const __m128 q01 = _mm_loadu_ps(q01Data);
			const __m128 q10 = _mm_loadu_ps(q10Data);
			const __m128 q11 = _mm_loadu_ps(q11Data);
			const __m128 zero = _mm_setzero_ps();
			const __m128 signMask = _mm_set1_ps(-0.0f);
			const __m128 f01 = _mm_and_ps(_mm_cmplt_ps(SimdDot4(q00, q01), zero), signMask);
			const __m128 f10 = _mm_and_ps(_mm_cmplt_ps(SimdDot4(q00, q10), zero), signMask);
			const __m128 f11 = _mm_and_ps(_mm_cmplt_ps(SimdDot4(q00, q11), zero), signMask);
			__m128 acc = _mm_mul_ps(_mm_set1_ps(w00), q00);
			acc = _mm_add_ps(acc, _mm_mul_ps(_mm_xor_ps(_mm_set1_ps(w01), f01), q01));
			acc = _mm_add_ps(acc, _mm_mul_ps(_mm_xor_ps(_mm_set1_ps(w10), f10), q10));
			acc = _mm_add_ps(acc, _mm_mul_ps(_mm_xor_ps(_mm_set1_ps(w11), f11), q11));
			return QuatNormalizeFastSimd(acc);
		}

		inline void QuatBilinearNlerp4(
			const float q00[4], const float q01[4],
			const float q10[4], const float q11[4],
			float w00, float w01, float w10, float w11,
			float out[4]) noexcept
		{
			_mm_storeu_ps(out, QuatBilinearNlerp4Simd(q00, q01, q10, q11, w00, w01, w10, w11));
		}
	}

	// Classifies whether a weapon-drawn actor is currently in Starfield's lowered / "down" posture
	// (Relaxed: iSyncRelaxedReadyAlert == 0, or GunDown: iIsGunDown > 0 / iSyncGunDown > 0) while
	// not actively aiming down sights (iIsSighted == 0). In this posture vanilla Starfield keeps
	// the upper body square with capsule heading until |cam - heading| crosses ~25 deg and native
	// Turn-In-Place rotates the capsule; CombatStationaryTurnGate uses this flag to suppress twist
	// only while the capsule stays stationary and open immediately once the capsule turns.
	struct WeaponLoweredInput
	{
		std::uint8_t weaponState = 0u;
		bool         isSighted = false;
		bool         isGunDown = false;
		bool         hasRelaxedReadyAlert = false;
		std::int32_t relaxedReadyAlert = 1;  // 0=Relaxed (down), 1=Ready (up), 2=Alert (up)
	};

	[[nodiscard]] inline bool IsWeaponLoweredPosture(const WeaponLoweredInput& in) noexcept
	{
		if (in.weaponState == 0u || in.isSighted) {
			return false;
		}
		if (in.isGunDown) {
			return true;
		}
		return in.hasRelaxedReadyAlert && (in.relaxedReadyAlert == 0);
	}

	// Suppress stationary turns during free orbit. With a lowered weapon, wait
	// for the capsule to turn. Starfield can hold heading until the camera is
	// about 25 degrees off axis, then wind up in the opposite direction.
	// A raised weapon or holstered strafe uses the normal turn rules.
	class CombatStationaryTurnGate
	{
	public:
		static constexpr float kMinCapsuleTurnRateRadS = 0.12f;  // ~7 deg/s (framerate-independent)
		static constexpr float kTeleportDeltaRad = 1.05f;        // ~60 deg/frame teleport guard
		static constexpr float kTurnSustainSec = 0.45f;          // bridges brief pauses between native turn cycles

		void Reset() noexcept
		{
			m_prevHeading = 0.0f;
			m_hasPrevHeading = false;
			m_sustainSec = 0.0f;
		}

		void SyncHeading(float capsuleHeadingRad) noexcept
		{
			m_prevHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			m_hasPrevHeading = true;
			m_sustainSec = 0.0f;
		}

		[[nodiscard]] bool UpdateSuppressTwist(
			float capsuleHeadingRad,
			float deltaTime,
			bool  isFreeOrbiting,
			bool  isWeaponLowered,
			bool  isStationaryGrounded,
			bool  isActiveStandTurn) noexcept
		{
			const float curH = warp_detail::Wrap2Pi(capsuleHeadingRad);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			float capYawRateAbs = 0.0f;
			if (!m_hasPrevHeading) {
				m_prevHeading = curH;
				m_hasPrevHeading = true;
			} else {
				const float dH = warp_detail::WrapPi(curH - m_prevHeading);
				m_prevHeading = curH;
				if (std::abs(dH) > kTeleportDeltaRad) {
					m_sustainSec = 0.0f;
				} else if (dt > 1e-4f) {
					capYawRateAbs = std::abs(dH) / dt;
				}
			}

			if (isFreeOrbiting) {
				m_sustainSec = 0.0f;
				return true;
			}
			if (!isWeaponLowered || !isStationaryGrounded) {
				m_sustainSec = 0.0f;
				return false;
			}

			if (capYawRateAbs >= kMinCapsuleTurnRateRadS) {
				m_sustainSec = kTurnSustainSec;
			} else if (isActiveStandTurn) {
				// Keep a short sustain tail across Stand_Turn settle so multi-step spins chain
				// cleanly when Starfield pauses briefly between native turn-in-place cycles.
				m_sustainSec = std::max(m_sustainSec, 0.15f);
			} else {
				m_sustainSec = std::max(0.0f, m_sustainSec - dt);
			}
			return !isActiveStandTurn && (m_sustainSec <= 0.0f);
		}

		[[nodiscard]] bool IsTurnSustained() const noexcept { return m_sustainSec > 0.0f; }

	private:
		float m_prevHeading = 0.0f;
		bool  m_hasPrevHeading = false;
		float m_sustainSec = 0.0f;
	};

	enum class OffsetRootMode : std::uint8_t
	{
		kInterpolate = 0,  // Cruise/stop: smoothly bleed offset back toward capsule heading
		kAccumulate = 1,   // Turns/pivots/starts/idle: follow clip's rootYawRate, absorb capsule delta
	};

	// The straight loop follows the capsule. Arcs and starts follow their
	// recorded yaw. Use the same root weights as the pose, including all
	// interrupted fades, so choosing a new primary cannot switch yaw in one tick.
	struct GroundedYawBlend
	{
		float authoredWeight = 0.0f;
		float authoredRateCcw = 0.0f;

		void Add(const Matching::ClipEntry& clip, float weight, float yawRateCcw,
			float timeSec, float remainingCw, bool steerArcs) noexcept
		{
			// The movement controller already follows the camera's changing
			// radius. A fixed-radius arc supplies the stride and bank, without
			// applying a second turn rate as its root weight rises.
			if (steerArcs && clip.isArcLoop) return;
			if (clip.isStart && clip.turnDir == 0) {
				// The tail of a straight start contains several cruising strides.
				// Let steering take over after launch, even before a loop is selected.
				// Absorb a sharp change while the matcher chooses the planted turn.
				const float steering = 1.0f - Math::Smoothstep(0.80f, 1.15f, std::abs(remainingCw));
				weight *= 1.0f - steering * Math::Smoothstep(0.40f, 0.90f, timeSec);
			} else if (clip.isStart) {
				// A fading reface may still have authored yaw after reaching the goal.
				if (std::abs(remainingCw) < Math::kPi * 0.95f)
					weight *= Math::Smoothstep(0.0f, 0.60f, remainingCw * clip.turnDir);
			} else if (!clip.isArcLoop && !clip.isStop && !clip.isStandTurn && clip.gait != Matching::ClipGait::kIdle) {
				return;
			}
			authoredWeight += weight;
			authoredRateCcw += weight * yawRateCcw;
		}

		void Resolve(const Matching::ClipEntry& primary, bool reversal, bool moving, float speed,
			bool landing, float blendedRateCcw, bool preparingWalkCut, bool steerSprint, bool sprintPlant = false) noexcept
		{
			// A head-on plant can keep facing forward well into push-off.
			// Give the recorded turn less weight under camera steering.
			if (!landing && steerSprint && primary.isTurn && primary.isTurn180 && primary.gait == Matching::ClipGait::kSprint) {
				const float plantShare = sprintPlant ? (primary.turnsAfterPlant ? 1.0f : 0.58f) : 0.20f;
				*this = { plantShare, plantShare * blendedRateCcw };
			} else if (landing || (steerSprint && (reversal || primary.isTurn))) {
				*this = {};
			} else if (reversal || primary.isTurn || primary.isStanceTransition) {
				*this = { 1.0f, blendedRateCcw };
			} else if (preparingWalkCut && primary.isLoop && primary.gait == Matching::ClipGait::kWalk) {
				// Match the straight start's plant during the cut debounce. Otherwise
				// the loop follows the capsule for 32 ms and abruptly stops rotating.
				*this = { 1.0f, 0.0f };
			} else if (!moving || primary.isStop || primary.isStandTurn || primary.isMicroStep ||
				(primary.isArcLoop && speed < 1.0f)) {
				*this = {};
			}
		}
	};

	class OffsetRootBoneController
	{
	public:
		// Hard capsule-relative COM yaw envelope in Combat Stationary mode (~52 deg):
		// prevents unholstering or aiming 120-180 deg off-camera from twisting legs backwards
		// relative to Starfield's upper body. Shared by UpdateCombatStationary,
		// ClampCombatPelvisTwist, TrajectoryPredictor, and LocomotionDriver.
		static constexpr float kMaxCombatComFromCapRad = 0.91f;

		struct Config
		{
			float maxOffsetTurnRad = 1.35f;           // ~77 deg max visual yaw offset during 180-deg pivots
			float maxOffsetNormalRad = 0.78f;         // ~45 deg max visual yaw offset during starts/idle
			float accumulateHalfLifeSec = 0.26f;      // gentle elastic yaw convergence toward capsule during turns
			float interpolateHalfLifeSec = 0.11f;     // smooth yaw release back to 0 during straight/curved cruise
			float idleHalfLifeSec = 0.09f;            // brisk yaw settle back to capsule heading when idle/stopping
			// UE 5.8 AnimNode_OffsetRootBone XY translation decoupling parameters:
			float maxPosOffsetTurnM = 0.22f;          // 22 cm max soft-clamped XY offset during turns/starts/braking
			float maxPosOffsetNormalM = 0.14f;        // 14 cm max soft-clamped XY offset during steady cruise/transitions
			float maxPosOffsetIdleM = 0.08f;          // 8 cm tighter soft-clamped XY radius when settled in idle
			float posAccumulateHalfLifeSec = 0.14f;   // critically-damped elastic catch-up during moving transitions
			float posInterpolateHalfLifeSec = 0.09f;  // smooth spring release back to capsule center during cruise/Turn_180
			float posIdleStopHalfLifeSec = 0.075f;    // UE 5.8 Get_OffsetRootTranslationHalfLife crisp settle on idle/stops
		};

		void Reset() noexcept
		{
			m_visualYawOffsetCw = 0.0f;
			m_visualYawVelCw = 0.0f;
			m_bodyYawRate = 0.0f;
			m_cameraBraking = false;
			m_activeYawLimitRad = 0.0f;
			m_prevCapsuleHeading = 0.0f;
			m_hasPrevHeading = false;
			m_worldPosOffX = 0.0f;
			m_worldPosOffY = 0.0f;
			m_worldPosVelX = 0.0f;
			m_worldPosVelY = 0.0f;
			m_prevCapX = 0.0f;
			m_prevCapY = 0.0f;
			m_hasPrevPos = false;
			m_prevCapDirX = 0.0f;
			m_prevCapDirY = 0.0f;
			m_prevCapSpeed = 0.0f;
			m_hasPrevCapMotion = false;
			m_wallSlideHoldSec = 0.0f;
			m_activePosLimitM = 0.0f;
		}

		void SyncCapsuleHeading(float capsuleHeadingRad) noexcept
		{
			m_prevCapsuleHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			m_bodyYawRate = 0.0f;
			m_cameraBraking = false;
			m_hasPrevHeading = true;
		}

		void SyncCapsulePosition(float capX, float capY) noexcept
		{
			m_prevCapX = capX;
			m_prevCapY = capY;
			m_hasPrevPos = true;
			m_prevCapDirX = 0.0f;
			m_prevCapDirY = 0.0f;
			m_prevCapSpeed = 0.0f;
			m_hasPrevCapMotion = false;
			m_wallSlideHoldSec = 0.0f;
		}

		// Advances visual yaw offset (CW rad relative to capsule heading) for this frame.
		//   capsuleHeadingRad : current Starfield actor heading (CW rad)
		//   clipYawRateCcw    : MmdbFrame::rootYawRate (CCW rad/s around +Z)
		//   playRate          : current clip playback speed multiplier
		//   mode              : Accumulate during pivots/turns/starts, Interpolate while cruising
		//   allowWideLimit    : true during 180-deg turns so visual mesh can lead/lag naturally
		//   deltaTime                : smoothed frame delta seconds
		float Update(
			float          capsuleHeadingRad,
			float          clipYawRateCcw,
			float          playRate,
			OffsetRootMode mode,
			bool           allowWideLimit,
			float          deltaTime,
			const Config&  cfg = {},
			bool           isIdleOrStopping = false,
			float          curveLagFraction = 0.0f) noexcept
		{
			const bool authored = mode == OffsetRootMode::kAccumulate;
			return UpdateBlended(capsuleHeadingRad, authored ? clipYawRateCcw * playRate : 0.0f,
				authored ? 1.0f : 0.0f, allowWideLimit, deltaTime, cfg, isIdleOrStopping, curveLagFraction);
		}

		// Yaw rate already includes each slot's playback rate and root weight.
		float UpdateBlended(float capsuleHeadingRad, float weightedYawRateCcw, float authoredWeight,
			bool allowWideLimit, float deltaTime, const Config& cfg, bool isIdleOrStopping, float curveLagFraction,
			bool limitYawAcceleration = false, bool cameraBrake = false) noexcept
		{
			const float curHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			if (!m_hasPrevHeading) {
				m_prevCapsuleHeading = curHeading;
				m_hasPrevHeading = true;
				return m_visualYawOffsetCw;
			}

			const float dCapsuleCw = warp_detail::WrapPi(curHeading - m_prevCapsuleHeading);
			m_prevCapsuleHeading = curHeading;

			// Guard against sudden teleports / cutscene snaps (> 60 deg in one frame).
			if (std::abs(dCapsuleCw) > 1.05f) {
				m_visualYawOffsetCw = 0.0f;
				m_visualYawVelCw = 0.0f;
				m_bodyYawRate = 0.0f;
				m_activeYawLimitRad = 0.0f;
				return 0.0f;
			}

			// Keep one spring and its velocity across the fade. Only the authored
			// share cancels the entire capsule turn. Cruise keeps its normal lag.
			const float previousOffset = m_visualYawOffsetCw;
			const float weight = std::clamp(authoredWeight, 0.0f, 1.0f);
			if (dt > 1e-5f) {
				const float lag = isIdleOrStopping ? 0.0f : std::clamp(curveLagFraction, 0.0f, 0.50f);
				// While planting after a camera sweep, allow the capsule to
				// finish steering under the body before the torso catches up.
				if (cameraBrake && !m_cameraBraking) m_visualYawVelCw = 0.0f;
				m_cameraBraking = cameraBrake;
				const float absorb = cameraBrake ? 1.0f : std::lerp(lag, 1.0f, weight);
				m_visualYawOffsetCw = warp_detail::WrapPi(m_visualYawOffsetCw - weightedYawRateCcw * dt - dCapsuleCw * absorb);
				const float release = isIdleOrStopping ? cfg.idleHalfLifeSec : cfg.interpolateHalfLifeSec;
				const float hl = cameraBrake ? 0.125f : std::lerp(release, cfg.accumulateHalfLifeSec, weight);
				warp_detail::DecayCriticallyDamped(
					m_visualYawOffsetCw, m_visualYawVelCw, std::max(0.02f, hl), dt);
				if (limitYawAcceleration) {
					// Limit the combined capsule turn and spring catch-up on
					// pivot stops and sprint cuts to about 1 degree/frame² at 60 Hz.
					const float maxChange = 60.0f * dt;
					const float step = warp_detail::WrapPi(dCapsuleCw + m_visualYawOffsetCw - previousOffset);
					const float rate = std::clamp(step / dt, m_bodyYawRate - maxChange, m_bodyYawRate + maxChange);
					m_visualYawOffsetCw = previousOffset + rate * dt - dCapsuleCw;
				}
			}

			// Smooth downward angular limit contraction + C1 SoftClampKnee:
			// prevents a 32-deg single-frame snap when exiting wide-limit kAccumulate (77 deg) into kInterpolate (45 deg).
			const float targetLimit = (weight > 0.0f && allowWideLimit)
				? cfg.maxOffsetTurnRad
				: cfg.maxOffsetNormalRad;
			if (m_activeYawLimitRad <= 1e-4f || targetLimit >= m_activeYawLimitRad) {
				m_activeYawLimitRad = targetLimit;
			} else if (dt > 1e-5f) {
				const float shrinkHl = isIdleOrStopping ? cfg.idleHalfLifeSec : cfg.interpolateHalfLifeSec;
				m_activeYawLimitRad += (targetLimit - m_activeYawLimitRad) * Math::ExpAlpha(dt, std::max(0.04f, shrinkHl));
			}
			const float preClampAbs = std::abs(m_visualYawOffsetCw);
			const float knee = m_activeYawLimitRad * 0.75f;
			const float clamped = warp_detail::SoftClampKnee(m_visualYawOffsetCw, knee, m_activeYawLimitRad);
			if (preClampAbs > knee && preClampAbs > 1e-5f) {
				const float span = std::max(1e-4f, m_activeYawLimitRad - knee);
				const float tNorm = std::clamp((std::abs(clamped) - knee) / span, 0.0f, 0.999f);
				const float slope = std::max(0.0f, 1.0f - tNorm * tNorm);  // exact d/dx SoftClampKnee = sech^2
				m_visualYawVelCw *= slope;
			}
			m_visualYawOffsetCw = clamped;
			if (weight == 0.0f &&
			    std::abs(m_visualYawOffsetCw) < 1e-4f && std::abs(m_visualYawVelCw) < 1e-3f) {
				m_visualYawOffsetCw = 0.0f;
				m_visualYawVelCw = 0.0f;
			}
			if (dt > 1e-5f) {
				// Do not carry an external heading correction into the next step.
				const float rate = warp_detail::WrapPi(dCapsuleCw + m_visualYawOffsetCw - previousOffset) / dt;
				m_bodyYawRate = std::clamp(rate, -9.5f, 9.5f);
			}
			return m_visualYawOffsetCw;
		}

		// Combat Stationary / Turn-In-Place OffsetRootBone update:
		// Starfield's native combat Turn-In-Place graph counter-rotates player->data.angle.z by 23-31 deg
		// in the WRONG direction as a wind-up right when |cam - heading| crosses ~30 deg, then catches up
		// at a different angular speed than GASP's Stand_Turn clip.
		// Absorbing dCapsuleCw without decaying toward the erratic capsule keeps planted feet planted
		// in world space during Idle & Foot-2 replant, integrates GASP's exact authored rootYawRate during
		// Foot-1 rotation, and hard-clamps |camYaw - visualWorldHeading| <= maxWaistTwistRad so spine
		// double-twist is mathematically impossible even on instant 180-deg mouse whips.
		float UpdateCombatStationary(
			float capsuleHeadingRad,
			float camYawRad,
			float clipYawRateCcw,
			bool  isStandTurn,
			float camYawRateCw,
			float deltaTime,
			float maxWaistTwistRad = 1.31f,
			bool  freeOrbit = false,
			bool  useHeadingTwistRef = false) noexcept
		{
			const float curHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			if (!m_hasPrevHeading) {
				m_prevCapsuleHeading = curHeading;
				m_hasPrevHeading = true;
				return m_visualYawOffsetCw;
			}

			const float dCapsuleCw = warp_detail::WrapPi(curHeading - m_prevCapsuleHeading);
			m_prevCapsuleHeading = curHeading;

			// Guard against sudden teleports / cutscene snaps (> 60 deg in one frame).
			if (std::abs(dCapsuleCw) > 1.05f) {
				m_visualYawOffsetCw = 0.0f;
				return 0.0f;
			}

			// In vanity / free-orbit camera mode (or lowered weapon while capsule is stationary),
			// decay feet cleanly square with capsule heading so legs never twist while inspecting.
			if (freeOrbit) {
				const float decay = std::exp(-warp_detail::kLn2 * dt / 0.10f);
				m_visualYawOffsetCw *= decay;
				if (std::abs(m_visualYawOffsetCw) < 1e-4f) {
					m_visualYawOffsetCw = 0.0f;
				}
				return m_visualYawOffsetCw;
			}

			// Absorb capsule heading delta (masks Starfield's -27 deg wind-up & catch-up speed mismatch).
			const float clipDeltaCw = isStandTurn ? (-clipYawRateCcw * dt) : 0.0f;
			m_visualYawOffsetCw = warp_detail::WrapPi(m_visualYawOffsetCw + clipDeltaCw - dCapsuleCw);

			// When completely settled in Idle (camera & capsule aligned and still), gently bleed any
			// tiny residual offset (< 18 deg) back to 0 without ever pulling feet into a capsule wind-up.
			if (!isStandTurn) {
				const float camToCap = std::abs(warp_detail::WrapPi(camYawRad - curHeading));
				if (camToCap < 0.14f && std::abs(camYawRateCw) < 0.25f && std::abs(m_visualYawOffsetCw) < 0.32f) {
					const float decay = std::exp(-warp_detail::kLn2 * dt / 0.18f);
					m_visualYawOffsetCw *= decay;
					if (std::abs(m_visualYawOffsetCw) < 1e-4f) {
						m_visualYawOffsetCw = 0.0f;
					}
				}
			}

			// Hard safety clamp on COM twist |upperRefYaw - visualWorldHeading| <= maxWaistTwistRad,
			// plus a hard capsule-relative envelope (<= 52 deg) so unholstering from 120-180 deg
			// off-camera can NEVER spin legs backwards or stretch torso skinning.
			// When weapon is lowered (useHeadingTwistRef), Starfield's chest tracks capsule heading
			// rather than cameraYaw, so clamp relative to curHeading instead of pulling toward camYaw.
			const float visHeading = warp_detail::Wrap2Pi(curHeading + m_visualYawOffsetCw);
			const float twistRefYaw = useHeadingTwistRef ? curHeading : camYawRad;
			const float twistErrCw = warp_detail::WrapPi(twistRefYaw - visHeading);
			const float maxTwist = std::clamp(maxWaistTwistRad, 0.70f, 1.55f);
			if (std::abs(twistErrCw) > maxTwist) {
				const float excess = twistErrCw - std::copysign(maxTwist, twistErrCw);
				m_visualYawOffsetCw = warp_detail::WrapPi(m_visualYawOffsetCw + excess);
			}
			m_visualYawOffsetCw = std::clamp(m_visualYawOffsetCw, -kMaxCombatComFromCapRad, kMaxCombatComFromCapRad);
			return m_visualYawOffsetCw;
		}

		// Pelvis-aware waist-twist clamp (call AFTER sampling displayedPose and BEFORE ApplyToPose):
		// GASP Stand_Turn_135/180 clips bake up to -48..-69 deg of C_Hips trail behind COM while
		// Foot 2 swings around. Clamping the ACTUAL world pelvis heading (heading + offset + clipHipsYawCw)
		// to within +-maxPelvisTwistRad (~48 deg -> <= 12 deg per vertebra across 4-bone spine)
		// of camYaw AND within +-52 deg of capsule heading eliminates spacesuit/torso stretching.
		float ClampCombatPelvisTwist(
			float capsuleHeadingRad,
			float camYawRad,
			float clipHipsYawCw,
			float maxPelvisTwistRad = 0.84f) noexcept
		{
			const float curHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			const float maxTwist = std::clamp(maxPelvisTwistRad, 0.60f, 1.35f);
			const float realPelvisWorldYaw = warp_detail::Wrap2Pi(curHeading + m_visualYawOffsetCw + clipHipsYawCw);
			const float realWaistTwistCw = warp_detail::WrapPi(camYawRad - realPelvisWorldYaw);
			if (std::abs(realWaistTwistCw) > maxTwist) {
				const float excess = realWaistTwistCw - std::copysign(maxTwist, realWaistTwistCw);
				m_visualYawOffsetCw = warp_detail::WrapPi(m_visualYawOffsetCw + excess);
			}
			// Hard capsule-relative pelvis guard: never let real pelvis spin > 52 deg (0.91 rad) away
			// from Starfield's capsule/upper-body heading even if camera lags 120-180 deg off-axis.
			const float maxCapTwist = std::max(maxTwist, kMaxCombatComFromCapRad);
			const float capRelPelvisCw = warp_detail::WrapPi(m_visualYawOffsetCw + clipHipsYawCw);
			if (std::abs(capRelPelvisCw) > maxCapTwist) {
				const float capExcess = capRelPelvisCw - std::copysign(maxCapTwist, capRelPelvisCw);
				m_visualYawOffsetCw = warp_detail::WrapPi(m_visualYawOffsetCw - capExcess);
			}
			return m_visualYawOffsetCw;
		}

		// Advances world-space horizontal XY translation decoupling (UE 5.8 AnimNode_OffsetRootBone
		// translation mode). Absorbs residual speed differences between capsule motion and clip root
		// speed into a critically-damped world-space root offset so planted feet stay locked instead
		// of sliding, while never pushing the mesh forward into solid walls when the capsule is blocked.
		// When isIdleOrStopping is true (UE 5.8 Get_OffsetRootTranslationHalfLife), tightens the
		// critically-damped half-life so stops settle dead-center on the capsule without lingering lag.
		float UpdateTranslation(
			float          capX,
			float          capY,
			float          clipRootSpeedMps,
			float          playRate,
			OffsetRootMode mode,
			bool           allowWideLimit,
			float          deltaTime,
			const Config&  cfg = {},
			bool           isIdleOrStopping = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			if (!std::isfinite(capX) || !std::isfinite(capY)) {
				return PosOffsetMagnitude();
			}
			if (!m_hasPrevPos) {
				m_prevCapX = capX;
				m_prevCapY = capY;
				m_hasPrevPos = true;
				return PosOffsetMagnitude();
			}

			const float dCapX = capX - m_prevCapX;
			const float dCapY = capY - m_prevCapY;
			m_prevCapX = capX;
			m_prevCapY = capY;

			const float capDist = warp_detail::FastHypot(dCapX, dCapY);
			// Guard against teleports / cell transitions (> 2.0 m in one frame).
			if (!std::isfinite(capDist) || capDist > 2.0f) {
				m_worldPosOffX = 0.0f;
				m_worldPosOffY = 0.0f;
				m_worldPosVelX = 0.0f;
				m_worldPosVelY = 0.0f;
				m_prevCapDirX = 0.0f;
				m_prevCapDirY = 0.0f;
				m_prevCapSpeed = 0.0f;
				m_hasPrevCapMotion = false;
				m_wallSlideHoldSec = 0.0f;
				m_activePosLimitM = 0.0f;
				return 0.0f;
			}

			if (m_wallSlideHoldSec > 0.0f) {
				m_wallSlideHoldSec = std::max(0.0f, m_wallSlideHoldSec - dt);
			}
			const float capSpeed = (dt > 1e-5f) ? (capDist / dt) : 0.0f;
			float curDirX = 0.0f;
			float curDirY = 0.0f;
			if (capDist > 1e-4f) {
				const float invCap = 1.0f / capDist;
				curDirX = dCapX * invCap;
				curDirY = dCapY * invCap;
				// Detect abrupt obstacle / wall-slide impacts (sudden >45% speed loss or >45 deg
				// lateral deflection in a single frame) so clipDist > capDist never launches the mesh
				// sideways along the wall slide vector.
				if (m_hasPrevCapMotion && m_prevCapSpeed > 0.80f) {
					const float dirDot = curDirX * m_prevCapDirX + curDirY * m_prevCapDirY;
					if (capSpeed < m_prevCapSpeed * 0.55f || dirDot < 0.70f) {
						m_wallSlideHoldSec = 0.16f;
					}
				}
				m_prevCapDirX = curDirX;
				m_prevCapDirY = curDirY;
				m_prevCapSpeed = capSpeed;
				m_hasPrevCapMotion = true;
			} else {
				m_prevCapSpeed = 0.0f;
				m_hasPrevCapMotion = false;
			}

			if (mode == OffsetRootMode::kAccumulate && dt > 1e-5f) {
				// Wall-safe accumulation: only absorb clip-vs-capsule speed difference while the
				// capsule is actually translating; bound forward lead (clipDist > capDist) so sliding
				// along walls or decelerating into turns never shoves the mesh ahead of the capsule.
				if (capDist > 1e-4f && std::isfinite(clipRootSpeedMps) && std::isfinite(playRate)) {
					const float clipDist = std::max(0.0f, clipRootSpeedMps * playRate) * dt;
					float deltaDist = clipDist - capDist;
					if (deltaDist > 0.0f) {
						if (m_wallSlideHoldSec > 0.0f) {
							deltaDist = 0.0f;
						} else {
							const float fwdProj = m_worldPosOffX * curDirX + m_worldPosOffY * curDirY;
							const float fwdHeadroom = 1.0f - warp_detail::Smoothstep(0.055f, 0.095f, fwdProj);
							deltaDist = std::min({ deltaDist, 0.80f * dt, capDist * 1.15f }) * fwdHeadroom;
						}
					}
					m_worldPosOffX += curDirX * deltaDist;
					m_worldPosOffY += curDirY * deltaDist;
				}
				const float hl = isIdleOrStopping ? cfg.posIdleStopHalfLifeSec : cfg.posAccumulateHalfLifeSec;
				warp_detail::DecayCriticallyDamped(m_worldPosOffX, m_worldPosVelX, hl, dt);
				warp_detail::DecayCriticallyDamped(m_worldPosOffY, m_worldPosVelY, hl, dt);
			} else if (dt > 1e-5f) {
				// Steady cruise / idle / settled stop (Interpolate mode): bleed any residual offset cleanly to (0, 0).
				const float hl = isIdleOrStopping ? cfg.posIdleStopHalfLifeSec : cfg.posInterpolateHalfLifeSec;
				warp_detail::DecayCriticallyDamped(m_worldPosOffX, m_worldPosVelX, hl, dt);
				warp_detail::DecayCriticallyDamped(m_worldPosOffY, m_worldPosVelY, hl, dt);
			}

			// Radial C1-continuous soft-knee clamp with smooth downward limit contraction so
			// leaving a wide-limit turn/stop into cruise/idle never causes a 1-frame snap.
			const float targetLimit = allowWideLimit
				? cfg.maxPosOffsetTurnM
				: (isIdleOrStopping ? cfg.maxPosOffsetIdleM : cfg.maxPosOffsetNormalM);
			if (m_activePosLimitM <= 1e-4f || targetLimit >= m_activePosLimitM) {
				m_activePosLimitM = targetLimit;
			} else if (dt > 1e-5f) {
				const float shrinkAlpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.04f, cfg.posIdleStopHalfLifeSec));
				m_activePosLimitM += (targetLimit - m_activePosLimitM) * shrinkAlpha;
			}
			const float limit = m_activePosLimitM;
			const float mag = warp_detail::FastHypot(m_worldPosOffX, m_worldPosOffY);
			if (mag > limit * 0.75f && mag > 1e-5f) {
				const float clamped = warp_detail::SoftClampKnee(mag, limit * 0.75f, limit);
				const float scale = clamped / mag;
				m_worldPosOffX *= scale;
				m_worldPosOffY *= scale;
				m_worldPosVelX *= scale;
				m_worldPosVelY *= scale;
			} else if (mag < 1e-4f && warp_detail::FastHypot(m_worldPosVelX, m_worldPosVelY) < 1e-3f) {
				m_worldPosOffX = 0.0f;
				m_worldPosOffY = 0.0f;
				m_worldPosVelX = 0.0f;
				m_worldPosVelY = 0.0f;
			}
			return warp_detail::FastHypot(m_worldPosOffX, m_worldPosOffY);
		}

		// Applies visual yaw offset to COM (before OrientationWarper so lower-body warp rotates around pelvis).
		void ApplyToPose(std::vector<Matching::InertialPoseJoint>& ioPose, int comJoint) const noexcept
		{
			if (comJoint < 0 || static_cast<std::size_t>(comJoint) >= ioPose.size()) {
				return;
			}
			if (std::abs(m_visualYawOffsetCw) >= 1e-5f) {
				auto& com = ioPose[static_cast<std::size_t>(comJoint)];
				const float zAngleCcw = -m_visualYawOffsetCw;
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
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comJoint,
			float                                     capsuleHeadingRad) const noexcept
		{
			if (comJoint < 0 || static_cast<std::size_t>(comJoint) >= ioPose.size()) {
				return;
			}
			if (std::abs(m_worldPosOffX) < 1e-5f && std::abs(m_worldPosOffY) < 1e-5f) {
				return;
			}
			const float c = std::cos(capsuleHeadingRad);
			const float s = std::sin(capsuleHeadingRad);
			auto& com = ioPose[static_cast<std::size_t>(comJoint)];
			com.pos[0] += m_worldPosOffX * c - m_worldPosOffY * s;
			com.pos[1] += m_worldPosOffX * s + m_worldPosOffY * c;
		}

		[[nodiscard]] float VisualYawOffsetCw() const noexcept { return m_visualYawOffsetCw; }
		[[nodiscard]] float WorldPosOffsetX() const noexcept { return m_worldPosOffX; }
		[[nodiscard]] float WorldPosOffsetY() const noexcept { return m_worldPosOffY; }
		[[nodiscard]] float PosOffsetMagnitude() const noexcept { return warp_detail::FastHypot(m_worldPosOffX, m_worldPosOffY); }

		[[nodiscard]] float VisualWorldHeading(float capsuleHeadingRad) const noexcept
		{
			return warp_detail::Wrap2Pi(capsuleHeadingRad + m_visualYawOffsetCw);
		}

		// Preview of stationary offset after absorbing current frame's capsule delta (zero 1-frame
		// wind-up jitter when computing camErrCw before UpdateCombatStationary runs).
		[[nodiscard]] float AbsorbedYawOffsetCw(float capsuleHeadingRad) const noexcept
		{
			if (!m_hasPrevHeading) {
				return m_visualYawOffsetCw;
			}
			const float curHeading = warp_detail::Wrap2Pi(capsuleHeadingRad);
			const float dCapsuleCw = warp_detail::WrapPi(curHeading - m_prevCapsuleHeading);
			if (std::abs(dCapsuleCw) > 1.05f) {
				return 0.0f;
			}
			return warp_detail::WrapPi(m_visualYawOffsetCw - dCapsuleCw);
		}

	private:
		float m_visualYawOffsetCw = 0.0f;
		float m_visualYawVelCw = 0.0f;
		float m_bodyYawRate = 0.0f;
		bool  m_cameraBraking = false;
		float m_activeYawLimitRad = 0.0f;
		float m_prevCapsuleHeading = 0.0f;
		bool  m_hasPrevHeading = false;
		float m_worldPosOffX = 0.0f;
		float m_worldPosOffY = 0.0f;
		float m_worldPosVelX = 0.0f;
		float m_worldPosVelY = 0.0f;
		float m_prevCapX = 0.0f;
		float m_prevCapY = 0.0f;
		bool  m_hasPrevPos = false;
		float m_prevCapDirX = 0.0f;
		float m_prevCapDirY = 0.0f;
		float m_prevCapSpeed = 0.0f;
		bool  m_hasPrevCapMotion = false;
		float m_wallSlideHoldSec = 0.0f;
		float m_activePosLimitM = 0.0f;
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
			float interpHalfLifeSec = 0.085f;   // lower-body warp smoothing
		};

		void Reset() noexcept
		{
			m_warpAngleCw = 0.0f;
		}

		// Pure stateless target orientation-warp angle (CW rad) for a single clip slot.
		[[nodiscard]] static float ComputeTargetWarpCw(
			float         actualVelX,
			float         actualVelY,
			float         visualWorldHeading,
			float         clipLocalVelX,
			float         clipLocalVelY,
			float         enableWeight,
			const Config& cfg = {}) noexcept
		{
			const float speed = warp_detail::FastHypot(actualVelX, actualVelY);
			const float clipDisp = warp_detail::FastHypot(clipLocalVelX, clipLocalVelY);
			if (enableWeight <= 0.01f || speed <= cfg.minSpeedMps || clipDisp <= 0.06f) {
				return 0.0f;
			}
			const float speedAlpha = std::clamp(
				(speed - cfg.minSpeedMps) / std::max(0.05f, cfg.fullSpeedMps - cfg.minSpeedMps),
				0.0f, 1.0f);
			// Starfield CW heading of actual world velocity -> actor-local angle relative to visual facing.
			const float actualVelYaw = std::atan2(actualVelX, actualVelY);
			const float actualLocalCw = warp_detail::WrapPi(actualVelYaw - visualWorldHeading);
			// Clip's authored travel direction in actor-local space (+X right, +Y forward => CW atan2(x, y)).
			const float clipLocalCw = std::atan2(clipLocalVelX, clipLocalVelY);
			const float rawErrCw = warp_detail::WrapPi(actualLocalCw - clipLocalCw);

			// Fade out near exact +-180 deg opposing error so we never snap left/right across the seam.
			const float absErr = std::abs(rawErrCw);
			const float seamFade = (absErr > 2.2f)
				? std::clamp((warp_detail::kPi - absErr) / (warp_detail::kPi - 2.2f), 0.0f, 1.0f)
				: 1.0f;

			return std::clamp(rawErrCw, -cfg.maxWarpRad, cfg.maxWarpRad) *
			       speedAlpha * seamFade * std::clamp(enableWeight, 0.0f, 1.0f);
		}

		// Advances a per-slot orientation-warp angle smoothly toward ComputeTargetWarpCw().
		static float StepWarpAngle(
			float&        ioWarpAngleCw,
			float         actualVelX,
			float         actualVelY,
			float         visualWorldHeading,
			float         clipLocalVelX,
			float         clipLocalVelY,
			float         enableWeight,
			float         deltaTime,
			const Config& cfg = {},
			std::optional<float>* hipWarpCw = nullptr,
			bool          cameraSteering = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float targetWarpCw = ComputeTargetWarpCw(
				actualVelX, actualVelY, visualWorldHeading,
				clipLocalVelX, clipLocalVelY, enableWeight, cfg);
			const float alpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.01f, cfg.interpHalfLifeSec));
			if (hipWarpCw) {
				// Split the same filtered correction between the root and hips.
				// Initialize a new slot from its entry warp. Keep the split smooth
				// through camera release and an immediate switch to key steering.
				const float old = hipWarpCw->value_or(cameraSteering ? ioWarpAngleCw : 0.0f);
				const float hip = old + ((cameraSteering ? targetWarpCw : 0.0f) - old) * alpha;
				*hipWarpCw = std::abs(hip) < 1e-4f ? 0.0f : hip;
			}
			ioWarpAngleCw += (targetWarpCw - ioWarpAngleCw) * alpha;
			if (std::abs(ioWarpAngleCw) < 1e-4f) {
				ioWarpAngleCw = 0.0f;
			}
			return ioWarpAngleCw;
		}

		// Applies a known orientation-warp angle directly to COM + spine chain joints (shared by AoS & SoA paths).
		static void ApplyWarpAngleToChain(
			Matching::InertialPoseJoint&       ioCom,
			Matching::InertialPoseJoint* const ioSpines[],
			int                                spineCount,
			float                              warpAngleCw,
			const Config&                      cfg = {}) noexcept
		{
			if (std::abs(warpAngleCw) < 1e-4f) {
				return;
			}

			// Snapshot pre-warp actor-space world rotations along COM -> C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest.
			// CRITICAL (Starfield skeleton_female.rig): C_Spine's parent is COM, NOT C_Hips.
			// C_Hips is a sibling branch under COM with a 180-deg flipped bind pose pointing downward (-Z).
			float comW[4];
			for (int k = 0; k < 4; ++k) comW[k] = ioCom.rot[k];

			float oldSpineW[4][4]{};
			float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int i = 0; i < spineCount; ++i) {
				Matching::detail::QuatMul(curW, ioSpines[i]->rot, oldSpineW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldSpineW[i][k];
			}

			// 1. Rotate COM (pelvis + legs) toward actual travel direction around actor +Z.
			//    Reuse half-angle sin/cos directly via double-angle identity for XY rotation (zero extra trig)
			//    and specialized pure-Z left quaternion multiply `(0, 0, sz, cw) * q`.
			const float warpCcw = -warpAngleCw;
			const float halfWarp = 0.5f * warpCcw;
			const float wz = std::sin(halfWarp);
			const float ww = std::cos(halfWarp);
			{
				const float c = ww * ww - wz * wz;
				const float s = 2.0f * ww * wz;
				const float x = ioCom.pos[0];
				const float y = ioCom.pos[1];
				ioCom.pos[0] = x * c - y * s;
				ioCom.pos[1] = x * s + y * c;
			}
			auto mulYawZLeft = [](float sz, float cw, const float q[4], float out[4]) noexcept {
				out[0] = cw * q[0] - sz * q[1];
				out[1] = cw * q[1] + sz * q[0];
				out[2] = cw * q[2] + sz * q[3];
				out[3] = cw * q[3] - sz * q[2];
			};
			float newComW[4];
			mulYawZLeft(wz, ww, comW, newComW);
			for (int k = 0; k < 4; ++k) ioCom.rot[k] = newComW[k];

			// 2. Counter-rotate spine chain evenly in actor-space +Z so upper torso & head stay facing forward.
			//    Step residual yaw incrementally via complex multiply (1 sin/cos for the entire chain instead of 4).
			if (spineCount <= 0) {
				return;
			}
			const float halfStep = -0.5f * warpCcw * (cfg.spineCounterFraction / static_cast<float>(spineCount));
			const float stepZ = std::sin(halfStep);
			const float stepW = std::cos(halfStep);
			float resZ = wz;
			float resW = ww;

			float newParentW[4]{ newComW[0], newComW[1], newComW[2], newComW[3] };
			for (int i = 0; i < spineCount; ++i) {
				const float nextZ = resZ * stepW + resW * stepZ;
				const float nextW = resW * stepW - resZ * stepZ;
				resZ = nextZ;
				resW = nextW;

				float desiredW[4];
				mulYawZLeft(resZ, resW, oldSpineW[i], desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Matching::detail::QuatMul(invParent, desiredW, ioSpines[i]->rot);
				for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
			}
		}

		static void ApplyWarpAngleToPose(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const SpineChainIndices&                  chain,
			float                                     warpAngleCw,
			const Config&                             cfg = {}) noexcept
		{
			if (std::abs(warpAngleCw) < 1e-4f || !chain.Valid() ||
			    static_cast<std::size_t>(chain.com) >= ioPose.size()) {
				return;
			}
			Matching::InertialPoseJoint* spines[4]{};
			int spineCount = 0;
			for (int idx : chain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < ioPose.size()) {
					spines[spineCount++] = &ioPose[static_cast<std::size_t>(idx)];
				}
			}
			ApplyWarpAngleToChain(ioPose[static_cast<std::size_t>(chain.com)], spines, spineCount, warpAngleCw, cfg);
		}

		// Computes and applies lower-body orientation warping + actor-space Z spine counter-rotation.
		//   actualVelX/Y       : smoothed world capsule velocity (m/s)
		//   visualWorldHeading : capsuleHeading + OffsetRootBone::VisualYawOffsetCw()
		//   clipLocalVelX/Y    : clip's own authored root displacement vector in actor-local space
		//   enableWeight       : [0..1] gate (e.g. attenuated near zero-speed plant apex)
		float UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const SpineChainIndices&                  chain,
			float                                     actualVelX,
			float                                     actualVelY,
			float                                     visualWorldHeading,
			float                                     clipLocalVelX,
			float                                     clipLocalVelY,
			float                                     enableWeight,
			float                                     deltaTime,
			const Config&                             cfg = {}) noexcept
		{
			const float w = StepWarpAngle(
				m_warpAngleCw, actualVelX, actualVelY, visualWorldHeading,
				clipLocalVelX, clipLocalVelY, enableWeight, deltaTime, cfg);
			ApplyWarpAngleToPose(ioPose, chain, w, cfg);
			return w;
		}

		[[nodiscard]] float WarpAngleCw() const noexcept { return m_warpAngleCw; }

	private:
		float m_warpAngleCw = 0.0f;
	};

	// Engine-free loader & mesh-space additive blender for UE 5.8 GASP M_Relaxed_{Walk,Run}_Pose_Lean_*
	// binary pose libraries (.mmlp v1, generated by tools/retarget_gasp/build_holstered_set.py).
	// Applies exact UE 5.8 AAT_RotationOffsetMeshSpace rotation deltas across the 16 Starfield upper-body
	// bones rooted under COM (C_Waist, C_Spine..C_Head, L/R_Clavicle..Wrist), leaving lower-body
	// Foot-Lock IK & Terrain IK unchanged.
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
			std::int32_t parentEntry = -1;  // -1 => direct child of COM; otherwise index into m_bones
			int          ozzIndex = -1;     // resolved runtime skeleton index
			bool         isHead = false;    // true for C_Neck, C_Neck1, C_Head (separated from body lean when AimOffset active)
		};

		void Clear() noexcept
		{
			m_bones.clear();
			m_deltas.clear();
			m_loaded = false;
			m_boundCount = 0;
		}

		bool LoadFromFile(const std::filesystem::path& path, std::string& outError)
		{
			std::ifstream in(path, std::ios::binary);
			if (!in) {
				Clear();
				outError = "failed to open " + path.string();
				return false;
			}

			return LoadFromStream(in, outError);
		}

		bool LoadFromStream(std::istream& in, std::string& outError)
		{
			Clear();
			char magic[4]{};
			std::uint32_t version = 0, poseCount = 0, boneCount = 0;
			in.read(magic, 4);
			in.read(reinterpret_cast<char*>(&version), sizeof(version));
			in.read(reinterpret_cast<char*>(&poseCount), sizeof(poseCount));
			in.read(reinterpret_cast<char*>(&boneCount), sizeof(boneCount));
			if (!in || std::memcmp(magic, "MMLP", 4) != 0 || version != 1u) {
				outError = "invalid MMLP header or version";
				return false;
			}
			if (poseCount != kPoseCount || boneCount == 0u || boneCount > 64u) {
				outError = "unexpected MMLP poseCount or boneCount";
				return false;
			}

			m_bones.resize(boneCount);
			for (std::uint32_t b = 0; b < boneCount; ++b) {
				char rawName[32]{};
				std::int32_t parentEntry = -1;
				in.read(rawName, sizeof(rawName));
				in.read(reinterpret_cast<char*>(&parentEntry), sizeof(parentEntry));
				if (!in || parentEntry < -1 || parentEntry >= static_cast<std::int32_t>(b)) {
					Clear();
					outError = "corrupt MMLP bone table (must be topological parent-first)";
					return false;
				}
				rawName[31] = '\0';
				m_bones[b].name = rawName;
				m_bones[b].parentEntry = parentEntry;
				m_bones[b].ozzIndex = -1;
			}

			m_deltas.resize(static_cast<std::size_t>(poseCount) * boneCount);
			in.read(reinterpret_cast<char*>(m_deltas.data()),
				static_cast<std::streamsize>(m_deltas.size() * sizeof(std::array<float, 4>)));
			if (!in) {
				Clear();
				outError = "truncated MMLP delta table";
				return false;
			}

			for (auto& q : m_deltas) {
				const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
				if (!std::isfinite(n2) || n2 < 0.5f) {
					Clear();
					outError = "non-unit quaternion in MMLP";
					return false;
				}
				Matching::detail::QuatNormalize(q.data());
				if (q[3] < 0.0f) {
					for (float& c : q) c = -c;
				}
			}

			m_loaded = true;
			return true;
		}

			// Resolves MMLP bone names against the live skeleton joint list (case-insensitive).
		std::size_t BindSkeleton(const std::vector<std::string>& jointNames)
		{
			m_boundCount = 0;
			for (auto& b : m_bones) {
				b.ozzIndex = -1;
				const std::string want = Math::ToLower(b.name);
				b.isHead = (want == "c_neck" || want == "c_neck1" || want == "c_head");
				for (std::size_t i = 0; i < jointNames.size(); ++i) {
					if (Math::ToLower(jointNames[i]) == want) {
						b.ozzIndex = static_cast<int>(i);
						++m_boundCount;
						break;
					}
				}
			}
			return m_boundCount;
		}

		[[nodiscard]] bool IsLoaded() const noexcept { return m_loaded; }
		[[nodiscard]] bool IsReady() const noexcept { return m_loaded && m_boundCount >= 5; }
		[[nodiscard]] std::size_t BoneCount() const noexcept { return m_bones.size(); }
		[[nodiscard]] std::size_t BoundBoneCount() const noexcept { return m_boundCount; }
		[[nodiscard]] const std::vector<BoneEntry>& Bones() const noexcept { return m_bones; }

		// Mutates precomputed actor-space world rotations `ioWorld[0..n-1]` in place with the
		// 2D Walk<->Run additive lean deltas so a fused Lean+AimOffset pass needs only 1 FK + 1 Inv-FK.
		void ApplyWorldDeltasInPlace(
			__m128*     ioWorld,
			__m128      comQ,
			std::size_t poseSize,
			float       leanX,
			float       leanY,
			float       gaitAlpha,
			float       headLeanWeight = 1.0f) const noexcept
		{
			const float lx = std::clamp(leanX, -1.0f, 1.0f);
			const float ly = std::clamp(leanY, -1.0f, 1.0f);
			const float absX = std::abs(lx);
			const float absY = std::abs(ly);
			if (absX < 1e-4f && absY < 1e-4f) {
				return;
			}
			const float ga = std::clamp(gaitAlpha, 0.0f, 1.0f);
			const float headW = std::clamp(headLeanWeight, 0.0f, 1.0f);
			const std::size_t n = m_bones.size();

			const std::uint32_t latWalkSlot = (lx < 0.0f) ? kWalkL : kWalkR;
			const std::uint32_t latRunSlot = (lx < 0.0f) ? kRunL : kRunR;
			const std::uint32_t lonWalkSlot = (ly > 0.0f) ? kWalkF : kWalkB;
			const std::uint32_t lonRunSlot = (ly > 0.0f) ? kRunF : kRunB;

			const auto* const latWalkBase = m_deltas.data() + static_cast<std::size_t>(latWalkSlot) * n;
			const auto* const latRunBase = m_deltas.data() + static_cast<std::size_t>(latRunSlot) * n;
			const auto* const lonWalkBase = m_deltas.data() + static_cast<std::size_t>(lonWalkSlot) * n;
			const auto* const lonRunBase = m_deltas.data() + static_cast<std::size_t>(lonRunSlot) * n;
			const bool hasLat = (absX >= 1e-4f);
			const bool hasLon = (absY >= 1e-4f);

			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
					ioWorld[i] = (b.parentEntry < 0) ? comQ : ioWorld[static_cast<std::size_t>(b.parentEntry)];
					continue;
				}
				const float boneScale = b.isHead ? headW : 1.0f;
				const float effAbsX = hasLat ? (absX * boneScale) : 0.0f;
				const float effAbsY = hasLon ? (absY * boneScale) : 0.0f;
				if (effAbsX < 1e-4f && effAbsY < 1e-4f) {
					continue;
				}
				if (effAbsX >= 1e-4f && effAbsY >= 1e-4f) {
					const __m128 dqLat = warp_detail::QuatLeanBlendFromIdentSimd(
						latWalkBase[i].data(), latRunBase[i].data(), ga, effAbsX);
					const __m128 dqLon = warp_detail::QuatLeanBlendFromIdentSimd(
						lonWalkBase[i].data(), lonRunBase[i].data(), ga, effAbsY);
					const __m128 dqMesh = warp_detail::QuatMulSimd(dqLon, dqLat);
					ioWorld[i] = warp_detail::QuatMulSimd(dqMesh, ioWorld[i]);
				} else if (effAbsX >= 1e-4f) {
					const __m128 dqLat = warp_detail::QuatLeanBlendFromIdentSimd(
						latWalkBase[i].data(), latRunBase[i].data(), ga, effAbsX);
					ioWorld[i] = warp_detail::QuatMulSimd(dqLat, ioWorld[i]);
				} else {
					const __m128 dqLon = warp_detail::QuatLeanBlendFromIdentSimd(
						lonWalkBase[i].data(), lonRunBase[i].data(), ga, effAbsY);
					ioWorld[i] = warp_detail::QuatMulSimd(dqLon, ioWorld[i]);
				}
			}
		}

		// Applies 2D diamond-blended UE 5.8 Mesh-Space Rotation Additive leans across all bound upper-body bones:
		//   leanX          : [-1, +1] (-1 = full Left curve bank, +1 = full Right curve bank)
		//   leanY          : [-1, +1] (+1 = full Forward accel lean, -1 = full Backward brake lean)
		//   gaitAlpha      : [ 0,  1] (0 = M_Relaxed_Walk_Pose_Lean_*, 1 = M_Relaxed_Run_Pose_Lean_*)
		//   headLeanWeight : [ 0,  1] separates head lean (C_Neck..C_Head) from body lean so active
		//                      AimOffset never double-rotates the head (exact UE 5.8 ABP behavior).
		void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comOzzIndex,
			float                                     leanX,
			float                                     leanY,
			float                                     gaitAlpha,
			float                                     headLeanWeight = 1.0f) const noexcept
		{
			if (!IsReady() || comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
				return;
			}
			const float lx = std::clamp(leanX, -1.0f, 1.0f);
			const float ly = std::clamp(leanY, -1.0f, 1.0f);
			if (std::abs(lx) < 1e-4f && std::abs(ly) < 1e-4f) {
				return;
			}
			const std::size_t n = m_bones.size();
			if (n > 64) {
				return;
			}

			const std::size_t poseSize = ioPose.size();
			const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);

			// 1. Snapshot pre-additive actor-space world rotations for every entry in topological order.
			alignas(16) __m128 worldW[64];
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				const __m128 parentW = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
					worldW[i] = warp_detail::QuatMulSimd(
						parentW, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
				} else {
					worldW[i] = parentW;
				}
			}

			// 2. Apply 2D Walk<->Run mesh-space deltas in-place and convert back to joint-local space.
			ApplyWorldDeltasInPlace(worldW, comQ, poseSize, lx, ly, gaitAlpha, headLeanWeight);
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
					continue;
				}
				const __m128 parentNew = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
				const __m128 localQ = warp_detail::QuatNormalizeFastSimd(
					warp_detail::QuatMulSimd(warp_detail::QuatConjSimd(parentNew), worldW[i]));
				_mm_storeu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot, localQ);
			}
		}

	private:
		std::vector<BoneEntry>            m_bones;
		std::vector<std::array<float, 4>> m_deltas;  // [poseSlot * boneCount + boneIdx]
		bool                              m_loaded = false;
		std::size_t                       m_boundCount = 0;
	};

	// Engine-free loader & 2D bilinear mesh-space additive blender for UE 5.8 GASP
	// M_Neutral_AO_{Stand,Crouch}_X{-135..+135}_Y{-90..+90} binary AimOffset grids (.mmao v1,
	// generated by tools/retarget_gasp/build_holstered_set.py).
	// Applies exact UE 5.8 AAT_RotationOffsetMeshSpace upper-body look deltas across spine,
	// clavicles, arms, neck, and head while leaving lower-body Foot-Lock IK unchanged.
	class AdditiveAimOffsetLibrary
	{
	public:
		struct BoneEntry
		{
			std::string  name;
			std::int32_t parentEntry = -1;  // -1 => direct child of COM; otherwise index into m_bones
			int          ozzIndex = -1;     // resolved runtime skeleton index
			bool         isHead = false;    // true for C_Neck, C_Neck1, C_Head
			float        cascadeAlpha = 0.0f; // 0=torso spring, 0.45=C_Neck, 0.78=C_Neck1, 1.0=C_Head
		};

		void Clear() noexcept
		{
			m_yawDeg.clear();
			m_pitchDeg.clear();
			m_bones.clear();
			m_deltas.clear();
			m_stanceCount = 0;
			m_loaded = false;
			m_boundCount = 0;
			m_yawUniform = false;
			m_pitchUniform = false;
			m_yawMin = 0.0f;
			m_yawInvStep = 0.0f;
			m_pitchMin = 0.0f;
			m_pitchInvStep = 0.0f;
		}

		bool LoadFromFile(const std::filesystem::path& path, std::string& outError)
		{
			std::ifstream in(path, std::ios::binary);
			if (!in) {
				Clear();
				outError = "failed to open " + path.string();
				return false;
			}

			return LoadFromStream(in, outError);
		}

		bool LoadFromStream(std::istream& in, std::string& outError)
		{
			Clear();
			char magic[4]{};
			std::uint32_t version = 0, stanceCount = 0, yawCount = 0, pitchCount = 0, boneCount = 0;
			in.read(magic, 4);
			in.read(reinterpret_cast<char*>(&version), sizeof(version));
			in.read(reinterpret_cast<char*>(&stanceCount), sizeof(stanceCount));
			in.read(reinterpret_cast<char*>(&yawCount), sizeof(yawCount));
			in.read(reinterpret_cast<char*>(&pitchCount), sizeof(pitchCount));
			in.read(reinterpret_cast<char*>(&boneCount), sizeof(boneCount));
			if (!in || std::memcmp(magic, "MMAO", 4) != 0 || version != 1u) {
				outError = "invalid MMAO header or version";
				return false;
			}
			if (stanceCount == 0u || stanceCount > 4u || yawCount < 2u || yawCount > 17u ||
			    pitchCount < 2u || pitchCount > 9u || boneCount == 0u || boneCount > 64u) {
				outError = "unexpected MMAO grid dimensions";
				return false;
			}

			m_yawDeg.resize(yawCount);
			m_pitchDeg.resize(pitchCount);
			in.read(reinterpret_cast<char*>(m_yawDeg.data()), static_cast<std::streamsize>(yawCount * sizeof(float)));
			in.read(reinterpret_cast<char*>(m_pitchDeg.data()), static_cast<std::streamsize>(pitchCount * sizeof(float)));
			if (!in) {
				Clear();
				outError = "truncated MMAO axis tables";
				return false;
			}
			for (std::uint32_t i = 1; i < yawCount; ++i) {
				if (!std::isfinite(m_yawDeg[i - 1]) || !std::isfinite(m_yawDeg[i]) || m_yawDeg[i] <= m_yawDeg[i - 1]) {
					Clear();
					outError = "MMAO yaw axis must be strictly increasing";
					return false;
				}
			}
			for (std::uint32_t i = 1; i < pitchCount; ++i) {
				if (!std::isfinite(m_pitchDeg[i - 1]) || !std::isfinite(m_pitchDeg[i]) || m_pitchDeg[i] <= m_pitchDeg[i - 1]) {
					Clear();
					outError = "MMAO pitch axis must be strictly increasing";
					return false;
				}
			}

			m_bones.resize(boneCount);
			for (std::uint32_t b = 0; b < boneCount; ++b) {
				char rawName[32]{};
				std::int32_t parentEntry = -1;
				in.read(rawName, sizeof(rawName));
				in.read(reinterpret_cast<char*>(&parentEntry), sizeof(parentEntry));
				if (!in || parentEntry < -1 || parentEntry >= static_cast<std::int32_t>(b)) {
					Clear();
					outError = "corrupt MMAO bone table (must be topological parent-first)";
					return false;
				}
				rawName[31] = '\0';
				m_bones[b].name = rawName;
				m_bones[b].parentEntry = parentEntry;
				m_bones[b].ozzIndex = -1;
			}

			const std::size_t totalQuats =
				static_cast<std::size_t>(stanceCount) * pitchCount * yawCount * boneCount;
			m_deltas.resize(totalQuats);
			in.read(reinterpret_cast<char*>(m_deltas.data()),
				static_cast<std::streamsize>(totalQuats * sizeof(std::array<float, 4>)));
			if (!in) {
				Clear();
				outError = "truncated MMAO delta table";
				return false;
			}

			for (auto& q : m_deltas) {
				const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
				if (!std::isfinite(n2) || n2 < 0.5f) {
					Clear();
					outError = "non-unit quaternion in MMAO";
					return false;
				}
				Matching::detail::QuatNormalize(q.data());
				if (q[3] < 0.0f) {
					for (float& c : q) c = -c;
				}
			}

			m_stanceCount = stanceCount;
			auto detectUniform = [](const std::vector<float>& axis, bool& outUniform, float& outMin, float& outInvStep) noexcept {
				outUniform = false;
				outMin = axis.front();
				const float step = axis[1] - axis[0];
				if (step <= 1e-5f) return;
				for (std::size_t i = 2; i < axis.size(); ++i) {
					if (std::abs((axis[i] - axis[i - 1]) - step) > 1e-3f) {
						return;
					}
				}
				outUniform = true;
				outInvStep = 1.0f / step;
			};
			detectUniform(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep);
			detectUniform(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep);
			m_loaded = true;
			return true;
		}

		std::size_t BindSkeleton(const std::vector<std::string>& jointNames)
		{
			m_boundCount = 0;
			for (auto& b : m_bones) {
				b.ozzIndex = -1;
				const std::string want = Math::ToLower(b.name);
				b.isHead = (want == "c_neck" || want == "c_neck1" || want == "c_head");
				if (want == "c_head") {
					b.cascadeAlpha = 1.0f;
				} else if (want == "c_neck1") {
					b.cascadeAlpha = 0.78f;
				} else if (want == "c_neck") {
					b.cascadeAlpha = 0.45f;
				} else {
					b.cascadeAlpha = 0.0f;
				}
				for (std::size_t i = 0; i < jointNames.size(); ++i) {
					if (Math::ToLower(jointNames[i]) == want) {
						b.ozzIndex = static_cast<int>(i);
						++m_boundCount;
						break;
					}
				}
			}
			return m_boundCount;
		}

		[[nodiscard]] bool IsLoaded() const noexcept { return m_loaded; }
		[[nodiscard]] bool IsReady() const noexcept { return m_loaded && m_boundCount >= 5; }
		[[nodiscard]] std::uint32_t StanceCount() const noexcept { return m_stanceCount; }
		[[nodiscard]] std::size_t YawCount() const noexcept { return m_yawDeg.size(); }
		[[nodiscard]] std::size_t PitchCount() const noexcept { return m_pitchDeg.size(); }
		[[nodiscard]] std::size_t PoseCount() const noexcept { return static_cast<std::size_t>(m_stanceCount) * m_yawDeg.size() * m_pitchDeg.size(); }
		[[nodiscard]] std::size_t BoneCount() const noexcept { return m_bones.size(); }
		[[nodiscard]] std::size_t BoundBoneCount() const noexcept { return m_boundCount; }
		[[nodiscard]] const std::vector<BoneEntry>& Bones() const noexcept { return m_bones; }

		[[nodiscard]] bool MatchesLeanTopology(const AdditiveLeanLibrary& lean) const noexcept
		{
			const auto& lb = lean.Bones();
			if (lb.size() != m_bones.size()) {
				return false;
			}
			for (std::size_t i = 0; i < m_bones.size(); ++i) {
				if (lb[i].ozzIndex != m_bones[i].ozzIndex ||
				    lb[i].parentEntry != m_bones[i].parentEntry ||
				    lb[i].isHead != m_bones[i].isHead) {
					return false;
				}
			}
			return true;
		}

		// Applies 2D bilinear-interpolated UE 5.8 Mesh-Space Rotation Additive AimOffset:
		//   yawDeg      : [-135, +135] (+ = clockwise / looking over right shoulder)
		//   pitchDeg    : [-90, +90]   (+ = looking up, - = looking down)
		//   crouchAlpha : [0, 1]       (0 = Stand grid, 1 = Crouch grid)
		//   weight      : [0, 1]       overall additive blend weight
		//   headWeight  : [0, 1]       per-bone weight for C_Neck..C_Head (0 = yield head/neck)
		void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comOzzIndex,
			float                                     yawDeg,
			float                                     pitchDeg,
			float                                     crouchAlpha = 0.0f,
			float                                     weight = 1.0f,
			float                                     headWeight = 1.0f) const noexcept
		{
			ApplyToPoseCascaded(
				ioPose, comOzzIndex,
				yawDeg, pitchDeg,
				yawDeg, pitchDeg,
				crouchAlpha, weight, headWeight);
		}

		// Fused single-FK + single-InvFK path for UE 5.8 Lean (.mmlp) followed by Cascaded AimOffset (.mmao).
		// Mathematically identical to calling leanLib.ApplyToPose then aimOffsetLib.ApplyToPoseCascaded while
		// eliminating the redundant middle inverse-FK + forward-FK roundtrip over all 16 upper-body bones.
		void ApplyCombinedWithLean(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comOzzIndex,
			const AdditiveLeanLibrary&                leanLib,
			float                                     leanX,
			float                                     leanY,
			float                                     gaitAlpha,
			float                                     headLeanWeight,
			float                                     torsoYawDeg,
			float                                     torsoPitchDeg,
			float                                     headYawDeg,
			float                                     headPitchDeg,
			float                                     crouchAlpha = 0.0f,
			float                                     weight = 1.0f,
			float                                     headWeight = 1.0f) const noexcept
		{
			if (!IsReady() || !leanLib.IsReady() ||
			    comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
				return;
			}
			const float lx = std::clamp(leanX, -1.0f, 1.0f);
			const float ly = std::clamp(leanY, -1.0f, 1.0f);
			const bool leanActive = (std::abs(lx) >= 1e-4f || std::abs(ly) >= 1e-4f);
			const float wAll = std::clamp(weight, 0.0f, 1.0f);
			const bool aoActive =
				wAll >= 1e-4f &&
				std::isfinite(torsoYawDeg) && std::isfinite(torsoPitchDeg) &&
				std::isfinite(headYawDeg) && std::isfinite(headPitchDeg) &&
				(std::abs(torsoYawDeg) >= 0.05f || std::abs(torsoPitchDeg) >= 0.05f ||
				 std::abs(headYawDeg) >= 0.05f || std::abs(headPitchDeg) >= 0.05f);

			if (!leanActive && !aoActive) {
				return;
			}
			if (!aoActive) {
				leanLib.ApplyToPose(ioPose, comOzzIndex, lx, ly, gaitAlpha, headLeanWeight);
				return;
			}
			if (!leanActive) {
				ApplyToPoseCascaded(
					ioPose, comOzzIndex,
					torsoYawDeg, torsoPitchDeg,
					headYawDeg, headPitchDeg,
					crouchAlpha, wAll, headWeight);
				return;
			}
			if (!MatchesLeanTopology(leanLib)) {
				leanLib.ApplyToPose(ioPose, comOzzIndex, lx, ly, gaitAlpha, headLeanWeight);
				ApplyToPoseCascaded(
					ioPose, comOzzIndex,
					torsoYawDeg, torsoPitchDeg,
					headYawDeg, headPitchDeg,
					crouchAlpha, wAll, headWeight);
				return;
			}
			const std::size_t n = m_bones.size();
			if (n > 64) {
				return;
			}

			const std::size_t poseSize = ioPose.size();
			const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);
			alignas(16) __m128 worldW[64];
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				const __m128 parentW = (b.parentEntry < 0) ? comQ : worldW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
					worldW[i] = warp_detail::QuatMulSimd(
						parentW, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
				} else {
					worldW[i] = parentW;
				}
			}

			leanLib.ApplyWorldDeltasInPlace(worldW, comQ, poseSize, lx, ly, gaitAlpha, headLeanWeight);
			ApplyWorldAimAndWriteLocal(
				ioPose, comQ, worldW,
				torsoYawDeg, torsoPitchDeg,
				headYawDeg, headPitchDeg,
				crouchAlpha, wAll, headWeight);
		}

		// Cascaded Head->Chest Lead-Lag variant: samples torso/clavicle/arm bones at (torsoYawDeg, torsoPitchDeg)
		// and distributes cervical lead smoothly across C_Neck (45%), C_Neck1 (78%), and C_Head (100%)
		// toward (headYawDeg, headPitchDeg) in mesh space so the head leads turns by ~80-100 ms with zero crease.
		void ApplyToPoseCascaded(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comOzzIndex,
			float                                     torsoYawDeg,
			float                                     torsoPitchDeg,
			float                                     headYawDeg,
			float                                     headPitchDeg,
			float                                     crouchAlpha = 0.0f,
			float                                     weight = 1.0f,
			float                                     headWeight = 1.0f) const noexcept
		{
			if (!IsReady() || comOzzIndex < 0 || static_cast<std::size_t>(comOzzIndex) >= ioPose.size()) {
				return;
			}
			if (!std::isfinite(torsoYawDeg) || !std::isfinite(torsoPitchDeg) ||
			    !std::isfinite(headYawDeg) || !std::isfinite(headPitchDeg)) {
				return;
			}
			const float wAll = std::clamp(weight, 0.0f, 1.0f);
			if (wAll < 1e-4f ||
			    (std::abs(torsoYawDeg) < 0.05f && std::abs(torsoPitchDeg) < 0.05f &&
			     std::abs(headYawDeg) < 0.05f && std::abs(headPitchDeg) < 0.05f)) {
				return;
			}
			const std::size_t n = m_bones.size();
			if (n > 64) {
				return;
			}

			const std::size_t poseSize = ioPose.size();
			const __m128 comQ = _mm_loadu_ps(ioPose[static_cast<std::size_t>(comOzzIndex)].rot);
			alignas(16) __m128 oldW[64];
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				const __m128 parentOld = (b.parentEntry < 0) ? comQ : oldW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex >= 0 && static_cast<std::size_t>(b.ozzIndex) < poseSize) {
					oldW[i] = warp_detail::QuatMulSimd(
						parentOld, _mm_loadu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot));
				} else {
					oldW[i] = parentOld;
				}
			}

			ApplyWorldAimAndWriteLocal(
				ioPose, comQ, oldW,
				torsoYawDeg, torsoPitchDeg,
				headYawDeg, headPitchDeg,
				crouchAlpha, wAll, headWeight);
		}

	private:
		static void FindAxisBracket(
			const std::vector<float>& axis,
			bool                      uniform,
			float                     minVal,
			float                     invStep,
			float                     val,
			std::size_t&              i0,
			std::size_t&              i1,
			float&                    t) noexcept
		{
			const std::size_t cnt = axis.size();
			if (val <= axis.front()) {
				i0 = i1 = 0;
				t = 0.0f;
				return;
			}
			if (val >= axis.back()) {
				i0 = i1 = cnt - 1;
				t = 0.0f;
				return;
			}
			if (uniform) {
				const float pos = (val - minVal) * invStep;
				const std::size_t idx = std::min(static_cast<std::size_t>(pos), cnt - 2);
				i0 = idx;
				i1 = idx + 1;
				t = std::clamp(pos - static_cast<float>(idx), 0.0f, 1.0f);
				return;
			}
			for (std::size_t k = 0; k + 1 < cnt; ++k) {
				if (val <= axis[k + 1]) {
					i0 = k;
					i1 = k + 1;
					const float span = axis[k + 1] - axis[k];
					t = (span > 1e-5f) ? std::clamp((val - axis[k]) / span, 0.0f, 1.0f) : 0.0f;
					return;
				}
			}
			i0 = i1 = cnt - 1;
			t = 0.0f;
		}

		void ApplyWorldAimAndWriteLocal(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			__m128                                    comQ,
			const __m128                              oldW[64],
			float                                     torsoYawDeg,
			float                                     torsoPitchDeg,
			float                                     headYawDeg,
			float                                     headPitchDeg,
			float                                     crouchAlpha,
			float                                     wAll,
			float                                     headWeight) const noexcept
		{
			const std::size_t n = m_bones.size();
			const std::size_t poseSize = ioPose.size();
			const std::size_t yc = m_yawDeg.size();
			const std::size_t pc = m_pitchDeg.size();
			const float crouchA = (m_stanceCount >= 2u) ? std::clamp(crouchAlpha, 0.0f, 1.0f) : 0.0f;
			const bool onlyStand = (crouchA <= 1e-4f);
			const bool onlyCrouch = (crouchA >= 1.0f - 1e-4f);
			const float headW = std::clamp(headWeight, 0.0f, 1.0f);
			const auto* const deltaData = m_deltas.data();

			auto sampleBoneAt = [&](std::size_t boneIdx, float yaw, float pitch) noexcept -> __m128 {
				std::size_t y0 = 0, y1 = 0, p0 = 0, p1 = 0;
				float ty = 0.0f, tp = 0.0f;
				FindAxisBracket(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep, yaw, y0, y1, ty);
				FindAxisBracket(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep, pitch, p0, p1, tp);
				const float w00 = (1.0f - ty) * (1.0f - tp);
				const float w01 = ty * (1.0f - tp);
				const float w10 = (1.0f - ty) * tp;
				const float w11 = ty * tp;
				auto sampleStance = [&](std::size_t stance) noexcept -> __m128 {
					const std::size_t base00 = ((stance * pc + p0) * yc + y0) * n + boneIdx;
					const std::size_t base01 = ((stance * pc + p0) * yc + y1) * n + boneIdx;
					const std::size_t base10 = ((stance * pc + p1) * yc + y0) * n + boneIdx;
					const std::size_t base11 = ((stance * pc + p1) * yc + y1) * n + boneIdx;
					return warp_detail::QuatBilinearNlerp4Simd(
						deltaData[base00].data(), deltaData[base01].data(),
						deltaData[base10].data(), deltaData[base11].data(),
						w00, w01, w10, w11);
				};
				if (onlyStand) {
					return sampleStance(0);
				}
				if (onlyCrouch) {
					return sampleStance(1);
				}
				return warp_detail::QuatFastSlerpShortSimd(sampleStance(0), sampleStance(1), crouchA);
			};

			// Precompute torso bracket, bilinear weights, and base pointers once for all non-head bones.
			std::size_t ty0 = 0, ty1 = 0, tp0 = 0, tp1 = 0;
			float tty = 0.0f, ttp = 0.0f;
			FindAxisBracket(m_yawDeg, m_yawUniform, m_yawMin, m_yawInvStep, torsoYawDeg, ty0, ty1, tty);
			FindAxisBracket(m_pitchDeg, m_pitchUniform, m_pitchMin, m_pitchInvStep, torsoPitchDeg, tp0, tp1, ttp);
			const float tw00 = (1.0f - tty) * (1.0f - ttp);
			const float tw01 = tty * (1.0f - ttp);
			const float tw10 = (1.0f - tty) * ttp;
			const float tw11 = tty * ttp;
			const auto* const s0_00 = deltaData + ((0u * pc + tp0) * yc + ty0) * n;
			const auto* const s0_01 = deltaData + ((0u * pc + tp0) * yc + ty1) * n;
			const auto* const s0_10 = deltaData + ((0u * pc + tp1) * yc + ty0) * n;
			const auto* const s0_11 = deltaData + ((0u * pc + tp1) * yc + ty1) * n;
			const auto* const s1_00 = (!onlyStand) ? (deltaData + ((1u * pc + tp0) * yc + ty0) * n) : nullptr;
			const auto* const s1_01 = (!onlyStand) ? (deltaData + ((1u * pc + tp0) * yc + ty1) * n) : nullptr;
			const auto* const s1_10 = (!onlyStand) ? (deltaData + ((1u * pc + tp1) * yc + ty0) * n) : nullptr;
			const auto* const s1_11 = (!onlyStand) ? (deltaData + ((1u * pc + tp1) * yc + ty1) * n) : nullptr;
			const bool hasCascadeDelta =
				(std::abs(headYawDeg - torsoYawDeg) > 0.05f) ||
				(std::abs(headPitchDeg - torsoPitchDeg) > 0.05f);

			auto sampleTorsoBone = [&](std::size_t boneIdx) noexcept -> __m128 {
				if (onlyStand) {
					return warp_detail::QuatBilinearNlerp4Simd(
						s0_00[boneIdx].data(), s0_01[boneIdx].data(),
						s0_10[boneIdx].data(), s0_11[boneIdx].data(),
						tw00, tw01, tw10, tw11);
				}
				if (onlyCrouch) {
					return warp_detail::QuatBilinearNlerp4Simd(
						s1_00[boneIdx].data(), s1_01[boneIdx].data(),
						s1_10[boneIdx].data(), s1_11[boneIdx].data(),
						tw00, tw01, tw10, tw11);
				}
				const __m128 qStand = warp_detail::QuatBilinearNlerp4Simd(
					s0_00[boneIdx].data(), s0_01[boneIdx].data(),
					s0_10[boneIdx].data(), s0_11[boneIdx].data(),
					tw00, tw01, tw10, tw11);
				const __m128 qCrouch = warp_detail::QuatBilinearNlerp4Simd(
					s1_00[boneIdx].data(), s1_01[boneIdx].data(),
					s1_10[boneIdx].data(), s1_11[boneIdx].data(),
					tw00, tw01, tw10, tw11);
				return warp_detail::QuatFastSlerpShortSimd(qStand, qCrouch, crouchA);
			};

			alignas(16) __m128 newW[64];
			for (std::size_t i = 0; i < n; ++i) {
				const auto& b = m_bones[i];
				const __m128 parentNew = (b.parentEntry < 0) ? comQ : newW[static_cast<std::size_t>(b.parentEntry)];
				if (b.ozzIndex < 0 || static_cast<std::size_t>(b.ozzIndex) >= poseSize) {
					newW[i] = parentNew;
					continue;
				}

				const float boneW = wAll * (b.isHead ? headW : 1.0f);
				if (boneW < 1e-4f) {
					newW[i] = oldW[i];
				} else {
					const __m128 qCell = (hasCascadeDelta && b.cascadeAlpha > 1e-4f)
						? sampleBoneAt(
							i,
							torsoYawDeg + (headYawDeg - torsoYawDeg) * b.cascadeAlpha,
							torsoPitchDeg + (headPitchDeg - torsoPitchDeg) * b.cascadeAlpha)
						: sampleTorsoBone(i);
					const __m128 dqMesh = (boneW >= 1.0f - 1e-4f)
						? qCell
						: warp_detail::QuatFastSlerpFromIdentSimd(qCell, boneW);
					newW[i] = warp_detail::QuatMulSimd(dqMesh, oldW[i]);
				}

				const __m128 localQ = warp_detail::QuatNormalizeFastSimd(
					warp_detail::QuatMulSimd(warp_detail::QuatConjSimd(parentNew), newW[i]));
				_mm_storeu_ps(ioPose[static_cast<std::size_t>(b.ozzIndex)].rot, localQ);
			}
		}

		std::vector<float>                m_yawDeg;
		std::vector<float>                m_pitchDeg;
		std::vector<BoneEntry>            m_bones;
		std::vector<std::array<float, 4>> m_deltas;  // [((stance * pitchCount + pi) * yawCount + yi) * boneCount + bi]
		std::uint32_t                     m_stanceCount = 0;
		bool                              m_loaded = false;
		std::size_t                       m_boundCount = 0;
		bool                              m_yawUniform = false;
		bool                              m_pitchUniform = false;
		float                             m_yawMin = 0.0f;
		float                             m_yawInvStep = 0.0f;
		float                             m_pitchMin = 0.0f;
		float                             m_pitchInvStep = 0.0f;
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
	// above C_Hips so lower-body Foot-Lock IK & Stride Warping are completely unaffected.
	class AdditiveLeanAndLookController
	{
	public:
		struct Config
		{
			float turnLeanScale = 1.0f;
			float accelLeanScale = 1.0f;
			float cameraLookScale = 1.0f;
			float maxBankRollRad = 0.155f;       // ~8.9 deg athletic banking into smooth mouse-steered curves
			float bankGain = 0.0110f;            // rad per (rad/s * m/s) centripetal turn acceleration
			float maxAccelPitchRad = 0.070f;     // ~4.0 deg subtle forward lean (M_Relaxed_Run_Start already has authored lean)
			float maxBrakePitchRad = 0.065f;     // ~3.7 deg subtle brake lean-back (Run_Stop/Turn already have authored lean)
			float accelPitchGain = 0.0085f;      // rad per (m/s^2)
			float maxLookYawRad = 0.62f;         // ~35.5 deg smooth head+chest look-ahead
			float maxLookPitchUpRad = 0.72f;     // ~41 deg upward camera pitch (looking up at ships/buildings)
			float maxLookPitchDownRad = 0.58f;   // ~33 deg downward camera pitch (looking down at loot/consoles)
			float lookPitchGain = 0.85f;         // camera pitch tracking gain before smooth soft-clamp
			float leanHalfLifeSec = 0.095f;      // bank and pitch smoothing
			float lookHalfLifeSec = 0.090f;      // responsive yet natural head gaze anticipation
			float headLeadHalfLifeScale = 0.50f; // fast C_Neck..C_Head spring (~45ms Resp / ~60ms Smooth)
			float torsoLagHalfLifeScale = 1.25f; // slower C_Spine..C_Chest spring (~112ms Resp / ~150ms Smooth -> ~80-105ms lead)
			float maxHeadLeadYawDeg = 42.0f;     // soft anatomical cap on |headYaw - torsoYaw| during fast flicks
			float maxHeadLeadPitchDeg = 28.0f;   // soft anatomical cap on |headPitch - torsoPitch|
			float headCounterRollFrac = 0.50f;   // keeps head horizon-level while torso banks (BS_Relaxed_Lean_Head)
			// UE 5.8 mocap additive lean blendspace scaling (used when AdditiveLeanLibrary is bound):
			float mocapLatBaseGain = 0.28f;      // Walk-speed lateral turn sensitivity (rad/s -> BlendSpace X)
			float mocapLatSpeedGain = 0.055f;    // Additional lateral turn sensitivity per m/s up through Sprint
			float mocapLonAccelGain = 0.055f;    // Longitudinal accel/brake sensitivity (m/s^2 -> BlendSpace Y)
			float mocapMaxLonWeight = 0.55f;     // Cap so Start/Stop/Turn_180 authored leans aren't doubled
			// Anticipatory lateral turn-in lead (initiates subtle banking from desired heading error before
			// backward-differenced heading angular velocity catches up; fades out on >95..126 deg 180-reversals):
			float anticipatoryBankGain = 2.2f;        // desired-error -> anticipatory angular rate (1/s)
			float anticipatoryBankWeight = 0.35f;     // blend weight of anticipatory lead vs realized angular velocity
			float maxAnticipatoryAngVelRadS = 2.5f;   // clamp anticipatory lead rate (rad/s)
		};

		void Reset() noexcept
		{
			m_bankRoll = 0.0f;
			m_bankRollVel = 0.0f;
			m_accelPitch = 0.0f;
			m_accelPitchVel = 0.0f;
			m_mocapLeanX = 0.0f;
			m_mocapLeanXVel = 0.0f;
			m_mocapLeanY = 0.0f;
			m_mocapLeanYVel = 0.0f;
			m_mocapGaitAlpha = 0.0f;
			m_lookYawCw = 0.0f;
			m_lookYawVel = 0.0f;
			m_lookPitch = 0.0f;
			m_lookPitchVel = 0.0f;
			m_headLookYawCw = 0.0f;
			m_headLookYawVel = 0.0f;
			m_headLookPitch = 0.0f;
			m_headLookPitchVel = 0.0f;
			m_aoYawDeg = 0.0f;
			m_aoYawVel = 0.0f;
			m_aoPitchDeg = 0.0f;
			m_aoPitchVel = 0.0f;
			m_aoHeadYawDeg = 0.0f;
			m_aoHeadYawVel = 0.0f;
			m_aoHeadPitchDeg = 0.0f;
			m_aoHeadPitchVel = 0.0f;
			m_aoWeight = 0.0f;
			m_aoCrouchAlpha = 0.0f;
			m_lastTargetAoYawDeg = 0.0f;
			m_lastTargetAoWeight = 0.0f;
			m_headLeanWeight = 1.0f;
			m_smoothedAngVelCw = 0.0f;
			m_smoothedFwdAccel = 0.0f;
			m_prevHeading = 0.0f;
			m_prevFwdSpeed = 0.0f;
			m_hasPrev = false;
			m_moveIntentAlpha = 0.0f;
			m_lastMoveAoYawDeg = 0.0f;
			m_lastMoveAoWeight = 0.0f;
			m_lastMoveLookCw = 0.0f;
		}

		// Apply the mesh-space lean and aim libraries to the upper body.
		// Camera pitch is positive looking up. Both weights range from 0 to 1.
		// The lean mask accounts for turn damping and disable_additiveleans.
		// An external head lease sets the aim weight to zero.
		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const UpperBodyChainIndices&              chain,
			float                                     visualWorldHeading,
			float                                     velX,
			float                                     velY,
			float                                     camWorldYaw,
			float                                     camPitchRad,
			float                                     desiredWorldYaw,
			bool                                      hasMoveInput,
			float                                     deltaTime,
			const Config&                             cfg = {},
			const AdditiveLeanLibrary*                leanLib = nullptr,
			float                                     leanWeight = 1.0f,
			const AdditiveAimOffsetLibrary*           aimOffsetLib = nullptr,
			bool                                      isCrouching = false,
			float                                     aimOffsetWeight = 1.0f,
			bool                                      hasLookTarget = false,
			float                                     lookTargetYawDeg = 0.0f,
			float                                     lookTargetPitchDeg = 0.0f,
			float                                     lookTargetWeight = 0.0f) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float leanMask = std::clamp(leanWeight, 0.0f, 1.0f);
			const bool useMocapLeans = (leanLib != nullptr) && leanLib->IsReady();
			const bool useMocapAimOffset = (aimOffsetLib != nullptr) && aimOffsetLib->IsReady();
			const float speed = warp_detail::FastHypot(velX, velY);
			const float fwdSpeed = velX * std::sin(visualWorldHeading) + velY * std::cos(visualWorldHeading);

			float targetBank = 0.0f;
			float targetPitch = 0.0f;
			float targetLeanX = 0.0f;
			float targetLeanY = 0.0f;
			float targetLookCw = 0.0f;
			float targetLookPitch = 0.0f;
			const float targetGaitAlpha = std::clamp((speed - 1.75f) / 1.95f, 0.0f, 1.0f);

			// Compute camera & desired heading deltas once (shared by anticipatory lean lead and gaze).
			const float camErrCw = warp_detail::WrapPi(camWorldYaw - visualWorldHeading);
			const float absCam = std::abs(camErrCw);
			const float desErrCw = hasMoveInput
				? warp_detail::WrapPi(desiredWorldYaw - visualWorldHeading)
				: 0.0f;
			const float absDes = std::abs(desErrCw);

			if (m_hasPrev && dt > 1e-4f) {
				const float dH = warp_detail::WrapPi(visualWorldHeading - m_prevHeading);
				const float rawAngVelCw = std::clamp(dH / dt, -8.0f, 8.0f);
				const float rawFwdAccel = std::clamp((fwdSpeed - m_prevFwdSpeed) / dt, -14.0f, 14.0f);
				// Pre-filter raw 1-frame kinematics lightly (~25 ms) so frame-to-frame heading/speed
				// quantization never kicks the upper-body lean spring.
				const float derivAlpha = Math::ExpAlpha(dt, 0.025f);
				m_smoothedAngVelCw += (rawAngVelCw - m_smoothedAngVelCw) * derivAlpha;
				m_smoothedFwdAccel += (rawFwdAccel - m_smoothedFwdAccel) * derivAlpha;
				const float angVelCw = m_smoothedAngVelCw;
				const float fwdAccel = m_smoothedFwdAccel;

				// Anticipatory lateral turn-in lead: initiates subtle shoulder/torso banking as soon
				// as desired heading diverges from visual heading (before realized heading yaw rate catches
				// up), fading smoothly to zero on deep >95..126 deg 180-reversals that brake straight.
				const float antWeight = std::clamp(cfg.anticipatoryBankWeight, 0.0f, 1.0f);
				float effAngVelCw = angVelCw;
				if (hasMoveInput && speed > 0.50f && antWeight > 1e-4f) {
					const float revFade = 1.0f - warp_detail::Smoothstep(1.65f, 2.20f, absDes);
					const float antRateCw = std::clamp(
						desErrCw * cfg.anticipatoryBankGain,
						-cfg.maxAnticipatoryAngVelRadS,
						cfg.maxAnticipatoryAngVelRadS) * revFade;
					effAngVelCw = angVelCw * (1.0f - 0.18f * antWeight) + antRateCw * antWeight;
				}

				if (!useMocapLeans) {
					// 1. Procedural centripetal banking lean into turns (fallback when .mmlp unavailable).
					const float speedFactor = std::clamp((speed - 0.8f) / 3.0f, 0.0f, 1.5f);
					targetBank = std::clamp(effAngVelCw * speed * cfg.bankGain * speedFactor * cfg.turnLeanScale,
						-cfg.maxBankRollRad, cfg.maxBankRollRad) * leanMask;

					// 2. Procedural forward acceleration lean / braking lean-back.
					const float rawPitch = fwdAccel * cfg.accelPitchGain * cfg.accelLeanScale;
					targetPitch = std::clamp(rawPitch, -cfg.maxBrakePitchRad, cfg.maxAccelPitchRad) * leanMask;
				}

				// 2b. UE 5.8 2D Lean BlendSpace coordinates (covers Walk 1.7 m/s, Run 4.25 m/s, and Sprint 6.35 m/s).
				const float leanSpeedGate = std::clamp((speed - 0.50f) / 0.85f, 0.0f, 1.0f) * leanMask;
				targetLeanX = std::clamp(
					effAngVelCw * (cfg.mocapLatBaseGain + cfg.mocapLatSpeedGain * speed) * leanSpeedGate * cfg.turnLeanScale,
					-1.0f, 1.0f);
				targetLeanY = std::clamp(
					fwdAccel * cfg.mocapLonAccelGain * leanSpeedGate * cfg.accelLeanScale,
					-cfg.mocapMaxLonWeight, cfg.mocapMaxLonWeight);
			}
			m_prevHeading = visualWorldHeading;
			m_prevFwdSpeed = fwdSpeed;
			m_hasPrev = true;

			// Smooth moving-vs-idle gaze blend so brief input taps/releases mid-turn never jump
			// target gaze by 90+ deg in a single frame (idle tests start at m_moveIntentAlpha = 0).
			if (dt > 1e-5f) {
				if (hasMoveInput) {
					m_moveIntentAlpha += (1.0f - m_moveIntentAlpha) * Math::ExpAlpha(dt, 0.035f);
				} else {
					m_moveIntentAlpha *= Math::ExpDecay(dt, 0.085f);
					if (m_moveIntentAlpha < 1e-3f) {
						m_moveIntentAlpha = 0.0f;
					}
				}
			}

			// Fade the camera contribution after its wrap/clamp. Movement anticipation
			// and external targets still use their own angles at zero camera follow.
			const float cameraScale = cfg.cameraLookScale;
			if (!useMocapAimOffset && aimOffsetWeight > 0.0f && cfg.maxLookYawRad > 0.0f) {
				// 3. Procedural head + upper-chest look-ahead (fallback when .mmao unavailable).
				float idleLookCw = 0.0f;
				if (speed < 0.35f && absCam < 1.85f) {
					const float frontFade = (absCam > 1.20f)
						? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
						: 1.0f;
					idleLookCw = std::clamp(camErrCw * 0.45f, -cfg.maxLookYawRad * 0.85f, cfg.maxLookYawRad * 0.85f) * frontFade * cameraScale;
				}
				if (hasMoveInput) {
					const float turnLookAlpha = warp_detail::Smoothstep(0.08f, 0.30f, absDes);
					const float seamFade = 1.0f - warp_detail::Smoothstep(2.25f, warp_detail::kPi, absDes);
					const float moveLook = std::clamp(desErrCw * 0.75f, -cfg.maxLookYawRad, cfg.maxLookYawRad) * seamFade;
					float camLook = 0.0f;
					if (absCam < 1.85f) {
						const float frontFade = (absCam > 1.20f)
							? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
							: 1.0f;
						camLook = std::clamp(camErrCw * 0.30f, -0.35f, 0.35f) * frontFade * cameraScale;
					}
					m_lastMoveLookCw = camLook + (moveLook - camLook) * turnLookAlpha;
				}
				targetLookCw = idleLookCw + (m_lastMoveLookCw - idleLookCw) * m_moveIntentAlpha;

				// 4. Procedural camera-pitch tracking (fallback when .mmao unavailable).
				if (std::isfinite(camPitchRad) && absCam < 1.85f) {
					const float frontFade = (absCam > 1.20f)
						? std::clamp((1.85f - absCam) / (1.85f - 1.20f), 0.0f, 1.0f)
						: 1.0f;
					const float sprintAtten = 1.0f - 0.35f * std::clamp((speed - 3.0f) / 3.2f, 0.0f, 1.0f);
					float turnAtten = 1.0f;
					if (hasMoveInput && absDes > 1.05f) {
						turnAtten = std::clamp(1.0f - (absDes - 1.05f) * 0.45f, 0.35f, 1.0f);
					}
					const float rawPitch = camPitchRad * cfg.lookPitchGain;
					const float clampedPitch = (rawPitch >= 0.0f)
						? warp_detail::SoftClamp(rawPitch, cfg.maxLookPitchUpRad)
						: -warp_detail::SoftClamp(-rawPitch, cfg.maxLookPitchDownRad);
					targetLookPitch = clampedPitch * frontFade * sprintAtten * turnAtten * cameraScale;
				}
			}

			// 5. Real UE 5.8 2D AimOffset coordinates (Stand/Crouch 7x3 grid, +-115 deg over-the-shoulder
			//    look with smooth C1 behind-the-back wrap-back between 115..152 deg so orbiting in front
			//    of the character glides naturally back to center with zero owl-neck snap).
			constexpr float kRadToDeg = 180.0f / warp_detail::kPi;
			constexpr float kDegToRad = warp_detail::kPi / 180.0f;
			const float aoMask = (cfg.maxLookYawRad <= 1e-4f && cfg.lookPitchGain <= 1e-4f)
				? 0.0f
				: std::clamp(aimOffsetWeight, 0.0f, 1.0f);
			const float camErrDeg = camErrCw * kRadToDeg;
			const float absCamDeg = absCam * kRadToDeg;
			float wrapFade = 1.0f;
			if (absCamDeg >= 152.0f) {
				wrapFade = 0.0f;
			} else if (absCamDeg > 115.0f) {
				const float t = (152.0f - absCamDeg) / (152.0f - 115.0f);
				wrapFade = t * t * (3.0f - 2.0f * t);
			}

			float targetAoYawDeg = 0.0f;
			float targetAoPitchDeg = 0.0f;
			float targetAoWeight = 0.0f;
			if (aoMask > 1e-4f) {
				const float speedFrac = std::clamp((speed - 1.5f) / 4.8f, 0.0f, 1.0f);
				const float camYawDeg = std::clamp(camErrDeg, -115.0f, 115.0f) * wrapFade * cameraScale;
				const float idleSpeedBlend = warp_detail::Smoothstep(0.20f, 0.55f, speed);
				const float idleAoWeight = std::lerp(0.92f, 0.65f, idleSpeedBlend) * aoMask;
				if (hasMoveInput) {
					// Continuous C1 blend between camera-facing gaze (absDes <= ~4.5 deg) and
					// movement-intent look-ahead (absDes >= ~17 deg), fading cleanly to 0 at +-180 deg
					// so turning past the rear seam never flips gaze sign.
					const float turnLookAlpha = warp_detail::Smoothstep(0.08f, 0.30f, absDes);
					const float seamFade = 1.0f - warp_detail::Smoothstep(2.25f, warp_detail::kPi, absDes);
					const float moveYawDeg = std::clamp(desErrCw * kRadToDeg * 0.78f, -65.0f, 65.0f) * seamFade;
					const float moveWeight = (0.85f - 0.20f * speedFrac) * aoMask;
					const float camWeight = (0.75f - 0.42f * speedFrac) * aoMask;
					m_lastMoveAoYawDeg = camYawDeg + (moveYawDeg - camYawDeg) * turnLookAlpha;
					m_lastMoveAoWeight = camWeight + (moveWeight - camWeight) * turnLookAlpha;
				}
				targetAoYawDeg = camYawDeg + (m_lastMoveAoYawDeg - camYawDeg) * m_moveIntentAlpha;
				targetAoWeight = idleAoWeight + (m_lastMoveAoWeight - idleAoWeight) * m_moveIntentAlpha;

				if (std::isfinite(camPitchRad) && wrapFade > 1e-4f) {
					const float sprintAtten = 1.0f - 0.30f * std::clamp((speed - 3.0f) / 3.2f, 0.0f, 1.0f);
					float turnAtten = 1.0f;
					if (hasMoveInput && absDes > 1.05f) {
						turnAtten = std::clamp(1.0f - (absDes - 1.05f) * 0.45f, 0.35f, 1.0f);
					}
					targetAoPitchDeg = std::clamp(camPitchRad * kRadToDeg * 1.15f, -90.0f, 90.0f) *
					                   wrapFade * sprintAtten * turnAtten * cameraScale;
				}

				// 5b. Cooperative Character Bus look target blend:
				//     Blends cleanly into both procedural look and UE 5.8 .mmao AimOffset targets so
				//     external look targets automatically inherit the cascaded Head->Chest lead-lag springs below.
				const float lookW = (hasLookTarget && std::isfinite(lookTargetYawDeg) && std::isfinite(lookTargetPitchDeg))
					? std::clamp(lookTargetWeight, 0.0f, 1.0f)
					: 0.0f;
				if (lookW > 1e-4f) {
					const float clampedLookYawDeg = std::clamp(lookTargetYawDeg, -90.0f, 90.0f);
					const float clampedLookPitchDeg = std::clamp(lookTargetPitchDeg, -55.0f, 50.0f);
					if (!useMocapAimOffset) {
						const float lookYawRad = std::clamp(
							clampedLookYawDeg * kDegToRad, -cfg.maxLookYawRad, cfg.maxLookYawRad);
						const float lookPitchRad = std::clamp(
							clampedLookPitchDeg * kDegToRad, -cfg.maxLookPitchDownRad, cfg.maxLookPitchUpRad);
						targetLookCw = targetLookCw + (lookYawRad - targetLookCw) * lookW;
						targetLookPitch = targetLookPitch + (lookPitchRad - targetLookPitch) * lookW;
					}

					targetAoYawDeg = targetAoYawDeg + (clampedLookYawDeg - targetAoYawDeg) * lookW;
					targetAoPitchDeg = targetAoPitchDeg + (clampedLookPitchDeg - targetAoPitchDeg) * lookW;
					targetAoWeight = std::max(targetAoWeight, 0.92f * aoMask * lookW);
				}
			}

			m_lastTargetAoYawDeg = targetAoYawDeg;
			m_lastTargetAoWeight = targetAoWeight;

			// UE 5.8 FFloatSpringState: 2nd-order critically-damped springs for upper-body banking,
			// acceleration pitch, and cascaded Head->Chest 2D AimOffset gaze (C_Neck..C_Head leads
			// C_Spine..C_Chest by ~80-100 ms with zero velocity kink or overshoot).
			const float leanHl = std::max(0.02f, cfg.leanHalfLifeSec);
			const float lookHl = std::max(0.02f, cfg.lookHalfLifeSec);
			const float aoHl = (wrapFade < 0.99f) ? std::max(lookHl, 0.115f) : lookHl;
			const float headAoHl = std::clamp(aoHl * cfg.headLeadHalfLifeScale, 0.030f, 0.095f);
			const float torsoAoHl = std::clamp(aoHl * cfg.torsoLagHalfLifeScale, headAoHl + 0.045f, 0.240f);
			if (dt > 1e-5f) {
				// Precompute critically-damped spring exponentials only for the active path
				// (mocap production path uses only 3 exp calls instead of 5-8).
				const auto cLean = Math::CritDampCoeffs::Make(leanHl, dt);
				const auto cTorsoAo = Math::CritDampCoeffs::Make(torsoAoHl, dt);
				const auto cHeadAo = Math::CritDampCoeffs::Make(headAoHl, dt);

				if (!useMocapLeans) {
					Math::ApproachCriticallyDamped(m_bankRoll, m_bankRollVel, targetBank, cLean);
					Math::ApproachCriticallyDamped(m_accelPitch, m_accelPitchVel, targetPitch, cLean);
				}
				const float prevAoYawDeg = m_aoYawDeg;
				const float prevAoHeadYawDeg = m_aoHeadYawDeg;
				Math::ApproachCriticallyDamped(m_mocapLeanX, m_mocapLeanXVel, targetLeanX, cLean);
				Math::ApproachCriticallyDamped(m_mocapLeanY, m_mocapLeanYVel, targetLeanY, cLean);
				Math::ApproachCriticallyDamped(m_aoYawDeg, m_aoYawVel, targetAoYawDeg, cTorsoAo);
				Math::ApproachCriticallyDamped(m_aoPitchDeg, m_aoPitchVel, targetAoPitchDeg, cTorsoAo);
				Math::ApproachCriticallyDamped(m_aoHeadYawDeg, m_aoHeadYawVel, targetAoYawDeg, cHeadAo);
				Math::ApproachCriticallyDamped(m_aoHeadPitchDeg, m_aoHeadPitchVel, targetAoPitchDeg, cHeadAo);

				// Physiological angular-velocity caps (360 deg/s torso, 500 deg/s head) prevent
				// >1,000 deg/s head whips on sudden input/camera reversals while preserving crisp
				// ~80 ms cascaded Head->Chest lead.
				const float maxTorsoStep = 360.0f * dt;
				const float dTorso = m_aoYawDeg - prevAoYawDeg;
				if (std::abs(dTorso) > maxTorsoStep) {
					const float clamped = std::copysign(maxTorsoStep, dTorso);
					m_aoYawDeg = prevAoYawDeg + clamped;
					m_aoYawVel = clamped / dt;
				}
				const float maxHeadStep = 500.0f * dt;
				const float dHead = m_aoHeadYawDeg - prevAoHeadYawDeg;
				if (std::abs(dHead) > maxHeadStep) {
					const float clamped = std::copysign(maxHeadStep, dHead);
					m_aoHeadYawDeg = prevAoHeadYawDeg + clamped;
					m_aoHeadYawVel = clamped / dt;
				}

				if (!useMocapAimOffset) {
					const float headLookHl = std::clamp(lookHl * cfg.headLeadHalfLifeScale, 0.028f, 0.085f);
					const float torsoLookHl = std::clamp(lookHl * cfg.torsoLagHalfLifeScale, headLookHl + 0.045f, 0.220f);
					const auto cTorsoLook = (torsoLookHl == torsoAoHl)
						? cTorsoAo
						: Math::CritDampCoeffs::Make(torsoLookHl, dt);
					const auto cHeadLook = (headLookHl == headAoHl)
						? cHeadAo
						: Math::CritDampCoeffs::Make(headLookHl, dt);
					Math::ApproachCriticallyDamped(m_lookYawCw, m_lookYawVel, targetLookCw, cTorsoLook);
					Math::ApproachCriticallyDamped(m_lookPitch, m_lookPitchVel, targetLookPitch, cTorsoLook);
					Math::ApproachCriticallyDamped(m_headLookYawCw, m_headLookYawVel, targetLookCw, cHeadLook);
					Math::ApproachCriticallyDamped(m_headLookPitch, m_headLookPitchVel, targetLookPitch, cHeadLook);
				}
			}
			// Enforce soft anatomical head-vs-torso lead cap so fast 180-deg flicks never over-twist C_Neck.
			const float maxLeadYawDeg = std::clamp(cfg.maxHeadLeadYawDeg, 10.0f, 60.0f);
			const float maxLeadPitchDeg = std::clamp(cfg.maxHeadLeadPitchDeg, 8.0f, 45.0f);
			const float appliedAoHeadYawDeg =
				m_aoYawDeg + std::clamp(m_aoHeadYawDeg - m_aoYawDeg, -maxLeadYawDeg, maxLeadYawDeg);
			const float appliedAoHeadPitchDeg =
				m_aoPitchDeg + std::clamp(m_aoHeadPitchDeg - m_aoPitchDeg, -maxLeadPitchDeg, maxLeadPitchDeg);
			if (std::abs(targetGaitAlpha - m_mocapGaitAlpha) > 1e-6f) {
				const float leanAlpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / leanHl);
				m_mocapGaitAlpha += (targetGaitAlpha - m_mocapGaitAlpha) * leanAlpha;
			}
			if (std::abs(targetAoWeight - m_aoWeight) > 1e-6f) {
				const float aoAlpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / aoHl);
				m_aoWeight += (targetAoWeight - m_aoWeight) * aoAlpha;
			}
			const float targetCrouchAlpha = isCrouching ? 1.0f : 0.0f;
			if (std::abs(targetCrouchAlpha - m_aoCrouchAlpha) > 1e-6f) {
				const float crouchAlphaStep = 1.0f - std::exp(-warp_detail::kLn2 * dt / 0.14f);
				m_aoCrouchAlpha += (targetCrouchAlpha - m_aoCrouchAlpha) * crouchAlphaStep;
			}

			if (!chain.Valid() || static_cast<std::size_t>(chain.com) >= ioPose.size()) {
				return;
			}

			const float appliedHeadLookYawCw = useMocapAimOffset
				? 0.0f
				: (m_lookYawCw + std::clamp(m_headLookYawCw - m_lookYawCw, -maxLeadYawDeg * kDegToRad, maxLeadYawDeg * kDegToRad));
			const float appliedHeadLookPitch = useMocapAimOffset
				? 0.0f
				: (m_lookPitch + std::clamp(m_headLookPitch - m_lookPitch, -maxLeadPitchDeg * kDegToRad, maxLeadPitchDeg * kDegToRad));

			// UE 5.8 ABP: separate head lean from AimOffset so active yaw/pitch look-ahead never double-rotates C_Head.
			const float activeYawRad = useMocapAimOffset
				? (std::max(std::abs(m_aoYawDeg), std::abs(appliedAoHeadYawDeg)) * kDegToRad * m_aoWeight)
				: std::max(std::abs(m_lookYawCw), std::abs(appliedHeadLookYawCw));
			const float activePitchRad = useMocapAimOffset
				? (std::max(std::abs(m_aoPitchDeg), std::abs(appliedAoHeadPitchDeg)) * kDegToRad * m_aoWeight)
				: std::max(std::abs(m_lookPitch), std::abs(appliedHeadLookPitch));
			const float aimActivity = std::clamp(
				std::max(activeYawRad / 0.22f, activePitchRad / 0.22f),
				0.0f, 1.0f);
			m_headLeanWeight = 1.0f - aimActivity;

			if (useMocapLeans && useMocapAimOffset) {
				aimOffsetLib->ApplyCombinedWithLean(
					ioPose, chain.com,
					*leanLib, m_mocapLeanX, m_mocapLeanY, m_mocapGaitAlpha, m_headLeanWeight,
					m_aoYawDeg, m_aoPitchDeg,
					appliedAoHeadYawDeg, appliedAoHeadPitchDeg,
					m_aoCrouchAlpha, m_aoWeight, 1.0f);
				return;
			}
			if (useMocapLeans) {
				leanLib->ApplyToPose(ioPose, chain.com, m_mocapLeanX, m_mocapLeanY, m_mocapGaitAlpha, m_headLeanWeight);
			}
			if (useMocapAimOffset) {
				aimOffsetLib->ApplyToPoseCascaded(
					ioPose, chain.com,
					m_aoYawDeg, m_aoPitchDeg,
					appliedAoHeadYawDeg, appliedAoHeadPitchDeg,
					m_aoCrouchAlpha, m_aoWeight, 1.0f);
			}

			const float effBankRoll = useMocapLeans ? 0.0f : m_bankRoll;
			const float effAccelPitch = useMocapLeans ? 0.0f : m_accelPitch;
			const float effLookYawCw = useMocapAimOffset ? 0.0f : m_lookYawCw;
			const float effLookPitch = useMocapAimOffset ? 0.0f : m_lookPitch;
			const float effHeadLookYawCw = useMocapAimOffset ? 0.0f : appliedHeadLookYawCw;
			const float effHeadLookPitch = useMocapAimOffset ? 0.0f : appliedHeadLookPitch;
			if (std::abs(effBankRoll) < 1e-4f && std::abs(effAccelPitch) < 1e-4f &&
			    std::abs(effLookYawCw) < 1e-4f && std::abs(effLookPitch) < 1e-4f &&
			    std::abs(effHeadLookYawCw) < 1e-4f && std::abs(effHeadLookPitch) < 1e-4f) {
				return;
			}

			// Snapshot pre-lean actor-space world rotations along COM -> Spine[0..3] -> Head[0..2].
			// CRITICAL (Starfield skeleton_female.rig): C_Spine's direct parent is COM, NOT C_Hips.
			// Multiplying C_Hips (which is rotated 90/180 deg downward for legs) would swap +Z yaw into X pitch.
			float comW[4];
			for (int k = 0; k < 4; ++k) comW[k] = ioPose[static_cast<std::size_t>(chain.com)].rot[k];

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
				if (chain.spine[i] >= 0 && static_cast<std::size_t>(chain.spine[i]) < ioPose.size()) {
					chainIdx[count] = chain.spine[i];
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
				if (chain.head[i] >= 0 && static_cast<std::size_t>(chain.head[i]) < ioPose.size()) {
					chainIdx[count] = chain.head[i];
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
				Matching::detail::QuatMul(curW, ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
				for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
			}

			// Apply cumulative actor-space pitch (+X), roll (+Y), and look-ahead yaw (+Z) in
			// qYaw * qRoll * qPitch order (pitch first in sagittal plane, then yaw around vertical +Z
			// so combined yaw+pitch gaze keeps a level horizon with zero unintended head roll),
			// converting cleanly back into each bone's local frame via inv(newParentW).
			float newParentW[4]{ comW[0], comW[1], comW[2], comW[3] };
			const float effHeadCounterRoll = cfg.headCounterRollFrac + (1.0f - cfg.headCounterRollFrac) * aimActivity;
			const float effHeadCounterPitch = 0.55f + 0.45f * aimActivity;
			for (int i = 0; i < count; ++i) {
				const float cascadeT = headCounterFrac[i];  // 0 for spine, 0.35/0.70/1.0 for neck/neck1/head
				const float boneLookYawCw = effLookYawCw + (effHeadLookYawCw - effLookYawCw) * cascadeT;
				const float boneLookPitch = effLookPitch + (effHeadLookPitch - effLookPitch) * cascadeT;
				const float roll = effBankRoll * (spineFrac[i] - effHeadCounterRoll * headCounterFrac[i]);
				const float pitch = -effAccelPitch * (spineFrac[i] - effHeadCounterPitch * headCounterFrac[i]) +
				                    boneLookPitch * pitchLookFrac[i];
				const float yawCcw = -boneLookYawCw * lookFrac[i];

				float qRoll[4], qPitch[4], qYaw[4], qRP[4], qAdd[4];
				warp_detail::QuatRollY(roll, qRoll);
				warp_detail::QuatPitchX(pitch, qPitch);
				warp_detail::QuatYawZ(yawCcw, qYaw);
				Matching::detail::QuatMul(qRoll, qPitch, qRP);
				Matching::detail::QuatMul(qYaw, qRP, qAdd);

				float desiredW[4];
				Matching::detail::QuatMul(qAdd, oldW[i], desiredW);

				const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
				Matching::detail::QuatMul(invParent, desiredW, ioPose[static_cast<std::size_t>(chainIdx[i])].rot);
				for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
			}
		}

		[[nodiscard]] float BankRollRad() const noexcept { return m_bankRoll; }
		[[nodiscard]] float AccelPitchRad() const noexcept { return m_accelPitch; }
		[[nodiscard]] float MocapLeanX() const noexcept { return m_mocapLeanX; }
		[[nodiscard]] float MocapLeanY() const noexcept { return m_mocapLeanY; }
		[[nodiscard]] float LookYawCwRad() const noexcept { return m_lookYawCw; }
		[[nodiscard]] float LookPitchRad() const noexcept { return m_lookPitch; }
		[[nodiscard]] float HeadLookYawCwRad() const noexcept { return m_headLookYawCw; }
		[[nodiscard]] float HeadLookPitchRad() const noexcept { return m_headLookPitch; }
		[[nodiscard]] float AimOffsetYawDeg() const noexcept { return m_aoYawDeg; }
		[[nodiscard]] float AimOffsetPitchDeg() const noexcept { return m_aoPitchDeg; }
		[[nodiscard]] float AimOffsetHeadYawDeg() const noexcept { return m_aoHeadYawDeg; }
		[[nodiscard]] float AimOffsetHeadPitchDeg() const noexcept { return m_aoHeadPitchDeg; }
		[[nodiscard]] float AimOffsetWeight() const noexcept { return m_aoWeight; }
		[[nodiscard]] float TargetAimOffsetYawDeg() const noexcept { return m_lastTargetAoYawDeg; }
		[[nodiscard]] float TargetAimOffsetWeight() const noexcept { return m_lastTargetAoWeight; }
		[[nodiscard]] float HeadLeanWeight() const noexcept { return m_headLeanWeight; }

	private:
		float m_bankRoll = 0.0f;
		float m_bankRollVel = 0.0f;
		float m_accelPitch = 0.0f;
		float m_accelPitchVel = 0.0f;
		float m_mocapLeanX = 0.0f;
		float m_mocapLeanXVel = 0.0f;
		float m_mocapLeanY = 0.0f;
		float m_mocapLeanYVel = 0.0f;
		float m_mocapGaitAlpha = 0.0f;
		float m_lookYawCw = 0.0f;
		float m_lookYawVel = 0.0f;
		float m_lookPitch = 0.0f;
		float m_lookPitchVel = 0.0f;
		float m_headLookYawCw = 0.0f;
		float m_headLookYawVel = 0.0f;
		float m_headLookPitch = 0.0f;
		float m_headLookPitchVel = 0.0f;
		float m_aoYawDeg = 0.0f;
		float m_aoYawVel = 0.0f;
		float m_aoPitchDeg = 0.0f;
		float m_aoPitchVel = 0.0f;
		float m_aoHeadYawDeg = 0.0f;
		float m_aoHeadYawVel = 0.0f;
		float m_aoHeadPitchDeg = 0.0f;
		float m_aoHeadPitchVel = 0.0f;
		float m_aoWeight = 0.0f;
		float m_aoCrouchAlpha = 0.0f;
		float m_lastTargetAoYawDeg = 0.0f;
		float m_lastTargetAoWeight = 0.0f;
		float m_headLeanWeight = 1.0f;
		float m_smoothedAngVelCw = 0.0f;
		float m_smoothedFwdAccel = 0.0f;
		float m_prevHeading = 0.0f;
		float m_prevFwdSpeed = 0.0f;
		bool  m_hasPrev = false;
		float m_moveIntentAlpha = 0.0f;
		float m_lastMoveAoYawDeg = 0.0f;
		float m_lastMoveAoWeight = 0.0f;
		float m_lastMoveLookCw = 0.0f;
	};

	struct ArmClearanceChainIndices
	{
		int com = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		int lClavicle = -1;
		int lBiceps = -1;
		int lForearm = -1;
		int lWrist = -1;  // optional: enables elbow-flexion gating so bent Run/Sprint arms stay untouched
		int rClavicle = -1;
		int rBiceps = -1;
		int rForearm = -1;
		int rWrist = -1;  // optional: enables elbow-flexion gating so bent Run/Sprint arms stay untouched
		float chestBindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // actor-space bind world rotation of C_Chest

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && spine[0] >= 0 &&
			       lClavicle >= 0 && lBiceps >= 0 && lForearm >= 0 &&
			       rClavicle >= 0 && rBiceps >= 0 && rForearm >= 0;
		}
	};

	// Runtime adaptive arm-carriage & spacesuit clearance controller:
	//   1. Softly compresses overly wide hanging-arm splay (clothing knee 6.5 deg; spacesuit knee
	//      20.5 deg so bulky suit idle hangs clear of hip pouches while extreme walk flare still tucks),
	//      gating cleanly to 0 at running/sprinting speeds, bent elbows, and raised gestures.
	//   2. Applies spacesuit hip/torso clearance (+5.6 deg tapering over 14..27 deg) and subtle
	//      pauldron clavicle lift (+1.1 deg) so idle/walk hands clear bulky suit hip pouches & plates.
	//   3. Smooths per-arm abduction corrections over time (zero single-frame shoulder snaps on sprint swing)
	//      and supports signed user ArmCarriageDeg (-6..+6 deg) with an outfit-aware anti-clipping floor.
	// Elbow/forearm/wrist/finger local rotations remain unchanged (0.0 deg elbow varus).
	class ArmClearanceController
	{
	public:
		struct Config
		{
			float userAbductDeg = 0.0f;         // signed user Arm Carriage offset (-6..+6 deg; negative = narrower, positive = wider)
			float suitClearanceScale = 1.0f;
			float extraAbductDeg = 5.6f;        // spacesuit clearance lift so hands clear bulky hip armor & pouches in idle/walk
			float clavicleLiftDeg = 1.1f;       // subtle upward pauldron lift in spacesuits
			float minSafeAbductDeg = 3.5f;      // anti-clipping floor for clothing
			float minSafeAbductSuitDeg = 14.5f; // anti-clipping floor for bulky spacesuits (clears hip pouches)
			float suitTaperLoDeg = 14.0f;       // full spacesuit clearance up to 14 deg (covers Stand_Idle_Loop 13-18 deg)
			float suitTaperHiDeg = 27.0f;       // fades spacesuit boost smoothly to 0 deg by 27 deg (never widens high swings)
			float splayKneeClothDeg = 6.5f;     // hanging-arm soft splay compression knee for clothing
			float splayKneeSuitDeg = 20.5f;     // spacesuit splay knee: zero inward tuck in Idle, gentle tuck on wide Walk flare
			float splaySmoothSpanDeg = 4.0f;    // C1 quadratic-to-linear onset span above splay knee
			float splayTuckRatio = 0.72f;       // fraction of excess hanging-arm splay tucked toward natural carriage
			float hangUdnLo = 0.62f;            // downward arm gate (~52 deg from vertical; 0 for raised/airborne arms)
			float hangUdnHi = 0.84f;            // full hanging gate (~33 deg from vertical; 1.0 across Idle & Walk)
			float hangElbowFlexLoDeg = 56.0f;   // full hanging-arm clearance/tuck below 56 deg elbow bend (covers Idle & Walk)
			float hangElbowFlexHiDeg = 78.0f;   // fades cleanly to 0 by 78 deg (preserves bent Run/Sprint & IdleBreak gestures)
			float taperLoDeg = 16.0f;           // user ArmCarriageDeg taper low knee
			float taperHiDeg = 44.0f;           // user ArmCarriageDeg taper high knee
			float blendHalfLifeSec = 0.10f;     // smooth transition on equip/hide-spacesuit or live slider change
			float perArmHalfLifeSec = 0.045f;   // per-side abduction smoothing (prevents +10 deg 1-frame sprint swing snaps)
			float maxBoostRateDegS = 110.0f;    // physiological shoulder correction slew cap (~1.8 deg/frame @ 60 Hz)
		};

		void Reset() noexcept
		{
			m_weight = 0.0f;
			m_smoothedUserDeg = 0.0f;
			m_suitClearanceScale = 1.0f;
			m_smoothedBoostDeg[0] = 0.0f;
			m_smoothedBoostDeg[1] = 0.0f;
			m_armInit[0] = false;
			m_armInit[1] = false;
			m_initialized = false;
			m_handbackDuration = m_handbackElapsed = 0.0f;
		}

		// A full-body lease supplies the exact outgoing arm pose. Reintroduce
		// clothing adjustments at the same pace as the incoming locomotion.
		void BeginHandback(float blendSec) noexcept
		{
			m_handbackDuration = blendSec > 0.001f ? std::clamp(blendSec, 0.05f, 0.45f) : 0.0f;
			m_handbackElapsed = 0.0f;
		}

		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const ArmClearanceChainIndices&           chain,
			bool                                      wearingSpacesuit,
			float                                     deltaTime,
			const Config&                             cfg = {},
			float                                     speedMps = 0.0f) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float target = wearingSpacesuit ? 1.0f : 0.0f;
			const float targetUserDeg = std::isfinite(cfg.userAbductDeg)
				? std::clamp(cfg.userAbductDeg, -6.0f, 6.0f)
				: 0.0f;
			if (!m_initialized) {
				m_weight = target;
				m_smoothedUserDeg = targetUserDeg;
				m_suitClearanceScale = cfg.suitClearanceScale;
				m_initialized = true;
			} else {
				const float alpha = 1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.01f, cfg.blendHalfLifeSec));
				m_weight += (target - m_weight) * alpha;
				m_suitClearanceScale += (cfg.suitClearanceScale - m_suitClearanceScale) * alpha;
				if (std::abs(m_weight - target) < 1e-4f) {
					m_weight = target;
				}
				m_smoothedUserDeg += (targetUserDeg - m_smoothedUserDeg) * alpha;
				if (std::abs(m_smoothedUserDeg - targetUserDeg) < 1e-3f) {
					m_smoothedUserDeg = targetUserDeg;
				}
			}

			float influence = 1.0f;
			if (m_handbackElapsed < m_handbackDuration) {
				m_handbackElapsed += dt;
				influence = Math::QuinticSmoothstep(std::min(m_handbackElapsed / m_handbackDuration, 1.0f));
			}
			// Keep the safety floor and splay knee tied to the outfit alone.
			const float clearance = m_weight * m_suitClearanceScale;
			const float suitExtraDeg = cfg.extraAbductDeg * clearance;
			const float totalClavLiftDeg = std::clamp(m_smoothedUserDeg * 0.25f, -1.5f, 1.5f) +
			                               cfg.clavicleLiftDeg * clearance;
			// Hanging-arm inward splay compression applies only at Idle/Walk speeds:
			// fade cleanly to 0 above walk speed so a sprinting arm's brief downward backswing never snaps!
			const float walkSpeedGate = 1.0f - warp_detail::Smoothstep(2.1f, 3.2f, std::max(0.0f, speedMps));
			const float suitSpeedGate = 1.0f - 0.70f * warp_detail::Smoothstep(3.0f, 5.2f, std::max(0.0f, speedMps));
			const float splayRatio = std::clamp(cfg.splayTuckRatio, 0.0f, 0.90f) * walkSpeedGate;

			if (!chain.Valid() ||
			    (splayRatio <= 1e-4f && std::abs(suitExtraDeg) < 1e-3f &&
			     std::abs(m_smoothedUserDeg) < 1e-3f && std::abs(totalClavLiftDeg) < 1e-3f &&
			     std::abs(m_smoothedBoostDeg[0]) < 1e-3f && std::abs(m_smoothedBoostDeg[1]) < 1e-3f)) {
				return;
			}
			const auto poseSize = ioPose.size();
			if (static_cast<std::size_t>(chain.com) >= poseSize ||
				static_cast<std::size_t>(chain.lForearm) >= poseSize ||
				static_cast<std::size_t>(chain.rForearm) >= poseSize) {
				return;
			}

			// Compute C_Chest current actor-space world rotation along COM -> C_Spine..C_Chest.
			float chestW[4];
			for (int k = 0; k < 4; ++k) chestW[k] = ioPose[static_cast<std::size_t>(chain.com)].rot[k];
			for (int idx : chain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < poseSize) {
					float nextW[4];
					Matching::detail::QuatMul(chestW, ioPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) chestW[k] = nextW[k];
				}
			}

			// Extract chest-local Right (+X), Forward (+Y), Down (-Z) axes in actor space.
			const float invChestBind[4]{
				-chain.chestBindW[0], -chain.chestBindW[1], -chain.chestBindW[2], chain.chestBindW[3]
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

			const float splayKneeDeg = cfg.splayKneeClothDeg +
			                           (cfg.splayKneeSuitDeg - cfg.splayKneeClothDeg) * m_weight;
			const float minSafeDeg = cfg.minSafeAbductDeg +
			                         (cfg.minSafeAbductSuitDeg - cfg.minSafeAbductDeg) * m_weight;
			const float smoothSpan = std::max(0.5f, cfg.splaySmoothSpanDeg);
			auto softExcess = [smoothSpan](float x, float knee) noexcept {
				if (x <= knee) {
					return 0.0f;
				}
				const float d = x - knee;
				if (d < smoothSpan) {
					return (d * d) / (2.0f * smoothSpan);
				}
				return d - 0.5f * smoothSpan;
			};

			const float armAlpha = (dt > 1e-5f)
				? (1.0f - std::exp(-warp_detail::kLn2 * dt / std::max(0.01f, cfg.perArmHalfLifeSec)))
				: 1.0f;
			const float maxBoostStepDeg = (dt > 1e-5f)
				? std::max(0.5f, cfg.maxBoostRateDegS * dt)
				: 360.0f;

			const auto applySide = [&](std::size_t sideIdx, int clavIdx, int biIdx, int faIdx, int wrIdx, float sign) noexcept {
				if (static_cast<std::size_t>(clavIdx) >= poseSize ||
					static_cast<std::size_t>(biIdx) >= poseSize ||
					static_cast<std::size_t>(faIdx) >= poseSize) {
					return;
				}
				float clavW[4], biW[4];
				Matching::detail::QuatMul(chestW, ioPose[static_cast<std::size_t>(clavIdx)].rot, clavW);
				Matching::detail::QuatMul(clavW, ioPose[static_cast<std::size_t>(biIdx)].rot, biW);

				// 1. Subtle signed clavicle lift/relax matching user Arm Carriage + spacesuit pauldrons.
				float newClavW[4]{ clavW[0], clavW[1], clavW[2], clavW[3] };
				const float liftRad = totalClavLiftDeg * kDegToRad * influence;
				if (std::abs(liftRad) > 1e-6f) {
					float qLift[4];
					warp_detail::QuatAxisAngle(cFwd, -sign * liftRad, qLift);
					Matching::detail::QuatMul(qLift, clavW, newClavW);
					const float invChestW[4]{ -chestW[0], -chestW[1], -chestW[2], chestW[3] };
					Matching::detail::QuatMul(invChestW, newClavW, ioPose[static_cast<std::size_t>(clavIdx)].rot);
				}

				// 2. Measure current upper-arm abduction in chest space from actual live Forearm offset.
				float uRaw[3];
				warp_detail::QuatRotVec(biW, ioPose[static_cast<std::size_t>(faIdx)].pos, uRaw);
				const float uLen = std::sqrt(uRaw[0] * uRaw[0] + uRaw[1] * uRaw[1] + uRaw[2] * uRaw[2]);
				if (uLen < 1e-4f) {
					return;
				}
				const float invLen = 1.0f / uLen;
				const float u[3]{ uRaw[0] * invLen, uRaw[1] * invLen, uRaw[2] * invLen };

				const float uOut = sign * (u[0] * cRight[0] + u[1] * cRight[1] + u[2] * cRight[2]);
				const float uDn = u[0] * cDown[0] + u[1] * cDown[1] + u[2] * cDown[2];
				const float dnGate = warp_detail::Smoothstep(0.15f, 0.60f, uDn);
				const float abdDeg = std::atan2(uOut, std::max(1e-4f, uDn)) * kRadToDeg;

				// Measure elbow flexion once: bent Run/Sprint arms (hands up at chest) bypass hanging-arm
				// splay tuck and spacesuit hip-pouch clearance so athletic arm swings stay untouched.
				float elbowGate = 1.0f;
				if (wrIdx >= 0 && static_cast<std::size_t>(wrIdx) < poseSize) {
					float faW[4], faRaw[3];
					Matching::detail::QuatMul(biW, ioPose[static_cast<std::size_t>(faIdx)].rot, faW);
					warp_detail::QuatRotVec(faW, ioPose[static_cast<std::size_t>(wrIdx)].pos, faRaw);
					const float faLen = std::sqrt(faRaw[0] * faRaw[0] + faRaw[1] * faRaw[1] + faRaw[2] * faRaw[2]);
					if (faLen >= 1e-4f) {
						const float invFa = 1.0f / faLen;
						const float dotUF = std::clamp(
							(u[0] * faRaw[0] + u[1] * faRaw[1] + u[2] * faRaw[2]) * invFa, -1.0f, 1.0f);
						const float elbowFlexDeg = std::acos(dotUF) * kRadToDeg;
						elbowGate = 1.0f - warp_detail::Smoothstep(
							cfg.hangElbowFlexLoDeg, cfg.hangElbowFlexHiDeg, elbowFlexDeg);
					}
				}

				// 2a. Spacesuit hip-pouch clearance (fades out cleanly by 25 deg and on bent Run/Sprint elbows).
				const float suitTaper = 1.0f - warp_detail::Smoothstep(cfg.suitTaperLoDeg, cfg.suitTaperHiDeg, abdDeg);
				const float suitBoostDeg = suitExtraDeg * suitTaper * dnGate * elbowGate * suitSpeedGate;

				// 2b. Hanging-arm wide-splay soft compression (gates to 0 on bent Run/Sprint arms & raised gestures).
				float splayTuckDeg = 0.0f;
				if (splayRatio > 1e-4f && elbowGate > 1e-4f) {
					const float hangDnGate = warp_detail::Smoothstep(cfg.hangUdnLo, cfg.hangUdnHi, uDn);
					if (hangDnGate > 1e-4f) {
						const float hangGate = hangDnGate * elbowGate;
						splayTuckDeg = -splayRatio * softExcess(abdDeg + suitBoostDeg, splayKneeDeg) * hangGate;
					}
				}

				// 2c. Signed user ArmCarriageDeg adjustment.
				const float userTaper = 1.0f - warp_detail::Smoothstep(cfg.taperLoDeg, cfg.taperHiDeg, abdDeg);
				const float userBoostDeg = m_smoothedUserDeg * userTaper * dnGate;

				float targetBoostDeg = suitBoostDeg + splayTuckDeg + userBoostDeg;
				if (targetBoostDeg < 0.0f) {
					const float maxInward = std::max(0.0f, abdDeg - minSafeDeg);
					targetBoostDeg = -std::min(-targetBoostDeg, maxInward);
				}
				if (m_weight > 0.01f && dnGate > 1e-4f && elbowGate > 1e-4f) {
					// Ensure narrow hanging arms in bulky spacesuits stay at/above minSafeAbductSuitDeg.
					const float suitFloorDeficit = std::max(0.0f, cfg.minSafeAbductSuitDeg - (abdDeg + targetBoostDeg));
					targetBoostDeg += suitFloorDeficit * m_weight * dnGate * elbowGate * suitSpeedGate;
				}
				if (!m_armInit[sideIdx]) {
					m_smoothedBoostDeg[sideIdx] = targetBoostDeg;
					m_armInit[sideIdx] = true;
				} else {
					const float rawDelta = (targetBoostDeg - m_smoothedBoostDeg[sideIdx]) * armAlpha;
					m_smoothedBoostDeg[sideIdx] += std::clamp(rawDelta, -maxBoostStepDeg, maxBoostStepDeg);
					if (std::abs(m_smoothedBoostDeg[sideIdx]) < 1e-3f && std::abs(targetBoostDeg) < 1e-3f) {
						m_smoothedBoostDeg[sideIdx] = 0.0f;
					}
				}
				const float boostRad = m_smoothedBoostDeg[sideIdx] * kDegToRad * influence;

				float newBiW[4]{ biW[0], biW[1], biW[2], biW[3] };
				if (std::abs(boostRad) > 1e-6f) {
					float qAbd[4];
					warp_detail::QuatAxisAngle(cFwd, -sign * boostRad, qAbd);
					Matching::detail::QuatMul(qAbd, biW, newBiW);
				}

				// Convert final upper-arm world rotation back into newClavW-local frame.
				// Forearm, wrist, and finger local rotations stay unchanged.
				const float invNewClav[4]{ -newClavW[0], -newClavW[1], -newClavW[2], newClavW[3] };
				Matching::detail::QuatMul(invNewClav, newBiW, ioPose[static_cast<std::size_t>(biIdx)].rot);
			};

			applySide(0u, chain.lClavicle, chain.lBiceps, chain.lForearm, chain.lWrist, -1.0f);
			applySide(1u, chain.rClavicle, chain.rBiceps, chain.rForearm, chain.rWrist, +1.0f);
		}

		[[nodiscard]] float Weight() const noexcept { return m_weight; }
		[[nodiscard]] float SmoothedUserAbductDeg() const noexcept { return m_smoothedUserDeg; }

	private:
		float m_weight = 0.0f;
		float m_smoothedUserDeg = 0.0f;
		float m_suitClearanceScale = 1.0f;
		float m_smoothedBoostDeg[2]{ 0.0f, 0.0f };
		bool  m_armInit[2]{ false, false };
		float m_handbackElapsed = 0.0f;
		float m_handbackDuration = 0.0f;
		bool  m_initialized = false;
	};
}
