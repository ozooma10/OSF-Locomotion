#pragma once

// Shared engine-free math, angle, quaternion, damping, string, and PoseJoint primitives
// for OSF Locomotion (Starfield RH Z-up, clockwise heading convention).
//
// Conventions:
//   - Actor-local +Y = forward, +X = right, +Z = up.
//   - Starfield heading H (rad, [0, 2pi)) is CLOCKWISE from +Y:
//       forward(H) = (sin H, cos H),  right(H) = (cos H, -sin H).
//   - Unit quaternions use (x, y, z, w) layout matching ozz / glTF.

#include <immintrin.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Math
{
	inline constexpr float kPi = 3.14159265358979323846f;
	inline constexpr float kTwoPi = 6.28318530717958647692f;
	inline constexpr float kLn2 = 0.69314718056f;
	inline constexpr float kDegToRad = kPi / 180.0f;
	inline constexpr float kRadToDeg = 180.0f / kPi;

	[[nodiscard]] inline std::uint64_t NowSteadyNs() noexcept
	{
		return static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch())
				.count());
	}

	// Unified AoS joint transform (pos[3], rot[4] = xyzw) shared by ClipLoader, BlendStack,
	// Inertializer, PoseWarping, and FootLockIK (zero struct-conversion copies).
	struct PoseJoint
	{
		float pos[3]{ 0.0f, 0.0f, 0.0f };
		float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // x, y, z, w
	};

	[[nodiscard]] inline float FastHypot(float x, float y) noexcept
	{
		return std::sqrt(x * x + y * y);
	}

	// Most angles and loop clocks are already within one period. Keep fmod
	// for wraps (including signed zero at exact negative multiples).
	[[nodiscard]] inline float WrapPeriod(float value, float period) noexcept
	{
		float r = std::abs(value) < period ? value : std::fmod(value, period);
		if (r < 0.0f) r += period;
		return r;
	}

	[[nodiscard]] inline float WrapPi(float rad) noexcept
	{
		// Retain the rounding of the original add/subtract around zero.
		return WrapPeriod(rad + kPi, kTwoPi) - kPi;
	}

	[[nodiscard]] inline float Wrap2Pi(float rad) noexcept
	{
		return WrapPeriod(rad, kTwoPi);
	}

	// Exact zero-overshoot exponential half-life decay factor in (0, 1].
	[[nodiscard]] inline float ExpDecay(float deltaTime, float halfLifeSec, float minHalfLifeSec = 0.01f) noexcept
	{
		return std::exp(-kLn2 * deltaTime / std::max(minHalfLifeSec, halfLifeSec));
	}

	// Exact zero-overshoot exponential half-life approach alpha in [0, 1).
	[[nodiscard]] inline float ExpAlpha(float deltaTime, float halfLifeSec, float minHalfLifeSec = 0.01f) noexcept
	{
		return 1.0f - ExpDecay(deltaTime, halfLifeSec, minHalfLifeSec);
	}

	// Soft saturation: linear near 0, smoothly approaches +/-limit without a hard wall kink.
	[[nodiscard]] inline float SoftClamp(float val, float limit) noexcept
	{
		if (limit <= 1e-4f) return 0.0f;
		return limit * std::tanh(val / limit);
	}

	// C1-continuous soft-knee clamp: exact identity for |x| <= knee, then smoothly saturates toward +/-limit.
	[[nodiscard]] inline float SoftClampKnee(float val, float kneeStart, float limit) noexcept
	{
		if (limit <= 1e-4f) return 0.0f;
		const float absV = std::abs(val);
		const float knee = std::clamp(kneeStart, 0.0f, limit * 0.99f);
		if (absV <= knee) {
			return val;
		}
		const float span = std::max(1e-4f, limit - knee);
		const float clamped = knee + span * std::tanh((absV - knee) / span);
		return std::copysign(clamped, val);
	}

	[[nodiscard]] inline float Smoothstep(float edge0, float edge1, float x) noexcept
	{
		if (edge1 <= edge0) return (x >= edge1) ? 1.0f : 0.0f;
		const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
		return t * t * (3.0f - 2.0f * t);
	}

	[[nodiscard]] inline float QuinticSmoothstep(float inputU) noexcept
	{
		const float u = std::clamp(inputU, 0.0f, 1.0f);
		return u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);
	}

	struct CritDampCoeffs
	{
		float y = 0.0f;
		float e = 1.0f;
		float yDt = 0.0f;
		float dt = 0.0f;

		[[nodiscard]] static CritDampCoeffs Make(float halfLifeSec, float deltaTime) noexcept
		{
			const float yVal = (2.0f * kLn2) / std::max(0.01f, halfLifeSec);
			const float yDtVal = yVal * deltaTime;
			return { yVal, std::exp(-yDtVal), yDtVal, deltaTime };
		}
	};

	inline void DecayCriticallyDamped(float& x, float& v, float halfLifeSec, float deltaTime) noexcept
	{
		if (x == 0.0f && v == 0.0f) {
			return;
		}
		const float y = (2.0f * kLn2) / std::max(0.01f, halfLifeSec);
		const float j1 = v + x * y;
		const float e = std::exp(-y * deltaTime);
		x = e * (x + j1 * deltaTime);
		v = e * (v - j1 * y * deltaTime);
	}

	inline void ApproachCriticallyDamped(
		float& x,
		float& v,
		float  target,
		float  halfLifeSec,
		float  deltaTime) noexcept
	{
		float err = x - target;
		DecayCriticallyDamped(err, v, halfLifeSec, deltaTime);
		x = target + err;
	}

	inline void ApproachCriticallyDamped(
		float&                x,
		float&                v,
		float                 target,
		const CritDampCoeffs& c) noexcept
	{
		const float err = x - target;
		const float j1 = v + err * c.y;
		x = target + c.e * (err + j1 * c.dt);
		v = c.e * (v - j1 * c.yDt);
	}

	// Rotates a 2D world delta (dx, dy) into Starfield actor-local (+X right, +Y forward) given cos/sin(heading).
	inline void WorldDeltaToActorLocal(
		float  worldDx,
		float  worldDy,
		float  cosH,
		float  sinH,
		float& outLocalX,
		float& outLocalY) noexcept
	{
		outLocalX = worldDx * cosH - worldDy * sinH;
		outLocalY = worldDx * sinH + worldDy * cosH;
	}

	inline void WorldDeltaToActorLocal(
		float  worldDx,
		float  worldDy,
		float  headingRad,
		float& outLocalX,
		float& outLocalY) noexcept
	{
		WorldDeltaToActorLocal(worldDx, worldDy, std::cos(headingRad), std::sin(headingRad), outLocalX, outLocalY);
	}

	inline void RotateXY(float angleCcwRad, float ioPos[3]) noexcept
	{
		const float c = std::cos(angleCcwRad);
		const float s = std::sin(angleCcwRad);
		const float x = ioPos[0];
		const float y = ioPos[1];
		ioPos[0] = x * c - y * s;
		ioPos[1] = x * s + y * c;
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

	inline void QuatNormalize(float quaternion[4]) noexcept
	{
		const __m128 q = _mm_loadu_ps(quaternion);
		const __m128 n2v = SimdDot4(q, q);
		const float n2 = _mm_cvtss_f32(n2v);
		if (n2 <= 1e-12f || !std::isfinite(n2)) {
			quaternion[0] = quaternion[1] = quaternion[2] = 0.0f;
			quaternion[3] = 1.0f;
			return;
		}
		const __m128 r = _mm_rsqrt_ps(n2v);
		const __m128 inv = _mm_mul_ps(
			r,
			_mm_sub_ps(
				_mm_set1_ps(1.5f),
				_mm_mul_ps(_mm_mul_ps(_mm_set1_ps(0.5f), n2v), _mm_mul_ps(r, r))));
		_mm_storeu_ps(quaternion, _mm_mul_ps(q, inv));
	}

	inline void QuatConj(const float q[4], float out[4]) noexcept
	{
		out[0] = -q[0];
		out[1] = -q[1];
		out[2] = -q[2];
		out[3] = q[3];
	}

	inline void QuatMul(const float lhs[4], const float rhs[4], float out[4]) noexcept
	{
		const __m128 prod = QuatMulSimd(_mm_loadu_ps(lhs), _mm_loadu_ps(rhs));
		const __m128 n2v = SimdDot4(prod, prod);
		const float n2 = _mm_cvtss_f32(n2v);
		if (n2 <= 1e-12f || !std::isfinite(n2)) {
			out[0] = out[1] = out[2] = 0.0f;
			out[3] = 1.0f;
			return;
		}
		const __m128 r = _mm_rsqrt_ps(n2v);
		const __m128 inv = _mm_mul_ps(
			r,
			_mm_sub_ps(
				_mm_set1_ps(1.5f),
				_mm_mul_ps(_mm_mul_ps(_mm_set1_ps(0.5f), n2v), _mm_mul_ps(r, r))));
		_mm_storeu_ps(out, _mm_mul_ps(prod, inv));
	}

	// Shortest-arc unit quaternion slerp (exact nlerp fallback when angle < ~1.8 deg).
	inline void QuatSlerp(const float a[4], const float bIn[4], float fraction, float out[4]) noexcept
	{
		const float t = std::clamp(fraction, 0.0f, 1.0f);
		float bx = bIn[0], by = bIn[1], bz = bIn[2], bw = bIn[3];
		float dot = a[0] * bx + a[1] * by + a[2] * bz + a[3] * bw;
		if (dot < 0.0f) {
			dot = -dot;
			bx = -bx;
			by = -by;
			bz = -bz;
			bw = -bw;
		}
		if (dot > 0.9995f) {
			out[0] = a[0] + (bx - a[0]) * t;
			out[1] = a[1] + (by - a[1]) * t;
			out[2] = a[2] + (bz - a[2]) * t;
			out[3] = a[3] + (bw - a[3]) * t;
			QuatNormalize(out);
			return;
		}
		const float theta = std::acos(std::clamp(dot, -1.0f, 1.0f));
		const float invSin = 1.0f / std::sin(theta);
		const float w0 = std::sin((1.0f - t) * theta) * invSin;
		const float w1 = std::sin(t * theta) * invSin;
		out[0] = a[0] * w0 + bx * w1;
		out[1] = a[1] * w0 + by * w1;
		out[2] = a[2] * w0 + bz * w1;
		out[3] = a[3] * w0 + bw * w1;
		QuatNormalize(out);
	}

	// Trig-free SSE2 cubic-reparameterized hemisphere NLERP (< 0.005 deg error for angles <= 60 deg,
	// falling back to exact SLERP past 120 deg).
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
			QuatSlerp(qa, qb, t, qout);
			return _mm_load_ps(qout);
		}
		const float s = 1.0f - dot;
		const float u = t + (0.3333333f * s * (1.0f + 0.45f * s)) * t * (1.0f - t) * (1.0f - 2.0f * t);
		const __m128 sum = _mm_add_ps(
			_mm_mul_ps(_mm_set1_ps(1.0f - u), a),
			_mm_mul_ps(_mm_set1_ps(u * sgn), b));
		return QuatNormalizeFastSimd(sum);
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
			QuatSlerp(kId, qb, t, qout);
			return _mm_load_ps(qout);
		}
		const float s = 1.0f - dot;
		const float u = t + (0.3333333f * s * (1.0f + 0.45f * s)) * t * (1.0f - t) * (1.0f - 2.0f * t);
		const __m128 sum = _mm_add_ps(
			_mm_mul_ps(_mm_set1_ps(u * sgn), b),
			_mm_setr_ps(0.0f, 0.0f, 0.0f, 1.0f - u));
		return QuatNormalizeFastSimd(sum);
	}

	// Single-pass SSE2 3-corner NLERP: blend (1-scale)*Ident + scale*((1-gait)*qW + gait*qR).
	// Assumes pre-canonicalized (w >= 0) small additive deltas (< 25 deg).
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

	// Skip the hemisphere checks only for grids verified at load time.
	[[nodiscard]] inline __m128 QuatBilinearNlerp4Simd(
		const float q00Data[4], const float q01Data[4],
		const float q10Data[4], const float q11Data[4],
		float w00, float w01, float w10, float w11, bool alignedCorners) noexcept
	{
		const __m128 q00 = _mm_loadu_ps(q00Data);
		const __m128 q01 = _mm_loadu_ps(q01Data);
		const __m128 q10 = _mm_loadu_ps(q10Data);
		const __m128 q11 = _mm_loadu_ps(q11Data);
		__m128 weight01 = _mm_set1_ps(w01);
		__m128 weight10 = _mm_set1_ps(w10);
		__m128 weight11 = _mm_set1_ps(w11);
		if (!alignedCorners) {
			const auto align = [&](const __m128 weight, const __m128 q) {
				const auto flip = _mm_cmplt_ps(SimdDot4(q00, q), _mm_setzero_ps());
				return _mm_xor_ps(weight, _mm_and_ps(flip, _mm_set1_ps(-0.0f)));
			};
			weight01 = align(weight01, q01);
			weight10 = align(weight10, q10);
			weight11 = align(weight11, q11);
		}
		__m128 acc = _mm_mul_ps(_mm_set1_ps(w00), q00);
		acc = _mm_add_ps(acc, _mm_mul_ps(weight01, q01));
		acc = _mm_add_ps(acc, _mm_mul_ps(weight10, q10));
		acc = _mm_add_ps(acc, _mm_mul_ps(weight11, q11));
		return QuatNormalizeFastSimd(acc);
	}

	inline void QuatToScaledAngleAxis(const float qIn[4], float out[3]) noexcept
	{
		float q[4]{ qIn[0], qIn[1], qIn[2], qIn[3] };
		QuatNormalize(q);
		if (q[3] < 0.0f) {
			q[0] = -q[0];
			q[1] = -q[1];
			q[2] = -q[2];
			q[3] = -q[3];
		}
		const float s = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
		if (s < 1e-6f) {
			out[0] = 2.0f * q[0];
			out[1] = 2.0f * q[1];
			out[2] = 2.0f * q[2];
			return;
		}
		const float angle = 2.0f * std::atan2(s, q[3]);
		const float scale = angle / s;
		out[0] = q[0] * scale;
		out[1] = q[1] * scale;
		out[2] = q[2] * scale;
	}

	inline void ScaledAngleAxisToQuat(const float v[3], float out[4]) noexcept
	{
		const float angle = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
		if (angle < 1e-6f || !std::isfinite(angle)) {
			out[0] = 0.5f * v[0];
			out[1] = 0.5f * v[1];
			out[2] = 0.5f * v[2];
			out[3] = 1.0f;
			QuatNormalize(out);
			return;
		}
		const float half = 0.5f * angle;
		const float s = std::sin(half) / angle;
		out[0] = v[0] * s;
		out[1] = v[1] * s;
		out[2] = v[2] * s;
		out[3] = std::cos(half);
	}

	inline void QuatYawZ(float angleCcwRad, float out[4]) noexcept
	{
		const float h = 0.5f * angleCcwRad;
		out[0] = 0.0f;
		out[1] = 0.0f;
		out[2] = std::sin(h);
		out[3] = std::cos(h);
	}

	// Poses COM on the visual body's axes for the current scope, then restores the root yaw offset.
	// Rotations made in between act along the body's forward and right instead of the capsule's.
	class BodyFrameScope
	{
	public:
		BodyFrameScope(float (&comRot)[4], float offsetRootYawCw) noexcept :
			m_comRot(comRot),
			m_active(std::isfinite(offsetRootYawCw) && std::abs(offsetRootYawCw) >= 1e-5f)
		{
			if (m_active) {
				// The offset is clockwise, so the same angle counterclockwise removes it.
				QuatYawZ(offsetRootYawCw, m_turn);
				QuatMul(m_turn, m_comRot, m_comRot);
			}
		}

		~BodyFrameScope()
		{
			if (m_active) {
				m_turn[2] = -m_turn[2];
				QuatMul(m_turn, m_comRot, m_comRot);
			}
		}

		BodyFrameScope(const BodyFrameScope&) = delete;
		BodyFrameScope& operator=(const BodyFrameScope&) = delete;

	private:
		float (&m_comRot)[4];
		float m_turn[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		bool  m_active;
	};

	inline void QuatPitchX(float angleRad, float out[4]) noexcept
	{
		const float h = 0.5f * angleRad;
		out[0] = std::sin(h);
		out[1] = 0.0f;
		out[2] = 0.0f;
		out[3] = std::cos(h);
	}

	inline void QuatRollY(float angleRad, float out[4]) noexcept
	{
		const float h = 0.5f * angleRad;
		out[0] = 0.0f;
		out[1] = std::sin(h);
		out[2] = 0.0f;
		out[3] = std::cos(h);
	}

	inline void QuatAxisAngle(const float axis[3], float angleRad, float out[4]) noexcept
	{
		const float len = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
		if (len < 1e-6f || std::abs(angleRad) < 1e-7f) {
			out[0] = 0.0f;
			out[1] = 0.0f;
			out[2] = 0.0f;
			out[3] = 1.0f;
			return;
		}
		const float inv = 1.0f / len;
		const float h = 0.5f * angleRad;
		const float s = std::sin(h);
		out[0] = axis[0] * inv * s;
		out[1] = axis[1] * inv * s;
		out[2] = axis[2] * inv * s;
		out[3] = std::cos(h);
	}

	inline void QuatRotVec(const float q[4], const float v[3], float out[3]) noexcept
	{
		// Rotate xyz in parallel. The calling pose may store only three floats.
		const __m128 quat = _mm_loadu_ps(q);
		const __m128 vec = _mm_setr_ps(v[0], v[1], v[2], 0.f);
		const __m128 yzx = _mm_shuffle_ps(quat, quat, _MM_SHUFFLE(3, 0, 2, 1));
		const __m128 zxy = _mm_shuffle_ps(quat, quat, _MM_SHUFFLE(3, 1, 0, 2));
		const auto cross = [&](const __m128 x) {
			return _mm_sub_ps(_mm_mul_ps(yzx, _mm_shuffle_ps(x, x, _MM_SHUFFLE(3, 1, 0, 2))),
			                  _mm_mul_ps(zxy, _mm_shuffle_ps(x, x, _MM_SHUFFLE(3, 0, 2, 1))));
		};
		const __m128 t = _mm_mul_ps(_mm_set1_ps(2.f), cross(vec));
		const __m128 w = _mm_shuffle_ps(quat, quat, _MM_SHUFFLE(3, 3, 3, 3));
		const __m128 rotated = _mm_add_ps(_mm_add_ps(vec, _mm_mul_ps(w, t)), cross(t));
		std::memcpy(out, &rotated, 3 * sizeof(float));
	}

	inline void ToLowerInto(std::string_view s, std::string& out)
	{
		out.resize(s.size());
		for (std::size_t i = 0; i < s.size(); ++i) {
			const char c = s[i];
			out[i] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
		}
	}

	[[nodiscard]] inline std::string ToLower(std::string_view s)
	{
		std::string out;
		ToLowerInto(s, out);
		return out;
	}

	// Fixed-window moving-average simulation-dt smoother (eliminates wall-clock frame pacing jitter).
	template <std::size_t N = 4>
	class RollingDtSmoother
	{
	public:
		void Reset() noexcept
		{
			m_head = 0;
			m_count = 0;
		}

		[[nodiscard]] float Smooth(float rawDt, float minDt = 0.002f, float maxDt = 0.10f) noexcept
		{
			if (rawDt < minDt || rawDt > maxDt) {
				return rawDt;
			}
			m_ring[m_head] = rawDt;
			m_head = (m_head + 1) % N;
			if (m_count < N) ++m_count;
			float sum = 0.0f;
			for (std::size_t i = 0; i < m_count; ++i) sum += m_ring[i];
			return sum / static_cast<float>(m_count);
		}

	private:
		std::array<float, N> m_ring{};
		std::size_t          m_head = 0;
		std::size_t          m_count = 0;
	};
}
