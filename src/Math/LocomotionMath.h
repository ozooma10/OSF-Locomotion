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
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Math
{
	inline constexpr float kPi = 3.14159265358979323846f;
	inline constexpr float kTwoPi = 6.28318530717958647692f;
	inline constexpr float kLn2 = 0.69314718056f;
	inline constexpr float kDegToRad = kPi / 180.0f;
	inline constexpr float kRadToDeg = 180.0f / kPi;

	// Unified AoS joint transform (pos[3], rot[4] = xyzw) shared by ClipLoader, BlendStack,
	// Inertializer, PoseWarping, and FootLockIK (zero struct-conversion copies).
	struct PoseJoint
	{
		float pos[3]{ 0.0f, 0.0f, 0.0f };
		float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // x, y, z, w
	};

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

	// Exact zero-overshoot exponential half-life decay factor in (0, 1].
	[[nodiscard]] inline float ExpDecay(float a_dt, float a_halfLifeSec, float a_minHalfLifeSec = 0.01f) noexcept
	{
		return std::exp(-kLn2 * a_dt / std::max(a_minHalfLifeSec, a_halfLifeSec));
	}

	// Exact zero-overshoot exponential half-life approach alpha in [0, 1).
	[[nodiscard]] inline float ExpAlpha(float a_dt, float a_halfLifeSec, float a_minHalfLifeSec = 0.01f) noexcept
	{
		return 1.0f - ExpDecay(a_dt, a_halfLifeSec, a_minHalfLifeSec);
	}

	// Soft saturation: linear near 0, smoothly approaches +/-a_limit without a hard wall kink.
	[[nodiscard]] inline float SoftClamp(float a_val, float a_limit) noexcept
	{
		if (a_limit <= 1e-4f) return 0.0f;
		return a_limit * std::tanh(a_val / a_limit);
	}

	// C1-continuous soft-knee clamp: exact identity for |x| <= a_knee, then smoothly saturates toward +/-a_limit.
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

	[[nodiscard]] inline float QuinticSmoothstep(float a_u) noexcept
	{
		const float u = std::clamp(a_u, 0.0f, 1.0f);
		return u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);
	}

	struct CritDampCoeffs
	{
		float y = 0.0f;
		float e = 1.0f;
		float yDt = 0.0f;
		float dt = 0.0f;

		[[nodiscard]] static CritDampCoeffs Make(float a_halfLifeSec, float a_dt) noexcept
		{
			const float yVal = (2.0f * kLn2) / std::max(0.01f, a_halfLifeSec);
			const float yDtVal = yVal * a_dt;
			return { yVal, std::exp(-yDtVal), yDtVal, a_dt };
		}
	};

	inline void DecayCriticallyDamped(float& a_x, float& a_v, float a_halfLifeSec, float a_dt) noexcept
	{
		const float y = (2.0f * kLn2) / std::max(0.01f, a_halfLifeSec);
		const float j1 = a_v + a_x * y;
		const float e = std::exp(-y * a_dt);
		a_x = e * (a_x + j1 * a_dt);
		a_v = e * (a_v - j1 * y * a_dt);
	}

	inline void ApproachCriticallyDamped(
		float& a_x,
		float& a_v,
		float  a_target,
		float  a_halfLifeSec,
		float  a_dt) noexcept
	{
		float err = a_x - a_target;
		DecayCriticallyDamped(err, a_v, a_halfLifeSec, a_dt);
		a_x = a_target + err;
	}

	inline void ApproachCriticallyDamped(
		float&                a_x,
		float&                a_v,
		float                 a_target,
		const CritDampCoeffs& a_c) noexcept
	{
		const float err = a_x - a_target;
		const float j1 = a_v + err * a_c.y;
		a_x = a_target + a_c.e * (err + j1 * a_c.dt);
		a_v = a_c.e * (a_v - j1 * a_c.yDt);
	}

	// Rotates a 2D world delta (dx, dy) into Starfield actor-local (+X right, +Y forward) given cos/sin(heading).
	inline void WorldDeltaToActorLocal(
		float  a_worldDx,
		float  a_worldDy,
		float  a_cosH,
		float  a_sinH,
		float& a_outLocalX,
		float& a_outLocalY) noexcept
	{
		a_outLocalX = a_worldDx * a_cosH - a_worldDy * a_sinH;
		a_outLocalY = a_worldDx * a_sinH + a_worldDy * a_cosH;
	}

	inline void WorldDeltaToActorLocal(
		float  a_worldDx,
		float  a_worldDy,
		float  a_headingRad,
		float& a_outLocalX,
		float& a_outLocalY) noexcept
	{
		WorldDeltaToActorLocal(a_worldDx, a_worldDy, std::cos(a_headingRad), std::sin(a_headingRad), a_outLocalX, a_outLocalY);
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

	inline void QuatNormalize(float a_q[4]) noexcept
	{
		const __m128 q = _mm_loadu_ps(a_q);
		const __m128 p = _mm_mul_ps(q, q);
		const __m128 s = _mm_add_ps(p, _mm_shuffle_ps(p, p, _MM_SHUFFLE(2, 3, 0, 1)));
		const __m128 n2v = _mm_add_ps(s, _mm_shuffle_ps(s, s, _MM_SHUFFLE(1, 0, 3, 2)));
		const float n2 = _mm_cvtss_f32(n2v);
		if (n2 <= 1e-12f || !std::isfinite(n2)) {
			a_q[0] = a_q[1] = a_q[2] = 0.0f;
			a_q[3] = 1.0f;
			return;
		}
		const __m128 r = _mm_rsqrt_ps(n2v);
		const __m128 inv = _mm_mul_ps(
			r,
			_mm_sub_ps(
				_mm_set1_ps(1.5f),
				_mm_mul_ps(_mm_mul_ps(_mm_set1_ps(0.5f), n2v), _mm_mul_ps(r, r))));
		_mm_storeu_ps(a_q, _mm_mul_ps(q, inv));
	}

	inline void QuatConj(const float a_q[4], float a_out[4]) noexcept
	{
		a_out[0] = -a_q[0];
		a_out[1] = -a_q[1];
		a_out[2] = -a_q[2];
		a_out[3] = a_q[3];
	}

	inline void QuatMul(const float a_a[4], const float a_b[4], float a_out[4]) noexcept
	{
		const __m128 a = _mm_loadu_ps(a_a);
		const __m128 b = _mm_loadu_ps(a_b);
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
		const __m128 prod = _mm_add_ps(_mm_add_ps(t0, t1), _mm_add_ps(t2, t3));

		const __m128 p = _mm_mul_ps(prod, prod);
		const __m128 s = _mm_add_ps(p, _mm_shuffle_ps(p, p, _MM_SHUFFLE(2, 3, 0, 1)));
		const __m128 n2v = _mm_add_ps(s, _mm_shuffle_ps(s, s, _MM_SHUFFLE(1, 0, 3, 2)));
		const float n2 = _mm_cvtss_f32(n2v);
		if (n2 <= 1e-12f || !std::isfinite(n2)) {
			a_out[0] = a_out[1] = a_out[2] = 0.0f;
			a_out[3] = 1.0f;
			return;
		}
		const __m128 r = _mm_rsqrt_ps(n2v);
		const __m128 inv = _mm_mul_ps(
			r,
			_mm_sub_ps(
				_mm_set1_ps(1.5f),
				_mm_mul_ps(_mm_mul_ps(_mm_set1_ps(0.5f), n2v), _mm_mul_ps(r, r))));
		_mm_storeu_ps(a_out, _mm_mul_ps(prod, inv));
	}

	// Shortest-arc unit quaternion slerp (exact nlerp fallback when angle < ~1.8 deg).
	inline void QuatSlerp(const float a_a[4], const float a_bIn[4], float a_t, float a_out[4]) noexcept
	{
		const float t = std::clamp(a_t, 0.0f, 1.0f);
		float bx = a_bIn[0], by = a_bIn[1], bz = a_bIn[2], bw = a_bIn[3];
		float dot = a_a[0] * bx + a_a[1] * by + a_a[2] * bz + a_a[3] * bw;
		if (dot < 0.0f) {
			dot = -dot;
			bx = -bx;
			by = -by;
			bz = -bz;
			bw = -bw;
		}
		if (dot > 0.9995f) {
			a_out[0] = a_a[0] + (bx - a_a[0]) * t;
			a_out[1] = a_a[1] + (by - a_a[1]) * t;
			a_out[2] = a_a[2] + (bz - a_a[2]) * t;
			a_out[3] = a_a[3] + (bw - a_a[3]) * t;
			QuatNormalize(a_out);
			return;
		}
		const float theta = std::acos(std::clamp(dot, -1.0f, 1.0f));
		const float invSin = 1.0f / std::sin(theta);
		const float w0 = std::sin((1.0f - t) * theta) * invSin;
		const float w1 = std::sin(t * theta) * invSin;
		a_out[0] = a_a[0] * w0 + bx * w1;
		a_out[1] = a_a[1] * w0 + by * w1;
		a_out[2] = a_a[2] * w0 + bz * w1;
		a_out[3] = a_a[3] * w0 + bw * w1;
		QuatNormalize(a_out);
	}

	inline void QuatToScaledAngleAxis(const float a_qIn[4], float a_out[3]) noexcept
	{
		float q[4]{ a_qIn[0], a_qIn[1], a_qIn[2], a_qIn[3] };
		QuatNormalize(q);
		if (q[3] < 0.0f) {
			q[0] = -q[0];
			q[1] = -q[1];
			q[2] = -q[2];
			q[3] = -q[3];
		}
		const float s = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
		if (s < 1e-6f) {
			a_out[0] = 2.0f * q[0];
			a_out[1] = 2.0f * q[1];
			a_out[2] = 2.0f * q[2];
			return;
		}
		const float angle = 2.0f * std::atan2(s, q[3]);
		const float scale = angle / s;
		a_out[0] = q[0] * scale;
		a_out[1] = q[1] * scale;
		a_out[2] = q[2] * scale;
	}

	inline void ScaledAngleAxisToQuat(const float a_v[3], float a_out[4]) noexcept
	{
		const float angle = std::sqrt(a_v[0] * a_v[0] + a_v[1] * a_v[1] + a_v[2] * a_v[2]);
		if (angle < 1e-6f || !std::isfinite(angle)) {
			a_out[0] = 0.5f * a_v[0];
			a_out[1] = 0.5f * a_v[1];
			a_out[2] = 0.5f * a_v[2];
			a_out[3] = 1.0f;
			QuatNormalize(a_out);
			return;
		}
		const float half = 0.5f * angle;
		const float s = std::sin(half) / angle;
		a_out[0] = a_v[0] * s;
		a_out[1] = a_v[1] * s;
		a_out[2] = a_v[2] * s;
		a_out[3] = std::cos(half);
	}

	inline void QuatYawZ(float a_angleCcwRad, float a_out[4]) noexcept
	{
		const float h = 0.5f * a_angleCcwRad;
		a_out[0] = 0.0f;
		a_out[1] = 0.0f;
		a_out[2] = std::sin(h);
		a_out[3] = std::cos(h);
	}

	inline void QuatPitchX(float a_angleRad, float a_out[4]) noexcept
	{
		const float h = 0.5f * a_angleRad;
		a_out[0] = std::sin(h);
		a_out[1] = 0.0f;
		a_out[2] = 0.0f;
		a_out[3] = std::cos(h);
	}

	inline void QuatRollY(float a_angleRad, float a_out[4]) noexcept
	{
		const float h = 0.5f * a_angleRad;
		a_out[0] = 0.0f;
		a_out[1] = std::sin(h);
		a_out[2] = 0.0f;
		a_out[3] = std::cos(h);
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

	inline void ToLowerInto(std::string_view a_s, std::string& a_out)
	{
		a_out.resize(a_s.size());
		for (std::size_t i = 0; i < a_s.size(); ++i) {
			const char c = a_s[i];
			a_out[i] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
		}
	}

	[[nodiscard]] inline std::string ToLower(std::string_view a_s)
	{
		std::string out;
		ToLowerInto(a_s, out);
		return out;
	}

	// Fixed-window moving-average simulation-dt smoother (eliminates wall-clock frame pacing jitter).
	template <std::size_t N = 4>
	class RollingDtSmoother
	{
	public:
		void Reset() noexcept
		{
			_head = 0;
			_count = 0;
		}

		[[nodiscard]] float Smooth(float a_rawDt, float a_minDt = 0.002f, float a_maxDt = 0.10f) noexcept
		{
			if (a_rawDt < a_minDt || a_rawDt > a_maxDt) {
				return a_rawDt;
			}
			_ring[_head] = a_rawDt;
			_head = (_head + 1) % N;
			if (_count < N) ++_count;
			float sum = 0.0f;
			for (std::size_t i = 0; i < _count; ++i) sum += _ring[i];
			return sum / static_cast<float>(_count);
		}

	private:
		std::array<float, N> _ring{};
		std::size_t          _head = 0;
		std::size_t          _count = 0;
	};
}
