#pragma once

// Engine-free critically-damped spring inertializer for pop-free, zero-lag pose transitions.
// Operates directly on AoS JointTrs (pos[3], rot[4] = xyzw) with zero dual-clip sampling.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace OSF::Locomotion::Matching
{
	struct InertialPoseJoint
	{
		float pos[3]{ 0.0f, 0.0f, 0.0f };
		float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // x, y, z, w
	};

	namespace detail
	{
		inline constexpr float kLn2 = 0.69314718056f;

		inline void QuatNormalize(float q[4]) noexcept
		{
			const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
			if (n2 <= 1e-12f || !std::isfinite(n2)) {
				q[0] = q[1] = q[2] = 0.0f;
				q[3] = 1.0f;
				return;
			}
			const float inv = 1.0f / std::sqrt(n2);
			q[0] *= inv;
			q[1] *= inv;
			q[2] *= inv;
			q[3] *= inv;
		}

		inline void QuatMul(const float a[4], const float b[4], float out[4]) noexcept
		{
			const float x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
			const float y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
			const float z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
			const float w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
			out[0] = x;
			out[1] = y;
			out[2] = z;
			out[3] = w;
			QuatNormalize(out);
		}

		// Maps unit quaternion q (positive hemisphere) to scaled-axis rotation vector (angle * axis).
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

		// Exact analytical critically-damped spring decay toward zero.
		inline void DecaySpring(float& x, float& v, float a_halfLife, float a_dt) noexcept
		{
			if (a_halfLife <= 1e-4f) {
				x = 0.0f;
				v = 0.0f;
				return;
			}
			const float y = (4.0f * kLn2) / (2.0f * a_halfLife);  // damping rate = 2*ln(2)/halfLife
			const float j1 = v + x * y;
			const float eydt = std::exp(-y * a_dt);
			x = eydt * (x + j1 * a_dt);
			v = eydt * (v - j1 * y * a_dt);
		}
	}

	class Inertializer
	{
	public:
		void Resize(std::size_t a_jointCount)
		{
			_offsets.assign(a_jointCount, {});
			_prevDisplayed.assign(a_jointCount, {});
			_prevVelPos.assign(a_jointCount, {});
			_prevVelRot.assign(a_jointCount, {});
			_hasPrev = false;
			_active = false;
		}

		void Reset() noexcept
		{
			std::fill(_offsets.begin(), _offsets.end(), JointOffset{});
			_hasPrev = false;
			_active = false;
		}

		// Seed outgoing pose/velocity directly from a captured live engine pose (for smooth vanilla -> MM entry).
		void SeedDisplayed(const std::vector<InertialPoseJoint>& a_livePose) noexcept
		{
			if (a_livePose.size() != _prevDisplayed.size()) return;
			_prevDisplayed = a_livePose;
			for (auto& vp : _prevVelPos) vp = {};
			for (auto& vr : _prevVelRot) vr = {};
			_hasPrev = true;
		}

		// Call immediately when switching target clip/frame (or releasing back to vanilla).
		// Preserves exact outgoing pose at dt=0 (zero pop) and decays residual monotonically
		// with zero initial offset velocity (guaranteed overshoot-free without needing target vel).
		void TriggerTransition(
			const std::vector<InertialPoseJoint>& a_newTargetPose,
			float                                 a_halfLifeSec) noexcept
		{
			if (!_hasPrev || a_newTargetPose.size() != _offsets.size()) {
				return;
			}
			_halfLife = std::max(0.01f, a_halfLifeSec);
			for (std::size_t i = 0; i < _offsets.size(); ++i) {
				const auto& prev = _prevDisplayed[i];
				const auto& next = a_newTargetPose[i];
				auto&       off = _offsets[i];

				for (int k = 0; k < 3; ++k) {
					off.pos[k] = prev.pos[k] - next.pos[k];
					off.posVel[k] = 0.0f;
				}
				const float invNext[4]{ -next.rot[0], -next.rot[1], -next.rot[2], next.rot[3] };
				float       diffQ[4];
				detail::QuatMul(prev.rot, invNext, diffQ);
				detail::QuatToScaledAngleAxis(diffQ, off.rot);
				for (int k = 0; k < 3; ++k) {
					off.rotVel[k] = 0.0f;
				}
			}
			_active = true;
		}

		// Advances spring decay by a_dt and outputs the inertialized pose in a_outDisplayed.
		void Update(
			const std::vector<InertialPoseJoint>& a_targetPose,
			float                                 a_dt,
			std::vector<InertialPoseJoint>&       a_outDisplayed) noexcept
		{
			const std::size_t n = a_targetPose.size();
			if (n != _offsets.size()) {
				a_outDisplayed = a_targetPose;
				return;
			}
			a_outDisplayed.resize(n);
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);

			float maxResidualSq = 0.0f;
			for (std::size_t i = 0; i < n; ++i) {
				auto&       off = _offsets[i];
				const auto& tgt = a_targetPose[i];
				auto&       out = a_outDisplayed[i];

				if (_active) {
					for (int k = 0; k < 3; ++k) {
						detail::DecaySpring(off.pos[k], off.posVel[k], _halfLife, dt);
						detail::DecaySpring(off.rot[k], off.rotVel[k], _halfLife, dt);
						out.pos[k] = tgt.pos[k] + off.pos[k];
						maxResidualSq = std::max(maxResidualSq, off.pos[k] * off.pos[k] + off.rot[k] * off.rot[k]);
					}
					float offQ[4];
					detail::ScaledAngleAxisToQuat(off.rot, offQ);
					detail::QuatMul(offQ, tgt.rot, out.rot);
				} else {
					out = tgt;
				}

				if (_hasPrev && dt > 1e-4f) {
					const auto& prev = _prevDisplayed[i];
					for (int k = 0; k < 3; ++k) {
						_prevVelPos[i].v[k] = std::clamp((out.pos[k] - prev.pos[k]) / dt, -10.0f, 10.0f);
					}
					const float invPrev[4]{ -prev.rot[0], -prev.rot[1], -prev.rot[2], prev.rot[3] };
					float       dq[4];
					detail::QuatMul(out.rot, invPrev, dq);
					float ang[3];
					detail::QuatToScaledAngleAxis(dq, ang);
					for (int k = 0; k < 3; ++k) {
						_prevVelRot[i].v[k] = std::clamp(ang[k] / dt, -25.0f, 25.0f);
					}
				}
				_prevDisplayed[i] = out;
			}

			_hasPrev = true;
			if (_active && maxResidualSq < 1e-7f) {
				_active = false;
			}
		}

		[[nodiscard]] bool IsActive() const noexcept { return _active; }

	private:
		struct Vec3Arr { float v[3]{ 0.0f, 0.0f, 0.0f }; };
		struct JointOffset
		{
			float pos[3]{ 0.0f, 0.0f, 0.0f };
			float posVel[3]{ 0.0f, 0.0f, 0.0f };
			float rot[3]{ 0.0f, 0.0f, 0.0f };
			float rotVel[3]{ 0.0f, 0.0f, 0.0f };
		};

		std::vector<JointOffset>       _offsets;
		std::vector<InertialPoseJoint> _prevDisplayed;
		std::vector<Vec3Arr>           _prevVelPos;
		std::vector<Vec3Arr>           _prevVelRot;
		float                          _halfLife = 0.09f;
		bool                           _hasPrev = false;
		bool                           _active = false;
	};
}
