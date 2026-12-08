#pragma once

// Engine-free UE 5.8 GASP-style Dead Blending inertializer for silky, pop-free,
// velocity-preserving pose transitions with zero dual-clip sampling.
//
// How Dead Blending works (matches UE 5.4-5.8 AnimNode_DeadBlending):
//   - On TriggerTransition, snapshots the outgoing displayed pose AND its clamped per-joint
//     linear & angular velocities.
//   - While blending over `blendDuration`, extrapolates the outgoing pose forward using
//     exponentially decaying velocities (smooth momentum coast with zero velocity hitch),
//     and crossfades into the live incoming target pose with a C2 quintic smoothstep curve.
//   - Stackable: triggering a new transition mid-blend snapshots the live blended pose &
//     velocity seamlessly with zero discontinuity.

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

		inline void QuatSlerp(const float a[4], const float bIn[4], float t, float out[4]) noexcept
		{
			float b[4]{ bIn[0], bIn[1], bIn[2], bIn[3] };
			float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
			if (dot < 0.0f) {
				dot = -dot;
				for (int k = 0; k < 4; ++k) b[k] = -b[k];
			}
			if (dot > 0.9995f) {
				for (int k = 0; k < 4; ++k) out[k] = a[k] + (b[k] - a[k]) * t;
				QuatNormalize(out);
				return;
			}
			const float theta = std::acos(std::clamp(dot, -1.0f, 1.0f));
			const float invSin = 1.0f / std::sin(theta);
			const float w0 = std::sin((1.0f - t) * theta) * invSin;
			const float w1 = std::sin(t * theta) * invSin;
			for (int k = 0; k < 4; ++k) {
				out[k] = a[k] * w0 + b[k] * w1;
			}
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
	}

	class Inertializer
	{
	public:
		struct DeadBlendConfig
		{
			float extrapHalfLifeSec = 0.055f;  // smooth outgoing momentum decay (matches UE5 DeadBlending)
			float maxTransVelMps = 2.5f;       // clamp outgoing linear extrapolation speed
			float maxRotVelRadPerSec = 9.0f;   // clamp outgoing angular extrapolation speed
		};

		void Resize(std::size_t a_jointCount)
		{
			_srcPose.assign(a_jointCount, {});
			_srcVelPos.assign(a_jointCount, {});
			_srcVelRot.assign(a_jointCount, {});
			_prevDisplayed.assign(a_jointCount, {});
			_prevVelPos.assign(a_jointCount, {});
			_prevVelRot.assign(a_jointCount, {});
			_blendElapsed = 0.0f;
			_blendDuration = 0.20f;
			_hasPrev = false;
			_active = false;
		}

		void Reset() noexcept
		{
			_blendElapsed = 0.0f;
			_hasPrev = false;
			_active = false;
		}

		// Seed outgoing pose directly from a captured live engine pose (for smooth vanilla -> MM entry).
		void SeedDisplayed(const std::vector<InertialPoseJoint>& a_livePose) noexcept
		{
			if (a_livePose.size() != _prevDisplayed.size()) return;
			_prevDisplayed = a_livePose;
			for (auto& vp : _prevVelPos) vp = {};
			for (auto& vr : _prevVelRot) vr = {};
			_hasPrev = true;
		}

		// Records the FINAL post-warped rendered pose (after OffsetRootBone, OrientationWarper,
		// AdditiveLeanAndLook, and FootLockIK) so any future TriggerTransition back to vanilla starts
		// from the exact on-screen pose with zero 1-frame warp snap.
		// Optional a_drivenIndices restricts per-frame velocity updates to driven bones only once
		// _prevDisplayed has been initialized.
		void RecordFinalDisplayedPose(
			const std::vector<InertialPoseJoint>& a_finalPose,
			float                                 a_dt,
			const std::uint16_t*                  a_drivenIndices = nullptr,
			std::size_t                           a_drivenCount = 0) noexcept
		{
			const std::size_t n = a_finalPose.size();
			if (n != _prevDisplayed.size()) return;
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (_hasPrev && dt > 1e-4f) {
				const float invDt = 1.0f / dt;
				auto recordJoint = [&](std::size_t i) noexcept {
					const auto& out = a_finalPose[i];
					const auto& prev = _prevDisplayed[i];
					for (int k = 0; k < 3; ++k) {
						_prevVelPos[i].v[k] = std::clamp((out.pos[k] - prev.pos[k]) * invDt, -10.0f, 10.0f);
					}
					const float invPrev[4]{ -prev.rot[0], -prev.rot[1], -prev.rot[2], prev.rot[3] };
					float dq[4];
					detail::QuatMul(out.rot, invPrev, dq);
					float ang[3];
					detail::QuatToScaledAngleAxis(dq, ang);
					for (int k = 0; k < 3; ++k) {
						_prevVelRot[i].v[k] = std::clamp(ang[k] * invDt, -25.0f, 25.0f);
					}
					_prevDisplayed[i] = out;
				};
				if (a_drivenIndices && a_drivenCount > 0) {
					for (std::size_t idx = 0; idx < a_drivenCount; ++idx) {
						const std::size_t j = a_drivenIndices[idx];
						if (j < n) {
							recordJoint(j);
						}
					}
				} else {
					for (std::size_t i = 0; i < n; ++i) {
						recordJoint(i);
					}
				}
			} else {
				_prevDisplayed = a_finalPose;
				for (auto& vp : _prevVelPos) vp = {};
				for (auto& vr : _prevVelRot) vr = {};
			}
			_hasPrev = true;
		}

		// Starts a UE 5.8 Dead Blending transition from the current displayed pose & velocity
		// toward incoming clip frames over `a_blendDurationSec`.
		// Preserves exact outgoing pose AND momentum at dt=0 with smooth C2 quintic convergence.
		void TriggerTransition(
			const std::vector<InertialPoseJoint>& /*a_newTargetPose*/,
			float                                 a_blendDurationSec,
			const DeadBlendConfig&                a_cfg = {}) noexcept
		{
			if (!_hasPrev || _prevDisplayed.size() != _srcPose.size()) {
				return;
			}
			_blendDuration = std::clamp(a_blendDurationSec, 0.05f, 0.45f);
			_blendElapsed = 0.0f;
			_extrapHalfLife = std::max(0.015f, a_cfg.extrapHalfLifeSec);

			for (std::size_t i = 0; i < _srcPose.size(); ++i) {
				_srcPose[i] = _prevDisplayed[i];

				// Clamp outgoing linear & angular velocity magnitudes (preserving direction).
				const auto& vp = _prevVelPos[i].v;
				const float vpMag = std::sqrt(vp[0] * vp[0] + vp[1] * vp[1] + vp[2] * vp[2]);
				const float vpScale = (vpMag > a_cfg.maxTransVelMps && vpMag > 1e-5f)
					? (a_cfg.maxTransVelMps / vpMag) : 1.0f;
				for (int k = 0; k < 3; ++k) {
					_srcVelPos[i].v[k] = vp[k] * vpScale;
				}

				const auto& vr = _prevVelRot[i].v;
				const float vrMag = std::sqrt(vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2]);
				const float vrScale = (vrMag > a_cfg.maxRotVelRadPerSec && vrMag > 1e-5f)
					? (a_cfg.maxRotVelRadPerSec / vrMag) : 1.0f;
				for (int k = 0; k < 3; ++k) {
					_srcVelRot[i].v[k] = vr[k] * vrScale;
				}
			}
			_active = true;
		}

		// Advances Dead Blending extrapolation + C2 quintic crossfade by a_dt and outputs displayed pose.
		// Pass a_recordHistory = false when the caller will invoke RecordFinalDisplayedPose() later
		// on the same frame after applying pose warping/IK (avoids overwriting _prevDisplayed with the
		// pre-warp pose and eliminates duplicate per-joint quaternion log-maps).
		void Update(
			const std::vector<InertialPoseJoint>& a_targetPose,
			float                                 a_dt,
			std::vector<InertialPoseJoint>&       a_outDisplayed,
			bool                                  a_recordHistory = true) noexcept
		{
			const std::size_t n = a_targetPose.size();
			if (n != _srcPose.size()) {
				a_outDisplayed = a_targetPose;
				return;
			}
			a_outDisplayed.resize(n);
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);

			float alpha = 1.0f;
			float extrapInt = 0.0f;
			float velDecay = 1.0f;
			if (_active) {
				_blendElapsed += dt;
				const float u = std::clamp(_blendElapsed / std::max(0.01f, _blendDuration), 0.0f, 1.0f);
				// C2 quintic smoothstep: zero velocity & zero acceleration at both u=0 and u=1.
				alpha = u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);

				// Analytical integral of v0 * exp(-k * t) over [0, dt] = v0 * (1 - exp(-k*dt)) / k.
				const float kRate = detail::kLn2 / std::max(0.015f, _extrapHalfLife);
				velDecay = std::exp(-kRate * dt);
				extrapInt = (dt > 1e-6f) ? ((1.0f - velDecay) / kRate) : 0.0f;
			}

			const bool blending = _active && alpha < 0.9999f;
			if (!blending && !a_recordHistory) {
				a_outDisplayed = a_targetPose;
				if (_active && _blendElapsed >= _blendDuration) {
					_active = false;
				}
				return;
			}

			const float invDt = (dt > 1e-4f) ? (1.0f / dt) : 0.0f;
			for (std::size_t i = 0; i < n; ++i) {
				const auto& tgt = a_targetPose[i];
				auto&       out = a_outDisplayed[i];

				if (blending) {
					auto& src = _srcPose[i];
					auto& vp = _srcVelPos[i].v;
					auto& vr = _srcVelRot[i].v;

					// Extrapolate outgoing pose smoothly along decaying momentum.
					if (extrapInt > 0.0f) {
						for (int k = 0; k < 3; ++k) {
							src.pos[k] += vp[k] * extrapInt;
							vp[k] *= velDecay;
						}
						const float dAng[3]{ vr[0] * extrapInt, vr[1] * extrapInt, vr[2] * extrapInt };
						float dq[4];
						detail::ScaledAngleAxisToQuat(dAng, dq);
						float nextSrcRot[4];
						detail::QuatMul(dq, src.rot, nextSrcRot);
						for (int k = 0; k < 4; ++k) src.rot[k] = nextSrcRot[k];
						for (int k = 0; k < 3; ++k) vr[k] *= velDecay;
					}

					// Crossfade extrapolated outgoing pose -> incoming target pose.
					for (int k = 0; k < 3; ++k) {
						out.pos[k] = src.pos[k] + (tgt.pos[k] - src.pos[k]) * alpha;
					}
					detail::QuatSlerp(src.rot, tgt.rot, alpha, out.rot);
				} else {
					out = tgt;
				}

				if (a_recordHistory) {
					if (_hasPrev && invDt > 0.0f) {
						const auto& prev = _prevDisplayed[i];
						for (int k = 0; k < 3; ++k) {
							_prevVelPos[i].v[k] = std::clamp((out.pos[k] - prev.pos[k]) * invDt, -10.0f, 10.0f);
						}
						const float invPrev[4]{ -prev.rot[0], -prev.rot[1], -prev.rot[2], prev.rot[3] };
						float       dq[4];
						detail::QuatMul(out.rot, invPrev, dq);
						float ang[3];
						detail::QuatToScaledAngleAxis(dq, ang);
						for (int k = 0; k < 3; ++k) {
							_prevVelRot[i].v[k] = std::clamp(ang[k] * invDt, -25.0f, 25.0f);
						}
					}
					_prevDisplayed[i] = out;
				}
			}

			if (a_recordHistory) {
				_hasPrev = true;
			}
			if (_active && _blendElapsed >= _blendDuration) {
				_active = false;
			}
		}

		[[nodiscard]] bool IsActive() const noexcept { return _active; }

	private:
		struct Vec3Arr { float v[3]{ 0.0f, 0.0f, 0.0f }; };

		std::vector<InertialPoseJoint> _srcPose;
		std::vector<Vec3Arr>           _srcVelPos;
		std::vector<Vec3Arr>           _srcVelRot;
		std::vector<InertialPoseJoint> _prevDisplayed;
		std::vector<Vec3Arr>           _prevVelPos;
		std::vector<Vec3Arr>           _prevVelRot;
		float                          _blendElapsed = 0.0f;
		float                          _blendDuration = 0.20f;
		float                          _extrapHalfLife = 0.055f;
		bool                           _hasPrev = false;
		bool                           _active = false;
	};
}
