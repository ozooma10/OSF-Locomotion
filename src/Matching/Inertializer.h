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

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace OSF::Locomotion::Matching
{
	using InertialPoseJoint = Math::PoseJoint;

	namespace detail
	{
		using Math::kLn2;
		using Math::QuatNormalize;
		using Math::QuatMul;
		using Math::QuatSlerp;
		using Math::QuatToScaledAngleAxis;
		using Math::ScaledAngleAxisToQuat;
	}

	class Inertializer
	{
	public:
		struct DeadBlendConfig
		{
			float extrapHalfLifeSec = 0.055f;  // smooth outgoing momentum decay (matches UE5 DeadBlending)
			float maxTransVelMps = 2.5f;       // clamp outgoing linear extrapolation speed
			float maxRotVelRadPerSec = 9.0f;   // clamp outgoing angular extrapolation speed
			// Opt in only for canceled directional actions. Other handoffs keep their timing.
			std::array<int, 7> interruptionJoints{ -1, -1, -1, -1, -1, -1, -1 };
		};

		void Resize(std::size_t a_jointCount)
		{
			_srcPose.assign(a_jointCount, {});
			_srcVelPos.assign(a_jointCount, {});
			_srcVelRot.assign(a_jointCount, {});
			_poseRing[0].assign(a_jointCount, {});
			_poseRing[1].assign(a_jointCount, {});
			_curSlot = 0u;
			_blendElapsed = 0.0f;
			_blendDuration = 0.20f;
			_lastRecordDt = 0.0f;
			_lastDrivenCount = 0u;
			_hasPrev = false;
			_hasPrevPrev = false;
			_ringSynced = false;
			_active = false;
		}

		void Reset() noexcept
		{
			_curSlot = 0u;
			_blendElapsed = 0.0f;
			_lastRecordDt = 0.0f;
			_lastDrivenCount = 0u;
			_hasPrev = false;
			_hasPrevPrev = false;
			_ringSynced = false;
			_active = false;
		}

		// Seed outgoing pose directly from a captured live engine pose (for smooth vanilla -> MM entry).
		void SeedDisplayed(const std::vector<InertialPoseJoint>& a_livePose) noexcept
		{
			const std::size_t n = a_livePose.size();
			if (n != _poseRing[0].size()) return;
			if (n > 0u) {
				std::memcpy(_poseRing[0].data(), a_livePose.data(), n * sizeof(InertialPoseJoint));
			}
			_curSlot = 0u;
			_lastRecordDt = 0.0f;
			_lastDrivenCount = 0u;
			_hasPrev = true;
			_hasPrevPrev = false;
			_ringSynced = false;
		}

		// Records the FINAL post-warped rendered pose (after OffsetRootBone, OrientationWarper,
		// AdditiveLeanAndLook, and FootLockIK) into a 2-frame pose ring so any future
		// TriggerTransition computes exact outgoing linear & angular velocities lazily on demand
		// (eliminating 71+ per-frame quaternion log-maps on non-transition frames!).
		void RecordFinalDisplayedPose(
			const std::vector<InertialPoseJoint>& a_finalPose,
			float                                 a_dt,
			const std::uint16_t*                  a_drivenIndices = nullptr,
			std::size_t                           a_drivenCount = 0) noexcept
		{
			const std::size_t n = a_finalPose.size();
			if (n != _poseRing[0].size() || n == 0u) return;
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (_hasPrev && dt > 1e-4f) {
				const std::uint8_t nextSlot = _curSlot ^ 1u;
				InertialPoseJoint* const dst = _poseRing[nextSlot].data();
				const InertialPoseJoint* const src = a_finalPose.data();
				if (a_drivenIndices && a_drivenCount > 0u) {
					if (!_ringSynced || _lastDrivenCount != a_drivenCount) {
						std::memcpy(dst, _poseRing[_curSlot].data(), n * sizeof(InertialPoseJoint));
						_ringSynced = true;
						_lastDrivenCount = a_drivenCount;
					}
					for (std::size_t idx = 0; idx < a_drivenCount; ++idx) {
						const std::size_t j = a_drivenIndices[idx];
						if (j < n) {
							dst[j] = src[j];
						}
					}
				} else {
					std::memcpy(dst, src, n * sizeof(InertialPoseJoint));
					_ringSynced = false;
					_lastDrivenCount = 0u;
				}
				_curSlot = nextSlot;
				_lastRecordDt = dt;
				_hasPrevPrev = true;
			} else {
				std::memcpy(_poseRing[0].data(), a_finalPose.data(), n * sizeof(InertialPoseJoint));
				_curSlot = 0u;
				_lastRecordDt = 0.0f;
				_lastDrivenCount = 0u;
				_hasPrev = true;
				_hasPrevPrev = false;
				_ringSynced = false;
			}
		}

		// Starts a UE 5.8 Dead Blending transition from the current displayed pose & velocity
		// toward incoming clip frames over `a_blendDurationSec`.
		// Preserves exact outgoing pose AND momentum at dt=0 with smooth C2 quintic convergence.
		void TriggerTransition(
			const std::vector<InertialPoseJoint>& /*a_newTargetPose*/,
			float                                 a_blendDurationSec,
			const DeadBlendConfig&                a_cfg = {}) noexcept
		{
			const std::size_t n = _srcPose.size();
			if (!_hasPrev || _poseRing[0].size() != n || n == 0u) {
				return;
			}
			_blendDuration = std::clamp(a_blendDurationSec, 0.05f, 0.45f);
			_blendElapsed = 0.0f;
			_extrapHalfLife = std::max(0.015f, a_cfg.extrapHalfLifeSec);
			_interruptionJoints = a_cfg.interruptionJoints;

			const InertialPoseJoint* const cur = _poseRing[_curSlot].data();
			std::memcpy(_srcPose.data(), cur, n * sizeof(InertialPoseJoint));

			if (_hasPrevPrev && _lastRecordDt > 1e-4f) {
				const InertialPoseJoint* const prev = _poseRing[_curSlot ^ 1u].data();
				const float invDt = 1.0f / _lastRecordDt;
				const float maxTransSq = a_cfg.maxTransVelMps * a_cfg.maxTransVelMps;
				const float maxRotSq = a_cfg.maxRotVelRadPerSec * a_cfg.maxRotVelRadPerSec;

				for (std::size_t i = 0; i < n; ++i) {
					const auto& c = cur[i];
					const auto& p = prev[i];

					float vp[3]{
						std::clamp((c.pos[0] - p.pos[0]) * invDt, -10.0f, 10.0f),
						std::clamp((c.pos[1] - p.pos[1]) * invDt, -10.0f, 10.0f),
						std::clamp((c.pos[2] - p.pos[2]) * invDt, -10.0f, 10.0f),
					};
					const float vpSq = vp[0] * vp[0] + vp[1] * vp[1] + vp[2] * vp[2];
					if (vpSq > maxTransSq && vpSq > 1e-10f) {
						const float vpScale = a_cfg.maxTransVelMps / std::sqrt(vpSq);
						vp[0] *= vpScale; vp[1] *= vpScale; vp[2] *= vpScale;
					}
					_srcVelPos[i].v[0] = vp[0];
					_srcVelPos[i].v[1] = vp[1];
					_srcVelPos[i].v[2] = vp[2];

					const float dot = c.rot[0] * p.rot[0] + c.rot[1] * p.rot[1] + c.rot[2] * p.rot[2] + c.rot[3] * p.rot[3];
					if (std::abs(dot) >= 0.9999995f) {
						_srcVelRot[i] = {};
					} else {
						const float invPrev[4]{ -p.rot[0], -p.rot[1], -p.rot[2], p.rot[3] };
						float dq[4];
						detail::QuatMul(c.rot, invPrev, dq);
						float ang[3];
						detail::QuatToScaledAngleAxis(dq, ang);
						float vr[3]{
							std::clamp(ang[0] * invDt, -25.0f, 25.0f),
							std::clamp(ang[1] * invDt, -25.0f, 25.0f),
							std::clamp(ang[2] * invDt, -25.0f, 25.0f),
						};
						const float vrSq = vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2];
						if (vrSq > maxRotSq && vrSq > 1e-10f) {
							const float vrScale = a_cfg.maxRotVelRadPerSec / std::sqrt(vrSq);
							vr[0] *= vrScale; vr[1] *= vrScale; vr[2] *= vrScale;
						}
						_srcVelRot[i].v[0] = vr[0];
						_srcVelRot[i].v[1] = vr[1];
						_srcVelRot[i].v[2] = vr[2];
					}
				}
			} else {
				std::memset(_srcVelPos.data(), 0, n * sizeof(Vec3Arr));
				std::memset(_srcVelRot.data(), 0, n * sizeof(Vec3Arr));
			}
			_active = true;
		}

		// Advances Dead Blending extrapolation + C2 quintic crossfade by a_dt and outputs displayed pose.
		// Pass a_recordHistory = false when the caller will invoke RecordFinalDisplayedPose() later
		// on the same frame after applying pose warping/IK.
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
				// The new clip has not been sampled at TriggerTransition time. Measure
				// the first real incoming pose once, before advancing the blend clock.
				if (_interruptionJoints[0] >= 0) {
					AdaptInterruptionDuration(a_targetPose);
					_interruptionJoints[0] = -1;
				}
				_blendElapsed += dt;
				const float u = std::clamp(_blendElapsed / std::max(0.01f, _blendDuration), 0.0f, 1.0f);
				// C2 quintic smoothstep: zero velocity & zero acceleration at both u=0 and u=1.
				alpha = Math::QuinticSmoothstep(u);

				// Analytical integral of v0 * exp(-k * t) over [0, dt] = v0 * (1 - exp(-k*dt)) / k.
				const float kRate = detail::kLn2 / std::max(0.015f, _extrapHalfLife);
				velDecay = std::exp(-kRate * dt);
				extrapInt = (dt > 1e-6f) ? ((1.0f - velDecay) / kRate) : 0.0f;
			}

			const bool blending = _active && alpha < 0.9999f;
			if (!blending) {
				if (n > 0u) {
					std::memcpy(a_outDisplayed.data(), a_targetPose.data(), n * sizeof(InertialPoseJoint));
				}
			} else {
				const InertialPoseJoint* const tgtArr = a_targetPose.data();
				InertialPoseJoint* const outArr = a_outDisplayed.data();
				for (std::size_t i = 0; i < n; ++i) {
					const auto& tgt = tgtArr[i];
					auto&       out = outArr[i];
					auto&       src = _srcPose[i];
					auto&       vp = _srcVelPos[i].v;
					auto&       vr = _srcVelRot[i].v;

					// Extrapolate outgoing pose smoothly along decaying momentum.
					if (extrapInt > 0.0f) {
						src.pos[0] += vp[0] * extrapInt; vp[0] *= velDecay;
						src.pos[1] += vp[1] * extrapInt; vp[1] *= velDecay;
						src.pos[2] += vp[2] * extrapInt; vp[2] *= velDecay;

						const float vrSq = vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2];
						if (vrSq > 1e-10f) {
							const float dAng[3]{ vr[0] * extrapInt, vr[1] * extrapInt, vr[2] * extrapInt };
							float dq[4];
							detail::ScaledAngleAxisToQuat(dAng, dq);
							float nextSrcRot[4];
							detail::QuatMul(dq, src.rot, nextSrcRot);
							src.rot[0] = nextSrcRot[0];
							src.rot[1] = nextSrcRot[1];
							src.rot[2] = nextSrcRot[2];
							src.rot[3] = nextSrcRot[3];
							vr[0] *= velDecay; vr[1] *= velDecay; vr[2] *= velDecay;
						}
					}

					// Crossfade extrapolated outgoing pose -> incoming target pose.
					out.pos[0] = src.pos[0] + (tgt.pos[0] - src.pos[0]) * alpha;
					out.pos[1] = src.pos[1] + (tgt.pos[1] - src.pos[1]) * alpha;
					out.pos[2] = src.pos[2] + (tgt.pos[2] - src.pos[2]) * alpha;

					// Fast hemisphere NLERP when angle < ~11 deg (< 0.002 deg error), exact SLERP otherwise.
					float dot = src.rot[0] * tgt.rot[0] + src.rot[1] * tgt.rot[1] +
					            src.rot[2] * tgt.rot[2] + src.rot[3] * tgt.rot[3];
					if (std::abs(dot) >= 0.995f) {
						const float sgn = (dot < 0.0f) ? -1.0f : 1.0f;
						const float oneMinus = 1.0f - alpha;
						const float bScale = alpha * sgn;
						out.rot[0] = oneMinus * src.rot[0] + bScale * tgt.rot[0];
						out.rot[1] = oneMinus * src.rot[1] + bScale * tgt.rot[1];
						out.rot[2] = oneMinus * src.rot[2] + bScale * tgt.rot[2];
						out.rot[3] = oneMinus * src.rot[3] + bScale * tgt.rot[3];
						detail::QuatNormalize(out.rot);
					} else {
						detail::QuatSlerp(src.rot, tgt.rot, alpha, out.rot);
					}
				}
			}

			if (a_recordHistory && n > 0u) {
				if (_hasPrev && dt > 1e-4f) {
					const std::uint8_t nextSlot = _curSlot ^ 1u;
					std::memcpy(_poseRing[nextSlot].data(), a_outDisplayed.data(), n * sizeof(InertialPoseJoint));
					_curSlot = nextSlot;
					_lastRecordDt = dt;
					_hasPrevPrev = true;
					_ringSynced = false;
					_lastDrivenCount = 0u;
				} else if (!_hasPrev) {
					std::memcpy(_poseRing[0].data(), a_outDisplayed.data(), n * sizeof(InertialPoseJoint));
					_curSlot = 0u;
					_lastRecordDt = 0.0f;
					_lastDrivenCount = 0u;
					_hasPrev = true;
					_hasPrevPrev = false;
					_ringSynced = false;
				} else {
					std::memcpy(_poseRing[_curSlot].data(), a_outDisplayed.data(), n * sizeof(InertialPoseJoint));
				}
			}

			if (_active && _blendElapsed >= _blendDuration) {
				_active = false;
			}
		}

		[[nodiscard]] bool IsActive() const noexcept { return _active; }
		[[nodiscard]] bool HasHistory() const noexcept { return _hasPrev; }

	private:
		void AdaptInterruptionDuration(const std::vector<InertialPoseJoint>& a_target) noexcept
		{
			// Estimate the remaining angular correction near the steepest part of the
			// quintic blend. Use the same decaying momentum as Update so a leg already
			// swinging toward its target needs less time than one moving away.
			const float rate = detail::kLn2 / _extrapHalfLife;
			const float coast = (1.0f - std::exp(-rate * (0.5f * _blendDuration))) / rate;
			float maxErrorSq = 0.0f;
			for (int joint : _interruptionJoints) {
				if (joint < 0 || static_cast<std::size_t>(joint) >= a_target.size()) continue;
				const auto& rot = _srcPose[joint].rot;
				const float inv[4]{ -rot[0], -rot[1], -rot[2], rot[3] };
				float dq[4], delta[3];
				detail::QuatMul(a_target[joint].rot, inv, dq);
				detail::QuatToScaledAngleAxis(dq, delta);
				float errorSq = 0.0f;
				for (int k = 0; k < 3; ++k) {
					const float error = delta[k] - _srcVelRot[joint].v[k] * coast;
					errorSq += error * error;
				}
				maxErrorSq = std::max(maxErrorSq, errorSq);
			}
			// Leave small (< 12 degree) corrections alone. At ~60 degrees allow
			// 115 ms, preserving longer durations requested by the feel preset.
			const float severity = Math::Smoothstep(0.21f, 1.05f, std::sqrt(maxErrorSq));
			_blendDuration = std::max(_blendDuration, 0.060f + 0.055f * severity);
		}

		std::array<int, 7> _interruptionJoints{};
		struct Vec3Arr { float v[3]{ 0.0f, 0.0f, 0.0f }; };

		std::vector<InertialPoseJoint>                _srcPose;
		std::vector<Vec3Arr>                          _srcVelPos;
		std::vector<Vec3Arr>                          _srcVelRot;
		std::array<std::vector<InertialPoseJoint>, 2> _poseRing;
		std::uint8_t                                  _curSlot = 0u;
		float                                         _blendElapsed = 0.0f;
		float                                         _blendDuration = 0.20f;
		float                                         _extrapHalfLife = 0.055f;
		float                                         _lastRecordDt = 0.0f;
		std::size_t                                   _lastDrivenCount = 0u;
		bool                                          _hasPrev = false;
		bool                                          _hasPrevPrev = false;
		bool                                          _ringSynced = false;
		bool                                          _active = false;
	};
}
