#pragma once

// Dead blending samples only the incoming clip. Extrapolate the outgoing pose
// with decaying joint velocities and blend with a quintic smoothstep.
// When interrupted, start from the current blended pose and velocity.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

namespace OSF::Locomotion::Matching
{
	using InertialPoseJoint = Math::PoseJoint;

	// Compile the rig's driven indices once. Unbound joints must retain their
	// previous values when a bank records only part of the skeleton.
	class PoseHistoryJoints
	{
	public:
		void Bind(std::span<const std::uint16_t> joints)
		{
			m_ranges.clear();
			m_count = joints.size();
			for (const auto joint : joints) {
				if (!m_ranges.empty() && m_ranges.back().end == joint) {
					++m_ranges.back().end;
				} else {
					m_ranges.push_back({ joint, joint + 1u });
				}
			}
		}

		[[nodiscard]] std::size_t Count() const noexcept { return m_count; }

		template <class Fn>
		void ForEach(std::size_t size, Fn&& fn) const
		{
			for (const auto& range : m_ranges) {
				for (std::size_t i = range.begin; i < std::min<std::size_t>(range.end, size); ++i) fn(i);
			}
		}

		void Copy(const InertialPoseJoint* src, InertialPoseJoint* dst, std::size_t size) const noexcept
		{
			for (const auto& range : m_ranges) {
				if (range.begin >= size) continue;
				const auto count = std::min<std::size_t>(range.end, size) - range.begin;
				std::memcpy(dst + range.begin, src + range.begin, count * sizeof(InertialPoseJoint));
			}
		}

	private:
		struct Range
		{
			std::uint32_t begin;
			std::uint32_t end;
		};
		std::vector<Range> m_ranges;
		std::size_t        m_count = 0;
	};

	// The last two poses on screen, so that whatever blends out of them can keep their speed.
	class PoseHistory
	{
	public:
		void Resize(std::size_t jointCount)
		{
			for (auto& pose : m_poses) pose.assign(jointCount, {});
			Reset();
		}

		void Reset() noexcept
		{
			m_slot = 0u;
			m_deltaSec = 0.0f;
			m_drivenCount = 0u;
			m_hasPose = false;
			m_hasSpeed = false;
			m_synced = false;
		}

		// Starts over from one pose without a speed.
		void Seed(const std::vector<InertialPoseJoint>& pose) noexcept
		{
			if (pose.size() != JointCount()) return;
			Reset();
			Replace(pose);
			m_hasPose = true;
		}

		// Only `joints` are kept up to date, if given.
		void Record(const std::vector<InertialPoseJoint>& pose, float deltaTime, const PoseHistoryJoints* joints = nullptr) noexcept
		{
			const std::size_t n = pose.size();
			if (n != JointCount() || n == 0u) return;
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			if (!m_hasPose || dt <= 1e-4f) {
				Seed(pose);
				return;
			}
			const auto& last = m_poses[m_slot];
			m_slot ^= 1u;
			auto* const dst = m_poses[m_slot].data();
			if (joints && joints->Count() > 0u) {
				if (!m_synced || m_drivenCount != joints->Count()) {
					std::memcpy(dst, last.data(), n * sizeof(InertialPoseJoint));
					m_synced = true;
					m_drivenCount = joints->Count();
				}
				joints->Copy(pose.data(), dst, n);
			} else {
				std::memcpy(dst, pose.data(), n * sizeof(InertialPoseJoint));
				m_synced = false;
				m_drivenCount = 0u;
			}
			m_deltaSec = dt;
			m_hasSpeed = true;
		}

		// Changes the last pose and keeps the speed that led to it.
		void Replace(const std::vector<InertialPoseJoint>& pose) noexcept
		{
			if (pose.size() != JointCount() || pose.empty()) return;
			std::memcpy(m_poses[m_slot].data(), pose.data(), pose.size() * sizeof(InertialPoseJoint));
		}

		[[nodiscard]] std::size_t JointCount() const noexcept { return m_poses[0].size(); }
		[[nodiscard]] bool HasPose() const noexcept { return m_hasPose; }
		[[nodiscard]] bool HasSpeed() const noexcept { return m_hasSpeed; }
		[[nodiscard]] const std::vector<InertialPoseJoint>& Last() const noexcept { return m_poses[m_slot]; }
		// Without a speed this and DeltaSec() mean nothing.
		[[nodiscard]] const std::vector<InertialPoseJoint>& Previous() const noexcept { return m_poses[m_slot ^ 1u]; }
		[[nodiscard]] float DeltaSec() const noexcept { return m_deltaSec; }

	private:
		std::array<std::vector<InertialPoseJoint>, 2> m_poses;
		std::size_t                                   m_drivenCount = 0u;
		float                                         m_deltaSec = 0.0f;
		std::uint8_t                                  m_slot = 0u;
		bool                                          m_hasPose = false;
		bool                                          m_hasSpeed = false;
		bool                                          m_synced = false;  // Both poses agree on the joints that are not driven.
	};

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

		void Resize(std::size_t jointCount)
		{
			m_srcPose.assign(jointCount, {});
			m_srcVelPos.assign(jointCount, {});
			m_srcVelRot.assign(jointCount, {});
			m_history.Resize(jointCount);
			m_blendDuration = 0.20f;
			Reset();
		}

		void Reset() noexcept
		{
			m_history.Reset();
			m_blendElapsed = 0.0f;
			m_active = false;
		}

		// Seed outgoing pose directly from a captured live engine pose (for smooth vanilla -> MM entry).
		void SeedDisplayed(const std::vector<InertialPoseJoint>& livePose) noexcept { m_history.Seed(livePose); }

		// Records the FINAL post-warped rendered pose (after OffsetRootBone, OrientationWarper,
		// AdditiveLeanAndLook, and FootLockIK) into a 2-frame pose ring so any future
		// TriggerTransition computes exact outgoing linear & angular velocities lazily on demand
		// (eliminating 71+ per-frame quaternion log-maps on non-transition frames).
		void RecordFinalDisplayedPose(
			const std::vector<InertialPoseJoint>& finalPose,
			float                                 deltaTime,
			const PoseHistoryJoints*              joints = nullptr) noexcept
		{
			m_history.Record(finalPose, deltaTime, joints);
		}

		// Starts a UE 5.8 Dead Blending transition from the current displayed pose & velocity
		// toward incoming clip frames over `blendDurationSec`.
		// Preserves exact outgoing pose AND momentum at dt=0 with smooth C2 quintic convergence.
		void TriggerTransition(
			const std::vector<InertialPoseJoint>& /*newTargetPose*/,
			float                                 blendDurationSec,
			const DeadBlendConfig&                cfg = {}) noexcept
		{
			StartFrom(m_history, m_history.Last(), blendDurationSec, cfg);
		}

		// Blends out of `shown` with the speed of the last two poses that `history` recorded.
		// Only `joints` blend, if given. The others show the incoming clip at once.
		void StartFrom(
			const PoseHistory&                    history,
			const std::vector<InertialPoseJoint>& shown,
			float                                 blendDurationSec,
			const DeadBlendConfig&                cfg = {},
			const PoseHistoryJoints*              joints = nullptr) noexcept
		{
			const std::size_t n = m_srcPose.size();
			if (!history.HasPose() || history.JointCount() != n || shown.size() != n || n == 0u) {
				return;
			}
			m_joints = joints;
			m_blendDuration = std::clamp(blendDurationSec, 0.05f, 0.45f);
			m_blendElapsed = 0.0f;
			m_extrapHalfLife = std::max(0.015f, cfg.extrapHalfLifeSec);
			m_interruptionJoints = cfg.interruptionJoints;

			std::memcpy(m_srcPose.data(), shown.data(), n * sizeof(InertialPoseJoint));

			if (history.HasSpeed()) {
				const InertialPoseJoint* const cur = history.Last().data();
				const InertialPoseJoint* const prev = history.Previous().data();
				const float invDt = 1.0f / history.DeltaSec();
				const float maxTransSq = cfg.maxTransVelMps * cfg.maxTransVelMps;
				const float maxRotSq = cfg.maxRotVelRadPerSec * cfg.maxRotVelRadPerSec;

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
						const float vpScale = cfg.maxTransVelMps / std::sqrt(vpSq);
						vp[0] *= vpScale; vp[1] *= vpScale; vp[2] *= vpScale;
					}
					m_srcVelPos[i].v[0] = vp[0];
					m_srcVelPos[i].v[1] = vp[1];
					m_srcVelPos[i].v[2] = vp[2];

					const float dot = c.rot[0] * p.rot[0] + c.rot[1] * p.rot[1] + c.rot[2] * p.rot[2] + c.rot[3] * p.rot[3];
					if (std::abs(dot) >= 0.9999995f) {
						m_srcVelRot[i] = {};
					} else {
						const float invPrev[4]{ -p.rot[0], -p.rot[1], -p.rot[2], p.rot[3] };
						float dq[4];
						Math::QuatMul(c.rot, invPrev, dq);
						float ang[3];
						Math::QuatToScaledAngleAxis(dq, ang);
						float vr[3]{
							std::clamp(ang[0] * invDt, -25.0f, 25.0f),
							std::clamp(ang[1] * invDt, -25.0f, 25.0f),
							std::clamp(ang[2] * invDt, -25.0f, 25.0f),
						};
						const float vrSq = vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2];
						if (vrSq > maxRotSq && vrSq > 1e-10f) {
							const float vrScale = cfg.maxRotVelRadPerSec / std::sqrt(vrSq);
							vr[0] *= vrScale; vr[1] *= vrScale; vr[2] *= vrScale;
						}
						m_srcVelRot[i].v[0] = vr[0];
						m_srcVelRot[i].v[1] = vr[1];
						m_srcVelRot[i].v[2] = vr[2];
					}
				}
			} else {
				std::memset(m_srcVelPos.data(), 0, n * sizeof(Vec3Arr));
				std::memset(m_srcVelRot.data(), 0, n * sizeof(Vec3Arr));
			}
			m_active = true;
		}

		// Advances Dead Blending extrapolation + C2 quintic crossfade by deltaTime and outputs displayed pose.
		// `outDisplayed` may be `targetPose` itself.
		// Pass recordHistory = false when the caller will invoke RecordFinalDisplayedPose() later
		// on the same frame after applying pose warping/IK.
		void Update(
			const std::vector<InertialPoseJoint>& targetPose,
			float                                 deltaTime,
			std::vector<InertialPoseJoint>&       outDisplayed,
			bool                                  recordHistory = true) noexcept
		{
			const std::size_t n = targetPose.size();
			if (n != m_srcPose.size()) {
				outDisplayed = targetPose;
				return;
			}
			outDisplayed.resize(n);
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);

			float alpha = 1.0f;
			float extrapInt = 0.0f;
			float velDecay = 1.0f;
			if (m_active) {
				// The new clip has not been sampled at TriggerTransition time. Measure
				// the first real incoming pose once, before advancing the blend clock.
				if (m_interruptionJoints[0] >= 0) {
					AdaptInterruptionDuration(targetPose);
					m_interruptionJoints[0] = -1;
				}
				m_blendElapsed += dt;
				const float u = std::clamp(m_blendElapsed / std::max(0.01f, m_blendDuration), 0.0f, 1.0f);
				// C2 quintic smoothstep: zero velocity & zero acceleration at both u=0 and u=1.
				alpha = Math::QuinticSmoothstep(u);

				// Analytical integral of v0 * exp(-k * t) over [0, dt] = v0 * (1 - exp(-k*dt)) / k.
				const float kRate = Math::kLn2 / std::max(0.015f, m_extrapHalfLife);
				velDecay = std::exp(-kRate * dt);
				extrapInt = (dt > 1e-6f) ? ((1.0f - velDecay) / kRate) : 0.0f;
			}

			const bool blending = m_active && alpha < 0.9999f;
			if ((!blending || m_joints) && n > 0u && &outDisplayed != &targetPose) {
				std::memcpy(outDisplayed.data(), targetPose.data(), n * sizeof(InertialPoseJoint));
			}
			if (blending) {
				const InertialPoseJoint* const tgtArr = targetPose.data();
				InertialPoseJoint* const outArr = outDisplayed.data();
				const auto blend = [&](std::size_t i) {
					const auto& tgt = tgtArr[i];
					auto&       out = outArr[i];
					auto&       src = m_srcPose[i];
					auto&       vp = m_srcVelPos[i].v;
					auto&       vr = m_srcVelRot[i].v;

					// Extrapolate outgoing pose smoothly along decaying momentum.
					if (extrapInt > 0.0f) {
						src.pos[0] += vp[0] * extrapInt; vp[0] *= velDecay;
						src.pos[1] += vp[1] * extrapInt; vp[1] *= velDecay;
						src.pos[2] += vp[2] * extrapInt; vp[2] *= velDecay;

						const float vrSq = vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2];
						if (vrSq > 1e-10f) {
							const float dAng[3]{ vr[0] * extrapInt, vr[1] * extrapInt, vr[2] * extrapInt };
							float dq[4];
							Math::ScaledAngleAxisToQuat(dAng, dq);
							float nextSrcRot[4];
							Math::QuatMul(dq, src.rot, nextSrcRot);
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
						Math::QuatNormalize(out.rot);
					} else {
						Math::QuatSlerp(src.rot, tgt.rot, alpha, out.rot);
					}
				};
				if (m_joints) {
					m_joints->ForEach(n, blend);
				} else {
					for (std::size_t i = 0; i < n; ++i) blend(i);
				}
			}

			if (recordHistory && n > 0u) {
				if (m_history.HasPose() && dt <= 1e-4f) m_history.Replace(outDisplayed);
				else m_history.Record(outDisplayed, dt);
			}

			if (m_active && m_blendElapsed >= m_blendDuration) {
				m_active = false;
			}
		}

		[[nodiscard]] bool IsActive() const noexcept { return m_active; }
		[[nodiscard]] float RemainingSec() const noexcept { return m_active ? m_blendDuration - m_blendElapsed : 0.0f; }
		[[nodiscard]] bool HasHistory() const noexcept { return m_history.HasPose(); }
		[[nodiscard]] const PoseHistory& History() const noexcept { return m_history; }

	private:
		void AdaptInterruptionDuration(const std::vector<InertialPoseJoint>& target) noexcept
		{
			// Estimate the remaining angular correction near the steepest part of the
			// quintic blend. Use the same decaying momentum as Update so a leg already
			// swinging toward its target needs less time than one moving away.
			const float rate = Math::kLn2 / m_extrapHalfLife;
			const float coast = (1.0f - std::exp(-rate * (0.5f * m_blendDuration))) / rate;
			float maxErrorSq = 0.0f;
			for (int joint : m_interruptionJoints) {
				if (joint < 0 || static_cast<std::size_t>(joint) >= target.size()) continue;
				const auto& rot = m_srcPose[joint].rot;
				const float inv[4]{ -rot[0], -rot[1], -rot[2], rot[3] };
				float dq[4], delta[3];
				Math::QuatMul(target[joint].rot, inv, dq);
				Math::QuatToScaledAngleAxis(dq, delta);
				float errorSq = 0.0f;
				for (int k = 0; k < 3; ++k) {
					const float error = delta[k] - m_srcVelRot[joint].v[k] * coast;
					errorSq += error * error;
				}
				maxErrorSq = std::max(maxErrorSq, errorSq);
			}
			// Leave small (< 12 degree) corrections alone. At ~60 degrees allow
			// 115 ms, preserving longer durations requested by the feel preset.
			const float severity = Math::Smoothstep(0.21f, 1.05f, std::sqrt(maxErrorSq));
			m_blendDuration = std::max(m_blendDuration, 0.060f + 0.055f * severity);
		}

		std::array<int, 7> m_interruptionJoints{};
		struct Vec3Arr { float v[3]{ 0.0f, 0.0f, 0.0f }; };

		std::vector<InertialPoseJoint> m_srcPose;
		std::vector<Vec3Arr>           m_srcVelPos;
		std::vector<Vec3Arr>           m_srcVelRot;
		PoseHistory                    m_history;
		const PoseHistoryJoints*       m_joints = nullptr;  // Of the current blend.
		float                          m_blendElapsed = 0.0f;
		float                          m_blendDuration = 0.20f;
		float                          m_extrapHalfLife = 0.055f;
		bool                           m_active = false;
	};
}
