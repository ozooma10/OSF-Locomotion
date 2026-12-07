#pragma once

// Engine-free analytical 2-bone leg IK, world-space Foot-Lock controller, and Stride Warping
// for OSF Locomotion Phase 2. Operates in Starfield's RH Z-up actor-local space on AoS
// InertialPoseJoint poses (pos[3], rot[4] = xyzw).

#include "Matching/Inertializer.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace ik_detail
	{
		using RigMath::Vec3;

		inline Vec3 Cross(const Vec3& a, const Vec3& b) noexcept
		{
			return {
				a.y * b.z - a.z * b.y,
				a.z * b.x - a.x * b.z,
				a.x * b.y - a.y * b.x,
			};
		}

		inline Vec3 Normalize(const Vec3& v, const Vec3& a_fallback = { 0.0f, 1.0f, 0.0f }) noexcept
		{
			const float len = RigMath::Length(v);
			if (len <= 1e-6f || !std::isfinite(len)) {
				return a_fallback;
			}
			const float inv = 1.0f / len;
			return { v.x * inv, v.y * inv, v.z * inv };
		}

		inline void QuatConj(const float q[4], float out[4]) noexcept
		{
			out[0] = -q[0];
			out[1] = -q[1];
			out[2] = -q[2];
			out[3] = q[3];
		}

		inline Vec3 QuatRotate(const float q[4], const Vec3& v) noexcept
		{
			const float tx = 2.0f * (q[1] * v.z - q[2] * v.y);
			const float ty = 2.0f * (q[2] * v.x - q[0] * v.z);
			const float tz = 2.0f * (q[0] * v.y - q[1] * v.x);
			return {
				v.x + q[3] * tx + (q[1] * tz - q[2] * ty),
				v.y + q[3] * ty + (q[2] * tx - q[0] * tz),
				v.z + q[3] * tz + (q[0] * ty - q[1] * tx),
			};
		}

		// Shortest-arc unit quaternion mapping unit vector u -> unit vector v.
		inline void QuatFromVectors(const Vec3& a_u, const Vec3& a_v, float out[4]) noexcept
		{
			const Vec3 u = Normalize(a_u);
			const Vec3 v = Normalize(a_v);
			const float d = std::clamp(RigMath::Dot(u, v), -1.0f, 1.0f);
			if (d > 0.999995f) {
				out[0] = out[1] = out[2] = 0.0f;
				out[3] = 1.0f;
				return;
			}
			if (d < -0.999995f) {
				Vec3 axis = Cross({ 1.0f, 0.0f, 0.0f }, u);
				if (RigMath::Length(axis) < 1e-3f) {
					axis = Cross({ 0.0f, 1.0f, 0.0f }, u);
				}
				axis = Normalize(axis);
				out[0] = axis.x;
				out[1] = axis.y;
				out[2] = axis.z;
				out[3] = 0.0f;
				return;
			}
			const Vec3 c = Cross(u, v);
			out[0] = c.x;
			out[1] = c.y;
			out[2] = c.z;
			out[3] = 1.0f + d;
			Matching::detail::QuatNormalize(out);
		}
	}

	struct LegChainIndices
	{
		int com = -1;
		int hips = -1;
		int thigh = -1;
		int calf = -1;
		int foot = -1;

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && thigh >= 0 && calf >= 0 && foot >= 0;
		}
	};

	struct LegFkSnapshot
	{
		RigMath::Vec3 hipsPos{};
		float         hipsRot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		RigMath::Vec3 thighPos{};
		float         thighRot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		RigMath::Vec3 calfPos{};
		float         calfRot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		RigMath::Vec3 footPos{};
		float         footRot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		float         upperLen = 0.0f;
		float         lowerLen = 0.0f;
	};

	// Computes actor-local FK for COM -> C_Hips -> Thigh -> Calf -> Foot using pose rotations
	// and COM translation + bind local translations for child joints.
	inline LegFkSnapshot ComputeLegFk(
		const std::vector<Matching::InertialPoseJoint>& a_pose,
		const LegChainIndices&                          a_chain) noexcept
	{
		LegFkSnapshot s{};
		if (!a_chain.Valid()) {
			return s;
		}

		const auto& jCom = a_pose[static_cast<std::size_t>(a_chain.com)];
		const auto& jHips = a_pose[static_cast<std::size_t>(a_chain.hips)];
		const auto& jThigh = a_pose[static_cast<std::size_t>(a_chain.thigh)];
		const auto& jCalf = a_pose[static_cast<std::size_t>(a_chain.calf)];
		const auto& jFoot = a_pose[static_cast<std::size_t>(a_chain.foot)];

		const RigMath::Vec3 comPos{ jCom.pos[0], jCom.pos[1], jCom.pos[2] };
		const float* comRot = jCom.rot;

		s.hipsPos = comPos + ik_detail::QuatRotate(comRot, { jHips.pos[0], jHips.pos[1], jHips.pos[2] });
		Matching::detail::QuatMul(comRot, jHips.rot, s.hipsRot);

		s.thighPos = s.hipsPos + ik_detail::QuatRotate(s.hipsRot, { jThigh.pos[0], jThigh.pos[1], jThigh.pos[2] });
		Matching::detail::QuatMul(s.hipsRot, jThigh.rot, s.thighRot);

		s.calfPos = s.thighPos + ik_detail::QuatRotate(s.thighRot, { jCalf.pos[0], jCalf.pos[1], jCalf.pos[2] });
		Matching::detail::QuatMul(s.thighRot, jCalf.rot, s.calfRot);

		s.footPos = s.calfPos + ik_detail::QuatRotate(s.calfRot, { jFoot.pos[0], jFoot.pos[1], jFoot.pos[2] });
		Matching::detail::QuatMul(s.calfRot, jFoot.rot, s.footRot);

		s.upperLen = RigMath::Length(s.calfPos - s.thighPos);
		s.lowerLen = RigMath::Length(s.footPos - s.calfPos);
		return s;
	}

	// Exact analytical 2-bone leg IK solver. Modifies Thigh, Calf, and Foot local rotations
	// in a_ioPose so the ankle lands on a_targetAnkleLocal (clamped to anatomical reach)
	// while preserving the animated knee bend plane and world-space foot orientation.
	inline bool SolveTwoBoneLeg(
		std::vector<Matching::InertialPoseJoint>& a_ioPose,
		const LegChainIndices&                    a_chain,
		const RigMath::Vec3&                      a_targetAnkleLocal) noexcept
	{
		if (!a_chain.Valid() || !a_targetAnkleLocal.IsFinite()) {
			return false;
		}
		const LegFkSnapshot fk = ComputeLegFk(a_ioPose, a_chain);
		const float l1 = fk.upperLen;
		const float l2 = fk.lowerLen;
		if (l1 < 0.05f || l2 < 0.05f) {
			return false;
		}

		const RigMath::Vec3 hipToTarget = a_targetAnkleLocal - fk.thighPos;
		const float rawDist = RigMath::Length(hipToTarget);
		if (rawDist < 1e-4f || !std::isfinite(rawDist)) {
			return false;
		}

		const float minReach = std::abs(l1 - l2) + 0.03f;
		const float maxReach = (l1 + l2) * 0.992f;
		const float d = std::clamp(rawDist, minReach, maxReach);
		const RigMath::Vec3 dir = hipToTarget * (1.0f / rawDist);
		const RigMath::Vec3 clampedTarget = fk.thighPos + dir * d;

		// Preserve the animated knee bend plane; fall back smoothly toward actor +Y (forward)
		// when the animated leg is nearly straight.
		const RigMath::Vec3 oldHipToAnkle = ik_detail::Normalize(fk.footPos - fk.thighPos, { 0.0f, 0.0f, -1.0f });
		const RigMath::Vec3 kneeOff = fk.calfPos - fk.thighPos;
		RigMath::Vec3 pole = kneeOff - oldHipToAnkle * RigMath::Dot(kneeOff, oldHipToAnkle);
		if (RigMath::Length(pole) < 0.025f) {
			// Blend gently toward actor-local forward (+Y) so straight legs always flex forward.
			const RigMath::Vec3 fwd{ 0.0f, 1.0f, 0.0f };
			pole = pole + (fwd - dir * RigMath::Dot(fwd, dir)) * 0.08f;
		}
		// Project pole perpendicular to the new hip->target axis.
		RigMath::Vec3 polePerp = pole - dir * RigMath::Dot(pole, dir);
		if (RigMath::Length(polePerp) < 1e-4f) {
			const RigMath::Vec3 fwd{ 0.0f, 1.0f, 0.0f };
			polePerp = fwd - dir * RigMath::Dot(fwd, dir);
			if (RigMath::Length(polePerp) < 1e-4f) {
				polePerp = { 1.0f, 0.0f, 0.0f };
			}
		}
		const RigMath::Vec3 poleDir = ik_detail::Normalize(polePerp, { 0.0f, 1.0f, 0.0f });

		// Law of cosines for hip angle between dir and (hip -> newKnee).
		const float cosAlpha = std::clamp((l1 * l1 + d * d - l2 * l2) / (2.0f * l1 * d), -1.0f, 1.0f);
		const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));
		const RigMath::Vec3 newKneePos = fk.thighPos + dir * (l1 * cosAlpha) + poleDir * (l1 * sinAlpha);

		// Compute swing rotations for thigh and calf in actor-local space.
		const RigMath::Vec3 oldThighDir = ik_detail::Normalize(fk.calfPos - fk.thighPos);
		const RigMath::Vec3 newThighDir = ik_detail::Normalize(newKneePos - fk.thighPos);
		float qThighSwing[4];
		ik_detail::QuatFromVectors(oldThighDir, newThighDir, qThighSwing);

		float newThighWRot[4];
		Matching::detail::QuatMul(qThighSwing, fk.thighRot, newThighWRot);

		const RigMath::Vec3 oldCalfDirAfterThigh = ik_detail::QuatRotate(
			qThighSwing, ik_detail::Normalize(fk.footPos - fk.calfPos));
		const RigMath::Vec3 newCalfDir = ik_detail::Normalize(clampedTarget - newKneePos);
		float qCalfSwing[4];
		ik_detail::QuatFromVectors(oldCalfDirAfterThigh, newCalfDir, qCalfSwing);

		float tmpCalfWRot[4];
		Matching::detail::QuatMul(qThighSwing, fk.calfRot, tmpCalfWRot);
		float newCalfWRot[4];
		Matching::detail::QuatMul(qCalfSwing, tmpCalfWRot, newCalfWRot);

		// Convert world rotations back into joint-local space.
		float invHips[4];
		ik_detail::QuatConj(fk.hipsRot, invHips);
		Matching::detail::QuatMul(invHips, newThighWRot, a_ioPose[static_cast<std::size_t>(a_chain.thigh)].rot);

		float invThigh[4];
		ik_detail::QuatConj(newThighWRot, invThigh);
		Matching::detail::QuatMul(invThigh, newCalfWRot, a_ioPose[static_cast<std::size_t>(a_chain.calf)].rot);

		// Preserve foot world orientation so the sole remains level on the floor.
		float invCalf[4];
		ik_detail::QuatConj(newCalfWRot, invCalf);
		Matching::detail::QuatMul(invCalf, fk.footRot, a_ioPose[static_cast<std::size_t>(a_chain.foot)].rot);

		return true;
	}

	// Stateful world-space Foot-Lock + Stride Warping controller (Phase 2).
	class FootLockController
	{
	public:
		struct Config
		{
			float acquireThreshold = 0.65f;      // mmdb contact curve threshold to pin foot
			float releaseThreshold = 0.35f;      // mmdb contact curve threshold to unpin foot
			float lockAcquireRate = 22.0f;       // fast 2-3 frame lock-in on plant
			float lockReleaseHalfLife = 0.045f;  // smooth ~90ms release into swing
			float maxHorizontalDriftM = 0.42f;   // auto-release tether if capsule/turn outruns pin
			float maxReachFraction = 1.06f;      // auto-release only when pin truly exceeds leg reach + pelvis drop
			float maxPelvisDropM = 0.045f;       // subtle pelvis dip so locked legs don't lock knees
			float minStrideScale = 0.72f;
			float maxStrideScale = 1.25f;
		};

		struct DebugState
		{
			float lockWeightL = 0.0f;
			float lockWeightR = 0.0f;
			float strideScale = 1.0f;
		};

		void Reset() noexcept
		{
			_feet = {};
			_strideScale = 1.0f;
			_pelvisDrop = 0.0f;
		}

		// Applies stride warping + world-space foot-lock IK directly onto a_ioPose.
		DebugState Apply(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const LegChainIndices&                    a_left,
			const LegChainIndices&                    a_right,
			const RigMath::Transform&                 a_actorWorld,
			float                                     a_contactL,
			float                                     a_contactR,
			float                                     a_actualSpeedMps,
			float                                     a_effectiveClipSpeedMps,
			float                                     a_dt,
			const Config&                             a_cfg = {}) noexcept
		{
			DebugState dbg{};
			if (!a_left.Valid() || !a_right.Valid() || !a_actorWorld.IsValid()) {
				return dbg;
			}
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);

			// Smooth stride warp ratio (compares actual capsule speed against clip speed * playRate).
			float targetStride = 1.0f;
			if (a_actualSpeedMps > 0.35f && a_effectiveClipSpeedMps > 0.35f) {
				targetStride = std::clamp(a_actualSpeedMps / a_effectiveClipSpeedMps,
					a_cfg.minStrideScale, a_cfg.maxStrideScale);
			}
			_strideScale += (targetStride - _strideScale) * std::min(1.0f, dt * 10.0f);

			// 1. Evaluate initial FK for both legs.
			const LegFkSnapshot fkL = ComputeLegFk(a_ioPose, a_left);
			const LegFkSnapshot fkR = ComputeLegFk(a_ioPose, a_right);

			// 2. Update each foot's world-space lock pin and compute desired local target.
			const RigMath::Vec3 targetL = UpdateFootTarget(0, fkL, a_actorWorld, a_contactL, a_actualSpeedMps, dt, a_cfg);
			const RigMath::Vec3 targetR = UpdateFootTarget(1, fkR, a_actorWorld, a_contactR, a_actualSpeedMps, dt, a_cfg);

			// 3. Subtle pelvis vertical drop if either target approaches full leg extension.
			float neededDrop = 0.0f;
			for (const auto& [fk, tgt] : { std::pair{ fkL, targetL }, std::pair{ fkR, targetR } }) {
				const float reach = fk.upperLen + fk.lowerLen;
				const float dist = RigMath::Length(tgt - fk.thighPos);
				const float softLimit = reach * 0.955f;
				if (dist > softLimit) {
					neededDrop = std::max(neededDrop, dist - softLimit);
				}
			}
			const float clampedDrop = std::min(neededDrop, a_cfg.maxPelvisDropM);
			_pelvisDrop += (clampedDrop - _pelvisDrop) * std::min(1.0f, dt * 16.0f);
			if (_pelvisDrop > 1e-4f) {
				a_ioPose[static_cast<std::size_t>(a_left.com)].pos[2] -= _pelvisDrop;
			}

			// 4. Solve analytical 2-bone leg IK whenever lock or stride warp is active.
			const bool warpActive = std::abs(_strideScale - 1.0f) > 0.015f;
			if (_feet[0].weight > 0.005f || warpActive) {
				SolveTwoBoneLeg(a_ioPose, a_left, targetL);
			}
			if (_feet[1].weight > 0.005f || warpActive) {
				SolveTwoBoneLeg(a_ioPose, a_right, targetR);
			}

			dbg.lockWeightL = _feet[0].weight;
			dbg.lockWeightR = _feet[1].weight;
			dbg.strideScale = _strideScale;
			return dbg;
		}

	private:
		struct FootState
		{
			bool          locked = false;
			bool          hasWorldPin = false;
			float         weight = 0.0f;
			RigMath::Vec3 worldPin{};
		};

		RigMath::Vec3 UpdateFootTarget(
			std::size_t               a_idx,
			const LegFkSnapshot&      a_fk,
			const RigMath::Transform& a_actorWorld,
			float                     a_contact,
			float                     a_actualSpeedMps,
			float                     a_dt,
			const Config&             a_cfg) noexcept
		{
			auto& st = _feet[a_idx];

			// Stride-warped base FK target (scales forward/backward stride around pelvis XY).
			RigMath::Vec3 warpedLocal = a_fk.footPos;
			if (std::abs(_strideScale - 1.0f) > 0.015f) {
				const float dy = a_fk.footPos.y - a_fk.hipsPos.y;
				warpedLocal.y = a_fk.hipsPos.y + dy * _strideScale;
			}

			// Boost contact when stationary/stopping with foot near ground so idle/stop feet stay rock solid.
			float effContact = a_contact;
			if (a_actualSpeedMps < 0.25f && a_fk.footPos.z <= 0.145f) {
				effContact = 1.0f;
			}

			const RigMath::Vec3 fkWorld = RigMath::TransformPoint(a_actorWorld, warpedLocal);

			// Guard against teleports (>2m jump in a single frame).
			if (st.hasWorldPin && RigMath::Length(fkWorld - st.worldPin) > 2.0f) {
				st.locked = false;
				st.hasWorldPin = false;
				st.weight = 0.0f;
			}

			if (!st.locked && effContact >= a_cfg.acquireThreshold) {
				st.locked = true;
				st.worldPin = fkWorld;
				st.hasWorldPin = true;
			} else if (st.locked && effContact < a_cfg.releaseThreshold) {
				st.locked = false;
			}

			// Check reach/tether safety while locked so fast 180-deg Stride spins never stretch the leg.
			RigMath::Vec3 pinLocal = warpedLocal;
			if (st.hasWorldPin) {
				pinLocal = RigMath::InversePoint(a_actorWorld, st.worldPin);
				// Keep vertical Z anchored to animated ground height so slopes/stairs track capsule Z.
				pinLocal.z = a_fk.footPos.z;
				const float errXY = RigMath::LengthXY(pinLocal - warpedLocal);
				const float hipDist = RigMath::Length(pinLocal - a_fk.thighPos);
				const float maxReach = (a_fk.upperLen + a_fk.lowerLen) * a_cfg.maxReachFraction;
				if (st.locked && (errXY > a_cfg.maxHorizontalDriftM || hipDist > maxReach)) {
					st.locked = false;
				}
			}

			if (st.locked) {
				st.weight = std::min(1.0f, st.weight + a_dt * a_cfg.lockAcquireRate);
			} else {
				constexpr float kLn2 = 0.69314718f;
				const float decay = std::exp(-kLn2 * a_dt / std::max(0.01f, a_cfg.lockReleaseHalfLife));
				st.weight *= decay;
				if (st.weight < 0.005f) {
					st.weight = 0.0f;
					st.hasWorldPin = false;
				}
			}

			if (st.weight <= 0.005f || !st.hasWorldPin) {
				return warpedLocal;
			}
			return warpedLocal + (pinLocal - warpedLocal) * st.weight;
		}

		std::array<FootState, 2> _feet{};
		float                    _strideScale = 1.0f;
		float                    _pelvisDrop = 0.0f;
	};
}
