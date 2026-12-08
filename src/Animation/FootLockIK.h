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

		const float minReach = std::abs(l1 - l2) + 0.04f;
		// Keep a slight anatomical knee bend (prevents hyper-extension pop while allowing upright standing).
		const float maxReach = (l1 + l2) * 0.985f;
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
			float acquireThreshold = 0.68f;      // mmdb contact curve threshold to pin foot
			float releaseThreshold = 0.42f;      // prompt unpin on push-off before swing lift
			float liftUnlockHeightZ = 0.175f;    // immediately release pin once animated ankle lifts into swing
			float lockAcquireRate = 18.0f;       // smooth ~55ms C1 lock-in on plant (no sharp knee snap)
			float lockReleaseHalfLife = 0.045f;  // smooth actor-local release decay when slow/idle
			float runReleaseHalfLife = 0.034f;   // crisp actor-local release decay during running push-off (zero swing rubber-band!)
			float maxHorizontalDriftM = 0.22f;   // tether limit before smooth release (keeps pins solid without over-stretch)
			float maxReachFraction = 1.015f;     // allow natural heel-strike/standing reach while releasing before hyper-extension
			float maxPelvisDropM = 0.035f;       // subtle pelvis dip so locked stance legs keep a soft athletic bend
			float minStrideScale = 0.78f;        // down-scale stride on slow walks/slopes (never stretches knees!)
			float maxStrideScale = 1.05f;        // SmoothMover runs at 1.03..1.13x playRate -> normal strideScale == 1.00x!
			float lockStrength = 1.0f;           // [0..1] scale attenuated during high-speed skid braking (> 2.8 m/s)
		};

		struct DebugState
		{
			float lockWeightL = 0.0f;
			float lockWeightR = 0.0f;
			float strideScale = 1.0f;
			float pelvisDrop = 0.0f;
			bool  lockedL = false;
			bool  lockedR = false;
		};

		void Reset() noexcept
		{
			_feet = {};
			_strideScale = 1.0f;
			_pelvisDrop = 0.0f;
		}

		// Releases active ground locks smoothly (e.g. on clip switch) and blocks mid-stance
		// re-pinning until either the foot lifts or the pin finishes blending back to FK.
		void SoftReleasePins() noexcept
		{
			for (auto& f : _feet) {
				if (f.locked || f.weight > 0.02f) {
					f.softReleasePending = true;
					f.awaitingLift = true;
				}
			}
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
			const Config&                             a_cfg = {},
			const RigMath::Vec3&                      a_strideDirLocal = { 0.0f, 1.0f, 0.0f }) noexcept
		{
			DebugState dbg{};
			if (!a_left.Valid() || !a_right.Valid() || !a_actorWorld.IsValid()) {
				return dbg;
			}
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);

			// Smooth stride warp ratio (compares actual capsule speed against clip speed * playRate).
			float targetStride = 1.0f;
			if (a_actualSpeedMps > 0.55f && a_effectiveClipSpeedMps > 0.55f) {
				const float speedBlend = std::clamp((a_actualSpeedMps - 0.55f) / 0.85f, 0.0f, 1.0f);
				const float rawRatio = std::clamp(a_actualSpeedMps / a_effectiveClipSpeedMps,
					a_cfg.minStrideScale, a_cfg.maxStrideScale);
				targetStride = 1.0f + (rawRatio - 1.0f) * speedBlend;
			}
			_strideScale += (targetStride - _strideScale) * std::min(1.0f, dt * 10.0f);

			// Normalize horizontal stride direction in actor-local space.
			RigMath::Vec3 strideDir = a_strideDirLocal;
			strideDir.z = 0.0f;
			const float dirLen = RigMath::LengthXY(strideDir);
			if (dirLen > 1e-4f) {
				strideDir.x /= dirLen;
				strideDir.y /= dirLen;
			} else {
				strideDir = { 0.0f, 1.0f, 0.0f };
			}
			const bool strideWarpActive = std::abs(_strideScale - 1.0f) > 0.015f;

			// 1. Evaluate initial FK for both legs.
			const LegFkSnapshot fkL = ComputeLegFk(a_ioPose, a_left);
			const LegFkSnapshot fkR = ComputeLegFk(a_ioPose, a_right);

			// 2. Update each foot's world-space lock pin and compute desired local target.
			//    Never warp or run 2-bone IK on unlocked mid-air swing legs (preserves pure UE 5.8 GASP bent-knee stride!).
			float effWeightL = 0.0f;
			float effWeightR = 0.0f;
			bool  shouldSolveL = false;
			bool  shouldSolveR = false;
			const RigMath::Vec3 targetL = UpdateFootTarget(0, fkL, a_actorWorld, a_contactL, a_actualSpeedMps, dt, a_cfg, strideDir, strideWarpActive, effWeightL, shouldSolveL);
			const RigMath::Vec3 targetR = UpdateFootTarget(1, fkR, a_actorWorld, a_contactR, a_actualSpeedMps, dt, a_cfg, strideDir, strideWarpActive, effWeightR, shouldSolveR);

			// 3. Subtle pelvis vertical drop only when an active locked stance leg approaches full extension.
			float neededDrop = 0.0f;
			const std::pair<const LegFkSnapshot*, std::pair<RigMath::Vec3, float>> pairs[2]{
				{ &fkL, { targetL, effWeightL } },
				{ &fkR, { targetR, effWeightR } },
			};
			for (const auto& [fkPtr, tgtPair] : pairs) {
				if (tgtPair.second <= 0.01f) continue;
				const float reach = fkPtr->upperLen + fkPtr->lowerLen;
				const float dist = RigMath::Length(tgtPair.first - fkPtr->thighPos);
				const float softLimit = reach * 0.940f;
				if (dist > softLimit) {
					neededDrop = std::max(neededDrop, (dist - softLimit) * tgtPair.second);
				}
			}
			const float clampedDrop = std::min(neededDrop, a_cfg.maxPelvisDropM);
			const float dropAlpha = 1.0f - std::exp(-0.69314718f * dt / 0.055f);
			_pelvisDrop += (clampedDrop - _pelvisDrop) * dropAlpha;
			if (_pelvisDrop > 1e-4f) {
				a_ioPose[static_cast<std::size_t>(a_left.com)].pos[2] -= _pelvisDrop;
			}

			// 4. Solve analytical 2-bone leg IK strictly for locked stance legs (and ground-proximal stride warps),
			//    leaving unlocked mid-air swing legs 100% pure untouched UE 5.8 GASP mocap FK!
			if (shouldSolveL) {
				SolveTwoBoneLeg(a_ioPose, a_left, targetL);
			}
			if (shouldSolveR) {
				SolveTwoBoneLeg(a_ioPose, a_right, targetR);
			}

			dbg.lockWeightL = effWeightL;
			dbg.lockWeightR = effWeightR;
			dbg.strideScale = _strideScale;
			dbg.pelvisDrop = _pelvisDrop;
			dbg.lockedL = _feet[0].locked;
			dbg.lockedR = _feet[1].locked;
			return dbg;
		}

	private:
		struct FootState
		{
			bool          locked = false;
			bool          hasWorldPin = false;
			bool          hasReleaseOffset = false;
			bool          softReleasePending = false;
			bool          awaitingLift = false;  // prevents instant re-pin teleport after tether break or clip switch
			float         weight = 0.0f;
			RigMath::Vec3 worldPin{};
			RigMath::Vec3 releaseLocalOffset{};  // actor-local offset frozen at unlock (prevents receding-worldPin rubber-band!)
		};

		RigMath::Vec3 UpdateFootTarget(
			std::size_t               a_idx,
			const LegFkSnapshot&      a_fk,
			const RigMath::Transform& a_actorWorld,
			float                     a_contact,
			float                     a_actualSpeedMps,
			float                     a_dt,
			const Config&             a_cfg,
			const RigMath::Vec3&      a_strideDirLocal,
			bool                      a_strideWarpActive,
			float&                    a_outEffWeight,
			bool&                     a_outShouldSolve) noexcept
		{
			auto& st = _feet[a_idx];
			a_outEffWeight = 0.0f;
			a_outShouldSolve = false;

			// Ground-weighted horizontal Stride Warping: only adjusts feet near the floor (footZ < 0.20 m)
			// so high mid-air heel-kick swing legs are NEVER pulled backward or straightened by 2-bone IK!
			const float groundProximity = std::clamp((0.20f - a_fk.footPos.z) / 0.10f, 0.0f, 1.0f);
			const float effStrideDelta = a_strideWarpActive ? ((_strideScale - 1.0f) * groundProximity) : 0.0f;
			RigMath::Vec3 baseLocal = a_fk.footPos;
			if (std::abs(effStrideDelta) > 0.008f) {
				const float dx = a_fk.footPos.x - a_fk.hipsPos.x;
				const float dy = a_fk.footPos.y - a_fk.hipsPos.y;
				const float proj = dx * a_strideDirLocal.x + dy * a_strideDirLocal.y;
				const float warpDelta = proj * effStrideDelta;
				baseLocal.x += a_strideDirLocal.x * warpDelta;
				baseLocal.y += a_strideDirLocal.y * warpDelta;
			}

			// Boost contact when stationary/stopping with foot near ground so idle/stop feet stay rock solid.
			float effContact = a_contact;
			if (a_actualSpeedMps < 0.25f && a_fk.footPos.z <= 0.145f) {
				effContact = 1.0f;
			}

			const RigMath::Vec3 fkWorld = RigMath::TransformPoint(a_actorWorld, baseLocal);

			// Guard against teleports (>2m jump in a single frame).
			if (st.hasWorldPin && RigMath::Length(fkWorld - st.worldPin) > 2.0f) {
				st.locked = false;
				st.hasWorldPin = false;
				st.hasReleaseOffset = false;
				st.softReleasePending = false;
				st.awaitingLift = false;
				st.weight = 0.0f;
				st.releaseLocalOffset = {};
			}

			// Clear awaitingLift once the foot actually lifts into swing, OR once stationary & fully released.
			const bool lifted = (effContact < a_cfg.releaseThreshold || a_fk.footPos.z > a_cfg.liftUnlockHeightZ);
			if (st.awaitingLift) {
				if (lifted || (a_actualSpeedMps < 0.20f && st.weight <= 0.01f && !st.hasReleaseOffset)) {
					st.awaitingLift = false;
				}
			}

			// Helper: transition from world-space pin -> strictly-shrinking actor-local release offset
			// so a lifted running foot NEVER chases a receding world pin behind the moving capsule!
			auto beginActorLocalRelease = [&](const RigMath::Vec3& a_curPinLocal, bool a_setAwaitingLift) noexcept {
				st.releaseLocalOffset = {
					(a_curPinLocal.x - baseLocal.x) * st.weight,
					(a_curPinLocal.y - baseLocal.y) * st.weight,
					0.0f,
				};
				st.hasReleaseOffset = (RigMath::LengthXY(st.releaseLocalOffset) > 0.002f);
				st.locked = false;
				st.hasWorldPin = false;
				st.softReleasePending = false;
				if (a_setAwaitingLift) {
					st.awaitingLift = true;
				}
			};

			// Acquire a fresh world pin only when unlocked, not awaitingLift, lockStrength allows pinning,
			// and previous release has settled.
			const float maxLockW = std::clamp(a_cfg.lockStrength, 0.0f, 1.0f);
			if (!st.locked && !st.awaitingLift && !st.softReleasePending && st.weight <= 0.05f &&
			    maxLockW >= 0.15f &&
			    effContact >= a_cfg.acquireThreshold && a_fk.footPos.z <= a_cfg.liftUnlockHeightZ) {
				st.locked = true;
				st.worldPin = fkWorld;
				st.hasWorldPin = true;
				st.hasReleaseOffset = false;
				st.releaseLocalOffset = {};
			}

			if (st.locked && st.hasWorldPin) {
				RigMath::Vec3 pinLocal = RigMath::InversePoint(a_actorWorld, st.worldPin);
				// Keep vertical Z anchored to animated ground height so slopes/stairs track capsule Z.
				pinLocal.z = a_fk.footPos.z;
				const float errXY = RigMath::LengthXY(pinLocal - baseLocal);
				// Account for available pelvis-drop headroom (Step 3 below) so straight-knee stance pins
				// don't break prematurely when a subtle <= 3.5 cm pelvis dip keeps the foot easily reachable.
				const RigMath::Vec3 droppedThigh{ a_fk.thighPos.x, a_fk.thighPos.y, a_fk.thighPos.z - a_cfg.maxPelvisDropM };
				const float hipDist = RigMath::Length(pinLocal - droppedThigh);
				const float legReach = a_fk.upperLen + a_fk.lowerLen;
				const float maxReach = legReach * a_cfg.maxReachFraction;

				if (st.softReleasePending || errXY > a_cfg.maxHorizontalDriftM || hipDist > maxReach) {
					beginActorLocalRelease(pinLocal, /*a_setAwaitingLift=*/true);
				} else if (lifted || maxLockW < 0.05f) {
					beginActorLocalRelease(pinLocal, /*a_setAwaitingLift=*/false);
				} else {
					if (st.weight < maxLockW) {
						st.weight = std::min(maxLockW, st.weight + a_dt * a_cfg.lockAcquireRate);
					} else {
						st.weight = std::max(maxLockW, st.weight - a_dt * 12.0f);
					}
					a_outEffWeight = st.weight;
					a_outShouldSolve = (st.weight > 0.005f) || (std::abs(effStrideDelta) > 0.008f);
					return baseLocal + (pinLocal - baseLocal) * st.weight;
				}
			}
			st.softReleasePending = false;

			// Unlocked decay: strictly shrink the actor-local release offset toward (0, 0) every frame!
			constexpr float kLn2 = 0.69314718f;
			const float halfLife = (a_actualSpeedMps > 0.80f) ? a_cfg.runReleaseHalfLife : a_cfg.lockReleaseHalfLife;
			const float decay = std::exp(-kLn2 * a_dt / std::max(0.01f, halfLife));
			st.weight *= decay;
			if (st.hasReleaseOffset) {
				st.releaseLocalOffset.x *= decay;
				st.releaseLocalOffset.y *= decay;
				st.releaseLocalOffset.z = 0.0f;
				if (RigMath::LengthXY(st.releaseLocalOffset) < 0.002f || st.weight < 0.005f) {
					st.releaseLocalOffset = {};
					st.hasReleaseOffset = false;
					st.weight = 0.0f;
				}
			} else if (st.weight < 0.005f) {
				st.weight = 0.0f;
			}

			a_outEffWeight = st.weight;
			a_outShouldSolve = st.hasReleaseOffset || (std::abs(effStrideDelta) > 0.008f);
			if (!st.hasReleaseOffset) {
				return baseLocal;
			}
			return baseLocal + st.releaseLocalOffset;
		}

		std::array<FootState, 2> _feet{};
		float                    _strideScale = 1.0f;
		float                    _pelvisDrop = 0.0f;
	};
}
