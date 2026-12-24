#include "Animation/TwoBoneLegIK.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Pose = std::vector<Matching::InertialPoseJoint>;

		void ComputeHips(const Pose& pose, const LegChainIndices& chain, LegFkSnapshot& fk) noexcept
		{
			const auto& com = pose[chain.com];
			const auto& hips = pose[chain.hips];
			fk.hipsPos = RigMath::Vec3{ com.pos[0], com.pos[1], com.pos[2] } +
			             RigMath::QuatRotate(com.rot, { hips.pos[0], hips.pos[1], hips.pos[2] });
			Math::QuatMul(com.rot, hips.rot, fk.hipsRot);
		}

		void ComputeBelowHips(const Pose& pose, const LegChainIndices& chain, LegFkSnapshot& fk) noexcept
		{
			const auto& thigh = pose[chain.thigh];
			const auto& calf = pose[chain.calf];
			const auto& foot = pose[chain.foot];
			fk.thighPos = fk.hipsPos + RigMath::QuatRotate(fk.hipsRot, { thigh.pos[0], thigh.pos[1], thigh.pos[2] });
			Math::QuatMul(fk.hipsRot, thigh.rot, fk.thighRot);
			fk.calfPos = fk.thighPos + RigMath::QuatRotate(fk.thighRot, { calf.pos[0], calf.pos[1], calf.pos[2] });
			Math::QuatMul(fk.thighRot, calf.rot, fk.calfRot);
			fk.footPos = fk.calfPos + RigMath::QuatRotate(fk.calfRot, { foot.pos[0], foot.pos[1], foot.pos[2] });
			Math::QuatMul(fk.calfRot, foot.rot, fk.footRot);
			fk.upperLen = RigMath::Length(fk.calfPos - fk.thighPos);
			fk.lowerLen = RigMath::Length(fk.footPos - fk.calfPos);
		}
	}

	LegFkSnapshot ComputeLegFk(const Pose& pose, const LegChainIndices& chain) noexcept
	{
		LegFkSnapshot fk{};
		if (chain.Valid()) {
			ComputeHips(pose, chain, fk);
			ComputeBelowHips(pose, chain, fk);
		}
		return fk;
	}

	std::array<LegFkSnapshot, 2> ComputeLegPairFk(
		const Pose& pose, const LegChainIndices& left, const LegChainIndices& right) noexcept
	{
		if (!left.Valid() || !right.Valid() || left.com != right.com || left.hips != right.hips) {
			return { ComputeLegFk(pose, left), ComputeLegFk(pose, right) };
		}
		std::array<LegFkSnapshot, 2> pair{};
		ComputeHips(pose, left, pair[0]);
		pair[1].hipsPos = pair[0].hipsPos;
		std::copy_n(pair[0].hipsRot, 4, pair[1].hipsRot);
		ComputeBelowHips(pose, left, pair[0]);
		ComputeBelowHips(pose, right, pair[1]);
		return pair;
	}

	bool ApplyToeBendActorSpace(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const float                               footWRot[4],
		const RigMath::Vec3&                      surfaceNormalLocal,
		float                                     bendRad,
		RigMath::Vec3*                            ioCachedHingeFootLocal) noexcept
	{
		if (!chain.HasToe() ||
		    static_cast<std::size_t>(chain.toe) >= ioPose.size() ||
		    !std::isfinite(bendRad) ||
		    std::abs(bendRad) < 1e-4f) {
			return false;
		}
		auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
		const ToeOrientation frame{ footWRot, jToe.rot };
		return frame.Bend(jToe.rot, footWRot, surfaceNormalLocal, bendRad, ioCachedHingeFootLocal);
	}

	bool ToeOrientation::Bend(float toe[4], const float footWRot[4], const RigMath::Vec3& surfaceNormalLocal,
	                          float bendRad, RigMath::Vec3* ioCachedHingeFootLocal) const noexcept
	{
		if (!std::isfinite(bendRad) || std::abs(bendRad) < 1e-4f) return false;
		const RigMath::Vec3 nrm = RigMath::Normalize(surfaceNormalLocal, { 0.0f, 0.0f, 1.0f });
		const RigMath::Vec3 rawHinge = RigMath::Cross(forward, nrm);
		const float hingeLen = RigMath::Length(rawHinge);

		float invFootW[4];
		Math::QuatConj(footWRot, invFootW);

		RigMath::Vec3 hingeVec{};
		const bool hasCached = ioCachedHingeFootLocal && (RigMath::Length(*ioCachedHingeFootLocal) > 0.5f);
		if (hasCached) {
			const RigMath::Vec3 cachedW = RigMath::Normalize(
				RigMath::QuatRotate(footWRot, *ioCachedHingeFootLocal), { 1.0f, 0.0f, 0.0f });
			const float align = (hingeLen > 1e-5f) ? (RigMath::Dot(rawHinge, cachedW) / hingeLen) : -1.0f;
			if (hingeLen >= 0.22f && align > 0.25f) {
				hingeVec = { rawHinge.x / hingeLen, rawHinge.y / hingeLen, rawHinge.z / hingeLen };
				*ioCachedHingeFootLocal = RigMath::Normalize(
					RigMath::QuatRotate(invFootW, hingeVec), { 1.0f, 0.0f, 0.0f });
			} else if (hingeLen > 0.08f && align > 0.25f) {
				const RigMath::Vec3 liveW{ rawHinge.x / hingeLen, rawHinge.y / hingeLen, rawHinge.z / hingeLen };
				const float blend = Math::Smoothstep(0.08f, 0.22f, hingeLen) * Math::Smoothstep(0.25f, 0.55f, align);
				hingeVec = RigMath::Normalize({
					cachedW.x + (liveW.x - cachedW.x) * blend,
					cachedW.y + (liveW.y - cachedW.y) * blend,
					cachedW.z + (liveW.z - cachedW.z) * blend,
				}, cachedW);
			} else {
				// Past vertical push-off (toeFwd near/past -90 deg), keep the anatomical foot-local hinge
				// so the metatarsal axis never drops to zero or flips 180 deg!
				hingeVec = cachedW;
			}
		} else if (hingeLen >= 0.08f) {
			hingeVec = { rawHinge.x / hingeLen, rawHinge.y / hingeLen, rawHinge.z / hingeLen };
			if (ioCachedHingeFootLocal && hingeLen >= 0.22f) {
				*ioCachedHingeFootLocal = RigMath::Normalize(
					RigMath::QuatRotate(invFootW, hingeVec), { 1.0f, 0.0f, 0.0f });
			}
		} else {
			return false;
		}

		const float hingeAxis[3]{ hingeVec.x, hingeVec.y, hingeVec.z };
		float qBend[4];
		Math::QuatAxisAngle(hingeAxis, bendRad, qBend);

		float desiredToeW[4];
		Math::QuatMul(qBend, rotation, desiredToeW);
		Math::QuatMul(invFootW, desiredToeW, toe);
		return true;
	}

	bool SolveTwoBoneLeg(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const RigMath::Vec3&                      targetAnkleLocal,
		const float                               ankleTiltLocalQ[4],
		const LegFkSnapshot*                      preFk,
		RigMath::Vec3*                            outFootPos,
		float                                     outFootRot[4]) noexcept
	{
		if (!chain.Valid() || !targetAnkleLocal.IsFinite()) {
			return false;
		}
		LegFkSnapshot computed;
		if (!preFk) {
			computed = ComputeLegFk(ioPose, chain);
			preFk = &computed;
		}
		const auto& fk = *preFk;
		const float l1 = fk.upperLen;
		const float l2 = fk.lowerLen;
		if (l1 < 0.05f || l2 < 0.05f) {
			return false;
		}

		const RigMath::Vec3 hipToTarget = targetAnkleLocal - fk.thighPos;
		const float rawDist = RigMath::Length(hipToTarget);
		if (rawDist < 1e-4f || !std::isfinite(rawDist)) {
			return false;
		}

		const float minReach = std::abs(l1 - l2) + 0.04f;
		// UE 5.8 FootPlacement-style C1 soft knee-extension curve: exact 1:1 reach up to 96.8% of full
		// extension, then smoothly softens via SoftClampKnee toward 99.2% to eliminate hyper-extension knee pop.
		// The animated leg may already be straighter than that. Keep its own reach up to 99.4%.
		const float fullReach = l1 + l2;
		const float softKneeReach = fullReach * 0.968f;
		const float maxReach = fullReach * 0.992f;
		const float clipReach = std::min(RigMath::Length(fk.footPos - fk.thighPos), fullReach * 0.994f);
		const float d = std::max({
			minReach,
			Math::SoftClampKnee(rawDist, softKneeReach, maxReach),
			std::min(rawDist, clipReach),
		});
		const RigMath::Vec3 dir = hipToTarget * (1.0f / rawDist);
		const RigMath::Vec3 clampedTarget = fk.thighPos + dir * d;

		// Preserve the animated knee bend plane; fall back smoothly toward actor +Y (forward)
		// when the animated leg is nearly straight.
		const RigMath::Vec3 oldHipToAnkle = RigMath::Normalize(fk.footPos - fk.thighPos, { 0.0f, 0.0f, -1.0f });
		const RigMath::Vec3 kneeOff = fk.calfPos - fk.thighPos;
		RigMath::Vec3 pole = kneeOff - oldHipToAnkle * RigMath::Dot(kneeOff, oldHipToAnkle);
		if (RigMath::Dot(pole, pole) < (0.025f * 0.025f)) {
			// Blend gently toward actor-local forward (+Y) so straight legs always flex forward.
			const RigMath::Vec3 fwd{ 0.0f, 1.0f, 0.0f };
			pole = pole + (fwd - dir * RigMath::Dot(fwd, dir)) * 0.08f;
		}
		// Project pole perpendicular to the new hip->target axis.
		RigMath::Vec3 polePerp = pole - dir * RigMath::Dot(pole, dir);
		if (RigMath::Dot(polePerp, polePerp) < 1e-8f) {
			const RigMath::Vec3 fwd{ 0.0f, 1.0f, 0.0f };
			polePerp = fwd - dir * RigMath::Dot(fwd, dir);
			if (RigMath::Dot(polePerp, polePerp) < 1e-8f) {
				polePerp = { 1.0f, 0.0f, 0.0f };
			}
		}
		const RigMath::Vec3 poleDir = RigMath::Normalize(polePerp, { 0.0f, 1.0f, 0.0f });

		// Law of cosines for hip angle between dir and (hip -> newKnee).
		const float cosAlpha = std::clamp((l1 * l1 + d * d - l2 * l2) / (2.0f * l1 * d), -1.0f, 1.0f);
		const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));
		const RigMath::Vec3 newThighDir = dir * cosAlpha + poleDir * sinAlpha;
		const RigMath::Vec3 newKneePos = fk.thighPos + newThighDir * l1;

		// Compute swing rotations for thigh and calf in actor-local space.
		const RigMath::Vec3 oldThighDir = kneeOff * (1.0f / l1);
		float qThighSwing[4];
		RigMath::QuatFromVectors(oldThighDir, newThighDir, qThighSwing);

		float newThighWRot[4];
		Math::QuatMul(qThighSwing, fk.thighRot, newThighWRot);

		const RigMath::Vec3 oldCalfDirAfterThigh = RigMath::QuatRotate(
			qThighSwing, (fk.footPos - fk.calfPos) * (1.0f / l2));
		const RigMath::Vec3 newCalfDir = RigMath::Normalize(clampedTarget - newKneePos);
		float qCalfSwing[4];
		RigMath::QuatFromVectors(oldCalfDirAfterThigh, newCalfDir, qCalfSwing);

		float tmpCalfWRot[4];
		Math::QuatMul(qThighSwing, fk.calfRot, tmpCalfWRot);
		float newCalfWRot[4];
		Math::QuatMul(qCalfSwing, tmpCalfWRot, newCalfWRot);

		// Convert world rotations back into joint-local space.
		float invHips[4];
		Math::QuatConj(fk.hipsRot, invHips);
		Math::QuatMul(invHips, newThighWRot, ioPose[static_cast<std::size_t>(chain.thigh)].rot);

		float invThigh[4];
		Math::QuatConj(newThighWRot, invThigh);
		Math::QuatMul(invThigh, newCalfWRot, ioPose[static_cast<std::size_t>(chain.calf)].rot);

		// Preserve foot world orientation (plus optional terrain slope normal tilt so the sole
		// lies flush on ramps, stair treads, and uneven rocky terrain).
		float desiredFootWRot[4]{ fk.footRot[0], fk.footRot[1], fk.footRot[2], fk.footRot[3] };
		if (ankleTiltLocalQ) {
			Math::QuatMul(ankleTiltLocalQ, fk.footRot, desiredFootWRot);
		}
		float invCalf[4];
		Math::QuatConj(newCalfWRot, invCalf);
		Math::QuatMul(invCalf, desiredFootWRot, ioPose[static_cast<std::size_t>(chain.foot)].rot);

		if (outFootPos) {
			*outFootPos = clampedTarget;
		}
		if (outFootRot) {
			for (int k = 0; k < 4; ++k) {
				outFootRot[k] = desiredFootWRot[k];
			}
		}

		return true;
	}

	namespace
	{
		void ShiftHips(Pose& ioPose, const LegChainIndices& left, const LegChainIndices& right,
			float offsetZ, const std::array<LegFkSnapshot, 2>& before) noexcept
		{
			ioPose[left.com].pos[2] += offsetZ;
			const LegChainIndices* const chains[]{ &left, &right };
			for (std::size_t i = 0; i < 2; ++i) {
				auto moved = before[i];
				for (auto* joint : { &moved.hipsPos, &moved.thighPos, &moved.calfPos, &moved.footPos }) joint->z += offsetZ;
				(void)SolveTwoBoneLeg(ioPose, *chains[i], before[i].footPos, nullptr, &moved);
			}
		}
	}

	void MoveHipsOverFeet(Pose& ioPose, const LegChainIndices& left, const LegChainIndices& right, float offsetZ) noexcept
	{
		if (!left.Valid() || !right.Valid() || static_cast<std::size_t>(left.com) >= ioPose.size()) return;
		ShiftHips(ioPose, left, right, offsetZ, ComputeLegPairFk(ioPose, left, right));
	}

	float ApplyCombatCrouchComHeightLift(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		float                                     liveComZ,
		float                                     blendWeight) noexcept
	{
		const float blendW = std::clamp(blendWeight, 0.0f, 1.0f);
		if (blendW <= 1e-4f || !left.Valid() || !right.Valid() ||
		    static_cast<std::size_t>(left.com) >= ioPose.size() ||
		    !std::isfinite(liveComZ) || liveComZ < 0.45f || liveComZ > 1.30f) {
			return 0.0f;
		}
		const float curComZ = ioPose[static_cast<std::size_t>(left.com)].pos[2];
		const float targetComZ = std::clamp(liveComZ, 0.72f, 0.82f);
		float liftZ = (targetComZ - curComZ) * blendW;
		if (liftZ <= 0.002f) {
			return 0.0f;
		}

		const auto before = ComputeLegPairFk(ioPose, left, right);

		// Bound liftZ so neither planted leg exceeds 90% of anatomical full reach (keeps natural crouch bend).
		auto capLiftForLeg = [&](const LegFkSnapshot& fk) noexcept -> float {
			const float maxD = (fk.upperLen + fk.lowerLen) * 0.90f;
			const float dx = fk.footPos.x - fk.thighPos.x;
			const float dy = fk.footPos.y - fk.thighPos.y;
			const float horizSq = dx * dx + dy * dy;
			if (horizSq >= maxD * maxD) {
				return 0.0f;
			}
			const float maxDz = std::sqrt(maxD * maxD - horizSq);
			const float curDz = std::max(0.0f, fk.thighPos.z - fk.footPos.z);
			return std::max(0.0f, maxDz - curDz);
		};
		liftZ = std::min(liftZ, std::min(capLiftForLeg(before[0]), capLiftForLeg(before[1])));
		if (liftZ <= 0.002f) {
			return 0.0f;
		}

		ShiftHips(ioPose, left, right, liftZ, before);
		return liftZ;
	}
}
