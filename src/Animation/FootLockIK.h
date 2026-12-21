#pragma once

// Two-bone leg IK, stride warping and foot planting in world space.
// Pose joints use actor-local coordinates (+Z up) and xyzw quaternions.

#include "Matching/Inertializer.h"
#include "Movement/DirectionalMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct LegChainIndices
	{
		int com = -1;
		int hips = -1;
		int thigh = -1;
		int calf = -1;
		int foot = -1;
		int toe = -1;  // optional L_Toe / R_Toe for slope & push-off toe articulation

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && thigh >= 0 && calf >= 0 && foot >= 0;
		}

		[[nodiscard]] bool HasToe() const noexcept
		{
			return Valid() && toe >= 0;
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
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          chain) noexcept
	{
		LegFkSnapshot s{};
		if (!chain.Valid()) {
			return s;
		}

		const auto& jCom = pose[static_cast<std::size_t>(chain.com)];
		const auto& jHips = pose[static_cast<std::size_t>(chain.hips)];
		const auto& jThigh = pose[static_cast<std::size_t>(chain.thigh)];
		const auto& jCalf = pose[static_cast<std::size_t>(chain.calf)];
		const auto& jFoot = pose[static_cast<std::size_t>(chain.foot)];

		const RigMath::Vec3 comPos{ jCom.pos[0], jCom.pos[1], jCom.pos[2] };
		const float* comRot = jCom.rot;

		s.hipsPos = comPos + RigMath::QuatRotate(comRot, { jHips.pos[0], jHips.pos[1], jHips.pos[2] });
		Math::QuatMul(comRot, jHips.rot, s.hipsRot);

		s.thighPos = s.hipsPos + RigMath::QuatRotate(s.hipsRot, { jThigh.pos[0], jThigh.pos[1], jThigh.pos[2] });
		Math::QuatMul(s.hipsRot, jThigh.rot, s.thighRot);

		s.calfPos = s.thighPos + RigMath::QuatRotate(s.thighRot, { jCalf.pos[0], jCalf.pos[1], jCalf.pos[2] });
		Math::QuatMul(s.thighRot, jCalf.rot, s.calfRot);

		s.footPos = s.calfPos + RigMath::QuatRotate(s.calfRot, { jFoot.pos[0], jFoot.pos[1], jFoot.pos[2] });
		Math::QuatMul(s.calfRot, jFoot.rot, s.footRot);

		s.upperLen = RigMath::Length(s.calfPos - s.thighPos);
		s.lowerLen = RigMath::Length(s.footPos - s.calfPos);
		return s;
	}

	// Per-foot terrain ground hit sample expressed in actor-local space (from Starfield CastFootIKRay).
	struct TerrainFootSample
	{
		bool          valid = false;
		float         groundLocalZ = 0.0f;               // ground height relative to actor root Z (0 = flat)
		RigMath::Vec3 normalLocal{ 0.0f, 0.0f, 1.0f };   // unit walkable surface normal in actor-local space
	};

	struct TerrainInput
	{
		TerrainFootSample left{};
		TerrainFootSample right{};
	};

	// Secondary pelvis vertical-spring dynamics inputs (landing impact absorption scaled by
	// impact speed & planetary gravity, hard-stop / 180-deg pivot braking weight drop, and
	// gravity/speed-coupled foot-strike micro-compression). Disabled by default so legacy callers
	// and flat-ground FK unit tests keep identical behavior unless explicitly supplied.
	struct PelvisDynamicsInput
	{
		bool  enabled = false;
		float gravityScaleG = 1.0f;       // Earth G's (0.16 Luna .. 1.0 Jemison .. 2.0+ High-G)
		bool  justTouchedDown = false;    // rising edge on landing impact
		bool  isLandingPose = false;      // currently in landing absorption clip
		float impactSpeedMps = 0.0f;      // positive downward impact speed (m/s)
		bool  isHeavyLanding = false;     // true when Heavy landing clip was selected
		bool  inReversalBrake = false;    // active 180-deg reversal deceleration
		bool  isStopping = false;         // active Stop clip / zero-input brake
		float forwardDecelMps2 = 0.0f;    // positive longitudinal deceleration magnitude (m/s^2)
		bool  isCrouching = false;        // attenuate dip while crouched (protect leg flexion headroom)
		bool  isCombatLowerOnly = false;  // gentler amplitude in weapon-drawn mode (keep crosshair steady)
		bool  wearingSpacesuit = false;   // subtle extra physical mass & inertia in a spacesuit
	};

	// Applies an actor-space toe pitch bend (rad, + = dorsiflex/toes up toward surface normal,
	// - = plantarflex/toes down) onto chain.toe around the exact lateral hinge axis
	// Cross(toeFwd, surfaceNormal). Works identically on Starfield's mirrored L_Toe & R_Toe frames.
	// Optional ioCachedHingeFootLocal caches the well-conditioned foot-local hinge axis so steep
	// push-off orientations (toeFwd passing through -85..-95 deg vertical) stay C1-continuous with
	// zero 1-frame 20-30 deg dropouts or 180-deg sign flips.
	inline bool ApplyToeBendActorSpace(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const float                               footWRot[4],
		const RigMath::Vec3&                      surfaceNormalLocal,
		float                                     bendRad,
		RigMath::Vec3*                            ioCachedHingeFootLocal = nullptr) noexcept
	{
		if (!chain.HasToe() ||
		    static_cast<std::size_t>(chain.toe) >= ioPose.size() ||
		    !std::isfinite(bendRad) ||
		    std::abs(bendRad) < 1e-4f) {
			return false;
		}
		auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
		float toeWRot[4];
		Math::QuatMul(footWRot, jToe.rot, toeWRot);

		const RigMath::Vec3 toeFwd = RigMath::Normalize(
			RigMath::QuatRotate(toeWRot, { 1.0f, 0.0f, 0.0f }), { 0.0f, 1.0f, 0.0f });
		const RigMath::Vec3 nrm = RigMath::Normalize(surfaceNormalLocal, { 0.0f, 0.0f, 1.0f });
		const RigMath::Vec3 rawHinge = RigMath::Cross(toeFwd, nrm);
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
		Math::QuatMul(qBend, toeWRot, desiredToeW);
		Math::QuatMul(invFootW, desiredToeW, jToe.rot);
		return true;
	}

	// Exact analytical 2-bone leg IK solver. Modifies Thigh, Calf, and Foot local rotations
	// in ioPose so the ankle lands on targetAnkleLocal (clamped to anatomical reach)
	// while preserving the animated knee bend plane and applying optional terrain slope ankle tilt.
	// Optional preFk reuses an already-evaluated LegFkSnapshot to avoid redundant FK chains;
	// optional outFootPos / outFootRot return the exact post-IK actor-local foot transform.
	inline bool SolveTwoBoneLeg(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const RigMath::Vec3&                      targetAnkleLocal,
		const float                               ankleTiltLocalQ[4] = nullptr,
		const LegFkSnapshot*                      preFk = nullptr,
		RigMath::Vec3*                            outFootPos = nullptr,
		float                                     outFootRot[4] = nullptr) noexcept
	{
		if (!chain.Valid() || !targetAnkleLocal.IsFinite()) {
			return false;
		}
		const LegFkSnapshot fk = preFk ? *preFk : ComputeLegFk(ioPose, chain);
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
		const float fullReach = l1 + l2;
		const float softKneeReach = fullReach * 0.968f;
		const float maxReach = fullReach * 0.992f;
		const float d = std::max(minReach, Math::SoftClampKnee(rawDist, softKneeReach, maxReach));
		const RigMath::Vec3 dir = hipToTarget * (1.0f / rawDist);
		const RigMath::Vec3 clampedTarget = fk.thighPos + dir * d;

		// Preserve the animated knee bend plane; fall back smoothly toward actor +Y (forward)
		// when the animated leg is nearly straight.
		const RigMath::Vec3 oldHipToAnkle = RigMath::Normalize(fk.footPos - fk.thighPos, { 0.0f, 0.0f, -1.0f });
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
		const RigMath::Vec3 poleDir = RigMath::Normalize(polePerp, { 0.0f, 1.0f, 0.0f });

		// Law of cosines for hip angle between dir and (hip -> newKnee).
		const float cosAlpha = std::clamp((l1 * l1 + d * d - l2 * l2) / (2.0f * l1 * d), -1.0f, 1.0f);
		const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));
		const RigMath::Vec3 newKneePos = fk.thighPos + dir * (l1 * cosAlpha) + poleDir * (l1 * sinAlpha);

		// Compute swing rotations for thigh and calf in actor-local space.
		const RigMath::Vec3 oldThighDir = RigMath::Normalize(fk.calfPos - fk.thighPos);
		const RigMath::Vec3 newThighDir = RigMath::Normalize(newKneePos - fk.thighPos);
		float qThighSwing[4];
		RigMath::QuatFromVectors(oldThighDir, newThighDir, qThighSwing);

		float newThighWRot[4];
		Math::QuatMul(qThighSwing, fk.thighRot, newThighWRot);

		const RigMath::Vec3 oldCalfDirAfterThigh = RigMath::QuatRotate(
			qThighSwing, RigMath::Normalize(fk.footPos - fk.calfPos));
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

	// Raises a deep kneeling crouch lower-body COM (e.g. GASP M_Neutral_Crouch_Idle_Loop at 0.55 m)
	// smoothly up to match Starfield's crouched weapon-drawn upper-body COM height (~0.72..0.82 m)
	// while re-solving both legs via 2-bone IK back to their exact original floor-planted ankle
	// positions so boots stay locked to the ground, the kneeling knee lifts off the floor into a
	// tactical combat crouch, and starting/stopping crouch-strafing has zero 23 cm vertical bob.
	// Returns the applied upward COM lift in meters (0.0 if already at/above target height).
	inline float ApplyCombatCrouchComHeightLift(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		float                                     liveComZ,
		float                                     blendWeight = 1.0f) noexcept
	{
		const float blendW = std::clamp(blendWeight, 0.0f, 1.0f);
		if (blendW <= 1e-4f || !left.Valid() || !right.Valid() ||
		    static_cast<std::size_t>(left.com) >= ioPose.size() ||
		    !std::isfinite(liveComZ) || liveComZ < 0.45f || liveComZ > 1.30f) {
			return 0.0f;
		}
		auto& comJoint = ioPose[static_cast<std::size_t>(left.com)];
		const float curComZ = comJoint.pos[2];
		const float targetComZ = std::clamp(liveComZ, 0.72f, 0.82f);
		float liftZ = (targetComZ - curComZ) * blendW;
		if (liftZ <= 0.002f) {
			return 0.0f;
		}

		const LegFkSnapshot origL = ComputeLegFk(ioPose, left);
		const LegFkSnapshot origR = ComputeLegFk(ioPose, right);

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
		liftZ = std::min(liftZ, std::min(capLiftForLeg(origL), capLiftForLeg(origR)));
		if (liftZ <= 0.002f) {
			return 0.0f;
		}

		comJoint.pos[2] += liftZ;
		LegFkSnapshot liftedL = origL;
		LegFkSnapshot liftedR = origR;
		liftedL.hipsPos.z += liftZ; liftedL.thighPos.z += liftZ; liftedL.calfPos.z += liftZ; liftedL.footPos.z += liftZ;
		liftedR.hipsPos.z += liftZ; liftedR.thighPos.z += liftZ; liftedR.calfPos.z += liftZ; liftedR.footPos.z += liftZ;
		(void)SolveTwoBoneLeg(ioPose, left, origL.footPos, nullptr, &liftedL);
		(void)SolveTwoBoneLeg(ioPose, right, origR.footPos, nullptr, &liftedR);
		return liftZ;
	}

	// Track each foot from plant through release and adjust the pelvis for terrain.
	class FootLockController
	{
	public:
		struct WalkStop
		{
			bool rollToe = false;     // carry the last low forefoot through a crisp walk stop
			bool track = false;       // sample the displayed walk, before stop debounce
			bool hold = false;        // straight release, stop clip or its standing idle
			bool directBrake = false; // the capsule can stop before the walking stride finishes
			bool longBrake = false;   // the capsule can travel past the braking heel
			bool pending = false;     // a possible restart is still inside the tap filter
			bool resume = false;      // continuing forward from a gathered stance
			int landingSide = -1;     // braking ankle still in swing on release
			bool jogRecovery = false;
			float framesLeft = -1.0f; // until the trailing foot lands, negative during debounce
			RigMath::Vec3 landing{};
			RigMath::Vec3 replant{};
			float recovery = 0.0f;    // 0 until the braking toe releases, 1 at replant
		};

		struct Config
		{
			WalkStop walkStop{};
			float acquireThreshold = 0.68f;      // mmdb contact curve threshold to pin foot
			float releaseThreshold = 0.42f;      // prompt unpin on push-off before swing lift
			float liftUnlockHeightZ = 0.175f;    // immediately release pin once animated ankle lifts into swing
			float lockAcquireRate = 18.0f;       // smooth ~55ms C1 lock-in on plant (no sharp knee snap)
			float lockReleaseHalfLife = 0.045f;      // smooth actor-local release decay when slow/idle
			float runReleaseHalfLife = 0.034f;       // faster release at running push-off
			float groundedTetherHalfLife = 0.075f;   // gentle floor ease-off when a still-planted foot breaks tether (prevents 4 m/s slingshot)
			float maxHorizontalDriftM = 0.25f;       // tether limit before smooth release (keeps pins solid without over-stretch)
			float maxReachFraction = 1.015f;     // allow natural heel-strike/standing reach while releasing before hyper-extension
			float maxPelvisDropM = 0.035f;       // subtle flat-ground pelvis dip so locked stance legs keep a soft athletic bend
			float maxTerrainPelvisDropM = 0.24f; // pelvis drop budget for stairs, curbs, and uneven terrain (anatomical flexion-guarded)
			float maxTerrainFootOffsetM = 0.42f; // clamp single-foot terrain ray offset so cliff edges never stretch legs
			float maxWalkableDropOffM = 0.28f;   // downward ray depth beyond a normal stair/curb riser begins fading as a cliff overhang
			float cliffDropOffFadeEndM = 0.44f;  // ray deeper than this beneath capsule fades smoothly to 0 (no cliff-edge squat or ray-miss snap)
			float rapidDescentBlend = 0.0f;      // [0..1] when capsule slides rapidly down a steep edge (attenuates downward terrain plunge)
			float maxAnkleTiltRad = 0.56f;       // ~32 deg max ankle pitch/roll alignment to terrain surface normal
			float minStrideScale = 0.35f;        // compress horizontal stride smoothly when actualSpeed << clipSpeed (UE5 StrideWarping)
			float maxStrideScale = 1.05f;        // Cover the remaining speed difference after cadence matching.
			float lockStrength = 1.0f;           // [0..1] scale attenuated during high-speed skid braking (> 2.8 m/s)
			RigMath::Vec3 recoveryOffset[2]{}; // guide a trailing swing directly to the final stance
			bool  pinForefoot = false;         // allow a heel rise about a world-space ball contact
			int   stopSupport = -1;             // braking foot at rest (0 left, 1 right)
			float stopSupportStrength = 0.0f;
			RigMath::Vec3 stopPlantLocal{};     // where the clip's support ankle will be when the capsule stops
			float stopReturnDistance = 0.0f;    // authored XY distance to the final plant
			bool  isSlopeClip = false;           // legacy boolean alias (sets slopeClipWeight = 1.0 when slopeClipWeight == 0)
			float slopeClipWeight = 0.0f;        // [0..1] continuous BlendStack weight of active Slope_up/down clips (prevents crossfade Z pops)
			float uphillSlopeClipWeight = 0.0f;  // [0..1] continuous BlendStack weight of active _Slope_up_ clips only
			float downhillSlopeClipWeight = 0.0f;// [0..1] continuous BlendStack weight of active _Slope_down_ clips only
			float travelSlopeRad = 0.0f;         // smoothed travel slope (+ uphill, - downhill) from SlopeEstimator
			bool  isCrouching = false;           // true while sneaking/crouching (protects kneeling knee headroom & toe idle pose)
			bool  clampAnkleFloor = false;       // true during landing blends so boots never sink below the floor plane (0.108m)
			float minAnkleFloorZ = 0.0f;         // optional general grounded floor-clearance guard (e.g. 0.095m against SLERP dip)
			float pivotClearance[2]{};           // extra swing clearance above the ankle floor, in metres
			float pivotSupport[2]{};             // outgoing stride support during a sprint-to-jog reversal
			float pivotProjection = 0.f;          // 1 - cosine of the residual sprint turn, weighted by phase
			float pivotToeClearance = 0.f;        // swing clearance for a pitched boot during a steered plant
			float crossoverContact[2]{};          // near-term primary contact through a sprint crossover
			// Secondary Pelvis Impact Spring & Toe Articulation limits:
			float pelvisDynamicsScale = 1.0f;    // [0..2] user/INI strength scale (0 disables cleanly, 1.0 = default)
			float maxDynamicPelvisDipM = 0.095f; // max secondary downward pelvis compression at 1.0x (9.5 cm ceiling)
			bool  enableToeArticulation = true;  // ground-plane heel-to-toe roll & slope toe conformance when toe chain is bound
			bool  followToeRoll = false;         // straight running loops can roll onto the forefoot
			float maxToeDorsiflexRad = 0.62f;    // ~35.5 deg realistic max upward boot-toe flex during push-off / uphill ramps
			float maxToePlantarFlexRad = 0.22f;  // ~12.6 deg max downward toe bend to conform to downhill slopes
		};

		struct DebugState
		{
			bool flatWallFloor = false;
			float lockWeightL = 0.0f;
			float lockWeightR = 0.0f;
			float strideScale = 1.0f;
			float pelvisDrop = 0.0f;
			float pelvisLift = 0.0f;             // upward uphill/high-tread pelvis restoration (m, positive = upward lift)
			float pelvisDynZ = 0.0f;             // secondary pelvis spring vertical offset (m, negative = downward dip)
			float terrainOffL = 0.0f;
			float terrainOffR = 0.0f;
			float toeBendDegL = 0.0f;            // applied actor-space toe pitch articulation (+ = dorsiflex up)
			float toeBendDegR = 0.0f;
			bool  lockedL = false;
			bool  lockedR = false;
		};

		struct ApplyParams
		{
			float                      contactL = 0.0f;
			float                      contactR = 0.0f;
			float                      actualSpeedMps = 0.0f;
			float                      effectiveClipSpeedMps = 0.0f;
			float                      deltaTime = 0.0f;
			const Config*              cfg = nullptr;
			RigMath::Vec3              strideDirLocal{ 0.0f, 1.0f, 0.0f };
			const TerrainInput*        terrain = nullptr;
			const LegFkSnapshot*       preFkL = nullptr;
			const LegFkSnapshot*       preFkR = nullptr;
			const PelvisDynamicsInput* dyn = nullptr;
		};

		void Reset() noexcept
		{
			*this = {};
		}

		[[nodiscard]] int WalkSupport() const noexcept { return m_walk.support; }

		// Releases active ground locks smoothly (e.g. on clip switch) so the old clip's world pin
		// decays cleanly to FK and the incoming clip's planted foot can acquire a fresh world pin
		// once the release settles (instead of staying locked out until the next swing lift).
		void SoftReleasePins() noexcept
		{
			for (auto& f : m_feet) {
				f.stopReturnDistance = 0.0f;
				if (f.locked || f.weight > 0.02f) {
					f.softReleasePending = true;
				}
				// A clip switch starts a fresh stance phase: never carry a stale tether-break
				// awaitingLift lockout from the previous clip into the incoming clip's planted foot.
				f.awaitingLift = false;
			}
		}

		// Clears stale tether-break awaitingLift lockouts on phase-matched continuous stride switches
		// (e.g. Start->Loop, Walk<->Run<->Sprint, Loop->ArcLoop, Land_Run->Run_Loop) WITHOUT dropping
		// an actively locked planted stance foot.
		void ClearAwaitingLift() noexcept
		{
			for (auto& f : m_feet) {
				f.awaitingLift = false;
			}
		}

		[[nodiscard]] bool IsUphillClimbing() const noexcept
		{
			return m_uphillMove > 0.15f;
		}

		// Current smoothed local terrain Z offset for foot 0 (left) or 1 (right), used to start
		// downward terrain rays above ledges the foot is already standing on (prevents hollow-mesh back-face clipping).
		[[nodiscard]] float FootTerrainZ(std::size_t idx) const noexcept
		{
			return (idx < 2u) ? m_feet[idx].terrainZ : 0.0f;
		}

		// Returns the active world-space XY pin for a locked stance foot so terrain raycasts
		// probe the exact stair tread the foot is standing on instead of drifting off step edges
		// with the unlocked FK animation bone.
		[[nodiscard]] bool TryGetLockedFootWorldXY(std::size_t idx, float& outX, float& outY) const noexcept
		{
			if (idx >= 2u || !m_feet[idx].locked || !m_feet[idx].hasWorldPin) {
				return false;
			}
			outX = m_feet[idx].worldPin.x;
			outY = m_feet[idx].worldPin.y;
			return true;
		}

		// Smoothly releases active world foot pins, pelvis drop, and terrain offsets when launching
		// airborne (prevents single-frame hip/foot teleport pops on takeoff from flat ground or stairs,
		// and leaves `hasTerrain = true` at 0.0f so touchdown never cold-snaps onto a 1-frame Havok
		// floor-penetration spike). Becomes a near-zero-cost no-op once residuals decay (< ~80 ms).
		void ApplyAirborneRelease(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    left,
			const LegChainIndices&                    right,
			const RigMath::Transform&                 actorWorld,
			float                                     deltaTime) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			m_prevCapZ = actorWorld.pos.z;
			m_hasPrevCapZ = actorWorld.IsValid();
			const float decay = Math::ExpDecay(dt, 0.028f);
			const float footRotDecay = Math::ExpDecay(dt, 0.036f);
			m_restart.ready = false;
			m_restart.Fade(dt);
			m_walk.toeSide = -1;
			const float walkWeight = m_walk.Release(dt);
			m_strideScale += (1.0f - m_strideScale) * Math::ExpAlpha(dt, 0.040f);

			const bool needAny =
				m_restart.active ||
				walkWeight > 0.0f ||
				m_pelvisDrop > 1e-4f ||
				std::abs(m_pelvisDropVel) > 1e-3f ||
				m_pelvisLift > 1e-4f ||
				std::abs(m_pelvisLiftVel) > 1e-3f ||
				std::abs(m_dynPelvisZ) > 1e-4f ||
				std::abs(m_dynPelvisVel) > 1e-3f ||
				m_feet[0].locked || m_feet[1].locked ||
				m_feet[0].hasReleaseOffset || m_feet[1].hasReleaseOffset ||
				m_feet[0].pivotOffset != 0.f || m_feet[1].pivotOffset != 0.f ||
				m_feet[0].weight > 0.005f || m_feet[1].weight > 0.005f ||
				std::abs(m_feet[0].terrainZ) > 0.0015f || std::abs(m_feet[1].terrainZ) > 0.0015f ||
				std::abs(m_feet[0].terrainZVel) > 1e-3f || std::abs(m_feet[1].terrainZVel) > 1e-3f ||
				std::abs(m_feet[0].toeBendRad) > 0.002f || std::abs(m_feet[1].toeBendRad) > 0.002f ||
				m_feet[0].terrainNormal.z < 0.9995f || m_feet[1].terrainNormal.z < 0.9995f;
			if (!needAny) {
				m_pelvisDrop = 0.0f;
				m_pelvisDropVel = 0.0f;
				m_pelvisLift = 0.0f;
				m_pelvisLiftVel = 0.0f;
				m_uphillMove = 0.0f;
				m_dynPelvisZ = 0.0f;
				m_dynPelvisVel = 0.0f;
				m_stepStrikeGraceSec = 0.0f;
				for (auto& st : m_feet) {
					st.hasTerrain = true;
					st.terrainZ = 0.0f;
					st.rawTerrainZ = 0.0f;
					st.terrainZVel = 0.0f;
					st.slopeContact = 0.0f;
					st.terrainNormal = { 0.0f, 0.0f, 1.0f };
					st.awaitingLift = false;
					st.softReleasePending = false;
					st.toeBendRad = 0.0f;
					st.strikeInit = false;
					st.strikePlanted = false;
					st.strikeCooldownSec = 0.0f;
				}
				return;
			}

			const bool chainsValid = left.Valid() && right.Valid() && actorWorld.IsValid();
			const LegFkSnapshot fkL = chainsValid ? ComputeLegFk(ioPose, left) : LegFkSnapshot{};
			const LegFkSnapshot fkR = chainsValid ? ComputeLegFk(ioPose, right) : LegFkSnapshot{};
			const LegFkSnapshot* fks[2]{ &fkL, &fkR };
			const LegChainIndices* chains[2]{ &left, &right };

			for (std::size_t i = 0; i < 2; ++i) {
				auto& st = m_feet[i];
				st.stopReturnDistance = 0.0f;
				if (st.locked && st.hasWorldPin && chainsValid) {
					auto pinLocal = RigMath::InversePoint(actorWorld, st.worldPin);
					pinLocal.y += st.rollForward;
					st.releaseLocalOffset = {
						std::clamp((pinLocal.x - fks[i]->footPos.x) * st.weight, -0.25f, 0.25f),
						std::clamp((pinLocal.y - fks[i]->footPos.y) * st.weight, -0.25f, 0.25f),
						0.0f,
					};
					st.hasReleaseOffset = (RigMath::LengthXY(st.releaseLocalOffset) > 0.002f);
				} else if (st.pivotOffset != 0.f) {
					st.releaseLocalOffset.y += st.pivotOffset;
					st.hasReleaseOffset = true;
				}
				st.pivotOffset = 0.f;
				st.locked = false;
				st.hasWorldPin = false;
				st.softReleasePending = false;
				st.awaitingLift = false;
				st.hasTerrain = true;
				st.strikeInit = false;
				st.strikePlanted = false;
				st.strikeCooldownSec = 0.0f;
				st.releaseLocalVel = {};

				st.weight *= decay;
				if (st.weight < 0.005f) st.weight = 0.0f;
				st.slopeContact *= decay;
				if (st.slopeContact < 0.005f) st.slopeContact = 0.0f;
				st.toeBendRad *= footRotDecay;
				if (std::abs(st.toeBendRad) < 0.002f) st.toeBendRad = 0.0f;
				if (st.hasReleaseOffset) {
					st.releaseLocalOffset.x *= decay;
					st.releaseLocalOffset.y *= decay;
					st.releaseLocalOffset.z = 0.0f;
					if (RigMath::LengthXY(st.releaseLocalOffset) < 0.0015f) {
						st.releaseLocalOffset = {};
						st.hasReleaseOffset = false;
					}
				}
				Math::DecayCriticallyDamped(st.terrainZ, st.terrainZVel, 0.036f, dt);
				st.rawTerrainZ = st.terrainZ;
				if (std::abs(st.terrainZ) < 0.0015f && std::abs(st.terrainZVel) < 0.01f) {
					st.terrainZ = 0.0f;
					st.rawTerrainZ = 0.0f;
					st.terrainZVel = 0.0f;
					st.slopeContact = 0.0f;
				}
				st.terrainNormal = RigMath::Normalize({
					st.terrainNormal.x * footRotDecay,
					st.terrainNormal.y * footRotDecay,
					1.0f + (st.terrainNormal.z - 1.0f) * footRotDecay,
				}, { 0.0f, 0.0f, 1.0f });
			}

			Math::DecayCriticallyDamped(m_pelvisDrop, m_pelvisDropVel, 0.036f, dt);
			if (m_pelvisDrop < 0.001f && std::abs(m_pelvisDropVel) < 0.01f) {
				m_pelvisDrop = 0.0f;
				m_pelvisDropVel = 0.0f;
			}
			m_pelvisDrop = std::max(0.0f, m_pelvisDrop);

			Math::DecayCriticallyDamped(m_pelvisLift, m_pelvisLiftVel, 0.036f, dt);
			if (m_pelvisLift < 0.001f && std::abs(m_pelvisLiftVel) < 0.01f) {
				m_pelvisLift = 0.0f;
				m_pelvisLiftVel = 0.0f;
			}
			m_pelvisLift = std::max(0.0f, m_pelvisLift);
			m_uphillMove *= Math::ExpDecay(dt, 0.045f);
			if (m_uphillMove < 1e-3f) {
				m_uphillMove = 0.0f;
			}

			Math::DecayCriticallyDamped(m_dynPelvisZ, m_dynPelvisVel, 0.036f, dt);
			if (std::abs(m_dynPelvisZ) < 0.0008f && std::abs(m_dynPelvisVel) < 0.01f) {
				m_dynPelvisZ = 0.0f;
				m_dynPelvisVel = 0.0f;
			}
			m_stepStrikeGraceSec = 0.0f;

			if (!chainsValid) {
				return;
			}
			const float totalComShiftZ = (m_pelvisLift - m_pelvisDrop) + m_dynPelvisZ;
			const float forwardShift = m_walk.shift * walkWeight + m_restart.shift;
			ioPose[static_cast<std::size_t>(left.com)].pos[1] += forwardShift;
			if (std::abs(totalComShiftZ) > 1e-4f) {
				ioPose[static_cast<std::size_t>(left.com)].pos[2] += totalComShiftZ;
			}
			for (std::size_t i = 0; i < 2; ++i) {
				const auto& st = m_feet[i];
				const bool hasTilt = (st.terrainNormal.z < 0.9995f);
				const bool solveFoot = m_restart.active || walkWeight > 0.0f || st.hasReleaseOffset || std::abs(st.terrainZ) > 0.0015f ||
				                       hasTilt || (std::abs(totalComShiftZ) > 0.002f && st.weight > 0.05f);
				float finalFootRot[4]{ fks[i]->footRot[0], fks[i]->footRot[1], fks[i]->footRot[2], fks[i]->footRot[3] };
				if (solveFoot) {
					LegFkSnapshot fkPost = *fks[i];
					ShiftForward(fkPost, forwardShift);
					if (walkWeight > 0.0f && m_walk.releaseSide == static_cast<int>(i))
						m_walk.BlendSole(fkPost.footRot, walkWeight);
					if (std::abs(totalComShiftZ) > 1e-4f) {
						fkPost.hipsPos.z += totalComShiftZ;
						fkPost.thighPos.z += totalComShiftZ;
						fkPost.calfPos.z += totalComShiftZ;
						fkPost.footPos.z += totalComShiftZ;
					}
					const RigMath::Vec3 tgt{
						fks[i]->footPos.x + st.releaseLocalOffset.x,
						fks[i]->footPos.y + st.releaseLocalOffset.y,
						fks[i]->footPos.z + st.terrainZ,
					};
					float ankleTiltQ[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
					if (hasTilt) {
						RigMath::QuatFromVectors({ 0.0f, 0.0f, 1.0f }, st.terrainNormal, ankleTiltQ);
					}
					SolveTwoBoneLeg(
						ioPose, *chains[i], tgt + m_walk.offset[i] * walkWeight + m_restart.offset[i], hasTilt ? ankleTiltQ : nullptr, &fkPost,
						nullptr, finalFootRot);
				}
				if (std::abs(st.toeBendRad) > 0.002f && chains[i]->HasToe()) {
					ApplyToeBendActorSpace(ioPose, *chains[i], finalFootRot, st.terrainNormal, st.toeBendRad, &m_feet[i].lastToeHingeFootLocal);
				}
			}
		}

		// Applies stride warping + world-space foot-lock IK + native Starfield terrain foot placement
		// + ankle slope-normal alignment + secondary pelvis impact dynamics + slope/push-off toe
		// articulation in a single unified 2-bone IK pass onto ioPose.
		// Optional preFkL / preFkR reuse caller-computed leg FK (e.g. from TerrainProbe).
		DebugState Apply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    left,
			const LegChainIndices&                    right,
			const RigMath::Transform&                 actorWorld,
			const ApplyParams&                        params) noexcept
		{
			static constexpr Config kDefaultCfg{};
			static constexpr TerrainInput kDefaultTerrain{};
			static constexpr PelvisDynamicsInput kDefaultDyn{};
			const Config& cfg = params.cfg ? *params.cfg : kDefaultCfg;
			const TerrainInput& terrain = params.terrain ? *params.terrain : kDefaultTerrain;
			const PelvisDynamicsInput& dyn = params.dyn ? *params.dyn : kDefaultDyn;
			const float contactL = params.contactL;
			const float contactR = params.contactR;
			const float actualSpeedMps = params.actualSpeedMps;
			const float effectiveClipSpeedMps = params.effectiveClipSpeedMps;

			DebugState dbg{};
			if (!left.Valid() || !right.Valid() || !actorWorld.IsValid()) {
				m_walk = {};
				m_restart = {};
				return dbg;
			}
			const float dt = std::clamp(params.deltaTime, 0.0f, 0.1f);

			// Smooth stride warp ratio (compares actual capsule speed against clip speed * playRate).
			// Gated by effectiveClipSpeedMps (NOT actualSpeedMps) so low-speed A/D oscillation or
			// wall-blocked movement compresses stride cleanly instead of reverting to 1.00x full stride.
			float targetStride = 1.0f;
			if (effectiveClipSpeedMps > 0.55f) {
				const float clipBlend = std::clamp((effectiveClipSpeedMps - 0.55f) / 0.85f, 0.0f, 1.0f);
				const float rawRatio = std::clamp(actualSpeedMps / effectiveClipSpeedMps,
					cfg.minStrideScale, cfg.maxStrideScale);
				targetStride = 1.0f + (rawRatio - 1.0f) * clipBlend;
			}
			m_strideScale += (targetStride - m_strideScale) * std::min(1.0f, dt * 10.0f);

			// Normalize & smoothly track horizontal stride direction in actor-local space.
			// Because horizontal stride scaling along d is axis-symmetric (+d and -d define the exact same
			// compression line: proj(foot, -d)*(-d) == proj(foot, +d)*(+d)), hemisphere-aligning incoming d
			// to m_strideDirLocal guarantees shortest-arc rotation <= 90 deg and zero 1-frame foot snaps.
			RigMath::Vec3 targetDir = params.strideDirLocal;
			targetDir.z = 0.0f;
			const float dirLen = RigMath::LengthXY(targetDir);
			if (dirLen > 1e-4f) {
				targetDir.x /= dirLen;
				targetDir.y /= dirLen;
			} else {
				targetDir = { 0.0f, 1.0f, 0.0f };
			}
			const RigMath::Vec3 signedMoveDir = targetDir;
			if (!m_hasStrideDir) {
				m_strideDirLocal = targetDir;
				m_hasStrideDir = true;
			} else {
				if ((targetDir.x * m_strideDirLocal.x + targetDir.y * m_strideDirLocal.y) < 0.0f) {
					targetDir.x = -targetDir.x;
					targetDir.y = -targetDir.y;
				}
				const float dirAlpha = Math::ExpAlpha(dt, 0.065f);
				m_strideDirLocal.x += (targetDir.x - m_strideDirLocal.x) * dirAlpha;
				m_strideDirLocal.y += (targetDir.y - m_strideDirLocal.y) * dirAlpha;
				const float smLen = RigMath::LengthXY(m_strideDirLocal);
				if (smLen > 1e-4f) {
					m_strideDirLocal.x /= smLen;
					m_strideDirLocal.y /= smLen;
				} else {
					m_strideDirLocal = targetDir;
				}
			}
			const RigMath::Vec3 strideDir = m_strideDirLocal;
			const bool strideWarpActive = std::abs(m_strideScale - 1.0f) > 0.015f;

			// 1. Evaluate initial FK for both legs (reuse caller snapshots when provided).
			LegFkSnapshot fkL = params.preFkL ? *params.preFkL : ComputeLegFk(ioPose, left);
			LegFkSnapshot fkR = params.preFkR ? *params.preFkR : ComputeLegFk(ioPose, right);

			// 2. Smooth native Starfield terrain ground height & surface normal per foot.
			//    Compensate st.terrainZ by -deltaCapZ before smoothing so a stationary world floor/tread
			//    stays at zero velocity in the filter frame (eliminates systematic 3-11 cm ramp-lag
			//    sinking downhill and floating uphill, while keeping smooth 30-44 ms riser/curb filtering).
			const float deltaCapZ = m_hasPrevCapZ ? (actorWorld.pos.z - m_prevCapZ) : 0.0f;
			const bool validCapZStep = m_hasPrevCapZ && (std::abs(deltaCapZ) < 0.50f);
			m_prevCapZ = actorWorld.pos.z;
			m_hasPrevCapZ = true;

			const float rapidDesc = std::clamp(cfg.rapidDescentBlend, 0.0f, 1.0f);
			auto updateTerrain = [&](
				std::size_t idx, const TerrainFootSample& sample, float contact) noexcept
			{
				auto& st = m_feet[idx];
				const float nAlpha = Math::ExpAlpha(dt, 0.045f);
				float targetZ = 0.0f;
				float cliffSupport = 1.0f;
				if (sample.valid) {
					const float rawZ = sample.groundLocalZ;
					if (rawZ < -cfg.maxWalkableDropOffM) {
						// Foot overhanging a cliff/dropoff deeper than a walkable stair/curb (> 28 cm):
						// smoothly fade downward pull & normal tilt toward neutral before the ray misses at -0.65 m
						// so edges never crush the pelvis to 0.60 m, drag feet below the capsule, or snap on ray miss.
						cliffSupport = 1.0f - Math::Smoothstep(cfg.maxWalkableDropOffM, cfg.cliffDropOffFadeEndM, -rawZ);
						targetZ = std::max(rawZ, -cfg.maxWalkableDropOffM) * cliffSupport;
					} else {
						targetZ = std::clamp(rawZ, -cfg.maxTerrainFootOffsetM, cfg.maxTerrainFootOffsetM);
					}
					// While the capsule itself is actively sliding/dropping down a steep edge (vz < -1.6 m/s),
					// attenuate negative (downward) terrain pull so the leading foot never dives beneath the
					// descending capsule, while keeping positive (uphill ledge-clearance) hits fully active.
					if (targetZ < 0.0f && rapidDesc > 1e-3f) {
						targetZ *= (1.0f - 0.85f * rapidDesc);
					}
				}
				if (st.hasTerrain && validCapZStep) {
					// Only a planted/locked foot stands on a fixed world tread (where actor-local Z
					// drifts by -deltaCapZ each frame). Shift only toward targetZ without overshooting
					// so clamped open-riser troughs (-0.22 m) or rising steps never get dragged away!
					const float worldPinW = std::clamp(std::max(contact, st.weight), 0.0f, 1.0f);
					const float feed = -deltaCapZ * worldPinW;
					if ((targetZ - st.terrainZ) * feed > 0.0f) {
						const float shiftedZ = st.terrainZ + feed;
						st.terrainZ = (feed > 0.0f) ? std::min(targetZ, shiftedZ) : std::max(targetZ, shiftedZ);
					}
				}
				st.rawTerrainZ = targetZ;
				RigMath::Vec3 targetN{ 0.0f, 0.0f, 1.0f };
				if (sample.valid && sample.normalLocal.IsFinite() && sample.normalLocal.z > 0.45f) {
					targetN = RigMath::Normalize(sample.normalLocal, { 0.0f, 0.0f, 1.0f });
					if (cliffSupport < 0.999f) {
						targetN = RigMath::Normalize({
							targetN.x * cliffSupport,
							targetN.y * cliffSupport,
							1.0f + (targetN.z - 1.0f) * cliffSupport,
						}, { 0.0f, 0.0f, 1.0f });
					}
					// Clamp surface normal tilt to maxAnkleTiltRad (~32 deg) so ankles stay anatomical.
					const float cosMax = std::cos(cfg.maxAnkleTiltRad);
					if (targetN.z < cosMax) {
						const float xyLen = std::sqrt(targetN.x * targetN.x + targetN.y * targetN.y);
						if (xyLen > 1e-5f) {
							const float sinMax = std::sin(cfg.maxAnkleTiltRad);
							targetN.x = (targetN.x / xyLen) * sinMax;
							targetN.y = (targetN.y / xyLen) * sinMax;
							targetN.z = cosMax;
						}
					}
				}
				if (!st.hasTerrain && sample.valid) {
					st.terrainZ = targetZ;
					st.terrainZVel = 0.0f;
					st.slopeContact = std::clamp(contact, 0.0f, 1.0f);
					st.terrainNormal = targetN;
					st.hasTerrain = true;
				} else {
					const float cClamp = std::clamp(contact, 0.0f, 1.0f);
					st.slopeContact += (cClamp - st.slopeContact) * Math::ExpAlpha(dt, 0.016f);
					const float prevTerrZ = st.terrainZ;
					// Rising onto a walkable stair riser while moving needs responsive yet smooth upward
					// tracking (30 ms / 3.2 m/s clears 19 cm risers cleanly with zero single-frame
					// 15-25 cm teleports). Allow planted feet up to 34 cm (steep downhill rear treads)
					// while keeping mid-air swing curb hits (> 24 cm) on the gentle 44 ms / 2.8 m/s glide.
					const bool movingNotLanding = (actualSpeedMps > 0.35f) && !cfg.clampAnkleFloor;
					const bool risingOntoStep = movingNotLanding && (targetZ > prevTerrZ) &&
						((targetZ <= 0.24f) ||
						 (targetZ <= 0.28f && (m_uphillMove > 0.15f || contact > 0.25f)) ||
						 (targetZ <= 0.34f && contact > 0.45f));
					const float terrHl = risingOntoStep ? 0.030f : 0.044f;
					Math::ApproachCriticallyDamped(st.terrainZ, st.terrainZVel, targetZ, terrHl, dt);
					if (dt > 1e-5f) {
						const float maxRate = risingOntoStep ? 3.2f : 2.8f;
						const float maxStep = maxRate * dt;
						const float dz = st.terrainZ - prevTerrZ;
						if (std::abs(dz) > maxStep) {
							const float clampedDz = std::copysign(maxStep, dz);
							st.terrainZ = prevTerrZ + clampedDz;
							st.terrainZVel = clampedDz / dt;
						}
					}
					st.terrainNormal = RigMath::Normalize({
						st.terrainNormal.x + (targetN.x - st.terrainNormal.x) * nAlpha,
						st.terrainNormal.y + (targetN.y - st.terrainNormal.y) * nAlpha,
						st.terrainNormal.z + (targetN.z - st.terrainNormal.z) * nAlpha,
					}, { 0.0f, 0.0f, 1.0f });
				}
			};
			updateTerrain(0, terrain.left, contactL);
			updateTerrain(1, terrain.right, contactR);

			const float effSlopeW = (cfg.slopeClipWeight > 1e-4f)
				? std::clamp(cfg.slopeClipWeight, 0.0f, 1.0f)
				: (cfg.isSlopeClip ? 1.0f : 0.0f);
			const bool hasTerrainZ =
				std::abs(m_feet[0].terrainZ) > 0.004f || std::abs(m_feet[1].terrainZ) > 0.004f ||
				(effSlopeW > 1e-3f);
			const bool hasTerrainTilt =
				m_feet[0].terrainNormal.z < 0.9995f || m_feet[1].terrainNormal.z < 0.9995f;
			const bool terrainActive = hasTerrainZ || hasTerrainTilt;

			// 3. Update each foot's world-space lock pin + terrain Z placement and compute desired local target.
			//    Never warp or run 2-bone IK on unlocked mid-air swing legs on flat ground (preserves pure
			//    UE 5.8 GASP bent-knee stride), while adapting both stance & step-up clearance on stairs/slopes.
			const auto toeOffset = [&](int foot, const LegChainIndices& leg, const LegFkSnapshot& fk) -> RigMath::Vec3 {
				if ((!cfg.walkStop.rollToe && !cfg.followToeRoll && !cfg.pinForefoot &&
				     cfg.pivotSupport[foot] == 0.f && cfg.pivotToeClearance == 0.f) ||
				    terrainActive || !leg.HasToe() ||
				    static_cast<std::size_t>(leg.toe) >= ioPose.size()) return {};
				const auto& toe = ioPose[leg.toe];
				return RigMath::QuatRotate(fk.footRot, { toe.pos[0], toe.pos[1], toe.pos[2] });
			};
			const auto toeL = toeOffset(0, left, fkL);
			const auto toeR = toeOffset(1, right, fkR);
			const FootTargetFrame targetFrame{
				.actorWorld = actorWorld,
				.cfg = cfg,
				.actualSpeedMps = actualSpeedMps,
				.deltaTime = dt,
				.effSlopeW = effSlopeW,
				.strideDirLocal = strideDir,
				.signedMoveDirLocal = signedMoveDir,
				.strideWarpActive = strideWarpActive,
			};
			auto [targetL, effWeightL, shouldSolveL] = UpdateFootTarget(0, fkL, contactL, toeL, targetFrame);
			auto [targetR, effWeightR, shouldSolveR] = UpdateFootTarget(1, fkR, contactR, toeR, targetFrame);

			if (!terrainActive) {
				auto adjustRecovery = [&](int i, RigMath::Vec3& target, bool& solve) {
					if (m_feet[i].locked || RigMath::LengthXY(cfg.recoveryOffset[i]) < 0.0001f) return;
					target = target + cfg.recoveryOffset[i];
					solve = true;
				};
				adjustRecovery(0, targetL, shouldSolveL);
				adjustRecovery(1, targetR, shouldSolveR);
			}

			// The walk pin spans three clips. Apply it after ordinary clip locks
			// and before the common reach, pelvis and knee constraints.
			const bool flat = effSlopeW < 0.01f && !hasTerrainTilt &&
				std::abs(m_feet[0].terrainZ) < 0.015f && std::abs(m_feet[1].terrainZ) < 0.015f;
			dbg.flatWallFloor = flat;
			const bool resume = flat && cfg.walkStop.resume;
			if (resume && m_restart.ready && RigMath::Dot(m_restart.forward, actorWorld.row1) >= 0.98f &&
			    RigMath::LengthXY(RigMath::InversePoint(actorWorld, m_restart.hipsStart)) < 0.55f) {
				m_restart.Begin(actorWorld, targetL, targetR, m_walk.shift);
				// Keep the existing heel rotation and vertical release. Horizontal
				// offsets now belong to the two independent first steps.
				m_walk.shift = 0.0f;
				for (auto& v : m_walk.offset) v.x = v.y = 0.0f;
			}
			float forwardShift = 0.0f;
			if (m_restart.active) {
				m_restart.Update(resume, actorWorld, dt, targetL, targetR, fkL.hipsPos,
					contactL, contactR, cfg);
				targetL = targetL + m_restart.offset[0];
				targetR = targetR + m_restart.offset[1];
				forwardShift = m_restart.shift;
				shouldSolveL = shouldSolveR = true;
			}
			if (m_walk.support >= 0 || m_walk.elapsed > 0.0f) {
				if (cfg.walkStop.hold && m_walk.support >= 0 && m_walk.elapsed == 0.0f) {
					const auto& leg = m_walk.support == 0 ? left : right;
					if (leg.HasToe() && static_cast<std::size_t>(leg.toe) < ioPose.size()) {
						const auto& toe = ioPose[leg.toe];
						m_walk.LevelSole({ toe.pos[0], toe.pos[1], toe.pos[2] });
					}
				}
				const float weight = m_walk.Update(cfg.walkStop, flat, actorWorld, dt,
					fkL, fkR, targetL, targetR, effWeightL, effWeightR);
				if (weight > 0.0f) {
					forwardShift += m_walk.shift * weight;
					shouldSolveL = shouldSolveR = true;
				}
			}
			if (!cfg.walkStop.rollToe || !flat || m_restart.active || cfg.walkStop.resume) {
				m_walk.toeSide = -1;
			} else if (m_walk.toeSide >= 0) {
				const bool isLeft = m_walk.toeSide == 0;
				m_walk.RollToe(cfg.walkStop, actorWorld, isLeft ? toeL : toeR,
					isLeft ? targetL : targetR, isLeft ? targetR : targetL,
					isLeft ? shouldSolveL : shouldSolveR, isLeft ? shouldSolveR : shouldSolveL);
			}
			if (forwardShift != 0.0f) {
				ioPose[static_cast<std::size_t>(left.com)].pos[1] += forwardShift;
				ShiftForward(fkL, forwardShift);
				ShiftForward(fkR, forwardShift);
			}

			float effTerrainDeltaL = 0.0f;
			float effTerrainDeltaR = 0.0f;
			float proxL = 0.0f;
			float proxR = 0.0f;
			float ankleTiltQL[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			float ankleTiltQR[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			bool  hasTiltL = false;
			bool  hasTiltR = false;

			auto computeFootProx = [&](const LegFkSnapshot& fk, float contact) noexcept -> float {
				const float c = std::clamp(contact, 0.0f, 1.0f);
				const float flatProx = std::max(c, std::clamp((0.26f - fk.footPos.z) / 0.14f, 0.0f, 1.0f));
				// On authored Slope_up/down loops, planted front feet reach +0.33..+0.49m while trailing
				// toe-off starts at -0.01m with contact=0; trust contact cleanly as effSlopeW -> 1 so
				// flat-ground height heuristics never fight slope swing arcs.
				return flatProx + (c - flatProx) * effSlopeW;
			};

			// Project each foot along actor-local horizontal travel direction and resolve separate
			// uphill vs downhill Slope clip weights before terrain ankle alignment and pelvis height.
			const float fwdL = (fkL.footPos.x - fkL.hipsPos.x) * strideDir.x +
			                   (fkL.footPos.y - fkL.hipsPos.y) * strideDir.y;
			const float fwdR = (fkR.footPos.x - fkR.hipsPos.x) * strideDir.x +
			                   (fkR.footPos.y - fkR.hipsPos.y) * strideDir.y;
			const float sepXY = std::abs(fwdL - fwdR);
			const float frontTerrZ = (fwdL >= fwdR) ? m_feet[0].terrainZ : m_feet[1].terrainZ;
			const float rearTerrZ  = (fwdL >= fwdR) ? m_feet[1].terrainZ : m_feet[0].terrainZ;
			const float frontMinusRearTerrZ = frontTerrZ - rearTerrZ;

			const float inferredUphillSlope = effSlopeW * std::max(
				Math::Smoothstep(0.06f, 0.16f, cfg.travelSlopeRad),
				Math::Smoothstep(0.04f, 0.14f, frontMinusRearTerrZ) * Math::Smoothstep(0.06f, 0.18f, sepXY));
			const float effUphillSlopeW = std::max(
				std::clamp(cfg.uphillSlopeClipWeight, 0.0f, 1.0f),
				inferredUphillSlope);
			const float remSlopeW = std::max(0.0f, effSlopeW - effUphillSlopeW);
			const float inferredDownhillSlope = remSlopeW * std::max(
				Math::Smoothstep(0.06f, 0.16f, -cfg.travelSlopeRad),
				Math::Smoothstep(0.04f, 0.14f, -frontMinusRearTerrZ) * Math::Smoothstep(0.06f, 0.18f, sepXY));
			const float effDownhillSlopeW = std::max(
				std::clamp(cfg.downhillSlopeClipWeight, 0.0f, 1.0f),
				inferredDownhillSlope);

			auto applyTerrainToTarget = [&](
				std::size_t idx, const LegChainIndices& chain, const LegFkSnapshot& fk, float contact, float fwd,
				RigMath::Vec3& ioTarget, bool& ioShouldSolve,
				float& outDeltaZ, float& outProx, float outTiltQ[4], bool& outHasTilt) noexcept
			{
				outDeltaZ = 0.0f;
				outProx = computeFootProx(fk, contact);
				outHasTilt = false;
				if (!terrainActive) return;

				constexpr float kSfAnkleZ = 0.1154f;
				const auto& st = m_feet[idx];
				const float c = std::clamp(contact, 0.0f, 1.0f);
				const float flatProx = std::max(c, std::clamp((0.26f - fk.footPos.z) / 0.14f, 0.0f, 1.0f));
				const float prox = outProx;

				// Compute ankle pitch/roll alignment relative to the clip's measured baked slope plane first
				// so livePlantZ knows the exact tilted ankle->ball drop (prevents downhill rear heel-off
				// and uphill trailing toe-off from slamming the ball of the foot underground!).
				// - Flat clips: baked 0 deg -> aligns directly to live surface normal.
				// - Slope_down (-28 deg baked): levels +28 deg to horizontal on flat-tread stairs
				//   (eliminates 5-9 cm forefoot/toe burial & pegged +35.5 deg toe bend!) and ~0 deg
				//   on a real -28 deg sloped ramp.
				// - Slope_up (+15 deg baked): levels -15 deg to horizontal on flat-tread stairs
				//   (eliminates heel-walking) AND prevents +26 deg double-tilting toes skyward on
				//   sloped stair collision, fading out cleanly into trailing push-off.
				const float uphillTrailFade = 1.0f - Math::Smoothstep(0.06f, 0.24f, -fwd);
				const float bakedSlopeRad = 0.26f * (effUphillSlopeW * uphillTrailFade) -
				                            0.49f * effDownhillSlopeW;
				const float touchdownProx = (effSlopeW > 1e-3f)
					? (1.0f - Math::Smoothstep(0.13f, 0.24f, fk.footPos.z - st.terrainZ))
					: 0.0f;
				const float alignW = std::max(prox, touchdownProx * effSlopeW);
				if (alignW > 0.05f && (st.terrainNormal.z < 0.9995f || std::abs(bakedSlopeRad) > 0.01f)) {
					const RigMath::Vec3 blendedLiveN = RigMath::Normalize({
						st.terrainNormal.x * alignW,
						st.terrainNormal.y * alignW,
						1.0f + (st.terrainNormal.z - 1.0f) * alignW,
					}, { 0.0f, 0.0f, 1.0f });
					RigMath::Vec3 blendedBakedN{ 0.0f, 0.0f, 1.0f };
					if (std::abs(bakedSlopeRad) > 0.01f) {
						const float effBakedRad = bakedSlopeRad * alignW;
						const float sB = std::sin(effBakedRad);
						const float cB = std::cos(effBakedRad);
						blendedBakedN = RigMath::Normalize({
							-strideDir.x * sB,
							-strideDir.y * sB,
							cB,
						}, { 0.0f, 0.0f, 1.0f });
					}
					RigMath::QuatFromVectors(blendedBakedN, blendedLiveN, outTiltQ);
					if (std::abs(outTiltQ[3]) < 0.99995f) {
						outHasTilt = true;
						ioShouldSolve = true;
					}
				}

				// Always use smoothly filtered st.terrainZ (never raw raycast spikes) so discrete
				// stair risers glide smoothly instead of teleporting feet 15-25 cm in a single frame.
				const float stepZ = st.terrainZ;
				const float swingClearPad = (1.0f - c) *
					Math::Smoothstep(0.01f, 0.16f, stepZ) *
					(1.0f - Math::Smoothstep(0.28f, 0.36f, stepZ)) * 0.035f;

				// Compute flat-clip additive terrain height and slope-clip replacement height, then
				// blend continuously by effSlopeW (BlendStack weight of slope clips) so crossfading
				// Slope_up <-> Walk_Loop never double-adds +30 cm into a foot-into-chest pop.
				float flatDesiredZ = ioTarget.z;
				if (hasTerrainZ) {
					if (stepZ > 0.0f) {
						// Add full terrain height when planted/near-ground; for mid-air swing feet, enforce
						// stair-nose clearance (`min(footZ, ankleZ) + stepZ + swingClearPad`) so boots clear
						// discrete risers cleanly without stacking 80% of a +38 cm curb onto a high swing arc.
						const float additiveZ = ioTarget.z + stepZ * flatProx;
						const float clearZ = std::min(ioTarget.z, kSfAnkleZ) + stepZ + swingClearPad;
						flatDesiredZ = std::max(additiveZ, clearZ);
					} else {
						const float zBlend = std::max(flatProx, 0.35f);
						flatDesiredZ = ioTarget.z + stepZ * zBlend;
					}
				}
				float slopeDesiredZ = ioTarget.z;
				if (effSlopeW > 1e-3f) {
					// Keep the ball of the boot above the stair tread during heel-off push-off
					// (when pitched -50..-80 deg onto the forefoot, the ankle sits ~16-19 cm above
					// the tread rather than flat-sole 11.5 cm; clamping to 11.5 cm buries the ball!).
					float soleAnkleZ = kSfAnkleZ;
					if (chain.HasToe() && static_cast<std::size_t>(chain.toe) < ioPose.size()) {
						float tiltedFootRot[4]{ fk.footRot[0], fk.footRot[1], fk.footRot[2], fk.footRot[3] };
						if (outHasTilt) {
							Math::QuatMul(outTiltQ, fk.footRot, tiltedFootRot);
						}
						const auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
						const RigMath::Vec3 ballRel = RigMath::QuatRotate(
							tiltedFootRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
						const RigMath::Vec3 surfN = RigMath::Normalize(st.terrainNormal, { 0.0f, 0.0f, 1.0f });
						const float ballPlaneDropZ = -RigMath::Dot(ballRel, surfN) / std::max(surfN.z, 0.55f);
						soleAnkleZ = std::max(kSfAnkleZ, std::clamp(ballPlaneDropZ + 0.018f, kSfAnkleZ, 0.215f));
					}
					const float livePlantZ = soleAnkleZ + stepZ;
					// Bound swing arc between physical step-nose clearance and +22 cm mild-ramp ceiling
					// so discrete stairs never clip while milder ramps don't high-knee march at +0.50 m.
					// Use 16 ms smoothed slopeContact so 30 fps running contact steps (0 -> 0.45 -> 0.85)
					// never slam the foot downward by 9.5 cm in a single frame.
					const float slopeSwingZ = std::clamp(ioTarget.z, livePlantZ + swingClearPad, livePlantZ + 0.22f);
					slopeDesiredZ = slopeSwingZ + (livePlantZ - slopeSwingZ) * st.slopeContact;
					if (stepZ > 0.02f) {
						slopeDesiredZ = std::max(slopeDesiredZ, livePlantZ);
					}
				}
				const float desiredZ = flatDesiredZ + (slopeDesiredZ - flatDesiredZ) * effSlopeW;

				outDeltaZ = desiredZ - ioTarget.z;
				if (std::abs(outDeltaZ) > 0.002f) {
					ioTarget.z = desiredZ;
					ioShouldSolve = true;
				}
			};

			applyTerrainToTarget(0, left, fkL, contactL, fwdL, targetL, shouldSolveL, effTerrainDeltaL, proxL, ankleTiltQL, hasTiltL);
			applyTerrainToTarget(1, right, fkR, contactR, fwdR, targetR, shouldSolveR, effTerrainDeltaR, proxR, ankleTiltQR, hasTiltR);

			// 3b. Grounded ankle floor-clearance guard: prevents Jump -> Land and rapid multi-clip
			//     SLERP crossfades from dragging a low ankle below the smoothed ground plane.
			const float minFloorZ = cfg.clampAnkleFloor ? 0.108f : cfg.minAnkleFloorZ;
			const float solidFloorL = m_feet[0].terrainZ;
			const float solidFloorR = m_feet[1].terrainZ;
			if (minFloorZ > 0.0f) {
				const auto pivotLift = [&](int foot, float weight, float toeZ, float ankleZ) {
					if (!flat) return 0.f;
					// Roll the departing ankle up just enough for the pitched
					// forefoot to meet the floor, even when the ankle is pinned.
					const float support = cfg.pivotSupport[foot] * std::max(0.f, .012f - toeZ - minFloorZ);
					// A pitched boot can brush the floor with its heel already
					// well above the ankle limit. Roll off as the pin unloads.
					const float swing = cfg.pivotClearance[foot] * (1.f - weight);
					if (cfg.pivotToeClearance <= 0.f) return std::max(support, swing);
					const float free = 1.f - Math::Smoothstep(.35f, 1.f, weight);
					const float roll = std::lerp(ankleZ, cfg.pivotToeClearance - toeZ, free);
					return std::max({ support, swing, roll - minFloorZ });
				};
				const float minZL = minFloorZ + solidFloorL + pivotLift(0, effWeightL, toeL.z, targetL.z - solidFloorL);
				const float minZR = minFloorZ + solidFloorR + pivotLift(1, effWeightR, toeR.z, targetR.z - solidFloorR);
				if (targetL.z < minZL) {
					targetL.z = minZL;
					shouldSolveL = true;
				}
				if (targetR.z < minZR) {
					targetR.z = minZR;
					shouldSolveR = true;
				}
			}

			// 4. Unified pelvis vertical height (drop + uphill lift):
			//    - Stationary standing splits on stairs drop COM so both boots rest flat on uneven treads.
			//    - Downhill descents drop COM smoothly so the leading foot reaches lower steps.
			//    - Active uphill climbing (stairs/ramps) stays upright and steady: suppresses blind
			//      trailing-foot crouch-drop, uses natural trailing heel lift, and applies a steady,
			//      bounded COM restoration without mid-stance pogo-sticking or stiff straight-leg locking.
			const float footProxL = proxL;
			const float footProxR = proxR;

			const float moveW = Math::Smoothstep(0.35f, 1.05f, actualSpeedMps);
			const float slopeEstUphillW = Math::Smoothstep(0.10f, 0.22f, cfg.travelSlopeRad);
			const float geomUphillW = Math::Smoothstep(0.05f, 0.16f, frontMinusRearTerrZ) *
			                          Math::Smoothstep(0.06f, 0.22f, sepXY);
			const float maxFootTerrZ = std::max(m_feet[0].terrainZ, m_feet[1].terrainZ);
			const float minFootTerrZ = std::min(m_feet[0].terrainZ, m_feet[1].terrainZ);
			const float highTreadUphillW = (cfg.travelSlopeRad >= -0.06f && frontMinusRearTerrZ >= -0.04f)
				? (Math::Smoothstep(0.04f, 0.14f, maxFootTerrZ) *
				   Math::Smoothstep(-0.02f, 0.06f, maxFootTerrZ + minFootTerrZ))
				: 0.0f;
			const float rawUphillMove = cfg.isCrouching
				? 0.0f
				: (moveW * std::max({ effUphillSlopeW, slopeEstUphillW, geomUphillW, highTreadUphillW }));
			const float uphillHl = (rawUphillMove >= m_uphillMove) ? 0.035f : 0.160f;
			m_uphillMove += (rawUphillMove - m_uphillMove) * Math::ExpAlpha(dt, uphillHl);
			if (m_uphillMove < 1e-3f && rawUphillMove < 1e-3f) {
				m_uphillMove = 0.0f;
			}

			// Compute desired upright uphill COM lift before trailing-foot heel lift so push-off roll
			// anticipates the upright pelvis height. Modulate slope restoration against an upright
			// hip height reference (~1.015 m * rigScale) so we lift ~11.5 cm out of Slope_up's 0.82 m
			// crouch trough while tapering to ~4.5 cm at its already-tall 0.96 m peak — eliminating
			// BOTH the crouched stair look AND the 18-24.5 cm pogo-stick bounce!
			const float avgLegReach = 0.5f * ((fkL.upperLen + fkL.lowerLen) + (fkR.upperLen + fkR.lowerLen));
			const float rigScale = (avgLegReach > 0.20f) ? std::clamp(avgLegReach / 0.835f, 0.70f, 1.35f) : 1.0f;
			const float maxUphillLiftM = 0.135f * rigScale;
			float desiredPelvisLift = 0.0f;
			if (!cfg.isCrouching && (m_uphillMove > 1e-3f || effUphillSlopeW > 1e-3f)) {
				const float uprightRefZ = 1.032f * rigScale;
				const float crouchDeficit = std::clamp(uprightRefZ - fkL.hipsPos.z, 0.0f, 0.24f * rigScale);
				const float slopeRestoreLift = std::clamp(
					crouchDeficit * 0.65f, 0.042f * rigScale, 0.125f * rigScale) * effUphillSlopeW;
				const float tanUp = std::tan(std::clamp(cfg.travelSlopeRad, 0.0f, 0.65f));
				const float lagL = m_feet[0].terrainZ - std::max(0.0f, fwdL) * tanUp;
				const float lagR = m_feet[1].terrainZ - std::max(0.0f, fwdR) * tanUp;
				const float wL = Math::Smoothstep(0.10f, 0.70f, footProxL);
				const float wR = Math::Smoothstep(0.10f, 0.70f, footProxR);
				const float wSum = wL + wR;
				float supportLagZ = 0.0f;
				if (wSum > 1e-3f) {
					const float wBoth = wL * wR;
					const float avgLag = (lagL * wL + lagR * wR) / wSum;
					const float minLag = std::min(lagL, lagR);
					supportLagZ = avgLag + (minLag - avgLag) * wBoth;
				}
				const float highTreadLift = (supportLagZ > 0.025f)
					? std::min((supportLagZ - 0.025f) * 0.55f, 0.045f * rigScale) * m_uphillMove
					: 0.0f;
				desiredPelvisLift = std::min(slopeRestoreLift + highTreadLift, maxUphillLiftM);
			}

			// Uphill trailing-foot push-off heel lift (UE5 AnimNode_FootPlacement HeelLiftRatio):
			// when climbing stairs, allow the trailing ankle on a lower tread to rise gently instead
			// of locking straight or dragging the pelvis -20 cm into a crouch. Preserve natural mocap
			// foot pitch (trailing GASP clips already bake -55..-87 deg push-off plantarflexion).
			auto applyUphillHeelLift = [&](
				std::size_t idx, const LegFkSnapshot& fk, float fwd, float prox,
				RigMath::Vec3& ioTarget, bool& ioShouldSolve) noexcept
			{
				if (m_uphillMove <= 1e-3f) return;
				const auto& st = m_feet[idx];
				// Begin natural uphill trailing heel rise as the foot passes under/behind the hips
				// on a lower stair tread (-st.terrainZ > 1.5 cm), allowing up to 14.5 cm ankle rise
				// onto the ball of the boot so 19-22 cm stair risers never force the pelvis into a
				// 0.78 m crouch or lock the trailing knee straight.
				const float trailW = m_uphillMove *
					Math::Smoothstep(-0.08f, 0.12f, -fwd) *
					Math::Smoothstep(0.015f, 0.08f, -st.terrainZ) *
					Math::Smoothstep(0.05f, 0.35f, prox);
				if (trailW <= 1e-3f) return;

				const float legReach = fk.upperLen + fk.lowerLen;
				if (legReach <= 0.20f) return;
				const RigMath::Vec3 uprightThigh{
					fk.thighPos.x,
					fk.thighPos.y,
					fk.thighPos.z + desiredPelvisLift,
				};
				const float dist = RigMath::Length(ioTarget - uprightThigh);
				const float softReach = legReach * 0.940f;
				if (dist <= softReach) return;

				const float dx = ioTarget.x - uprightThigh.x;
				const float dy = ioTarget.y - uprightThigh.y;
				const float dz = uprightThigh.z - ioTarget.z;
				const float targetDz = std::sqrt(std::max(0.0f, softReach * softReach - (dx * dx + dy * dy)));
				const float neededLift = std::max(0.0f, dz - targetDz);
				const float heelLift = std::min(neededLift * 0.95f, 0.145f * rigScale) * trailW;
				if (heelLift <= 0.002f) return;

				ioTarget.z += heelLift;
				ioShouldSolve = true;
			};
			applyUphillHeelLift(0, fkL, fwdL, footProxL, targetL, shouldSolveL);
			applyUphillHeelLift(1, fkR, fwdR, footProxR, targetR, shouldSolveR);

			// Cap uphill pelvis lift by comfortable grounded-leg reach (<= 94.5% reach) so lifting
			// hips upright never pulls boots off stair treads or locks trailing knees into a stiff stilt.
			float targetPelvisLift = desiredPelvisLift;
			if (targetPelvisLift > 1e-4f) {
				auto boundLiftByLeg = [&](const LegFkSnapshot& fk, const RigMath::Vec3& tgt, float prox) noexcept {
					const float legReach = fk.upperLen + fk.lowerLen;
					if (prox <= 0.05f || legReach <= 0.20f) return;
					const float maxR = legReach * 0.945f;
					const float dx = tgt.x - fk.thighPos.x;
					const float dy = tgt.y - fk.thighPos.y;
					const float maxDz = std::sqrt(std::max(0.0f, maxR * maxR - (dx * dx + dy * dy)));
					const float curDz = fk.thighPos.z - tgt.z;
					const float availLift = std::max(0.0f, maxDz - curDz);
					const float legCap = maxUphillLiftM + (availLift - maxUphillLiftM) * prox;
					targetPelvisLift = std::min(targetPelvisLift, std::max(0.0f, legCap));
				};
				boundLiftByLeg(fkL, targetL, footProxL);
				boundLiftByLeg(fkR, targetR, footProxR);
			}
			Math::ApproachCriticallyDamped(m_pelvisLift, m_pelvisLiftVel, targetPelvisLift, 0.070f, dt);
			m_pelvisLift = std::clamp(m_pelvisLift, 0.0f, maxUphillLiftM);

			float terrainNeededDrop = 0.0f;
			if (hasTerrainZ) {
				// Only grounded / ground-approaching feet should pull the pelvis down over dips/stairs:
				// weight by footProx so a mid-air swinging foot passing over a crevice never pumps COM.
				// While actively climbing uphill (m_uphillMove -> 1), suppress blind trailing-foot
				// crouch-drop so genuine leg reach (post heel-lift) drives only minimal dip.
				const float effDownL = (effTerrainDeltaL * footProxL) * (1.0f - effSlopeW) +
				                       (m_feet[0].terrainZ * proxL) * effSlopeW;
				const float effDownR = (effTerrainDeltaR * footProxR) * (1.0f - effSlopeW) +
				                       (m_feet[1].terrainZ * proxR) * effSlopeW;
				const float minFootDelta = std::min(effDownL, effDownR);
				if (minFootDelta < -0.004f) {
					const float slopeDropScale = (1.0f - 0.65f * effSlopeW) * (1.0f - m_uphillMove);
					terrainNeededDrop = std::min(-minFootDelta * slopeDropScale, cfg.maxTerrainPelvisDropM);
				}
			}
			float reachDrop = 0.0f;
			const float longStep = Math::Smoothstep(1.05f, 1.10f, m_strideScale);
			const std::pair<const LegFkSnapshot*, std::pair<RigMath::Vec3, float>> pairs[2]{
				{ &fkL, { targetL, std::max({ effWeightL, (std::abs(effTerrainDeltaL) > 0.002f) ? 1.0f : 0.0f, shouldSolveL ? longStep : 0.0f }) } },
				{ &fkR, { targetR, std::max({ effWeightR, (std::abs(effTerrainDeltaR) > 0.002f) ? 1.0f : 0.0f, shouldSolveR ? longStep : 0.0f }) } },
			};
			for (const auto& [fkPtr, tgtPair] : pairs) {
				if (tgtPair.second <= 0.01f) continue;
				const float reach = fkPtr->upperLen + fkPtr->lowerLen;
				const float dist = RigMath::Length(tgtPair.first - fkPtr->thighPos);
				// Give the pelvis time to follow an extended trailing leg before
				// the soft knee limit would pull the ankle off its world pin.
				const float trailing = Math::Smoothstep(0.10f, 0.30f, fkPtr->thighPos.y - tgtPair.first.y);
				const float softLimit = reach * (0.940f - 0.025f * trailing * longStep);
				if (dist > softLimit) {
					reachDrop = std::max(reachDrop, (dist - softLimit) * tgtPair.second);
				}
			}
			// Continuous pelvis-drop ceiling: flat-ground reach budget (3.5 cm) + live downward terrainNeededDrop
			// (with bounded 7.5 cm reach budget on active uphill climbs so stairs never collapse into crouch),
			// capped by upper-leg anatomical knee-flexion headroom (~60% full leg length).
			const float absMaxPelvisDrop = std::max(cfg.maxPelvisDropM, cfg.maxTerrainPelvisDropM);
			const float baseReachCap = std::lerp(cfg.maxPelvisDropM, 0.075f, m_uphillMove);
			const float maxReachDrop = std::min(
				absMaxPelvisDrop,
				baseReachCap + terrainNeededDrop);
			float maxAnatomicalDrop = absMaxPelvisDrop;
			{
				const float minAnatFloor = cfg.isCrouching ? 0.0f : cfg.maxPelvisDropM;
				const float crouchFrac = cfg.isCrouching ? 0.34f : 0.60f;
				const float crouchPad = cfg.isCrouching ? 0.14f : 0.26f;
				const float legReachL = fkL.upperLen + fkL.lowerLen;
				const float legReachR = fkR.upperLen + fkR.lowerLen;
				if (footProxL > 0.05f && legReachL > 0.20f) {
					const float minLenL = std::max(std::abs(fkL.upperLen - fkL.lowerLen) + crouchPad, legReachL * crouchFrac);
					const float availL = std::max(0.0f, (fkL.thighPos.z - targetL.z) - minLenL);
					const float limL = absMaxPelvisDrop + (availL - absMaxPelvisDrop) * footProxL;
					maxAnatomicalDrop = std::min(maxAnatomicalDrop, std::max(minAnatFloor, limL));
				}
				if (footProxR > 0.05f && legReachR > 0.20f) {
					const float minLenR = std::max(std::abs(fkR.upperLen - fkR.lowerLen) + crouchPad, legReachR * crouchFrac);
					const float availR = std::max(0.0f, (fkR.thighPos.z - targetR.z) - minLenR);
					const float limR = absMaxPelvisDrop + (availR - absMaxPelvisDrop) * footProxR;
					maxAnatomicalDrop = std::min(maxAnatomicalDrop, std::max(minAnatFloor, limR));
				}
			}
			const float clampedDrop = std::min(
				maxAnatomicalDrop,
				std::max(terrainNeededDrop, std::min(reachDrop, maxReachDrop)));
			// Asymmetric stair/uneven-terrain shock smoothing: crisp 48ms downward catch-up so legs
			// never stretch on step-downs, with speed-scaled 48..76ms upward rebound filtering while
			// jogging/sprinting up stairs so the pelvis glides smoothly instead of bobbing per riser.
			float dropHalfLife = 0.060f;
			if (terrainNeededDrop > 0.004f || m_pelvisDrop > 0.004f) {
				if (clampedDrop >= m_pelvisDrop) {
					dropHalfLife = (terrainNeededDrop > 0.004f) ? 0.048f : 0.060f;
				} else {
					const float moveSmooth = Math::Smoothstep(1.2f, 3.2f, actualSpeedMps);
					dropHalfLife = 0.048f + 0.028f * moveSmooth;
				}
			}
			if (clampedDrop > m_pelvisDrop && terrainNeededDrop <= 0.004f) {
				dropHalfLife = std::lerp(dropHalfLife, 0.038f, longStep);
			}
			Math::ApproachCriticallyDamped(m_pelvisDrop, m_pelvisDropVel, clampedDrop, dropHalfLife, dt);
			// Clamp only to the constant anatomical ceiling (NEVER the instantaneous unsmoothed maxReachDrop)
			// so stepping off a stair, curb, or rocky bump glides smoothly back up instead of snapping +10..24 cm
			// upward in a single frame.
			m_pelvisDrop = std::clamp(m_pelvisDrop, 0.0f, absMaxPelvisDrop);

			// 4b. Secondary Pelvis Impact Dynamics Spring (continuous impact-speed & gravity-scaled
			//     landing absorption, hard-stop / 180-deg pivot braking weight drop, and gravity-scaled
			//     foot-strike micro-compression). Fed into the exact same COM Z shift + leg IK pass so
			//     planted feet stay planted to the floor while the knees flex naturally to absorb load.
			const float appliedDynZ = UpdatePelvisDynamics(
				dyn, contactL, contactR, actualSpeedMps, dt, cfg, fkL, fkR, targetL, targetR,
				footProxL, footProxR);

			const float totalComShiftZ = (m_pelvisLift - m_pelvisDrop) + appliedDynZ;
			const float absComShiftZ = std::abs(totalComShiftZ);
			if (absComShiftZ > 1e-4f) {
				ioPose[static_cast<std::size_t>(left.com)].pos[2] += totalComShiftZ;
				// Continuous C0/C1 foot-to-COM bridge across BOTH already-solved and unsolved legs:
				// - anchor == 1 (planted / FootLocked / clearing an uphill stair riser / Slope_up root-space swing):
				//   foot stays 100% anchored at its world-relative target Z (zero sinking or high-knee lift).
				// - anchor == 0 (high mid-air swing leg): foot moves rigidly with COM (`fk.z + totalComShiftZ`),
				//   matching unsolved FK identically so toggling `shouldSolve` across toe-off NEVER causes
				//   a single-frame 15-20 cm vertical foot teleport.
				auto bridgeFootForComShift = [&](
					std::size_t idx, float prox, float lockW, float solidFloorZ,
					RigMath::Vec3& ioTarget, bool& ioShouldSolve) noexcept
				{
					const float stTerrZ = std::max(m_feet[idx].terrainZ, solidFloorZ);
					const float riserAnchor = (stTerrZ > 0.01f)
						? Math::Smoothstep(0.01f, 0.06f, stTerrZ)
						: 0.0f;
					const float slopeLiftAnchor = (totalComShiftZ > 0.0f) ? effSlopeW : 0.0f;
					const float anchor = std::clamp(std::max({ prox, lockW, riserAnchor, slopeLiftAnchor }), 0.0f, 1.0f);
					if (ioShouldSolve) {
						ioTarget.z += totalComShiftZ * (1.0f - anchor);
					} else if (absComShiftZ > 0.0015f && anchor > 0.01f) {
						ioTarget.z += totalComShiftZ * (1.0f - anchor);
						ioShouldSolve = true;
					}
					if (minFloorZ > 0.0f && ioShouldSolve && anchor > 0.05f) {
						const float minZ = minFloorZ + solidFloorZ;
						if (ioTarget.z < minZ) {
							ioTarget.z = minZ;
						}
					}
				};
				bridgeFootForComShift(0, footProxL, effWeightL, solidFloorL, targetL, shouldSolveL);
				bridgeFootForComShift(1, footProxR, effWeightR, solidFloorR, targetR, shouldSolveR);
			}

			// 5. Solve analytical 2-bone leg IK in one unified pass for Foot-Lock + Stride + Terrain + Pelvis Dynamics.
			//    Reuse fkL / fkR shifted by totalComShiftZ (COM translation only shifts descendant Z).
			RigMath::Vec3 finalFootPosL = fkL.footPos;
			RigMath::Vec3 finalFootPosR = fkR.footPos;
			if (absComShiftZ > 1e-4f) {
				finalFootPosL.z += totalComShiftZ;
				finalFootPosR.z += totalComShiftZ;
			}
			float finalFootRotL[4]{ fkL.footRot[0], fkL.footRot[1], fkL.footRot[2], fkL.footRot[3] };
			float finalFootRotR[4]{ fkR.footRot[0], fkR.footRot[1], fkR.footRot[2], fkR.footRot[3] };

			if (shouldSolveL) {
				LegFkSnapshot fkLPost = fkL;
				if (absComShiftZ > 1e-4f) {
					fkLPost.hipsPos.z += totalComShiftZ;
					fkLPost.thighPos.z += totalComShiftZ;
					fkLPost.calfPos.z += totalComShiftZ;
					fkLPost.footPos.z += totalComShiftZ;
				}
				SolveTwoBoneLeg(
					ioPose, left, targetL, hasTiltL ? ankleTiltQL : nullptr, &fkLPost,
					&finalFootPosL, finalFootRotL);
			}
			if (shouldSolveR) {
				LegFkSnapshot fkRPost = fkR;
				if (absComShiftZ > 1e-4f) {
					fkRPost.hipsPos.z += totalComShiftZ;
					fkRPost.thighPos.z += totalComShiftZ;
					fkRPost.calfPos.z += totalComShiftZ;
					fkRPost.footPos.z += totalComShiftZ;
				}
				SolveTwoBoneLeg(
					ioPose, right, targetR, hasTiltR ? ankleTiltQR : nullptr, &fkRPost,
					&finalFootPosR, finalFootRotR);
			}

			// 6. Slope & Push-Off Toe Articulation (ball-of-foot ground-plane roll + ramp conformance).
			//    Prevents toe tips from stabbing through floors/ramps during Walk/Run heel-off push-off
			//    and keeps forefeet flush on slopes/stairs while leaving flat Idle, heel-strike, and
			//    high mid-air swing legs 100% pure untouched FK.
			const float toeDegL = UpdateAndApplyToeArticulation(
				0, ioPose, left, finalFootPosL, finalFootRotL, contactL, actualSpeedMps, dt, cfg);
			const float toeDegR = UpdateAndApplyToeArticulation(
				1, ioPose, right, finalFootPosR, finalFootRotR, contactR, actualSpeedMps, dt, cfg);

			dbg.lockWeightL = effWeightL;
			dbg.lockWeightR = effWeightR;
			dbg.strideScale = m_strideScale;
			dbg.pelvisDrop = m_pelvisDrop;
			dbg.pelvisLift = m_pelvisLift;
			dbg.pelvisDynZ = appliedDynZ;
			dbg.terrainOffL = effTerrainDeltaL;
			dbg.terrainOffR = effTerrainDeltaR;
			dbg.toeBendDegL = toeDegL;
			dbg.toeBendDegR = toeDegR;
			dbg.lockedL = m_feet[0].locked || (m_walk.support == 0 && m_walk.elapsed > 0.0f && m_walk.pinWeight == 1.0f);
			dbg.lockedR = m_feet[1].locked || (m_walk.support == 1 && m_walk.elapsed > 0.0f && m_walk.pinWeight == 1.0f);
			// A player can resume just before the clip's double-contact flag.
			// Use the solved stance, including an early landing during the blend.
			const bool low = std::min(finalFootPosL.z, finalFootPosR.z) <= 0.145f;
			const bool gathered = cfg.walkStop.framesLeft >= 0.0f &&
				((cfg.walkStop.framesLeft <= 6.0f && low) ||
				 (std::max(finalFootPosL.z, finalFootPosR.z) <= 0.145f && std::abs(finalFootPosL.y - finalFootPosR.y) <= 0.075f));
			m_restart.ready = flat && !m_restart.active && (gathered || (cfg.walkStop.jogRecovery && low));
			if (m_restart.ready) {
				m_restart.forward = actorWorld.row1;
				m_restart.anchor[0] = RigMath::TransformPoint(actorWorld, finalFootPosL);
				m_restart.anchor[1] = RigMath::TransformPoint(actorWorld, finalFootPosR);
				auto hips = fkL.hipsPos;
				hips.y -= forwardShift;
				m_restart.hipsStart = RigMath::TransformPoint(actorWorld, hips);
			}
			if (flat && (cfg.walkStop.track || cfg.walkStop.landingSide >= 0) && m_walk.elapsed == 0.0f) {
				if (cfg.walkStop.rollToe && cfg.walkStop.resume && !m_restart.active)
					m_walk.TrackToe(actorWorld, finalFootPosL, finalFootPosR, toeL, toeR);
				m_walk.Track(actorWorld, finalFootPosL, finalFootPosR, dt, cfg.walkStop.landingSide, actualSpeedMps);
				if (m_walk.support >= 0) {
					std::copy_n(m_walk.support == 0 ? finalFootRotL : finalFootRotR, 4, m_walk.heel);
					std::copy_n(m_walk.heel, 4, m_walk.sole);
				}
			} else {
				m_walk.previousSide = -1;
			}
			return dbg;
		}

		// Legacy positional overload retained for offline tests.
		DebugState Apply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    left,
			const LegChainIndices&                    right,
			const RigMath::Transform&                 actorWorld,
			float                                     contactL,
			float                                     contactR,
			float                                     actualSpeedMps,
			float                                     effectiveClipSpeedMps,
			float                                     deltaTime,
			const Config&                             cfg = {},
			const RigMath::Vec3&                      strideDirLocal = { 0.0f, 1.0f, 0.0f },
			const TerrainInput&                       terrain = {},
			const LegFkSnapshot*                      preFkL = nullptr,
			const LegFkSnapshot*                      preFkR = nullptr,
			const PelvisDynamicsInput&                dyn = {}) noexcept
		{
			return Apply(ioPose, left, right, actorWorld, ApplyParams{
				.contactL = contactL,
				.contactR = contactR,
				.actualSpeedMps = actualSpeedMps,
				.effectiveClipSpeedMps = effectiveClipSpeedMps,
				.deltaTime = deltaTime,
				.cfg = &cfg,
				.strideDirLocal = strideDirLocal,
				.terrain = &terrain,
				.preFkL = preFkL,
				.preFkR = preFkR,
				.dyn = &dyn,
			});
		}

	private:
		static void ShiftForward(LegFkSnapshot& fk, float shift) noexcept
		{
			fk.hipsPos.y += shift;
			fk.thighPos.y += shift;
			fk.calfPos.y += shift;
			fk.footPos.y += shift;
		}

		// After a walk stop the displayed stance can be 30 cm ahead of the
		// start clip's own contacts. Each foot gives up its offset only while
		// that foot advances. A shared timer would slide the supporting foot.
		struct StrideRestart
		{
			using Vec3 = RigMath::Vec3;
			Vec3 anchor[2]{}, start[2]{}, offset[2]{};
			Vec3 hipsStart{}, forward{};
			float originalShift = 0.0f, shift = 0.0f, age = 0.0f, fadeSec = 0.0f;
			bool lifted[2]{};
			bool ready = false;
			bool active = false;

			void Begin(const RigMath::Transform& root, Vec3 left, Vec3 right, float bodyShift) noexcept
			{
				start[0] = RigMath::TransformPoint(root, left);
				start[1] = RigMath::TransformPoint(root, right);
				forward = root.row1;
				originalShift = bodyShift;
				lifted[0] = lifted[1] = false;
				age = 0.0f;
				active = true;
				fadeSec = 0.0f;
			}

			// Turning, jumping, uneven terrain or a cancelled start must not
			// keep chasing the old contacts.
			void Fade(float dt) noexcept
			{
				if (!active) return;
				const float prev = 1.0f - Math::Smoothstep(0.0f, 0.30f, fadeSec);
				fadeSec += dt;
				if (fadeSec >= 0.30f || prev <= 0.0001f) {
					*this = {};
					return;
				}
				const float decay = (1.0f - Math::Smoothstep(0.0f, 0.30f, fadeSec)) / prev;
				for (auto& v : offset) v = v * decay;
				shift *= decay;
			}

			void Update(bool resume, const RigMath::Transform& root, float dt, Vec3 left, Vec3 right, Vec3 hips,
				float contactL, float contactR, const Config& cfg) noexcept
			{
				age += dt;
				const auto hipsOrigin = RigMath::InversePoint(root, hipsStart);
				// A running plant can start well ahead of the hips. Check how
				// far each planted ankle trails the body before dropping its pin.
				const auto leftPin = RigMath::InversePoint(root, anchor[0]);
				const auto rightPin = RigMath::InversePoint(root, anchor[1]);
				const bool overextended = (!lifted[0] && leftPin.y < -0.60f) || (!lifted[1] && rightPin.y < -0.60f);
				if (fadeSec > 0.0f || !resume || age > 1.25f || RigMath::Dot(forward, root.row1) < 0.98f ||
				    overextended || hipsOrigin.y < -1.4f || hipsOrigin.y > 0.25f ||
				    std::abs(hipsOrigin.x) > 0.35f || std::abs(hipsOrigin.z - hips.z) > 0.35f) {
					Fade(dt);
					return;
				}
				// Smoothstep has a maximum slope of 1.5. Spread the correction
				// over more travel than that so the result keeps moving forward.
				auto remaining = [](float travel, float delta) {
					return 1.0f - Math::Smoothstep(0.0f, std::max(0.30f, 1.8f * std::abs(delta)), travel);
				};
				const float bodyTravel = hips.y - hipsOrigin.y;
				// An interrupted stop may still be leaning forward. Absorb its
				// recovery within the same 18 cm budget as the standing pose.
				shift = std::min(0.18f, originalShift * remaining(bodyTravel, originalShift) - std::min(0.0f, bodyTravel));
				bool clearOfStance = true;
				for (int i = 0; i < 2; ++i) {
					const auto foot = i == 0 ? left : right;
					const auto pin = i == 0 ? leftPin : rightPin;
					// An ankle can pass through zero correction at toe-off
					// and roll back another centimetre before swinging forward.
					clearOfStance &= foot.y > pin.y + 0.035f;
					// The ordinary IK tether can give way before toe-off. Keep
					// the displayed contact and measure travel from actual lift.
					if (!lifted[i]) {
						if ((i == 0 ? contactL : contactR) >= cfg.releaseThreshold && foot.z <= cfg.liftUnlockHeightZ) {
							start[i] = RigMath::TransformPoint(root, foot);
							offset[i] = { pin.x - foot.x, pin.y - foot.y, 0.0f };
							continue;
						}
						lifted[i] = true;
					}
					const auto origin = RigMath::InversePoint(root, start[i]);
					const float travel = foot.y - origin.y;
					const float delta = pin.y - origin.y;
					const float w = remaining(travel, delta);
					offset[i] = { (pin.x - foot.x) * w, std::max(pin.y - foot.y, delta * w), 0.0f };
				}
				if (clearOfStance && lifted[0] && lifted[1] && shift == 0.0f &&
				    RigMath::Dot(offset[0], offset[0]) < 1e-8f && RigMath::Dot(offset[1], offset[1]) < 1e-8f)
					*this = {};
			}
		} m_restart;

		struct WalkPlant
		{
			int support = -1;
			int previousSide = -1;
			int releaseSide = -1;
			RigMath::Vec3 world{}, forward{};
			RigMath::Vec3 trailingWorld{};
			int toeSide = -1;
			RigMath::Vec3 toeWorld{};
			RigMath::Vec3 offset[2]{};
			float heel[4]{}, sole[4]{};
			float elapsed = 0.0f;
			float releaseSec = 0.0f;
			float swingFrames = 0.0f;
			float pinWeight = 1.0f;
			float shift = 0.0f;

			void TrackToe(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right,
				RigMath::Vec3 toeL, RigMath::Vec3 toeR) noexcept
			{
				const bool isLeft = left.z + toeL.z < right.z + toeR.z;
				const auto ankle = isLeft ? left : right;
				const auto toe = ankle + (isLeft ? toeL : toeR);
				if (ankle.y < 0.0f && ankle.z < 0.17f && toe.z <= 0.025f && toe.y > ankle.y) {
					toeSide = isLeft ? 0 : 1;
					toeWorld = RigMath::TransformPoint(root, toe);
				}
			}

			void RollToe(const WalkStop& input, const RigMath::Transform& root, RigMath::Vec3 toe,
				RigMath::Vec3& trail, RigMath::Vec3& lead, bool& solveTrail, bool& solveLead) noexcept
			{
				const auto anchor = RigMath::InversePoint(root, toeWorld);
				if (support == toeSide || std::abs(anchor.x) > 0.30f || anchor.y < -0.50f || anchor.y > 0.18f ||
				    std::abs(anchor.z) > 0.06f || RigMath::Dot(forward, root.row1) < 0.98f ||
				    (input.framesLeft >= 0.0f && input.framesLeft <= 6.0f)) {
					toeSide = -1;
					return;
				}
				// The loop still expects forward travel while the capsule brakes.
				// Roll about the ball, leaving room to step into the recorded
				// stance. The swing can pass this bound freely on its way there.
				const float limit = input.landing.z > 0.0f ? input.landing.y - 0.01f : 0.0f;
				const float pivot = anchor.y - std::max(0.04f, toe.y);
				const float minY = std::lerp(pivot, std::min(limit, pivot), Math::Smoothstep(0.155f, 0.18f, trail.z));
				if (minY > trail.y) {
					trail.y = minY;
					solveTrail = true;
				}
				// The first low heel can recoil during the blend before Track
				// sees it slow down. Preserve its furthest low point for handoff.
				if (input.landingSide == 1 - toeSide && previousSide == input.landingSide && lead.z <= 0.145f) {
					const auto last = RigMath::InversePoint(root, world);
					if (last.z <= 0.145f && last.y > lead.y && last.y - lead.y < 0.06f && last.y <= 0.42f) {
						lead.y = last.y;
						solveLead = true;
					}
				}
			}

			void Track(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right, float dt, int landingSide, float actualSpeedMps = 0.0f) noexcept
			{
				// Contact curves lag heel strike. Check actual world speed too:
				// a low ankle on its way forward is still in swing.
				const bool isLeft = landingSide >= 0 ? landingSide == 0 : left.y > right.y;
				const auto lead = isLeft ? left : right;
				const auto last = world;
				world = RigMath::TransformPoint(root, lead);
				forward = root.row1;
				const int side = isLeft ? 0 : 1;
				const bool planted = previousSide == side && RigMath::LengthXY(world - last) <= 0.55f * dt;
				// During a straight stop, catch the first low heel as its forward
				// swing ends. Waiting for zero XY speed misses a sliding landing.
				const bool landed = landingSide >= 0 && previousSide == side && lead.z <= 0.145f &&
					RigMath::Dot(world - last, forward) <= 0.30f * dt;
				previousSide = side;
				// At faster walk speeds (1.69 m/s Matched vs 1.09 m/s Vanilla), require the
				// braking foot to be further ahead of the hips so braking stays within leg reach.
				const float minLeadY = std::lerp(0.07f, 0.15f, Math::Smoothstep(1.15f, 1.60f, actualSpeedMps));
				// Rolling the heel forward narrows the ankle gap at double support.
				const float minGap = landed && toeSide == 1 - side ? 0.13f : 0.18f;
				// A compressed ankle below the sole plane still needs to settle
				// before leveling the foot can preserve its contact.
				support = lead.z >= 0.102f && ((planted && lead.z <= 0.135f) || landed) && lead.y >= minLeadY && lead.y <= 0.42f &&
					lead.y - (isLeft ? right.y : left.y) >= minGap ? side : -1;
				if (support >= 0) trailingWorld = RigMath::TransformPoint(root, isLeft ? right : left);
			}

			// Roll down about the ankle without turning the shoe sideways.
			// On the Starfield standing rig the ball is 9.56 cm below the ankle.
			void LevelSole(RigMath::Vec3 toe) noexcept
			{
				const auto v = RigMath::QuatRotate(heel, toe);
				constexpr float drop = 0.0956f;
				const float xy2 = RigMath::Dot(v, v) - drop * drop;
				if (xy2 <= 0.0f || RigMath::LengthXY(v) < 0.01f) return;
				const float k = std::sqrt(xy2) / RigMath::LengthXY(v);
				float tilt[4];
				RigMath::QuatFromVectors(v, { v.x * k, v.y * k, -drop }, tilt);
				Math::QuatMul(tilt, heel, sole);
			}

			void BlendSole(float* rotation, float weight) const noexcept
			{
				float rolled[4];
				Math::QuatSlerp(heel, sole, Math::Smoothstep(0.0f, 0.12f, elapsed), rolled);
				Math::QuatSlerp(rotation, rolled, weight * pinWeight, rotation);
			}

			// Release the residual pose after any restart handoff.
			float Release(float dt) noexcept
			{
				if (support >= 0) releaseSide = support;
				support = -1;
				if (elapsed == 0.0f) return 0.0f;
				releaseSec += dt;
				if (releaseSec >= 0.30f) {
					*this = {};
					return 0.0f;
				}
				return 1.0f - Math::Smoothstep(0.0f, 0.30f, releaseSec);
			}

			float Update(const WalkStop& input, bool flat, const RigMath::Transform& root, float dt,
				LegFkSnapshot& fkL, LegFkSnapshot& fkR, RigMath::Vec3& left, RigMath::Vec3& right,
				float& weightL, float& weightR) noexcept
			{
				auto pin = RigMath::InversePoint(root, world);
				if (!input.hold || !flat || support < 0 || RigMath::Dot(forward, root.row1) < 0.98f ||
				    pin.y < -0.28f || pin.y > 0.44f || std::abs(pin.x) > 0.27f || std::abs(pin.z - 0.12f) > 0.06f) {
					const float w = Release(dt);
					if (w > 0.0f) BlendSole(releaseSide == 0 ? fkL.footRot : fkR.footRot, w);
					left = left + offset[0] * w;
					right = right + offset[1] * w;
					return w;
				}
				const auto origL = left, origR = right;
				auto& lead = support == 0 ? left : right;
				auto& swing = support == 0 ? right : left;
				elapsed = std::min(1.0f, elapsed + dt);
				// Pause the return while the tap filter decides. If it rejects
				// the tap, catch up at walking speed instead of jumping ahead.
				float recovery = input.recovery;
				if ((input.directBrake || input.longBrake) && input.replant.z > 0.0f && recovery > 0.0f && pinWeight > 0.0f) {
					const float distance = std::max(0.10f, RigMath::LengthXY(input.replant - pin));
					const float step = input.pending ? 0.0f : 0.95f * dt / distance;
					recovery = std::min(recovery, 1.0f - pinWeight + step);
				}
				pinWeight = 1.0f - recovery;
				BlendSole(support == 0 ? fkL.footRot : fkR.footRot, 1.0f);
				pin.z = std::lerp(pin.z, 0.1154f, Math::Smoothstep(0.0f, 0.12f, elapsed));
				// Interpolate between fixed endpoints. Blending toward the moving
				// ankle here adds its backward velocity a second time.
				if (input.replant.z > 0.0f && pinWeight > 0.0f) {
					lead.x = std::lerp(pin.x, input.replant.x, recovery);
					lead.y = std::lerp(pin.y, input.replant.y, recovery);
					lead.z = std::lerp(pin.z, lead.z, Math::Smoothstep(0.0f, 0.25f, recovery));
				} else {
					lead = lead + (pin - lead) * pinWeight;
				}
				float gather = 0.0f;
				if (input.framesLeft >= 0.0f) {
					swingFrames = std::max(swingFrames, input.framesLeft);
					gather = 1.0f - Math::Smoothstep(0.0f, std::max(1.0f, swingFrames), input.framesLeft);
				}
				// Avoid carrying a fixed gathered stance into idle. The landing
				// foot takes the weight while the other returns to the clip.
				const auto landing = input.landing.z > 0.0f ? input.landing :
					RigMath::Vec3{ support == 0 ? 0.13f : -0.13f, pin.y - 0.035f, 0.1154f };
				// The outgoing loop expects more root travel. Don't let it pull
				// the trailing ankle behind its last contact during the gather.
				if (input.directBrake && recovery == 0.0f)
					swing.y = std::max(swing.y, RigMath::InversePoint(root, trailingWorld).y);
				swing.x = std::lerp(swing.x, landing.x, gather * pinWeight);
				swing.y = std::lerp(swing.y, landing.y, gather * pinWeight);
				swing.z = std::lerp(swing.z, landing.z, Math::Smoothstep(0.80f, 1.0f, gather) * pinWeight);
				// The hips need to reach a long plant sooner when the capsule stops early.
				const float shiftSec = input.directBrake ? 0.36f : 0.52f;
				shift = std::clamp(pin.y - 0.02f, 0.0f, 0.10f) * Math::Smoothstep(0.06f, shiftSec, elapsed) * pinWeight;
				// Ease the hips back over the whole braking step as they pass
				// the heel. Following the ankle directly causes a second dip.
				if (input.longBrake)
					shift -= 0.06f * Math::Smoothstep(0.03f, 0.18f, -pin.y) *
						Math::Smoothstep(0.24f, 0.65f, elapsed) * pinWeight;
				offset[0] = left - origL;
				offset[1] = right - origR;
				weightL = (support == 0 ? 1.0f : gather) * pinWeight;
				weightR = (support == 1 ? 1.0f : gather) * pinWeight;
				return 1.0f;
			}
		} m_walk;

		struct FootState
		{
			bool          locked = false;
			bool          hasWorldPin = false;
			bool          hasReleaseOffset = false;
			bool          softReleasePending = false;
			bool          awaitingLift = false;  // prevents instant re-pin teleport after tether break or clip switch
			bool          hasTerrain = false;
			bool          strikeInit = false;
			bool          strikePlanted = false;
			float         strikeCooldownSec = 0.0f;
			float         weight = 0.0f;
			float         terrainZ = 0.0f;
			float         rawTerrainZ = 0.0f;
			float         terrainZVel = 0.0f;
			float         slopeContact = 0.0f;   // 16 ms smoothed contact for slopeDesiredZ (eliminates 30 fps contact slams)
			float         toeBendRad = 0.0f;     // smoothed actor-space toe pitch delta (+ = dorsiflex up)
			RigMath::Vec3 lastToeHingeFootLocal{}; // cached well-conditioned foot-local toe hinge axis (zero steep push-off dropout)
			RigMath::Vec3 terrainNormal{ 0.0f, 0.0f, 1.0f };
			RigMath::Vec3 worldPin{};
			RigMath::Vec3 toePinWorld{};
			bool          hasToePin = false;
			float         pinnedToeReach = 0.0f;
			float         rollForward = 0.0f;
			float         pivotOffset = 0.f;
			float         pivotReleaseHalfLife = 0.f;
			float         stopReturnDistance = 0.0f;
			RigMath::Vec3 releaseLocalOffset{};  // actor-local offset frozen at unlock (prevents receding-worldPin rubber-band)
			RigMath::Vec3 releaseLocalVel{};     // C1 critically-damped release velocity (zero overshoot, zero frame-0 snap)
		};

		// Advances the 2nd-order critically-damped secondary pelvis vertical spring and clamps the
		// applied downward compression against remaining anatomical leg flexion headroom.
		float UpdatePelvisDynamics(
			const PelvisDynamicsInput& dyn,
			float                      contactL,
			float                      contactR,
			float                      actualSpeedMps,
			float                      deltaTime,
			const Config&              cfg,
			const LegFkSnapshot&       fkL,
			const LegFkSnapshot&       fkR,
			const RigMath::Vec3&       targetL,
			const RigMath::Vec3&       targetR,
			float                      groundProxL,
			float                      groundProxR) noexcept
		{
			if (m_stepStrikeGraceSec > 0.0f) {
				m_stepStrikeGraceSec = std::max(0.0f, m_stepStrikeGraceSec - deltaTime);
			}
			for (auto& st : m_feet) {
				st.strikeCooldownSec = std::min(5.0f, st.strikeCooldownSec + deltaTime);
			}

			const float dynScale = std::isfinite(cfg.pelvisDynamicsScale)
				? std::clamp(cfg.pelvisDynamicsScale, 0.0f, 2.0f)
				: 1.0f;
			const float effMaxDipM = std::min(0.125f, cfg.maxDynamicPelvisDipM * std::max(1.0f, dynScale));
			if (!dyn.enabled || effMaxDipM <= 1e-4f) {
				if (std::abs(m_dynPelvisZ) > 1e-4f || std::abs(m_dynPelvisVel) > 1e-3f) {
					Math::DecayCriticallyDamped(m_dynPelvisZ, m_dynPelvisVel, 0.050f, deltaTime);
					if (std::abs(m_dynPelvisZ) < 0.0005f && std::abs(m_dynPelvisVel) < 0.005f) {
						m_dynPelvisZ = 0.0f;
						m_dynPelvisVel = 0.0f;
					}
				}
				return m_dynPelvisZ;
			}

			const float g = std::clamp(std::isfinite(dyn.gravityScaleG) ? dyn.gravityScaleG : 1.0f, 0.10f, 3.0f);
			const float gravWeight = std::clamp(std::pow(g, 0.30f), 0.70f, 1.38f);
			const float suitScale = dyn.wearingSpacesuit ? 1.12f : 1.0f;
			const float stanceScale = (dyn.isCrouching ? 0.50f : 1.0f) *
			                          (dyn.isCombatLowerOnly ? 0.62f : 1.0f);
			// Floatier cushioned spring in Low-G (0.138s on Luna), taut athletic spring in 1G/High-G.
			const float baseSpringHl = std::clamp(0.105f / std::pow(g, 0.15f), 0.088f, 0.140f) *
			                           (dyn.wearingSpacesuit ? 1.06f : 1.0f);

			constexpr float kEulerE = 2.718281828f;

			// A zero strength still tracks strike edges and relaxes the existing
			// spring through the same knee reach guard. Re-enabling cannot replay a plant.
			// 1. Continuous landing impact velocity impulse (strictly monotonic with impact speed & gravity).
			if (dyn.justTouchedDown) {
				const float impSpd = std::isfinite(dyn.impactSpeedMps) ? std::max(0.0f, dyn.impactSpeedMps) : 0.0f;
				const float impNorm = Math::Smoothstep(1.8f, 11.0f, impSpd);
				const float baseDip = 0.008f + 0.068f * impNorm;
				const float targetDip = Math::SoftClamp(baseDip * gravWeight * suitScale * stanceScale * dynScale, effMaxDipM);
				const float y = (2.0f * Math::kLn2) / std::max(0.02f, baseSpringHl);
				const float vKick = targetDip * kEulerE * y;
				m_dynPelvisVel = std::min(m_dynPelvisVel, 0.0f) - vKick;
				m_stepStrikeGraceSec = 0.18f;
			}

			// 2. Contact-edge foot-strike micro-compression (subtle weight feel at Run/Sprint & High-G;
			//    zero chatter at Idle/Turn-In-Place and suppressed during Landing grace).
			const float contacts[2]{ contactL, contactR };
			bool stepStruck = false;
			for (std::size_t i = 0; i < 2; ++i) {
				auto& st = m_feet[i];
				const float c = std::clamp(contacts[i], 0.0f, 1.0f);
				if (!st.strikeInit) {
					st.strikePlanted = (c >= 0.50f);
					st.strikeInit = true;
					continue;
				}
				if (st.strikePlanted) {
					if (c <= 0.38f) {
						st.strikePlanted = false;
					}
				} else if (c >= 0.65f) {
					st.strikePlanted = true;
					if (st.strikeCooldownSec >= 0.16f) {
						st.strikeCooldownSec = 0.0f;
						stepStruck = true;
					}
				}
			}
			// Never stack redundant step-strike or braking PelvisDynamics dips on top of an already-deep
			// terrain pelvis drop (e.g. stairs or steep cliff lip) or during active uphill stair climbs.
			const float terrainDynRoom = (1.0f - Math::Smoothstep(0.06f, 0.18f, m_pelvisDrop)) *
			                             (1.0f - 0.65f * m_uphillMove);
			if (stepStruck &&
			    !dyn.justTouchedDown &&
			    !dyn.isLandingPose &&
			    !(dyn.isStopping && !dyn.inReversalBrake) &&
			    m_stepStrikeGraceSec <= 0.0f &&
			    !dyn.isCrouching &&
			    terrainDynRoom > 0.05f &&
			    actualSpeedMps >= 0.85f) {
				// Reach full step compression at a sprint, including after the
				// increase in jog cadence. Preserve the separate strafe tuning.
				const float fullDipSpeed = dyn.isCombatLowerOnly ? 6.2f : Movement::kSprintSpeedMps;
				const float spdNorm = Math::Smoothstep(0.85f, fullDipSpeed, actualSpeedMps);
				const float stepGrav = std::clamp(std::pow(g, 0.72f), 0.22f, 1.85f);
				const float combatAtten = dyn.isCombatLowerOnly ? 0.55f : 1.0f;
				// Prevent rapid consecutive steps from ratcheting COM downward while already compressed.
				const float depthAtten = std::clamp(1.0f + m_dynPelvisZ / 0.045f, 0.0f, 1.0f);
				const float stepCap = std::min(0.032f, 0.022f * std::max(1.0f, dynScale));
				const float stepDip = Math::SoftClamp(
					(0.0022f + 0.0095f * spdNorm) * stepGrav * suitScale * combatAtten * depthAtten * terrainDynRoom * dynScale,
					stepCap);
				if (stepDip > 0.0005f) {
					const float stepHl = std::max(0.055f, baseSpringHl * 0.75f);
					const float yStep = (2.0f * Math::kLn2) / stepHl;
					m_dynPelvisVel -= stepDip * kEulerE * yStep;
				}
			}

			// 3. Hard-stop / 180-deg pivot braking weight drop (equilibrium target of the damped spring).
			//    Authored Stop clips already bake their own braking knee-bend dip (-7..-19 cm), so attenuate
			//    procedural braking drop during straight stops to avoid stacking a redundant -22 mm sag-and-bounce
			//    on top of Walk_Stop / Run_Stop / Sprint_Stop (keep full drop on 180-deg reversal pivots).
			float eqZ = 0.0f;
			if (!dyn.isLandingPose && terrainDynRoom > 0.05f &&
			    (dyn.inReversalBrake || dyn.isStopping || dyn.forwardDecelMps2 > 4.0f)) {
				const float decel = std::isfinite(dyn.forwardDecelMps2) ? std::max(0.0f, dyn.forwardDecelMps2) : 0.0f;
				const float decelExcess = std::max(0.0f, decel - 3.5f);
				if (decelExcess > 0.05f) {
					const float stopAtten = (dyn.isStopping && !dyn.inReversalBrake)
						? (dyn.isCombatLowerOnly || dyn.isCrouching ? 0.20f : 0.12f) : 1.0f;
					const float rawBrakeDip = Math::SoftClamp(decelExcess * 0.0027f * stopAtten, 0.032f);
					const float brakeCap = std::min(0.060f, 0.040f * std::max(1.0f, dynScale));
					eqZ = -Math::SoftClamp(rawBrakeDip * gravWeight * suitScale * stanceScale * terrainDynRoom * dynScale, brakeCap);
				}
			}

			// 4. Advance exact analytical critically-damped 2nd-order spring.
			if (deltaTime > 1e-5f) {
				// On short stops, let the previous stride's strike impulse settle
				// within the brake instead of carrying it into the idle pose.
				const bool settling = dyn.isStopping && !dyn.inReversalBrake &&
					!dyn.isCrouching && !dyn.isCombatLowerOnly && !dyn.isLandingPose;
				const float halfLife = settling ? std::min(baseSpringHl, 0.048f) : baseSpringHl;
				Math::ApproachCriticallyDamped(m_dynPelvisZ, m_dynPelvisVel, eqZ, halfLife, deltaTime);
			}
			m_dynPelvisZ = std::clamp(m_dynPelvisZ, -effMaxDipM, 0.015f);
			if (std::abs(eqZ) < 1e-4f && std::abs(m_dynPelvisZ) < 0.0004f && std::abs(m_dynPelvisVel) < 0.004f) {
				m_dynPelvisZ = 0.0f;
				m_dynPelvisVel = 0.0f;
			}

			// 5. Anatomical knee-flexion headroom guard: never fold grounded/IK-constrained knees past
			//    safe squat limits when stacking dynamic dip on top of a deep stair drop or crouch pose.
			//    Mid-air tucked swing legs (groundProx == 0, e.g. Sprint_Loop_F heel tucked to 0.76 m)
			//    translate rigidly with COM and never fold, so they MUST NOT clamp COM dip to zero.
			if (m_dynPelvisZ < -1e-4f) {
				const float minReachL = std::abs(fkL.upperLen - fkL.lowerLen) + 0.16f;
				const float minReachR = std::abs(fkR.upperLen - fkR.lowerLen) + 0.16f;
				const float distL = RigMath::Length(targetL - fkL.thighPos);
				const float distR = RigMath::Length(targetR - fkR.thighPos);
				const float rawAvailL = std::max(0.0f, (distL - minReachL) - m_pelvisDrop + m_pelvisLift);
				const float rawAvailR = std::max(0.0f, (distR - minReachR) - m_pelvisDrop + m_pelvisLift);
				const float pL = std::clamp(groundProxL, 0.0f, 1.0f);
				const float pR = std::clamp(groundProxR, 0.0f, 1.0f);
				const float availL = effMaxDipM + (std::min(effMaxDipM, rawAvailL) - effMaxDipM) * pL;
				const float availR = effMaxDipM + (std::min(effMaxDipM, rawAvailR) - effMaxDipM) * pR;
				const float safeMaxDip = std::min(effMaxDipM, std::min(availL, availR));
				return std::max(m_dynPelvisZ, -safeMaxDip);
			}
			return m_dynPelvisZ;
		}

		// Computes & applies ground-plane heel-to-toe roll articulation and ramp/stair toe conformance.
		// Returns applied toe bend angle in degrees (+ = dorsiflex up toward surface normal).
		float UpdateAndApplyToeArticulation(
			std::size_t                               idx,
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    chain,
			const RigMath::Vec3&                      footPos,
			const float                               footWRot[4],
			float                                     contact,
			float                                     actualSpeedMps,
			float                                     deltaTime,
			const Config&                             cfg) noexcept
		{
			auto& st = m_feet[idx];
			if (!chain.HasToe() || static_cast<std::size_t>(chain.toe) >= ioPose.size()) {
				st.toeBendRad = 0.0f;
				return 0.0f;
			}

			float targetBendRad = 0.0f;
			// Stationary kneeling Crouch_Idle_Loop rests its trailing knee & toes naturally on the floor;
			// skip aggressive push-off/tip-clearance curling while crouched and still.
			const bool stationaryCrouchIdle = cfg.isCrouching && (actualSpeedMps < 0.25f);
			if (cfg.enableToeArticulation && !stationaryCrouchIdle) {
				constexpr float kSfAnkleZ = 0.1154f;
				constexpr float kToeLenM = 0.105f;          // Starfield boot forefoot length (ball -> toe tip)
				constexpr float kMinTipClearanceM = 0.0115f;// floor sole thickness margin (leaves flat Idle 0.00 deg untouched)
				constexpr float kNeutralSolePitch = -0.066f;// ~-3.8 deg Starfield bind sole angle
				constexpr float kPushOffTangentPitch = -0.035f; // ~-2.0 deg flush surface tangent during push-off roll

				const auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
				const RigMath::Vec3 toePos = footPos + RigMath::QuatRotate(
					footWRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
				float toeWRot[4];
				Math::QuatMul(footWRot, jToe.rot, toeWRot);
				const RigMath::Vec3 toeFwd = RigMath::Normalize(
					RigMath::QuatRotate(toeWRot, { 1.0f, 0.0f, 0.0f }), { 0.0f, 1.0f, 0.0f });

				const RigMath::Vec3 nrm = RigMath::Normalize(st.terrainNormal, { 0.0f, 0.0f, 1.0f });
				const RigMath::Vec3 planeOrigin{ footPos.x, footPos.y, st.terrainZ };
				const float ballClearance = RigMath::Dot(toePos - planeOrigin, nrm);
				const float ankleHeight = RigMath::Dot(footPos - planeOrigin, nrm);
				const float heelLift = ankleHeight - kSfAnkleZ;

				// Current angle of toe box above (+) or diving below (-) the local ground tangent plane.
				const float sinCur = std::clamp(RigMath::Dot(toeFwd, nrm), -0.999f, 0.999f);
				const float curPitch = std::asin(sinCur);

				// 1. Floor/Ramp tip-clearance clamp: prevents toe tip from stabbing below flat floors or
				//    uphill ramps during push-off and ramp entry/exit, fading cleanly to 0 in mid-air swing.
				//    Cap upward surface margin at +0.15 (~+8.6 deg above ground) so discrete stair risers or
				//    transient negative ankle clearances never curl boot tips 45+ deg straight up.
				const float nearGround = 1.0f - Math::Smoothstep(0.055f, 0.115f, ballClearance);
				float desiredPitch = curPitch;
				if (nearGround > 1e-3f) {
					const float minTipSin = std::clamp((kMinTipClearanceM - ballClearance) / kToeLenM, -0.95f, 0.15f);
					const float minTipPitch = std::asin(minTipSin);
					if (curPitch < minTipPitch) {
						desiredPitch = std::max(desiredPitch, curPitch + (minTipPitch - curPitch) * nearGround);
					}
				}

				// 2. Active heel-to-toe roll articulation: when the heel lifts while the ball of the foot
				//    remains in the ground push-off band, keep the forefoot tangent to the surface.
				if (heelLift > 0.008f && ballClearance < 0.068f && curPitch < kPushOffTangentPitch) {
					const float rollWeight =
						Math::Smoothstep(0.008f, 0.038f, heelLift) *
						(1.0f - Math::Smoothstep(0.028f, 0.068f, ballClearance));
					if (rollWeight > 1e-3f) {
						const float rollPitch = curPitch + (kPushOffTangentPitch - curPitch) * rollWeight;
						desiredPitch = std::max(desiredPitch, rollPitch);
					}
				}

				// 3. Downhill / steep-slope planted conformance: when standing/planting on a >7 deg slope
				//    with the toe floating slightly upward relative to the surface normal, settle it softly
				//    onto the slope plane without curling unnaturally downward.
				if (nrm.z < 0.992f && contact >= 0.45f && ballClearance < 0.042f && curPitch > 0.06f) {
					const float slopeWeight =
						(1.0f - Math::Smoothstep(0.955f, 0.992f, nrm.z)) *
						(1.0f - Math::Smoothstep(0.024f, 0.042f, ballClearance)) *
						std::clamp(contact, 0.0f, 1.0f);
					if (slopeWeight > 1e-3f) {
						desiredPitch = curPitch + (kNeutralSolePitch - curPitch) * slopeWeight;
					}
				}

				targetBendRad = std::clamp(
					desiredPitch - curPitch,
					-cfg.maxToePlantarFlexRad,
					cfg.maxToeDorsiflexRad);
			}

			// Asymmetric attack/release smoother with physiological slew-rate cap: clears floors/ramps
			// cleanly while preventing +17 deg single-frame toe snaps when a fast swing foot skims low.
			const float toeHl = (targetBendRad > st.toeBendRad) ? 0.024f : 0.026f;
			const float smoothAlpha = (deltaTime > 1e-5f) ? Math::ExpAlpha(deltaTime, toeHl) : 1.0f;
			float deltaBend = (targetBendRad - st.toeBendRad) * smoothAlpha;
			if (deltaTime > 1e-5f) {
				const float maxUpStep = 7.5f * deltaTime;    // ~7.2 deg/frame @ 60 Hz (eliminates +17.5 deg swing-skim snap)
				const float maxDownStep = 9.2f * deltaTime;  // ~8.8 deg/frame @ 60 Hz (clears high swing within 4 frames)
				deltaBend = std::clamp(deltaBend, -maxDownStep, maxUpStep);
			}
			st.toeBendRad += deltaBend;
			if (std::abs(st.toeBendRad) < 0.002f && std::abs(targetBendRad) < 0.002f) {
				st.toeBendRad = 0.0f;
				return 0.0f;
			}

			if (std::abs(st.toeBendRad) >= 0.002f) {
				ApplyToeBendActorSpace(ioPose, chain, footWRot, st.terrainNormal, st.toeBendRad, &st.lastToeHingeFootLocal);
			}
			return st.toeBendRad * Math::kRadToDeg;
		}

		struct FootTargetFrame
		{
			const RigMath::Transform& actorWorld;
			const Config&             cfg;
			float                     actualSpeedMps = 0.0f;
			float                     deltaTime = 0.0f;
			float                     effSlopeW = 0.0f;
			RigMath::Vec3             strideDirLocal{ 0.0f, 1.0f, 0.0f };
			RigMath::Vec3             signedMoveDirLocal{ 0.0f, 1.0f, 0.0f };
			bool                      strideWarpActive = false;
		};

		struct FootTargetResult
		{
			RigMath::Vec3 target{};
			float         effWeight = 0.0f;
			bool          shouldSolve = false;
		};

		[[nodiscard]] FootTargetResult UpdateFootTarget(
			std::size_t            idx,
			const LegFkSnapshot&   fk,
			float                  contact,
			const RigMath::Vec3&   toeOffset,
			const FootTargetFrame& frame) noexcept
		{
			const auto& actorWorld = frame.actorWorld;
			const auto& cfg = frame.cfg;
			const float actualSpeedMps = frame.actualSpeedMps;
			const float deltaTime = frame.deltaTime;
			const float effSlopeW = frame.effSlopeW;
			const auto& strideDirLocal = frame.strideDirLocal;
			const auto& signedMoveDirLocal = frame.signedMoveDirLocal;
			const bool strideWarpActive = frame.strideWarpActive;
			auto& st = m_feet[idx];

			// Ground-weighted horizontal Stride Warping: keeps normal-speed mid-air swing legs pure
			// bent-knee GASP FK, while extending horizontal compression smoothly into the swing arc
			// during heavy low-speed mismatch (back-and-forth spam / wall-blocked) so legs don't kick
			// full 4 m/s running strides in place and yank inward at floor contact.
			const float groundProximity = std::clamp((0.20f - fk.footPos.z) / 0.10f, 0.0f, 1.0f);
			float strideWeight = groundProximity;
			if (m_strideScale < 1.0f) {
				const float swingCompress = (1.0f - Math::Smoothstep(0.50f, 0.88f, m_strideScale)) * 0.75f;
				strideWeight = std::max(groundProximity, swingCompress);
			}
			const float effStrideDelta = strideWarpActive ? ((m_strideScale - 1.0f) * strideWeight) : 0.0f;
			RigMath::Vec3 baseLocal = fk.footPos;
			// A cancelled turn must not drop the entire stride correction in one tick.
			const float offset = -baseLocal.y * cfg.pivotProjection;
			const float pivotStep = 6.f * deltaTime;
			st.pivotOffset = std::clamp(offset, st.pivotOffset - pivotStep, st.pivotOffset + pivotStep);
			baseLocal.y += st.pivotOffset;
			const bool adjustedStride = std::abs(st.pivotOffset) > .0005f || std::abs(effStrideDelta) > .008f;
			if (std::abs(effStrideDelta) > 0.008f) {
				const float dx = fk.footPos.x - fk.hipsPos.x;
				const float dy = fk.footPos.y - fk.hipsPos.y;
				const float proj = dx * strideDirLocal.x + dy * strideDirLocal.y;
				const float warpDelta = proj * effStrideDelta;
				baseLocal.x += strideDirLocal.x * warpDelta;
				baseLocal.y += strideDirLocal.y * warpDelta;
			}

			// Boost partial contact when stationary with foot near ground so idle/stop stance feet stay solid,
			// while ALWAYS honoring authored contact == 0 repositioning steps (e.g. Walk/Run_Stop_F settle).
			float effContact = contact;
			if (fk.footPos.z <= .13f)
				effContact = std::max(effContact, cfg.crossoverContact[idx]);
			// A compressed push-off can lose authored contact a frame
			// before the boot lifts. Only extend an existing plant.
			if (st.locked && cfg.pivotProjection > .20f && fk.footPos.z < .16f)
				effContact = 1.f;
			if (actualSpeedMps < 0.25f && contact >= 0.45f && fk.footPos.z <= 0.145f) {
				effContact = 1.0f;
			}

			const RigMath::Vec3 fkWorld = RigMath::TransformPoint(actorWorld, baseLocal);

			// Guard against teleports (>2m jump in a single frame).
			if (st.hasWorldPin && RigMath::Length(fkWorld - st.worldPin) > 2.0f) {
				st.locked = false;
				st.hasWorldPin = false;
				st.hasReleaseOffset = false;
				st.softReleasePending = false;
				st.awaitingLift = false;
				st.weight = 0.0f;
				st.releaseLocalOffset = {};
				st.releaseLocalVel = {};
			}

			// Clear awaitingLift once the foot actually lifts into swing, OR once stationary & fully released.
			// During athletic running/sprinting ball-of-foot push-off, the ankle pivots up to ~0.205-0.215 m
			// while the forefoot is still firmly planted (effContact >= 0.85). On authored Slope_up/down
			// clips (effSlopeW > 0), planted feet sit up to +0.33..+0.50m above root while contact==1.0,
			// so expand the height ceiling smoothly by slopeHeightMargin and trust contact for lift-off.
			const bool stopSupport = cfg.stopSupport == static_cast<int>(idx);
			const float runBlend = stopSupport ? 0.0f : Math::Smoothstep(1.80f, 2.75f, actualSpeedMps);
			const float slopeHeightMargin = effSlopeW * 0.48f;
			const float baseLiftUnlockZ = cfg.liftUnlockHeightZ + slopeHeightMargin;
			const float pushOffMargin = Math::Smoothstep(0.65f, 0.90f, effContact) * 0.042f;
			const float effLiftUnlockZ = baseLiftUnlockZ + pushOffMargin;
			const bool lifted = (effContact < cfg.releaseThreshold || fk.footPos.z > effLiftUnlockZ);
			if (st.awaitingLift) {
				if (lifted || (actualSpeedMps < 0.20f && st.weight <= 0.01f && !st.hasReleaseOffset)) {
					st.awaitingLift = false;
				}
			}

			// Helper: transition from world-space pin -> strictly-shrinking actor-local release offset
			// so a lifted running foot NEVER chases a receding world pin behind the moving capsule.
			auto beginActorLocalReleaseOffset = [&](const RigMath::Vec3& releaseOffXY, bool setAwaitingLift) noexcept {
				st.releaseLocalOffset = { releaseOffXY.x, releaseOffXY.y, 0.0f };
				const float distance = RigMath::LengthXY(st.releaseLocalOffset);
				// Keep this release continuous even as the turn fades into a loop.
				st.pivotReleaseHalfLife = cfg.pivotProjection > .20f ? .07f * Math::Smoothstep(.20f, .50f, distance) : 0.f;
				st.releaseLocalVel = {};
				st.hasReleaseOffset = distance > 0.002f;
				if (!st.hasReleaseOffset) {
					st.releaseLocalOffset = {};
					st.weight = 0.0f;
				}
				st.locked = false;
				st.hasWorldPin = false;
				st.softReleasePending = false;
				if (setAwaitingLift) {
					st.awaitingLift = true;
				}
			};

			// Acquire a fresh world pin only when unlocked, not awaitingLift, lockStrength allows pinning,
			// and previous release has settled.
			const float strength = std::max(cfg.lockStrength, cfg.pivotSupport[idx]);
			const float maxLockW = std::clamp(stopSupport ? cfg.stopSupportStrength : strength, 0.0f, 1.0f);
			if (!stopSupport || !st.hasReleaseOffset) st.stopReturnDistance = 0.0f;
			const float driftStart = std::min(cfg.maxHorizontalDriftM * 0.76f, cfg.maxHorizontalDriftM - 0.04f);
			// A late swing can pass through the blend gate while still behind the body.
			// Wait until the plant can stay inside the tether throughout braking.
			if (!st.locked && !st.awaitingLift && !st.softReleasePending && st.weight <= 0.05f &&
			    st.stopReturnDistance == 0.0f &&
			    maxLockW >= (stopSupport ? cfg.acquireThreshold : 0.15f) &&
			    (!stopSupport || (cfg.stopReturnDistance > 0.01f &&
			        RigMath::LengthXY(baseLocal - cfg.stopPlantLocal) < driftStart - 0.01f)) &&
			    effContact >= cfg.acquireThreshold && fk.footPos.z <= baseLiftUnlockZ) {
				st.locked = true;
				st.worldPin = fkWorld;
				if (stopSupport) st.weight = maxLockW;
				st.hasToePin = stopSupport && cfg.pinForefoot && RigMath::LengthXY(toeOffset) > 0.02f;
				if (st.hasToePin) st.toePinWorld = RigMath::TransformPoint(actorWorld, baseLocal + toeOffset);
				st.pinnedToeReach = cfg.followToeRoll ? std::min(toeOffset.y, 0.125f) : 0.0f;
				st.rollForward = 0.0f;
				st.hasWorldPin = true;
				st.pivotReleaseHalfLife = 0.f;
				st.hasReleaseOffset = false;
				st.releaseLocalOffset = {};
				st.releaseLocalVel = {};
			}

			if (st.locked && st.hasWorldPin) {
				RigMath::Vec3 pinLocal = RigMath::InversePoint(actorWorld, st.worldPin);
				// During heel rise a fixed ankle pulls the toe backward. Follow part of
				// the lost forward reach, keeping the lateral pin and all reach limits.
				// Carry the last correction through release instead of snapping back.
				if (st.hasToePin && stopSupport && cfg.pinForefoot && RigMath::LengthXY(toeOffset) > 0.02f) {
					// Preserve the ball of the foot as pitch and heading change. Keep
					// the corrected pin for a continuous release or airborne handoff.
					const auto toeAnkle = RigMath::InversePoint(actorWorld, st.toePinWorld) - toeOffset;
					const float shift = RigMath::LengthXY(toeAnkle - pinLocal);
					if (shift < 0.06f) {
						pinLocal = toeAnkle;
						st.worldPin = RigMath::TransformPoint(actorWorld, pinLocal);
					} else {
						st.hasToePin = false;
					}
				} else if (st.pinnedToeReach > 0.0f && toeOffset.y > 0.0f) {
					const float roll = std::clamp((st.pinnedToeReach - toeOffset.y) * 0.65f, 0.0f, 0.036f);
					const float step = std::min(0.006f, 0.36f * deltaTime);
					st.rollForward += std::clamp(roll - st.rollForward, -step, step);
				}
				pinLocal.y += st.rollForward;
				// Keep vertical Z anchored to animated ground height so slopes/stairs track capsule Z.
				pinLocal.z = fk.footPos.z;
				const float errXY = RigMath::LengthXY(pinLocal - baseLocal);
				// At Walk/Idle speeds allow full pelvis-drop headroom; while running use the actual live
				// m_pelvisDrop (+8 mm anticipation) so trailing ankles never hyperextend knees to 99% reach
				// waiting for an unreached 3.5 cm drop.
				const float effPelvisMargin = std::lerp(
					cfg.maxPelvisDropM,
					std::min(cfg.maxPelvisDropM, m_pelvisDrop + 0.008f),
					runBlend);
				const RigMath::Vec3 droppedThigh{ fk.thighPos.x, fk.thighPos.y, fk.thighPos.z - effPelvisMargin };
				const float hipDist = RigMath::Length(pinLocal - droppedThigh);
				const float fkHipDist = RigMath::Length(baseLocal - droppedThigh);
				const float legReach = fk.upperLen + fk.lowerLen;
				const float effMaxReachFrac = std::lerp(cfg.maxReachFraction, 0.988f, runBlend);
				const float maxReach = legReach * effMaxReachFrac;
				// Never break an un-stretched pin just because the authored pose is already nearly straight
				// (e.g. Stand_Idle_Loop fkHipDist ~= 0.978 * legReach); only break when pin adds reach stretch.
				const float effMaxReach = std::max(maxReach, fkHipDist + 0.010f);

				// Attenuate ball-of-foot push-off height hold once the trailing foot is already stretched
				// past normal stride drift or approaching full leg extension (prevents Run_Start / Sprint /
				// Combat knee hyper-extension and hard tether-cliff snaps while preserving 100% push-off lock).
				const float reachFrac = (legReach > 0.1f) ? (hipDist / legReach) : 0.0f;
				const float pinStretching = Math::Smoothstep(0.012f, 0.035f, std::max(errXY, hipDist - fkHipDist));
				const float stretchAtten =
					(1.0f - Math::Smoothstep(0.09f, 0.15f, errXY)) *
					(1.0f - pinStretching * Math::Smoothstep(0.945f, 0.976f, reachFrac));
				const float lockedLiftUnlockZ = baseLiftUnlockZ + pushOffMargin * stretchAtten;
				const bool lockedLifted = (effContact < cfg.releaseThreshold || fk.footPos.z > lockedLiftUnlockZ);

				// Soft-taper lock weight BEFORE the knee enters the 0.968 hyperextension singularity
				// (only when the pin is actually stretching the leg past its animated reach) or fights
				// a trailing running/sprinting/combat-strafing heel-off roll behind the hips along travel dir.
				const float reachFadeStart = std::lerp(0.978f, 0.928f, runBlend);
				const float rawReachFade = 1.0f - Math::Smoothstep(legReach * reachFadeStart, maxReach, hipDist);
				const float reachFade = std::lerp(1.0f, rawReachFade, (runBlend > 1e-3f) ? pinStretching : 1.0f);
				const float driftFade = 1.0f - Math::Smoothstep(driftStart, cfg.maxHorizontalDriftM, errXY);
				float pushOffPreFade = 1.0f;
				bool runningHeelRoll = false;
				if (runBlend > 1e-3f && effSlopeW < 0.15f) {
					const float sprintTrailShift = Math::Smoothstep(4.2f, 6.2f, actualSpeedMps) * 0.04f;
					const float trailStart = 0.28f + sprintTrailShift;
					// Signed distance trailing BEHIND hips along actual horizontal travel direction
					// (handles forward Run/Sprint AND sideways/diagonal/backward combat strafing!).
					const float behindHips =
						(fk.hipsPos.x - fk.footPos.x) * signedMoveDirLocal.x +
						(fk.hipsPos.y - fk.footPos.y) * signedMoveDirLocal.y;
					if (behindHips > (trailStart - 0.02f)) {
						const float trailFade = 1.0f - Math::Smoothstep(trailStart, trailStart + 0.18f, behindHips);
						const float heelFade = 1.0f - Math::Smoothstep(0.128f, 0.178f, fk.footPos.z);
						const float rollTarget = std::min(trailFade, heelFade);
						const float rollInfluence = runBlend * (1.0f - effSlopeW / 0.15f);
						pushOffPreFade = std::lerp(1.0f, rollTarget, rollInfluence);
						runningHeelRoll = (rollInfluence > 0.25f && rollTarget < 0.99f);
					}
				} else if (fk.footPos.z > baseLiftUnlockZ && errXY > 0.06f) {
					pushOffPreFade = 1.0f - 0.45f * Math::Smoothstep(baseLiftUnlockZ, std::max(baseLiftUnlockZ + 0.012f, lockedLiftUnlockZ), fk.footPos.z) *
					                 Math::Smoothstep(0.06f, 0.13f, errXY);
				}
				const float targetLockW = maxLockW * reachFade * driftFade * pushOffPreFade;

				// Compute the C1-bounded effective XY pin offset for any given weight so a fast-moving
				// running/sprinting/combat world pin NEVER drags a locked leg into the 0.968..0.992
				// straight-leg knee singularity or past maxHorizontalDriftM while st.weight unwinds.
				float boundedScale = 1.0f;
				auto computeBoundedOffset = [&](float w) noexcept -> RigMath::Vec3 {
					boundedScale = 1.0f;
					RigMath::Vec3 off{
						(pinLocal.x - baseLocal.x) * w,
						(pinLocal.y - baseLocal.y) * w,
						0.0f,
					};
					if (runBlend > 0.05f) {
						const float offLen = RigMath::LengthXY(off);
						if (offLen > driftStart && offLen > 1e-5f) {
							const float clampedLen = Math::SoftClampKnee(offLen, driftStart, cfg.maxHorizontalDriftM);
							const float s = std::lerp(1.0f, clampedLen / offLen, runBlend);
							off.x *= s;
							off.y *= s;
							boundedScale *= s;
						}
						// Cap locked leg stretch at max(actualFkDist, 0.962 * legReach) against the live
						// thigh position so Sprint & Combat push-off pins never slam knees into the 0.985+ IK cliff;
						// boundedScale propagates to outEffWeight so reported lock weight stays exact.
						const RigMath::Vec3 actualThigh{ fk.thighPos.x, fk.thighPos.y, fk.thighPos.z - m_pelvisDrop };
						const float actualFkDist = RigMath::Length(baseLocal - actualThigh);
						const float safeReach = std::max(actualFkDist, legReach * 0.962f);
						const RigMath::Vec3 cand{ baseLocal.x + off.x, baseLocal.y + off.y, baseLocal.z };
						const float candDist = RigMath::Length(cand - actualThigh);
						if (candDist > safeReach && candDist > actualFkDist + 1e-4f) {
							// Exact analytic scale s in [0, 1] solving |(base - thigh) + s*off|^2 = safeReach^2.
							const float bx = baseLocal.x - actualThigh.x;
							const float by = baseLocal.y - actualThigh.y;
							const float bz = baseLocal.z - actualThigh.z;
							const float aQ = off.x * off.x + off.y * off.y;
							const float bQ = 2.0f * (bx * off.x + by * off.y);
							const float cQ = (bx * bx + by * by + bz * bz) - safeReach * safeReach;
							if (aQ > 1e-7f) {
								const float disc = std::max(0.0f, bQ * bQ - 4.0f * aQ * cQ);
								const float s = std::clamp((-bQ + std::sqrt(disc)) / (2.0f * aQ), 0.0f, 1.0f);
								const float effS = std::lerp(1.0f, s, runBlend);
								off.x *= effS;
								off.y *= effS;
								boundedScale *= effS;
							}
						}
					}
					return off;
				};

				// Check release BEFORE applying in-lock weight taper so the unlock transition frame never
				// double-decays st.weight (which previously dropped lk 0.91 -> 0.46 in one frame).
				if (errXY > cfg.maxHorizontalDriftM || hipDist > effMaxReach) {
					beginActorLocalReleaseOffset(computeBoundedOffset(st.weight), /*setAwaitingLift=*/true);
				} else if (cfg.pivotProjection > .20f && errXY > .25f && targetLockW < st.weight - .02f) {
					// A steered pivot can put the plant far from the animated foot.
					// Start a continuous release before the fast running heel taper
					// can remove a large fraction of that distance in one frame.
					beginActorLocalReleaseOffset(computeBoundedOffset(st.weight), !lifted);
				} else if (st.softReleasePending || lockedLifted || maxLockW < 0.05f) {
					const bool returning = stopSupport && !st.softReleasePending && actualSpeedMps < 0.14f &&
						effContact < cfg.releaseThreshold && cfg.stopReturnDistance > 0.01f;
					// If release was triggered early by stretch-attenuated push-off while still in ground
					// contact (!lifted), mark awaitingLift so it eases off gently at groundedTetherHalfLife
					// until actual toe-off instead of snapping forward mid-push-off.
					const bool earlyStretchRelease = !st.softReleasePending && (maxLockW >= 0.05f) && lockedLifted && !lifted;
					beginActorLocalReleaseOffset(computeBoundedOffset(st.weight), /*setAwaitingLift=*/earlyStretchRelease);
					if (returning && st.hasReleaseOffset) st.stopReturnDistance = cfg.stopReturnDistance;
				} else {
					if (maxLockW >= 0.05f && st.weight > targetLockW) {
						// Trailing running heel-off and approaching reach/drift limits are already C1-smooth;
						// follow targetLockW briskly (<= 0.25/frame @ 60 Hz) without stacking a 45 ms lag
						// while a 5-6 m/s world pin recedes 10 cm/frame behind the capsule.
						const bool briskUnwind = runningHeelRoll ||
							(runBlend > 0.25f && (reachFade < 0.98f || driftFade < 0.98f));
						if (briskUnwind) {
							const float maxDrop = std::max(0.05f, 15.0f * deltaTime);  // <= 0.25/frame @ 60 Hz
							st.weight = std::max(targetLockW, st.weight - maxDrop);
						} else {
							const float easeDecay = Math::ExpDecay(deltaTime, cfg.runReleaseHalfLife);
							st.weight = targetLockW + (st.weight - targetLockW) * easeDecay;
						}
					} else if (st.weight < targetLockW) {
						st.weight = std::min(targetLockW, st.weight + deltaTime * cfg.lockAcquireRate);
					}
					const RigMath::Vec3 boundedOff = computeBoundedOffset(st.weight);
					const bool pushOffKneeGuard = cfg.followToeRoll && !cfg.clampAnkleFloor &&
					                              (fk.footPos.z <= 0.22f) &&
					                              (RigMath::Length(baseLocal - fk.thighPos) > legReach * 0.968f);
					return {
						.target = baseLocal + boundedOff,
						.effWeight = st.weight * boundedScale,
						.shouldSolve = (st.weight > 0.005f) || adjustedStride || pushOffKneeGuard,
					};
				}
			}
			st.softReleasePending = false;

			// Follow the return step instead of springing forward at toe-off.
			// Keep the offset current so an interruption can resume ordinary release.
			if (st.stopReturnDistance > 0.0f) {
				const float remaining = std::min(st.stopReturnDistance, cfg.stopReturnDistance);
				const float fraction = remaining / st.stopReturnDistance;
				st.releaseLocalOffset = st.releaseLocalOffset * fraction;
				st.weight *= fraction;
				st.stopReturnDistance = remaining;
				if (remaining <= 0.001f) {
					st.releaseLocalOffset = {};
					st.hasReleaseOffset = false;
					st.weight = 0.0f;
					st.stopReturnDistance = 0.0f;
				}
				return {
					.target = baseLocal + st.releaseLocalOffset,
					.effWeight = st.weight,
					.shouldSolve = st.hasReleaseOffset,
				};
			}

			// Unlocked decay: strictly shrink the actor-local release offset toward (0, 0) every frame.
			// When a still-planted foot breaks its tether (!lifted && awaitingLift), ease off gently
			// along the ground instead of slingshotting 25 cm forward at 4 m/s; similarly, when releasing
			// a still-planted foot into stationary Idle (maxLockW < 0.05), use a gentle 85 ms half-life
			// so Stop -> Idle never whips a planted foot across the floor, while switching immediately
			// to crisp swing decay the instant the foot lifts.
			const float releaseHalfLife = (!lifted && st.awaitingLift)
				? cfg.groundedTetherHalfLife
				: ((actualSpeedMps > 0.80f)
					? cfg.runReleaseHalfLife
					: ((!lifted && maxLockW < 0.05f)
						? std::max(cfg.lockReleaseHalfLife, 0.085f)
						: cfg.lockReleaseHalfLife));
			const float halfLife = std::max(st.pivotReleaseHalfLife, releaseHalfLife);
			const float decay = Math::ExpDecay(deltaTime, halfLife);
			st.weight *= decay;
			if (st.hasReleaseOffset) {
				// C1 critically-damped release from v0=0: strictly monotonic (zero receding-pin
				// overshoot), eliminates the 1st-order exponential velocity cliff on toe-off/tether
				// release, and settles cleanly to pure FK faster in the tail.
				Math::DecayCriticallyDamped(st.releaseLocalOffset.x, st.releaseLocalVel.x, halfLife, deltaTime);
				Math::DecayCriticallyDamped(st.releaseLocalOffset.y, st.releaseLocalVel.y, halfLife, deltaTime);
				st.releaseLocalOffset.z = 0.0f;
				st.releaseLocalVel.z = 0.0f;
				// Dropping a 4 mm residual in one frame produces a visible pop at
				// high refresh rates. Finish the grounded stop release below 0.5 mm.
				const bool resting = !lifted && maxLockW < 0.05f && actualSpeedMps < 0.08f;
				if (RigMath::LengthXY(st.releaseLocalOffset) < (resting ? 0.0005f : 0.004f) ||
				    st.weight < (resting ? 0.0005f : 0.005f)) {
					st.releaseLocalOffset = {};
					st.releaseLocalVel = {};
					st.hasReleaseOffset = false;
					st.weight = 0.0f;
				}
			} else if (st.weight < 0.005f) {
				st.weight = 0.0f;
			}

			const float unlockedLegReach = fk.upperLen + fk.lowerLen;
			const bool pushOffKneeGuard = cfg.followToeRoll && !cfg.clampAnkleFloor &&
			                              (fk.footPos.z <= 0.22f) &&
			                              (unlockedLegReach > 0.1f) &&
			                              (RigMath::Length(baseLocal - fk.thighPos) > unlockedLegReach * 0.968f);
			return {
				.target = st.hasReleaseOffset ? (baseLocal + st.releaseLocalOffset) : baseLocal,
				.effWeight = st.weight,
				.shouldSolve = st.hasReleaseOffset || adjustedStride || pushOffKneeGuard,
			};
		}

		std::array<FootState, 2> m_feet{};
		float                    m_strideScale = 1.0f;
		float                    m_pelvisDrop = 0.0f;
		float                    m_pelvisDropVel = 0.0f;
		float                    m_pelvisLift = 0.0f;
		float                    m_pelvisLiftVel = 0.0f;
		float                    m_uphillMove = 0.0f;
		float                    m_dynPelvisZ = 0.0f;
		float                    m_dynPelvisVel = 0.0f;
		float                    m_stepStrikeGraceSec = 0.0f;
		RigMath::Vec3            m_strideDirLocal{ 0.0f, 1.0f, 0.0f };
		bool                     m_hasStrideDir = false;
		float                    m_prevCapZ = 0.0f;
		bool                     m_hasPrevCapZ = false;
	};
}
