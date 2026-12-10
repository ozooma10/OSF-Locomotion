#pragma once

// Engine-free Lower-Body Bone Mask & Mathematically Exact Upper-Body Aim Preservation
// for Weapon-Drawn / Combat Motion Matching on Starfield's human skeleton.
//
// Starfield human rig hierarchy (verified on skeleton_female.rig):
//   Root
//    └─ COM
//        ├─ C_Hips   -> L/R_Thigh (+ Twist, Twist1) -> Calf -> Foot -> Toe
//        └─ C_Spine  -> C_Spine1 -> C_Spine2 -> C_Chest -> Clavicles/Arms/Weapon/Neck/Head
//
// Because C_Spine is a direct sibling of C_Hips under COM, stamping ONLY COM + the lower-body
// leg chains and solving C_Spine + C_Spine1 local rotations so that:
//   Q_com_gasp * Q_spine0_new * Q_spine1_new == Q_com_van * Q_spine0_van * Q_spine1_van
// preserves C_Spine1..C_Chest..Arms..Weapon..ADS Sights..Head in exact actor-space orientation
// (0.000 deg aim drift) while smoothly feathering natural pelvis twist across the waist.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class BoneRegion : std::uint8_t
	{
		kUpperBody = 0,
		kLowerBody = 1,
		kWaistBridge = 2,  // C_Spine, C_Spine1 (solved analytically to preserve upper-body aim)
	};

	// Exact Starfield lower-body locomotion bones driven in Combat Lower-Body mode.
	inline constexpr std::string_view kLowerBodyBones[] = {
		"com",
		"c_hips",
		"l_thigh", "l_thigh_twist", "l_thigh_twist1", "l_calf", "l_foot", "l_toe",
		"r_thigh", "r_thigh_twist", "r_thigh_twist1", "r_calf", "r_foot", "r_toe",
	};

	[[nodiscard]] inline bool IsLowerBodyBoneName(std::string_view a_lower) noexcept
	{
		for (const auto& name : kLowerBodyBones) {
			if (a_lower == name) {
				return true;
			}
		}
		return false;
	}

	[[nodiscard]] inline bool IsWaistBridgeBoneName(std::string_view a_lower) noexcept
	{
		return a_lower == "c_spine" || a_lower == "c_spine1" ||
		       a_lower == "c_spine2" || a_lower == "c_chest" ||
		       a_lower == "c_waist";
	}

	[[nodiscard]] inline BoneRegion ClassifyDrivenBoneRegion(std::string_view a_lower) noexcept
	{
		if (IsLowerBodyBoneName(a_lower)) {
			return BoneRegion::kLowerBody;
		}
		if (IsWaistBridgeBoneName(a_lower)) {
			return BoneRegion::kWaistBridge;
		}
		return BoneRegion::kUpperBody;
	}

	struct WaistBridgeIndices
	{
		int com = -1;
		int hips = -1;    // C_Hips (reads total actor-space pelvis Z-twist for even spine distribution)
		int waist = -1;   // C_Waist (optional direct sibling of C_Spine under COM; tracks C_Spine cleanly)
		int spine0 = -1;  // C_Spine
		int spine1 = -1;  // C_Spine1
		int spine2 = -1;  // C_Spine2
		int chest = -1;   // C_Chest (top of 4-bone bridge; Clavicles/Arms/Weapon/Head attach here!)

		[[nodiscard]] bool HasComAndSpine0() const noexcept
		{
			return com >= 0 && spine0 >= 0;
		}

		[[nodiscard]] bool HasFullTwoBoneWaist() const noexcept
		{
			return com >= 0 && spine0 >= 0 && spine1 >= 0;
		}

		[[nodiscard]] bool HasFullFourBoneSpine() const noexcept
		{
			return com >= 0 && spine0 >= 0 && spine1 >= 0 && spine2 >= 0 && chest >= 0;
		}
	};

	// Extracts pure vertical-Z signed rotation (CCW rad around +Z) of `a_q * inv(a_qRef)`.
	[[nodiscard]] inline float SignedTwistZRad(const float a_q[4], const float a_qRef[4]) noexcept
	{
		float q[4]{ a_q[0], a_q[1], a_q[2], a_q[3] };
		float r[4]{ a_qRef[0], a_qRef[1], a_qRef[2], a_qRef[3] };
		Math::QuatNormalize(q);
		Math::QuatNormalize(r);
		const float invR[4]{ -r[0], -r[1], -r[2], r[3] };
		float dq[4]{};
		Math::QuatMul(q, invR, dq);
		const float wAbs = (dq[3] >= 0.0f) ? dq[3] : -dq[3];
		const float zSigned = (dq[3] >= 0.0f) ? dq[2] : -dq[2];
		return 2.0f * std::atan2(zSigned, wAbs);
	}

	// Returns the sampled clip's baked CW pelvis yaw delta (rad, +right / -left) relative to a neutral
	// Idle reference actor-space hips quaternion (`qComIdle * qHipsIdle`). Call BEFORE OffsetRootBone::ApplyToPose!
	[[nodiscard]] inline float ComputeClipHipsYawDeltaCw(
		const float a_comRot[4],
		const float a_hipsRot[4],
		const float a_idleHipsActorRef[4]) noexcept
	{
		float qHipsActor[4]{};
		Math::QuatMul(a_comRot, a_hipsRot, qHipsActor);
		// SignedTwistZRad is CCW (+Z); Starfield heading / OffsetRootBone CW yaw is -CCW.
		return -SignedTwistZRad(qHipsActor, a_idleHipsActorRef);
	}

	// Computes exact C_Spine (and optionally C_Spine1) local rotations on `a_ioDisplayedPose`
	// so that Starfield's live upper-body world orientation above C_Spine1 (or C_Spine when
	// C_Spine1 is absent) is preserved with zero error despite arbitrary lower-body COM yaw,
	// tilt, and OrientationWarping.
	//
	//   a_featherWeight in [0, 0.5]: fraction of COM rotation delta absorbed smoothly by C_Spine
	//   before C_Spine1 completes the exact counter-rotation (default 0.30 gives an organic waist
	//   twist with 0.000 deg drift at C_Spine1..Chest..Weapon).
	inline void ApplyUpperBodyPreservation(
		std::vector<Math::PoseJoint>&       a_ioDisplayedPose,
		const std::vector<Math::PoseJoint>& a_liveVanillaPose,
		const WaistBridgeIndices&           a_waist,
		float                               a_featherWeight = 0.30f) noexcept
	{
		const std::size_t n = a_ioDisplayedPose.size();
		if (n == 0 || a_liveVanillaPose.size() != n || !a_waist.HasComAndSpine0()) {
			return;
		}
		const auto comIdx = static_cast<std::size_t>(a_waist.com);
		const auto sp0Idx = static_cast<std::size_t>(a_waist.spine0);
		if (comIdx >= n || sp0Idx >= n) {
			return;
		}

		float qComVan[4]{
			a_liveVanillaPose[comIdx].rot[0],
			a_liveVanillaPose[comIdx].rot[1],
			a_liveVanillaPose[comIdx].rot[2],
			a_liveVanillaPose[comIdx].rot[3],
		};
		float qSp0Van[4]{
			a_liveVanillaPose[sp0Idx].rot[0],
			a_liveVanillaPose[sp0Idx].rot[1],
			a_liveVanillaPose[sp0Idx].rot[2],
			a_liveVanillaPose[sp0Idx].rot[3],
		};
		float qComGasp[4]{
			a_ioDisplayedPose[comIdx].rot[0],
			a_ioDisplayedPose[comIdx].rot[1],
			a_ioDisplayedPose[comIdx].rot[2],
			a_ioDisplayedPose[comIdx].rot[3],
		};
		Math::QuatNormalize(qComVan);
		Math::QuatNormalize(qSp0Van);
		Math::QuatNormalize(qComGasp);

		// Vanilla actor-space orientation of C_Spine: Q_sp0_van = qComVan * qSp0Van.
		float qSp0ActorVan[4];
		Math::QuatMul(qComVan, qSp0Van, qSp0ActorVan);
		Math::QuatNormalize(qSp0ActorVan);

		const float invComGasp[4]{ -qComGasp[0], -qComGasp[1], -qComGasp[2], qComGasp[3] };

		const bool hasSpine1 = a_waist.HasFullTwoBoneWaist() &&
		                       static_cast<std::size_t>(a_waist.spine1) < n;
		const bool hasFourBone = a_waist.HasFullFourBoneSpine() &&
		                         static_cast<std::size_t>(a_waist.spine1) < n &&
		                         static_cast<std::size_t>(a_waist.spine2) < n &&
		                         static_cast<std::size_t>(a_waist.chest) < n;
		const float feather = (hasSpine1 || hasFourBone) ? std::clamp(a_featherWeight, 0.0f, 0.50f) : 0.0f;

		if ((!hasSpine1 && !hasFourBone) || feather <= 1e-4f) {
			// Exact 1-bone compensation on C_Spine: qComGasp * qSp0New == qComVan * qSp0Van.
			float qSp0New[4];
			Math::QuatMul(invComGasp, qSp0ActorVan, qSp0New);
			Math::QuatNormalize(qSp0New);
			for (int k = 0; k < 4; ++k) {
				a_ioDisplayedPose[sp0Idx].rot[k] = qSp0New[k];
			}
			const int passthrough[] = { a_waist.spine1, a_waist.spine2, a_waist.chest };
			for (int idx : passthrough) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < n) {
					for (int k = 0; k < 4; ++k) {
						a_ioDisplayedPose[static_cast<std::size_t>(idx)].rot[k] =
							a_liveVanillaPose[static_cast<std::size_t>(idx)].rot[k];
					}
				}
			}
			return;
		}

		// Compute total actor-space pelvis Z-twist (combining OffsetRootBone COM yaw + baked C_Hips twist)
		// relative to Starfield's live vanilla pelvis so twist distributes monotonically up the spine.
		auto signedTwistZUnit = [](const float a_q[4], const float a_r[4]) noexcept {
			// Only the z and w components of (a_q * inv(a_r)) are needed for Z twist!
			const float dz = a_q[2] * a_r[3] - a_q[3] * a_r[2] - a_q[0] * a_r[1] + a_q[1] * a_r[0];
			const float dw = a_q[3] * a_r[3] + a_q[0] * a_r[0] + a_q[1] * a_r[1] + a_q[2] * a_r[2];
			const float wAbs = (dw >= 0.0f) ? dw : -dw;
			const float zSigned = (dw >= 0.0f) ? dz : -dz;
			return 2.0f * std::atan2(zSigned, wAbs);
		};
		float hipsDeltaZ = 0.0f;
		bool hasHipsTwist = false;
		if (a_waist.hips >= 0 && static_cast<std::size_t>(a_waist.hips) < n) {
			const auto hipsIdx = static_cast<std::size_t>(a_waist.hips);
			float qHipsVan[4]{
				a_liveVanillaPose[hipsIdx].rot[0],
				a_liveVanillaPose[hipsIdx].rot[1],
				a_liveVanillaPose[hipsIdx].rot[2],
				a_liveVanillaPose[hipsIdx].rot[3],
			};
			float qHipsGasp[4]{
				a_ioDisplayedPose[hipsIdx].rot[0],
				a_ioDisplayedPose[hipsIdx].rot[1],
				a_ioDisplayedPose[hipsIdx].rot[2],
				a_ioDisplayedPose[hipsIdx].rot[3],
			};
			Math::QuatNormalize(qHipsVan);
			Math::QuatNormalize(qHipsGasp);
			float qHipsActorVan[4], qHipsActorGasp[4];
			Math::QuatMul(qComVan, qHipsVan, qHipsActorVan);
			Math::QuatMul(qComGasp, qHipsGasp, qHipsActorGasp);
			hipsDeltaZ = signedTwistZUnit(qHipsActorGasp, qHipsActorVan);
			hasHipsTwist = true;
		} else {
			hipsDeltaZ = signedTwistZUnit(qComGasp, qComVan);
		}

		// Full 4-bone anatomical spine bridge (C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest, 17.0 cm):
		// Spreads pelvis-to-aim Z-twist in 4 equal 25% quartiles (75% -> 50% -> 25% -> 0%), cutting
		// per-vertebra spacesuit/skin shear by ~2.5x vs a 2-bone waist while preserving exact 0.000 deg
		// orientation at C_Chest (where Clavicles, Arms, Weapon, DirectAt, and Head attach!).
		if (hasFourBone) {
			const auto sp1Idx = static_cast<std::size_t>(a_waist.spine1);
			const auto sp2Idx = static_cast<std::size_t>(a_waist.spine2);
			const auto chIdx = static_cast<std::size_t>(a_waist.chest);
			float qSp1Van[4]{ a_liveVanillaPose[sp1Idx].rot[0], a_liveVanillaPose[sp1Idx].rot[1], a_liveVanillaPose[sp1Idx].rot[2], a_liveVanillaPose[sp1Idx].rot[3] };
			float qSp2Van[4]{ a_liveVanillaPose[sp2Idx].rot[0], a_liveVanillaPose[sp2Idx].rot[1], a_liveVanillaPose[sp2Idx].rot[2], a_liveVanillaPose[sp2Idx].rot[3] };
			float qChVan[4]{ a_liveVanillaPose[chIdx].rot[0], a_liveVanillaPose[chIdx].rot[1], a_liveVanillaPose[chIdx].rot[2], a_liveVanillaPose[chIdx].rot[3] };
			Math::QuatNormalize(qSp1Van);
			Math::QuatNormalize(qSp2Van);
			Math::QuatNormalize(qChVan);

			float qSp1ActorVan[4], qSp2ActorVan[4], qChActorVan[4];
			Math::QuatMul(qSp0ActorVan, qSp1Van, qSp1ActorVan);
			Math::QuatMul(qSp1ActorVan, qSp2Van, qSp2ActorVan);
			Math::QuatMul(qSp2ActorVan, qChVan, qChActorVan);

			// Exact zero-trig swing-twist decomposition of qComDelta = qComGasp * inv(qComVan):
			// qUnYaw = (0, 0, -dz/r, dw/r) strips Z-twist identically (qComTilt.z == 0), so
			// slerp(a_vanActor, qComTilt * a_vanActor, w) == (qComTilt^w) * a_vanActor with
			// identically zero Z-twist (curZ == 0) by quaternion group right-invariance!
			float qComDelta[4];
			const float invComVan[4]{ -qComVan[0], -qComVan[1], -qComVan[2], qComVan[3] };
			Math::QuatMul(qComGasp, invComVan, qComDelta);
			if (qComDelta[3] < 0.0f) {
				qComDelta[0] = -qComDelta[0];
				qComDelta[1] = -qComDelta[1];
				qComDelta[2] = -qComDelta[2];
				qComDelta[3] = -qComDelta[3];
			}
			const float dz = qComDelta[2];
			const float dw = qComDelta[3];
			const float r = std::sqrt(dz * dz + dw * dw);
			float tx = qComDelta[0];
			float ty = qComDelta[1];
			float tw = 0.0f;
			if (r > 1e-6f) {
				const float invR = 1.0f / r;
				const float cz = dw * invR;
				const float sz = -dz * invR;
				tx = cz * qComDelta[0] - sz * qComDelta[1];
				ty = cz * qComDelta[1] + sz * qComDelta[0];
				tw = r;
			}
			const float tiltSinHalf = std::sqrt(tx * tx + ty * ty);
			float tiltAxisX = 0.0f;
			float tiltAxisY = 0.0f;
			float tiltHalfAngle = 0.0f;
			if (tiltSinHalf > 1e-6f) {
				const float invS = 1.0f / tiltSinHalf;
				tiltAxisX = tx * invS;
				tiltAxisY = ty * invS;
				tiltHalfAngle = std::atan2(tiltSinHalf, tw);
			}

			auto buildDelta = [&](float a_tiltW, float a_yawFrac, float a_maxYawRad, float a_outDelta[4]) noexcept {
				const float wantZ = std::clamp(hipsDeltaZ * a_yawFrac, -a_maxYawRad, a_maxYawRad);
				const float halfZ = 0.5f * wantZ;
				const float sz = std::sin(halfZ);
				const float cz = std::cos(halfZ);
				if (tiltHalfAngle > 1e-6f && a_tiltW > 1e-6f) {
					const float th = tiltHalfAngle * a_tiltW;
					const float st = std::sin(th);
					const float ct = std::cos(th);
					const float ax = tiltAxisX * st;
					const float ay = tiltAxisY * st;
					// (0, 0, sz, cz) * (ax, ay, 0, ct)
					a_outDelta[0] = cz * ax - sz * ay;
					a_outDelta[1] = cz * ay + sz * ax;
					a_outDelta[2] = sz * ct;
					a_outDelta[3] = cz * ct;
				} else {
					a_outDelta[0] = 0.0f;
					a_outDelta[1] = 0.0f;
					a_outDelta[2] = sz;
					a_outDelta[3] = cz;
				}
			};

			float qDelta0[4], qDelta1[4], qDelta2[4];
			buildDelta(feather * 0.85f, 0.75f, 0.70f, qDelta0);
			buildDelta(feather * 0.45f, 0.50f, 0.48f, qDelta1);
			buildDelta(feather * 0.15f, 0.25f, 0.25f, qDelta2);

			float qSp0Tgt[4], qSp1Tgt[4], qSp2Tgt[4];
			Math::QuatMul(qDelta0, qSp0ActorVan, qSp0Tgt);
			Math::QuatMul(qDelta1, qSp1ActorVan, qSp1Tgt);
			Math::QuatMul(qDelta2, qSp2ActorVan, qSp2Tgt);

			auto writeLocal = [&](std::size_t a_dstIdx, const float a_parentActor[4], const float a_childActor[4]) noexcept {
				const float invP[4]{ -a_parentActor[0], -a_parentActor[1], -a_parentActor[2], a_parentActor[3] };
				float qLoc[4];
				Math::QuatMul(invP, a_childActor, qLoc);
				Math::QuatNormalize(qLoc);
				for (int k = 0; k < 4; ++k) a_ioDisplayedPose[a_dstIdx].rot[k] = qLoc[k];
			};

			writeLocal(sp0Idx, qComGasp, qSp0Tgt);
			writeLocal(sp1Idx, qSp0Tgt, qSp1Tgt);
			writeLocal(sp2Idx, qSp1Tgt, qSp2Tgt);
			writeLocal(chIdx, qSp2Tgt, qChActorVan);  // Exact 0.000 deg aim preservation at C_Chest!

			// If outfit/rig binds C_Waist (direct sibling of C_Spine under COM), align it cleanly with C_Spine
			// reusing qDelta0 directly (identical feather & yaw fraction, zero extra trig).
			if (a_waist.waist >= 0 && static_cast<std::size_t>(a_waist.waist) < n) {
				const auto wIdx = static_cast<std::size_t>(a_waist.waist);
				float qWVan[4]{ a_liveVanillaPose[wIdx].rot[0], a_liveVanillaPose[wIdx].rot[1], a_liveVanillaPose[wIdx].rot[2], a_liveVanillaPose[wIdx].rot[3] };
				Math::QuatNormalize(qWVan);
				float qWActorVan[4], qWTgt[4];
				Math::QuatMul(qComVan, qWVan, qWActorVan);
				Math::QuatMul(qDelta0, qWActorVan, qWTgt);
				writeLocal(wIdx, qComGasp, qWTgt);
			}
			return;
		}

		const auto sp1Idx = static_cast<std::size_t>(a_waist.spine1);
		float qSp1Van[4]{
			a_liveVanillaPose[sp1Idx].rot[0],
			a_liveVanillaPose[sp1Idx].rot[1],
			a_liveVanillaPose[sp1Idx].rot[2],
			a_liveVanillaPose[sp1Idx].rot[3],
		};
		Math::QuatNormalize(qSp1Van);

		// Vanilla actor-space orientation of C_Spine1: Q_sp1_van = Q_sp0_van * qSp1Van.
		float qSp1ActorVan[4];
		Math::QuatMul(qSp0ActorVan, qSp1Van, qSp1ActorVan);
		Math::QuatNormalize(qSp1ActorVan);

		// 2-bone fallback (C_Spine + C_Spine1): preserves exact Q_sp1_van when C_Spine2/C_Chest are absent.
		float qSp0Follow[4];
		Math::QuatMul(qComGasp, qSp0Van, qSp0Follow);
		Math::QuatNormalize(qSp0Follow);

		float qSp0ActorTarget[4];
		Math::QuatSlerp(qSp0ActorVan, qSp0Follow, feather, qSp0ActorTarget);
		Math::QuatNormalize(qSp0ActorTarget);

		if (hasHipsTwist) {
			const float sp0CurrentZ = SignedTwistZRad(qSp0ActorTarget, qSp0ActorVan);
			const float desiredSp0Z = std::clamp(hipsDeltaZ * 0.40f, -0.44f, 0.44f);
			const float corrYawZ = desiredSp0Z - sp0CurrentZ;
			if (std::abs(corrYawZ) > 1e-4f) {
				float qTwist[4], qFeathered[4];
				Math::QuatYawZ(corrYawZ, qTwist);
				Math::QuatMul(qTwist, qSp0ActorTarget, qFeathered);
				Math::QuatNormalize(qFeathered);
				for (int k = 0; k < 4; ++k) {
					qSp0ActorTarget[k] = qFeathered[k];
				}
			}
		}

		float qSp0New[4];
		Math::QuatMul(invComGasp, qSp0ActorTarget, qSp0New);
		Math::QuatNormalize(qSp0New);

		const float invSp0Target[4]{
			-qSp0ActorTarget[0], -qSp0ActorTarget[1], -qSp0ActorTarget[2], qSp0ActorTarget[3]
		};
		float qSp1New[4];
		Math::QuatMul(invSp0Target, qSp1ActorVan, qSp1New);
		Math::QuatNormalize(qSp1New);

		for (int k = 0; k < 4; ++k) {
			a_ioDisplayedPose[sp0Idx].rot[k] = qSp0New[k];
			a_ioDisplayedPose[sp1Idx].rot[k] = qSp1New[k];
		}
	}

	// Smoothly blends upper-body bones + waist bridge in BOTH directions without disturbing
	// lower-body motion matching or Foot-Lock IK:
	//   - Start()         : releases outgoing Holstered Full-Body pose -> live Starfield upper-body
	//                       animation (weapon draw, Starborn Power cast, AnimObject) over ~90-120ms.
	//   - StartReacquire(): blends outgoing live Starfield upper-body pose -> incoming GASP Full-Body
	//                       pose when a Starborn Power cast, AnimObject, or upper-body lease finishes.
	class UpperBodyReleaseBlender
	{
	public:
		enum class Mode : std::uint8_t
		{
			kInactive = 0u,
			kReleaseToVanilla = 1u,
			kReacquireToLocomotion = 2u,
		};

		void Reset() noexcept
		{
			_mode = Mode::kInactive;
			_elapsed = 0.0f;
			_duration = 0.12f;
		}

		void Start(const std::vector<Math::PoseJoint>& a_outgoingFullPose, float a_durationSec = 0.12f)
		{
			_srcPose = a_outgoingFullPose;
			_elapsed = 0.0f;
			_duration = std::clamp(a_durationSec, 0.04f, 0.35f);
			_mode = _srcPose.empty() ? Mode::kInactive : Mode::kReleaseToVanilla;
		}

		void StartReacquire(const std::vector<Math::PoseJoint>& a_outgoingVanillaPose, float a_durationSec = 0.16f)
		{
			_srcPose = a_outgoingVanillaPose;
			_elapsed = 0.0f;
			_duration = std::clamp(a_durationSec, 0.04f, 0.35f);
			_mode = _srcPose.empty() ? Mode::kInactive : Mode::kReacquireToLocomotion;
		}

		[[nodiscard]] bool IsActive() const noexcept { return _mode != Mode::kInactive; }
		[[nodiscard]] bool IsReleasing() const noexcept { return _mode == Mode::kReleaseToVanilla; }
		[[nodiscard]] bool IsReacquiring() const noexcept { return _mode == Mode::kReacquireToLocomotion; }

		// Advances release timer (GASP -> live vanilla) and writes smoothly blended upper-body joints
		// AND waist bridge joints (toward their already-computed preserved rotations) into `a_ioDisplayedPose`.
		// Returns true while upper-body bones must still be stamped this frame.
		bool UpdateAndBlend(
			const std::vector<Math::PoseJoint>& a_liveVanillaPose,
			const std::vector<std::uint16_t>&   a_upperOzzIndices,
			const WaistBridgeIndices&           a_waist,
			float                               a_dt,
			std::vector<Math::PoseJoint>&       a_ioDisplayedPose) noexcept
		{
			if (_mode != Mode::kReleaseToVanilla) {
				return false;
			}
			const std::size_t n = a_ioDisplayedPose.size();
			if (_srcPose.size() != n || a_liveVanillaPose.size() != n) {
				Reset();
				return false;
			}
			_elapsed += std::clamp(a_dt, 0.0f, 0.1f);
			const float u = std::clamp(_elapsed / std::max(0.01f, _duration), 0.0f, 1.0f);
			if (u >= 0.9999f) {
				for (std::uint16_t idx : a_upperOzzIndices) {
					if (idx < n) {
						a_ioDisplayedPose[idx] = a_liveVanillaPose[idx];
					}
				}
				_mode = Mode::kInactive;
				return false;
			}
			const float alpha = Math::QuinticSmoothstep(u);
			for (std::uint16_t idx : a_upperOzzIndices) {
				if (idx >= n) continue;
				Math::QuatSlerp(_srcPose[idx].rot, a_liveVanillaPose[idx].rot, alpha, a_ioDisplayedPose[idx].rot);
			}
			const int bridgeIdx[] = { a_waist.spine0, a_waist.spine1, a_waist.spine2, a_waist.chest, a_waist.waist };
			for (int bi : bridgeIdx) {
				if (bi >= 0 && static_cast<std::size_t>(bi) < n) {
					const auto si = static_cast<std::size_t>(bi);
					Math::QuatSlerp(_srcPose[si].rot, a_ioDisplayedPose[si].rot, alpha, a_ioDisplayedPose[si].rot);
				}
			}
			return true;
		}

		// Advances reacquire timer (live vanilla -> GASP full-body) and slerps upper-body + waist bridge
		// joints from `_srcPose` into `a_ioDisplayedPose` while leaving lower-body legs & Foot-Lock IK untouched.
		// Returns true while the blend is still active.
		bool UpdateReacquire(
			const std::vector<std::uint16_t>& a_upperOzzIndices,
			const WaistBridgeIndices&         a_waist,
			float                             a_dt,
			std::vector<Math::PoseJoint>&     a_ioDisplayedPose) noexcept
		{
			if (_mode != Mode::kReacquireToLocomotion) {
				return false;
			}
			const std::size_t n = a_ioDisplayedPose.size();
			if (_srcPose.size() != n) {
				Reset();
				return false;
			}
			_elapsed += std::clamp(a_dt, 0.0f, 0.1f);
			const float u = std::clamp(_elapsed / std::max(0.01f, _duration), 0.0f, 1.0f);
			if (u >= 0.9999f) {
				_mode = Mode::kInactive;
				return false;
			}
			const float alpha = Math::QuinticSmoothstep(u);
			for (std::uint16_t idx : a_upperOzzIndices) {
				if (idx >= n) continue;
				Math::QuatSlerp(_srcPose[idx].rot, a_ioDisplayedPose[idx].rot, alpha, a_ioDisplayedPose[idx].rot);
			}
			const int bridgeIdx[] = { a_waist.spine0, a_waist.spine1, a_waist.spine2, a_waist.chest, a_waist.waist };
			for (int bi : bridgeIdx) {
				if (bi >= 0 && static_cast<std::size_t>(bi) < n) {
					const auto si = static_cast<std::size_t>(bi);
					Math::QuatSlerp(_srcPose[si].rot, a_ioDisplayedPose[si].rot, alpha, a_ioDisplayedPose[si].rot);
				}
			}
			return true;
		}

	private:
		std::vector<Math::PoseJoint> _srcPose;
		float                        _elapsed = 0.0f;
		float                        _duration = 0.12f;
		Mode                         _mode = Mode::kInactive;
	};
}
