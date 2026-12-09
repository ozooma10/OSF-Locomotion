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
		return a_lower == "c_spine" || a_lower == "c_spine1";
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
		int hips = -1;    // C_Hips (optional: gently feathers pure-Z pelvic strafe yaw into C_Spine)
		int spine0 = -1;  // C_Spine
		int spine1 = -1;  // C_Spine1

		[[nodiscard]] bool HasComAndSpine0() const noexcept
		{
			return com >= 0 && spine0 >= 0;
		}

		[[nodiscard]] bool HasFullTwoBoneWaist() const noexcept
		{
			return com >= 0 && spine0 >= 0 && spine1 >= 0;
		}
	};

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
		const float feather = hasSpine1 ? std::clamp(a_featherWeight, 0.0f, 0.50f) : 0.0f;

		if (!hasSpine1 || feather <= 1e-4f) {
			// Exact 1-bone compensation on C_Spine: qComGasp * qSp0New == qComVan * qSp0Van.
			float qSp0New[4];
			Math::QuatMul(invComGasp, qSp0ActorVan, qSp0New);
			Math::QuatNormalize(qSp0New);
			for (int k = 0; k < 4; ++k) {
				a_ioDisplayedPose[sp0Idx].rot[k] = qSp0New[k];
			}
			if (hasSpine1) {
				const auto sp1Idx = static_cast<std::size_t>(a_waist.spine1);
				for (int k = 0; k < 4; ++k) {
					a_ioDisplayedPose[sp1Idx].rot[k] = a_liveVanillaPose[sp1Idx].rot[k];
				}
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

		// Feathered C_Spine target orientation: blends `feather` fraction toward rigid COM follow,
		// plus bounded pure-Z actor-space C_Hips yaw feathering (+-10 deg max) so diagonal strafe
		// pelvis angles transition smoothly through the belt/waist without pinching skinning.
		// C_Spine1 then absorbs the exact remainder so Q_com_gasp * qSp0New * qSp1New == Q_sp1_van!
		float qSp0Follow[4];
		Math::QuatMul(qComGasp, qSp0Van, qSp0Follow);
		Math::QuatNormalize(qSp0Follow);

		float qSp0ActorTarget[4];
		Math::QuatSlerp(qSp0ActorVan, qSp0Follow, feather, qSp0ActorTarget);
		Math::QuatNormalize(qSp0ActorTarget);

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
			float qHipsActorVan[4], qHipsActorGasp[4], dqActor[4];
			Math::QuatMul(qComVan, qHipsVan, qHipsActorVan);
			Math::QuatMul(qComGasp, qHipsGasp, qHipsActorGasp);
			const float invHipsActorVan[4]{
				-qHipsActorVan[0], -qHipsActorVan[1], -qHipsActorVan[2], qHipsActorVan[3]
			};
			Math::QuatMul(qHipsActorGasp, invHipsActorVan, dqActor);
			// Pure vertical-Z twist component in actor space (never injects pelvic pitch/roll into spine).
			const float hipsYawDeltaZ = 2.0f * std::atan2(dqActor[2], (dqActor[3] >= 0.0f) ? dqActor[3] : -dqActor[3]);
			const float signedTwistZ = (dqActor[3] >= 0.0f) ? hipsYawDeltaZ : -hipsYawDeltaZ;
			const float featherYawZ = std::clamp(signedTwistZ * 0.22f, -0.18f, 0.18f);
			if (std::abs(featherYawZ) > 1e-4f) {
				float qTwist[4], qFeathered[4];
				Math::QuatYawZ(featherYawZ, qTwist);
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

	// Smoothly releases upper-body bones from an outgoing Holstered Full-Body pose back into
	// Starfield's live weapon-draw / combat upper-body animation over ~120ms so drawing a weapon
	// mid-stride has zero 1-frame upper-body pop.
	class UpperBodyReleaseBlender
	{
	public:
		void Reset() noexcept
		{
			_active = false;
			_elapsed = 0.0f;
			_duration = 0.12f;
		}

		void Start(const std::vector<Math::PoseJoint>& a_outgoingFullPose, float a_durationSec = 0.12f)
		{
			_srcPose = a_outgoingFullPose;
			_elapsed = 0.0f;
			_duration = std::clamp(a_durationSec, 0.04f, 0.35f);
			_active = !_srcPose.empty();
		}

		[[nodiscard]] bool IsActive() const noexcept { return _active; }

		// Advances release timer and writes smoothly blended upper-body joints (toward live vanilla)
		// AND waist bridge joints C_Spine/C_Spine1 (toward their already-computed preserved rotations)
		// into `a_ioDisplayedPose`. Returns true while upper-body bones must still be stamped this frame.
		bool UpdateAndBlend(
			const std::vector<Math::PoseJoint>& a_liveVanillaPose,
			const std::vector<std::uint16_t>&   a_upperOzzIndices,
			const WaistBridgeIndices&           a_waist,
			float                               a_dt,
			std::vector<Math::PoseJoint>&       a_ioDisplayedPose) noexcept
		{
			if (!_active) {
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
				_active = false;
				return false;
			}
			const float alpha = Math::QuinticSmoothstep(u);
			for (std::uint16_t idx : a_upperOzzIndices) {
				if (idx >= n) continue;
				Math::QuatSlerp(_srcPose[idx].rot, a_liveVanillaPose[idx].rot, alpha, a_ioDisplayedPose[idx].rot);
			}
			if (a_waist.spine0 >= 0 && static_cast<std::size_t>(a_waist.spine0) < n) {
				const auto s0 = static_cast<std::size_t>(a_waist.spine0);
				Math::QuatSlerp(_srcPose[s0].rot, a_ioDisplayedPose[s0].rot, alpha, a_ioDisplayedPose[s0].rot);
			}
			if (a_waist.spine1 >= 0 && static_cast<std::size_t>(a_waist.spine1) < n) {
				const auto s1 = static_cast<std::size_t>(a_waist.spine1);
				Math::QuatSlerp(_srcPose[s1].rot, a_ioDisplayedPose[s1].rot, alpha, a_ioDisplayedPose[s1].rot);
			}
			return true;
		}

	private:
		std::vector<Math::PoseJoint> _srcPose;
		float                        _elapsed = 0.0f;
		float                        _duration = 0.12f;
		bool                         _active = false;
	};
}
