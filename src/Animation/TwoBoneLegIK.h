#pragma once

// Analytical 2-bone leg IK, actor-local leg FK, toe pitch articulation, and
// combat crouch COM height lift. Pose joints use actor-local coordinates (+Z up)
// and xyzw quaternions.

#include "Matching/Inertializer.h"
#include "Telemetry/RigMath.h"

#include <array>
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
	LegFkSnapshot ComputeLegFk(
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          chain) noexcept;

	// The chain hangs from this joint in actor space, not from the COM.
	LegFkSnapshot ComputeLegFk(
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          chain,
		const Matching::InertialPoseJoint&              parent) noexcept;

	// Share the COM-to-hips transform only within this exact pose.
	[[nodiscard]] std::array<LegFkSnapshot, 2> ComputeLegPairFk(
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          left,
		const LegChainIndices&                          right) noexcept;

	// Pose history needs positions before warping, without IK lengths or ankle rotations.
	struct FootPositions
	{
		RigMath::Vec3 hips;
		RigMath::Vec3 left;
		RigMath::Vec3 right;
		RigMath::Vec3 hipAxis;  // From the left thigh to the right one.
	};

	[[nodiscard]] FootPositions ComputeFootPositions(
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          left,
		const LegChainIndices&                          right) noexcept;

	// The pitch test and the bend use the same unmodified toe orientation.
	struct ToeOrientation
	{
		float rotation[4];
		RigMath::Vec3 forward;

		ToeOrientation(const float foot[4], const float toe[4]) noexcept
		{
			Math::QuatMul(foot, toe, rotation);
			forward = RigMath::Normalize(
				RigMath::QuatRotate(rotation, { 1.0f, 0.0f, 0.0f }), { 0.0f, 1.0f, 0.0f });
		}

		bool Bend(float toe[4], const float foot[4], const RigMath::Vec3& normal,
		          float bendRad, RigMath::Vec3* cachedHinge) const noexcept;
	};

	// Applies an actor-space toe pitch bend (rad, + = dorsiflex/toes up toward surface normal,
	// - = plantarflex/toes down) onto chain.toe around Cross(toeFwd, surfaceNormal).
	bool ApplyToeBendActorSpace(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const float                               footWRot[4],
		const RigMath::Vec3&                      surfaceNormalLocal,
		float                                     bendRad,
		RigMath::Vec3*                            ioCachedHingeFootLocal = nullptr) noexcept;

	// Exact analytical 2-bone leg IK solver. Modifies Thigh, Calf, and Foot local rotations
	// in ioPose so the ankle lands on targetAnkleLocal (clamped to anatomical reach)
	// while preserving the animated knee bend plane and applying optional terrain slope ankle tilt.
	bool SolveTwoBoneLeg(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const RigMath::Vec3&                      targetAnkleLocal,
		const float                               ankleTiltLocalQ[4] = nullptr,
		const LegFkSnapshot*                      preFk = nullptr,
		RigMath::Vec3*                            outFootPos = nullptr,
		float                                     outFootRot[4] = nullptr) noexcept;

	// Raises or lowers the hips and bends both legs so the feet stay where they are.
	void MoveHipsOverFeet(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		float                                     offsetZ) noexcept;

	// Raises a deep kneeling crouch lower-body COM smoothly up to match Starfield's crouched
	// weapon-drawn upper-body COM height (~0.72..0.82 m) while re-solving both legs via 2-bone IK
	// back to their exact original floor-planted ankle positions.
	float ApplyCombatCrouchComHeightLift(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		float                                     liveComZ,
		float                                     blendWeight = 1.0f) noexcept;
}
