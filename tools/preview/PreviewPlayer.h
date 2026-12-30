#pragma once

// A player as the game shows them on open ground: the simulated body, everything the mod puts on its pose, and
// with a weapon file the arms that Starfield poses. The driver does the same in LocomotionDriver.cpp and
// PoseWarpingPass.cpp.

#include "OfflineBody.h"
#include "StarfieldWeapon.h"

#include "Animation/ArmHandOver.h"
#include "Animation/ChestFacing.h"
#include "Animation/CrouchLift.h"
#include "Animation/HipBounce.h"
#include "Animation/LocomotionPack.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/TorsoLean.h"
#include "Animation/WeaponCarry.h"
#include "Animation/WeaponWeight.h"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Offline
{
	enum InputFlags : std::uint32_t
	{
		kSprint = 1,
		kWalk = 2,
		kCrouch = 4,
		kJump = 8,
		kWeaponOut = 16,
		kWeaponRaised = 32,  // Keeps the weapon up, as in a fight.
		kWeaponAimed = 64,   // Blades and fists block.
	};

	struct Input
	{
		float         dt;
		float         moveX, moveY;
		float         cameraYaw, cameraPitch;
		std::uint32_t flags;
	};
	static_assert(sizeof(Input) == 24);

	enum FrameFlags : std::uint32_t
	{
		kSwitchedClip = 1,
		kAirborne = 2,
		kWeaponShown = 4,
		kStarfieldArms = 8,
	};

	struct Frame
	{
		float         timeSec;
		float         x, y, z;
		float         heading, visualHeading;
		float         speed;
		float         clipFrame, playRate;
		float         contactL, contactR;
		float         lockL, lockR;
		std::int32_t  clip;    // Those of the combat bank follow the holstered ones.
		std::uint32_t reason;  // SwitchReason
		std::uint32_t flags;
	};
	static_assert(sizeof(Frame) == 64);

	struct JointPose
	{
		float rot[4];
		float pos[3];
	};
	static_assert(sizeof(JointPose) == 28);

	struct PlayerAssets
	{
		Animation::LocomotionPack pack;
		Animation::ResolvedBank   holstered;
		Animation::ResolvedBank   combat;
		StarfieldClips            weapon;
		ArmedRun                  armedRun;
		bool                      hasWeapon = false;
		bool                      female = false;
		Hills                     hills{};
	};

	class PreviewPlayer
	{
	public:
		explicit PreviewPlayer(const PlayerAssets& assets);

		// Advances the player and appends a Frame and the actor-space pose of every joint. The weapon comes last.
		void Step(const Input& in, std::vector<char>& out);

	private:
		[[nodiscard]] Animation::BankMode UseWeapon(const Input& in, BodyInput& body);
		void SwitchBank(Animation::BankMode next);
		[[nodiscard]] GroundedPose Place(const Input& in);
		void ClampPelvis();
		void LeanWithSlope(float dt);
		void PlaceArms(float dt);
		void ShowStarfieldArms();
		[[nodiscard]] Math::PoseJoint WeaponInHand() const;
		// Blades swing with our arms. Pistols and heavy weapons are held still, in one hand and in both.
		[[nodiscard]] bool Carried() const noexcept { return m_weapon->Grip() == WeaponGrip::kMelee || HeldStill(); }
		[[nodiscard]] bool HeldStill() const noexcept { return m_weapon->Grip() == WeaponGrip::kPistol || HeldInBothHands(); }
		[[nodiscard]] bool HeldInBothHands() const noexcept { return m_weapon->Grip() == WeaponGrip::kHeavy; }
		// The clips pose the arms on screen, or they still differ from Starfield's.
		[[nodiscard]] bool OwnArms() const noexcept { return !m_weapon || m_handOver.OnScreen(); }
		void Append(const GroundedPose& ground, std::vector<char>& out);

		[[nodiscard]] const std::vector<Math::PoseJoint>& StarfieldJoints() const noexcept { return m_weapon->Pose().Joints(); }
		[[nodiscard]] bool WeaponDrawn() const noexcept { return m_weapon && m_weapon->Drawn(); }

		const PlayerAssets&                         m_assets;
		const std::unordered_map<std::string, int>  m_joints;
		const Animation::ArmClearanceChainIndices   m_armChain;
		Animation::UpperBodyChainIndices            m_upperBody{};
		Animation::ArmClearanceController::Config   m_arms{};
		Animation::ArmClearanceController           m_armClearance;
		Animation::AdditiveLeanAndLookController    m_leans;
		Animation::GroundedBodyDynamicsController   m_slopeLean;
		Body                                        m_body;
		std::vector<Math::PoseJoint>                m_shown;
		std::vector<JointPose>                      m_actorPose;
		double                                      m_timeSec = 0.0;
		bool                                        m_jumpHeld = false;

		// With a weapon.
		std::unique_ptr<StarfieldWeapon>               m_weapon;
		std::vector<std::uint8_t>                      m_isLower;
		std::vector<std::uint8_t>                      m_isDriven;
		Matching::PoseHistoryJoints                    m_hipsAndLegs;
		Matching::PoseHistoryJoints                    m_aboveHips;
		Matching::PoseHistory                          m_strides;  // Hips and legs before the feet meet the ground.
		Animation::WaistBridgeIndices                  m_waist{};
		Animation::FootPoseHistory                     m_starfieldFeet{};
		Animation::ArmHandOver                         m_handOver;
		Animation::CrouchLift                          m_crouchLift;
		Animation::HipBounce                           m_hipBounce;
		Animation::WeaponCarry                         m_weaponCarry;
		Animation::WeaponWeight                        m_weaponWeight;
		Animation::TorsoLean                           m_torsoLean;
		Animation::ChestFacing                         m_chestFacing;
		std::vector<Math::PoseJoint>                   m_starfieldPose;  // Turned with our body.
		Animation::WeaponCarry::Joints                 m_carryJoints{};
		Movement::LoweredWeapon360Controller           m_lowered360;
		Movement::InteractionYieldGuard                m_yieldGuard;
		Movement::InteractionYieldGuard::Output        m_yield{};
		bool                                           m_armsBusy = false;
		bool                                           m_fighting = false;
	};
}
