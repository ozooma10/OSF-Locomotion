#pragma once

// A player as the game shows them on open ground: the simulated body, everything the mod puts on its pose, and
// with a weapon file the arms that Starfield poses. The driver does the same in LocomotionDriver.cpp and
// PoseWarpingPass.cpp.

#include "OfflineBody.h"
#include "SaberHips.h"
#include "SaberPose.h"
#include "SaberStep.h"
#include "StarfieldWeapon.h"

#include "Animation/CrouchLift.h"
#include "Animation/HipBounce.h"
#include "Animation/LocomotionPack.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/SaberFootwork.h"
#include "Movement/SaberAssist.h"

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

		// In the saber arena.
		kLightStrike = 128,
		kHeavyStrike = 256,
		kDummiesMove = 512,
		kDummiesGiveWay = 1024,
		// SaberStyle occupies the next six bits.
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
		std::uint32_t flags;  // Also echoes the active saber mode, latched for the current strike.
	};
	static_assert(sizeof(Frame) == 64);

	struct JointPose
	{
		float rot[4];
		float pos[3];
	};
	static_assert(sizeof(JointPose) == 28);

	// Follows the joints in the saber arena.
	struct ArenaFrame
	{
		std::int32_t  strike;   // Of SaberMoves::Strikes, or -1.
		float         strikeSec;
		std::uint32_t touched;  // SaberFight::Touched and Counted.
		std::uint32_t counted;
		float         cameraYaw, cameraPitch;
		std::int32_t  target;   // The dummy that the slash is steered at, or -1.
		struct
		{
			float x, y;
			float sinceHitSec;
			float blowHeading;
		} dummies[SaberFight::kDummies];
	};
	static_assert(sizeof(ArenaFrame) == 28 + 16 * SaberFight::kDummies);

	struct PlayerAssets
	{
		Animation::LocomotionPack pack;
		Animation::ResolvedBank   holstered;
		Animation::ResolvedBank   combat;
		StarfieldClips            weapon;
		SaberMoves                saber;
		ArmedRun                  armedRun;
		JumpPhysics               jump;
		float                     gravityG = 1.0f;
		bool                      hasWeapon = false;
		bool                      female = false;
		Hills                     hills{};
	};

	class PreviewPlayer
	{
	public:
		explicit PreviewPlayer(const PlayerAssets& assets);

		// For the style that shows the plugin.
		struct GameFeel
		{
			Movement::SaberAssist::Feel assist{};
			bool                        steers = true;       // The setting of the plugin.
			bool                        plansSteps = false;  // SaberFootwork instead of the clips.
		};
		// From the next cut on.
		void Tune(const GameFeel& feel) noexcept { m_gameFeel = feel; }

		// Advances the player and appends a Frame and the actor-space pose of every joint. The weapon comes last.
		void Step(const Input& in, std::vector<char>& out);

	private:
		[[nodiscard]] Animation::BankMode UseWeapon(const Input& in, BodyInput& body);
		void Steer(BodyInput& body, bool facesTravel);
		// As the plugin does with SaberAssist: MovementFilterHooks.cpp for the body and TelemetryObserver.cpp for its legs.
		void SteerInGame(BodyInput& body, bool raised);
		// During a light attack of Duelist. The body faces the camera until the slash lets go, so that the next one of a chain
		// finds it turned already.
		[[nodiscard]] bool Aims() const noexcept;
		[[nodiscard]] SaberAim::Look LookAhead(const BodyInput& body) const;
		void SwitchBank(Animation::BankMode next);
		void HandOverArms();
		[[nodiscard]] GroundedPose Place(const Input& in);
		void ClampPelvis();
		void LeanWithSlope(float dt);
		void PlaceArms(float dt);
		void ShowStarfieldArms();
		[[nodiscard]] Math::PoseJoint WeaponInHand() const;
		// Who poses the legs of a steered slash.
		[[nodiscard]] Animation::SaberFootwork::Body BodyNow(float dt) const;
		void TakeLegsBack();
		void ChooseLegs(float dt);
		void PoseLegs(float dt);
		void PlanLegs(float dt);
		void Append(const Input& in, const GroundedPose& ground, std::vector<char>& out);
		[[nodiscard]] ArenaFrame Fight(const Input& in, const Math::PoseJoint& saber);

		[[nodiscard]] const std::vector<Math::PoseJoint>& StarfieldJoints() const noexcept
		{
			return m_saber ? m_saber->pose.Joints() : m_weapon->Pose().Joints();
		}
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
		std::vector<std::uint16_t>                     m_upperJoints;
		Animation::WaistBridgeIndices                  m_waist{};
		Animation::FootPoseHistory                     m_starfieldFeet{};
		Animation::UpperBodyReleaseBlender             m_release;
		Animation::CrouchLift                          m_crouchLift;
		Animation::HipBounce                           m_hipBounce;
		Movement::LoweredWeapon360Controller           m_lowered360;
		Movement::DrawCarry                            m_drawCarry;
		Movement::InteractionYieldGuard                m_yieldGuard;
		Movement::InteractionYieldGuard::Output        m_yield{};
		bool                                           m_easeArms = false;
		bool                                           m_ownArms = true;  // The clips pose the arms on screen.

		struct Saber
		{
			Saber(const PlayerAssets& assets, SaberPose pose, SaberHips hips, const Movement::SmoothMover::Config& mover, Animation::SaberLegs planned)
				: fight(assets.saber)
				, pose(std::move(pose))
				, step(fight, mover)
				, footwork(std::move(planned))
				, aim(fight)
				, hips(std::move(hips))
			{}

			SaberFight             fight;
			SaberPose              pose;
			SaberStep              step;
			SaberStep::Hands       hands{};
			Animation::SaberFootwork footwork;
			Animation::SaberLegs&  legs = footwork.Legs();  // Under a slash that is struck from the ground.
			SaberAim               aim;           // For Duelist, like the next two.
			SaberHips              hips;
			SaberTempo             tempo;
			Strike::Blade          shown{};       // The blade on screen, from the body,
			Point                  hipsAt{};      // and the hips without their lean.
			Vec2                   lean{};
			float                  duels = 0.0f;  // Fades the hips and the grip of Duelist when the style changes.
			SaberStyle             mode{};
			bool                   flies = false; // A heavy move brings its own.
			Movement::SaberAssist     assist;     // For the style that shows the plugin, like the next four.
			const Movement::SaberCut* begins = nullptr;  // Not noticed yet.
			bool                      steersCut = false;
			Config::FeelProfile       feel{};
			GameFeel                  tuned{};
			Matching::Inertializer intoFlight;
			std::vector<Math::PoseJoint> flight;
		};
		std::unique_ptr<Saber> m_saber;
		GameFeel               m_gameFeel{};
	};
}
