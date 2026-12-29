#pragma once

// A player on flat ground or a hill without the game: the shipped mover, clip selection, blending and foot
// placement, advanced one input at a time. The movement tests and the preview tool both use it, so
// the tests measure what the preview shows.

#include "Animation/ArmClearance.h"
#include "Animation/BodyDynamics.h"
#include "Animation/GroundContact.h"
#include "Animation/LeanAndLook.h"
#include "Animation/ResolvedBank.h"
#include "Animation/SlopeEstimator.h"
#include "Math/Vec2.h"
#include "Movement/DirectionalMath.h"

#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Offline
{
	// Launch in m/s, pull on the way up and down in m/s^2.
	struct JumpPhysics
	{
		float launch = 6.1f;
		float rise = 9.7f;
		float fall = 14.0f;
	};

	// Stands in for Starfield's character during a jump: 1.92 m high and 1.15 s long at 1 g.
	struct JumpArc
	{
		JumpPhysics physics{};
		bool  inAir = false;
		float height = 0.0f;
		float velocity = 0.0f;

		void Step(bool jump, float floor, float dt) noexcept;
	};

	// Even slopes along the y axis with level ground between them: 4 m level, 8 m up, 4 m level, 8 m down, and again.
	struct Hills
	{
		static constexpr float kLevelM = 4.0f;
		static constexpr float kSlopeM = 8.0f;

		float slopeRad = 0.0f;
		float stepM = 0.0f;  // The height of a step. Without steps the slopes are smooth.

		// The capsule glides over steps.
		[[nodiscard]] float                      HeightAt(float y) const noexcept;
		[[nodiscard]] Animation::TerrainProbeHit Probe(float y) const noexcept;
	};

	// The ground under a player and what the driver knows about it.
	struct Footing
	{
		Hills                     hills{};
		Animation::SlopeEstimator estimator{};
		bool                      hasNormal = false;
		RigMath::Vec3             normal{ 0.0f, 0.0f, 1.0f };
		std::optional<std::array<Math::Vec2, 2>> ownFeet;  // In the world, if neither the clips nor the pins place them.
	};

	// Joints by lower-case name.
	[[nodiscard]] std::unordered_map<std::string, int> JointsByName(const Animation::ClipLibrary& clips);

	// Puts the first frame of the standing clip into the state's target pose.
	[[nodiscard]] bool SampleIdle(Animation::ClipSelectionState& state, const Animation::LocomotionBank& bank, bool crouch);

	// The shipped clip selection on one bank, ready to take over on its first frame.
	[[nodiscard]] std::unique_ptr<Animation::ClipSelectionState> StartSelection(const Animation::ResolvedBank& bank);

	[[nodiscard]] Matching::TrajectoryPredictor::Config TrajectoryFor(const Config::FeelProfile& feel, const Animation::ResolvedBank& bank);
	[[nodiscard]] Matching::PoseHistoryJoints AllJoints(const Animation::ClipLibrary& clips);
	// The legs and the waist, which the mod drives under Starfield's arms.
	[[nodiscard]] std::vector<std::uint16_t> LowerJoints(const Animation::ClipLibrary& clips);
	[[nodiscard]] Animation::ArmClearanceChainIndices ArmChain(const std::unordered_map<std::string, int>& joints, const Animation::ClipLibrary& clips);

	// Lay a sex-specific or universal add-on over the base clips. Sets `female` if the add-on is for women.
	[[nodiscard]] bool ApplyAddon(const std::filesystem::path& path, Animation::ResolvedBank& bank, bool& female, std::string& error);

	struct GroundedPose
	{
		RigMath::Transform                        actorWorld{};
		Animation::FootLockController::Config     footLock{};
		Animation::FootLockController::DebugState ik{};
		float                                     offsetM = 0.0f;
	};

	// Turn and shift the selected pose with the visible body. Returns the shift in metres.
	float PlaceRoot(Animation::ClipSelectionState& state, const Animation::ClipSelectionInput& in,
		const Matching::QueryFeatures& query, const Matching::ClipEntry& clip, const Animation::SampledFrame& sampled, bool suited = false);

	// Put the feet of a placed pose on the ground, as the driver does. It is flat without a footing.
	[[nodiscard]] GroundedPose PlaceFeet(Animation::ClipSelectionState& state, Animation::BrakeTracker& brake,
		const Animation::ClipSelectionInput& in, const Matching::QueryFeatures& query, const Matching::ClipEntry& clip,
		const Animation::SampledFrame& sampled, bool suited = false, Footing* footing = nullptr);

	[[nodiscard]] GroundedPose PlaceOnGround(Animation::ClipSelectionState& state, Animation::BrakeTracker& brake,
		const Animation::ClipSelectionInput& in, const Matching::QueryFeatures& query, const Matching::ClipEntry& clip,
		const Animation::SampledFrame& sampled, bool suited = false);

	struct BodyInput
	{
		double timeSec = 0.0;
		float  dt = 0.0f;
		float  moveX = 0.0f;
		float  moveY = 0.0f;
		float  cameraYaw = 0.0f;
		bool   sprint = false;
		bool   walk = false;
		bool   crouch = false;
		bool   jump = false;
		float  floor = 0.0f;

		// With a weapon out. BankMode decides which clips play.
		bool  strafing = false;  // Travel at Starfield's speed and face the view.
		float nativeSpeedMps = 0.0f;
		bool  hasNativeSpeed = true;  // Else the legs go by the velocity alone.
		bool  drawCarry = false;
		bool  snapAlign = false;
		bool  loweredWeapon = false;
		bool  armsHeld = false;

		// The saber arena plans these itself.
		std::optional<float>                heading;   // Where the body faces after this step.
		std::optional<std::array<float, 2>> velocity;  // Instead of the stick's. Needs a heading.
		// The view has jumped to where the stick points. The body must count as moving at once, because the mod pulls the
		// hips of a standing one after its view.
		bool viewFollowsStick = false;
		// The body may come to rest facing far from the view. PreviewPlayer::ClampPelvis turns the hips then. The limit in the
		// clip selection would throw them round within one frame.
		bool turnsHipsItself = false;
	};

	class Body
	{
	public:
		// The strafe modes need a combat bank.
		Body(const Animation::ResolvedBank& holstered, const Config::FeelProfile& feel, float x = 0.0f, float y = 0.0f, float heading = 0.0f,
			const Animation::ResolvedBank* combat = nullptr);

		// Move the capsule, then choose and blend the clips. False if that gave no pose.
		// The caller may adjust the pose before it places it with the functions above.
		[[nodiscard]] bool Select(const BodyInput& in);

		// The two halves of Select, for a caller that changes the bank mode in between. `starfieldFeet` stand in for the
		// feet on screen on the first frame of a mode.
		void               Move(const BodyInput& in);
		// Something solid pushed the moved body to here, and it loses the speed into that.
		void               PushTo(float toX, float toY);
		[[nodiscard]] bool Choose(const Animation::FootPoseHistory* starfieldFeet = nullptr);

		[[nodiscard]] Animation::BankMode Mode() const noexcept { return selection->activeBankMode; }

		[[nodiscard]] Animation::ClipSelectionInput SelectionInput() const noexcept;
		[[nodiscard]] std::vector<Matching::InertialPoseJoint>& Pose() noexcept { return selection->displayedPose; }
		[[nodiscard]] const Matching::ClipEntry& Clip() const noexcept
		{
			return selection->ActiveBank().Motion().Database().clips[selection->currentClip];
		}

		Config::FeelProfile                            feel;
		const Matching::PoseHistoryJoints              allJoints;
		const Matching::PoseHistoryJoints              lowerJoints;
		std::unique_ptr<Animation::ClipSelectionState> selection;
		Animation::BrakeTracker                        brake;
		Footing                                        footing{};

		// Of the latest frame.
		BodyInput                              input{};
		Movement::SmoothMover::StepOutput      move{};
		Matching::QueryFeatures                query{};
		Animation::SampledFrame                sampled{};
		Animation::AirborneStepResult          airStep{};
		JumpArc                                jump{};
		float                                  gravityG = 1.0f;  // As Starfield reports it. The arc has its own pull.
		float                                  x, y, heading;
		float                                  previousHeading = 0.0f;
		float                                  previousVisualHeading = 0.0f;
		std::int32_t                           previousClip = -1;
		float                                  previousClipTime = 0.0f;
		bool                                   walking = false;
		bool                                   sprinting = false;

	private:
		void Strafe(float mag);

		Movement::SmoothMover                         m_mover;
		Movement::DirectionalMath                     m_airTurn;
		Movement::GaitSpeedResolver                   m_drawnGait;
		Animation::JumpHandoff                        m_handoff{};
		std::uint64_t                                 m_inputChangeNs = 0;
		bool                                          m_started = false;
		bool                                          m_posed = false;
	};
}
