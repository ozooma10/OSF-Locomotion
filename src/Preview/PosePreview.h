#pragma once

// Animates the character on the body preview page. The clips, leans, posture, arm clearance and foot
// contacts are the ones used in play, driven along a scripted path instead of by the player.

#include "Animation/ArmClearance.h"
#include "Animation/BodyDynamics.h"
#include "Animation/FootLockIK.h"
#include "Animation/LeanAndLook.h"
#include "Animation/ResolvedBank.h"
#include "Animation/VanillaIdle.h"
#include "Preview/BodyControls.h"
#include "Telemetry/RigMath.h"

#include <ozz/animation/runtime/sampling_job.h>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Preview
{
	// Shared by every preview and never changed after startup.
	struct PreviewMotionSet
	{
		const Animation::ResolvedBank*             bank = nullptr;
		const Animation::AdditiveLeanLibrary*      leans = nullptr;
		const Animation::AdditiveAimOffsetLibrary* aimOffset = nullptr;

		bool operator==(const PreviewMotionSet&) const = default;
	};

	// Where the character's own skeleton places a bone on its parent.
	struct BoneOffset
	{
		std::uint16_t joint;
		float         pos[3];
	};

	struct Character
	{
		bool                                            female = false;
		bool                                            spacesuit = false;
		float                                           bulk = 0.0f;
		std::span<const BoneOffset>                     skeleton;
		const std::vector<Matching::InertialPoseJoint>* vanillaPose = nullptr;  // what Starfield animates, if known
	};

	class PosePreview
	{
	public:
		using Pose = std::vector<Matching::InertialPoseJoint>;

		// Changing clips keeps the character moving. False if the bank lacks a needed clip.
		[[nodiscard]] bool Use(const PreviewMotionSet& set);

		// Starts over from a standing pose.
		void Restart() noexcept;

		[[nodiscard]] const Pose& Update(Motion motion, const Config::FeelProfile& feel, const Character& character,
			float deltaTime);

		// Index of a lowercase bone name, or -1.
		[[nodiscard]] int FindJoint(const std::string& lowerName) const noexcept;
		[[nodiscard]] int RootJoint() const noexcept { return m_leftLeg.com; }
		[[nodiscard]] std::size_t JointCount() const noexcept { return m_pose.size(); }

	private:
		enum Gait : std::uint8_t { kIdle, kWalk, kJog, kSprint, kGaitCount };

		struct Loop
		{
			const ozz::animation::Animation* animation = nullptr;
			const Matching::ClipEntry*       clip = nullptr;
			float                            speed = 0.0f;
			float                            plantSec = 0.0f;   // first left footfall
			float                            strideSec = 1.0f;  // left footfall to left footfall
			int                              strides = 1;
		};

		struct Course
		{
			float speed = 0.0f;
			float yawRate = 0.0f;
			float lookYaw = 0.0f;
			float lookPitch = 0.0f;
			float slope = 0.0f;
		};

		[[nodiscard]] static Course Plan(Motion motion, const std::array<Loop, kGaitCount>& loops, float timeSec) noexcept;
		[[nodiscard]] float ClipTime(const Loop& loop, float aheadSec = 0.0f) const noexcept;
		void BindSkeleton(const Animation::ClipLibrary& clips);
		void Sample(const Loop& loop, float weight, float& ioTotal);
		void FitSkeleton(std::span<const BoneOffset> skeleton) noexcept;

		PreviewMotionSet             m_set{};
		std::array<Loop, kGaitCount> m_loops{};

		std::unordered_map<std::string, int> m_joints;
		Animation::LegChainIndices           m_leftLeg{};
		Animation::LegChainIndices           m_rightLeg{};
		Animation::UpperBodyChainIndices     m_torso{};
		Animation::GroundedBodyChainIndices  m_groundedTorso{};
		Animation::ArmClearanceChainIndices  m_arms{};
		float                                m_restLegSpan = 0.0f;

		ozz::animation::SamplingJob::Context    m_sampling;
		std::vector<ozz::math::SoaTransform>    m_soa;
		Pose                                    m_sampled;
		Pose                                    m_pose;

		Animation::VanillaIdle                    m_vanillaIdle;
		Animation::AdditiveLeanAndLookController  m_leanAndLook;
		Animation::GroundedBodyDynamicsController m_groundedDynamics;
		Animation::ArmClearanceController         m_armClearance;
		Animation::FootLockController             m_footLock;

		Motion        m_motion = Motion::kStand;
		float         m_motionSec = 0.0f;
		float         m_idleSec = 0.0f;
		float         m_strideCount = 0.0f;
		float         m_speed = 0.0f;
		float         m_headingRad = 0.0f;
		RigMath::Vec3 m_position{};
	};
}
