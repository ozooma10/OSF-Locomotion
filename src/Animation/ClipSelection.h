#pragma once

// Engine-free clip selection: chooses the clip for this frame, advances the blend
// stack, and produces the blended pose before warping and IK. Everything read from
// the game arrives in ClipSelectionInput. Everything the caller must act on leaves
// in SampledFrame. ClipSelectionPass.cpp connects both to the engine.

#include "Animation/AirborneController.h"
#include "Animation/BlendSampleCache.h"
#include "Animation/BlendStack.h"
#include "Animation/CombatTurnGate.h"
#include "Animation/FootLockIK.h"
#include "Animation/LocomotionBank.h"
#include "Animation/LocomotionGate.h"
#include "Animation/PoseWarping.h"
#include "Animation/TravelFacing.h"
#include "Config/LocomotionConfig.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/RigMath.h"

#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/base/maths/simd_math.h"
#include "ozz/base/maths/soa_transform.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Why the clip changed. Ordered from weakest to strongest: when several apply on one frame,
	// the last one wins.
	enum class SwitchReason : std::uint8_t
	{
		kNone,

		// Free choice: the clip on screen could have kept playing.
		kBetterMatch,
		kGroundSelector,  // The sprint curve or a foot change picked the clip.
		kIdleBreak,
		kAirborne,

		// The clip has to change, but the stride carries on, so planted feet stay planted.
		kSteered,
		kGaitChanged,
		kClipEnded,
		kLanded,
		kLeftGroundSelector,
		kStoppedAtWall,

		// The clip has to change, and planted feet let go. A cancelled turn also changes how the
		// blend starts, so only taking over from vanilla may outrank it.
		kMoveStarted,
		kStopResumed,
		kStopped,
		kReversed,
		kStrafeCut,
		kStanceSettled,
		kIdleInterrupted,
		kStandTurn,
		kStandTurnEnded,
		kStanceChanged,
		kStandTurnReversed,
		kTurnCancelled,
		kEntry,  // Taking over from vanilla.
	};

	[[nodiscard]] constexpr bool ForcesSwitch(SwitchReason reason) noexcept { return reason >= SwitchReason::kSteered; }
	[[nodiscard]] constexpr bool ReleasesFeet(SwitchReason reason) noexcept { return reason >= SwitchReason::kMoveStarted; }

	[[nodiscard]] constexpr const char* ToString(SwitchReason reason) noexcept
	{
		switch (reason) {
		case SwitchReason::kNone: return "none";
		case SwitchReason::kBetterMatch: return "better_match";
		case SwitchReason::kGroundSelector: return "ground_selector";
		case SwitchReason::kIdleBreak: return "idle_break";
		case SwitchReason::kAirborne: return "airborne";
		case SwitchReason::kSteered: return "steered";
		case SwitchReason::kGaitChanged: return "gait_changed";
		case SwitchReason::kClipEnded: return "clip_ended";
		case SwitchReason::kLanded: return "landed";
		case SwitchReason::kLeftGroundSelector: return "left_ground_selector";
		case SwitchReason::kStoppedAtWall: return "stopped_at_wall";
		case SwitchReason::kMoveStarted: return "move_started";
		case SwitchReason::kStopResumed: return "stop_resumed";
		case SwitchReason::kStopped: return "stopped";
		case SwitchReason::kReversed: return "reversed";
		case SwitchReason::kStrafeCut: return "strafe_cut";
		case SwitchReason::kStanceSettled: return "stance_settled";
		case SwitchReason::kIdleInterrupted: return "idle_interrupted";
		case SwitchReason::kStandTurn: return "stand_turn";
		case SwitchReason::kStandTurnEnded: return "stand_turn_ended";
		case SwitchReason::kStanceChanged: return "stance_changed";
		case SwitchReason::kStandTurnReversed: return "stand_turn_reversed";
		case SwitchReason::kTurnCancelled: return "turn_cancelled";
		case SwitchReason::kEntry: return "entry";
		}
		return "unknown";
	}

	enum class DriveMode : std::uint8_t
	{
		kInactive = 0,
		kActive = 1,
		kReleasing = 2,
		kHoldingFurniturePose = 3,  // For one update. The next one decides again.
	};

	// Actor-local foot/hips FK positions and smoothed velocities in unwarped .mmdb feature space.
	struct FootPoseHistory
	{
		bool          valid = false;
		RigMath::Vec3 lFoot{};
		RigMath::Vec3 rFoot{};
		RigMath::Vec3 hips{};
		RigMath::Vec3 hipAxis{};
		RigMath::Vec3 lFootVel{};
		RigMath::Vec3 rFootVel{};
		RigMath::Vec3 hipsVel{};

		void Reset() noexcept { *this = {}; }

		void Update(
			const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices&                          left,
			const LegChainIndices&                          right,
			float                                           velDt) noexcept
		{
			if (!left.Valid() || !right.Valid()) return;
			const auto positions = ComputeFootPositions(pose, left, right);
			if (valid && velDt > 1e-3f && velDt < 0.25f) {
				const float invDt = 1.0f / velDt;
				const auto blendVel = [invDt](RigMath::Vec3& vel, const RigMath::Vec3& cur, const RigMath::Vec3& prev) noexcept {
					const float vx = std::clamp((cur.x - prev.x) * invDt, -8.0f, 8.0f);
					const float vy = std::clamp((cur.y - prev.y) * invDt, -8.0f, 8.0f);
					const float vz = std::clamp((cur.z - prev.z) * invDt, -8.0f, 8.0f);
					vel.x += (vx - vel.x) * 0.70f;
					vel.y += (vy - vel.y) * 0.70f;
					vel.z += (vz - vel.z) * 0.70f;
				};
				blendVel(lFootVel, positions.left, lFoot);
				blendVel(rFootVel, positions.right, rFoot);
				blendVel(hipsVel, positions.hips, hips);
			} else {
				lFootVel = {};
				rFootVel = {};
				hipsVel = {};
			}
			lFoot = positions.left;
			rFoot = positions.right;
			hips = positions.hips;
			hipAxis = positions.hipAxis;
			valid = true;
		}

		void CopyTo(Matching::QueryFeatures& q) const noexcept
		{
			q.lFootLocal[0] = lFoot.x; q.lFootLocal[1] = lFoot.y; q.lFootLocal[2] = lFoot.z;
			q.rFootLocal[0] = rFoot.x; q.rFootLocal[1] = rFoot.y; q.rFootLocal[2] = rFoot.z;
			q.lFootVel[0] = lFootVel.x; q.lFootVel[1] = lFootVel.y; q.lFootVel[2] = lFootVel.z;
			q.rFootVel[0] = rFootVel.x; q.rFootVel[1] = rFootVel.y; q.rFootVel[2] = rFootVel.z;
			q.hipsVel[0] = hipsVel.x; q.hipsVel[1] = hipsVel.y; q.hipsVel[2] = hipsVel.z;
		}
	};

	struct ClipSelectionInput
	{
		const Config::FeelProfile& feelCfg;
		const AirborneStepResult&  airStep;
		double                     nowSec = 0.0;
		float                      deltaTime = 0.0f;
		RigMath::Vec3              capsulePos{};
		float                      headingRad = 0.0f;
		float                      preVisualHeading = 0.0f;
		float                      cameraYawRad = 0.0f;
		float                      moveX = 0.0f;
		float                      moveY = 0.0f;
		float                      moveMag = 0.0f;
		std::uint64_t              lastInputChangeNs = 0;
		bool                       isSneaking = false;
		bool                       effectiveSprint = false;
		bool                       walkMode = false;
		bool                       inReversalPivot = false;
		bool                       combatMode = false;
		bool                       lowerBodyOnly = false;
		bool                       loweredWeapon = false;
		bool                       armsHeld = false;  // Starfield holds the guard, so the idle does not fidget.
		bool                       cameraFreeOrbiting = false;
		bool                       combatSnapAlign = false;
		bool                       wallBlocked = false;
		bool                       wallPlanted = false;  // Hands are planted on a wall within reach.
		bool                       firstPersonPose = false;  // The body turns with ClipSelectionState::travelFacing.
		// Read only when entering from vanilla (DriveMode::kInactive).
		const std::vector<Matching::InertialPoseJoint>* entryPose = nullptr;
		std::optional<float>           entryBlendSec;
		// What an entry blends out of, instead of the pose on screen. After a change of bank this is the pose before it
		// met the ground, because the ground is still there and moves the feet again.
		const Matching::Inertializer*      entryHistory = nullptr;
		const Matching::PoseHistoryJoints* entryJoints = nullptr;  // The joints that blend. Without it all of them.
		// Joints that keep pose history for dead blending.
		const Matching::PoseHistoryJoints* recordJoints = nullptr;
	};

	struct SampledFrame
	{
		float                              clipRootSpeed = 0.0f;
		float                              effectiveRootSpeed = 0.0f;
		float                              effectiveYawRateCcw = 0.0f;
		float                              contactL = 0.0f;
		float                              contactR = 0.0f;
		float                              enableWarping = 0.0f;
		float                              disableAdditiveLeans = 0.0f;
		float                              offsetRootCw = 0.0f;
		TurnTravel                         turnTravel{};
		float                              postVisualHeading = 0.0f;
		float                              orientWarpCw = 0.0f;
		float                              desiredWorldYaw = 0.0f;
		float                              entryBlendSec = 0.0f;  // Meaningful only while entering.
		bool                               effectiveReversal = false;
		bool                               hasMoveInput = false;
		bool                               entering = false;
		bool                               combatFreeOrbit = false;
		SwitchReason                       switchReason = SwitchReason::kNone;  // kNone while the same clip plays on.
		Matching::TurnPhaseMatcher::Output turnMatch{};
		Movement::RootMotionDrive          rootMotion{};  // kNone releases the mover from clip root motion.

		[[nodiscard]] bool SwitchedClip() const noexcept { return switchReason != SwitchReason::kNone; }
	};

	// State that clip selection advances from frame to frame. The driver extends it
	// with engine bindings and the warping and IK controllers.
	struct ClipSelectionState
	{
		LocomotionBank holsteredBank;
		LocomotionBank combatBank;
		BankMode       activeBankMode = BankMode::kNone;
		DriveMode      mode = DriveMode::kInactive;

		[[nodiscard]] LocomotionBank& ActiveBank() noexcept
		{
			return (IsStrafeBankMode(activeBankMode) && combatBank.loaded)
				? combatBank
				: holsteredBank;
		}

		[[nodiscard]] const LocomotionBank& ActiveBank() const noexcept
		{
			return (IsStrafeBankMode(activeBankMode) && combatBank.loaded)
				? combatBank
				: holsteredBank;
		}

		// Bound once per skeleton by BindSkeleton.
		std::uint16_t                      comOzzIndex = UINT16_MAX;
		LegChainIndices                    leftLegChain{};
		LegChainIndices                    rightLegChain{};
		SpineChainIndices                  spineChain{};
		std::vector<ozz::math::SimdFloat4> ozzBlendTierFactor;  // SIMD (0.0, 0.5, 1.0) per 4 joints

		// Per-slot ozz sampling contexts & SoA scratch (prevents keyframe cursor cache thrashing
		// during crossfades and blends active BlendStack slots in SIMD SoA before unpacking).
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> samplingCtxs;
		BlendSampleCache                                                        sampleCache;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> slotSoa;
		std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots>   slotJointWeights;
		std::vector<ozz::math::SoaTransform>                                    blendedSoa;
		std::vector<Matching::InertialPoseJoint>                                targetPose;
		std::vector<Matching::InertialPoseJoint>                                displayedPose;

		Matching::TrajectoryPredictor trajectory;
		Matching::TurnPhaseMatcher    turnPhase;
		Matching::StopRotation        stopRotation;
		Matching::IdleBreakScheduler  idleBreak;
		BlendStack                    blendStack;
		Matching::Inertializer        inertializer;       // post-warp vanilla <-> GASP entry/release Dead-Blending
		Matching::Inertializer        stackInertializer;  // pre-warp BlendStack slot-eviction Dead-Blending
		OffsetRootBoneController      offsetRoot;
		TravelFacing                  travelFacing;
		FootLockController            footLock;
		FootPoseHistory               poseHistory{};

		std::int32_t  currentClip = -1;
		float         localTimeSec = 0.0f;
		float         playRate = 1.0f;
		double        lastSearchSec = -1.0;
		double        lastSwitchSec = -1.0;
		std::uint64_t lastInputChangeNs = 0;

		double zeroInputSinceSec = -1.0;
		bool   stopDebouncePending = false;
		bool   prevEffectiveSprint = false;
		bool   prevWalkMode = false;
		bool   prevIsSneaking = false;
		bool   prevSustainedCut90 = false;
		bool   prevEffectiveReversal = false;
		bool   prevStrafeReversal = false;
		bool   prevStrafeCut90 = false;
		bool   prevIsMoving = false;

		bool                     standTurnStalled = false;
		float                    standTurnStartHeading = 0.0f;
		float                    standTurnStartVisualHeading = 0.0f;
		float                    standTurnStallHeading = 0.0f;
		float                    standTurnStallCamYaw = 0.0f;
		CombatStationaryTurnGate combatTurnGate;

		// Size the pose buffers and find the joints used here. Both banks share one skeleton.
		void BindSkeleton(const ClipLibrary& clips);

		// How far the body is turned from the capsule, clockwise, as the query for a strafe bank sees it. The first-person
		// body counts as turned from the start, so that no sidestep flickers in on the way.
		[[nodiscard]] float StrafeQueryOffsetCw(float headingRad, bool firstPersonPose, bool standing) const noexcept
		{
			if (firstPersonPose && (!standing || offsetRoot.TurnedByTravel())) return travelFacing.OffsetCw();
			if (mode != DriveMode::kActive) return 0.0f;
			return standing ? offsetRoot.AbsorbedYawOffsetCw(headingRad) : offsetRoot.VisualYawOffsetCw();
		}

		// Copy foot and hip features from the pose already being driven. False when no such
		// pose exists, so the caller must supply them from the live rig or a handback.
		[[nodiscard]] bool CopyFootPoseFeatures(Matching::QueryFeatures& query) const noexcept;
	};

	// Returns null, leaving the caller to yield to vanilla, if a clip or pose cannot be sampled.
	[[nodiscard]] const Matching::ClipEntry* SelectAndSampleClips(
		ClipSelectionState&       state,
		const ClipSelectionInput& pass,
		Matching::QueryFeatures&  query,
		SampledFrame&             out) noexcept;
}
