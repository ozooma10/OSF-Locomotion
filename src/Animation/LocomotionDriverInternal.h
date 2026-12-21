#pragma once

// Internal LocomotionDriver::Impl definition and helper types shared across
// RigBinding.cpp, BankLoader.cpp, ClipSelectionPass.cpp, PoseWarpingPass.cpp,
// and LocomotionDriver.cpp.

#include "Animation/LocomotionDriver.h"

#include "Animation/AerialBodyDynamics.h"
#include "Animation/AnimPacks.h"
#include "Animation/BlendSampleCache.h"
#include "Animation/BlendStack.h"
#include "Animation/BodyDynamics.h"
#include "Animation/FootLockIK.h"
#include "Animation/HandbackFootIK.h"
#include "Animation/LocomotionBank.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PackEquipment.h"
#include "Animation/PoseWarping.h"
#include "Animation/SlopeEstimator.h"
#include "Animation/TerrainProbe.h"
#include "Animation/WallReach.h"
#include "Animation/WallResponse.h"
#include "Animation/WallStep.h"
#include "Audio/FootstepController.h"
#include "Config/LocomotionConfig.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Movement/DirectionalMath.h"

#include "ozz/animation/runtime/sampling_job.h"
#include "ozz/base/maths/simd_math.h"
#include "ozz/base/maths/soa_transform.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class DriveMode : std::uint8_t
	{
		kInactive = 0,
		kActive = 1,
		kReleasing = 2,
	};

	enum class BankMode : std::uint8_t
	{
		kNone = 0,
		kHolsteredFullBody = 1,
		kCombatLowerBody = 2,
		kHolsteredStrafeFullBody = 3,
		kWeaponLowered360LowerBody = 4,
	};

	[[nodiscard]] inline bool IsStrafeBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kCombatLowerBody || mode == BankMode::kHolsteredStrafeFullBody;
	}

	[[nodiscard]] inline bool IsFullBodyBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kHolsteredFullBody || mode == BankMode::kHolsteredStrafeFullBody;
	}

	[[nodiscard]] inline bool IsLowerBodyOnlyBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kCombatLowerBody || mode == BankMode::kWeaponLowered360LowerBody;
	}

	[[nodiscard]] inline std::uint8_t ToPublicBankMode(BankMode mode) noexcept
	{
		switch (mode) {
		case BankMode::kHolsteredFullBody:
		case BankMode::kHolsteredStrafeFullBody:
			return static_cast<std::uint8_t>(kOSFBank_HolsteredFull);
		case BankMode::kCombatLowerBody:
		case BankMode::kWeaponLowered360LowerBody:
			return static_cast<std::uint8_t>(kOSFBank_CombatLowerBody);
		default:
			return static_cast<std::uint8_t>(kOSFBank_None);
		}
	}

	[[nodiscard]] inline bool IsHeadNeckBoneName(const std::string& lower) noexcept
	{
		return lower == "c_neck" ||
		       lower == "c_neck_twist" ||
		       lower == "c_neck1" ||
		       lower == "c_head";
	}

	struct BoundBone
	{
		std::uint32_t nodeIndex = 0;  // index in BGSModelNode::nodes for NiAVObject::local mirroring
		std::uint16_t rigIndex = 0;
		std::uint16_t ozzIndex = 0;
		bool          writeTranslation = false;  // true only for COM
		bool          isHeadNeck = false;        // C_Neck / C_Neck_Twist / C_Neck1 / C_Head
		BoneRegion    region = BoneRegion::kUpperBody;
	};

	struct RigBinding
	{
		const RE::BGSModelNode*      modelNode = nullptr;
		const RE::BGSModelNode::Rig* rig = nullptr;
		const void*                  nodesData = nullptr;
		std::uint32_t                nodeCount = 0;
		std::uint32_t                hipsNodeIndex = UINT32_MAX;
		std::uint16_t                rigBoneCount = 0;
		std::uint16_t                lFootRig = UINT16_MAX;
		std::uint16_t                rFootRig = UINT16_MAX;
		std::uint16_t                hipsRig = UINT16_MAX;
		std::uint16_t                comRig = UINT16_MAX;
		std::uint16_t                waistRig = UINT16_MAX;
		std::uint16_t                spine0Rig = UINT16_MAX;
		std::uint16_t                spine1Rig = UINT16_MAX;
		std::uint16_t                spine2Rig = UINT16_MAX;
		std::uint16_t                chestRig = UINT16_MAX;
		std::vector<BoundBone>       bones;
		std::size_t                  lowerWaistEnd = 0;  // [0..lowerWaistEnd) = lower + waist
		std::size_t                  bodyUpperEnd = 0;   // [lowerWaistEnd..bodyUpperEnd) = upper non-head
		std::vector<std::uint16_t>   drivenOzzIndices;
		std::vector<std::uint16_t>   lowerAndWaistOzzIndices;
		std::vector<std::uint16_t>   upperOnlyOzzIndices;

		// Bindings store indices. Each compose pass reads the current local pose buffer.
		[[nodiscard]] bool MatchesSkeleton(const RE::BGSModelNode* model) const noexcept
		{
			return modelNode == model && rig == model->rig && nodesData == model->nodes.data() &&
			       rigBoneCount == model->rigBoneCount && hipsNodeIndex < model->nodes.size() &&
			       model->nodes[hipsNodeIndex].rigIndex == hipsRig;
		}

		void Invalidate() noexcept
		{
			*this = {};
		}
	};

	// Actor-local foot/hips FK positions and smoothed velocities in unwarped .mmdb feature space.
	struct FootPoseHistory
	{
		bool          valid = false;
		RigMath::Vec3 lFoot{};
		RigMath::Vec3 rFoot{};
		RigMath::Vec3 hips{};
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
			const LegFkSnapshot fkL = ComputeLegFk(pose, left);
			const LegFkSnapshot fkR = ComputeLegFk(pose, right);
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
				blendVel(lFootVel, fkL.footPos, lFoot);
				blendVel(rFootVel, fkR.footPos, rFoot);
				blendVel(hipsVel, fkL.hipsPos, hips);
			} else {
				lFootVel = {};
				rFootVel = {};
				hipsVel = {};
			}
			lFoot = fkL.footPos;
			rFoot = fkR.footPos;
			hips = fkL.hipsPos;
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

	// Two-way external full-body handback cache (Stage 50 ActionOverride / PostLocomotion).
	struct ExternalHandbackCache
	{
		std::vector<Matching::InertialPoseJoint> pose;
		double          timestampSec = -1.0;
		bool            hasPose = false;
		FootPoseHistory feet{};

		void ClearAvailability() noexcept
		{
			hasPose = false;
			feet.valid = false;
		}

		void Invalidate() noexcept
		{
			ClearAvailability();
			timestampSec = -1.0;
		}

		void Reset() noexcept
		{
			pose.clear();
			timestampSec = -1.0;
			hasPose = false;
			feet.Reset();
		}
	};

#if OSF_LOCOMOTION_DEV_TELEMETRY
	struct DiagLogState
	{
		bool          loggedCombatEntry = false;
		std::uint32_t yieldCount = 0;
		std::uint32_t stanceCount = 0;
		std::uint32_t airborneCount = 0;
		std::uint32_t slideCount = 0;
		std::uint32_t rebindCount = 0;
		AirbornePhase prevAirPhase = AirbornePhase::kGrounded;
		SlidePhase    prevSlidePhase = SlidePhase::kInactive;
		bool          loggedIdle = false;
		bool          loggedRun = false;
		bool          loggedTerrain = false;

		void Reset() noexcept { *this = {}; }
	};
#endif

	struct LocomotionDriver::Impl
	{
		std::mutex lock;

		// Reject NPC updates before taking the player pose lock.
		std::atomic_bool                   loaded{ false };
		AnimPacks                          packs;
		bool                               selectByState = false;
		const PackEquipment::TypeKeywords* weaponTypes = nullptr;
		LocomotionBank                     holsteredBank;
		LocomotionBank                     combatBank;
		BankMode                           activeBankMode = BankMode::kNone;
		BankMode                           releaseBankMode = BankMode::kNone;
		bool                               lastStampedUpperBody = true;
		bool                               lastStampedHeadNeck = true;
		std::unordered_map<std::string, std::uint16_t> ozzJointByLower;
		std::uint16_t                      comOzzIndex = UINT16_MAX;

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

		// Per-slot ozz sampling contexts & SoA scratch (prevents keyframe cursor cache thrashing
		// during crossfades and blends active BlendStack slots in SIMD SoA before unpacking).
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots> samplingCtxs;
		BlendSampleCache                                                        sampleCache;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots> slotSoa;
		std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots>   slotJointWeights;
		std::vector<std::uint8_t>                                               ozzJointBlendTier;   // 0=lower, 1=spine feather, 2=upper
		std::vector<ozz::math::SimdFloat4>                                      ozzBlendTierFactor;  // precomputed SIMD (0.0, 0.5, 1.0) per 4 joints
		std::vector<ozz::math::SoaTransform>                                    blendedSoa;
		std::vector<Matching::InertialPoseJoint>                                livePose;
		std::vector<Matching::InertialPoseJoint>                                targetPose;
		std::vector<Matching::InertialPoseJoint>                                displayedPose;

		// Matching, BlendStack, Dead Blending, Pose Warping, and Foot-Lock IK state.
		Matching::TrajectoryPredictor  trajectory;
		Matching::TurnPhaseMatcher     turnPhase;
		Matching::StopRotation         stopRotation;
		WallResponse                   wall;
		JumpHandoff                    jumpHandoff;
		SlideHandoff                   slideHandoff;
		WallReach                      wallReach;
		WallStep                       wallStep;
		Matching::IdleBreakScheduler   idleBreak;
		BlendStack                     blendStack;
		Matching::Inertializer         inertializer;       // post-warp vanilla <-> GASP entry/release Dead-Blending
		Matching::Inertializer         stackInertializer;  // pre-warp BlendStack slot-eviction Dead-Blending
		UpperBodyReleaseBlender        upperBodyRelease;
		OffsetRootBoneController       offsetRoot;
		AdditiveLeanLibrary            leanLib;
		AdditiveAimOffsetLibrary       aimOffsetLib;
		AdditiveLeanAndLookController  leanAndLook;
		GroundedBodyDynamicsController groundedDynamics;
		AerialBodyDynamicsController   aerialDynamics;
		ArmClearanceController         armClearance;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		SecondaryMotionDebug           secondaryDbg{};
		std::array<std::int16_t, Telemetry::kBoneTraceBoneCount> traceOzzJoints{};
#endif
		FootLockController             footLock;
		HandbackFootIK                 handbackFeet;
		Audio::FootstepController      footstepCtrl;
		LegChainIndices                leftLegChain{};
		LegChainIndices                rightLegChain{};
		SpineChainIndices              spineChain{};
		WaistBridgeIndices             waistBridge{};
		UpperBodyChainIndices          upperBodyChain{};
		GroundedBodyChainIndices       groundedBodyChain{};
		AerialBodyChainIndices         aerialChain{};
		ArmClearanceChainIndices       armClearanceChain{};
		RigBinding                     binding;
		DriveMode                      mode = DriveMode::kInactive;

		std::int32_t  currentClip = -1;
		float         localTimeSec = 0.0f;
		float         playRate = 1.0f;
		double        lastFrameSec = -1.0;
		double        lastSearchSec = -1.0;
		double        lastSwitchSec = -1.0;
		std::uint64_t lastInputChangeNs = 0;

		Math::RollingDtSmoother<4> dtSmoother;

		double        zeroInputSinceSec = -1.0;
		bool          stopDebouncePending = false;
		bool          prevEffectiveSprint = false;
		bool          prevWalkMode = false;
		bool          prevIsSneaking = false;
		bool          prevSustainedCut90 = false;
		bool          prevEffectiveReversal = false;
		bool          prevStrafeReversal = false;
		bool          prevStrafeCut90 = false;
		bool          prevIsMoving = false;
		bool                     standTurnStalled = false;
		float                    standTurnStartHeading = 0.0f;
		float                    standTurnStartVisualHeading = 0.0f;
		float                    standTurnStallHeading = 0.0f;
		float                    standTurnStallCamYaw = 0.0f;
		CombatStationaryTurnGate combatTurnGate;

		SlopeEstimator                          slopeEstimator;
		bool                                    hasPrevLiveFk = false;
		RigMath::Vec3                           prevLiveLFoot{};
		RigMath::Vec3                           prevLiveRFoot{};
		RigMath::Vec3                           prevLiveHips{};
		FootPoseHistory                         poseHistory{};
		RigMath::FailedRigBinding               failedRig{};
		bool                                    rigIncompatible = false;
		bool                                    warnedIncompatibleRig = false;
		Movement::InteractionYieldGuard         interactionGuard;
		Movement::InteractionYieldGuard::Output curInteractYield{};
		bool                                    wasActiveLastFrame = false;

		bool          loggedInitialBind = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		bool          loggedLegCalib = false;
		DiagLogState  diag{};
#endif
		float         prevGroundedSpeedXY = 0.0f;
		float         smoothedForwardDecelMps2 = 0.0f;
		bool          hasPrevGroundedSpeed = false;
		float         combatCrouchLiftAlpha = 0.0f;
		RigMath::Vec3 lastGroundNormalWorld{ 0.0f, 0.0f, 1.0f };
		bool          hasLastGroundNormal = false;

		struct FootRayCacheEntry
		{
			bool            valid = false;
			void*           physWorld = nullptr;
			double          timeSec = -1.0;
			RigMath::Vec3   probeWorld{};
			float           rayUp = 0.0f;
			TerrainProbeHit hit{};
		};
		std::array<FootRayCacheEntry, 2> footRayCache{};
		float                 liveHeightScale = 1.0f;
		float                 restLegSpan = 0.0f;
		bool                  heightScaleComputed = false;
		std::string           lowerScratch;
		ExternalHandbackCache handback{};

		struct PosePassInput
		{
			const RE::BGSModelNode*    modelNode = nullptr;
			float*                     localBuf = nullptr;
			const FrameContext&        ctx;
			const Config::FeelProfile& feelCfg;
			const AirborneStepResult&  airStep;
			const SlideStepResult&     slideStep;
			float                      deltaTime = 0.0f;
			float                      moveMag = 0.0f;
			float                      preVisualHeading = 0.0f;
			float                      impactPenetrationM = 0.0f;
			bool                       effectiveSprint = false;
			bool                       walkMode = false;
			bool                       inReversalPivot = false;
			bool                       combatMode = false;
			bool                       lowerBodyOnly = false;
		};

		struct SampledFrame
		{
			float                            clipRootSpeed = 0.0f;
			float                            effectiveRootSpeed = 0.0f;
			float                            effectiveYawRateCcw = 0.0f;
			float                            contactL = 0.0f;
			float                            contactR = 0.0f;
			float                            enableWarping = 0.0f;
			float                            disableAdditiveLeans = 0.0f;
			float                            offsetRootCw = 0.0f;
			float                            postVisualHeading = 0.0f;
			float                            orientWarpCw = 0.0f;
			float                            desiredWorldYaw = 0.0f;
			bool                             effectiveReversal = false;
			bool                             hasMoveInput = false;
			bool                             entering = false;
			bool                             combatFreeOrbit = false;
			bool                             switchedClip = false;
			Matching::TurnPhaseMatcher::Output turnMatch{};
		};

		// RigBinding.cpp
		static float MeasureLegSpan(
			const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices&                          chain) noexcept;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		void LogPoseSnapshot(const char* tag, const float* localBuf, const RE::BGSModelNode* model) const;
		void CaptureBoneTraceStage(Telemetry::BoneTraceFrame* trace, Telemetry::BoneTraceStage stage) const noexcept;
#endif
		bool EnsureBound(const RE::BGSModelNode* model, bool allowIncompatibleNotice);
		void CaptureLivePose(const float* localBuf) noexcept;
		void CaptureExternalHandbackSnapshot(const float* localBuf, double nowSec, float deltaTime) noexcept;
		void CaptureWaistLivePose(const float* localBuf) noexcept;
		bool SampleClipIntoSoa(
			std::size_t                           slotIdx,
			std::int32_t                          clipIdx,
			float                                 timeSec,
			bool                                  interrupted,
			std::vector<ozz::math::SoaTransform>& outSoa) noexcept;
		bool StampDisplayedPose(const RE::BGSModelNode* model, float* localBuf,
			bool stampUpperBody, bool stampHeadNeck,
			const OSFLocomotionBlackboardV1* replay = nullptr) const noexcept;
		void ApplyAdditiveAerialOverlayToLiveRig(
			const RE::BGSModelNode*     model,
			float*                      localBuf,
			const AerialDynamicsOutput& out,
			bool                        yieldHeadNeck) noexcept;
		bool ComputeLiveFootFeatures(
			const RE::BGSModelNode*  model,
			const FrameContext&      ctx,
			float                    deltaTime,
			Matching::QueryFeatures& ioQuery) noexcept;

		// LocomotionDriver.cpp
		void ResetPosePipeline(
			bool resetUpperBodyRelease,
			bool resetDynamics,
			bool resetArmClearance,
			bool softReleaseFeet) noexcept;
		void ResetTransientBankState(
			float                headingRad,
			const RigMath::Vec3& capsulePos,
			bool                 resetUpperBodyRelease) noexcept;
		void AdvanceClockAndZHistory(
			const FrameContext& ctx,
			float&              outDt,
			bool                hasAuthSimDt = false,
			float               authSimDt = 0.0f) noexcept;
		[[nodiscard]] bool ProbeAirborneGroundDistance(
			const FrameContext& ctx,
			float&              outDistM,
			float&              outPenetrationM,
			RigMath::Vec3*      outNormalWorld = nullptr) const noexcept;
		std::int8_t UpdateSlopeGrade(const FrameContext& ctx, float deltaTime, bool suppressSlope) noexcept;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		const char* ComputeYieldReason(
			const FrameContext& ctx,
			AirborneYieldReason airYieldReason,
			bool                driverEnabled) const noexcept;
		[[nodiscard]] const char* ActiveLowerOwnerName() const noexcept;
		[[nodiscard]] const char* ActiveUpperOwnerName(const FrameContext& ctx, bool lowerBodyOnly) const noexcept;
#endif
		void HandleYieldAndRelease(
			const RE::BGSModelNode*   modelNode,
			float*                    localBuf,
			const FrameContext&       ctx,
			float                     deltaTime,
			const AirborneStepResult& airStep,
			Matching::QueryFeatures&  query,
			DriverStatus&             status) noexcept;

		// Pose pipeline passes (split into ClipSelectionPass.cpp & PoseWarpingPass.cpp in next step)
		[[nodiscard]] const Matching::ClipEntry* SelectAndSampleClips(
			const PosePassInput&     pass,
			Matching::QueryFeatures& query,
			SampledFrame&            out) noexcept;
		[[nodiscard]] Audio::FootstepKind ApplyPoseWarpingAndIK(
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled) noexcept;
	};
}
