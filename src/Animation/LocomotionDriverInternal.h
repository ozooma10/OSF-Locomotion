#pragma once

// Internal LocomotionDriver::Impl definition and helper types shared across
// RigBinding.cpp, BankLoader.cpp, ClipSelectionPass.cpp, PoseWarpingPass.cpp,
// and LocomotionDriver.cpp.

#include "Animation/LocomotionDriver.h"

#include "Animation/AerialBodyDynamics.h"
#include "Animation/AnimPacks.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipSelection.h"
#include "Animation/CrouchLift.h"
#include "Animation/GroundContact.h"
#include "Animation/HandbackFootIK.h"
#include "Animation/HipBounce.h"
#include "Animation/LocomotionGate.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PackEquipment.h"
#include "Animation/SaberFootwork.h"
#include "Animation/SlopeEstimator.h"
#include "Animation/TerrainProbe.h"
#include "Animation/TravelPivot.h"
#include "Animation/WallReach.h"
#include "Animation/WallResponse.h"
#include "Animation/WallStep.h"
#include "Audio/FootstepController.h"
#include "Movement/DirectionalMath.h"
#include "Movement/MeleeFacing.h"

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
	[[nodiscard]] inline bool IsHeadNeckBoneName(const std::string& lower) noexcept
	{
		return lower == "c_neck" ||
		       lower == "c_neck_twist" ||
		       lower == "c_neck1" ||
		       lower == "c_head";
	}

	[[nodiscard]] inline bool IsWeaponFingerBoneName(std::string_view lower) noexcept
	{
		for (const std::string_view finger : { "r_thumb", "r_index", "r_middle", "r_ring", "r_pinky" }) {
			if (lower.starts_with(finger)) return true;
		}
		return false;
	}

	struct BoundBone
	{
		std::uint32_t nodeIndex = 0;  // index in BGSModelNode::nodes for NiAVObject::local mirroring
		std::uint16_t rigIndex = 0;
		std::uint16_t ozzIndex = 0;
		bool          writeTranslation = false;  // true only for COM
		bool          isHeadNeck = false;        // C_Neck / C_Neck_Twist / C_Neck1 / C_Head
		bool          isWeaponFinger = false;    // Right hand
		BoneRegion    region = BoneRegion::kUpperBody;
	};

	struct ArmBone
	{
		std::uint16_t rigIndex = UINT16_MAX;
		std::uint16_t ozzIndex = UINT16_MAX;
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
		std::uint16_t                weaponRig = UINT16_MAX;  // Set only when it shares its parent with weaponArm.
		std::uint32_t                weaponNodeIndex = UINT32_MAX;
		std::array<ArmBone, 4>       weaponArm{};  // Right wrist up to the clavicle.
		std::vector<BoundBone>       bones;
		std::size_t                  lowerWaistEnd = 0;  // [0..lowerWaistEnd) = lower + waist
		std::size_t                  bodyUpperEnd = 0;   // [lowerWaistEnd..bodyUpperEnd) = upper non-head
		Matching::PoseHistoryJoints  fullHistory;
		Matching::PoseHistoryJoints  lowerHistory;
		std::vector<std::uint16_t>   drivenOzzIndices;
		std::vector<std::uint16_t>   lowerAndWaistOzzIndices;
		std::vector<std::uint16_t>   upperOnlyOzzIndices;

		// Bindings store indices. Each compose pass reads the current local pose buffer.
		[[nodiscard]] bool MatchesRigGeometry(const RE::BGSModelNode* model) const noexcept
		{
			return modelNode == model && rig == model->rig && rigBoneCount == model->rigBoneCount && !bones.empty();
		}

		[[nodiscard]] bool MatchesSkeleton(const RE::BGSModelNode* model) const noexcept
		{
			return modelNode == model && rig == model->rig && nodesData == model->nodes.data() &&
			       rigBoneCount == model->rigBoneCount && hipsNodeIndex < model->nodes.size() &&
			       model->nodes[hipsNodeIndex].rigIndex == hipsRig;
		}

		[[nodiscard]] bool CanHoldWeapon() const noexcept { return weaponRig != UINT16_MAX; }

		// Preserve vector heap capacity across rebinds so transient rig rebuilds never allocate.
		void Invalidate() noexcept
		{
			modelNode = nullptr;
			rig = nullptr;
			nodesData = nullptr;
			nodeCount = 0;
			hipsNodeIndex = UINT32_MAX;
			rigBoneCount = 0;
			lFootRig = UINT16_MAX;
			rFootRig = UINT16_MAX;
			hipsRig = UINT16_MAX;
			comRig = UINT16_MAX;
			waistRig = UINT16_MAX;
			spine0Rig = UINT16_MAX;
			spine1Rig = UINT16_MAX;
			spine2Rig = UINT16_MAX;
			chestRig = UINT16_MAX;
			weaponRig = UINT16_MAX;
			weaponNodeIndex = UINT32_MAX;
			weaponArm = {};
			lowerWaistEnd = 0;
			bodyUpperEnd = 0;
			bones.clear();
			fullHistory.Bind({});
			lowerHistory.Bind({});
			drivenOzzIndices.clear();
			lowerAndWaistOzzIndices.clear();
			upperOnlyOzzIndices.clear();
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
		std::uint32_t loggedLightWeapon = 0;
		std::uint32_t yieldCount = 0;
		std::uint32_t stanceCount = 0;
		std::uint32_t airborneCount = 0;
		std::uint32_t rebindCount = 0;
		std::uint32_t weaponLogCount = 0;
		PackEquipment::Primary loggedWeapon{};
		std::uint16_t loggedWeaponRig = UINT16_MAX;
		FurniturePose loggedFurniturePose = FurniturePose::kForget;
		AirbornePhase prevAirPhase = AirbornePhase::kGrounded;
		bool          loggedIdle = false;
		bool          loggedRun = false;
		bool          loggedTerrain = false;

		void Reset() noexcept { *this = {}; }
	};
#endif

	struct LocomotionDriver::Impl : ClipSelectionState
	{
		std::mutex lock;

		// Reject NPC updates before taking the player pose lock.
		std::atomic_bool                   loaded{ false };
		AnimPacks                          packs;
		Audience                           playerAudience = Audience::Universal;
		float                              playerBodyBulk = 0.0f;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		AnimPacks                          comparePacks;  // Read-only after loading, like packs.
		std::string                        packNames;
		std::string                        comparePackNames;
		std::atomic<CompareSet>            compareSet{ CompareSet::kPacks };
#endif
		const PackEquipment::TypeKeywords* weaponTypes = nullptr;
		PackEquipment::Primary             primaryWeapon{};
		std::optional<RigMath::Transform>  heldWeapon;         // Chest space, for the displayed pose.
		BankMode                           releaseBankMode = BankMode::kNone;
		bool                               lastStampedUpperBody = true;
		bool                               lastStampedHeadNeck = true;
		bool                               lastStampedFirstPerson = false;
		std::unordered_map<std::string, std::uint16_t> ozzJointByLower;

		std::vector<Matching::InertialPoseJoint> livePose;
		std::vector<Matching::InertialPoseJoint> furniturePose;  // Empty until the player has sat in third person.

		WallResponse                   wall;
		JumpHandoff                    jumpHandoff;
		WallReach                      wallReach;
		WallStep                       wallStep;
		UpperBodyReleaseBlender        upperBodyRelease;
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
		HandbackFootIK                 handbackFeet;
		std::optional<SaberFootwork>   saberFootwork;  // Empty without a combat bank or a complete rig.
		Audio::FootstepController      footstepCtrl;
		WaistBridgeIndices             waistBridge{};
		UpperBodyChainIndices          upperBodyChain{};
		GroundedBodyChainIndices       groundedBodyChain{};
		AerialBodyChainIndices         aerialChain{};
		ArmClearanceChainIndices       armClearanceChain{};
		RigBinding                     binding;

		double                     lastFrameSec = -1.0;
		Math::RollingDtSmoother<4> dtSmoother;

		SlopeEstimator                          slopeEstimator;
		float                                   slidePitchRad = 0.0f;
		bool                                    hasPrevLiveFk = false;
		RigMath::Vec3                           prevLiveLFoot{};
		RigMath::Vec3                           prevLiveRFoot{};
		RigMath::Vec3                           prevLiveHips{};
		RigMath::FailedRigBinding               failedRig{};
		bool                                    rigIncompatible = false;
		bool                                    warnedIncompatibleRig = false;
		Movement::InteractionYieldGuard         interactionGuard;
		MeleeAttackWindow                      meleeAttack;
		MeleePlayback                          meleePlayback;
		Movement::MeleeSteering                meleeSteering;
		MeleePlant                             meleePlant;
		LightGuardBlend                        guardBlend;
		HandbackFootIK                         strikeSupport;
		StepPlayer                             stepPlayer;
		TravelPivot                            travelPivot;
		StepHandoff                            stepHandoff;
		FootPoseHistory                        stepFeet;
		LightTravel                            lightTravel;

		void ResetSteps() noexcept
		{
			meleeSteering = {};
			stepPlayer = {};
			travelPivot.Reset();
			stepHandoff.Reset();
			stepFeet.Reset();
			lightTravel.Reset();
		}

		std::array<int, kDrivenLocomotionBones.size()> meleeJoints{};
		Movement::InteractionYieldGuard::Output curInteractYield{};
		bool                                    wasActiveLastFrame = false;

		bool          loggedInitialBind = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		bool          loggedLegCalib = false;
		DiagLogState  diag{};
#endif
		BrakeTracker  brake;
		CrouchLift    crouchLift;
		HipBounce     hipBounce;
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
			RestingFootFloor resting{};
		};
		std::array<FootRayCacheEntry, 2> footRayCache{};
		float                 liveHeightScale = 1.0f;
		float                 restLegSpan = 0.0f;
		bool                  heightScaleComputed = false;
		std::string           lowerScratch;
		ExternalHandbackCache handback{};

		// Starfield poses everything above the waist.
		[[nodiscard]] bool YieldsUpperBody(std::uint32_t leaseMask) const noexcept
		{
			return (leaseMask & kOSFLease_YieldUpperBody) != 0u || curInteractYield.YieldsUpperBody();
		}

		struct PosePassInput
		{
			const RE::BGSModelNode*    modelNode = nullptr;
			float*                     localBuf = nullptr;
			const FrameContext&        ctx;
			const Config::FeelProfile& feelCfg;
			const AirborneStepResult&  airStep;
			void*                      physWorld = nullptr;
			bool                       hasPhysWorld = false;
			float                      deltaTime = 0.0f;
			float                      moveMag = 0.0f;
			float                      preVisualHeading = 0.0f;
			float                      impactPenetrationM = 0.0f;
			bool                       effectiveSprint = false;
			bool                       walkMode = false;
			bool                       inReversalPivot = false;
			bool                       combatMode = false;
			bool                       combatSnapAlign = false;
			bool                       lowerBodyOnly = false;
			bool                       isFemalePlayer = false;
			float                      bodyBulk = 0.0f;
			MeleeSample                light{};
			const DirectionalLight*    fullBodyLight = nullptr;
			bool                       turnOnBall = false;
			const MeleeClip*           guard = nullptr;
			int                        landingLoop = -1;
			SaberFootwork::Body        saberBody{};
			const Movement::CutSteps*  cutSteps = nullptr;  // While SaberAssist steers.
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
		void KeepDisplayedLowerBody() noexcept;
		void CaptureExternalHandbackSnapshot(const float* localBuf, double nowSec, float deltaTime) noexcept;
		void CaptureWaistLivePose(const float* localBuf) noexcept;
		void HoldWeapon(const FrameContext& ctx, const float* localBuf, bool stampUpperBody,
			const RigMath::Transform* grip = nullptr) noexcept;
		[[nodiscard]] bool StampAttack(const RE::BGSModelNode* model, float* localBuf, const FrameContext& ctx,
			MeleeSample& sample, float deltaTime) noexcept;
		bool StampDisplayedPose(const RE::BGSModelNode* model, float* localBuf,
			bool stampUpperBody, bool stampHeadNeck,
			const OSFLocomotionBlackboardV1* replay = nullptr) const noexcept;
		[[nodiscard]] bool HoldFurniturePose(const RE::BGSModelNode* model, float* localBuf, std::uint32_t leaseMask) noexcept;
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
			void*               physWorld,
			float&              outDistM,
			float&              outPenetrationM) const noexcept;
		[[nodiscard]] SaberFootwork::Body SaberBody(const FrameContext& ctx, bool lowerBodyOnly, float deltaTime) const noexcept;
		[[nodiscard]] bool TakeLegsBack(const SaberFootwork::Body& body, const Movement::CutSteps* steps) noexcept;
		void LevelDisplayedLegs() noexcept;
		void ForgetSaberSteps() noexcept
		{
			if (saberFootwork) saberFootwork->Legs().Forget();
		}
		std::int8_t UpdateSlopeGrade(const FrameContext& ctx, float deltaTime, bool suppressSlope) noexcept;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		[[nodiscard]] const char* ActiveLowerOwnerName() const noexcept;
		[[nodiscard]] const char* ActiveUpperOwnerName(const FrameContext& ctx, bool lowerBodyOnly) const noexcept;
#endif
		void HandleYieldAndRelease(
			const RE::BGSModelNode*       modelNode,
			float*                        localBuf,
			const FrameContext&           ctx,
			float                         deltaTime,
			const AirborneStepResult&     airStep,
			const LocomotionGateDecision& gate,
			bool                          releaseCombatPose,
			Matching::QueryFeatures&      query,
			DriverStatus&                 status) noexcept;

		// ClipSelectionPass.cpp & PoseWarpingPass.cpp
#if OSF_LOCOMOTION_DEV_TELEMETRY
		void LogSelection(
			const PosePassInput&           pass,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     clip,
			SwitchReason                   switchReason,
			bool                           stanceChanged) noexcept;
#endif
		[[nodiscard]] const Matching::ClipEntry* SelectClip(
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
