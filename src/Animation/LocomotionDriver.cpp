#include "Animation/LocomotionDriver.h"
#include "Animation/PoseStamp.h"

#include "API/CharacterBus.h"
#include "OSF/LocomotionAPI.h"
#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Animation/SlideController.h"
#include "Animation/BlendStack.h"
#include "Animation/BodyDynamics.h"
#include "Animation/ClipLoader.h"
#include "Animation/LocomotionPack.h"
#include "Animation/AnimPacks.h"
#include "Animation/PackEquipment.h"
#include "Animation/FootLockIK.h"
#include "Animation/HandbackFootIK.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Animation/SlopeEstimator.h"
#include "Animation/StopFootLock.h"
#include "Animation/TerrainProbe.h"
#include "Animation/WallResponse.h"
#include "Animation/WallReach.h"
#include "Animation/WallStep.h"
#include "Audio/FootstepAudioBridge.h"
#include "Audio/FootstepController.h"
#include "Config/LocomotionConfig.h"
#include "Matching/FootChange.h"
#include "Matching/IdleBreakScheduler.h"
#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/SprintCurve.h"
#include "Matching/TrajectoryPredictor.h"
#include "Matching/TurnPhaseMatcher.h"
#include "Movement/DirectionalController.h"
#include "Movement/DirectionalMath.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"

#include "ozz/animation/runtime/blending_job.h"

#include <Windows.h>
#include <ShlObj.h>
#ifdef ERROR
#undef ERROR
#endif
#include <immintrin.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		bool IsHeadNeckBoneName(const std::string& lower) noexcept
		{
			return lower == "c_neck" ||
			       lower == "c_neck_twist" ||
			       lower == "c_neck1" ||
			       lower == "c_head";
		}

#if !OSF_LOCOMOTION_PACKED
		// Store compiled runtime `.ozzcache` packs under %LOCALAPPDATA%\OSF Locomotion\cache\ so
		// MO2 Overwrite stays clean, OneDrive Documents sync cannot lock cache files, and read-only
		// game directories still get warm ~30-55 ms startups.
		std::filesystem::path ResolveOzzCachePath(const std::filesystem::path& mmdbPath)
		{
			const auto stem = mmdbPath.stem();
			if (!stem.empty()) {
				PWSTR localAppData = nullptr;
				const HRESULT hr = SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &localAppData);
				if (SUCCEEDED(hr) && localAppData) {
					std::filesystem::path cachePath(localAppData);
					CoTaskMemFree(localAppData);
					cachePath /= L"OSF Locomotion";
					cachePath /= L"cache";
					cachePath /= stem;
					cachePath += L".ozzcache";
					return cachePath;
				}
				if (localAppData) {
					CoTaskMemFree(localAppData);
				}
			}
			auto fallback = mmdbPath;
			fallback.replace_extension(".ozzcache");
			return fallback;
		}

		bool LoadLooseBank(const std::filesystem::path& path, Matching::MotionDatabase& db, ClipLibrary& clips,
			Telemetry::BootStage dbStage, Telemetry::BootStage clipsStage, bool& cacheHit)
		{
			std::string error;
			const auto dbStart = OSF_PERF_NOW_TICKS();
			if (!db.LoadFromFile(path, error)) {
				REX::ERROR("[Locomotion] Failed to load '{}': {}", path.string(), error);
				return false;
			}
			OSF_PERF_RECORD_BOOT_SINCE(dbStage, dbStart);
			std::vector<std::string> paths;
			paths.reserve(db.clips.size());
			for (const auto& clip : db.clips) paths.push_back(clip.glbRelPath);
			const auto start = OSF_PERF_NOW_TICKS();
			if (!LoadClipLibrary(db.rootDir, paths, clips, error, ResolveOzzCachePath(path), &cacheHit)) {
				REX::ERROR("[Locomotion] Failed to load clips from '{}': {}", db.rootDir.string(), error);
				return false;
			}
			OSF_PERF_RECORD_BOOT_SINCE(clipsStage, start);
			return true;
		}
#endif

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

		[[nodiscard]] static bool IsStrafeBankMode(BankMode mode) noexcept
		{
			return mode == BankMode::kCombatLowerBody || mode == BankMode::kHolsteredStrafeFullBody;
		}

		[[nodiscard]] static bool IsFullBodyBankMode(BankMode mode) noexcept
		{
			return mode == BankMode::kHolsteredFullBody || mode == BankMode::kHolsteredStrafeFullBody;
		}

		[[nodiscard]] static bool IsLowerBodyOnlyBankMode(BankMode mode) noexcept
		{
			return mode == BankMode::kCombatLowerBody || mode == BankMode::kWeaponLowered360LowerBody;
		}

		[[nodiscard]] static std::uint8_t ToPublicBankMode(BankMode mode) noexcept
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

		struct LocomotionBank
		{
			bool                     loaded = false;
			ResolvedBank             base;
			const ResolvedBank*      variant = nullptr;  // Owned by Impl::packs.
			[[nodiscard]] const ResolvedBank& Motion() const noexcept { return variant ? *variant : base; }
			std::int32_t             standIdle = -1;
			std::int32_t             crouchIdle = -1;
			AirborneController       airborne;
			SlideController          slide;
			Matching::FootChange     footChange;
			Matching::SprintCurve    sprintCurve;
			bool                     hasGroundSelectors = false;
			void BindGroundSelectors() noexcept
			{
				const auto& db = Motion().Database();
				hasGroundSelectors = std::ranges::any_of(db.clips, &Matching::ClipEntry::RequiresGroundSelector);
				footChange.Configure(db);
				sprintCurve.Bind(db);
				slide.Configure(db);
			}
			std::int32_t             standToCrouchClip = -1;
			std::int32_t             crouchToStandClip = -1;
			float                    standIdleHipsActorRef[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			float                    crouchIdleHipsActorRef[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			bool                     hasIdleHipsRef = false;
		};

		struct BoundBone
		{
			std::uint32_t nodeIndex = 0;  // index in BGSModelNode::nodes for safe NiAVObject::local mirroring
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
				bones.clear();
				lowerWaistEnd = 0;
				bodyUpperEnd = 0;
				drivenOzzIndices.clear();
				lowerAndWaistOzzIndices.clear();
				upperOnlyOzzIndices.clear();
			}
		};
	}

	struct LocomotionDriver::Impl
	{
		std::mutex lock;

		// Reject NPC updates before taking the player pose lock.
		std::atomic_bool               loaded{ false };
		AnimPacks                      packs;
		bool                           selectByState = false;
		const PackEquipment::TypeKeywords* weaponTypes = nullptr;
		LocomotionBank                 holsteredBank;
		LocomotionBank                 combatBank;
		BankMode                       activeBankMode = BankMode::kNone;
		BankMode                       releaseBankMode = BankMode::kNone;
		bool                           lastStampedUpperBody = true;
		bool                           lastStampedHeadNeck = true;
		std::unordered_map<std::string, std::uint16_t> ozzJointByLower;
		std::uint16_t                  comOzzIndex = UINT16_MAX;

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

		// Per-slot ozz sampling contexts & SoA scratch (prevents keyframe cursor cache thrashing during crossfades
		// and blends active BlendStack slots directly in SIMD SoA before a single AoS unpack).
		std::array<ozz::animation::SamplingJob::Context, BlendStack::kMaxSlots>      samplingCtxs;
		std::array<std::vector<ozz::math::SoaTransform>, BlendStack::kMaxSlots>      slotSoa;
		std::array<std::vector<ozz::math::SimdFloat4>, BlendStack::kMaxSlots>        slotJointWeights;
		std::vector<std::uint8_t>                                                    ozzJointBlendTier;   // 0=lower, 1=spine feather, 2=upper
		std::vector<ozz::math::SimdFloat4>                                           ozzBlendTierFactor;  // precomputed SIMD (0.0, 0.5, 1.0) per 4 joints
		std::vector<ozz::math::SoaTransform>                                         blendedSoa;
		std::vector<Matching::InertialPoseJoint>                                     livePose;
		std::vector<Matching::InertialPoseJoint>                                     targetPose;
		std::vector<Matching::InertialPoseJoint>                                     displayedPose;

		// Matching, BlendStack, Dead Blending (vanilla handoff), GASP Pose Warping, & Foot-Lock IK state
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
		Matching::Inertializer         stackInertializer;  // pre-warp BlendStack slot-eviction Dead-Blending (never double-warps)
		UpperBodyReleaseBlender        upperBodyRelease;
		OffsetRootBoneController       offsetRoot;
		AdditiveLeanLibrary            leanLib;
		AdditiveAimOffsetLibrary       aimOffsetLib;
		AdditiveLeanAndLookController  leanAndLook;
		GroundedBodyDynamicsController groundedDynamics;
		AerialBodyDynamicsController   aerialDynamics;
		ArmClearanceController         armClearance;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		SecondaryMotionDebug           secondaryDbg{};  // last stamped frame's secondary-motion CSV diagnostics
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

		// 4-frame simulation-dt smoother (eliminates 16.5ms / 8.2ms wall-clock pacing chatter).
		Math::RollingDtSmoother<4> dtSmoother;

		// 45ms stop-debounce bridges quick W<->S key swaps without eating the visible Stop braking plant.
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
#if OSF_LOCOMOTION_DEV_TELEMETRY
		bool          loggedCombatEntry = false;
#endif
		bool                     standTurnStalled = false;
		float                    standTurnStartHeading = 0.0f;
		float                    standTurnStartVisualHeading = 0.0f;
		float                    standTurnStallHeading = 0.0f;
		float                    standTurnStallCamYaw = 0.0f;
		CombatStationaryTurnGate combatTurnGate;

		// Live engine pose tracking (for smooth entry & terrain-safe sustained fall guard)
		SlopeEstimator          slopeEstimator;
		bool                    hasPrevLiveFk = false;
		RigMath::Vec3           prevLiveLFoot{};
		RigMath::Vec3           prevLiveRFoot{};
		RigMath::Vec3           prevLiveHips{};
		// UE 5.8 AnimNode_PoseHistory equivalent: real post-BlendStack/Inertializer FK feet & hips
		// in exact unwarped actor-local space (matches .mmdb feature space across multi-clip blends).
		bool                    hasPoseHistory = false;
		RigMath::Vec3           poseHistLFoot{};
		RigMath::Vec3           poseHistRFoot{};
		RigMath::Vec3           poseHistHips{};
		RigMath::Vec3           poseHistLFootVel{};
		RigMath::Vec3           poseHistRFootVel{};
		RigMath::Vec3           poseHistHipsVel{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::uint32_t           yieldLogCount = 0;
		std::uint32_t           stanceLogCount = 0;
		std::uint32_t           airborneLogCount = 0;
		std::uint32_t           slideLogCount = 0;
		std::uint32_t           rebindLogCount = 0;
#endif
		RigMath::FailedRigBinding failedRig{};
		bool                    rigIncompatible = false;
		bool                    warnedIncompatibleRig = false;
		Movement::InteractionYieldGuard         interactionGuard;
		Movement::InteractionYieldGuard::Output curInteractYield{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		AirbornePhase           prevLoggedAirPhase = AirbornePhase::kGrounded;
		SlidePhase              prevLoggedSlidePhase = SlidePhase::kInactive;
#endif
		bool                    wasActiveLastFrame = false;

		bool          loggedInitialBind = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		bool          loggedLegCalib = false;
		bool          loggedIdleDiag = false;
		bool          loggedRunDiag = false;
		bool          loggedTerrainDiag = false;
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
		float         liveHeightScale = 1.0f;
		float         restLegSpan = 0.0f;
		bool          heightScaleComputed = false;
		std::string   lowerScratch;

		// Two-way external full-body handback cache (Stage 50 ActionOverride / PostLocomotion):
		// Preserves the last externally authored rig pose & .mmdb-space foot FK while yielded under
		// kOSFLease_YieldFullBodyPose so returning to GASP locomotion matches the exact foot phase
		// and dead-blends from the external pose with zero 1-frame vanilla flash.
		std::vector<Matching::InertialPoseJoint> externalHandbackPose;
		double        externalHandbackSec = -1.0;
		bool          hasExternalHandbackPose = false;
		bool          hasExternalHandbackFeet = false;
		RigMath::Vec3 extHandbackLFoot{};
		RigMath::Vec3 extHandbackRFoot{};
		RigMath::Vec3 extHandbackHips{};
		RigMath::Vec3 extHandbackLFootVel{};
		RigMath::Vec3 extHandbackRFootVel{};
		RigMath::Vec3 extHandbackHipsVel{};

		static float MeasureLegSpan(
			const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices&                          chain) noexcept
		{
			if (!chain.Valid()) return 0.0f;
			auto len3 = [](const float p[3]) noexcept {
				return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
			};
			// Sum of |C_Hips->Thigh| + |Thigh->Calf| + |Calf->Foot| local bone lengths.
			const auto& jThigh = pose[static_cast<std::size_t>(chain.thigh)];
			const auto& jCalf = pose[static_cast<std::size_t>(chain.calf)];
			const auto& jFoot = pose[static_cast<std::size_t>(chain.foot)];
			return std::abs(jThigh.pos[0]) + len3(jCalf.pos) + len3(jFoot.pos);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		void LogPoseSnapshot(const char* tag, const float* localBuf, const RE::BGSModelNode* model) const
		{
			if (!localBuf || !model) return;
			constexpr std::string_view kInspect[] = {
				"root", "com", "c_hips", "c_waist", "c_spine", "c_chest", "c_neck", "c_head",
				"l_thigh", "l_calf", "l_foot", "r_thigh", "r_calf", "r_foot",
				"l_clavicle", "l_biceps", "l_forearm", "l_wrist"
			};
			const auto& activeDb = ActiveBank().Motion().Database();
			REX::INFO("[PoseDiag] === {} (clip={}, frame={:.1f}, rate={:.2f}, heightScale={:.4f}) ===",
				tag, currentClip,
				(currentClip >= 0 && static_cast<std::size_t>(currentClip) < activeDb.clips.size())
					? localTimeSec * activeDb.clips[static_cast<std::size_t>(currentClip)].fps : -1.0f,
				playRate, liveHeightScale);
			for (const auto& entry : model->nodes) {
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) continue;
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				const auto lower = Math::ToLower(rawName);
				bool match = false;
				for (const auto& k : kInspect) {
					if (lower == k) { match = true; break; }
				}
				if (!match) continue;
				const float* s = localBuf + static_cast<std::size_t>(entry.rigIndex) * 16;
				float q[4]{};
				RigMath::MatrixToUnitQuat(s, q);
				const auto ozzIt = ozzJointByLower.find(lower);
				if (ozzIt != ozzJointByLower.end() && ozzIt->second < displayedPose.size()) {
					const auto& d = displayedPose[ozzIt->second];
					const auto& lv = livePose[ozzIt->second];
					const float dot = std::clamp(std::abs(lv.rot[0] * d.rot[0] + lv.rot[1] * d.rot[1] +
					                                      lv.rot[2] * d.rot[2] + lv.rot[3] * d.rot[3]), 0.0f, 1.0f);
					const float deg = 2.0f * std::acos(dot) * (180.0f / 3.14159265f);
					REX::INFO("[PoseDiag]   {:12s} rig={:3d} sc={:.3f} | livePos=({:+.3f},{:+.3f},{:+.3f}) dispPos=({:+.3f},{:+.3f},{:+.3f}) | dRot={:5.1f}d",
						rawName, entry.rigIndex, s[15],
						lv.pos[0], lv.pos[1], lv.pos[2],
						d.pos[0], d.pos[1], d.pos[2], deg);
				} else {
					REX::INFO("[PoseDiag]   {:12s} rig={:3d} sc={:.3f} | slotPos=({:+.3f},{:+.3f},{:+.3f}) q=({:+.2f},{:+.2f},{:+.2f},{:+.2f})",
						rawName, entry.rigIndex, s[15], s[12], s[13], s[14], q[0], q[1], q[2], q[3]);
				}
			}
		}
#endif

		bool EnsureBound(const RE::BGSModelNode* model, bool allowIncompatibleNotice)
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverEnsureBound);
			if (!model || !model->rig || !model->rig->local || !model->rig->local->data) {
				binding.Invalidate();
				failedRig = {};
				return false;
			}
			const auto* rig = model->rig;
			const void* nodesData = model->nodes.data();
			const std::uint32_t nodeCount = model->nodes.size();
			// A new pose buffer can still signal that an incomplete skeleton is ready to retry.
			const RigMath::RigIdentity identity{ model, rig, rig->local->data, nodesData, model->rigBoneCount, nodeCount };
			if ((warnedIncompatibleRig || !allowIncompatibleNotice || model->rigBoneCount < 20u) &&
			    failedRig.ShouldSkip(identity)) {
				if (allowIncompatibleNotice && model->rigBoneCount >= 20u) {
					rigIncompatible = true;
				}
				return false;
			}
			const bool sameSkeleton = binding.MatchesSkeleton(model);
			if (sameSkeleton && binding.nodeCount == nodeCount) {
				return !binding.bones.empty();
			}
			if (sameSkeleton && !binding.bones.empty()) {
				// Trailing VFX nodes attached/detached without reallocating rig buffers: verify all bound slots stay intact.
				bool allIntact = true;
				for (const auto& b : binding.bones) {
					if (b.nodeIndex >= nodeCount || model->nodes[b.nodeIndex].rigIndex != b.rigIndex) {
						allIntact = false;
						break;
					}
				}
				if (allIntact) {
					binding.nodeCount = nodeCount;
					return true;
				}
			}

			if (binding.modelNode != model || binding.rig != rig || binding.rigBoneCount != model->rigBoneCount) {
				// The contact plane belongs to the player, not the rig buffers.
				// Attachment changes can rebuild the rig several times during a hold.
				if (binding.modelNode != model) {
					Movement::Directional::ResetSettingsPose();
					wall.Reset();
					wallReach.Reset();
					wallStep.Reset();
				}
				heightScaleComputed = false;
				hasPrevLiveFk = false;
				hasPoseHistory = false;
				hasExternalHandbackPose = false;
				hasExternalHandbackFeet = false;
				externalHandbackSec = -1.0;
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const RE::BGSModelNode* prevModelNode = binding.modelNode;
			const std::uint16_t prevHipsRig = binding.hipsRig;
			const std::size_t prevBoneCount = binding.bones.size();
#endif
			binding.Invalidate();
			binding.modelNode = model;
			binding.rig = rig;
			binding.nodesData = nodesData;
			binding.nodeCount = nodeCount;
			binding.rigBoneCount = model->rigBoneCount;

			bool hasLThigh = false;
			bool hasLCalf = false;
			bool hasRThigh = false;
			bool hasRCalf = false;
			for (std::uint32_t idx = 0; idx < nodeCount; ++idx) {
				const auto& entry = model->nodes[idx];
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
					continue;
				}
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				Math::ToLowerInto(rawName, lowerScratch);
				if (lowerScratch == "l_foot") binding.lFootRig = entry.rigIndex;
				else if (lowerScratch == "r_foot") binding.rFootRig = entry.rigIndex;
				else if (lowerScratch == "l_thigh") hasLThigh = true;
				else if (lowerScratch == "l_calf") hasLCalf = true;
				else if (lowerScratch == "r_thigh") hasRThigh = true;
				else if (lowerScratch == "r_calf") hasRCalf = true;
				else if (lowerScratch == "c_hips") {
					binding.hipsRig = entry.rigIndex;
					binding.hipsNodeIndex = idx;
				} else if (lowerScratch == "com") {
					binding.comRig = entry.rigIndex;
				} else if (lowerScratch == "c_waist") {
					binding.waistRig = entry.rigIndex;
				} else if (lowerScratch == "c_spine") {
					binding.spine0Rig = entry.rigIndex;
				} else if (lowerScratch == "c_spine1") {
					binding.spine1Rig = entry.rigIndex;
				} else if (lowerScratch == "c_spine2") {
					binding.spine2Rig = entry.rigIndex;
				} else if (lowerScratch == "c_chest") {
					binding.chestRig = entry.rigIndex;
				}

				if (!IsDrivenLocomotionBoneName(lowerScratch)) {
					continue;
				}
				const auto it = ozzJointByLower.find(lowerScratch);
				if (it == ozzJointByLower.end()) {
					continue;
				}
				const BoneRegion region = ClassifyDrivenBoneRegion(lowerScratch);
				binding.bones.push_back({
					.nodeIndex = idx,
					.rigIndex = entry.rigIndex,
					.ozzIndex = it->second,
					.writeTranslation = (it->second == comOzzIndex),
					.isHeadNeck = IsHeadNeckBoneName(lowerScratch),
					.region = region,
				});
				binding.drivenOzzIndices.push_back(it->second);
				if (region == BoneRegion::kLowerBody || region == BoneRegion::kWaistBridge) {
					binding.lowerAndWaistOzzIndices.push_back(it->second);
				} else {
					binding.upperOnlyOzzIndices.push_back(it->second);
				}
			}

			// Partition bound bones into [lower+waist | upper non-head | head+neck] ordered by rigIndex
			// so StampDisplayedPose runs a single branchless prefix loop with linear rig->local access.
			auto boneTier = [](const BoundBone& b) noexcept -> std::uint8_t {
				if (b.region != BoneRegion::kUpperBody) return 0u;
				return b.isHeadNeck ? 2u : 1u;
			};
			std::sort(binding.bones.begin(), binding.bones.end(), [&](const BoundBone& lhs, const BoundBone& rhs) {
				const std::uint8_t tl = boneTier(lhs);
				const std::uint8_t tr = boneTier(rhs);
				if (tl != tr) return tl < tr;
				return lhs.rigIndex < rhs.rigIndex;
			});
			binding.lowerWaistEnd = 0;
			binding.bodyUpperEnd = 0;
			for (const auto& b : binding.bones) {
				const std::uint8_t t = boneTier(b);
				if (t == 0u) ++binding.lowerWaistEnd;
				if (t <= 1u) ++binding.bodyUpperEnd;
			}

			// Skip the pose update if a required bone is missing.
			const bool hasCoreRig =
				binding.comRig != UINT16_MAX &&
				binding.hipsRig != UINT16_MAX &&
				binding.lFootRig != UINT16_MAX &&
				binding.rFootRig != UINT16_MAX &&
				hasLThigh && hasLCalf && hasRThigh && hasRCalf;
			if (!hasCoreRig) {
				std::string missingCore;
				auto addMiss = [&](const char* n, bool ok) {
					if (!ok) {
						if (!missingCore.empty()) missingCore += ", ";
						missingCore += n;
					}
				};
				addMiss("COM", binding.comRig != UINT16_MAX);
				addMiss("C_Hips", binding.hipsRig != UINT16_MAX);
				addMiss("L_Thigh", hasLThigh);
				addMiss("L_Calf", hasLCalf);
				addMiss("L_Foot", binding.lFootRig != UINT16_MAX);
				addMiss("R_Thigh", hasRThigh);
				addMiss("R_Calf", hasRCalf);
				addMiss("R_Foot", binding.rFootRig != UINT16_MAX);
				binding.Invalidate();
				failedRig.Remember(identity);
				if (allowIncompatibleNotice && model->rigBoneCount >= 20u) {
					rigIncompatible = true;
					if (!warnedIncompatibleRig) {
						warnedIncompatibleRig = true;
						REX::ERROR("[Locomotion] Incomplete player skeleton (rigBones={}, missing core=[{}]) — reverting to vanilla",
							model->rigBoneCount, missingCore);
						State::InterOp::QueueHudNotice("OSF Locomotion: Incompatible player skeleton — reverted to vanilla");
					}
				}
				return false;
			}
			failedRig = {};
			rigIncompatible = false;

			if (!loggedInitialBind) {
				loggedInitialBind = true;
				std::string missing;
				for (const auto& name : kDrivenLocomotionBones) {
					bool found = false;
					const auto ozzIt = ozzJointByLower.find(std::string(name));
					if (ozzIt != ozzJointByLower.end()) {
						for (const auto& b : binding.bones) {
							if (b.ozzIndex == ozzIt->second) {
								found = true;
								break;
							}
						}
					}
					if (!found) {
						if (!missing.empty()) missing += ", ";
						missing += name;
					}
				}
				REX::INFO("[Locomotion] Bound player rig ({} driven bones, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={}, missing=[{}])",
					binding.bones.size(), binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig, missing);
#if OSF_LOCOMOTION_DEV_TELEMETRY
			} else if (rebindLogCount < 20 &&
			           (prevModelNode != model || binding.hipsRig != prevHipsRig || binding.bones.size() != prevBoneCount)) {
				++rebindLogCount;
				REX::INFO("[Locomotion] Rebound player rig #{} ({} driven bones, nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
					rebindLogCount, binding.bones.size(), binding.nodeCount, binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
#endif
			}
			return !binding.bones.empty();
		}

		void CaptureLivePose(const float* localBuf) noexcept
		{
			const auto& refClips = holsteredBank.Motion().Clips();
			const int n = refClips.NumJoints();
			if (static_cast<int>(livePose.size()) != n) {
				livePose.resize(static_cast<std::size_t>(n));
			}
			for (int i = 0; i < n; ++i) {
				const auto& r = refClips.restPose[static_cast<std::size_t>(i)];
				livePose[static_cast<std::size_t>(i)] = {
					.pos = { r.pos[0], r.pos[1], r.pos[2] },
					.rot = { r.rot[0], r.rot[1], r.rot[2], r.rot[3] },
				};
			}
			for (const auto& b : binding.bones) {
				const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = livePose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			}
		}

		void CaptureExternalHandbackSnapshot(const float* localBuf, double nowSec, float deltaTime) noexcept
		{
			if (!localBuf || !holsteredBank.loaded || binding.bones.empty() || nowSec <= externalHandbackSec) {
				return;
			}
			CaptureLivePose(localBuf);
			externalHandbackPose = livePose;
			if (leftLegChain.Valid() && rightLegChain.Valid()) {
				const LegFkSnapshot fkL = ComputeLegFk(externalHandbackPose, leftLegChain);
				const LegFkSnapshot fkR = ComputeLegFk(externalHandbackPose, rightLegChain);
				const double prevAge = (externalHandbackSec >= 0.0) ? (nowSec - externalHandbackSec) : -1.0;
				const float velDt = (prevAge > 1e-3 && prevAge < 0.15)
					? static_cast<float>(prevAge)
					: ((deltaTime > 1e-3f && deltaTime < 0.25f) ? deltaTime : 0.0f);
				if (hasExternalHandbackFeet && prevAge < 0.15 && velDt > 1e-3f) {
					const float invDt = 1.0f / velDt;
					auto blendVel = [&](RigMath::Vec3& vel, const RigMath::Vec3& cur, const RigMath::Vec3& prev) noexcept {
						const float vx = std::clamp((cur.x - prev.x) * invDt, -8.0f, 8.0f);
						const float vy = std::clamp((cur.y - prev.y) * invDt, -8.0f, 8.0f);
						const float vz = std::clamp((cur.z - prev.z) * invDt, -8.0f, 8.0f);
						vel.x += (vx - vel.x) * 0.70f;
						vel.y += (vy - vel.y) * 0.70f;
						vel.z += (vz - vel.z) * 0.70f;
					};
					blendVel(extHandbackLFootVel, fkL.footPos, extHandbackLFoot);
					blendVel(extHandbackRFootVel, fkR.footPos, extHandbackRFoot);
					blendVel(extHandbackHipsVel, fkL.hipsPos, extHandbackHips);
				} else {
					extHandbackLFootVel = {};
					extHandbackRFootVel = {};
					extHandbackHipsVel = {};
				}
				extHandbackLFoot = fkL.footPos;
				extHandbackRFoot = fkR.footPos;
				extHandbackHips = fkL.hipsPos;
				hasExternalHandbackFeet = true;
			}
			externalHandbackSec = nowSec;
			hasExternalHandbackPose = true;
		}

		// Fast 3-bone live capture of COM + C_Spine + C_Spine1 for Combat Lower-Body aim preservation.
		void CaptureWaistLivePose(const float* localBuf) noexcept
		{
			const std::size_t n = livePose.size();
			auto readOne = [&](int ozzIdx, std::uint16_t rigIdx) noexcept {
				if (ozzIdx < 0 || static_cast<std::size_t>(ozzIdx) >= n || rigIdx >= binding.rigBoneCount) {
					return;
				}
				const float* slot = localBuf + static_cast<std::size_t>(rigIdx) * 16;
				auto& dst = livePose[static_cast<std::size_t>(ozzIdx)];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			};
			readOne(waistBridge.com, binding.comRig);
			readOne(waistBridge.hips, binding.hipsRig);
			readOne(waistBridge.waist, binding.waistRig);
			readOne(waistBridge.spine0, binding.spine0Rig);
			readOne(waistBridge.spine1, binding.spine1Rig);
			readOne(waistBridge.spine2, binding.spine2Rig);
			readOne(waistBridge.chest, binding.chestRig);
		}

		bool SampleClipIntoSoa(
			std::size_t                           slotIdx,
			std::int32_t                          clipIdx,
			float                                 timeSec,
			std::vector<ozz::math::SoaTransform>& outSoa) noexcept
		{
			const auto& bankClips = ActiveBank().Motion().Clips();
			if (slotIdx >= BlendStack::kMaxSlots ||
				clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= bankClips.animations.size()) {
				return false;
			}
			const auto& anim = *bankClips.animations[static_cast<std::size_t>(clipIdx)];
			const float dur = anim.duration();
			const float ratio = dur > 1e-5f ? std::clamp(timeSec / dur, 0.0f, 1.0f) : 0.0f;

			ozz::animation::SamplingJob job;
			job.animation = &anim;
			job.context = &samplingCtxs[slotIdx];
			job.ratio = ratio;
			job.output = ozz::make_span(outSoa);
			return job.Run();
		}

		bool StampDisplayedPose(const RE::BGSModelNode* model, float* localBuf,
			bool stampUpperBody, bool stampHeadNeck,
			const OSFLocomotionBlackboardV1* replay = nullptr) const noexcept
		{
			if (!model || !localBuf || displayedPose.size() != static_cast<std::size_t>(holsteredBank.Motion().Clips().NumJoints())) {
				return false;
			}
			const auto stampEnd = PoseStampCount(binding.lowerWaistEnd, binding.bodyUpperEnd,
				binding.bones.size(), stampUpperBody, stampHeadNeck, replay);
			if (stampEnd == 0u) return false;
			const std::uint32_t nodeCount = model->nodes.size();
			const auto* const nodesPtr = model->nodes.data();
			const auto* const bonesPtr = binding.bones.data();
			const auto* const posePtr = displayedPose.data();
			constexpr std::size_t kPrefetchAhead = 4u;
			for (std::size_t p = 0u; p < kPrefetchAhead && p < stampEnd; ++p) {
				const std::uint32_t ni = bonesPtr[p].nodeIndex;
				if (ni < nodeCount) {
					if (const auto* n = nodesPtr[ni].node) {
						_mm_prefetch(reinterpret_cast<const char*>(&n->local), _MM_HINT_T0);
					}
				}
			}
			for (std::size_t i = 0u; i < stampEnd; ++i) {
				if (i + kPrefetchAhead < stampEnd) {
					const std::uint32_t ni = bonesPtr[i + kPrefetchAhead].nodeIndex;
					if (ni < nodeCount) {
						if (const auto* n = nodesPtr[ni].node) {
							_mm_prefetch(reinterpret_cast<const char*>(&n->local), _MM_HINT_T0);
						}
					}
				}
				const auto& b = bonesPtr[i];
				const auto& src = posePtr[b.ozzIndex];
				float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16u;
				RigMath::QuatToMatrix3x3(src.rot, slot);
				slot[3] = 0.0f;
				slot[7] = 0.0f;
				slot[11] = 0.0f;
				if (b.writeTranslation) {
					slot[12] = src.pos[0];
					slot[13] = src.pos[1];
					slot[14] = src.pos[2];
				}
				// Mirror rotation and COM translation to NiAVObject::local (+0x40).
				// BSFadeNode::Update (0x142419b00, NiUpdateData bit 4 clear on prop or
				// VFX attach) and slot-1 rebuilds (0x14064e6b0) can reuse that pose.
				if (b.nodeIndex < nodeCount) {
					if (auto* node = nodesPtr[b.nodeIndex].node) {
						float* nodeLocal = reinterpret_cast<float*>(&node->local);
						std::memcpy(nodeLocal, slot, 12 * sizeof(float));
						if (b.writeTranslation) {
							nodeLocal[12] = slot[12];
							nodeLocal[13] = slot[13];
							nodeLocal[14] = slot[14];
						}
					}
				}
				// Preserve live scale in slot[15] and nodeLocal[15] so character scaling/morphs stay intact.
			}
			return true;
		}

		// Captures live rotations for the 8-bone aerial additive chain (COM -> C_Spine..C_Chest -> C_Neck..C_Head)
		// from Starfield's live rig->local buffer, applies smooth additive banking/pitch/gaze, and writes ONLY
		// those modified rotations back into rig->local + NiAVObject::local (leaving arms/legs/VFX/scale untouched).
		void ApplyAdditiveAerialOverlayToLiveRig(
			const RE::BGSModelNode*      model,
			float*                       localBuf,
			const AerialDynamicsOutput&  out,
			bool                         yieldHeadNeck) noexcept
		{
			if (!model || !localBuf || !out.IsNonZero() || !aerialChain.HasSpine()) {
				return;
			}
			const int n = holsteredBank.Motion().Clips().NumJoints();
			if (static_cast<int>(livePose.size()) != n) {
				livePose.resize(static_cast<std::size_t>(n));
			}

			auto isAerialAdditiveOzz = [&](std::uint16_t ozzIdx) noexcept -> bool {
				const int idx = static_cast<int>(ozzIdx);
				if (idx == aerialChain.com) return true;
				for (int s : aerialChain.spine) {
					if (s >= 0 && idx == s) return true;
				}
				if (!yieldHeadNeck) {
					for (int h : aerialChain.head) {
						if (h >= 0 && idx == h) return true;
					}
				}
				return false;
			};

			// Read live Starfield rotations for the aerial chain.
			for (const auto& b : binding.bones) {
				if (!isAerialAdditiveOzz(b.ozzIndex) || b.rigIndex >= binding.rigBoneCount) {
					continue;
				}
				const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = livePose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			}

			AerialBodyDynamicsController::ApplyToPose(
				livePose, aerialChain, out,
				/*combatLowerOnly=*/false,
				yieldHeadNeck,
				/*applyLegTrail=*/false,
				/*applyAdditiveGaze=*/true);

			// Stamp ONLY the modified aerial chain rotations back into rig->local and NiAVObject::local.
			const std::uint32_t nodeCount = model->nodes.size();
			for (const auto& b : binding.bones) {
				if (!isAerialAdditiveOzz(b.ozzIndex) || b.rigIndex >= binding.rigBoneCount) {
					continue;
				}
				const auto& src = livePose[b.ozzIndex];
				float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				RigMath::QuatToMatrix3x3(src.rot, slot);
				slot[3] = 0.0f;
				slot[7] = 0.0f;
				slot[11] = 0.0f;
				if (b.nodeIndex < nodeCount) {
					if (auto* node = model->nodes[b.nodeIndex].node) {
						float* nodeLocal = reinterpret_cast<float*>(&node->local);
						std::memcpy(nodeLocal, slot, 12 * sizeof(float));
					}
				}
			}
		}

		bool ComputeLiveFootFeatures(
			const RE::BGSModelNode* model,
			const FrameContext&     ctx,
			float                   deltaTime,
			Matching::QueryFeatures& ioQuery) noexcept
		{
			if (!ctx.hasPreRoot || !model->rig || !model->rig->local || !model->rig->local->data || !model->rig->parents) {
				return false;
			}
			const std::uint32_t rootCount = static_cast<std::uint32_t>(model->rootGroupA) + model->rootGroupB;
			if (rootCount == 0 ||
				binding.lFootRig >= model->rigBoneCount ||
				binding.rFootRig >= model->rigBoneCount ||
				binding.hipsRig >= model->rigBoneCount) {
				return false;
			}
			const float* locals = reinterpret_cast<const float*>(model->rig->local->data);
			const auto lfW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
				rootCount, model->rigBoneCount, binding.lFootRig, ctx.preRoot);
			const auto rfW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
				rootCount, model->rigBoneCount, binding.rFootRig, ctx.preRoot);
			const auto hpW = RigMath::ComposeBoneWorld(locals, model->rig->parents, model->rig->order,
				rootCount, model->rigBoneCount, binding.hipsRig, ctx.preRoot);
			if (!lfW || !rfW || !hpW) {
				return false;
			}

			const auto lf = RigMath::InversePoint(ctx.preRoot, lfW->pos);
			const auto rf = RigMath::InversePoint(ctx.preRoot, rfW->pos);
			const auto hp = RigMath::InversePoint(ctx.preRoot, hpW->pos);

			ioQuery.lFootLocal[0] = lf.x; ioQuery.lFootLocal[1] = lf.y; ioQuery.lFootLocal[2] = lf.z;
			ioQuery.rFootLocal[0] = rf.x; ioQuery.rFootLocal[1] = rf.y; ioQuery.rFootLocal[2] = rf.z;

			if (hasPrevLiveFk && deltaTime > 1e-3f && deltaTime < 0.25f) {
				ioQuery.lFootVel[0] = std::clamp((lf.x - prevLiveLFoot.x) / deltaTime, -8.0f, 8.0f);
				ioQuery.lFootVel[1] = std::clamp((lf.y - prevLiveLFoot.y) / deltaTime, -8.0f, 8.0f);
				ioQuery.lFootVel[2] = std::clamp((lf.z - prevLiveLFoot.z) / deltaTime, -8.0f, 8.0f);
				ioQuery.rFootVel[0] = std::clamp((rf.x - prevLiveRFoot.x) / deltaTime, -8.0f, 8.0f);
				ioQuery.rFootVel[1] = std::clamp((rf.y - prevLiveRFoot.y) / deltaTime, -8.0f, 8.0f);
				ioQuery.rFootVel[2] = std::clamp((rf.z - prevLiveRFoot.z) / deltaTime, -8.0f, 8.0f);
				ioQuery.hipsVel[0] = std::clamp((hp.x - prevLiveHips.x) / deltaTime, -8.0f, 8.0f);
				ioQuery.hipsVel[1] = std::clamp((hp.y - prevLiveHips.y) / deltaTime, -8.0f, 8.0f);
				ioQuery.hipsVel[2] = std::clamp((hp.z - prevLiveHips.z) / deltaTime, -8.0f, 8.0f);
			}
			prevLiveLFoot = lf;
			prevLiveRFoot = rf;
			prevLiveHips = hp;
			hasPrevLiveFk = true;
			return true;
		}

		struct SampledFrame
		{
			float                            clipRootSpeed = 0.0f;       // unscaled weighted mocap root speed
			float                            effectiveRootSpeed = 0.0f;  // per-slot rate-scaled weighted root speed
			float                            effectiveYawRateCcw = 0.0f; // per-slot rate & TurnPhase-scaled yaw rate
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

#if OSF_LOCOMOTION_DEV_TELEMETRY
		void CaptureBoneTraceStage(
			Telemetry::BoneTraceFrame*  trace,
			Telemetry::BoneTraceStage   stage) const noexcept
		{
			if (!trace) return;
			const auto& clips = ActiveBank().Motion().Clips();
			if (!clips.skeleton) return;
			const auto parents = clips.skeleton->joint_parents();
			const std::size_t s = static_cast<std::size_t>(stage);
			if (s >= Telemetry::kBoneTraceStageCount) return;
			const std::size_t n = std::min<std::size_t>(displayedPose.size(), parents.size());
			Telemetry::CaptureActorSpacePose(
				displayedPose.data(),
				parents.data(),
				n,
				traceOzzJoints,
				trace->stages[s],
				trace->validBoneMask[s]);
			trace->flags |= (Telemetry::BoneTraceFlags::kHasStage0 << static_cast<std::uint32_t>(s));
		}
#endif

		// Consolidated transient animation state reset shared across all bank-mode switches.
		void ResetTransientBankState(
			float                headingRad,
			const RigMath::Vec3& capsulePos,
			bool                 resetUpperBodyRelease) noexcept
		{
			stackInertializer.Reset();
			if (resetUpperBodyRelease) {
				upperBodyRelease.Reset();
			}
			blendStack.Reset();
			offsetRoot.Reset();
			offsetRoot.SyncCapsuleHeading(headingRad);
			offsetRoot.SyncCapsulePosition(capsulePos.x, capsulePos.y);
			leanAndLook.Reset();
			armClearance.Reset();
			turnPhase.Reset();
			stopRotation = {};
			idleBreak.Reset();
			footLock.SoftReleasePins();
			holsteredBank.airborne.OnYielded();
			combatBank.airborne.OnYielded();
			holsteredBank.slide.OnYielded();
			combatBank.slide.OnYielded();
			currentClip = -1;
			releaseBankMode = activeBankMode;
			mode = DriveMode::kReleasing;
		}

		// BeginCompose has already excluded paused, duplicate and out-of-order passes.
		// When Starfield's authoritative physics simDt is fresh (from Hook_FilterMovementData), uses it
		// directly so animation clocks stay phase-locked to SmoothMover & native Phased Time scaling.
		void AdvanceClockAndZHistory(
			const FrameContext& ctx,
			float&              outDt,
			bool                hasAuthSimDt = false,
			float               authSimDt = 0.0f) noexcept
		{
			const float dt = (lastFrameSec >= 0.0) ? static_cast<float>(ctx.nowSec - lastFrameSec) : 0.0f;
			const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
			lastFrameSec = ctx.nowSec;
			const float smoothedWallDt = dtSmoother.Smooth(rawDt);
			outDt = (hasAuthSimDt && authSimDt > 0.001f && authSimDt < 0.08f)
				? authSimDt
				: smoothedWallDt;

			slopeEstimator.PushSample(ctx.nowSec, ctx.capsulePos.z);
		}

		// Casts a single fast downward terrain ray below the capsule while airborne/landing so
		// AirborneController can detect exact floor impact (even 1-2 frames before iSyncJumpState
		// catches up) and LocomotionDriver can compensate transient Havok floor-penetration dips.
		[[nodiscard]] bool ProbeAirborneGroundDistance(
			const FrameContext& ctx,
			float&              outDistM,
			float&              outPenetrationM,
			RigMath::Vec3*      outNormalWorld = nullptr) const noexcept
		{
			outDistM = 0.0f;
			outPenetrationM = 0.0f;
			if (!ctx.terrainProbeAllowed || !ctx.player) {
				return false;
			}
			void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
			if (!physWorld) {
				return false;
			}
			const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(
				ctx.player, physWorld, ctx.capsulePos,
				/*rayUpM=*/0.35f, /*rayDownM=*/3.50f, /*allowMultiRay=*/false);
			if (!hit.valid) {
				return false;
			}
			const float deltaZ = ctx.capsulePos.z - hit.groundWorldZ;
			outDistM = std::max(0.0f, deltaZ);
			outPenetrationM = std::clamp(-deltaZ, 0.0f, 0.18f);
			if (outNormalWorld) {
				*outNormalWorld = hit.normalWorld;
			}
			return true;
		}

		// Combine the ground normal with vertical capsule motion to detect flat-tread
		// stairs. Clear height history in flight so a landing cannot register as downhill.
		std::int8_t UpdateSlopeGrade(const FrameContext& ctx, float deltaTime, bool suppressSlope) noexcept
		{
			return slopeEstimator.Update(
				ctx.nowSec, ctx.capsulePos.z,
				trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
				hasLastGroundNormal, lastGroundNormalWorld,
				deltaTime, suppressSlope);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		const char* ComputeYieldReason(
			const FrameContext&       ctx,
			AirborneYieldReason       airYieldReason,
			bool                      driverEnabled) const noexcept
		{
			if (!driverEnabled) return "disabled(F6)";
			if (!ctx.motion.settings->profile.enableMotionMatching) return "motionMatchingOff";
			if (ctx.cameraState != RE::CameraState::kThirdPerson) return "cameraState";
			if (ctx.isFirstPerson) return "firstPerson";
			if (ctx.weaponState != 0 && !ctx.motion.settings->profile.enableCombatLocomotion) return "combatLocomotionOff";
			if (ctx.weaponState != 0 &&
			    !Movement::Directional::IsLoweredWeapon360Active() &&
			    !combatBank.loaded) return "weaponDrawn(noCombatBank)";
			if (ctx.isSittingOrSleeping) return "sitting";
			if (ctx.isScannerOpen) return "scanner";
			if (ctx.isFurnitureExit) return "furnitureExit";
			if (ctx.isPairedAnim) return "pairedAnim";
			if (ctx.isBleedingOut) return "bleedout";
			if (ctx.isStaggered) return "staggered";
			if (curInteractYield.fullBodyActionHeld) return "interactionHold";
			if (curInteractYield.animObjHeld) return "animObjStationary";
			if (curInteractYield.powerCastHeld) return "powerCastStationary";
			if (ctx.weaponState == 0 && ctx.input.IsHeld(Input::Action::kDraw)) return "drawKey";
			if (ctx.osfBlocksLocomotion) return "osfScene";
			if ((ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) return "externalFullBodyLease";
			if (airYieldReason != AirborneYieldReason::kNone) return AirborneController::YieldReasonName(airYieldReason);
			return "other";
		}

		[[nodiscard]] const char* ActiveLowerOwnerName() const noexcept
		{
			if (mode == DriveMode::kReleasing) return "releasing";
			if (mode != DriveMode::kActive) return "vanilla";
			switch (activeBankMode) {
			case BankMode::kHolsteredFullBody:         return "gasp_360";
			case BankMode::kHolsteredStrafeFullBody:   return "gasp_strafe";
			case BankMode::kCombatLowerBody:           return "gasp_combat";
			case BankMode::kWeaponLowered360LowerBody: return "gasp_360_lowered";
			default:                                   return "vanilla";
			}
		}

		[[nodiscard]] const char* ActiveUpperOwnerName(const FrameContext& ctx, bool lowerBodyOnly) const noexcept
		{
			if (mode == DriveMode::kInactive) return "vanilla";
			if ((ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u) return "external_lease";
			if (curInteractYield.powerCastHeld) return "powerCast_vanilla";
			if (curInteractYield.animObjHeld) return "animObj_vanilla";
			if (lowerBodyOnly) return "weapon_vanilla";
			if (mode == DriveMode::kReleasing) return "releasing";
			return (activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "gasp_strafe" : "gasp_360";
		}
#endif

		void HandleYieldAndRelease(
			const RE::BGSModelNode*   modelNode,
			float*                    localBuf,
			const FrameContext&       ctx,
			float                     deltaTime,
			const AirborneStepResult& airStep,
			Matching::QueryFeatures&  query,
			DriverStatus&             status) noexcept
		{
			const AirborneYieldReason airYieldReason = airStep.yieldReason;
			stopRotation = {};
			Movement::Directional::ClearRootMotionDrive();
			Audio::Footsteps::SetLocomotionActive(false);
			footstepCtrl.Reset();
			const bool preserveYieldedAir =
				(airYieldReason == AirborneYieldReason::kBoostPack ||
				 airYieldReason == AirborneYieldReason::kModdedJetpack ||
				 airYieldReason == AirborneYieldReason::kGravDash ||
				 airYieldReason == AirborneYieldReason::kExternalGlide);
			holsteredBank.airborne.OnYielded(preserveYieldedAir);
			combatBank.airborne.OnYielded(preserveYieldedAir);
			holsteredBank.slide.OnYielded();
			combatBank.slide.OnYielded();
#if OSF_LOCOMOTION_DEV_TELEMETRY
			prevLoggedAirPhase = AirbornePhase::kGrounded;
			prevLoggedSlidePhase = SlidePhase::kInactive;
			const char* const yieldReason = ComputeYieldReason(ctx, airYieldReason, status.enabled);
			status.yieldReason = yieldReason;
			if (wasActiveLastFrame && yieldLogCount < 40) {
				++yieldLogCount;
				REX::INFO("[Locomotion] Yield -> vanilla (reason={}, mode={}, cam={}, ws={}, js={}, g={:.2f}, capZ={:.2f})",
					yieldReason,
					(activeBankMode == BankMode::kCombatLowerBody)
						? "combat"
						: ((activeBankMode == BankMode::kWeaponLowered360LowerBody)
							? "lowered360"
							: ((activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "holsteredStrafe" : "holstered")),
					ctx.cameraState, ctx.weaponState,
					ctx.hasSyncJumpState ? ctx.syncJumpState : -1,
					ActiveBank().airborne.EffectiveGravityG(), ctx.capsulePos.z);
			}
#endif
			wasActiveLastFrame = false;
			hasPoseHistory = false;
			prevIsSneaking = ctx.isSneaking;
			prevSustainedCut90 = false;
			prevEffectiveReversal = false;
			prevStrafeReversal = false;
			prevStrafeCut90 = false;
			prevIsMoving = false;
			standTurnStalled = false;
			combatTurnGate.Reset();
			ComputeLiveFootFeatures(modelNode, ctx, deltaTime, query);
			offsetRoot.SyncCapsuleHeading(ctx.headingRad);
			offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);

			const bool immediateVanillaCut =
				ctx.isFirstPerson || (ctx.cameraState == RE::CameraState::kFirstPerson);
			if (immediateVanillaCut) {
				if (mode != DriveMode::kInactive) {
					inertializer.Reset();
					stackInertializer.Reset();
					upperBodyRelease.Reset();
					blendStack.Reset();
					offsetRoot.Reset();
					offsetRoot.SyncCapsuleHeading(ctx.headingRad);
					offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
					leanAndLook.Reset();
					groundedDynamics.Reset();
					aerialDynamics.Reset();
					armClearance.Reset();
					footLock.Reset();
					hasPrevGroundedSpeed = false;
					smoothedForwardDecelMps2 = 0.0f;
					combatCrouchLiftAlpha = 0.0f;
					turnPhase.Reset();
					idleBreak.Reset();
					mode = DriveMode::kInactive;
					activeBankMode = BankMode::kNone;
					releaseBankMode = BankMode::kNone;
					currentClip = -1;
				}
				return;
			}

			const bool externalFullBodyLease = (ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
			if (mode == DriveMode::kActive) {
				// Pop-free Dead Blending release back to vanilla Starfield or Stage 50 ActionOverride pose (~140ms default).
				float releaseDurSec = 0.14f;
				if (externalFullBodyLease) {
					float hintSec = -1.0f;
					if (API::CharacterBus::GetSingleton().ConsumeEntryBlendSec(hintSec)) {
						releaseDurSec = hintSec;
					}
				}
				releaseBankMode = activeBankMode;
				CaptureLivePose(localBuf);
				stackInertializer.Reset();
				upperBodyRelease.Reset();
				blendStack.Reset();
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(ctx.headingRad);
				offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
				leanAndLook.Reset();
				footLock.Reset();
				hasPrevGroundedSpeed = false;
				smoothedForwardDecelMps2 = 0.0f;
				combatCrouchLiftAlpha = 0.0f;
				turnPhase.Reset();
				idleBreak.Reset();
				currentClip = -1;
				if (externalFullBodyLease && releaseDurSec <= 0.001f) {
					// Caller requested instant entry cut (0ms): leave Stage 50 pose untouched and cache it for exit.
					inertializer.Reset();
					mode = DriveMode::kInactive;
					activeBankMode = BankMode::kNone;
					releaseBankMode = BankMode::kNone;
				} else {
					inertializer.TriggerTransition(livePose, releaseDurSec);
					mode = DriveMode::kReleasing;
				}
			} else if (mode == DriveMode::kReleasing) {
				CaptureLivePose(localBuf);
			}
			// Keep flight banking active on the native pose during boost, dash,
			// glide and zero-G. The observer samples the result after PostLocomotion.
			const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			const bool additiveFlightEligible = IsAdditiveFlightEligible({
				.masterEnabled = status.enabled,
				.motionMatchingEnabled = ctx.motion.settings->profile.enableMotionMatching,
				.isThirdPerson = (ctx.cameraState == RE::CameraState::kThirdPerson),
				.isFirstPerson = ctx.isFirstPerson,
				.weaponDrawn = (ctx.weaponState != 0),
				.isSittingOrSleeping = ctx.isSittingOrSleeping,
				.isFurnitureExit = ctx.isFurnitureExit,
				.isPairedAnim = ctx.isPairedAnim,
				.isBleedingOut = ctx.isBleedingOut,
				.isStaggered = ctx.isStaggered,
				.fullBodyActionHeld = curInteractYield.fullBodyActionHeld,
				.animObjHeld = curInteractYield.animObjHeld,
				.powerCastHeld = curInteractYield.powerCastHeld,
				.osfBlocksLocomotion = ctx.osfBlocksLocomotion,
				.externalLeaseMask = ctx.externalLeaseMask,
				.blockingLeaseMask = kOSFLease_YieldFullBodyPose | kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody,
			});
			AerialDynamicsMode yieldAirMode = AerialDynamicsMode::kOff;
			if (additiveFlightEligible) {
				switch (airYieldReason) {
				case AirborneYieldReason::kBoostPack:
				case AirborneYieldReason::kModdedJetpack:
					yieldAirMode = AerialDynamicsMode::kBoost;
					break;
				case AirborneYieldReason::kGravDash:
					yieldAirMode = AerialDynamicsMode::kGravDash;
					break;
				case AirborneYieldReason::kExternalGlide:
					yieldAirMode = AerialDynamicsMode::kGlide;
					break;
				case AirborneYieldReason::kZeroG:
					yieldAirMode = AerialDynamicsMode::kZeroG;
					break;
				default:
					break;
				}
			}
			AerialDynamicsInput airDynIn{};
			airDynIn.mode = yieldAirMode;
			airDynIn.dt = deltaTime;
			airDynIn.headingRad = ctx.headingRad;
			airDynIn.cameraYawRad = ctx.cameraYawRad;
			airDynIn.cameraPitchRad = ctx.cameraPitchRad;
			airDynIn.velX = trajectory.SmoothedVelX();
			airDynIn.velY = trajectory.SmoothedVelY();
			airDynIn.velZ = airStep.verticalVelMps;
			airDynIn.gravityScaleG = airStep.effectiveGravityG;
			airDynIn.combatLowerOnly = false;
			airDynIn.yieldHeadNeck = yieldHeadNeck;
			airDynIn.wearingSpacesuit = ctx.isWearingSpacesuit;
			const AerialDynamicsOutput airDynOut = aerialDynamics.Update(airDynIn);

			// Fade grounded slope posture envelope cleanly to 0 while yielded so re-entering grounded
			// locomotion (e.g. after a boostpack pulse or weapon holster) never pops.
			{
				GroundedBodyDynamicsInput gbdYieldIn{};
				gbdYieldIn.dt = deltaTime;
				gbdYieldIn.groundedActive = false;
				gbdYieldIn.airbornePose = (yieldAirMode != AerialDynamicsMode::kOff);
				gbdYieldIn.speedXY = query.actualSpeedXY;
				gbdYieldIn.velX = trajectory.SmoothedVelX();
				gbdYieldIn.velY = trajectory.SmoothedVelY();
				gbdYieldIn.visualWorldHeadingRad = ctx.headingRad;
				gbdYieldIn.isSprinting = ctx.isSprinting;
				gbdYieldIn.isSneaking = ctx.isSneaking;
				(void)groundedDynamics.Update(gbdYieldIn, ctx.motion.settings->profile.bodyDynamics);
			}

			if (mode == DriveMode::kReleasing) {
				inertializer.Update(livePose, deltaTime, displayedPose);
				const bool stampUpper = !IsLowerBodyOnlyBankMode(releaseBankMode) &&
				                        ((ctx.externalLeaseMask & kOSFLease_YieldUpperBody) == 0u) &&
				                        !curInteractYield.animObjHeld &&
				                        !curInteractYield.powerCastHeld;
				const bool stampHeadNeck = !yieldHeadNeck;
				if (!stampUpper) {
					ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
				} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(
						displayedPose, aerialChain, airDynOut,
						/*combatLowerOnly=*/false, yieldHeadNeck,
						/*applyLegTrail=*/false, /*applyAdditiveGaze=*/true);
				}
				lastStampedUpperBody = stampUpper;
				lastStampedHeadNeck = stampHeadNeck;
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (ctx.boneTrace) {
					ctx.boneTrace->simDtSec = deltaTime;
					ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kReleasing;
					if (inertializer.IsActive()) {
						ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kInertializerActive;
					}
					CaptureBoneTraceStage(ctx.boneTrace, Telemetry::BoneTraceStage::kPostIK);
				}
#endif
				StampDisplayedPose(modelNode, localBuf, stampUpper, stampHeadNeck);
				if (!inertializer.IsActive()) {
					mode = DriveMode::kInactive;
					activeBankMode = BankMode::kNone;
					releaseBankMode = BankMode::kNone;
					inertializer.Reset();
				} else {
					status.active = true;
				}
			} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
				ApplyAdditiveAerialOverlayToLiveRig(modelNode, localBuf, airDynOut, yieldHeadNeck);
			}
		}

		// Advances BlendStack, evaluates airborne transitions or grounded motion-matching search,
		// samples per-slot SoA poses, runs TurnPhaseMatcher + RootMotionDrive publication,
		// and produces pre-warp displayedPose. The sampled clip stays valid under the driver lock.
		[[nodiscard]] const Matching::ClipEntry* SelectAndSampleClips(
			const RE::BGSModelNode*    modelNode,
			float*                     localBuf,
			const FrameContext&        ctx,
			float                      deltaTime,
			float                      moveMag,
			bool                       effectiveSprint,
			bool                       walkMode,
			bool                       inReversalPivot,
			float                      preVisualHeading,
			bool                       combatMode,
			bool                       lowerBodyOnly,
			const Config::FeelProfile& feelCfg,
			const AirborneStepResult&  airStep,
			const SlideStepResult&     slideStep,
			Matching::QueryFeatures&   query,
			SampledFrame&              out) noexcept
		{
			auto& bank = ActiveBank();
			const auto& db = bank.Motion().Database();
			const auto& clips = bank.Motion().Clips();

			const bool useExternalHandback =
				(mode == DriveMode::kInactive) &&
				hasExternalHandbackPose &&
				(externalHandbackSec >= 0.0) &&
				((ctx.nowSec - externalHandbackSec) <= 0.15) &&
				(externalHandbackPose.size() == static_cast<std::size_t>(clips.NumJoints()));

			// 1. Populate foot/hips pose features for the motion matcher.
			//    Prefer real live PoseHistory (post-BlendStack + DeadBlending FK in exact .mmdb space)
			//    or cached external ActionOverride foot FK so post-Parkour exits match the exact landing foot.
			if (mode == DriveMode::kActive && hasPoseHistory) {
				query.lFootLocal[0] = poseHistLFoot.x; query.lFootLocal[1] = poseHistLFoot.y; query.lFootLocal[2] = poseHistLFoot.z;
				query.rFootLocal[0] = poseHistRFoot.x; query.rFootLocal[1] = poseHistRFoot.y; query.rFootLocal[2] = poseHistRFoot.z;
				query.lFootVel[0] = poseHistLFootVel.x; query.lFootVel[1] = poseHistLFootVel.y; query.lFootVel[2] = poseHistLFootVel.z;
				query.rFootVel[0] = poseHistRFootVel.x; query.rFootVel[1] = poseHistRFootVel.y; query.rFootVel[2] = poseHistRFootVel.z;
				query.hipsVel[0] = poseHistHipsVel.x; query.hipsVel[1] = poseHistHipsVel.y; query.hipsVel[2] = poseHistHipsVel.z;
				hasPrevLiveFk = false;
			} else if (useExternalHandback && hasExternalHandbackFeet) {
				query.lFootLocal[0] = extHandbackLFoot.x; query.lFootLocal[1] = extHandbackLFoot.y; query.lFootLocal[2] = extHandbackLFoot.z;
				query.rFootLocal[0] = extHandbackRFoot.x; query.rFootLocal[1] = extHandbackRFoot.y; query.rFootLocal[2] = extHandbackRFoot.z;
				query.lFootVel[0] = extHandbackLFootVel.x; query.lFootVel[1] = extHandbackLFootVel.y; query.lFootVel[2] = extHandbackLFootVel.z;
				query.rFootVel[0] = extHandbackRFootVel.x; query.rFootVel[1] = extHandbackRFootVel.y; query.rFootVel[2] = extHandbackRFootVel.z;
				query.hipsVel[0] = extHandbackHipsVel.x; query.hipsVel[1] = extHandbackHipsVel.y; query.hipsVel[2] = extHandbackHipsVel.z;
				hasPrevLiveFk = false;
			} else if (mode == DriveMode::kActive && currentClip >= 0 &&
			           static_cast<std::size_t>(currentClip) < db.clips.size()) {
				const auto& curClip = db.clips[static_cast<std::size_t>(currentClip)];
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1));
				const auto& mf = db.frames[curClip.startFrameIndex + curF];
				std::memcpy(query.lFootLocal, mf.lFootLocal, sizeof(query.lFootLocal));
				std::memcpy(query.rFootLocal, mf.rFootLocal, sizeof(query.rFootLocal));
				std::memcpy(query.lFootVel, mf.lFootVel, sizeof(query.lFootVel));
				std::memcpy(query.rFootVel, mf.rFootVel, sizeof(query.rFootVel));
				std::memcpy(query.hipsVel, mf.hipsVel, sizeof(query.hipsVel));
				hasPrevLiveFk = false;
			} else {
				ComputeLiveFootFeatures(modelNode, ctx, deltaTime, query);
			}

			// 2. Advance all live BlendStack slots using each slot's own independent playRate.
			bool nearClipEnd = false;
			std::int32_t curLocalFrame = 0;
			if (mode == DriveMode::kActive && !blendStack.Empty()) {
				const auto* outgoing = currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size()
					? &db.clips[currentClip] : nullptr;
				blendStack.AdvanceSlots(deltaTime, query.stopFacing.ContinuesReversal(outgoing));
				if (const auto* primary = blendStack.PrimarySlot()) {
					currentClip = primary->clipIndex;
					localTimeSec = primary->localTimeSec;
					playRate = primary->playRate;
					const auto& curClip = db.clips[static_cast<std::size_t>(currentClip)];
					curLocalFrame = std::clamp<std::int32_t>(
						static_cast<std::int32_t>(std::lround(localTimeSec * curClip.fps)),
						0, static_cast<std::int32_t>(curClip.frameCount) - 1);
					if (!curClip.isLoop &&
					    (localTimeSec >= curClip.DurationSec() ||
					     curLocalFrame + 4 >= static_cast<std::int32_t>(curClip.frameCount))) {
						nearClipEnd = true;
					}
				}
			}

			// 3. Stop-debounce (65ms), IsMoving micro-tap rising edge, gait/stance change detection.
			const bool inputChanged = (ctx.input.lastChangeNs != lastInputChangeNs);
			lastInputChangeNs = ctx.input.lastChangeNs;
			const bool hasMoveIntent = query.isMoving;
			const bool isMovingRisingEdge = hasMoveIntent && !prevIsMoving;
			prevIsMoving = hasMoveIntent;

			const bool curValid = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size());
			const Matching::ClipEntry* curClipPtr = curValid ? &db.clips[static_cast<std::size_t>(currentClip)] : nullptr;
			const bool curIsTurn180 = curClipPtr && curClipPtr->isTurn && curClipPtr->isTurn180;

			bool stopReady = false;
			const bool curFromStandOrStart = !curClipPtr ||
			                                 (curClipPtr->gait == Matching::ClipGait::kIdle) ||
			                                 curClipPtr->isStart;
			const double stopDebounceSec = (combatMode || (!ctx.isSneaking && curFromStandOrStart && db.hasMicroStepClips))
				? std::min(0.035, static_cast<double>(feelCfg.stopDebounceSec))
				: static_cast<double>(feelCfg.stopDebounceSec);
			const bool stoppingInput = (!hasMoveIntent && moveMag <= 0.08f) || (!combatMode && query.desiredSpeedXY < 0.15f);
			if (stoppingInput) {
				if (zeroInputSinceSec < 0.0) {
					zeroInputSinceSec = ctx.nowSec;
					if (query.actualSpeedXY > 0.25f || curIsTurn180 || query.stopFacing.style != Matching::StopStyle::kForward) {
						stopDebouncePending = true;
					}
				}
				if (stopDebouncePending && Matching::MotionMatcher::StopReady(query, curClipPtr,
				    ctx.nowSec - zeroInputSinceSec, stopDebounceSec, deltaTime)) {
					stopReady = true;
					stopDebouncePending = false;
				}
			} else if (hasMoveIntent) {
				zeroInputSinceSec = -1.0;
				stopDebouncePending = false;
			}

			// Single unified gait-change tracker (uses ADS/nativeSpeed-aware query flags in Combat mode
			// so holding RMB in ADS never falsely trips gaitChanged every frame).
			const bool trackedSprint = combatMode ? query.sprintHeld : effectiveSprint;
			const bool trackedWalk = combatMode ? query.walkMode : walkMode;
			bool gaitChanged = false;
			if (hasMoveIntent) {
				gaitChanged = (trackedSprint != prevEffectiveSprint) || (trackedWalk != prevWalkMode);
				prevEffectiveSprint = trackedSprint;
				prevWalkMode = trackedWalk;
			} else if (!stopDebouncePending) {
				prevEffectiveSprint = false;
				prevWalkMode = false;
			}

			const bool curIsIdleLoop = curClipPtr &&
			                           (curClipPtr->gait == Matching::ClipGait::kIdle) &&
			                           curClipPtr->isLoop && !curClipPtr->isIdleBreak;
			const bool curIsIdleBreak = curClipPtr && curClipPtr->isIdleBreak;
			const bool curIsStanceTrans = curClipPtr && curClipPtr->isStanceTransition;
			const bool curIsIdleOrStand = curClipPtr &&
				(curClipPtr->gait == Matching::ClipGait::kIdle ||
				 curClipPtr->gait == Matching::ClipGait::kStandTurn ||
				 curClipPtr->isMicroStep ||
				 curIsStanceTrans);
			const bool resumeStop = isMovingRisingEdge && curClipPtr && !combatMode &&
				curClipPtr->isStop && curClipPtr->stopStyle == Matching::StopStyle::kForward;

			std::uint32_t curTurn180LockEnd = 0u;
			if (curIsTurn180) {
				std::uint32_t lockStartUnused = 0u;
				Matching::MotionMatcher::Turn180LockWindow(*curClipPtr, query, lockStartUnused, curTurn180LockEnd);
			}
			bool futurePredicted = false;
			if (curIsTurn180 && hasMoveIntent) {
				trajectory.PredictFuture(query);
				futurePredicted = true;
			}
			const bool turn180Cancelled = curIsTurn180 && hasMoveIntent &&
				Matching::MotionMatcher::IsTurn180Cancelled(
					*curClipPtr, query, static_cast<std::uint32_t>(std::max(0, curLocalFrame)));
			const bool curCommittedTurn180 = curIsTurn180 && hasMoveIntent &&
				(curLocalFrame <= static_cast<std::int32_t>(curTurn180LockEnd)) && !turn180Cancelled;

			const bool inputMoveChanged = inputChanged && hasMoveIntent;
			const bool effectiveReversal = !combatMode && (inReversalPivot || query.inReversal);
			const bool reversalTriggered = effectiveReversal && !prevEffectiveReversal;
			prevEffectiveReversal = effectiveReversal;
			const bool strafeRevTriggered = combatMode && query.strafeReversal && !prevStrafeReversal;
			prevStrafeReversal = combatMode && query.strafeReversal;
			const bool strafeCut90Triggered = combatMode && query.strafeCut90 && !prevStrafeCut90;
			prevStrafeCut90 = combatMode && query.strafeCut90;
			const bool cut90Triggered = !combatMode && query.sustainedCut90 && !prevSustainedCut90;
			prevSustainedCut90 = !combatMode && query.sustainedCut90;

			const bool entering = (mode != DriveMode::kActive);
			const bool stanceChanged = !entering && (ctx.isSneaking != prevIsSneaking);
			prevIsSneaking = ctx.isSneaking;

			const std::int32_t stanceExitFrame = (curIsStanceTrans && curClipPtr->isCrouch) ? 32 : 34;
			const bool stanceTransDone = curIsStanceTrans && (curLocalFrame >= stanceExitFrame);
			const bool cancelIdleBreak = curIsIdleBreak && (hasMoveIntent || query.actualSpeedXY >= 0.25f || stanceChanged);
			const bool cancelStanceTrans = curIsStanceTrans && (hasMoveIntent || query.actualSpeedXY >= 0.30f || stanceChanged);

			const bool curIsStandTurn = curClipPtr && curClipPtr->isStandTurn;
			const bool loweredWeapon = (ctx.weaponState != 0u) && ctx.isWeaponLowered;
			const bool stationaryGroundedForGate =
				!hasMoveIntent && (query.actualSpeedXY < 0.30f) && !airStep.ownsPose && !slideStep.ownsPose &&
				!(curClipPtr && (curClipPtr->isStop || curClipPtr->isMicroStep));
			if (entering) {
				combatTurnGate.SyncHeading(ctx.headingRad);
			}
			const bool combatNoBodyTwist = combatMode && combatTurnGate.UpdateSuppressTwist(
				ctx.headingRad,
				deltaTime,
				Movement::Directional::IsCameraFreeOrbiting(),
				loweredWeapon,
				stationaryGroundedForGate,
				curIsStandTurn);

			// 4. Airborne Jump/Fall/Land ownership OR grounded Stand<->Crouch + MotionMatcher::Search + IdleBreak.
			bool switchedClip = false;
			bool forceImmediateSwitch = false;
			bool releasePinsOnSwitch = false;
			// Keep movement and cancellation in the native trajectory path. These
			// clips only replace the pose while the measured direction still fits.
			const bool grounded = bank.hasGroundSelectors && !entering && !airStep.ownsPose && !airStep.justFinishedLanding &&
				!slideStep.ownsPose && !slideStep.justFinishedSlideExit &&
				!wall.Blocked() && !stanceChanged && !query.slopeState && !effectiveReversal &&
				!curCommittedTurn180 && !curIsStanceTrans && !curIsStandTurn && hasMoveIntent;
			float right = 0.0f, forward = 0.0f, moveX = 0.0f, moveY = 0.0f;
			if (grounded) {
				Math::WorldDeltaToActorLocal(trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
					preVisualHeading, right, forward);
				Math::WorldDeltaToActorLocal(ctx.input.moveX, ctx.input.moveY,
					preVisualHeading - ctx.cameraYawRad, moveX, moveY);
			}
			const auto curve = bank.sprintCurve.Select(db, query, {
				right, forward, ctx.input.moveX, ctx.input.moveY, query.headingYawRateCw,
				deltaTime, grounded && !combatMode }, currentClip, curLocalFrame);
			const auto transfer = bank.footChange.Update(db, query, {
				grounded && !trackedSprint, deltaTime, right, forward, moveX, moveY, currentClip, localTimeSec });
			const int preferred = transfer ? transfer->clipIndex : curve.clip;
			const bool leavingDirected = curClipPtr && curClipPtr->RequiresGroundSelector() && preferred < 0;
			if (airStep.ownsPose) {
				if (airStep.switchedClip &&
				    airStep.clipIndex >= 0 &&
				    static_cast<std::size_t>(airStep.clipIndex) < db.clips.size()) {
					currentClip = airStep.clipIndex;
					const auto& nextClip = db.clips[static_cast<std::size_t>(currentClip)];
					localTimeSec = std::clamp(airStep.entryTimeSec, 0.0f, nextClip.DurationSec());
					playRate = airStep.playRate;
					lastSwitchSec = ctx.nowSec;
					switchedClip = true;
					// Takeoff, StepOff, and PreLand keep crisp C1 frame-0 response (`kResponsive` + `deltaTime`).
					// Touchdown (`kLanding`) stacks on top of PelvisDynamics's frame-0 vertical velocity impulse
					// and enters `Land_*`'s steepest downward squat, so use C2 `kQuintic` (`initialElapsed = 0`)
					// to eliminate the frame-0 pelvis acceleration jolt while still blending cleanly over ~170 ms.
					const bool ballisticTakeoff =
						(airStep.phase == AirbornePhase::kJumpStart) ||
						(airStep.phase == AirbornePhase::kStepOff) ||
						(airStep.phase == AirbornePhase::kPreLand);
					const float airBlend = entering
						? 0.05f
						: std::clamp(airStep.blendDurationSec * (0.90f + 0.10f * feelCfg.blendScale), 0.08f, 0.42f);
					blendStack.PushClip(
						currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
						airStep.playRate, airBlend, 0.0f,
						ballisticTakeoff ? BlendCurve::kResponsive : BlendCurve::kQuintic,
						ballisticTakeoff ? deltaTime : 0.0f);
					if (!entering && !inertializer.IsActive() && blendStack.LastEvictedWeight() >= 0.03f) {
						stackInertializer.TriggerTransition(displayedPose, 0.09f);
					}
					footLock.SoftReleasePins();
					idleBreak.Reset();
					turnPhase.Reset();
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (airStep.phase != prevLoggedAirPhase && airborneLogCount < 24u) {
					++airborneLogCount;
					const char* clipName = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
						? db.clips[static_cast<std::size_t>(currentClip)].name.c_str()
						: "<none>";
					REX::INFO("[Airborne] {} -> clip='{}' (js={}, inJ={}, air={}, gnd={}, lnd={}, g={:.2f}G, rate={:.2f}x, vz={:+.2f}, imp={:.2f}, drop={:.2f}m, heavy={})",
						AirborneController::PhaseName(airStep.phase),
						clipName,
						ctx.hasSyncJumpState ? ctx.syncJumpState : -1,
						ctx.inJumpState ? 1 : 0,
						ctx.isInAir ? 1 : 0,
						ctx.isTouchingGround ? 1 : 0,
						ctx.isLandingGraph ? 1 : 0,
						airStep.effectiveGravityG,
						airStep.playRate,
						airStep.verticalVelMps,
						airStep.peakImpactSpeedMps,
						airStep.fallDropM,
						airStep.isHeavyLanding ? 1 : 0);
				}
				prevLoggedAirPhase = airStep.phase;
				prevLoggedSlidePhase = SlidePhase::kInactive;
			} else if (slideStep.ownsPose) {
				prevLoggedAirPhase = AirbornePhase::kGrounded;
				if (slideStep.switchedClip &&
				    slideStep.clipIndex >= 0 &&
				    static_cast<std::size_t>(slideStep.clipIndex) < db.clips.size()) {
					currentClip = slideStep.clipIndex;
					const auto& nextClip = db.clips[static_cast<std::size_t>(currentClip)];
					localTimeSec = std::clamp(slideStep.entryTimeSec, 0.0f, nextClip.DurationSec());
					playRate = slideStep.playRate;
					lastSwitchSec = ctx.nowSec;
					switchedClip = true;
					const bool snappyDrop = (slideStep.phase == SlidePhase::kInto);
					const float slideBlend = entering
						? 0.05f
						: std::clamp(slideStep.blendDurationSec * (0.90f + 0.10f * feelCfg.blendScale), 0.07f, 0.28f);
					blendStack.PushClip(
						currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
						slideStep.playRate, slideBlend, 0.0f,
						snappyDrop ? BlendCurve::kResponsive : BlendCurve::kQuintic,
						snappyDrop ? deltaTime : 0.0f);
					if (!entering && !inertializer.IsActive() && blendStack.LastEvictedWeight() >= 0.03f) {
						stackInertializer.TriggerTransition(displayedPose, 0.09f);
					}
					footLock.SoftReleasePins();
					idleBreak.Reset();
					turnPhase.Reset();
				}
				if (slideStep.phase != prevLoggedSlidePhase && slideLogCount < 24u) {
					++slideLogCount;
					const char* clipName = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
						? db.clips[static_cast<std::size_t>(currentClip)].name.c_str()
						: "<none>";
					REX::INFO("[Slide] {} -> clip='{}' (sliding={}, sneak={}, spd={:.2f} m/s, rate={:.2f}x, slopePitch={:+.1f}d)",
						SlideController::PhaseName(slideStep.phase),
						clipName,
						ctx.isSliding ? 1 : 0,
						ctx.isSneaking ? 1 : 0,
						query.actualSpeedXY,
						slideStep.playRate,
						slideStep.slopePitchRad * Math::kRadToDeg);
				}
				prevLoggedSlidePhase = slideStep.phase;
			} else {
				prevLoggedAirPhase = AirbornePhase::kGrounded;
				prevLoggedSlidePhase = SlidePhase::kInactive;
#else
			} else if (slideStep.ownsPose) {
				if (slideStep.switchedClip &&
				    slideStep.clipIndex >= 0 &&
				    static_cast<std::size_t>(slideStep.clipIndex) < db.clips.size()) {
					currentClip = slideStep.clipIndex;
					const auto& nextClip = db.clips[static_cast<std::size_t>(currentClip)];
					localTimeSec = std::clamp(slideStep.entryTimeSec, 0.0f, nextClip.DurationSec());
					playRate = slideStep.playRate;
					lastSwitchSec = ctx.nowSec;
					switchedClip = true;
					const bool snappyDrop = (slideStep.phase == SlidePhase::kInto);
					const float slideBlend = entering
						? 0.05f
						: std::clamp(slideStep.blendDurationSec * (0.90f + 0.10f * feelCfg.blendScale), 0.07f, 0.28f);
					blendStack.PushClip(
						currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
						slideStep.playRate, slideBlend, 0.0f,
						snappyDrop ? BlendCurve::kResponsive : BlendCurve::kQuintic,
						snappyDrop ? deltaTime : 0.0f);
					if (!entering && !inertializer.IsActive() && blendStack.LastEvictedWeight() >= 0.03f) {
						stackInertializer.TriggerTransition(displayedPose, 0.09f);
					}
					footLock.SoftReleasePins();
					idleBreak.Reset();
					turnPhase.Reset();
				}
			} else {
#endif

				if (stanceChanged && !hasMoveIntent && query.actualSpeedXY < 0.35f) {
					const std::int32_t transIdx = ctx.isSneaking ? bank.standToCrouchClip : bank.crouchToStandClip;
					if (transIdx >= 0 && static_cast<std::size_t>(transIdx) < db.clips.size()) {
						currentClip = transIdx;
						localTimeSec = 0.0f;
						lastSwitchSec = ctx.nowSec;
						switchedClip = true;
						const auto& nextClip = db.clips[static_cast<std::size_t>(transIdx)];
						blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.14f);
						footLock.SoftReleasePins();
						idleBreak.Reset();
					}
				}

				if (!combatMode || entering || hasMoveIntent || query.actualSpeedXY >= 0.30f) {
					standTurnStalled = false;
				} else if (standTurnStalled) {
					if (std::abs(Math::WrapPi(ctx.headingRad - standTurnStallHeading)) >= 0.12f ||
					    std::abs(Math::WrapPi(ctx.cameraYawRad - standTurnStallCamYaw)) >= 0.20f) {
						standTurnStalled = false;
					}
				}

				const std::int32_t curStandTurnSettle = (curIsStandTurn && curClipPtr->standTurnSettleFrame > 0u)
					? static_cast<std::int32_t>(curClipPtr->standTurnSettleFrame)
					: 24;
				const bool standTurnSettled = combatMode && curIsStandTurn && (curLocalFrame >= curStandTurnSettle);
				if (standTurnSettled && !hasMoveIntent && query.actualSpeedXY < 0.30f) {
					// If the capsule hasn't turned and the clip made less than about 8 degrees
					// of progress, return to idle. The capsule's twist limit can otherwise
					// leave the same stationary turn eligible indefinitely.
					const float turnCapDelta = std::abs(Math::WrapPi(ctx.headingRad - standTurnStartHeading));
					const float turnVisDelta = std::abs(Math::WrapPi(preVisualHeading - standTurnStartVisualHeading));
					if (turnCapDelta < 0.12f && turnVisDelta < 0.15f) {
						standTurnStalled = true;
						standTurnStallHeading = ctx.headingRad;
						standTurnStallCamYaw = ctx.cameraYawRad;
					}
				}
				if (standTurnStalled || (combatNoBodyTwist && !hasMoveIntent && query.actualSpeedXY < 0.30f)) {
					query.turnInPlaceDeltaCw = 0.0f;
				}
				const bool standTurnNoTwistExit = combatMode && curIsStandTurn && combatNoBodyTwist && !hasMoveIntent;
				const bool standTurnRevCancel = combatMode && curIsStandTurn && !hasMoveIntent && !standTurnStalled && !combatNoBodyTwist &&
				                                (std::abs(query.camErrCw) >= 0.66f) &&
				                                (curClipPtr->turnDir != 0) &&
				                                (((query.camErrCw > 0.0f) ? 1 : -1) != curClipPtr->turnDir);
				const std::uint32_t curLocalFrameU = static_cast<std::uint32_t>(std::max(0, curLocalFrame));
				const bool curIsActiveStopSettle = combatMode && curClipPtr && !hasMoveIntent &&
				                                   ((curClipPtr->isStop && curLocalFrameU < Matching::MotionMatcher::StrafeStopSettleFrame(*curClipPtr)) ||
				                                    (curClipPtr->isMicroStep && Matching::MotionMatcher::IsMicroStepStillCommitted(*curClipPtr, query, curLocalFrameU, /*strafeMode=*/true)));
				const bool wantStandTurn = combatMode && !hasMoveIntent && (query.actualSpeedXY < 0.30f) &&
				                           !curIsStandTurn && !curIsActiveStopSettle && !standTurnStalled && !combatNoBodyTwist &&
				                           (std::abs(query.turnInPlaceDeltaCw) >= 0.45f);
				const bool curCommittedStrafePivot = combatMode && curClipPtr &&
				                                     (curClipPtr->isPivot || curClipPtr->isBoxCut) && hasMoveIntent &&
				                                     (curLocalFrame < static_cast<std::int32_t>(Matching::MotionMatcher::StrafePivotExitFrame(*curClipPtr)));

				// Prevent rapid low-speed W<->S / A<->D key-mashing from bypassing hysteresis every 4 frames
				// mid-Start (which thrashed Reface_Start clips and flooded BlendStack), while keeping genuine
				// Idle launches and moving >1.35 m/s 180-deg reversals at 0 ms response.
				const bool minStartHoldClear = (lastSwitchSec < 0.0) || ((ctx.nowSec - lastSwitchSec) >= 0.11);
				const bool lowSpeedStart = curClipPtr && curClipPtr->isStart && (query.smoothedSpeedXY < 1.35f);
				const bool sameDirRefaceStart = curClipPtr && curClipPtr->isStart && curClipPtr->turnDir != 0 &&
				                                (query.capsuleTurnDir == 0 || curClipPtr->turnDir == query.capsuleTurnDir) &&
				                                curLocalFrame < 14;
				const bool allowInputForce = curIsIdleOrStand ||
				                             (effectiveReversal && !curCommittedTurn180 && !sameDirRefaceStart &&
				                              (!lowSpeedStart || minStartHoldClear));
				forceImmediateSwitch =
					// A confirmed head-on plant ends any launch still in the blend.
					// Do not let its cooldown extend a stride into a stationary wall.
					(!combatMode && wall.Planted() && wall.CanReach() && !hasMoveIntent &&
					 curClipPtr && curClipPtr->isStart) ||
					leavingDirected || entering || airStep.justFinishedLanding || slideStep.justFinishedSlideExit || nearClipEnd || stopReady || stanceChanged || stanceTransDone ||
					cancelIdleBreak || cancelStanceTrans || turn180Cancelled || standTurnSettled || standTurnNoTwistExit || standTurnRevCancel || wantStandTurn ||
					(!curCommittedTurn180 && (gaitChanged || reversalTriggered)) ||
					(!curCommittedStrafePivot && (strafeRevTriggered || strafeCut90Triggered)) ||
					resumeStop || (isMovingRisingEdge && curIsIdleOrStand) ||
					(inputMoveChanged && allowInputForce);
				// Soft-release FootLockIK pins only on stance/direction/stop discontinuities — NEVER on
				// phase-matched continuous stride switches (gaitChanged, nearClipEnd->Loop, justFinishedLanding->Loop,
				// or smooth steering inputMoveChanged), where MotionMatcher explicitly preserves the planted stance foot.
				releasePinsOnSwitch =
					entering || stopReady || stanceChanged || stanceTransDone ||
					cancelIdleBreak || cancelStanceTrans || turn180Cancelled ||
					standTurnSettled || standTurnNoTwistExit || standTurnRevCancel || wantStandTurn ||
					(!curCommittedTurn180 && reversalTriggered) ||
					(!curCommittedStrafePivot && (strafeRevTriggered || strafeCut90Triggered)) ||
					resumeStop || (isMovingRisingEdge && curIsIdleOrStand);
				// UE 5.8 GASP PoseSearch cadence (~28.5 Hz / 35 ms search, 100 ms holstered / 80 ms combat cooldown)
				// so transitions land on the exact best matching foot phase without 80 ms polling stairsteps.
				const bool cooldownClear = (lastSwitchSec < 0.0) || ((ctx.nowSec - lastSwitchSec) >= (combatMode ? 0.08 : 0.10));
				const bool holdSpecialClip = (curIsIdleBreak || curIsStanceTrans) && !forceImmediateSwitch && !inputMoveChanged && !cut90Triggered;
				const bool searchDue = !switchedClip && preferred < 0 && !holdSpecialClip && (
					forceImmediateSwitch || inputMoveChanged || cut90Triggered ||
					(!stopDebouncePending && cooldownClear &&
					 (lastSearchSec < 0.0 || (ctx.nowSec - lastSearchSec) >= 0.035)));

				const bool directEntry = !switchedClip && preferred >= 0 && preferred != currentClip;
				if (searchDue || directEntry) {
					if (searchDue && !futurePredicted) {
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryPredict);
						if (combatMode) {
							trajectory.PredictFutureStrafe(query);
						} else {
							trajectory.PredictFuture(query);
						}
						futurePredicted = true;
					}
					lastSearchSec = ctx.nowSec;
					Matching::MatchResult match{};
					if (directEntry) {
						const auto& clip = db.clips[preferred];
						match.clipIndex = static_cast<std::uint16_t>(preferred);
						match.localFrame = static_cast<std::uint16_t>(
							transfer ? std::lround(transfer->entrySec * clip.fps) : curve.frame);
						match.globalFrame = clip.startFrameIndex + match.localFrame;
						match.switched = true;
					} else {
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverMotionMatcherSearch);
						match = combatMode
							? Matching::MotionMatcher::SearchStrafe(
								db,
								query,
								entering ? -1 : currentClip,
								entering ? 0 : curLocalFrame,
								/*forceImmediateSwitch=*/forceImmediateSwitch)
							: Matching::MotionMatcher::Search(
								db,
								query,
								entering ? -1 : currentClip,
								entering ? 0 : curLocalFrame,
								/*forceImmediateSwitch=*/forceImmediateSwitch);
					}

					if (entering || match.switched) {
						const bool wasIdleBreak = !entering && curIsIdleBreak;
						const bool wasStanceTrans = !entering && curIsStanceTrans;
						currentClip = static_cast<std::int32_t>(match.clipIndex);
						const auto& nextClip = db.clips[match.clipIndex];
						localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
						lastSwitchSec = ctx.nowSec;
						switchedClip = true;
						if (nextClip.isStandTurn) {
							standTurnStartHeading = ctx.headingRad;
							standTurnStartVisualHeading = preVisualHeading;
						}

						float blendDur = combatMode ? 0.20f : 0.27f;
						if (entering) {
							blendDur = 0.05f;
						} else if (airStep.justFinishedLanding) {
							blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.28f : 0.24f;
						} else if (slideStep.justFinishedSlideExit) {
							blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.24f : 0.20f;
						} else if (wasIdleBreak && moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.45f;
						} else if (wasStanceTrans && moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.32f;
						} else if (curClipPtr && (curClipPtr->isStop || curClipPtr->isMicroStep) && moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = Matching::MotionMatcher::StopToIdleBlendSec(*curClipPtr, query);
						} else if (stanceChanged) {
							blendDur = 0.28f;
						} else if (nextClip.isPivot || nextClip.isBoxCut) {
							blendDur = 0.14f;
						} else if (nextClip.isStandTurn) {
							blendDur = combatMode ? 0.11f : 0.20f;
						} else if (curIsStandTurn && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.20f;
						} else if (nextClip.isTurn) {
							blendDur = Matching::MotionMatcher::TurnEntryBlendSec(nextClip, query);
						} else if (nextClip.isStop) {
							blendDur = combatMode ? 0.16f : Matching::MotionMatcher::StopEntryBlendSec(nextClip, query);
						} else if (nextClip.isMicroStep) {
							blendDur = 0.14f;
						} else if (nextClip.isTransition || nextClip.isStart) {
							blendDur = 0.16f;
						} else if (forceImmediateSwitch) {
							blendDur = combatMode ? 0.16f : 0.20f;
						}
						const bool matchedTurn = query.matchPivotTiming && nextClip.isTurn && !directEntry;
						if (!entering && !wasIdleBreak) {
							blendDur = Matching::MotionMatcher::ScaledBlendSec(nextClip, query, blendDur, feelCfg.blendScale);
						}
						if (directEntry) {
							blendDur = transfer ? 0.090f : (nextClip.isLoop ? 0.16f : 0.105f);
						} else if (leavingDirected && nextClip.isLoop) {
							blendDur = curClipPtr->isLoop ? 0.16f : 0.115f;
						}
						const auto& entryMf = db.frames[nextClip.startFrameIndex + match.localFrame];
						float entryVelDot = 1.0f;
						if (!combatMode && nextClip.isStart && hasMoveIntent) {
							const float tVx = trajectory.SmoothedVelX();
							const float tVy = trajectory.SmoothedVelY();
							const float tSpd = Math::FastHypot(tVx, tVy);
							if (tSpd > 0.25f) {
								const float desYaw = Math::Wrap2Pi(ctx.cameraYawRad + std::atan2(ctx.input.moveX, ctx.input.moveY));
								entryVelDot = std::clamp((tVx * std::sin(desYaw) + tVy * std::cos(desYaw)) / tSpd, -1.0f, 1.0f);
							}
						}
						const float standTurnUrgency = std::max(
							std::abs(query.camYawRateCw) / 2.20f,
							std::abs(query.camErrCw) / 1.40f);
						const bool useDistMatchedStopEntry =
							nextClip.isStop && !nextClip.isMicroStep && !hasMoveIntent &&
							query.predictedStopDistM >= 0.0f && nextClip.stopZeroSpeedFrame > 0u;
						const float entryDesYaw = hasMoveIntent
							? Math::Wrap2Pi(ctx.cameraYawRad + std::atan2(ctx.input.moveX, ctx.input.moveY))
							: preVisualHeading;
						const float entryRemTurnCw = Math::WrapPi(entryDesYaw - preVisualHeading);
						const bool entryIsRefacePivot =
							nextClip.isStart && nextClip.turnDir != 0 &&
							(std::abs(entryRemTurnCw) > 0.30f || (match.localFrame < 14u && query.actualSpeedXY >= 0.08f));
						const float standRate = combatMode ?
							std::clamp(0.95f + std::max(0.0f, standTurnUrgency - 0.85f) * 0.45f, 0.95f, 1.85f) : 1.0f;
						const float initRate = curve.clip >= 0 ? curve.rate : nextClip.isStandTurn
							? standRate
							: ((nextClip.isTurn && nextClip.isTurn180)
								? feelCfg.turn180SpeedScale
								: (useDistMatchedStopEntry
									? Matching::MotionMatcher::StopPlayRate(db, nextClip, localTimeSec, deltaTime, query, combatMode)
									: Matching::MotionMatcher::ComputeGroundedPlayRate(
										query.actualSpeedXY, entryMf.rootSpeedXY, query.speedScale,
										combatMode, nextClip.isStart, nextClip.isLoop, hasMoveIntent, entryVelDot,
										/*isFadingOut=*/false, nextClip.isStop || nextClip.isMicroStep, query.crispStops,
										entryIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(nextClip, query, combatMode))));
						const float initOrientWeight = (nextClip.RefacingStop() || (nextClip.isTurn && nextClip.isTurn180) || nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn)
							? 0.0f
							: std::clamp(entryMf.enableWarping, 0.0f, 1.0f);
						OrientationWarper::Config initOrientCfg{};
						if (combatMode) initOrientCfg.maxWarpRad = 0.26f;
						const float initOrientWarpCw = entering
							? 0.0f
							: OrientationWarper::ComputeTargetWarpCw(
								trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
								preVisualHeading,
								curve.clip >= 0 ? 0.0f : entryMf.trajPosXY[1][0],
								curve.clip >= 0 ? 1.0f : entryMf.trajPosXY[1][1],
								initOrientWeight, initOrientCfg);
						playRate = initRate;
						const bool responsivePlant =
							nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn || nextClip.isMicroStep;
						// Let the upper body follow the legs more slowly on full-body transitions.
						// Use a shorter delay on pivots.
						const bool runningStop = !combatMode && !lowerBodyOnly &&
							Matching::MotionMatcher::IsSpringRunStop(nextClip, query);
						const float upperProfileScale = (combatMode || lowerBodyOnly || matchedTurn)
							? 1.0f
							: ((nextClip.isTurn && nextClip.isTurn180) ? 1.22f : 1.38f);
						const float initElapsed = entering ? 0.0f :
							Matching::MotionMatcher::InitialBlendElapsed(nextClip, query, deltaTime, blendDur);
						InterruptionDeadBlendDecision interruptDec{};
						if (!entering && curClipPtr) {
							interruptDec = blendStack.PrepareInterruption(
								db, currentClip, turn180Cancelled || standTurnRevCancel, feelCfg.blendScale);
						}
						const bool stopBlend = !entering && !combatMode && !lowerBodyOnly && !inertializer.IsActive() &&
							BeginStopBlend(blendStack, stackInertializer, curClipPtr, nextClip, query,
								currentClip, localTimeSec, initRate, initOrientWarpCw, blendDur);
						const int poseIndex = combatMode || lowerBodyOnly ? currentClip :
							SprintPivotPose(db, currentClip, query);
						if (!stopBlend && interruptDec.useDeadBlend && !inertializer.IsActive() && stackInertializer.HasHistory()) {
							auto& incoming = blendStack.ReplaceWithSingleClip(
								currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
								initRate, initOrientWarpCw);
							incoming.poseIndex = poseIndex;
							incoming.sprintPlant = matchedTurn && query.SprintPlant(nextClip);
							Matching::Inertializer::DeadBlendConfig deadCfg{};
							deadCfg.extrapHalfLifeSec = interruptDec.extrapHalfLifeSec;
							deadCfg.interruptionJoints = {
								leftLegChain.hips, leftLegChain.thigh, leftLegChain.calf, leftLegChain.foot,
								rightLegChain.thigh, rightLegChain.calf, rightLegChain.foot
							};
							// A paired sprint pose changes the leading leg. Give it the
							// usual entry blend even when an interrupted slot is evicted.
							// The movement clip and its braking clock start immediately.
							const float duration = !matchedTurn && poseIndex == currentClip ? interruptDec.durationSec :
								std::max(interruptDec.durationSec, blendDur);
							stackInertializer.TriggerTransition(displayedPose, duration, deadCfg);
						} else if (!stopBlend) {
							if (interruptDec.useDeadBlend) {
								blendStack.FreezeDemotedBlendIn();
							}
							auto& incoming = blendStack.PushClip(
								currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
								initRate, blendDur, initOrientWarpCw,
								matchedTurn ? BlendCurve::kQuadraticInOut : responsivePlant ? BlendCurve::kResponsive : BlendCurve::kQuintic,
								initElapsed, runningStop ? 4.0f / 3.0f : upperProfileScale,
								Matching::MotionMatcher::RootBlendScale(nextClip, query));
							incoming.poseIndex = poseIndex;
							incoming.sprintPlant = matchedTurn && query.SprintPlant(nextClip);
							if (!combatMode && !lowerBodyOnly) BrakeOutgoingSprint(blendStack, db, nextClip, query);
							if (!entering && !inertializer.IsActive() && blendStack.LastEvictedWeight() >= 0.03f) {
								stackInertializer.TriggerTransition(displayedPose, 0.09f);
							}
						}
					}
				}

#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (stanceChanged && stanceLogCount < 12) {
					++stanceLogCount;
					const char* clipName = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
						? db.clips[static_cast<std::size_t>(currentClip)].name.c_str()
						: "<none>";
					const float clipFrame = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
						? (localTimeSec * db.clips[static_cast<std::size_t>(currentClip)].fps)
						: 0.0f;
					REX::INFO("[Locomotion] Stance -> {} (mode={}, spd={:.2f} m/s, clip='{}', f={:.1f})",
						ctx.isSneaking ? "CROUCH" : "STAND",
						combatMode ? "combat" : "holstered",
						query.actualSpeedXY,
						clipName,
						clipFrame);
				}
#endif

				if (!combatMode && !lowerBodyOnly && !entering && !switchedClip) {
					std::int32_t breakClip = -1;
					const bool curCrouchIdle = curClipPtr && curClipPtr->isCrouch;
					if (idleBreak.Tick(curIsIdleLoop, hasMoveIntent || wall.Blocked(), query.actualSpeedXY, deltaTime, breakClip, {}, curCrouchIdle)) {
						currentClip = breakClip;
						localTimeSec = 0.0f;
						lastSwitchSec = ctx.nowSec;
						switchedClip = true;
						const auto& nextClip = db.clips[static_cast<std::size_t>(breakClip)];
						blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.48f);
						footLock.SoftReleasePins();
					}
				}
			}

			if (static_cast<std::size_t>(currentClip) >= db.clips.size() || blendStack.Empty()) {
				return nullptr;
			}

			// 5. Sample active BlendStack slots into per-slot SoA buffers and extract per-slot mocap features.
			const auto& activeClip = db.clips[static_cast<std::size_t>(currentClip)];
			ozz::animation::BlendingJob::Layer blendLayers[BlendStack::kMaxSlots]{};
			std::size_t singleSlotIdx = 0;
			std::size_t sampledCount = 0;

			struct SlotFeatures
			{
				bool  sampled = false;
				float rootSpeed = 0.0f;
				float yawRateCcw = 0.0f;
				float dispX = 0.0f;
				float dispY = 0.0f;
				float enableWarping = 0.0f;
			};
			SlotFeatures slotFeat[BlendStack::kMaxSlots]{};

			out = {};
			float featureWeightSum = 0.0f;

			auto& slots = blendStack.MutableSlots();
			const bool useBlendProfile = !combatMode && !lowerBodyOnly && blendStack.HasSplitUpperWeights() &&
			                             (ozzBlendTierFactor.size() == static_cast<std::size_t>(clips.skeleton->num_soa_joints()));
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOzzSampleSlots);
				for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
					const auto& slot = slots[slotIdx];
					const float effectiveSlotWeight = useBlendProfile ? std::max(slot.weight, slot.upperWeight) : slot.weight;
					if (!slot.active || effectiveSlotWeight <= 1e-4f) continue;
					if (!SampleClipIntoSoa(slotIdx, slot.poseIndex, slot.localTimeSec, slotSoa[slotIdx])) {
						continue;
					}
					blendLayers[sampledCount].transform = ozz::make_span(slotSoa[slotIdx]);
					if (useBlendProfile) {
						const float wLow = std::max(0.0f, slot.weight);
						const float wUp = std::max(0.0f, slot.upperWeight);
						auto& jw = slotJointWeights[slotIdx];
						FillSplitJointWeights(ozzBlendTierFactor, wLow, wUp, jw);
						SetRootBlendWeight(jw, comOzzIndex, slot.rootWeight);
						blendLayers[sampledCount].weight = 1.0f;
						blendLayers[sampledCount].joint_weights = ozz::make_span(jw);
					} else {
						blendLayers[sampledCount].weight = slot.weight;
						blendLayers[sampledCount].joint_weights = {};
					}
					singleSlotIdx = slotIdx;
					++sampledCount;

					const auto& sc = db.clips[static_cast<std::size_t>(slot.clipIndex)];
					const float ef = slot.localTimeSec * sc.fps;
					const auto  sf0 = static_cast<std::uint32_t>(
						std::clamp<int>(static_cast<int>(std::floor(ef)), 0, static_cast<int>(sc.frameCount) - 1));
					const std::uint32_t sf1 = sc.isLoop
						? ((sf0 + 1u) % sc.frameCount)
						: std::min<std::uint32_t>(sf0 + 1u, sc.frameCount - 1u);
					const float sfrac = std::clamp(ef - static_cast<float>(sf0), 0.0f, 1.0f);
					const auto& m0 = db.frames[sc.startFrameIndex + sf0];
					const auto& m1 = db.frames[sc.startFrameIndex + sf1];

					auto& sf = slotFeat[slotIdx];
					sf.sampled = true;
					sf.rootSpeed = m0.rootSpeedXY + (m1.rootSpeedXY - m0.rootSpeedXY) * sfrac;
					sf.dispX = m0.trajPosXY[1][0] + (m1.trajPosXY[1][0] - m0.trajPosXY[1][0]) * sfrac;
					sf.dispY = m0.trajPosXY[1][1] + (m1.trajPosXY[1][1] - m0.trajPosXY[1][1]) * sfrac;
					sf.enableWarping = m0.enableWarping + (m1.enableWarping - m0.enableWarping) * sfrac;

					const float w = slot.weight;
					out.clipRootSpeed += sf.rootSpeed * w;
					const auto& take = db.clips[slot.poseIndex];
					const auto& p0 = db.frames[take.startFrameIndex + std::min(sf0, take.frameCount - 1)];
					const auto& p1 = db.frames[take.startFrameIndex + std::min(sf1, take.frameCount - 1)];
					sf.yawRateCcw = p0.rootYawRate + (p1.rootYawRate - p0.rootYawRate) * sfrac;
					out.contactL += (p0.contactL + (p1.contactL - p0.contactL) * sfrac) * w;
					out.contactR += (p0.contactR + (p1.contactR - p0.contactR) * sfrac) * w;
					out.enableWarping += sf.enableWarping * w;
					out.disableAdditiveLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * sfrac) * w;
					featureWeightSum += w;
				}
			}
			if (sampledCount == 0) {
				return nullptr;
			}

			// 6. TurnPhaseMatcher + Per-Slot Dynamic PlayRate + SmoothMover root-motion publication.
			const bool hasMoveInput = hasMoveIntent;
			const float desiredWorldYaw = hasMoveInput
				? Math::Wrap2Pi(ctx.cameraYawRad + std::atan2(ctx.input.moveX, ctx.input.moveY))
				: preVisualHeading;
			out.hasMoveInput = hasMoveInput;
			out.desiredWorldYaw = desiredWorldYaw;
			out.effectiveReversal = effectiveReversal;

			if (entering) {
				turnPhase.Reset();
			}
			const std::uint32_t turnExitFrame = activeClip.isTurn
				? Matching::MotionMatcher::TurnExitFrame(activeClip, query)
				: 44u;
			const float trajVx = trajectory.SmoothedVelX();
			const float trajVy = trajectory.SmoothedVelY();
			const float trajSpd = Math::FastHypot(trajVx, trajVy);
			const float velDotDesired = (trajSpd > 0.25f && hasMoveInput)
				? std::clamp((trajVx * std::sin(desiredWorldYaw) + trajVy * std::cos(desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
				: 1.0f;
			const float remDesiredTurnCw = Math::WrapPi(query.crouchPivotHeading.value_or(desiredWorldYaw) - preVisualHeading);

			const auto* turnSlot = blendStack.PrimarySlot();
			const bool sprintPlant = turnSlot && turnSlot->sprintPlant;
			auto turnCfg = feelCfg.TurnTiming(db, activeClip, sprintPlant);
			turnCfg.finishAtRest = query.crouchPivotHeading.has_value() && activeClip.isCrouch;
			out.turnMatch = turnPhase.Update(
				db, currentClip, activeClip, localTimeSec, turnExitFrame,
				query.smoothedSpeedXY, velDotDesired, remDesiredTurnCw, deltaTime, turnCfg);

			const bool phaseMatchActive = !combatMode && !airStep.ownsPose && !slideStep.ownsPose && out.turnMatch.active && activeClip.isTurn180;
			// Proportional yaw-warp scale for Combat Stand_Turn: scales GASP's authored rootYawRate
			// cleanly within [0.65, 1.30] so visual feet land dead-on cameraYaw by the end of Step 1
			// while Step 2 replants cleanly in world space.
			float standTurnYawScale = 1.0f;
			if (combatMode && activeClip.isStandTurn && !airStep.ownsPose && !slideStep.ownsPose) {
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(localTimeSec * activeClip.fps)),
					0, static_cast<int>(activeClip.frameCount) - 1));
				const float remClipCw = -db.frameRemainingYawCcw[activeClip.startFrameIndex + curF];
				const float capCamErr = Math::WrapPi(ctx.cameraYawRad - ctx.headingRad);
				const float targetYaw = (std::abs(capCamErr) > OffsetRootBoneController::kMaxCombatComFromCapRad &&
				                         std::abs(query.headingYawRateCw) < 0.50f &&
				                         std::abs(query.camYawRateCw) < 0.50f)
					? Math::Wrap2Pi(ctx.headingRad + std::clamp(
						capCamErr,
						-OffsetRootBoneController::kMaxCombatComFromCapRad,
						OffsetRootBoneController::kMaxCombatComFromCapRad))
					: ctx.cameraYawRad;
				const float remCamCw = Math::WrapPi(targetYaw - preVisualHeading);
				if (std::abs(remClipCw) > 0.08f) {
					if (remCamCw * remClipCw > 0.0f) {
						standTurnYawScale = std::clamp(remCamCw / remClipCw, 0.65f, 1.30f);
					} else {
						standTurnYawScale = 0.65f;
					}
				}
			}

			float primaryYawRateCcw = 0.0f;
			GroundedYawBlend rootYaw;
			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (slotFeat[slotIdx].sampled && slots[slotIdx].isPrimary) {
					primaryYawRateCcw = slotFeat[slotIdx].yawRateCcw;
					break;
				}
			}

			for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
				if (!slotFeat[slotIdx].sampled) continue;
				const auto& sc = db.clips[static_cast<std::size_t>(slots[slotIdx].clipIndex)];
				const bool isFadingOut = !slots[slotIdx].isPrimary;
				const bool useTurnRate = slots[slotIdx].isPrimary && phaseMatchActive;
				float slotTargetRate = 1.0f;
				float slotSmoothHalfLife = 0.080f;
				if (!isFadingOut && curve.clip >= 0 && slots[slotIdx].clipIndex == curve.clip) {
					slotTargetRate = curve.rate;
					slotSmoothHalfLife = 0.025f;
				} else if (sc.isJump) {
					if (airStep.isLandingPose && sc.jumpTargetGait >= 1u && slotFeat[slotIdx].rootSpeed > 0.5f) {
						// Match UE 5.8 GASP Get_DynamicPlayRate on moving Land_* clips so running/sprinting
						// recovery strides track actual capsule speed cleanly instead of ice-skating at 0.99x.
						const float speedRate = std::clamp(
							Matching::MotionMatcher::ComputePlayRate(query.actualSpeedXY, slotFeat[slotIdx].rootSpeed),
							0.88f, 1.28f);
						slotTargetRate = std::clamp(speedRate * std::clamp(airStep.playRate, 0.85f, 1.12f), 0.85f, 1.28f);
					} else {
						slotTargetRate = airStep.ownsPose ? airStep.playRate : 1.0f;
					}
					slotSmoothHalfLife = 0.050f;
				} else if (sc.isSlide) {
					const bool movingSlideExit =
						slideStep.isExitingPose &&
						(sc.slideKind == Matching::SlideClipKind::kOutWalk ||
						 sc.slideKind == Matching::SlideClipKind::kOutCrouch ||
						 sc.slideKind == Matching::SlideClipKind::kOutRun ||
						 sc.slideKind == Matching::SlideClipKind::kOutSprint);
					if (movingSlideExit && slotFeat[slotIdx].rootSpeed > 0.5f && query.actualSpeedXY > 0.35f) {
						slotTargetRate = std::clamp(
							Matching::MotionMatcher::ComputePlayRate(query.actualSpeedXY, slotFeat[slotIdx].rootSpeed, 0.85f, 1.30f),
							0.85f, 1.30f);
					} else {
						slotTargetRate = slideStep.ownsPose ? slideStep.playRate : 1.0f;
					}
					slotSmoothHalfLife = 0.050f;
				} else if (sc.isStandTurn && !combatMode) {
					slotTargetRate = 1.0f;
				} else if (sc.isStandTurn) {
					const float urgency = std::max(
						std::abs(query.camYawRateCw) / 2.20f,
						std::abs(query.camErrCw) / 1.40f);
					slotTargetRate = std::clamp(0.95f + std::max(0.0f, urgency - 0.85f) * 0.45f, 0.95f, 1.85f);
					slotSmoothHalfLife = 0.055f;
				} else if (useTurnRate) {
					slotTargetRate = out.turnMatch.playRate;
					slotSmoothHalfLife = 0.045f;
				} else if (slots[slotIdx].isPrimary && sc.isStop && !sc.isMicroStep && !hasMoveInput &&
				           query.predictedStopDistM >= 0.0f && sc.stopZeroSpeedFrame > 0u) {
					// Use the same clock at selection and on every subsequent tick.
					slotTargetRate = Matching::MotionMatcher::StopPlayRate(
						db, sc, slots[slotIdx].localTimeSec, deltaTime, query, combatMode);
					slotSmoothHalfLife = 0.045f;
				} else {
					const float slotF = slots[slotIdx].localTimeSec * sc.fps;
					const bool slotIsRefacePivot =
						sc.isStart && sc.turnDir != 0 &&
						(std::abs(remDesiredTurnCw) > 0.30f || (slotF < 14.0f && query.actualSpeedXY >= 0.08f));
					slotTargetRate = Matching::MotionMatcher::ComputeGroundedPlayRate(
						query.actualSpeedXY, slotFeat[slotIdx].rootSpeed, query.speedScale,
						combatMode, sc.isStart, sc.isLoop, hasMoveInput, velDotDesired,
						isFadingOut, sc.isStop || sc.isMicroStep, query.crispStops,
						slotIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(sc, query, combatMode));
					if (isFadingOut && slotTargetRate < slots[slotIdx].playRate) {
						slotSmoothHalfLife = 0.035f;
					}
				}
				blendStack.UpdateSlotPlayRate(slotIdx, slotTargetRate, deltaTime, slotSmoothHalfLife);
				if (slots[slotIdx].isPrimary) {
					playRate = slots[slotIdx].playRate;
				}
				const float w = slots[slotIdx].weight;
				const float yawScale = (slots[slotIdx].isPrimary && activeClip.isTurn)
					? out.turnMatch.yawScale
					: ((slots[slotIdx].isPrimary && activeClip.isStandTurn) ? standTurnYawScale : 1.0f);
				out.effectiveRootSpeed += slotFeat[slotIdx].rootSpeed * slots[slotIdx].playRate * w;
				// Never let a fading-out opposite-direction clip (e.g. outgoing Run_Turn_R_180 or
				// Reface_Start_180_R) inject stale opposite-sign root yaw into OffsetRootBone after
				// switching into a new direction or straight loop.
				float slotYawCcw = slotFeat[slotIdx].yawRateCcw * yawScale * slots[slotIdx].playRate;
				// The movement controller follows the stop's absolute heading. Never
				// apply that turn a second time through a fading pose slot.
				if (sc.RefacingStop() || (sc.isStandTurn && !combatMode)) slotYawCcw = 0.0f;
				if (!combatMode && isFadingOut && std::abs(slotYawCcw) > 0.10f) {
					const bool opposesCapsule = (query.capsuleTurnDir != 0) &&
					                            ((-slotYawCcw) * static_cast<float>(query.capsuleTurnDir) < 0.0f);
					const bool opposesPrimary = (std::abs(primaryYawRateCcw) > 0.35f) &&
					                            (slotYawCcw * primaryYawRateCcw < 0.0f);
					if (opposesCapsule || opposesPrimary) {
						slotYawCcw = 0.0f;
					}
				}
				const float yawWeight = query.matchPivotTiming && activeClip.isTurn && useBlendProfile ?
					slots[slotIdx].rootWeight : w;
				out.effectiveYawRateCcw += slotYawCcw * yawWeight;
				rootYaw.Add(sc, useBlendProfile ? slots[slotIdx].rootWeight : w, slotYawCcw,
					slots[slotIdx].localTimeSec, remDesiredTurnCw,
					feelCfg.mover.smoothCamera && !combatMode);
			}
			if (featureWeightSum > 1e-4f) {
				const float invW = 1.0f / featureWeightSum;
				out.clipRootSpeed *= invW;
				out.effectiveRootSpeed *= invW;
				out.effectiveYawRateCcw *= invW;
				out.contactL *= invW;
				out.contactR *= invW;
				out.enableWarping *= invW;
				out.disableAdditiveLeans *= invW;
			}

			if ((!activeClip.isStop && !activeClip.isStandTurn) || hasMoveInput || combatMode || airStep.ownsPose || slideStep.ownsPose || ctx.isSneaking) {
				stopRotation = {};
			} else if (switchedClip) {
				stopRotation.Begin(db, activeClip, query.stopFacing, ctx.headingRad, localTimeSec);
			}
			if (airStep.isLandingPose && activeClip.isJump && activeClip.jumpTargetGait == 0u) {
				// Standing / neutralized landing absorption: keep feet planted during the brief Land_Stand
				// impact squat instead of accelerating across 0 m/s planted feet when WASD is held.
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kLandHold, 0.0f, false);
			} else if (airStep.ownsPose || slideStep.ownsPose || wall.Blocked()) {
				// A visual stop against a wall must never drive a physical stop or turn.
				Movement::Directional::ClearRootMotionDrive();
			} else if (phaseMatchActive && turnCfg.finishAtRest) {
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kCrouchStopFacing,
					0.0f, false, -out.effectiveYawRateCcw, true, *query.crouchPivotHeading);
			} else if (phaseMatchActive) {
				const float curClipF = localTimeSec * activeClip.fps;
				const bool clipPostApex = curClipF >= static_cast<float>(turnPhase.CachedApexFrame());
				const float scaledClipYawCw = -out.effectiveYawRateCcw;
				Movement::Directional::UpdateRootMotionDrive(
					query.steerSprint ? Movement::RootMotionMode::kSteeredTurn180 : Movement::RootMotionMode::kTurn180,
					out.effectiveRootSpeed,
					clipPostApex,
					scaledClipYawCw,
					out.turnMatch.remainingClipYawRad >= 0.08f);
			} else if (stopRotation.Active()) {
				const float heading = stopRotation.HeadingAt(db, activeClip, localTimeSec + deltaTime * playRate);
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (stopDebouncePending && !hasMoveInput && query.stopFacing.coastCw != 0.0f) {
				// Continue the current curve while waiting for a real release.
				// Only the selected clip may finish a turn toward the last movement input.
				const float heading = ctx.headingRad + query.stopFacing.Coast(deltaTime);
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (activeClip.isMicroStep && !hasMoveInput) {
				// Micro-steps are 0.6 m authored impulse steps; keep root-motion coupling active.
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStop, out.effectiveRootSpeed, false);
			} else if (activeClip.isStop && !hasMoveInput &&
			           (activeClip.stopZeroSpeedFrame == 0u || query.predictedStopDistM < 0.0f)) {
				// Fallback when a Stop clip lacks distance-matching metadata.
				Movement::Directional::UpdateRootMotionDrive(Movement::RootMotionMode::kStop, out.effectiveRootSpeed, false);
			} else {
				// SmoothMover controls braking distance. Feeding the warped stop back
				// into the mover would create a feedback loop.
				Movement::Directional::ClearRootMotionDrive();
			}

			// Compute the root offset before blending so each slot can warp from its
			// own displacement and enable_warping curve. Rotation about COM's Z axis
			// commutes with the root offset applied after the blend.
			out.entering = entering;
			out.combatFreeOrbit = combatNoBodyTwist;
			out.switchedClip = switchedClip;
			if (entering) {
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(ctx.headingRad);
				offsetRoot.SyncCapsulePosition(ctx.capsulePos.x, ctx.capsulePos.y);
				out.offsetRootCw = 0.0f;
			} else if (combatMode) {
				const bool combatSnapAlign = Movement::Directional::IsCombatSnapAlignActive();
				const bool stationaryGrounded = !combatSnapAlign && !hasMoveInput && (query.actualSpeedXY < 0.30f) &&
				                                !airStep.ownsPose && !slideStep.ownsPose && !activeClip.isStop && !activeClip.isMicroStep;
				if (stationaryGrounded) {
					// Mask the capsule's initial wind-up and pivot around the planted foot.
					// Let the offset decay during free orbit and stationary lowered-weapon look-back.
					out.offsetRootCw = offsetRoot.UpdateCombatStationary(
						ctx.headingRad,
						ctx.cameraYawRad,
						activeClip.isStandTurn ? out.effectiveYawRateCcw : 0.0f,
						activeClip.isStandTurn,
						query.camYawRateCw,
						deltaTime,
						1.31f,
						combatNoBodyTwist,
						loweredWeapon);
				} else {
					auto moveCfg = feelCfg.offsetRoot;
					moveCfg.idleHalfLifeSec = 0.075f;
					out.offsetRootCw = offsetRoot.Update(
						ctx.headingRad,
						0.0f,
						1.0f,
						OffsetRootMode::kInterpolate,
						false,
						deltaTime,
						moveCfg,
						/*isIdleOrStopping=*/true);
				}
			} else if (airStep.isAirbornePose || slideStep.isSlidingPose) {
				out.offsetRootCw = offsetRoot.Update(
					ctx.headingRad,
					0.0f,
					1.0f,
					OffsetRootMode::kInterpolate,
					false,
					deltaTime,
					feelCfg.offsetRoot,
					/*isIdleOrStopping=*/true);
			} else {
				const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                              activeClip.isStop || activeClip.isStandTurn || activeClip.isMicroStep ||
				                              airStep.isLandingPose || slideStep.isExitingPose;
				rootYaw.Resolve(activeClip, effectiveReversal, out.hasMoveInput, query.actualSpeedXY,
					airStep.isLandingPose || slideStep.isExitingPose, out.effectiveYawRateCcw, query.preparingWalkCut, query.steerSprint, sprintPlant);
				const bool allowWideOffset = !airStep.isLandingPose && !slideStep.isExitingPose && (
					effectiveReversal || (activeClip.isTurn && (activeClip.isTurn180 ||
						(query.springStops && activeClip.gait == Matching::ClipGait::kWalk))) || activeClip.isStart);
				const float curveLagFrac = feelCfg.CurveLag(!isIdleOrStopping && out.hasMoveInput, query.actualSpeedXY);
				auto offRootCfg = feelCfg.RootRotation(activeClip, stopRotation.plan, sprintPlant);
				if (lowerBodyOnly) {
					// Keep lower-body COM yaw comfortably inside the 4-bone waist-bridge envelope
					// relative to Starfield's live lowered-weapon chest (prevents torso shear on 180° pivots).
					offRootCfg.maxOffsetTurnRad = std::min(offRootCfg.maxOffsetTurnRad, 0.88f);
					offRootCfg.maxOffsetNormalRad = std::min(offRootCfg.maxOffsetNormalRad, 0.62f);
				}
				out.offsetRootCw = offsetRoot.UpdateBlended(
					ctx.headingRad,
					rootYaw.authoredRateCcw,
					rootYaw.authoredWeight,
					allowWideOffset,
					deltaTime,
					offRootCfg,
					isIdleOrStopping,
					curveLagFrac,
					query.steerSprint || (stopRotation.plan.fromTurn && stopRotation.Active()) || stackInertializer.IsActive(),
					!out.hasMoveInput && (query.stopFacing.cameraBrake || stopRotation.plan.cameraBrake));
			}
			out.postVisualHeading = offsetRoot.VisualWorldHeading(ctx.headingRad);

			const int numJoints = clips.NumJoints();
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOffsetRootAndOrientWarp);
				OrientationWarper::Config slotOrientCfg{};
				if (combatMode) slotOrientCfg.maxWarpRad = 0.26f;
				else if (lowerBodyOnly) slotOrientCfg.maxWarpRad = 0.45f;
				for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
					if (!slotFeat[slotIdx].sampled) continue;
					const auto& sc = db.clips[static_cast<std::size_t>(slots[slotIdx].clipIndex)];
					const bool sprintSlot = sc.RequiresGroundSelector() && bank.sprintCurve.Owns(slots[slotIdx].clipIndex);
					const float slotOrientWeight = (sc.RefacingStop() || (sc.isTurn && sc.isTurn180) || sc.isPivot || sc.isBoxCut || sc.isStandTurn ||
					                                (sc.isJump && airStep.isAirbornePose) || sc.isSlide)
						? 0.0f
						: std::clamp(slotFeat[slotIdx].enableWarping, 0.0f, 1.0f);
					const float slotWarpCw = OrientationWarper::StepWarpAngle(
						slots[slotIdx].orientWarpCw,
						trajVx, trajVy,
						out.postVisualHeading,
						sprintSlot ? 0.0f : slotFeat[slotIdx].dispX, sprintSlot ? 1.0f : slotFeat[slotIdx].dispY,
						slotOrientWeight, deltaTime, slotOrientCfg, &slots[slotIdx].hipWarpCw,
						!combatMode && !lowerBodyOnly && !airStep.ownsPose && !slideStep.ownsPose &&
							slots[slotIdx].UseHipWarp(query.cameraSteering, query.steerSprint && sc.isTurn));
					// Remove authored travel once, including while the old clip fades.
					// Filtering the Diamond's fast tangent would leave the feet moving sideways.
					const float tangent = sprintSlot ? bank.sprintCurve.HeadingCw(slots[slotIdx].clipIndex,
						slots[slotIdx].localTimeSec * sc.fps) : 0.0f;
					AlignSprintPivot(slotSoa[slotIdx], clips.restPose, spineChain, sc, slots[slotIdx].steeredTurn, slots[slotIdx].sprintPlant);
					ApplySteeringWarpToSoa(slotSoa[slotIdx], numJoints, spineChain, slotWarpCw - tangent,
						*slots[slotIdx].hipWarpCw);
					out.orientWarpCw += slotWarpCw * slots[slotIdx].weight;
				}
				if (featureWeightSum > 1e-4f) {
					out.orientWarpCw /= featureWeightSum;
				}
			}

			// 7. SIMD SoA blend of pre-warped slots + single AoS unpack + Dead Blending entry transition.
			auto unpackBlendedInto = [&](std::vector<Matching::InertialPoseJoint>& dst) noexcept {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverBlendAndUnpack);
				if (sampledCount == 1) {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, dst);
					return;
				}
				ozz::animation::BlendingJob blendJob;
				blendJob.threshold = 0.01f;
				blendJob.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
				blendJob.rest_pose = clips.skeleton->joint_rest_poses();
				blendJob.output = ozz::make_span(blendedSoa);
				if (blendJob.Run()) {
					UnpackSoaToAoS(blendedSoa, numJoints, dst);
				} else {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, dst);
				}
			};

			if (entering) {
				unpackBlendedInto(targetPose);
				float entryBlendSec = combatMode ? 0.16f : 0.22f;
				if (mode == DriveMode::kInactive) {
					if (useExternalHandback) {
						inertializer.SeedDisplayed(externalHandbackPose);
						float hintSec = -1.0f;
						if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
							entryBlendSec = hintSec;
						}
					} else {
						CaptureLivePose(localBuf);
						inertializer.SeedDisplayed(livePose);
					}
				} else if (useExternalHandback) {
					float hintSec = -1.0f;
					if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
						entryBlendSec = hintSec;
					}
				}
				armClearance.BeginHandback(useExternalHandback && !lowerBodyOnly ? entryBlendSec : 0.0f);
				handbackFeet.Begin(useExternalHandback && !lowerBodyOnly ? entryBlendSec : 0.0f);
				hasExternalHandbackPose = false;
				hasExternalHandbackFeet = false;
				stackInertializer.Reset();
				leanAndLook.Reset();
				idleBreak.Reset();
				footstepCtrl.Reset();
				hasPoseHistory = false;
				mode = DriveMode::kActive;
				if (entryBlendSec <= 0.001f) {
					inertializer.Reset();
					displayedPose = targetPose;
				} else {
					inertializer.TriggerTransition(targetPose, entryBlendSec);
					inertializer.Update(targetPose, deltaTime, displayedPose, /*recordHistory=*/false);
				}
			} else {
				if (switchedClip) {
					if (releasePinsOnSwitch || activeClip.isTurn || activeClip.isStart ||
					    activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
					    activeClip.isStop || activeClip.isMicroStep ||
					    activeClip.gait == Matching::ClipGait::kIdle) {
						footLock.SoftReleasePins();
					} else {
						footLock.ClearAwaitingLift();
					}
				}
				if (inertializer.IsActive()) {
					unpackBlendedInto(targetPose);
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerUpdate);
						inertializer.Update(targetPose, deltaTime, displayedPose, /*recordHistory=*/false);
					}
					stackInertializer.Reset();
				} else if (stackInertializer.IsActive()) {
					unpackBlendedInto(targetPose);
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerUpdate);
						stackInertializer.Update(targetPose, deltaTime, displayedPose, /*recordHistory=*/false);
					}
				} else {
					unpackBlendedInto(displayedPose);
				}
			}

			// Record pure PRE-WARP displayedPose (exact unwarped .mmdb / BlendStack space) into
			// stackInertializer so any BlendStack slot-#5 eviction Dead-Blend operates strictly in
			// pre-warp space and NEVER double-applies OffsetRootBone / AdditiveLean / FootLockIK.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerRecord);
				const auto& preWarpRecordIdx = IsLowerBodyOnlyBankMode(activeBankMode)
					? binding.lowerAndWaistOzzIndices
					: binding.drivenOzzIndices;
				stackInertializer.RecordFinalDisplayedPose(displayedPose, deltaTime, preWarpRecordIdx.data(), preWarpRecordIdx.size());
			}

			// Record live post-BlendStack / post-Inertializer PoseHistory in exact unwarped .mmdb space
			// (UE 5.8 AnimNode_PoseHistory equivalent) for next frame's MotionMatcher & Airborne queries.
			if (leftLegChain.Valid() && rightLegChain.Valid()) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverPoseHistoryFk);
				const LegFkSnapshot histL = ComputeLegFk(displayedPose, leftLegChain);
				const LegFkSnapshot histR = ComputeLegFk(displayedPose, rightLegChain);
				if (hasPoseHistory && deltaTime > 1e-3f && deltaTime < 0.25f) {
					const float invDt = 1.0f / deltaTime;
					auto blendVel = [&](RigMath::Vec3& vel, const RigMath::Vec3& cur, const RigMath::Vec3& prev) noexcept {
						const float vx = std::clamp((cur.x - prev.x) * invDt, -8.0f, 8.0f);
						const float vy = std::clamp((cur.y - prev.y) * invDt, -8.0f, 8.0f);
						const float vz = std::clamp((cur.z - prev.z) * invDt, -8.0f, 8.0f);
						vel.x += (vx - vel.x) * 0.70f;
						vel.y += (vy - vel.y) * 0.70f;
						vel.z += (vz - vel.z) * 0.70f;
					};
					blendVel(poseHistLFootVel, histL.footPos, poseHistLFoot);
					blendVel(poseHistRFootVel, histR.footPos, poseHistRFoot);
					blendVel(poseHistHipsVel, histL.hipsPos, poseHistHips);
				} else {
					poseHistLFootVel = {};
					poseHistRFootVel = {};
					poseHistHipsVel = {};
				}
				poseHistLFoot = histL.footPos;
				poseHistRFoot = histR.footPos;
				poseHistHips = histL.hipsPos;
				hasPoseHistory = true;
			}
			return &activeClip;
		}

		// Applies live bone-length calibration, UE 5.8 GASP Pose Warping (OffsetRootBone rot+XY,
		// OrientationWarper, AdditiveLeanAndLook, ArmClearance), native Starfield TerrainProbe +
		// FootLockIK, post-warp history recording, rig->local stamping, and returns any pending
		// GASP contact-edge footstep to dispatch after releasing m_impl->lock.
		[[nodiscard]] Audio::FootstepKind ApplyPoseWarpingAndIK(
			const RE::BGSModelNode*        modelNode,
			float*                         localBuf,
			const FrameContext&            ctx,
			float                          deltaTime,
			bool                           combatMode,
			bool                           lowerBodyOnly,
			const Config::FeelProfile&     feelCfg,
			const AirborneStepResult&      airStep,
			const SlideStepResult&         slideStep,
			float                          impactPenetrationM,
			const Matching::QueryFeatures& query,
			const Matching::ClipEntry&     activeClip,
			const SampledFrame&            sampled) noexcept
		{
			const auto& db = ActiveBank().Motion().Database();

			// Sync non-COM bone local translations directly from rig->local (skips 66x MatrixToUnitQuat).
			for (const auto& b : binding.bones) {
				if (!b.writeTranslation && b.ozzIndex < displayedPose.size()) {
					const float* slot = localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
					auto& dst = displayedPose[b.ozzIndex];
					dst.pos[0] = slot[12];
					dst.pos[1] = slot[13];
					dst.pos[2] = slot[14];
				}
			}

			// One-time per-rig leg-length scale calibration around Starfield ankle height.
			if (!heightScaleComputed && leftLegChain.Valid() && comOzzIndex < displayedPose.size()) {
				const float liveSpan = MeasureLegSpan(displayedPose, leftLegChain);
				if (restLegSpan > 0.2f && liveSpan > 0.2f) {
					liveHeightScale = std::clamp(liveSpan / restLegSpan, 0.85f, 1.15f);
					heightScaleComputed = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
					if (!loggedLegCalib) {
						loggedLegCalib = true;
						REX::INFO("[PoseDiag] Leg span calibration: live={:.4f}m rest={:.4f}m -> heightScale={:.4f}",
							liveSpan, restLegSpan, liveHeightScale);
					}
#endif
				}
			}
			if (comOzzIndex < displayedPose.size() && std::abs(liveHeightScale - 1.0f) > 0.002f) {
				constexpr float kSfAnkleZ = 0.1154f;
				auto& com = displayedPose[comOzzIndex];
				com.pos[0] *= liveHeightScale;
				com.pos[1] *= liveHeightScale;
				com.pos[2] = kSfAnkleZ + (com.pos[2] - kSfAnkleZ) * liveHeightScale;
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			CaptureBoneTraceStage(ctx.boneTrace, Telemetry::BoneTraceStage::kPostBlend);
#endif
			// Compensate Havok's transient 1-frame floor penetration (-6..-12 cm dip + rebound pop)
			// at touchdown so world hips compress monotonically onto the floor like UE 5.8's continuous sweep.
			float appliedPenCompM = 0.0f;
			if (comOzzIndex < displayedPose.size() &&
			    airStep.isLandingPose &&
			    airStep.landingElapsedSec < 0.08f &&
			    impactPenetrationM > 0.005f) {
				const float penFade = 1.0f - std::clamp((airStep.landingElapsedSec - 0.03f) / 0.05f, 0.0f, 1.0f);
				appliedPenCompM = std::clamp(impactPenetrationM, 0.0f, 0.15f) * penFade;
				displayedPose[comOzzIndex].pos[2] += appliedPenCompM;
			}

			// Clamp world pelvis yaw, including the hips' authored lag on 135 and
			// 180 degree turns. Clamping only the root lets those rotations add up
			// and twist the spine before upper-body preservation.
			const bool isIdleClip = (activeClip.gait == Matching::ClipGait::kIdle);
			const bool isIdleOrStopping = isIdleClip || activeClip.isStop || activeClip.isMicroStep;
			float offsetRootCw = sampled.offsetRootCw;
			const bool combatSnapAlign =
				combatMode && Movement::Directional::IsCombatSnapAlignActive();
			if (combatMode && !combatSnapAlign && !sampled.entering && !sampled.combatFreeOrbit &&
			    !airStep.ownsPose && !slideStep.ownsPose && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
			    !activeClip.isStop && !activeClip.isMicroStep && ActiveBank().hasIdleHipsRef &&
			    waistBridge.com >= 0 && waistBridge.hips >= 0 &&
			    static_cast<std::size_t>(waistBridge.com) < displayedPose.size() &&
			    static_cast<std::size_t>(waistBridge.hips) < displayedPose.size()) {
				const float* idleHipsRef = ctx.isSneaking
					? ActiveBank().crouchIdleHipsActorRef
					: ActiveBank().standIdleHipsActorRef;
				const float clipHipsYawCw = ComputeClipHipsYawDeltaCw(
					displayedPose[static_cast<std::size_t>(waistBridge.com)].rot,
					displayedPose[static_cast<std::size_t>(waistBridge.hips)].rot,
					idleHipsRef);
				const float pelvisRefYaw = (ctx.weaponState != 0u && ctx.isWeaponLowered)
					? ctx.headingRad
					: ctx.cameraYawRad;
				offsetRootCw = offsetRoot.ClampCombatPelvisTwist(
					ctx.headingRad, pelvisRefYaw, clipHipsYawCw, /*maxPelvisTwistRad=*/0.84f);
			}
			const float postVisualHeading = offsetRoot.VisualWorldHeading(ctx.headingRad);
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const float orientWarpCw = sampled.orientWarpCw;
#endif
			if (comOzzIndex < displayedPose.size()) {
				SlideController::ApplySlopePitchToPose(displayedPose, comOzzIndex, slideStep.slopePitchRad);
				offsetRoot.ApplyToPose(displayedPose, static_cast<int>(comOzzIndex));
			}

			// Stage 2: OffsetRootBone XY Translation (Holstered full budget; Combat tight & ADS-faded to 0cm
			// so crosshair/cover stay exact while hipfire Starts/Stops/Pivots/BoxCuts stay grounded)
			// + Holstered-Only Upper-Body Pose Warping (AdditiveLeanAndLook, ArmClearance).
			float offsetRootPosM = 0.0f;
			if (combatMode) {
				auto combatPosCfg = feelCfg.offsetRoot;
				combatPosCfg.maxPosOffsetTurnM = 0.12f;
				combatPosCfg.maxPosOffsetNormalM = 0.07f;
				combatPosCfg.maxPosOffsetIdleM = 0.03f;
				combatPosCfg.posAccumulateHalfLifeSec = 0.10f;
				combatPosCfg.posInterpolateHalfLifeSec = 0.065f;
				combatPosCfg.posIdleStopHalfLifeSec = 0.055f;

				const bool adsOrAir = airStep.isAirbornePose || slideStep.isSlidingPose || query.walkMode || activeClip.isStandTurn;
				const float speedGapMps = std::abs(query.actualSpeedXY - sampled.effectiveRootSpeed);
				const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.45f;
				const bool activeStopBrake = (activeClip.isStop || activeClip.isMicroStep) && query.actualSpeedXY >= 0.20f;
				const bool accumulatePosOffset = !adsOrAir && !airStep.isLandingPose && !slideStep.isExitingPose && (
					activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart ||
					activeStopBrake || activeClip.isTransition ||
					(speedGapMps > speedGapThresh && query.actualSpeedXY > 0.35f));
				const bool allowWidePosOffset = !adsOrAir && !airStep.isLandingPose && !slideStep.isExitingPose && (
					activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart || activeStopBrake);
				offsetRootPosM = offsetRoot.UpdateTranslation(
					ctx.capsulePos.x, ctx.capsulePos.y,
					adsOrAir ? 0.0f : sampled.effectiveRootSpeed, 1.0f,
					accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					allowWidePosOffset, deltaTime, combatPosCfg,
					adsOrAir || isIdleOrStopping || airStep.isLandingPose || slideStep.isExitingPose);
				if (comOzzIndex < displayedPose.size() && offsetRootPosM > 1e-4f) {
					offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), ctx.headingRad);
				}
			} else {
				if (airStep.isAirbornePose || slideStep.isSlidingPose) {
					offsetRootPosM = offsetRoot.UpdateTranslation(
						ctx.capsulePos.x, ctx.capsulePos.y,
						0.0f, 1.0f,
						OffsetRootMode::kInterpolate,
						false, deltaTime, feelCfg.offsetRoot,
						/*isIdleOrStopping=*/true);
					if (comOzzIndex < displayedPose.size() && offsetRootPosM > 1e-4f) {
						offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), ctx.headingRad);
					}
				} else {
					const float translationSpeed = Matching::MotionMatcher::GetGroundedLimits(activeClip, query, false)
						.TranslationSpeed(sampled.effectiveRootSpeed, query.actualSpeedXY);
					const float speedGapMps = std::abs(query.actualSpeedXY - translationSpeed);
					const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.35f;
					const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
					const bool stoppingDecel = !sampled.hasMoveInput && query.desiredSpeedXY < 0.15f && !activeClip.isMicroStep;
					const bool activeMicroBrake = activeClip.isMicroStep && query.actualSpeedXY >= 0.20f;
					const bool isMovingLand = airStep.isLandingPose && activeClip.jumpTargetGait >= 1u;
					const bool movingLandSettle = isMovingLand && (airStep.landingElapsedSec >= 0.06f);
					// Stop matching already accounts for braking distance. Accumulating
					// translation during debounce or braking makes the pelvis oscillate.
					// The threshold on loops must exceed the normal speed variation within a stride.
					const bool accumulatePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop &&
						!slideStep.isExitingPose && (!airStep.isLandingPose || movingLandSettle) && (
						sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart ||
						activeMicroBrake || activeClip.isTransition || movingLandSettle ||
						(speedGapMps > speedGapThresh && query.actualSpeedXY > 0.25f));
					const bool allowWidePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop &&
						!airStep.isLandingPose && !slideStep.isExitingPose && (
						sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart || activeMicroBrake);
					auto posOffCfg = feelCfg.offsetRoot;
					if (lowerBodyOnly) {
						posOffCfg.maxPosOffsetTurnM = std::min(posOffCfg.maxPosOffsetTurnM, 0.16f);
						posOffCfg.maxPosOffsetNormalM = std::min(posOffCfg.maxPosOffsetNormalM, 0.10f);
						posOffCfg.maxPosOffsetIdleM = std::min(posOffCfg.maxPosOffsetIdleM, 0.05f);
					}
					offsetRootPosM = offsetRoot.UpdateTranslation(
						ctx.capsulePos.x, ctx.capsulePos.y,
						translationSpeed, 1.0f,
						accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						allowWidePosOffset, deltaTime, posOffCfg,
						isIdleOrStopping || stoppingDecel || slideStep.isExitingPose || (airStep.isLandingPose && !isMovingLand));
					if (comOzzIndex < displayedPose.size()) {
						offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), ctx.headingRad);
					}
				}

				if (lowerBodyOnly) {
					leanAndLook.Reset();
				} else {
					auto leanCfg = feelCfg.leanAndLook;
					const bool leaseYieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
					const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
					if (leaseYieldHeadNeck) {
						// Preserve torso banking/pitch while letting an external headtracking / facial
						// behavior graph (or vanilla dialogue look-at) own C_Neck/C_Head cleanly.
						leanCfg.maxLookYawRad = 0.0f;
						leanCfg.maxLookPitchUpRad = 0.0f;
						leanCfg.maxLookPitchDownRad = 0.0f;
						leanCfg.lookPitchGain = 0.0f;
					}
					if (ctx.isSneaking) {
						constexpr float kCrouchLeanScale = 0.25f;
						leanCfg.maxBankRollRad *= kCrouchLeanScale;
						leanCfg.maxAccelPitchRad *= kCrouchLeanScale;
						leanCfg.maxBrakePitchRad *= kCrouchLeanScale;
						leanCfg.mocapLatBaseGain *= kCrouchLeanScale;
						leanCfg.mocapLatSpeedGain *= kCrouchLeanScale;
						leanCfg.mocapLonAccelGain *= kCrouchLeanScale;
					}
					float leanWeight = std::clamp(1.0f - sampled.disableAdditiveLeans, 0.0f, 1.0f);
					leanWeight *= 1.0f - wall.Brace();
					if (airStep.isAirbornePose || slideStep.isSlidingPose) {
						leanWeight = 0.0f;
					} else if (airStep.isLandingPose || slideStep.isExitingPose) {
						leanWeight *= 0.35f;
					} else if (activeClip.isStop || activeClip.isMicroStep ||
					           (!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f)) {
						// Stop clips already author full braking body mechanics; suppress additive braking lean
						// during stop deceleration and stop clips so Responsive's -10..-15 m/s^2 braking never
						// stacks an extra backward whip on top of Walk_Stop / Run_Stop / Sprint_Stop.
						leanWeight = 0.0f;
					} else if (activeClip.isArcLoop) {
						// Curved-arc mocap loops already bake inward curve bank; add subtle 40% speed-coupled lean.
						leanWeight *= 0.40f;
					} else if (activeClip.isTurn) {
						const float turnFloor = activeClip.isTurn180 ? 0.15f : 0.25f;
						const float turnCap = turnFloor + (1.0f - turnFloor) * std::clamp(sampled.enableWarping, 0.0f, 1.0f);
						leanWeight = std::min(leanWeight, turnCap);
					}
					const float postDesiredWorldYaw = sampled.hasMoveInput ? sampled.desiredWorldYaw : postVisualHeading;
					const float aoWeight = leaseYieldHeadNeck
						? 0.0f
						: (slideStep.isSlidingPose ? 0.35f : (airStep.isAirbornePose ? 0.45f : 1.0f));

					// Optional cooperative look target from Character Bus v1.5 (e.g. external NPC gaze or headtracking mods).
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAdditiveLeanAndLook);
					const bool lookTargetAllowed =
						!combatMode && !lowerBodyOnly &&
						!leaseYieldHeadNeck && !leaseYieldUpper &&
						!ctx.isScannerOpen &&
						!curInteractYield.animObjHeld &&
						!curInteractYield.powerCastHeld;
					API::ResolvedLookTarget lookOut{};
					if (lookTargetAllowed) {
						const auto busLook = API::CharacterBus::GetSingleton().QueryLookTarget();
						if (busLook.active) {
							const float capPos[3]{ ctx.capsulePos.x, ctx.capsulePos.y, ctx.capsulePos.z };
							lookOut = API::ResolveLookTarget(busLook, capPos, ctx.isSneaking, postVisualHeading);
						}
					}

					leanAndLook.UpdateAndApply(
						displayedPose, upperBodyChain, postVisualHeading,
						trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
						ctx.cameraYawRad, ctx.cameraPitchRad, postDesiredWorldYaw,
						sampled.hasMoveInput, deltaTime, leanCfg,
						leanLib.IsReady() ? &leanLib : nullptr,
						leanWeight,
						aimOffsetLib.IsReady() ? &aimOffsetLib : nullptr,
						ctx.isSneaking,
						aoWeight,
						lookOut.active,
						lookOut.yawDeg,
						lookOut.pitchDeg,
						lookOut.weight);
				}
			}

			// Compute exact continuous BlendStack weights of active Slope_up/down clips once so
			// both BodyDynamics (excess 30-deg hunch easing) and FootLockIK (crossfade & upright lift)
			// share identical smooth crossfade envelopes.
			float slopeClipWeight = 0.0f;
			float uphillSlopeClipWeight = 0.0f;
			float downhillSlopeClipWeight = 0.0f;
			if (!blendStack.Empty()) {
				for (const auto& sl : blendStack.Slots()) {
					if (!sl.active || sl.weight <= 1e-4f) continue;
					if (sl.clipIndex >= 0 && static_cast<std::size_t>(sl.clipIndex) < db.clips.size()) {
						const std::int8_t sDir = db.clips[static_cast<std::size_t>(sl.clipIndex)].slopeDir;
						if (sDir != 0) {
							slopeClipWeight += sl.weight;
							if (sDir > 0) {
								uphillSlopeClipWeight += sl.weight;
							} else {
								downhillSlopeClipWeight += sl.weight;
							}
						}
					}
				}
				slopeClipWeight = std::clamp(slopeClipWeight, 0.0f, 1.0f);
				uphillSlopeClipWeight = std::clamp(uphillSlopeClipWeight, 0.0f, 1.0f);
				downhillSlopeClipWeight = std::clamp(downhillSlopeClipWeight, 0.0f, 1.0f);
			} else {
				slopeClipWeight = (activeClip.slopeDir != 0) ? 1.0f : 0.0f;
				uphillSlopeClipWeight = (activeClip.slopeDir > 0) ? 1.0f : 0.0f;
				downhillSlopeClipWeight = (activeClip.slopeDir < 0) ? 1.0f : 0.0f;
			}

			// Stage 2a: Grounded Slope Upper-Body Modulation (longitudinal climb/descent pitch &
			// cross-slope equilibrium counter-roll; immediate no-op on flat ground).
			GroundedBodyDynamicsOutput gbdOut{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverGroundedBodyDyn);
				const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool externalUpperYield = leaseYieldUpper ||
				                                curInteractYield.animObjHeld ||
				                                curInteractYield.powerCastHeld;
				const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;

				GroundedBodyDynamicsInput gbdIn{};
				gbdIn.dt = deltaTime;
				gbdIn.groundedActive = !lowerBodyOnly && !externalUpperYield && !airStep.isAirbornePose && !slideStep.isSlidingPose;
				gbdIn.airbornePose = airStep.isAirbornePose;
				gbdIn.isLandingPose = airStep.isLandingPose;
				gbdIn.speedXY = query.actualSpeedXY;
				gbdIn.velX = trajectory.SmoothedVelX();
				gbdIn.velY = trajectory.SmoothedVelY();
				gbdIn.visualWorldHeadingRad = postVisualHeading;
				gbdIn.offsetRootYawCw = offsetRootCw;
				gbdIn.isSprinting = query.sprintHeld || ctx.isSprinting;
				gbdIn.isSneaking = ctx.isSneaking;
				gbdIn.isTurn180 = activeClip.isTurn && activeClip.isTurn180;
				gbdIn.isSlopeClip = (activeClip.slopeDir != 0);
				gbdIn.uphillSlopeClipWeight = uphillSlopeClipWeight;
				gbdIn.travelSlopeRad = slopeEstimator.SmoothedSlopeRad();
				gbdIn.hasGroundNormal = hasLastGroundNormal;
				gbdIn.groundNormalWorld[0] = lastGroundNormalWorld.x;
				gbdIn.groundNormalWorld[1] = lastGroundNormalWorld.y;
				gbdIn.groundNormalWorld[2] = lastGroundNormalWorld.z;

				gbdOut = groundedDynamics.Update(gbdIn, feelCfg.bodyDynamics);
				if (gbdIn.groundedActive && !airStep.ownsPose && !slideStep.ownsPose && wall.Brace() > 0.0f) {
					wall.ApplyPosture(postVisualHeading, gbdOut.postureFwdPitchRad, gbdOut.crossSlopeRollRad);
					gbdOut.blendAlpha = std::max(gbdOut.blendAlpha, wall.Brace());
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				secondaryDbg = {};
				secondaryDbg.isMicroStep = activeClip.isMicroStep;
				secondaryDbg.wallBrace = wall.Brace();
				secondaryDbg.wallBlocked = wall.Blocked();
#endif
				if (!lowerBodyOnly && !externalUpperYield && gbdOut.IsNonZero()) {
					GroundedBodyDynamicsController::ApplyToPose(
						displayedPose, groundedBodyChain, gbdOut, yieldHeadNeck, feelCfg.bodyDynamics);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					secondaryDbg.posturePitchDeg = gbdOut.postureFwdPitchRad * Math::kRadToDeg;
					secondaryDbg.slopeRollDeg = gbdOut.crossSlopeRollRad * Math::kRadToDeg;
#endif
				}
			}

			if (!lowerBodyOnly) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverArmClearance);
				ArmClearanceController::Config armCfg{};
				armCfg.userAbductDeg = feelCfg.armCarriageDeg;
				armCfg.suitClearanceScale = feelCfg.suitClearanceScale;
				armClearance.UpdateAndApply(displayedPose, armClearanceChain, ctx.isWearingSpacesuit, deltaTime, armCfg, query.actualSpeedXY);
				if (!airStep.ownsPose && !slideStep.ownsPose) {
					wall.ApplyArms(displayedPose, armClearanceChain, ctx.headingRad, ctx.isWearingSpacesuit);
				}
			}

			// Fade aerial banking and leg trail out at touchdown before foot IK.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAerialBodyDyn);
				const bool yieldHeadNeck = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
				AerialDynamicsInput airDynIn{};
				airDynIn.mode = airStep.isAirbornePose ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				airDynIn.dt = deltaTime;
				airDynIn.headingRad = combatMode ? ctx.headingRad : postVisualHeading;
				airDynIn.cameraYawRad = ctx.cameraYawRad;
				airDynIn.cameraPitchRad = ctx.cameraPitchRad;
				airDynIn.velX = trajectory.SmoothedVelX();
				airDynIn.velY = trajectory.SmoothedVelY();
				airDynIn.velZ = airStep.verticalVelMps;
				airDynIn.gravityScaleG = airStep.effectiveGravityG;
				airDynIn.combatLowerOnly = lowerBodyOnly;
				airDynIn.yieldHeadNeck = yieldHeadNeck;
				airDynIn.wearingSpacesuit = ctx.isWearingSpacesuit;
				const AerialDynamicsOutput airDynOut = aerialDynamics.Update(airDynIn);
				if (airDynOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(
						displayedPose, aerialChain, airDynOut,
						/*combatLowerOnly=*/lowerBodyOnly,
						yieldHeadNeck,
						/*applyLegTrail=*/airStep.isAirbornePose,
						/*applyAdditiveGaze=*/false);
				}
			}

			// Stage 3: Unified Stride Warping + World-Space Foot-Lock IK + Native Starfield TerrainProbe.
			// Active in BOTH Holstered Full-Body and Combat Lower-Body modes.
			// Explicitly disabled during airborne phases so IK never pulls mid-air feet toward the ground.
#if OSF_LOCOMOTION_DEV_TELEMETRY
			CaptureBoneTraceStage(ctx.boneTrace, Telemetry::BoneTraceStage::kPostWarp);
#endif
			FootLockController::DebugState ikDbg{};
			if (airStep.isAirbornePose || slideStep.isSlidingPose) {
				hasPrevGroundedSpeed = false;
				smoothedForwardDecelMps2 = 0.0f;
				footLock.ApplyAirborneRelease(displayedPose, leftLegChain, rightLegChain, ctx.preRoot, deltaTime);
			} else if (ctx.hasPreRoot && leftLegChain.Valid() && rightLegChain.Valid()) {
				const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
				FootLockController::Config ikCfg{};
				ikCfg.pelvisDynamicsScale = feelCfg.pelvisDynamicsScale;
				if (!combatMode && (activeClip.isStop || isIdleClip)) ConfigureStopRecovery(ikCfg, db, blendStack, query);
				const auto limits = Matching::MotionMatcher::GetGroundedLimits(activeClip, query, combatMode);
				ikCfg.maxStrideScale = limits.maxStrideScale;
				ikCfg.followToeRoll = limits.followToeRoll;
				if (!combatMode && !lowerBodyOnly && !airStep.ownsPose && !query.slopeState &&
				    query.sprintHeld && activeClip.gait == Matching::ClipGait::kSprint &&
				    (activeClip.RequiresGroundSelector() || (activeClip.isLoop && blendStack.ActiveCount() > 1))) {
					const auto& curve = ActiveBank().sprintCurve;
					for (const auto& slot : blendStack.Slots()) {
						if (!slot.active || slot.weight <= 0.f || !curve.Diamond(slot.clipIndex)) continue;
						ConfigureCrossoverContact(ikCfg, db, activeClip, localTimeSec);
						break;
					}
				}
				ikCfg.slopeClipWeight = slopeClipWeight;
				ikCfg.uphillSlopeClipWeight = uphillSlopeClipWeight;
				ikCfg.downhillSlopeClipWeight = downhillSlopeClipWeight;
				ikCfg.travelSlopeRad = slopeEstimator.SmoothedSlopeRad();
				ikCfg.isSlopeClip = false;
				ikCfg.isCrouching = ctx.isSneaking;
				ikCfg.rapidDescentBlend = Math::Smoothstep(1.6f, 3.6f, -airStep.verticalVelMps);
				ikCfg.clampAnkleFloor = airStep.isLandingPose;
				// Always guard against ankle floor penetration relative to live terrainZ (minFloorZ + terrainZ),
				// including Slope loops whose 30-deg baked trailing-foot Z can dip to 0.00 m on milder ramps.
				ikCfg.minAnkleFloorZ = 0.095f;
				if (isTurn180 || activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
				    activeClip.isStop ||
				    (airStep.isLandingPose && activeClip.jumpTargetGait == 0u)) {
					ikCfg.minStrideScale = 1.0f;
					ikCfg.maxStrideScale = 1.0f;
				} else if (airStep.isLandingPose) {
					ikCfg.minStrideScale = 0.55f;
					ikCfg.maxStrideScale = 1.18f;
				} else if (slideStep.isExitingPose) {
					ikCfg.minStrideScale = 0.65f;
					ikCfg.maxStrideScale = 1.15f;
				} else if (activeClip.isMicroStep || activeClip.isStanceTransition ||
				           activeClip.gait == Matching::ClipGait::kIdle ||
				           activeClip.gait == Matching::ClipGait::kStandTurn) {
					ikCfg.maxStrideScale = 1.0f;
				}
				const bool turningInPlace = activeClip.isStandTurn ||
				                            (!activeClip.isStop && !combatMode && !sampled.hasMoveInput && query.actualSpeedXY < 0.30f &&
				                             std::abs(query.headingYawRateCw) >= 0.55f);
				const bool idleSettlingOrStill = isIdleClip &&
				                                 (blendStack.ActiveCount() > 1u || stackInertializer.IsActive() ||
				                                  query.actualSpeedXY < 0.08f);
				if (activeClip.isIdleBreak || activeClip.isStanceTransition || turningInPlace ||
				    inertializer.IsActive() || idleSettlingOrStill) {
					ikCfg.lockStrength = 0.0f;
				} else if (airStep.isLandingPose) {
					if (activeClip.jumpTargetGait == 0u) {
						// Stationary Land_Stand: pin boots early (25..80 ms) so crossfading from
						// StepOff/Fall -> Land_Stand doesn't drag planted feet across the floor at 0 m/s.
						ikCfg.lockStrength = std::clamp((airStep.landingElapsedSec - 0.025f) / 0.055f, 0.0f, 1.0f);
					} else {
						// Moving Land_Run / Land_Sprint: allow touchdown stride step to plant first (60..140 ms).
						ikCfg.lockStrength = std::clamp((airStep.landingElapsedSec - 0.06f) / 0.08f, 0.0f, 1.0f);
					}
				} else if (slideStep.isExitingPose) {
					ikCfg.lockStrength = std::clamp((slideStep.exitElapsedSec - 0.08f) / 0.10f, 0.0f, 1.0f);
				} else if (activeClip.isStop) {
					const auto* primSlot = blendStack.PrimarySlot();
					ConfigureStopFootLock(ikCfg, db, activeClip, query, localTimeSec, primSlot ? primSlot->weight : 1.0f);
				} else if (activeClip.isMicroStep || activeClip.isTurn || activeClip.isPivot || activeClip.isBoxCut) {
					ConfigurePivotFootLock(ikCfg, activeClip, query);
					if (isTurn180 && !combatMode && !lowerBodyOnly) {
						ConfigureSprintPivotClearance(ikCfg, db, activeClip, query, blendStack);
					}
				}

				if (!combatMode && !lowerBodyOnly && !airStep.isLandingPose && !slideStep.isExitingPose && !turningInPlace)
					ConfigureWalkStop(ikCfg, db, activeClip, query, localTimeSec);

				// In Combat Lower-Body crouch, GASP's M_Neutral_Crouch_Idle_Loop kneels deeply at COM.z = 0.55 m
				// while Starfield's native weapon-drawn crouched upper body (and GASP Crouch_Loop_*) sit at
				// ~0.78..0.82 m. Smoothly lift COM.z to match Starfield's live crouched COM height and re-solve
				// both legs to their exact floor-planted ankles (eliminates double-crouch & 23 cm vertical bob).
				const float wantCombatCrouchLift = (lowerBodyOnly && ctx.isSneaking && !slideStep.ownsPose) ? 1.0f : 0.0f;
				if (sampled.entering) {
					combatCrouchLiftAlpha = wantCombatCrouchLift;
				} else {
					combatCrouchLiftAlpha += (wantCombatCrouchLift - combatCrouchLiftAlpha) * Math::ExpAlpha(deltaTime, 0.045f);
					if (combatCrouchLiftAlpha < 1e-3f && wantCombatCrouchLift == 0.0f) {
						combatCrouchLiftAlpha = 0.0f;
					}
				}
				if (combatCrouchLiftAlpha > 1e-3f && ctx.isSneaking && localBuf &&
				    binding.comRig < binding.rigBoneCount) {
					const float liveComZ = localBuf[static_cast<std::size_t>(binding.comRig) * 16u + 14u];
					(void)ApplyCombatCrouchComHeightLift(
						displayedPose, leftLegChain, rightLegChain, liveComZ, combatCrouchLiftAlpha);
				}

				const LegFkSnapshot preL = ComputeLegFk(displayedPose, leftLegChain);
				const LegFkSnapshot preR = ComputeLegFk(displayedPose, rightLegChain);

				RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
				const float velBlend = Math::Smoothstep(0.25f, 0.85f, query.actualSpeedXY);
				if (velBlend > 1e-4f) {
					float vLx = 0.0f, vLy = 1.0f;
					Math::WorldDeltaToActorLocal(
						trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
						ctx.headingRad, vLx, vLy);
					const float vLen = Math::FastHypot(vLx, vLy);
					if (vLen > 1e-4f) {
						vLx /= vLen;
						vLy /= vLen;
						// Hemisphere-align velocity axis to visual facing axis so braking reversals never pass through 0.
						if (vLx * strideDirLocal.x + vLy * strideDirLocal.y < 0.0f) {
							vLx = -vLx;
							vLy = -vLy;
						}
						strideDirLocal.x += (vLx - strideDirLocal.x) * velBlend;
						strideDirLocal.y += (vLy - strideDirLocal.y) * velBlend;
					}
				}
				const float strideDirLen = Math::FastHypot(strideDirLocal.x, strideDirLocal.y);
				const RigMath::Vec3 unitStrideLocal = (strideDirLen > 1e-4f)
					? RigMath::Vec3{ strideDirLocal.x / strideDirLen, strideDirLocal.y / strideDirLen, 0.0f }
					: RigMath::Vec3{ 0.0f, 1.0f, 0.0f };

				TerrainInput terrain{};
				if (ctx.terrainProbeAllowed && ctx.player) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTerrainFootRays);
					if (void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player)) {
						const RigMath::Vec3 footWL = RigMath::TransformPoint(ctx.preRoot, preL.footPos);
						const RigMath::Vec3 footWR = RigMath::TransformPoint(ctx.preRoot, preR.footPos);
						auto makeFootProbeW = [&](std::size_t idx, const RigMath::Vec3& footW) noexcept -> RigMath::Vec3 {
							float pinX = 0.0f, pinY = 0.0f;
							if (footLock.TryGetLockedFootWorldXY(idx, pinX, pinY)) {
								const float dx = pinX - footW.x;
								const float dy = pinY - footW.y;
								if ((dx * dx + dy * dy) < (0.45f * 0.45f)) {
									return { pinX, pinY, ctx.preRoot.pos.z };
								}
							}
							return { footW.x, footW.y, ctx.preRoot.pos.z };
						};
						const RigMath::Vec3 probeL = makeFootProbeW(0u, footWL);
						const RigMath::Vec3 probeR = makeFootProbeW(1u, footWR);
						// Start each foot ray high enough above any ledge/cliff edge the foot is already perched on
						// so hollow/single-sided ramp & cliff meshes don't back-face miss when the capsule slides
						// down an edge, while keeping flat-ground rayUp at 0.50 m (won't snap onto 0.78 m tables).
						const float rayUpL = std::clamp(
							std::max({ 0.50f, preL.footPos.z + 0.28f, footLock.FootTerrainZ(0) + 0.45f }),
							0.50f, 0.92f);
						const float rayUpR = std::clamp(
							std::max({ 0.50f, preR.footPos.z + 0.28f, footLock.FootTerrainZ(1) + 0.45f }),
							0.50f, 0.92f);
						const bool allowFootRayCache = !airStep.isAirbornePose && !airStep.isLandingPose;
						auto probeFootCached = [&](std::size_t footIdx, const RigMath::Vec3& probeW, float rayUp) noexcept -> TerrainProbeHit {
							auto& entry = footRayCache[footIdx];
							if (allowFootRayCache && entry.valid && entry.hit.valid && entry.physWorld == physWorld) {
								const double age = ctx.nowSec - entry.timeSec;
								if (age >= 0.0 && age < 0.12) {
									const float dx = probeW.x - entry.probeWorld.x;
									const float dy = probeW.y - entry.probeWorld.y;
									const float dz = std::abs(probeW.z - entry.probeWorld.z);
									if ((dx * dx + dy * dy) < (0.015f * 0.015f) &&
									    dz < 0.005f &&
									    std::abs(rayUp - entry.rayUp) < 0.04f) {
										return entry.hit;
									}
								}
							}
							const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(ctx.player, physWorld, probeW, rayUp);
							entry.valid = hit.valid;
							entry.physWorld = physWorld;
							entry.timeSec = ctx.nowSec;
							entry.probeWorld = probeW;
							entry.rayUp = rayUp;
							entry.hit = hit;
							return hit;
						};
						TerrainProbeHit hitL = probeFootCached(0u, probeL, rayUpL);
						TerrainProbeHit hitR = probeFootCached(1u, probeR, rayUpR);

						// Forefoot stair-nose look-ahead while moving uphill / over steps: the ankle ray sits
						// ~16 cm behind the toe tip, so without a forefoot probe the swinging/leading boot
						// plows into discrete stair risers before the ankle crosses the step edge.
						const bool probeForefootSteps =
							query.actualSpeedXY > 0.45f &&
							!airStep.isAirbornePose && !airStep.isLandingPose &&
							(slopeEstimator.SmoothedSlopeRad() > 0.06f ||
							 footLock.IsUphillClimbing() ||
							 (hitL.valid && (hitL.groundWorldZ - ctx.preRoot.pos.z) > 0.04f) ||
							 (hitR.valid && (hitR.groundWorldZ - ctx.preRoot.pos.z) > 0.04f));
						if (probeForefootSteps) {
							const RigMath::Vec3 strideDirW = ik_detail::Normalize({
								ctx.preRoot.row0.x * unitStrideLocal.x + ctx.preRoot.row1.x * unitStrideLocal.y,
								ctx.preRoot.row0.y * unitStrideLocal.x + ctx.preRoot.row1.y * unitStrideLocal.y,
								0.0f,
							}, { 0.0f, 1.0f, 0.0f });
							auto applyForefootProbe = [&](std::size_t idx, const LegFkSnapshot& pre, float contact, float rayUp, TerrainProbeHit& ioHit) noexcept {
								float dummyX = 0.0f, dummyY = 0.0f;
								if (footLock.TryGetLockedFootWorldXY(idx, dummyX, dummyY)) {
									return; // already planted & world-pinned on its tread; never yank up to Step N+1
								}
								const float fwd = (pre.footPos.x - pre.hipsPos.x) * unitStrideLocal.x +
								                  (pre.footPos.y - pre.hipsPos.y) * unitStrideLocal.y;
								// Smoothly engage forefoot probe ONLY as the foot moves forward past the
								// hips (never on trailing push-off). Keep grounded / high-arc landing feet
								// tight to the boot arch (+6.5 cm) so a foot landing on Step N never snags
								// Step N+1 and hovers 13 cm in mid-air (104 deg knee-in-chest!), expanding
								// smoothly to +12.5 cm (ball) only for low-swing riser clearance (flat clips).
								const float fwdW = Math::Smoothstep(-0.04f, 0.08f, fwd);
								if (fwdW <= 1e-3f) {
									return;
								}
								const float swingW = 1.0f - Math::Smoothstep(0.05f, 0.50f, contact);
								const float lowSwingW = 1.0f - Math::Smoothstep(0.24f, 0.36f, pre.footPos.z);
								const float lookAheadM = 0.065f + 0.060f * (swingW * lowSwingW);
								const RigMath::Vec3 footW = RigMath::TransformPoint(ctx.preRoot, pre.footPos);
								const RigMath::Vec3 toeProbeW{
									footW.x + strideDirW.x * lookAheadM,
									footW.y + strideDirW.y * lookAheadM,
									ctx.preRoot.pos.z,
								};
								const TerrainProbeHit toeHit = StarfieldTerrainProbe::CastFootRay(
									ctx.player, physWorld, toeProbeW, rayUp, 0.55f, /*allowMultiRay=*/false);
								if (toeHit.valid && toeHit.normalWorld.z > 0.72f) {
									const float baseZ = ioHit.valid ? ioHit.groundWorldZ : ctx.preRoot.pos.z;
									const float rise = toeHit.groundWorldZ - baseZ;
									if (rise > 0.02f && rise <= 0.27f) {
										ioHit.valid = true;
										ioHit.groundWorldZ = baseZ + rise * fwdW;
										if (contact < 0.50f && fwdW > 0.50f) {
											ioHit.normalWorld = toeHit.normalWorld;
										}
									}
								}
							};
							applyForefootProbe(0u, preL, sampled.contactL, rayUpL, hitL);
							applyForefootProbe(1u, preR, sampled.contactR, rayUpR, hitR);
						}

						// On steep uphill staircases with open/floating treads, a trailing-foot ray passing
						// through the air gap between risers can hit the floor 40+ cm beneath the stairs;
						// smoothly bound downward ray depth while actively climbing uphill.
						const float uphillOpenRiserBlend = Math::Smoothstep(0.12f, 0.22f, slopeEstimator.SmoothedSlopeRad());
						const float minUphillFootZ = -0.42f + (-0.22f - (-0.42f)) * uphillOpenRiserBlend;

						auto toLocalSample = [&](const RigMath::Vec3& probeW, const TerrainProbeHit& hit) noexcept {
							TerrainFootSample s{};
							if (!hit.valid) return s;
							const RigMath::Vec3 hitLocal = RigMath::InversePoint(
								ctx.preRoot, { probeW.x, probeW.y, hit.groundWorldZ });
							s.valid = true;
							s.groundLocalZ = std::max(hitLocal.z - appliedPenCompM, minUphillFootZ);
							s.normalLocal = ik_detail::Normalize({
								RigMath::Dot(hit.normalWorld, ctx.preRoot.row0),
								RigMath::Dot(hit.normalWorld, ctx.preRoot.row1),
								RigMath::Dot(hit.normalWorld, ctx.preRoot.row2),
							}, { 0.0f, 0.0f, 1.0f });
							return s;
						};
						terrain.left = toLocalSample(probeL, hitL);
						terrain.right = toLocalSample(probeR, hitR);

						if (hitL.valid && hitR.valid) {
							lastGroundNormalWorld = ik_detail::Normalize(hitL.normalWorld + hitR.normalWorld, { 0.0f, 0.0f, 1.0f });
							hasLastGroundNormal = true;
						} else if (hitL.valid) {
							lastGroundNormalWorld = hitL.normalWorld;
							hasLastGroundNormal = true;
						} else if (hitR.valid) {
							lastGroundNormalWorld = hitR.normalWorld;
							hasLastGroundNormal = true;
						}

#if OSF_LOCOMOTION_DEV_TELEMETRY
						if (!loggedTerrainDiag && (hitL.valid || hitR.valid)) {
							loggedTerrainDiag = true;
							REX::INFO("[TerrainIK] Native Starfield CastFootIKRay active (L={:.3f}m nZ={:.2f}, R={:.3f}m nZ={:.2f})",
								terrain.left.valid ? terrain.left.groundLocalZ : 0.0f,
								terrain.left.valid ? terrain.left.normalLocal.z : 1.0f,
								terrain.right.valid ? terrain.right.groundLocalZ : 0.0f,
								terrain.right.valid ? terrain.right.normalLocal.z : 1.0f);
						}
#endif
					}
				} else {
					footRayCache[0].valid = false;
					footRayCache[1].valid = false;
				}

				// Track lightly smoothed grounded horizontal deceleration for PelvisDynamics braking weight drop.
				if (hasPrevGroundedSpeed && deltaTime > 1e-4f) {
					const float rawDecel = std::clamp((prevGroundedSpeedXY - query.actualSpeedXY) / deltaTime, 0.0f, 24.0f);
					smoothedForwardDecelMps2 += (rawDecel - smoothedForwardDecelMps2) * Math::ExpAlpha(deltaTime, 0.030f);
				} else {
					smoothedForwardDecelMps2 = 0.0f;
				}
				prevGroundedSpeedXY = query.actualSpeedXY;
				hasPrevGroundedSpeed = true;

				PelvisDynamicsInput pelDyn{};
				pelDyn.enabled = true;
				pelDyn.gravityScaleG = airStep.effectiveGravityG;
				pelDyn.justTouchedDown = airStep.justTouchedDown;
				pelDyn.isLandingPose = airStep.isLandingPose;
				pelDyn.impactSpeedMps = airStep.peakImpactSpeedMps;
				pelDyn.isHeavyLanding = airStep.isHeavyLanding;
				pelDyn.inReversalBrake = sampled.effectiveReversal || isTurn180 || activeClip.isPivot;
				pelDyn.isStopping = activeClip.isStop || activeClip.isMicroStep ||
				                    (!sampled.hasMoveInput && query.desiredSpeedXY < 0.15f);
				pelDyn.forwardDecelMps2 = smoothedForwardDecelMps2;
				pelDyn.isCrouching = ctx.isSneaking;
				pelDyn.isCombatLowerOnly = lowerBodyOnly;
				pelDyn.wearingSpacesuit = ctx.isWearingSpacesuit;

				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootLockIK);
					ikDbg = footLock.Apply(
						displayedPose, leftLegChain, rightLegChain, ctx.preRoot,
						sampled.contactL, sampled.contactR,
						query.actualSpeedXY, sampled.effectiveRootSpeed,
						deltaTime, ikCfg, strideDirLocal, terrain, &preL, &preR, pelDyn);
				}
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (!combatMode && !lowerBodyOnly && !loggedIdleDiag && query.actualSpeedXY < 0.15f && !inertializer.IsActive()) {
				loggedIdleDiag = true;
				CaptureLivePose(localBuf);
				LogPoseSnapshot("FirstSteadyIdle", localBuf, modelNode);
			} else if (!combatMode && !lowerBodyOnly && !loggedRunDiag && query.actualSpeedXY > 3.2f) {
				loggedRunDiag = true;
				CaptureLivePose(localBuf);
				LogPoseSnapshot("FirstSteadyRun", localBuf, modelNode);
				REX::INFO("[PoseDiag]   GASP Warp: offsetRoot={:+.1f}d offPos={:.1f}cm orientWarp={:+.1f}d mocapLean=({:+.2f},{:+.2f}) lookYaw={:+.1f}d lookPitch={:+.1f}d stride={:.2f}x | SlopePosture: pitch={:+.2f}d roll={:+.2f}d | FootLock: wL={:.2f}({}) wR={:.2f}({}) pelDyn={:+.1f}mm toe=({:+.1f}d,{:+.1f}d)",
					offsetRootCw * Math::kRadToDeg,
					offsetRootPosM * 100.0f,
					orientWarpCw * Math::kRadToDeg,
					leanAndLook.MocapLeanX(),
					leanAndLook.MocapLeanY(),
					leanAndLook.LookYawCwRad() * Math::kRadToDeg,
					leanAndLook.LookPitchRad() * Math::kRadToDeg,
					ikDbg.strideScale,
					gbdOut.postureFwdPitchRad * Math::kRadToDeg,
					gbdOut.crossSlopeRollRad * Math::kRadToDeg,
					ikDbg.lockWeightL, ikDbg.lockedL ? "L" : "U",
					ikDbg.lockWeightR, ikDbg.lockedR ? "L" : "U",
					ikDbg.pelvisDynZ * 1000.0f,
					ikDbg.toeBendDegL,
					ikDbg.toeBendDegR);
			}
			// ikDbg stays zeroed on airborne frames and when the leg chains are unbound.
			secondaryDbg.pelvisDynMm = ikDbg.pelvisDynZ * 1000.0f;
			secondaryDbg.toeBendDegL = ikDbg.toeBendDegL;
			secondaryDbg.toeBendDegR = ikDbg.toeBendDegR;
#endif

			if (airStep.isAirbornePose || slideStep.isSlidingPose || !ctx.hasPreRoot || lowerBodyOnly) {
				handbackFeet.Begin(0.0f);
			} else {
				handbackFeet.Apply(displayedPose, leftLegChain, rightLegChain, ctx.preRoot, deltaTime);
			}

			// Preserve the native upper body during combat, prop animations and
			// power casts. An upper-body lease uses the same spine blend.
			const bool leaseYieldUpper = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
			const bool externalUpperYield = leaseYieldUpper ||
			                                curInteractYield.animObjHeld ||
			                                curInteractYield.powerCastHeld;
			const bool externalHeadNeckYield = (ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			bool stampUpperBody = !lowerBodyOnly && !externalUpperYield;
			if (lowerBodyOnly || externalUpperYield) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverWaistBridgeAndRelease);
				if (upperBodyRelease.IsReacquiring()) {
					upperBodyRelease.Reset();
				}
				const bool releasingUpper = !leaseYieldUpper && upperBodyRelease.IsReleasing();
				if (releasingUpper) {
					CaptureLivePose(localBuf);
				} else {
					CaptureWaistLivePose(localBuf);
				}
				ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
				if (releasingUpper) {
					stampUpperBody = upperBodyRelease.UpdateAndBlend(
						livePose, binding.upperOnlyOzzIndices, waistBridge, deltaTime, displayedPose);
				}

#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (lowerBodyOnly && !loggedCombatEntry) {
					loggedCombatEntry = true;
					REX::INFO("[Locomotion] Combat Lower-Body active (ws={}, clip='{}', lowerBones={}, waistBound={})",
						ctx.weaponState,
						activeClip.name,
						binding.lowerAndWaistOzzIndices.size(),
						waistBridge.HasFullFourBoneSpine()
							? "4-bone(C_Spine..C_Chest)"
							: (waistBridge.HasFullTwoBoneWaist() ? "2-bone(C_Spine+C_Spine1)" : "1-bone(C_Spine)"));
				}
#endif
			} else if (upperBodyRelease.IsReacquiring()) {
				(void)upperBodyRelease.UpdateReacquire(binding.upperOnlyOzzIndices, waistBridge, deltaTime, displayedPose);
			} else if (upperBodyRelease.IsReleasing()) {
				upperBodyRelease.Reset();
			}

			const bool canBrace = stampUpperBody && !lowerBodyOnly && !combatMode && !airStep.ownsPose &&
				!slideStep.ownsPose && !upperBodyRelease.IsReacquiring();
			const bool reaching = wallReach.Active();
			const bool sprintReach = wallReach.Sprint();
			const bool approaching = reaching && wall.CanReach();
#if OSF_LOCOMOTION_DEV_TELEMETRY
			auto* reachTrace = secondaryDbg.wallStudy;
			auto* stepTrace = reachTrace + 16;
			wall.Trace(reachTrace + 9);
			secondaryDbg.wallStudy[22] = ctx.isWearingSpacesuit ? 1.f : 0.f;
			secondaryDbg.wallStudy[23] = ctx.isMantling ? 1.f : 0.f;
			secondaryDbg.wallStudy[24] = float(ctx.weaponState);
			secondaryDbg.wallStudy[25] = ikDbg.flatWallFloor ? 1.f : 0.f;
#else
			constexpr float* reachTrace = nullptr;
			constexpr float* stepTrace = nullptr;
#endif
			wallStep.Apply(displayedPose, leftLegChain, rightLegChain, ctx.preRoot,
				canBrace && ctx.hasPreRoot && !query.slopeState && ikDbg.flatWallFloor,
				reaching && wall.CanStep(sprintReach), deltaTime, stepTrace,
				sprintReach && approaching, reaching && wall.Braking(), !sprintReach && approaching);
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerRecord);
				const auto& recordIndices = stampUpperBody ? binding.drivenOzzIndices : binding.lowerAndWaistOzzIndices;
				inertializer.RecordFinalDisplayedPose(displayedPose, deltaTime, recordIndices.data(), recordIndices.size());
			}

			// Keep this overlay out of the inertializer's source history, so an escape
			// never replays the contact pose on top of the movement transition.
			wallReach.Apply(displayedPose, armClearanceChain, canBrace,
				feelCfg.wallBracing && wall.CanReach(), wall.Incoming(), wall.NormalX(), wall.NormalY(), wall.Plane(),
				ctx.headingRad, deltaTime, ctx.isWearingSpacesuit, reachTrace);
			wasActiveLastFrame = true;
			lastStampedUpperBody = stampUpperBody;
			lastStampedHeadNeck = !externalHeadNeckYield;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (ctx.boneTrace) {
				auto& bt = *ctx.boneTrace;
				bt.simDtSec = deltaTime;
				bt.clipRootSpeed = sampled.clipRootSpeed;
				bt.effectiveRootSpeed = sampled.effectiveRootSpeed;
				bt.visualHeadingRad = postVisualHeading;
				bt.offsetRootYawCw = offsetRootCw;
				bt.offsetRootPosX = offsetRoot.WorldPosOffsetX();
				bt.offsetRootPosY = offsetRoot.WorldPosOffsetY();
				bt.orientWarpCw = orientWarpCw;
				bt.strideScale = ikDbg.strideScale;
				bt.lockWeightL = ikDbg.lockWeightL;
				bt.lockWeightR = ikDbg.lockWeightR;
				bt.terrainOffL = ikDbg.terrainOffL;
				bt.terrainOffR = ikDbg.terrainOffR;
				bt.pelvisDrop = ikDbg.pelvisDrop;
				bt.pelvisDynZ = ikDbg.pelvisDynZ;
				bt.activeBlendSlots = static_cast<std::uint8_t>(std::min<std::size_t>(blendStack.ActiveCount(), 255u));
				const auto* prim = blendStack.PrimarySlot();
				bt.primarySlotWeight255 = prim
					? static_cast<std::uint8_t>(std::clamp(prim->weight, 0.0f, 1.0f) * 255.0f + 0.5f)
					: 0u;
				if (sampled.switchedClip)        bt.flags |= Telemetry::BoneTraceFlags::kSwitchedClip;
				if (sampled.entering)            bt.flags |= Telemetry::BoneTraceFlags::kEntering;
				if (inertializer.IsActive())       bt.flags |= Telemetry::BoneTraceFlags::kInertializerActive;
				if (stackInertializer.IsActive())  bt.flags |= Telemetry::BoneTraceFlags::kStackInertializerActive;
				if (ikDbg.lockedL)                 bt.flags |= Telemetry::BoneTraceFlags::kFootLockedL;
				if (ikDbg.lockedR)                 bt.flags |= Telemetry::BoneTraceFlags::kFootLockedR;
				if (combatMode)                  bt.flags |= Telemetry::BoneTraceFlags::kCombatMode;
				if (lowerBodyOnly)               bt.flags |= Telemetry::BoneTraceFlags::kLowerBodyOnly;
				if (airStep.isAirbornePose)      bt.flags |= Telemetry::BoneTraceFlags::kAirbornePose;
				if (airStep.isLandingPose)       bt.flags |= Telemetry::BoneTraceFlags::kLandingPose;
				CaptureBoneTraceStage(&bt, Telemetry::BoneTraceStage::kPostIK);
			}
#endif
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverStampDisplayedPose);
				StampDisplayedPose(modelNode, localBuf, stampUpperBody, !externalHeadNeckYield);
			}

			// Stage 4: GASP-synced contact-edge footstep detection (emitted after releasing m_impl->lock).
			// While airborne, keep vanilla grounded footsteps muted while letting Starfield's native
			// JumpUp / JumpDown / JumpLand tags pass through untouched; apply a 150ms grace window on
			// touchdown so landing never double-thuds on top of JumpLand.
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootstepDetect);
			Audio::Footsteps::SetLocomotionActive(true);
			if (airStep.isAirbornePose || slideStep.isSlidingPose || wall.Planted()) {
				footstepCtrl.Reset();
				return Audio::FootstepKind::kNone;
			}
			if (airStep.justTouchedDown || slideStep.justExitedSlide) {
				footstepCtrl.ResetWithGrace(airStep.justTouchedDown ? 0.15f : 0.12f);
				return Audio::FootstepKind::kNone;
			}
			if (Audio::Footsteps::IsEnabled() && ctx.player) {
				const bool isActionStep = activeClip.isStart || activeClip.isStop || activeClip.isMicroStep || activeClip.isTurn ||
				                          activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
				                          airStep.isLandingPose || slideStep.isExitingPose;
				const bool isIdleSpecial = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                           activeClip.isIdleBreak || activeClip.isStanceTransition;
				return footstepCtrl.Update(
					sampled.contactL, sampled.contactR, query.actualSpeedXY, deltaTime,
					ctx.isSneaking, ctx.isSprinting, isActionStep, isIdleSpecial,
					{}, /*allowStationary=*/activeClip.isStandTurn || activeClip.isMicroStep);
			}
			return Audio::FootstepKind::kNone;
		}
	};

	LocomotionDriver::LocomotionDriver() :
		m_impl(std::make_unique<Impl>())
	{}

	LocomotionDriver::~LocomotionDriver() = default;

	LocomotionDriver& LocomotionDriver::GetSingleton()
	{
		static LocomotionDriver instance;
		return instance;
	}

	bool LocomotionDriver::LoadDefaultDatabase(const std::filesystem::path& pluginDir)
	{
		if (pluginDir.empty()) {
			REX::ERROR("[Locomotion] Could not resolve plugin DLL directory");
			return false;
		}
		const auto root = pluginDir / "OSF" / "Locomotion";
		std::scoped_lock l{ m_impl->lock };
		m_impl->loaded.store(false, std::memory_order_release);
		m_impl->holsteredBank.loaded = false;
		m_impl->combatBank.loaded = false;
		m_impl->holsteredBank.variant = m_impl->combatBank.variant = nullptr;
		m_impl->selectByState = false;
		m_impl->packs = {};
		LocomotionPack assets;
		std::string error;
#if OSF_LOCOMOTION_PACKED
		const auto path = root / "Locomotion.ozzpack";
		const auto start = std::chrono::steady_clock::now();
		if (!assets.Load(path, error)) {
			REX::ERROR("[Locomotion] Cannot load '{}': {}", path.string(), error);
			return false;
		}
		const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		REX::INFO("[Locomotion] Verified Locomotion.ozzpack checksum={:016x} load={:.2f}ms", assets.checksum, ms);
		InstallHolstered(path, assets, pluginDir);
		if (!InstallCombat(path, assets)) return false;
#else
		using enum Telemetry::BootStage;
		const auto holsteredPath = root / "gasp_holstered" / "holstered.mmdb";
		bool hCacheHit = false;
		if (!LoadLooseBank(holsteredPath, assets.holsteredDb, assets.holsteredClips,
			kHolsteredMmdb, kHolsteredGlbs, hCacheHit)) return false;

		const auto tAdd0 = OSF_PERF_NOW_TICKS();
		if (!assets.leans.LoadFromFile(holsteredPath.parent_path() / "holstered_leans.mmlp", error)) {
			REX::INFO("[Locomotion] Additive leans unavailable ({}), using procedural fallback", error);
		}
		if (!assets.aimOffset.LoadFromFile(holsteredPath.parent_path() / "holstered_aimoffset.mmao", error)) {
			REX::INFO("[Locomotion] AimOffset unavailable ({}), using procedural fallback", error);
		}
		const auto names = assets.holsteredClips.skeleton->joint_names();
		const std::vector<std::string> jointNames(names.begin(), names.end());
		assets.leans.BindSkeleton(jointNames);
		assets.aimOffset.BindSkeleton(jointNames);
		OSF_PERF_RECORD_BOOT_SINCE(kAdditiveTables, tAdd0);
		InstallHolstered(holsteredPath, assets, pluginDir);

		const auto combatPath = root / "gasp_combat" / "combat.mmdb";
		bool cCacheHit = false;
		if (!std::filesystem::is_regular_file(combatPath)) {
			REX::INFO("[Locomotion] Optional combat database '{}' not found", combatPath.string());
		} else if (LoadLooseBank(combatPath, assets.combatDb, assets.combatClips,
			kCombatMmdb, kCombatGlbs, cCacheHit)) {
			(void)InstallCombat(combatPath, assets);
#if OSF_LOCOMOTION_PROFILING
			const auto& prof = Telemetry::RuntimeProfiler::GetSingleton();
			REX::INFO("[PerfBoot] holstered.mmdb={:.1f}ms holstered_clips={:.1f}ms({}) additive={:.1f}ms combat.mmdb={:.1f}ms combat_clips={:.1f}ms({})",
				prof.BootMs(kHolsteredMmdb), prof.BootMs(kHolsteredGlbs), hCacheHit ? "ozzcache" : "cold_glb",
				prof.BootMs(kAdditiveTables), prof.BootMs(kCombatMmdb), prof.BootMs(kCombatGlbs),
				cCacheHit ? "ozzcache" : "cold_glb");
#endif
		}
#endif
		// Optional providers never gate the base install. Resolve before the
		// first compose, including the unknown-sex (universal) fallback.
		try {
			const ResolvedBank empty;
			const auto report = m_impl->packs.Load(root / "Packs", m_impl->holsteredBank.base,
				m_impl->combatBank.loaded ? m_impl->combatBank.base : empty, PackEquipment::Resolve);
			for (const auto& message : report.warnings)
				REX::WARN("[Locomotion] Animation packs: {}", message);
			for (const auto& id : report.loaded)
				REX::INFO("[Locomotion] Loaded animation pack '{}'", id);
			m_impl->selectByState = m_impl->packs.HasSexOverrides() || m_impl->packs.HasConditions();
			if (m_impl->packs.NeedsEquipment() && !PackEquipment::Available())
				REX::WARN("[Locomotion] Primary equipment unavailable, ignoring equippedWeapon and weaponType conditions");
			m_impl->weaponTypes = nullptr;
			if (m_impl->packs.NeedsWeaponType() && PackEquipment::Available()) {
				// Immutable session IDs only. Queued reads may outlive the current world.
				static const auto types = []() -> std::optional<PackEquipment::TypeKeywords> {
					PackEquipment::TypeKeywords keys;
					if (!keys.Bind(PackEquipment::Resolve)) return {};
					return keys;
				}();
				if (types) m_impl->weaponTypes = &*types;
				else REX::WARN("[Locomotion] Missing base category keywords, ignoring weaponType conditions");
			}
			PackEquipment::Reset();
			if (!m_impl->packs.HasConditions()) {
				const auto initial = m_impl->packs.Select({});
				m_impl->holsteredBank.variant = initial.holstered;
				m_impl->combatBank.variant = initial.combat;
				if (initial.combat) RefreshCombatIdle();
			}
		} catch (const std::exception& ex) {
			m_impl->holsteredBank.variant = m_impl->combatBank.variant = nullptr;
			m_impl->selectByState = false;
			m_impl->packs = {};
			REX::WARN("[Locomotion] Using built-in animations after pack error: {}", ex.what());
		}
		m_impl->loaded.store(true, std::memory_order_release);
		return true;
	}

	void LocomotionDriver::InstallHolstered(const std::filesystem::path& source, LocomotionPack& assets,
		[[maybe_unused]] const std::filesystem::path& pluginDir)
	{
		m_impl->holsteredBank.base.BindBase(BankKind::Holstered, std::move(assets.holsteredDb), std::move(assets.holsteredClips));
		const auto& hDb = m_impl->holsteredBank.Motion().Database();
		const auto& hClips = m_impl->holsteredBank.Motion().Clips();
		const int numJoints = hClips.NumJoints();
		const auto numSoaJoints = static_cast<std::size_t>(hClips.skeleton->num_soa_joints());
		for (auto& ctx : m_impl->samplingCtxs) ctx.Resize(numJoints);
		for (auto& soa : m_impl->slotSoa) soa.resize(numSoaJoints);
		for (auto& jw : m_impl->slotJointWeights) jw.assign(numSoaJoints, ozz::math::simd_float4::one());
		m_impl->ozzJointBlendTier.assign(static_cast<std::size_t>(numJoints), 0u);
		m_impl->blendedSoa.resize(numSoaJoints);
		m_impl->livePose.resize(static_cast<std::size_t>(numJoints));
		m_impl->targetPose.resize(static_cast<std::size_t>(numJoints));
		m_impl->displayedPose.resize(static_cast<std::size_t>(numJoints));
		m_impl->blendStack.Reset();
		m_impl->inertializer.Resize(static_cast<std::size_t>(numJoints));
		m_impl->stackInertializer.Resize(static_cast<std::size_t>(numJoints));
		m_impl->upperBodyRelease.Reset();

		m_impl->ozzJointByLower.clear();
		m_impl->comOzzIndex = UINT16_MAX;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_impl->traceOzzJoints.fill(-1);
#endif
		const auto names = hClips.skeleton->joint_names();
		for (int i = 0; i < numJoints; ++i) {
			const auto lower = Math::ToLower(names[i]);
			m_impl->ozzJointByLower[lower] = static_cast<std::uint16_t>(i);
			if (lower == "com") {
				m_impl->comOzzIndex = static_cast<std::uint16_t>(i);
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto tb = Telemetry::FindTrackedBoneIndex(lower);
			if (tb >= 0) {
				m_impl->traceOzzJoints[static_cast<std::size_t>(tb)] = static_cast<std::int16_t>(i);
			}
#endif
			m_impl->ozzJointBlendTier[static_cast<std::size_t>(i)] = BlendTier(lower);
		}
		BuildBlendTierFactors(m_impl->ozzJointBlendTier, numSoaJoints, m_impl->ozzBlendTierFactor);

		auto findJoint = [&](const char* name) -> int {
			const auto it = m_impl->ozzJointByLower.find(name);
			return it != m_impl->ozzJointByLower.end() ? static_cast<int>(it->second) : -1;
		};
		m_impl->leftLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("l_thigh"),
			.calf = findJoint("l_calf"),
			.foot = findJoint("l_foot"),
			.toe = findJoint("l_toe"),
		};
		m_impl->rightLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("r_thigh"),
			.calf = findJoint("r_calf"),
			.foot = findJoint("r_foot"),
			.toe = findJoint("r_toe"),
		};
		m_impl->spineChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = {
				findJoint("c_spine"),
				findJoint("c_spine1"),
				findJoint("c_spine2"),
				findJoint("c_chest"),
			},
		};
		m_impl->waistBridge = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.waist = findJoint("c_waist"),
			.spine0 = findJoint("c_spine"),
			.spine1 = findJoint("c_spine1"),
			.spine2 = findJoint("c_spine2"),
			.chest = findJoint("c_chest"),
		};
		m_impl->upperBodyChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = m_impl->spineChain.spine,
			.head = {
				findJoint("c_neck"),
				findJoint("c_neck1"),
				findJoint("c_head"),
			},
		};
		m_impl->aerialChain = {
			.com = m_impl->upperBodyChain.com,
			.hips = m_impl->upperBodyChain.hips,
			.spine = m_impl->upperBodyChain.spine,
			.head = m_impl->upperBodyChain.head,
			.lThigh = m_impl->leftLegChain.thigh,
			.rThigh = m_impl->rightLegChain.thigh,
		};
		m_impl->armClearanceChain = {
			.com = findJoint("com"),
			.spine = m_impl->spineChain.spine,
			.lClavicle = findJoint("l_clavicle"),
			.lBiceps = findJoint("l_biceps"),
			.lForearm = findJoint("l_forearm"),
			.lWrist = findJoint("l_wrist"),
			.rClavicle = findJoint("r_clavicle"),
			.rBiceps = findJoint("r_biceps"),
			.rForearm = findJoint("r_forearm"),
			.rWrist = findJoint("r_wrist"),
		};

		m_impl->wallReach.Bind(findJoint);
		if (m_impl->armClearanceChain.Valid()) {
			float bindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			const auto comIdx = static_cast<std::size_t>(m_impl->armClearanceChain.com);
			if (comIdx < hClips.restPose.size()) {
				for (int k = 0; k < 4; ++k) bindW[k] = hClips.restPose[comIdx].rot[k];
			}
			for (int idx : m_impl->armClearanceChain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < hClips.restPose.size()) {
					float nextW[4];
					Matching::detail::QuatMul(bindW, hClips.restPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) bindW[k] = nextW[k];
				}
			}
			for (int k = 0; k < 4; ++k) m_impl->armClearanceChain.chestBindW[k] = bindW[k];
		}
		m_impl->groundedBodyChain = {
			.com = m_impl->upperBodyChain.com,
			.spine = m_impl->upperBodyChain.spine,
			.head = m_impl->upperBodyChain.head,
		};
		m_impl->restLegSpan = 0.0f;
		if (m_impl->leftLegChain.Valid()) {
			std::vector<Matching::InertialPoseJoint> restJoints(hClips.restPose.size());
			for (std::size_t i = 0; i < hClips.restPose.size(); ++i) {
				for (int k = 0; k < 3; ++k) restJoints[i].pos[k] = hClips.restPose[i].pos[k];
				for (int k = 0; k < 4; ++k) restJoints[i].rot[k] = hClips.restPose[i].rot[k];
			}
			m_impl->restLegSpan = Impl::MeasureLegSpan(restJoints, m_impl->leftLegChain);
		}
		m_impl->offsetRoot.Reset();
		m_impl->combatTurnGate.Reset();
		m_impl->leanLib = std::move(assets.leans);
		m_impl->aimOffsetLib = std::move(assets.aimOffset);
		if (m_impl->leanLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded additive leans ({} poses, {}/{} upper-body bones bound)",
				AdditiveLeanLibrary::kPoseCount, m_impl->leanLib.BoundBoneCount(), m_impl->leanLib.BoneCount());
		}
		if (m_impl->aimOffsetLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded 2D AimOffset ({} poses, {}/{} upper-body bones bound)",
				m_impl->aimOffsetLib.PoseCount(), m_impl->aimOffsetLib.BoundBoneCount(), m_impl->aimOffsetLib.BoneCount());
		}
		m_impl->leanAndLook.Reset();
		m_impl->groundedDynamics.Reset();
		m_impl->aerialDynamics.Reset();
		m_impl->armClearance.Reset();
		m_impl->footLock.Reset();
		m_impl->hasPrevGroundedSpeed = false;
		m_impl->smoothedForwardDecelMps2 = 0.0f;
		m_impl->combatCrouchLiftAlpha = 0.0f;
		m_impl->footstepCtrl.Reset();
		m_impl->holsteredBank.airborne.Configure(hDb);
		m_impl->holsteredBank.BindGroundSelectors();
		m_impl->turnPhase.Reset();
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::error_code noBreakEc;
		if (!std::filesystem::exists(pluginDir / ".no-idle-breaks", noBreakEc)) {
			m_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
		} else {
			REX::INFO("[Locomotion] Dev marker '.no-idle-breaks' present — idle breaks disabled for steady-pose audit");
		}
#else
		m_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
#endif
		m_impl->holsteredBank.standToCrouchClip = -1;
		m_impl->holsteredBank.crouchToStandClip = -1;
		for (std::size_t i = 0; i < hDb.clips.size(); ++i) {
			const auto& c = hDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) m_impl->holsteredBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else m_impl->holsteredBank.crouchToStandClip = static_cast<std::int32_t>(i);
			}
		}

		m_impl->holsteredBank.loaded = true;
		m_impl->binding.Invalidate();
		m_impl->mode = DriveMode::kInactive;
		m_impl->activeBankMode = BankMode::kNone;
		m_impl->releaseBankMode = BankMode::kNone;
		m_impl->currentClip = -1;

		std::size_t arcLoopCount = 0;
		for (const auto& c : hDb.clips) {
			if (c.isArcLoop) ++arcLoopCount;
		}
		REX::INFO("[Locomotion] Loaded holstered bank '{}' ({} clips [{} idle breaks ({} stand + {} crouch), {} jump/fall/land, {} slide, {} curved arcs], {} frames, {} joints)",
			source.string(), hDb.clips.size(), m_impl->idleBreak.BreakClipCount(),
			m_impl->idleBreak.StandBreakClipCount(), m_impl->idleBreak.CrouchBreakClipCount(),
			m_impl->holsteredBank.airborne.JumpClipCount(),
			m_impl->holsteredBank.slide.SlideClipCount(),
			arcLoopCount, hDb.frames.size(), numJoints);
	}

	bool LocomotionDriver::InstallCombat(const std::filesystem::path& source, LocomotionPack& assets)
	{
		auto& newClips = assets.combatClips;
		// Verify skeleton compatibility with holstered bank so shared ozz joint indices stay exact.
		const int expectedJoints = m_impl->holsteredBank.Motion().Clips().NumJoints();
		if (newClips.NumJoints() != expectedJoints) {
			REX::ERROR("[Locomotion] Combat skeleton joint count mismatch ({} vs expected {})",
				newClips.NumJoints(), expectedJoints);
			return false;
		}
		const auto hNames = m_impl->holsteredBank.Motion().Clips().skeleton->joint_names();
		const auto cNames = newClips.skeleton->joint_names();
		for (int i = 0; i < expectedJoints; ++i) {
			if (Math::ToLower(hNames[i]) != Math::ToLower(cNames[i])) {
				REX::ERROR("[Locomotion] Combat skeleton joint #{} mismatch ('{}' vs '{}')",
					i, cNames[i], hNames[i]);
				return false;
			}
		}

		m_impl->combatBank.base.BindBase(BankKind::Combat, std::move(assets.combatDb), std::move(newClips));
		const auto& cDb = m_impl->combatBank.Motion().Database();
		m_impl->combatBank.airborne.Configure(cDb);
		m_impl->combatBank.BindGroundSelectors();
		m_impl->combatBank.standToCrouchClip = -1;
		m_impl->combatBank.crouchToStandClip = -1;
		auto& standIdleClip = m_impl->combatBank.standIdle;
		auto& crouchIdleClip = m_impl->combatBank.crouchIdle;
		standIdleClip = crouchIdleClip = -1;
		std::size_t pivotCount = 0;
		std::size_t boxCount = 0;
		std::size_t standTurnCount = 0;
		for (std::size_t i = 0; i < cDb.clips.size(); ++i) {
			const auto& c = cDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) m_impl->combatBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else m_impl->combatBank.crouchToStandClip = static_cast<std::int32_t>(i);
			}
			if (c.gait == Matching::ClipGait::kIdle && c.isLoop) {
				if (c.isCrouch && crouchIdleClip < 0) crouchIdleClip = static_cast<std::int32_t>(i);
				else if (!c.isCrouch && standIdleClip < 0) standIdleClip = static_cast<std::int32_t>(i);
			}
			if (c.isPivot) ++pivotCount;
			if (c.isBoxCut) ++boxCount;
			if (c.isStandTurn) ++standTurnCount;
		}
		RefreshCombatIdle();
		m_impl->combatBank.loaded = true;

		REX::INFO("[Locomotion] Loaded combat bank '{}' ({} clips [{} pivots, {} boxCuts, {} standTurns, {} jump/fall/land, {} slide], {} frames)",
			source.string(), cDb.clips.size(), pivotCount, boxCount, standTurnCount,
			m_impl->combatBank.airborne.JumpClipCount(),
			m_impl->combatBank.slide.SlideClipCount(), cDb.frames.size());
		return true;
	}

	void LocomotionDriver::RefreshCombatIdle()
	{
		const auto& cClips = m_impl->combatBank.Motion().Clips();
		const int expectedJoints = cClips.NumJoints();
		m_impl->combatBank.hasIdleHipsRef = false;
		if (m_impl->waistBridge.com >= 0 && m_impl->waistBridge.hips >= 0) {
			auto captureIdleHipsRef = [&](std::int32_t clipIdx, float outRef[4]) -> bool {
				if (clipIdx < 0 || static_cast<std::size_t>(clipIdx) >= cClips.animations.size()) {
					return false;
				}
				ozz::animation::SamplingJob job;
				job.animation = cClips.animations[static_cast<std::size_t>(clipIdx)].get();
				job.context = &m_impl->samplingCtxs[0];
				job.ratio = 0.0f;
				job.output = ozz::make_span(m_impl->slotSoa[0]);
				if (!job.Run()) {
					return false;
				}
				UnpackSoaToAoS(m_impl->slotSoa[0], expectedJoints, m_impl->targetPose);
				const auto comI = static_cast<std::size_t>(m_impl->waistBridge.com);
				const auto hipsI = static_cast<std::size_t>(m_impl->waistBridge.hips);
				Math::QuatMul(m_impl->targetPose[comI].rot, m_impl->targetPose[hipsI].rot, outRef);
				Math::QuatNormalize(outRef);
				return true;
			};
			const bool okStand = captureIdleHipsRef(m_impl->combatBank.standIdle, m_impl->combatBank.standIdleHipsActorRef);
			const bool okCrouch = captureIdleHipsRef(m_impl->combatBank.crouchIdle, m_impl->combatBank.crouchIdleHipsActorRef);
			if (okStand && !okCrouch) {
				std::memcpy(m_impl->combatBank.crouchIdleHipsActorRef, m_impl->combatBank.standIdleHipsActorRef, sizeof(m_impl->combatBank.standIdleHipsActorRef));
			}
			m_impl->combatBank.hasIdleHipsRef = okStand;
		}
	}

	bool LocomotionDriver::SelectPlayerPacks(const FrameContext& ctx, bool combat, std::string_view surface)
	{
		PackState state;
		if (m_impl->packs.HasSexOverrides() && ctx.player) {
			const auto base = ctx.player->GetBaseObject();
			const auto* npc = base ? base->As<RE::TESNPC>() : nullptr;
			if (npc) {
				const auto sex = npc->GetSex();
				if (sex == RE::SEX::kFemale) state.player = Audience::Female;
				else if (sex == RE::SEX::kMale) state.player = Audience::Male;
			}
		}
		state.spacesuit = ctx.isWearingSpacesuit;
		state.weaponDrawn = ctx.weaponState != 0;
		state.lowGravity = PackState::LowGravity(ctx.hasGravityScale, ctx.nativeGravityScale, ctx.isZeroG);
		if (m_impl->packs.NeedsEquipment()) {
			const auto primary = PackEquipment::Sample(ctx.nowSec, m_impl->weaponTypes);
			state.weapon = primary.id;
			state.weaponType = primary.type;
		}
		state.surface = surface;
		const auto selected = m_impl->packs.Select(state);
		auto& bank = combat ? m_impl->combatBank : m_impl->holsteredBank;
		const auto* next = combat ? selected.combat : selected.holstered;
		if (bank.variant == next) return false;
		for (auto& cursor : m_impl->samplingCtxs) cursor.Invalidate();
		bank.variant = next;
		bank.BindGroundSelectors();
		if (combat) RefreshCombatIdle();
		REX::DEBUG("[Locomotion] Animation pack transition (bank={}, sex={}, suit={}, drawn={}, lowG={}, surface={}, primary={:08X}, type={})",
			combat ? "combat" : "holstered", static_cast<unsigned>(state.player), state.spacesuit, state.weaponDrawn,
			state.lowGravity ? int(*state.lowGravity) : -1, state.surface, state.weapon, kWeaponTypes[static_cast<unsigned>(state.weaponType)]);
		return true;
	}

	bool LocomotionDriver::IsLoaded() const noexcept
	{
		return m_impl->loaded.load(std::memory_order_acquire);
	}

	void LocomotionDriver::OnWorldReset()
	{
		std::scoped_lock l{ m_impl->lock };
		Movement::Directional::SetSmoothMoverAllowed(false);
		Movement::Directional::SetCombatSmoothMoverAllowed(false);
		Movement::Directional::SetNativeMovementOverride(false);
		Movement::Directional::SetPowerTargetAimActive(false);
		Movement::Directional::SetSlideHeadingLock(false);
		PackEquipment::Reset();
		m_impl->binding.Invalidate();
		m_impl->trajectory.Reset();
		m_impl->stopRotation = {};
		m_impl->wall.Reset();
		m_impl->jumpHandoff = {};
		m_impl->slideHandoff = {};
		m_impl->wallReach.Reset();
		m_impl->wallStep.Reset();
		m_impl->turnPhase.Reset();
		m_impl->blendStack.Reset();
		m_impl->inertializer.Reset();
		m_impl->stackInertializer.Reset();
		m_impl->upperBodyRelease.Reset();
		m_impl->offsetRoot.Reset();
		m_impl->leanAndLook.Reset();
		m_impl->groundedDynamics.Reset();
		m_impl->aerialDynamics.Reset();
		m_impl->armClearance.Reset();
		m_impl->footLock.Reset();
		m_impl->hasPrevGroundedSpeed = false;
		m_impl->smoothedForwardDecelMps2 = 0.0f;
		m_impl->combatCrouchLiftAlpha = 0.0f;
		m_impl->footstepCtrl.Reset();
		m_impl->holsteredBank.airborne.Reset();
		m_impl->combatBank.airborne.Reset();
		m_impl->holsteredBank.slide.Reset();
		m_impl->combatBank.slide.Reset();
		m_impl->idleBreak.Reset();
		m_impl->mode = DriveMode::kInactive;
		m_impl->activeBankMode = BankMode::kNone;
		m_impl->releaseBankMode = BankMode::kNone;
		m_impl->lastStampedUpperBody = true;
		m_impl->lastStampedHeadNeck = true;
		m_impl->currentClip = -1;
		m_impl->localTimeSec = 0.0f;
		m_impl->playRate = 1.0f;
		m_impl->lastFrameSec = -1.0;
		m_impl->lastSearchSec = -1.0;
		m_impl->lastSwitchSec = -1.0;
		m_impl->lastInputChangeNs = 0;
		m_impl->dtSmoother.Reset();
		m_impl->zeroInputSinceSec = -1.0;
		m_impl->stopDebouncePending = false;
		m_impl->prevEffectiveSprint = false;
		m_impl->prevWalkMode = false;
		m_impl->prevIsSneaking = false;
		m_impl->prevSustainedCut90 = false;
		m_impl->prevEffectiveReversal = false;
		m_impl->prevStrafeReversal = false;
		m_impl->prevStrafeCut90 = false;
		m_impl->prevIsMoving = false;
		m_impl->standTurnStalled = false;
		m_impl->combatTurnGate.Reset();
		m_impl->slopeEstimator.Reset();
		m_impl->hasPrevLiveFk = false;
		m_impl->hasPoseHistory = false;
		m_impl->wasActiveLastFrame = false;
		m_impl->failedRig = {};
		m_impl->rigIncompatible = false;
		m_impl->interactionGuard.Reset();
		m_impl->curInteractYield = {};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		m_impl->loggedCombatEntry = false;
		m_impl->yieldLogCount = 0;
		m_impl->stanceLogCount = 0;
		m_impl->airborneLogCount = 0;
		m_impl->slideLogCount = 0;
		m_impl->prevLoggedAirPhase = AirbornePhase::kGrounded;
		m_impl->prevLoggedSlidePhase = SlidePhase::kInactive;
		m_impl->rebindLogCount = 0;
		m_impl->loggedIdleDiag = false;
		m_impl->loggedRunDiag = false;
		m_impl->loggedTerrainDiag = false;
#endif
		m_impl->lastGroundNormalWorld = { 0.0f, 0.0f, 1.0f };
		m_impl->hasLastGroundNormal = false;
		m_impl->footRayCache[0].valid = false;
		m_impl->footRayCache[1].valid = false;
		m_impl->heightScaleComputed = false;
		m_impl->liveHeightScale = 1.0f;
		m_impl->externalHandbackPose.clear();
		m_impl->externalHandbackSec = -1.0;
		m_impl->hasExternalHandbackPose = false;
		m_impl->hasExternalHandbackFeet = false;
	}

	void LocomotionDriver::CaptureExternalHandbackPose(RE::BGSModelNode* modelNode, double nowSec, float deltaTime) noexcept
	{
		std::scoped_lock l{ m_impl->lock };
		if (!m_impl->loaded.load(std::memory_order_relaxed) || !m_impl->holsteredBank.loaded ||
		    m_impl->mode != DriveMode::kInactive || !modelNode ||
		    !m_impl->EnsureBound(modelNode, /*allowIncompatibleNotice=*/false)) {
			return;
		}
		const float* localBuf = reinterpret_cast<const float*>(modelNode->rig->local->data);
		m_impl->CaptureExternalHandbackSnapshot(localBuf, nowSec, deltaTime);
	}

	bool LocomotionDriver::RestampCachedPose(RE::BGSModelNode* modelNode,
		const OSFLocomotionBlackboardV1& replay) noexcept
	{
		std::scoped_lock l{ m_impl->lock };
		if (m_impl->mode == DriveMode::kInactive || !modelNode || !modelNode->rig ||
		    !modelNode->rig->local || !modelNode->rig->local->data ||
		    !m_impl->binding.MatchesSkeleton(modelNode) || m_impl->binding.nodeCount != modelNode->nodes.size()) {
			return false;
		}
		auto* localBuf = reinterpret_cast<float*>(modelNode->rig->local->data);
		return m_impl->StampDisplayedPose(modelNode, localBuf, m_impl->lastStampedUpperBody,
			m_impl->lastStampedHeadNeck, &replay);
	}

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* modelNode, const FrameContext& rawCtx)
	{
		auto ctx = rawCtx;  // Matching may project intent along a wall. Leave input and the movement filter untouched.
		DriverStatus status{};
		Audio::FootstepKind pendingFootstep = Audio::FootstepKind::kNone;
		{
			std::scoped_lock l{ m_impl->lock };
			status.loaded = m_impl->loaded.load(std::memory_order_relaxed);
			status.enabled = status.loaded && State::InterOp::GameplayReady() && ctx.motion.settings && ctx.motion.settings->profile.enabled;
			status.visualHeadingRad = ctx.headingRad;
			const bool allowRigWarn = !ctx.isFirstPerson && (ctx.cameraState == RE::CameraState::kThirdPerson);
			if (!status.loaded || !ctx.motion.settings || !modelNode || !m_impl->EnsureBound(modelNode, allowRigWarn)) {
				Movement::Directional::ResetSettingsPose();
				m_impl->wall.Reset();
				m_impl->jumpHandoff = {};
				m_impl->slideHandoff = {};
				m_impl->holsteredBank.slide.OnYielded();
				m_impl->combatBank.slide.OnYielded();
				m_impl->wallReach.Reset();
				m_impl->wallStep.Reset();
				status.yieldReason = !status.loaded ? "dbUnloaded" : "incompatibleRig";
				Movement::Directional::SetRigCompatible(false);
				Movement::Directional::SetSmoothMoverAllowed(false);
				Movement::Directional::SetCombatSmoothMoverAllowed(false);
				Movement::Directional::SetNativeMovementOverride(false);
				Movement::Directional::SetPowerTargetAimActive(false);
				Movement::Directional::SetSlideHeadingLock(false);
				Movement::Directional::SetLoweredWeapon360Blocked(false);
				Movement::Directional::SetInteractionFacingBlocked(false);
				Audio::Footsteps::SetLocomotionActive(false);
				return status;
			}
			Movement::Directional::SetRigCompatible(true);

			float* localBuf = reinterpret_cast<float*>(modelNode->rig->local->data);
			const auto& authMotion = ctx.motion;

			float clampedDt = 1.0f / 60.0f;
			m_impl->AdvanceClockAndZHistory(ctx, clampedDt, authMotion.hasSimDt, authMotion.simDt);
			const auto& feelCfg = authMotion.settings->profile;

			const auto interactYield = m_impl->interactionGuard.Update({
				.nowSec = ctx.nowSec,
				.animObjActive = ctx.animObjActive,
				.powerCastActive = ctx.isPowerCasting,
				.furnitureExit = ctx.isFurnitureExit,
				.pairedAnim = ctx.isPairedAnim,
				.staggered = ctx.isStaggered,
				.paralyzed = ctx.player && ctx.player->IsParalyzed(),
				.bleedingOut = ctx.isBleedingOut,
				.holdSec = 0.20,
				.powerCastHoldSec = 0.12,
			});
			m_impl->curInteractYield = interactYield;

			const float rawMoveMag = Math::FastHypot(ctx.input.moveX, ctx.input.moveY);
			const bool rawHasMoveInput = Movement::HasActiveMoveInput(rawMoveMag);
			const bool stationaryAnimObj = interactYield.animObjHeld &&
			                               !rawHasMoveInput &&
			                               (m_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			// Player_Melee.agx (holstered) plays CastSelf/CastTarget full-body when Standing and
			// UpperBody_BoneWeights-masked when moving. Yield full-body when holstered & stationary
			// (covers full-body cast stances & Moon Form), while keeping combat lower-body legs steady
			// when weapon-drawn (where GunActions/MeleeActions always layer casts on the upper body).
			const bool stationaryPowerCast = (ctx.weaponState == 0) &&
			                                 interactYield.powerCastHeld &&
			                                 !rawHasMoveInput &&
			                                 (m_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			const bool leaseYieldMovement = (ctx.externalLeaseMask & kOSFLease_YieldMovement) != 0u;
			const bool leaseYieldFullBody = (ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
			const bool leaseYieldAirborne = (ctx.externalLeaseMask & kOSFLease_YieldAirbornePose) != 0u;
			const bool baseCommon =
				status.enabled &&
				feelCfg.enableMotionMatching &&
				ctx.cameraState == RE::CameraState::kThirdPerson &&
				!ctx.isFirstPerson &&
				!ctx.isSittingOrSleeping && !ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!stationaryAnimObj &&
				!stationaryPowerCast &&
				!ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody;
			const bool wantsHolstered = baseCommon && (ctx.weaponState == 0) && !ctx.input.IsHeld(Input::Action::kDraw);
			const bool loweredWeapon360Active = (ctx.weaponState != 0) && Movement::Directional::IsLoweredWeapon360Active();
			const bool forceTargetStrafe = ctx.isPowerTargetAim && interactYield.powerCastHeld;
			const bool wantsSlide = m_impl->slideHandoff.Update(
				feelCfg.slideAnimations, ctx.isSliding, m_impl->ActiveBank().slide);
			BankMode targetBankMode = BankMode::kNone;
			if (baseCommon && ctx.weaponState != 0) {
				const auto weaponPolicy = Movement::ResolveWeaponDrawnMotionPolicy(
					feelCfg.enableCombatLocomotion,
					loweredWeapon360Active,
					forceTargetStrafe,
					m_impl->holsteredBank.loaded,
					m_impl->combatBank.loaded,
					wantsSlide && m_impl->combatBank.slide.IsConfigured());
				if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kLowered360LowerBody) {
					targetBankMode = BankMode::kWeaponLowered360LowerBody;
				} else if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kCombatStrafeLowerBody) {
					targetBankMode = BankMode::kCombatLowerBody;
				}
			} else if (wantsHolstered) {
				const bool forceHolsteredTargetStrafe = forceTargetStrafe && m_impl->combatBank.loaded;
				const auto holsteredPolicy = Movement::ResolveHolsteredMotionPolicy(
					Movement::Directional::IsEnabled() && !forceHolsteredTargetStrafe,
					m_impl->combatBank.loaded);
				if (holsteredPolicy == Movement::HolsteredMotionPolicy::kFree360FullBody) {
					targetBankMode = BankMode::kHolsteredFullBody;
				} else if (holsteredPolicy == Movement::HolsteredMotionPolicy::kCameraStrafeFullBody) {
					targetBankMode = BankMode::kHolsteredStrafeFullBody;
				}
			}
			const bool combatMode = IsStrafeBankMode(targetBankMode);
			const bool lowerBodyOnly = IsLowerBodyOnlyBankMode(targetBankMode);
			const DriveMode prevMode = m_impl->mode;
			const bool prevStampedUpper = m_impl->lastStampedUpperBody;

			// Only the advancing player pass can select a new table. Use the same
			// inertialized transition as a bank switch, keeping clock, trajectory,
			// rig binding, action holds and ownership intact.
			const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
			const bool packChanged = targetBankMode != BankMode::kNone && m_impl->selectByState &&
				SelectPlayerPacks(ctx, combatMode, surface.context.View());
			if (targetBankMode != BankMode::kNone && (packChanged || targetBankMode != m_impl->activeBankMode)) {
				const SlideController prevSlide = m_impl->ActiveBank().slide;
				if (m_impl->mode == DriveMode::kActive &&
				    IsFullBodyBankMode(m_impl->activeBankMode) &&
				    IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Drawing weapon while active in Full-Body: smoothly fade upper body into
					// Starfield's live draw pose over 120ms while inertializing lower body into the weapon bank.
					m_impl->upperBodyRelease.Start(m_impl->displayedPose, 0.12f);
					m_impl->ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/false);
				} else if (m_impl->mode == DriveMode::kActive &&
				           IsLowerBodyOnlyBankMode(m_impl->activeBankMode) &&
				           IsFullBodyBankMode(targetBankMode)) {
					// Finished sheathing weapon: seed inertializer with exact composite on-screen pose
					// (live vanilla upper body + displayed lower body & waist) so holstered entry has 0 pop.
					m_impl->CaptureLivePose(localBuf);
					for (std::uint16_t idx : m_impl->binding.lowerAndWaistOzzIndices) {
						if (idx < m_impl->livePose.size() && idx < m_impl->displayedPose.size()) {
							m_impl->livePose[idx] = m_impl->displayedPose[idx];
						}
					}
					m_impl->inertializer.SeedDisplayed(m_impl->livePose);
					m_impl->ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
				} else if (m_impl->mode == DriveMode::kActive &&
				           IsLowerBodyOnlyBankMode(m_impl->activeBankMode) &&
				           IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Both banks leave the upper body to Starfield. Blend from the displayed legs and waist.
					m_impl->inertializer.SeedDisplayed(m_impl->displayedPose);
					m_impl->ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
				} else if (m_impl->mode == DriveMode::kActive &&
				           IsFullBodyBankMode(m_impl->activeBankMode) &&
				           IsFullBodyBankMode(targetBankMode)) {
					// Switching live between 360-deg full-body and camera-facing 8-way strafe full-body
					// (e.g. toggling 360 movement off OR entering/exiting holstered CastTarget aim-strafe):
					// preserve composite on-screen pose when upper body was yielded to vanilla (Cast/AnimObj).
					if (!prevStampedUpper) {
						m_impl->CaptureLivePose(localBuf);
						for (std::uint16_t idx : m_impl->binding.lowerAndWaistOzzIndices) {
							if (idx < m_impl->livePose.size() && idx < m_impl->displayedPose.size()) {
								m_impl->livePose[idx] = m_impl->displayedPose[idx];
							}
						}
						m_impl->inertializer.SeedDisplayed(m_impl->livePose);
					} else {
						m_impl->inertializer.SeedDisplayed(m_impl->displayedPose);
					}
					m_impl->ResetTransientBankState(ctx.headingRad, ctx.capsulePos, /*resetUpperBodyRelease=*/true);
				} else if (m_impl->mode == DriveMode::kReleasing &&
				           IsFullBodyBankMode(m_impl->releaseBankMode) &&
				           IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Player tapped R to draw: brief 1-2 frame drawHeld release into weaponState != 0.
					m_impl->upperBodyRelease.Start(m_impl->displayedPose, 0.10f);
					m_impl->currentClip = -1;
				} else {
					m_impl->upperBodyRelease.Reset();
					m_impl->currentClip = -1;
				}
				m_impl->activeBankMode = targetBankMode;
				if (prevSlide.IsActive()) {
					m_impl->ActiveBank().slide.AdoptFrom(prevSlide);
				}
				m_impl->hasPoseHistory = false;
				m_impl->lastSearchSec = -1.0;
				m_impl->lastSwitchSec = -1.0;
				m_impl->prevStrafeReversal = false;
				m_impl->prevStrafeCut90 = false;
				m_impl->standTurnStalled = false;
				m_impl->combatTurnGate.SyncHeading(ctx.headingRad);
			}

			// Start smooth upper-body transitions BEFORE SelectAndSampleClips overwrites displayedPose:
			//   - Entering Starborn Power cast / AnimObj upper-body yield while active in full-body -> 90ms fade out.
			//   - Exiting upper-body yield back into full-body while staying active -> 160ms fade back in.
			if (targetBankMode != BankMode::kNone && !lowerBodyOnly && prevMode == DriveMode::kActive) {
				const bool leaseYieldUpperNow = (ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool vanillaUpperYieldNow = interactYield.animObjHeld || interactYield.powerCastHeld;
				const bool wantsUpperYieldNow = leaseYieldUpperNow || vanillaUpperYieldNow;
				if (!leaseYieldUpperNow && vanillaUpperYieldNow && prevStampedUpper && !m_impl->upperBodyRelease.IsReleasing()) {
					m_impl->upperBodyRelease.Start(m_impl->displayedPose, 0.09f);
				} else if (!wantsUpperYieldNow && !prevStampedUpper && !m_impl->upperBodyRelease.IsReacquiring()) {
					m_impl->CaptureLivePose(localBuf);
					m_impl->upperBodyRelease.StartReacquire(m_impl->livePose, 0.16f);
				}
			}

			auto& activeBank = m_impl->ActiveBank();
			const bool extDriveActive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active;
			const bool allowWall = targetBankMode == BankMode::kHolsteredFullBody &&
				ctx.terrainProbeAllowed && ctx.player && authMotion.hasVelocity &&
				!leaseYieldMovement && !leaseYieldAirborne && !extDriveActive &&
				!(ctx.externalLeaseMask & (kOSFLease_YieldUpperBody | kOSFLease_PreserveTeleportVel)) &&
				!interactYield.animObjHeld && !interactYield.powerCastHeld &&
				!ctx.isSneaking && !ctx.input.IsHeld(Input::Action::kJump) && !ctx.input.IsHeld(Input::Action::kActivate) &&
				!activeBank.airborne.IsAirborneOrLanding() && !ctx.inJumpState && !ctx.isInAir &&
				(!ctx.hasSyncJumpState || ctx.syncJumpState == 0) &&
				(!ctx.hasIsTouchingGround || ctx.isTouchingGround) &&
				!ctx.isLandingGraph && !ctx.isMantling && !ctx.isZeroG && !ctx.isSwimming &&
				!ctx.isClimbingLadder && !ctx.isInCover && !ctx.isSliding && !activeBank.slide.IsActive() &&
				!ctx.isGravDashing && !ctx.isExternalGlide;
			const auto& pos = ctx.capsulePos;
			m_impl->wall.Update(allowWall, ctx.nowSec, clampedDt, pos.x, pos.y, pos.z, ctx.cameraYawRad,
				ctx.input.moveX, ctx.input.moveY, ctx.motion.velX, ctx.motion.velY,
				[&](float ux, float uy, float reach, float height) noexcept -> WallHit {
					void* world = StarfieldTerrainProbe::ResolvePhysicsWorld(ctx.player);
					if (!world) return {};
					const RigMath::Vec3 start{ pos.x, pos.y, pos.z + height };
					const RigMath::Vec3 end{ pos.x + ux * reach, pos.y + uy * reach, start.z };
					const auto hit = StarfieldTerrainProbe::CastWorldRay(ctx.player, world, start, end);
					if (!hit.valid) return {};
					const auto& n = hit.normalWorld;
					const auto contact = Movement::Directional::ReadPlayerHavokContact();
					const bool touching = contact.valid && contact.wallContact &&
						contact.wallNormal[0] * n.x + contact.wallNormal[1] * n.y > 0.75f;
					return { hit.distanceM, n.x, n.y, n.z, contact.capsuleRadiusM, touching };
				}, feelCfg.wallBracing);

			if (!allowWall || !feelCfg.wallBracing) {
				m_impl->wallReach.Reset();
				m_impl->wallStep.Reset();
			}
			const bool blocked = m_impl->wall.Blocked();
			const float matchMoveMag = blocked ? Math::FastHypot(ctx.input.moveX, ctx.input.moveY) : rawMoveMag;
			const bool inReversalPivot = !combatMode && !blocked && Movement::Directional::InReversalPivot();
			const float committedTurnSign = !combatMode && !blocked ? Movement::Directional::CommittedTurnSign() : 0.0f;
			const float activeTurnSign = !combatMode && !blocked ? Movement::Directional::ActiveTurnSign() : 0.0f;
			const bool walkMode = Movement::Directional::IsWalkMode();
			const float liveSpeedScale = Movement::Directional::LiveSpeedScale();
			const float desiredPhysSpeed = blocked ? Math::FastHypot(authMotion.velX, authMotion.velY) : Movement::Directional::DesiredTargetSpeedMps();
			// A held sprint may have been denied by the native walk cap. Match the resolved gait.
			const bool effectiveSprint = !ctx.isSneaking && Movement::HasActiveMoveInput(matchMoveMag) && !walkMode &&
			                             (ctx.isSprinting || (!combatMode && Movement::Directional::IsSprinting()));
			const bool likelyStationaryCombat = combatMode && (m_impl->mode == DriveMode::kActive) &&
			                                    !rawHasMoveInput &&
			                                    (m_impl->trajectory.SmoothedSpeedXY() < 0.30f);
			const float combatPreOffsetCw = (combatMode && m_impl->mode == DriveMode::kActive)
				? (likelyStationaryCombat
					? m_impl->offsetRoot.AbsorbedYawOffsetCw(ctx.headingRad)
					: m_impl->offsetRoot.VisualYawOffsetCw())
				: 0.0f;
			const float preVisualHeading = (m_impl->mode == DriveMode::kActive)
				? (combatMode
					? Math::Wrap2Pi(ctx.headingRad + combatPreOffsetCw)
					: m_impl->offsetRoot.VisualWorldHeading(ctx.headingRad))
				: ctx.headingRad;

			const auto& activeDb = activeBank.Motion().Database();
			const auto bankClipSpeeds = activeBank.Motion().ClipSpeeds();
			auto trajCfg = feelCfg.trajectory;
			surface.motion.ApplyTo(trajCfg);
			trajCfg.walkClipSpeedMps = bankClipSpeeds.walk;
			trajCfg.jogClipSpeedMps = bankClipSpeeds.jog;
			trajCfg.sprintClipSpeedMps = bankClipSpeeds.sprint;
			Matching::QueryFeatures query{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryHistory);
				if (combatMode) {
					// Always feed live cameraYawRad so TrajectoryPredictor::m_smoothedCamYawRateCw stays
					// continuous (zero artificial velocity spike when combatTurnGate opens on frame 1 of a
					// lowered-weapon turn or when leaving free-orbit); suppression zeroes turnInPlaceDeltaCw.
					m_impl->trajectory.UpdateHistoryStrafe(
						ctx.nowSec, ctx.capsulePos.x, ctx.capsulePos.y,
						ctx.headingRad, ctx.cameraYawRad, ctx.input.moveX, ctx.input.moveY,
						effectiveSprint, walkMode, query, trajCfg,
						ctx.isSneaking, ctx.hasNativeSpeed, ctx.nativeSpeed, combatPreOffsetCw,
						authMotion.hasVelocity, authMotion.velX, authMotion.velY, clampedDt);
				} else {
					m_impl->trajectory.UpdateHistory(
						ctx.nowSec, ctx.capsulePos.x, ctx.capsulePos.y,
						preVisualHeading, ctx.cameraYawRad, ctx.input.moveX, ctx.input.moveY,
						effectiveSprint, walkMode, query, trajCfg,
						inReversalPivot, ctx.isSneaking, committedTurnSign,
						authMotion.hasVelocity, authMotion.velX, authMotion.velY,
						liveSpeedScale, desiredPhysSpeed, activeTurnSign, clampedDt,
						authMotion.hasMoverState && !blocked ? &authMotion.moverState : nullptr,
						static_cast<std::size_t>(m_impl->currentClip) < activeDb.clips.size() ?
							&activeDb.clips[m_impl->currentClip] : nullptr);
					CarryWalkSupport(query, m_impl->footLock);
				}
			}
			Movement::Directional::UpdateCapsuleVelocity(blocked ? rawCtx.motion.velX : m_impl->trajectory.SmoothedVelX(),
				blocked ? rawCtx.motion.velY : m_impl->trajectory.SmoothedVelY());

			// Gather current 3D actor-local foot positions for exact Lfoot/Rfoot pose matching against .mmdb.
			// Prefer real live PoseHistory (post-BlendStack + DeadBlending FK) over unblended primary clip rows.
			float liveLFoot[3]{ m_impl->prevLiveLFoot.x, m_impl->prevLiveLFoot.y, m_impl->prevLiveLFoot.z };
			float liveRFoot[3]{ m_impl->prevLiveRFoot.x, m_impl->prevLiveRFoot.y, m_impl->prevLiveRFoot.z };
			bool  hasLiveFeet3D = m_impl->hasPrevLiveFk;
			if (m_impl->mode == DriveMode::kActive && m_impl->hasPoseHistory) {
				liveLFoot[0] = m_impl->poseHistLFoot.x; liveLFoot[1] = m_impl->poseHistLFoot.y; liveLFoot[2] = m_impl->poseHistLFoot.z;
				liveRFoot[0] = m_impl->poseHistRFoot.x; liveRFoot[1] = m_impl->poseHistRFoot.y; liveRFoot[2] = m_impl->poseHistRFoot.z;
				hasLiveFeet3D = true;
			} else if (m_impl->mode == DriveMode::kActive &&
			           m_impl->currentClip >= 0 &&
			           static_cast<std::size_t>(m_impl->currentClip) < activeDb.clips.size()) {
				const auto& curC = activeDb.clips[static_cast<std::size_t>(m_impl->currentClip)];
				float sampleT = m_impl->localTimeSec + clampedDt * m_impl->playRate;
				const float dur = curC.DurationSec();
				if (curC.isLoop && dur > 1e-4f) {
					sampleT = std::fmod(sampleT, dur);
					if (sampleT < 0.0f) sampleT += dur;
				}
				const std::uint32_t cf = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(sampleT * curC.fps)),
					0, static_cast<int>(curC.frameCount) - 1));
				const auto& mf = activeDb.frames[curC.startFrameIndex + cf];
				std::memcpy(liveLFoot, mf.lFootLocal, sizeof(liveLFoot));
				std::memcpy(liveRFoot, mf.rFootLocal, sizeof(liveRFoot));
				hasLiveFeet3D = true;
			}

			AirborneInput airIn{};
			airIn.nowSec = ctx.nowSec;
			airIn.dt = clampedDt;
			airIn.capsuleZ = ctx.capsulePos.z;
			airIn.actualSpeedXY = query.actualSpeedXY;
			airIn.desiredSpeedXY = query.desiredSpeedXY;
			if (targetBankMode == BankMode::kHolsteredFullBody && !ctx.isSneaking &&
			    !extDriveActive && !leaseYieldMovement && !leaseYieldAirborne && !leaseYieldFullBody) {
				airIn.travel.enabled = true;
				airIn.travel.visualHeading = preVisualHeading;
				airIn.travel.velX = m_impl->trajectory.SmoothedVelX();
				airIn.travel.velY = m_impl->trajectory.SmoothedVelY();
				airIn.travel.cameraYaw = ctx.cameraYawRad;
				airIn.travel.moveX = ctx.input.moveX;
				airIn.travel.moveY = ctx.input.moveY;
			}
			airIn.hasMoveIntent = query.isMoving;
			airIn.walkMode = combatMode ? query.walkMode : walkMode;
			airIn.sprintHeld = combatMode ? query.sprintHeld : effectiveSprint;
			airIn.isSneaking = ctx.isSneaking;
			airIn.jumpAnimations = feelCfg.jumpAnimations;
			airIn.jumpPressed = ctx.input.IsHeld(Input::Action::kJump);
			airIn.inReversal = combatMode ? query.strafeReversal : (inReversalPivot || query.inReversal);
			airIn.enteringFromYield = (m_impl->mode != DriveMode::kActive);
			airIn.inJumpState = ctx.inJumpState;
			airIn.hasSyncJumpState = ctx.hasSyncJumpState;
			airIn.syncJumpState = ctx.syncJumpState;
			airIn.hasIsTouchingGround = ctx.hasIsTouchingGround;
			airIn.isTouchingGround = ctx.isTouchingGround;
			airIn.isInAir = ctx.isInAir;
			airIn.isLandingGraph = ctx.isLandingGraph;
			airIn.hasGravityScale = ctx.hasGravityScale;
			airIn.nativeGravityScale = ctx.nativeGravityScale;
			airIn.isMantling = ctx.isMantling;
			airIn.isZeroG = ctx.isZeroG;
			airIn.isSwimming = ctx.isSwimming;
			airIn.isClimbingLadder = ctx.isClimbingLadder;
			airIn.isInCover = ctx.isInCover;
			// Use the same native handoff as a bank without slide clips. This also
			// releases movement and foot placement while Starfield owns the pose.
			const bool nativeSlide = ctx.isSliding &&
				(!wantsSlide || targetBankMode == BankMode::kNone || !activeBank.slide.IsConfigured());
			airIn.isSliding = nativeSlide;
			airIn.isGravDashing = ctx.isGravDashing;
			airIn.isExternalGlide = ctx.isExternalGlide;
			airIn.externalYieldAirborne = leaseYieldAirborne || leaseYieldFullBody;
			airIn.liveLFootY = liveLFoot[1];
			airIn.liveRFootY = liveRFoot[1];
			airIn.hasLiveFeet3D = hasLiveFeet3D;
			std::memcpy(airIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
			std::memcpy(airIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));

			// Cast single downward ground-distance ray when airborne, landing, or sliding (for live ramp pitch).
			const bool probeAirGround =
				activeBank.airborne.IsAirborneOrLanding() || ctx.inJumpState || ctx.isInAir ||
				(ctx.hasSyncJumpState && ctx.syncJumpState != 0);
			const bool probeSlideGround = wantsSlide && !nativeSlide;
			if (probeAirGround || probeSlideGround) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneGroundRay);
				RigMath::Vec3 probeNormal{ 0.0f, 0.0f, 1.0f };
				float probeDistM = 0.0f;
				float probePenM = 0.0f;
				if (m_impl->ProbeAirborneGroundDistance(ctx, probeDistM, probePenM, &probeNormal)) {
					if (probeAirGround) {
						airIn.hasGroundDistance = true;
						airIn.groundDistanceM = probeDistM;
						airIn.groundPenetrationM = probePenM;
					}
					if (probeSlideGround && probeDistM <= 0.45f) {
						m_impl->lastGroundNormalWorld = probeNormal;
						m_impl->hasLastGroundNormal = true;
					}
				}
			}

			const float projLocalTime = m_impl->localTimeSec + clampedDt * m_impl->playRate;
			AirborneStepResult airStep{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneUpdate);
				airStep = activeBank.airborne.Update(
					activeDb, airIn, m_impl->currentClip, projLocalTime, {}, &m_impl->jumpHandoff);
			}

			const bool externalMoveYield = leaseYieldMovement || extDriveActive || ctx.isGravDashing || ctx.isExternalGlide;
			SlideStepResult slideStep{};
			if (!nativeSlide && activeBank.slide.IsConfigured()) {
				SlideInput slideIn{};
				slideIn.dt = clampedDt;
				slideIn.isSliding = ctx.isSliding;
				slideIn.isSneaking = ctx.isSneaking;
				slideIn.hasMoveIntent = query.isMoving;
				slideIn.walkMode = combatMode ? query.walkMode : walkMode;
				slideIn.sprintHeld = combatMode ? query.sprintHeld : effectiveSprint;
				slideIn.inReversal = combatMode ? query.strafeReversal : (inReversalPivot || query.inReversal);
				slideIn.hardCancel = (targetBankMode == BankMode::kNone) || airStep.ownsPose ||
				                     airStep.shouldYieldToVanilla || externalMoveYield;
				slideIn.actualSpeedXY = query.actualSpeedXY;
				slideIn.desiredSpeedXY = query.desiredSpeedXY;
				slideIn.headingRad = ctx.headingRad;
				slideIn.liveLFootY = liveLFoot[1];
				slideIn.liveRFootY = liveRFoot[1];
				slideIn.hasLiveFeet3D = hasLiveFeet3D;
				std::memcpy(slideIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
				std::memcpy(slideIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));
				slideIn.hasGroundNormal = m_impl->hasLastGroundNormal;
				slideIn.groundNormalWorld[0] = m_impl->lastGroundNormalWorld.x;
				slideIn.groundNormalWorld[1] = m_impl->lastGroundNormalWorld.y;
				slideIn.groundNormalWorld[2] = m_impl->lastGroundNormalWorld.z;
				slideStep = activeBank.slide.Update(activeDb, slideIn, m_impl->currentClip, projLocalTime);
			}

			const std::int8_t rawSlopeState = m_impl->UpdateSlopeGrade(
				ctx, clampedDt, airStep.isAirbornePose || airStep.isLandingPose || slideStep.ownsPose);
			query.slopeState = combatMode ? 0 : rawSlopeState;

			const bool wantsActive = targetBankMode != BankMode::kNone && !airStep.shouldYieldToVanilla &&
				(ctx.weaponState == 0 || feelCfg.enableCombatLocomotion || slideStep.ownsPose);
			const bool holsteredSmoothActive =
				wantsActive &&
				(targetBankMode == BankMode::kHolsteredFullBody ||
				 targetBankMode == BankMode::kWeaponLowered360LowerBody ||
				 (targetBankMode == BankMode::kHolsteredStrafeFullBody && Movement::Directional::IsEnabled()));
			const bool combatSmoothActive =
				wantsActive && !holsteredSmoothActive && combatMode;

			// Populate authoritative blackboard telemetry regardless of active/yielded state.
			status.smoothedVelX = m_impl->trajectory.SmoothedVelX();
			status.smoothedVelY = m_impl->trajectory.SmoothedVelY();
			status.verticalVelZ = airStep.verticalVelMps;
			status.horizontalSpeedMps = query.actualSpeedXY;
			status.desiredSpeedMps = query.desiredSpeedXY;
			status.effectiveGravityG = airStep.effectiveGravityG;
			status.groundDistanceM = airIn.hasGroundDistance ? airIn.groundDistanceM : -1.0f;
			status.airbornePhase = static_cast<std::uint8_t>(airStep.phase);
			status.inReversalPivot = inReversalPivot;
			status.boostPackActive = airStep.shouldYieldToVanilla &&
				(airStep.yieldReason == AirborneYieldReason::kBoostPack ||
				 airStep.yieldReason == AirborneYieldReason::kModdedJetpack);
			status.justTouchedDown = airStep.justTouchedDown;
			status.isHeavyLanding = (airStep.justTouchedDown || airStep.isLandingPose) && airStep.isHeavyLanding;
			status.landingImpactSpeedMps = (airStep.justTouchedDown || airStep.isLandingPose) ? airStep.peakImpactSpeedMps : 0.0f;
			status.speedScale = liveSpeedScale;
			status.slopeGrade = query.slopeState;
			if (m_impl->hasLastGroundNormal) {
				status.groundNormal[0] = m_impl->lastGroundNormalWorld.x;
				status.groundNormal[1] = m_impl->lastGroundNormalWorld.y;
				status.groundNormal[2] = m_impl->lastGroundNormalWorld.z;
			}
			if (ctx.isSneaking) {
				status.gait = kOSFGait_Crouch;
			} else if (!query.isMoving && query.actualSpeedXY < 0.25f) {
				status.gait = kOSFGait_Idle;
			} else if (effectiveSprint) {
				status.gait = kOSFGait_Sprint;
			} else if (walkMode || query.actualSpeedXY < 2.20f) {
				status.gait = kOSFGait_Walk;
			} else {
				status.gait = kOSFGait_Run;
			}

			Movement::Directional::SetSneaking(ctx.isSneaking);
			// Note: when MotionMatching is OFF while 360° directional is ON (3-way A/B test mode:
			// "360° + vanilla anim"), SmoothMover yields so vanilla root-motion plays cleanly along
			// 360° heading, while real native overrides (airborne/mantle/slide/cover/bleedout/sit)
			// still yield 360° redirection cleanly.
			const bool realNativeOverride =
				airStep.isAirbornePose ||
				slideStep.isSlidingPose ||
				airStep.shouldYieldToVanilla ||
				externalMoveYield ||
				ctx.isSittingOrSleeping || ctx.isScannerOpen ||
				interactYield.fullBodyActionHeld ||
				stationaryAnimObj ||
				stationaryPowerCast ||
				ctx.osfBlocksLocomotion ||
				leaseYieldFullBody;
			const bool allowPowerTargetAim =
				status.enabled && (ctx.weaponState == 0) &&
				!ctx.isFirstPerson &&
				ctx.cameraState == RE::CameraState::kThirdPerson &&
				!ctx.isSittingOrSleeping && !ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody &&
				!externalMoveYield &&
				!airStep.isAirbornePose &&
				!slideStep.isSlidingPose &&
				!airStep.shouldYieldToVanilla &&
				ctx.isPowerTargetAim &&
				interactYield.powerCastHeld;
			const bool isBoostOrGlide =
				(ctx.hasSyncJumpState && ctx.syncJumpState == 3) ||
				ctx.isExternalGlide ||
				airStep.yieldReason == AirborneYieldReason::kBoostPack ||
				airStep.yieldReason == AirborneYieldReason::kModdedJetpack ||
				airStep.yieldReason == AirborneYieldReason::kExternalGlide;
			const bool blockLowered360Special =
				ctx.isInCover || ctx.isZeroG || ctx.isSwimming ||
				ctx.isClimbingLadder || ctx.isMantling || ctx.isGravDashing ||
				isBoostOrGlide || ctx.isFurnitureExit || ctx.isPairedAnim ||
				ctx.isStaggered || ctx.isBleedingOut || interactYield.fullBodyActionHeld;
			Movement::Directional::SetInteractionFacingBlocked(interactYield.fullBodyActionHeld || stationaryAnimObj ||
				(stationaryPowerCast && !allowPowerTargetAim) || ctx.isInCover || nativeSlide ||
				ctx.isMantling || ctx.isClimbingLadder);
			Movement::Directional::SetLoweredWeapon360Blocked(blockLowered360Special);
			Movement::Directional::SetPowerTargetAimActive(allowPowerTargetAim);
			Movement::Directional::SetSlideHeadingLock(slideStep.isSlidingPose);
			Movement::Directional::SetNativeMovementOverride(realNativeOverride);
			// Pre-authorize the paired weapon-drawn SmoothMover mode while grounded so Frame-0 transitions
			// between Weapon-Lowered Free-360° and 8-Way Combat Strafe carry velocity with zero 1-frame gap.
			const bool allow360Smooth =
				(holsteredSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kCombatLowerBody && m_impl->holsteredBank.loaded)) &&
				!airStep.isAirbornePose && !slideStep.isSlidingPose && !externalMoveYield;
			const bool allowCombatSmooth =
				(combatSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kWeaponLowered360LowerBody && m_impl->combatBank.loaded)) &&
				!airStep.isAirbornePose && !slideStep.isSlidingPose && !externalMoveYield;
			Movement::Directional::SetSmoothMoverAllowed(allow360Smooth);
			Movement::Directional::SetCombatSmoothMoverAllowed(allowCombatSmooth);
			if (blocked || !allow360Smooth || combatMode || realNativeOverride || blockLowered360Special ||
			    allowPowerTargetAim || airStep.ownsPose || slideStep.ownsPose || !activeDb.hasDirectionalStops) {
				query.stopFacing = {};
				query.crouchPivotHeading.reset();
				m_impl->stopRotation = {};
			}

			// A release blend can still stamp a pose after HandleYieldAndRelease clears currentClip.
			const Matching::ClipEntry* sampledClip = nullptr;
			if (!wantsActive) {
				m_impl->HandleYieldAndRelease(modelNode, localBuf, ctx, clampedDt, airStep, query, status);
				status.bankMode = ToPublicBankMode(m_impl->activeBankMode);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				status.lowerOwner = m_impl->ActiveLowerOwnerName();
				status.upperOwner = m_impl->ActiveUpperOwnerName(ctx, IsLowerBodyOnlyBankMode(m_impl->releaseBankMode));
#endif
			} else {
				Impl::SampledFrame sampled{};
				sampledClip = m_impl->SelectAndSampleClips(
					modelNode, localBuf, ctx, clampedDt, matchMoveMag,
					effectiveSprint, walkMode, inReversalPivot, preVisualHeading,
					combatMode, lowerBodyOnly, feelCfg, airStep, slideStep, query, sampled);
				if (sampledClip) {
					pendingFootstep = m_impl->ApplyPoseWarpingAndIK(
						modelNode, localBuf, ctx, clampedDt, combatMode, lowerBodyOnly, feelCfg, airStep, slideStep,
						airIn.groundPenetrationM, query, *sampledClip, sampled);

					status.active = true;
					const auto* primary = m_impl->blendStack.PrimarySlot();
					status.clipIndex = static_cast<std::int16_t>(primary ? primary->poseIndex : m_impl->currentClip);
					status.localTimeSec = m_impl->localTimeSec;
					status.localFrame = m_impl->localTimeSec * sampledClip->fps;
					status.playRate = m_impl->playRate;
					status.bankMode = ToPublicBankMode(m_impl->activeBankMode);
					status.visualHeadingRad = m_impl->offsetRoot.VisualWorldHeading(ctx.headingRad);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					status.lowerOwner = m_impl->ActiveLowerOwnerName();
					status.upperOwner = m_impl->ActiveUpperOwnerName(ctx, lowerBodyOnly);
					status.yieldReason = "none";
					status.secondary = m_impl->secondaryDbg;
					status.secondary.wallStudy[26] = m_impl->wall.Braking() ? 1.f : 0.f;
					status.secondary.wallStudy[27] = static_cast<float>(airStep.phase);
					status.secondary.wallStudy[28] = preVisualHeading;
					status.secondary.wallStudy[29] = airIn.travel.velX;
					status.secondary.wallStudy[30] = airIn.travel.velY;
					status.secondary.wallStudy[31] = status.visualHeadingRad;
#endif
				}
			}
			Movement::Directional::EndSettingsCompose(
				authMotion.settings, HoldsMovementSettings(sampledClip, airStep.isLandingPose));
		}

		// Dispatch native BGSFootstepManager outside m_impl->lock so our
		// mutex is never held across Starfield systems.
		if (pendingFootstep != Audio::FootstepKind::kNone && ctx.player) {
			Audio::Footsteps::EmitFootstep(ctx.player, pendingFootstep);
		}
		return status;
	}
}
