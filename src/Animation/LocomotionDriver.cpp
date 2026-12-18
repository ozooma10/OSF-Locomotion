#include "Animation/LocomotionDriver.h"
#include "Animation/PoseStamp.h"

#include "API/CharacterBus.h"
#include "OSF/LocomotionAPI.h"
#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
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
#if defined(OSF_PRIVATE_WALL)
#include "Animation/WallReach.h"
#include "Animation/WallStep.h"
#endif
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

#include "RE/B/BGSModelNode.h"
#include "RE/P/PlayerCamera.h"

#include <Windows.h>
#include <ShlObj.h>
#ifdef ERROR
#undef ERROR
#endif
#include <immintrin.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		bool IsHeadNeckBoneName(const std::string& a_lower) noexcept
		{
			return a_lower == "c_neck" ||
			       a_lower == "c_neck_twist" ||
			       a_lower == "c_neck1" ||
			       a_lower == "c_head";
		}

		std::filesystem::path GetPluginDirectory()
		{
			HMODULE mod = nullptr;
			if (!GetModuleHandleExW(
					GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
					reinterpret_cast<LPCWSTR>(&GetPluginDirectory),
					&mod) ||
				!mod) {
				return {};
			}
			wchar_t buf[MAX_PATH * 2]{};
			const DWORD len = GetModuleFileNameW(mod, buf, static_cast<DWORD>(std::size(buf)));
			if (len == 0 || len >= std::size(buf)) {
				return {};
			}
			return std::filesystem::path(buf, buf + len).parent_path();
		}

#if !OSF_LOCOMOTION_PACKED
		// Store compiled runtime `.ozzcache` packs under %LOCALAPPDATA%\OSF Locomotion\cache\ so
		// MO2 Overwrite stays clean, OneDrive Documents sync cannot lock cache files, and read-only
		// game directories still get warm ~30-55 ms startups.
		std::filesystem::path ResolveOzzCachePath(const std::filesystem::path& a_mmdbPath)
		{
			const auto stem = a_mmdbPath.stem();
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
			auto fallback = a_mmdbPath;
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

		[[nodiscard]] static bool IsStrafeBankMode(BankMode a_mode) noexcept
		{
			return a_mode == BankMode::kCombatLowerBody || a_mode == BankMode::kHolsteredStrafeFullBody;
		}

		[[nodiscard]] static bool IsFullBodyBankMode(BankMode a_mode) noexcept
		{
			return a_mode == BankMode::kHolsteredFullBody || a_mode == BankMode::kHolsteredStrafeFullBody;
		}

		[[nodiscard]] static bool IsLowerBodyOnlyBankMode(BankMode a_mode) noexcept
		{
			return a_mode == BankMode::kCombatLowerBody || a_mode == BankMode::kWeaponLowered360LowerBody;
		}

		[[nodiscard]] static std::uint8_t ToPublicBankMode(BankMode a_mode) noexcept
		{
			switch (a_mode) {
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
			Matching::FootChange     footChange;
			Matching::SprintCurve    sprintCurve;
			bool                     hasGroundSelectors = false;
			void BindGroundSelectors() noexcept
			{
				const auto& db = Motion().Database();
				hasGroundSelectors = std::ranges::any_of(db.clips, &Matching::ClipEntry::requiresGroundSelector);
				footChange.Configure(db);
				sprintCurve.Bind(db);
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
			[[nodiscard]] bool MatchesSkeleton(const RE::BGSModelNode* a_model) const noexcept
			{
				return modelNode == a_model && rig == a_model->rig && nodesData == a_model->nodes.data() &&
				       rigBoneCount == a_model->rigBoneCount && hipsNodeIndex < a_model->nodes.size() &&
				       a_model->nodes[hipsNodeIndex].rigIndex == hipsRig;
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
		std::atomic_bool               enabled{ true };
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
#if defined(OSF_PRIVATE_WALL)
		WallReach                      wallReach;
		WallStep                       wallStep;
#endif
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
		std::uint32_t           rebindLogCount = 0;
#endif
		RigMath::FailedRigBinding failedRig{};
		bool                    rigIncompatible = false;
		bool                    warnedIncompatibleRig = false;
		Movement::InteractionYieldGuard         interactionGuard;
		Movement::InteractionYieldGuard::Output curInteractYield{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		AirbornePhase           prevLoggedAirPhase = AirbornePhase::kGrounded;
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
		std::uint32_t cachedFeelVersion = 0;
		Config::FeelProfile cachedFeel = Config::FeelProfile::MakePreset(Config::FeelPreset::kResponsive);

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
			const std::vector<Matching::InertialPoseJoint>& a_pose,
			const LegChainIndices&                          a_chain) noexcept
		{
			if (!a_chain.Valid()) return 0.0f;
			auto len3 = [](const float p[3]) noexcept {
				return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
			};
			// Sum of |C_Hips->Thigh| + |Thigh->Calf| + |Calf->Foot| local bone lengths.
			const auto& jThigh = a_pose[static_cast<std::size_t>(a_chain.thigh)];
			const auto& jCalf = a_pose[static_cast<std::size_t>(a_chain.calf)];
			const auto& jFoot = a_pose[static_cast<std::size_t>(a_chain.foot)];
			return std::abs(jThigh.pos[0]) + len3(jCalf.pos) + len3(jFoot.pos);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		void LogPoseSnapshot(const char* a_tag, const float* a_localBuf, const RE::BGSModelNode* a_model) const
		{
			if (!a_localBuf || !a_model) return;
			constexpr std::string_view kInspect[] = {
				"root", "com", "c_hips", "c_waist", "c_spine", "c_chest", "c_neck", "c_head",
				"l_thigh", "l_calf", "l_foot", "r_thigh", "r_calf", "r_foot",
				"l_clavicle", "l_biceps", "l_forearm", "l_wrist"
			};
			const auto& activeDb = ActiveBank().Motion().Database();
			REX::INFO("[PoseDiag] === {} (clip={}, frame={:.1f}, rate={:.2f}, heightScale={:.4f}) ===",
				a_tag, currentClip,
				(currentClip >= 0 && static_cast<std::size_t>(currentClip) < activeDb.clips.size())
					? localTimeSec * activeDb.clips[static_cast<std::size_t>(currentClip)].fps : -1.0f,
				playRate, liveHeightScale);
			for (const auto& entry : a_model->nodes) {
				if (!entry.node || entry.rigIndex >= a_model->rigBoneCount) continue;
				const char* rawName = entry.node->name.c_str();
				if (!rawName) continue;
				const auto lower = Math::ToLower(rawName);
				bool match = false;
				for (const auto& k : kInspect) {
					if (lower == k) { match = true; break; }
				}
				if (!match) continue;
				const float* s = a_localBuf + static_cast<std::size_t>(entry.rigIndex) * 16;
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

		bool EnsureBound(const RE::BGSModelNode* a_model, bool a_allowIncompatibleNotice)
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverEnsureBound);
			if (!a_model || !a_model->rig || !a_model->rig->local || !a_model->rig->local->data) {
				binding.Invalidate();
				failedRig = {};
				return false;
			}
			const auto* rig = a_model->rig;
			const void* nodesData = a_model->nodes.data();
			const std::uint32_t nodeCount = a_model->nodes.size();
			// A new pose buffer can still signal that an incomplete skeleton is ready to retry.
			const RigMath::RigIdentity identity{ a_model, rig, rig->local->data, nodesData, a_model->rigBoneCount, nodeCount };
			if ((warnedIncompatibleRig || !a_allowIncompatibleNotice || a_model->rigBoneCount < 20u) &&
			    failedRig.ShouldSkip(identity)) {
				if (a_allowIncompatibleNotice && a_model->rigBoneCount >= 20u) {
					rigIncompatible = true;
				}
				return false;
			}
			const bool sameSkeleton = binding.MatchesSkeleton(a_model);
			if (sameSkeleton && binding.nodeCount == nodeCount) {
				return !binding.bones.empty();
			}
			if (sameSkeleton && !binding.bones.empty()) {
				// Trailing VFX nodes attached/detached without reallocating rig buffers: verify all bound slots stay intact.
				bool allIntact = true;
				for (const auto& b : binding.bones) {
					if (b.nodeIndex >= nodeCount || a_model->nodes[b.nodeIndex].rigIndex != b.rigIndex) {
						allIntact = false;
						break;
					}
				}
				if (allIntact) {
					binding.nodeCount = nodeCount;
					return true;
				}
			}

			if (binding.modelNode != a_model || binding.rig != rig || binding.rigBoneCount != a_model->rigBoneCount) {
				// The contact plane belongs to the player, not the rig buffers.
				// Attachment changes can rebuild the rig several times during a hold.
				if (binding.modelNode != a_model) {
					wall.Reset();
#if defined(OSF_PRIVATE_WALL)
					wallReach.Reset();
					wallStep.Reset();
#endif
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
			binding.modelNode = a_model;
			binding.rig = rig;
			binding.nodesData = nodesData;
			binding.nodeCount = nodeCount;
			binding.rigBoneCount = a_model->rigBoneCount;

			bool hasLThigh = false;
			bool hasLCalf = false;
			bool hasRThigh = false;
			bool hasRCalf = false;
			for (std::uint32_t idx = 0; idx < nodeCount; ++idx) {
				const auto& entry = a_model->nodes[idx];
				if (!entry.node || entry.rigIndex >= a_model->rigBoneCount) {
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
			auto boneTier = [](const BoundBone& a_b) noexcept -> std::uint8_t {
				if (a_b.region != BoneRegion::kUpperBody) return 0u;
				return a_b.isHeadNeck ? 2u : 1u;
			};
			std::sort(binding.bones.begin(), binding.bones.end(), [&](const BoundBone& a_lhs, const BoundBone& a_rhs) {
				const std::uint8_t tl = boneTier(a_lhs);
				const std::uint8_t tr = boneTier(a_rhs);
				if (tl != tr) return tl < tr;
				return a_lhs.rigIndex < a_rhs.rigIndex;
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
				auto addMiss = [&](const char* a_n, bool a_ok) {
					if (!a_ok) {
						if (!missingCore.empty()) missingCore += ", ";
						missingCore += a_n;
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
				if (a_allowIncompatibleNotice && a_model->rigBoneCount >= 20u) {
					rigIncompatible = true;
					if (!warnedIncompatibleRig) {
						warnedIncompatibleRig = true;
						REX::ERROR("[Locomotion] Incomplete player skeleton (rigBones={}, missing core=[{}]) — reverting to vanilla",
							a_model->rigBoneCount, missingCore);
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
			           (prevModelNode != a_model || binding.hipsRig != prevHipsRig || binding.bones.size() != prevBoneCount)) {
				++rebindLogCount;
				REX::INFO("[Locomotion] Rebound player rig #{} ({} driven bones, nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
					rebindLogCount, binding.bones.size(), binding.nodeCount, binding.rigBoneCount, binding.lFootRig, binding.rFootRig, binding.hipsRig);
#endif
			}
			return !binding.bones.empty();
		}

		void CaptureLivePose(const float* a_localBuf) noexcept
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
				const float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = livePose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			}
		}

		void CaptureExternalHandbackSnapshot(const float* a_localBuf, double a_nowSec, float a_dt) noexcept
		{
			if (!a_localBuf || !holsteredBank.loaded || binding.bones.empty() || a_nowSec <= externalHandbackSec) {
				return;
			}
			CaptureLivePose(a_localBuf);
			externalHandbackPose = livePose;
			if (leftLegChain.Valid() && rightLegChain.Valid()) {
				const LegFkSnapshot fkL = ComputeLegFk(externalHandbackPose, leftLegChain);
				const LegFkSnapshot fkR = ComputeLegFk(externalHandbackPose, rightLegChain);
				const double prevAge = (externalHandbackSec >= 0.0) ? (a_nowSec - externalHandbackSec) : -1.0;
				const float velDt = (prevAge > 1e-3 && prevAge < 0.15)
					? static_cast<float>(prevAge)
					: ((a_dt > 1e-3f && a_dt < 0.25f) ? a_dt : 0.0f);
				if (hasExternalHandbackFeet && prevAge < 0.15 && velDt > 1e-3f) {
					const float invDt = 1.0f / velDt;
					auto blendVel = [&](RigMath::Vec3& a_vel, const RigMath::Vec3& a_cur, const RigMath::Vec3& a_prev) noexcept {
						const float vx = std::clamp((a_cur.x - a_prev.x) * invDt, -8.0f, 8.0f);
						const float vy = std::clamp((a_cur.y - a_prev.y) * invDt, -8.0f, 8.0f);
						const float vz = std::clamp((a_cur.z - a_prev.z) * invDt, -8.0f, 8.0f);
						a_vel.x += (vx - a_vel.x) * 0.70f;
						a_vel.y += (vy - a_vel.y) * 0.70f;
						a_vel.z += (vz - a_vel.z) * 0.70f;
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
			externalHandbackSec = a_nowSec;
			hasExternalHandbackPose = true;
		}

		// Fast 3-bone live capture of COM + C_Spine + C_Spine1 for Combat Lower-Body aim preservation.
		void CaptureWaistLivePose(const float* a_localBuf) noexcept
		{
			const std::size_t n = livePose.size();
			auto readOne = [&](int a_ozzIdx, std::uint16_t a_rigIdx) noexcept {
				if (a_ozzIdx < 0 || static_cast<std::size_t>(a_ozzIdx) >= n || a_rigIdx >= binding.rigBoneCount) {
					return;
				}
				const float* slot = a_localBuf + static_cast<std::size_t>(a_rigIdx) * 16;
				auto& dst = livePose[static_cast<std::size_t>(a_ozzIdx)];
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
			std::size_t                           a_slotIdx,
			std::int32_t                          a_clipIdx,
			float                                 a_timeSec,
			std::vector<ozz::math::SoaTransform>& a_outSoa) noexcept
		{
			const auto& bankClips = ActiveBank().Motion().Clips();
			if (a_slotIdx >= BlendStack::kMaxSlots ||
				a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= bankClips.animations.size()) {
				return false;
			}
			const auto& anim = *bankClips.animations[static_cast<std::size_t>(a_clipIdx)];
			const float dur = anim.duration();
			const float ratio = dur > 1e-5f ? std::clamp(a_timeSec / dur, 0.0f, 1.0f) : 0.0f;

			ozz::animation::SamplingJob job;
			job.animation = &anim;
			job.context = &samplingCtxs[a_slotIdx];
			job.ratio = ratio;
			job.output = ozz::make_span(a_outSoa);
			return job.Run();
		}

		bool StampDisplayedPose(const RE::BGSModelNode* a_model, float* a_localBuf,
			bool a_stampUpperBody, bool a_stampHeadNeck,
			const OSFLocomotionBlackboardV1* a_replay = nullptr) const noexcept
		{
			if (!a_model || !a_localBuf || displayedPose.size() != static_cast<std::size_t>(holsteredBank.Motion().Clips().NumJoints())) {
				return false;
			}
			const auto stampEnd = PoseStampCount(binding.lowerWaistEnd, binding.bodyUpperEnd,
				binding.bones.size(), a_stampUpperBody, a_stampHeadNeck, a_replay);
			if (stampEnd == 0u) return false;
			const std::uint32_t nodeCount = a_model->nodes.size();
			const auto* const nodesPtr = a_model->nodes.data();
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
				float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16u;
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
			const RE::BGSModelNode*      a_model,
			float*                       a_localBuf,
			const AerialDynamicsOutput&  a_out,
			bool                         a_yieldHeadNeck) noexcept
		{
			if (!a_model || !a_localBuf || !a_out.IsNonZero() || !aerialChain.HasSpine()) {
				return;
			}
			const int n = holsteredBank.Motion().Clips().NumJoints();
			if (static_cast<int>(livePose.size()) != n) {
				livePose.resize(static_cast<std::size_t>(n));
			}

			auto isAerialAdditiveOzz = [&](std::uint16_t a_ozzIdx) noexcept -> bool {
				const int idx = static_cast<int>(a_ozzIdx);
				if (idx == aerialChain.com) return true;
				for (int s : aerialChain.spine) {
					if (s >= 0 && idx == s) return true;
				}
				if (!a_yieldHeadNeck) {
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
				const float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				auto& dst = livePose[b.ozzIndex];
				dst.pos[0] = slot[12];
				dst.pos[1] = slot[13];
				dst.pos[2] = slot[14];
				RigMath::MatrixToUnitQuat(slot, dst.rot);
			}

			AerialBodyDynamicsController::ApplyToPose(
				livePose, aerialChain, a_out,
				/*a_combatLowerOnly=*/false,
				a_yieldHeadNeck,
				/*a_applyLegTrail=*/false,
				/*a_applyAdditiveGaze=*/true);

			// Stamp ONLY the modified aerial chain rotations back into rig->local and NiAVObject::local.
			const std::uint32_t nodeCount = a_model->nodes.size();
			for (const auto& b : binding.bones) {
				if (!isAerialAdditiveOzz(b.ozzIndex) || b.rigIndex >= binding.rigBoneCount) {
					continue;
				}
				const auto& src = livePose[b.ozzIndex];
				float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
				RigMath::QuatToMatrix3x3(src.rot, slot);
				slot[3] = 0.0f;
				slot[7] = 0.0f;
				slot[11] = 0.0f;
				if (b.nodeIndex < nodeCount) {
					if (auto* node = a_model->nodes[b.nodeIndex].node) {
						float* nodeLocal = reinterpret_cast<float*>(&node->local);
						std::memcpy(nodeLocal, slot, 12 * sizeof(float));
					}
				}
			}
		}

		bool ComputeLiveFootFeatures(
			const RE::BGSModelNode* a_model,
			const FrameContext&     a_ctx,
			float                   a_dt,
			Matching::QueryFeatures& a_ioQuery) noexcept
		{
			if (!a_ctx.hasPreRoot || !a_model->rig || !a_model->rig->local || !a_model->rig->local->data || !a_model->rig->parents) {
				return false;
			}
			const std::uint32_t rootCount = static_cast<std::uint32_t>(a_model->rootGroupA) + a_model->rootGroupB;
			if (rootCount == 0 ||
				binding.lFootRig >= a_model->rigBoneCount ||
				binding.rFootRig >= a_model->rigBoneCount ||
				binding.hipsRig >= a_model->rigBoneCount) {
				return false;
			}
			const float* locals = reinterpret_cast<const float*>(a_model->rig->local->data);
			const auto lfW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.lFootRig, a_ctx.preRoot);
			const auto rfW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.rFootRig, a_ctx.preRoot);
			const auto hpW = RigMath::ComposeBoneWorld(locals, a_model->rig->parents, a_model->rig->order,
				rootCount, a_model->rigBoneCount, binding.hipsRig, a_ctx.preRoot);
			if (!lfW || !rfW || !hpW) {
				return false;
			}

			const auto lf = RigMath::InversePoint(a_ctx.preRoot, lfW->pos);
			const auto rf = RigMath::InversePoint(a_ctx.preRoot, rfW->pos);
			const auto hp = RigMath::InversePoint(a_ctx.preRoot, hpW->pos);

			a_ioQuery.lFootLocal[0] = lf.x; a_ioQuery.lFootLocal[1] = lf.y; a_ioQuery.lFootLocal[2] = lf.z;
			a_ioQuery.rFootLocal[0] = rf.x; a_ioQuery.rFootLocal[1] = rf.y; a_ioQuery.rFootLocal[2] = rf.z;

			if (hasPrevLiveFk && a_dt > 1e-3f && a_dt < 0.25f) {
				a_ioQuery.lFootVel[0] = std::clamp((lf.x - prevLiveLFoot.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.lFootVel[1] = std::clamp((lf.y - prevLiveLFoot.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.lFootVel[2] = std::clamp((lf.z - prevLiveLFoot.z) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[0] = std::clamp((rf.x - prevLiveRFoot.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[1] = std::clamp((rf.y - prevLiveRFoot.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.rFootVel[2] = std::clamp((rf.z - prevLiveRFoot.z) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[0] = std::clamp((hp.x - prevLiveHips.x) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[1] = std::clamp((hp.y - prevLiveHips.y) / a_dt, -8.0f, 8.0f);
				a_ioQuery.hipsVel[2] = std::clamp((hp.z - prevLiveHips.z) / a_dt, -8.0f, 8.0f);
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
			Telemetry::BoneTraceFrame*  a_trace,
			Telemetry::BoneTraceStage   a_stage) const noexcept
		{
			if (!a_trace) return;
			const auto& clips = ActiveBank().Motion().Clips();
			if (!clips.skeleton) return;
			const auto parents = clips.skeleton->joint_parents();
			const std::size_t s = static_cast<std::size_t>(a_stage);
			if (s >= Telemetry::kBoneTraceStageCount) return;
			const std::size_t n = std::min<std::size_t>(displayedPose.size(), parents.size());
			Telemetry::CaptureActorSpacePose(
				displayedPose.data(),
				parents.data(),
				n,
				traceOzzJoints,
				a_trace->stages[s],
				a_trace->validBoneMask[s]);
			a_trace->flags |= (Telemetry::BoneTraceFlags::kHasStage0 << static_cast<std::uint32_t>(s));
		}
#endif

		// Consolidated transient animation state reset shared across all bank-mode switches.
		void ResetTransientBankState(
			float                a_headingRad,
			const RigMath::Vec3& a_capsulePos,
			bool                 a_resetUpperBodyRelease) noexcept
		{
			stackInertializer.Reset();
			if (a_resetUpperBodyRelease) {
				upperBodyRelease.Reset();
			}
			blendStack.Reset();
			offsetRoot.Reset();
			offsetRoot.SyncCapsuleHeading(a_headingRad);
			offsetRoot.SyncCapsulePosition(a_capsulePos.x, a_capsulePos.y);
			leanAndLook.Reset();
			armClearance.Reset();
			turnPhase.Reset();
			stopRotation = {};
			idleBreak.Reset();
			footLock.SoftReleasePins();
			holsteredBank.airborne.OnYielded();
			combatBank.airborne.OnYielded();
			currentClip = -1;
			releaseBankMode = activeBankMode;
			mode = DriveMode::kReleasing;
		}

		// BeginCompose has already excluded paused, duplicate and out-of-order passes.
		// When Starfield's authoritative physics simDt is fresh (from Hook_FilterMovementData), uses it
		// directly so animation clocks stay phase-locked to SmoothMover & native Phased Time scaling.
		void AdvanceClockAndZHistory(
			const FrameContext& a_ctx,
			float&              a_outDt,
			bool                a_hasAuthSimDt = false,
			float               a_authSimDt = 0.0f) noexcept
		{
			const float dt = (lastFrameSec >= 0.0) ? static_cast<float>(a_ctx.nowSec - lastFrameSec) : 0.0f;
			const float rawDt = (dt > 0.0f && dt < 0.25f) ? dt : (1.0f / 60.0f);
			lastFrameSec = a_ctx.nowSec;
			const float smoothedWallDt = dtSmoother.Smooth(rawDt);
			a_outDt = (a_hasAuthSimDt && a_authSimDt > 0.001f && a_authSimDt < 0.08f)
				? a_authSimDt
				: smoothedWallDt;

			slopeEstimator.PushSample(a_ctx.nowSec, a_ctx.capsulePos.z);
		}

		// Casts a single fast downward terrain ray below the capsule while airborne/landing so
		// AirborneController can detect exact floor impact (even 1-2 frames before iSyncJumpState
		// catches up) and LocomotionDriver can compensate transient Havok floor-penetration dips.
		[[nodiscard]] bool ProbeAirborneGroundDistance(
			const FrameContext& a_ctx,
			float&              a_outDistM,
			float&              a_outPenetrationM) const noexcept
		{
			a_outDistM = 0.0f;
			a_outPenetrationM = 0.0f;
			if (!a_ctx.terrainProbeAllowed || !a_ctx.player) {
				return false;
			}
			void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(a_ctx.player);
			if (!physWorld) {
				return false;
			}
			const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(
				a_ctx.player, physWorld, a_ctx.capsulePos,
				/*a_rayUpM=*/0.35f, /*a_rayDownM=*/3.50f, /*a_allowMultiRay=*/false);
			if (!hit.valid) {
				return false;
			}
			const float deltaZ = a_ctx.capsulePos.z - hit.groundWorldZ;
			a_outDistM = std::max(0.0f, deltaZ);
			a_outPenetrationM = std::clamp(-deltaZ, 0.0f, 0.18f);
			return true;
		}

		// Combine the ground normal with vertical capsule motion to detect flat-tread
		// stairs. Clear height history in flight so a landing cannot register as downhill.
		std::int8_t UpdateSlopeGrade(const FrameContext& a_ctx, float a_dt, bool a_suppressSlope) noexcept
		{
			return slopeEstimator.Update(
				a_ctx.nowSec, a_ctx.capsulePos.z,
				trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
				hasLastGroundNormal, lastGroundNormalWorld,
				a_dt, a_suppressSlope);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		const char* ComputeYieldReason(
			const FrameContext&       a_ctx,
			AirborneYieldReason       a_airYieldReason,
			bool                      a_enabled) const noexcept
		{
			if (!a_enabled) return "disabled(F6)";
			if (!cachedFeel.enableMotionMatching) return "motionMatchingOff";
			if (a_ctx.cameraState != RE::CameraState::kThirdPerson) return "cameraState";
			if (a_ctx.isFirstPerson) return "firstPerson";
			if (a_ctx.weaponState != 0 && !cachedFeel.enableCombatLocomotion) return "combatLocomotionOff";
			if (a_ctx.weaponState != 0 &&
			    !Movement::DirectionalController::GetSingleton().IsLoweredWeapon360Active() &&
			    !combatBank.loaded) return "weaponDrawn(noCombatBank)";
			if (a_ctx.isSittingOrSleeping) return "sitting";
			if (a_ctx.isScannerOpen) return "scanner";
			if (a_ctx.isFurnitureExit) return "furnitureExit";
			if (a_ctx.isPairedAnim) return "pairedAnim";
			if (a_ctx.isBleedingOut) return "bleedout";
			if (a_ctx.isStaggered) return "staggered";
			if (curInteractYield.fullBodyActionHeld) return "interactionHold";
			if (curInteractYield.animObjHeld) return "animObjStationary";
			if (curInteractYield.powerCastHeld) return "powerCastStationary";
			if (a_ctx.weaponState == 0 && a_ctx.input.drawHeld) return "drawKey";
			if (a_ctx.osfBlocksLocomotion) return "osfScene";
			if ((a_ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) return "externalFullBodyLease";
			if (a_airYieldReason != AirborneYieldReason::kNone) return AirborneController::YieldReasonName(a_airYieldReason);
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

		[[nodiscard]] const char* ActiveUpperOwnerName(const FrameContext& a_ctx, bool a_lowerBodyOnly) const noexcept
		{
			if (mode == DriveMode::kInactive) return "vanilla";
			if ((a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u) return "external_lease";
			if (curInteractYield.powerCastHeld) return "powerCast_vanilla";
			if (curInteractYield.animObjHeld) return "animObj_vanilla";
			if (a_lowerBodyOnly) return "weapon_vanilla";
			if (mode == DriveMode::kReleasing) return "releasing";
			return (activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "gasp_strafe" : "gasp_360";
		}
#endif

		void HandleYieldAndRelease(
			const RE::BGSModelNode*   a_modelNode,
			float*                    a_localBuf,
			const FrameContext&       a_ctx,
			float                     a_dt,
			const AirborneStepResult& a_airStep,
			Matching::QueryFeatures&  a_query,
			DriverStatus&             a_status) noexcept
		{
			const AirborneYieldReason a_airYieldReason = a_airStep.yieldReason;
			stopRotation = {};
			Movement::DirectionalController::GetSingleton().ClearRootMotionDrive();
			Audio::FootstepAudioBridge::GetSingleton().SetLocomotionActive(false);
			footstepCtrl.Reset();
			const bool preserveYieldedAir =
				(a_airYieldReason == AirborneYieldReason::kBoostPack ||
				 a_airYieldReason == AirborneYieldReason::kModdedJetpack ||
				 a_airYieldReason == AirborneYieldReason::kGravDash ||
				 a_airYieldReason == AirborneYieldReason::kExternalGlide);
			holsteredBank.airborne.OnYielded(preserveYieldedAir);
			combatBank.airborne.OnYielded(preserveYieldedAir);
#if OSF_LOCOMOTION_DEV_TELEMETRY
			prevLoggedAirPhase = AirbornePhase::kGrounded;
			const char* const yieldReason = ComputeYieldReason(a_ctx, a_airYieldReason, a_status.enabled);
			a_status.yieldReason = yieldReason;
			if (wasActiveLastFrame && yieldLogCount < 40) {
				++yieldLogCount;
				REX::INFO("[Locomotion] Yield -> vanilla (reason={}, mode={}, cam={}, ws={}, js={}, g={:.2f}, capZ={:.2f})",
					yieldReason,
					(activeBankMode == BankMode::kCombatLowerBody)
						? "combat"
						: ((activeBankMode == BankMode::kWeaponLowered360LowerBody)
							? "lowered360"
							: ((activeBankMode == BankMode::kHolsteredStrafeFullBody) ? "holsteredStrafe" : "holstered")),
					a_ctx.cameraState, a_ctx.weaponState,
					a_ctx.hasSyncJumpState ? a_ctx.syncJumpState : -1,
					ActiveBank().airborne.EffectiveGravityG(), a_ctx.capsulePos.z);
			}
#endif
			wasActiveLastFrame = false;
			hasPoseHistory = false;
			prevIsSneaking = a_ctx.isSneaking;
			prevSustainedCut90 = false;
			prevEffectiveReversal = false;
			prevStrafeReversal = false;
			prevStrafeCut90 = false;
			prevIsMoving = false;
			standTurnStalled = false;
			combatTurnGate.Reset();
			ComputeLiveFootFeatures(a_modelNode, a_ctx, a_dt, a_query);
			offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
			offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);

			const bool immediateVanillaCut =
				a_ctx.isFirstPerson || (a_ctx.cameraState == RE::CameraState::kFirstPerson);
			if (immediateVanillaCut) {
				if (mode != DriveMode::kInactive) {
					inertializer.Reset();
					stackInertializer.Reset();
					upperBodyRelease.Reset();
					blendStack.Reset();
					offsetRoot.Reset();
					offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
					offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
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

			const bool externalFullBodyLease = (a_ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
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
				CaptureLivePose(a_localBuf);
				stackInertializer.Reset();
				upperBodyRelease.Reset();
				blendStack.Reset();
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
				offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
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
				CaptureLivePose(a_localBuf);
			}
			// Keep flight banking active on the native pose during boost, dash,
			// glide and zero-G. The observer samples the result after PostLocomotion.
			const bool yieldHeadNeck = (a_ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			const bool additiveFlightEligible = IsAdditiveFlightEligible({
				.masterEnabled = a_status.enabled,
				.motionMatchingEnabled = cachedFeel.enableMotionMatching,
				.isThirdPerson = (a_ctx.cameraState == RE::CameraState::kThirdPerson),
				.isFirstPerson = a_ctx.isFirstPerson,
				.weaponDrawn = (a_ctx.weaponState != 0),
				.isSittingOrSleeping = a_ctx.isSittingOrSleeping,
				.isFurnitureExit = a_ctx.isFurnitureExit,
				.isPairedAnim = a_ctx.isPairedAnim,
				.isBleedingOut = a_ctx.isBleedingOut,
				.isStaggered = a_ctx.isStaggered,
				.fullBodyActionHeld = curInteractYield.fullBodyActionHeld,
				.animObjHeld = curInteractYield.animObjHeld,
				.powerCastHeld = curInteractYield.powerCastHeld,
				.osfBlocksLocomotion = a_ctx.osfBlocksLocomotion,
				.externalLeaseMask = a_ctx.externalLeaseMask,
				.blockingLeaseMask = kOSFLease_YieldFullBodyPose | kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody,
			});
			AerialDynamicsMode yieldAirMode = AerialDynamicsMode::kOff;
			if (additiveFlightEligible) {
				switch (a_airYieldReason) {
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
			airDynIn.dt = a_dt;
			airDynIn.headingRad = a_ctx.headingRad;
			airDynIn.cameraYawRad = a_ctx.cameraYawRad;
			airDynIn.cameraPitchRad = a_ctx.cameraPitchRad;
			airDynIn.velX = trajectory.SmoothedVelX();
			airDynIn.velY = trajectory.SmoothedVelY();
			airDynIn.velZ = a_airStep.verticalVelMps;
			airDynIn.gravityScaleG = a_airStep.effectiveGravityG;
			airDynIn.combatLowerOnly = false;
			airDynIn.yieldHeadNeck = yieldHeadNeck;
			airDynIn.wearingSpacesuit = a_ctx.isWearingSpacesuit;
			const AerialDynamicsOutput airDynOut = aerialDynamics.Update(airDynIn);

			// Fade grounded slope posture envelope cleanly to 0 while yielded so re-entering grounded
			// locomotion (e.g. after a boostpack pulse or weapon holster) never pops.
			{
				GroundedBodyDynamicsInput gbdYieldIn{};
				gbdYieldIn.dt = a_dt;
				gbdYieldIn.groundedActive = false;
				gbdYieldIn.airbornePose = (yieldAirMode != AerialDynamicsMode::kOff);
				gbdYieldIn.speedXY = a_query.actualSpeedXY;
				gbdYieldIn.velX = trajectory.SmoothedVelX();
				gbdYieldIn.velY = trajectory.SmoothedVelY();
				gbdYieldIn.visualWorldHeadingRad = a_ctx.headingRad;
				gbdYieldIn.isSprinting = a_ctx.isSprinting;
				gbdYieldIn.isSneaking = a_ctx.isSneaking;
				(void)groundedDynamics.Update(gbdYieldIn, cachedFeel.bodyDynamics);
			}

			if (mode == DriveMode::kReleasing) {
				inertializer.Update(livePose, a_dt, displayedPose);
				const bool stampUpper = !IsLowerBodyOnlyBankMode(releaseBankMode) &&
				                        ((a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) == 0u) &&
				                        !curInteractYield.animObjHeld &&
				                        !curInteractYield.powerCastHeld;
				const bool stampHeadNeck = !yieldHeadNeck;
				if (!stampUpper) {
					ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
				} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(
						displayedPose, aerialChain, airDynOut,
						/*a_combatLowerOnly=*/false, yieldHeadNeck,
						/*a_applyLegTrail=*/false, /*a_applyAdditiveGaze=*/true);
				}
				lastStampedUpperBody = stampUpper;
				lastStampedHeadNeck = stampHeadNeck;
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (a_ctx.boneTrace) {
					a_ctx.boneTrace->simDtSec = a_dt;
					a_ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kReleasing;
					if (inertializer.IsActive()) {
						a_ctx.boneTrace->flags |= Telemetry::BoneTraceFlags::kInertializerActive;
					}
					CaptureBoneTraceStage(a_ctx.boneTrace, Telemetry::BoneTraceStage::kPostIK);
				}
#endif
				StampDisplayedPose(a_modelNode, a_localBuf, stampUpper, stampHeadNeck);
				if (!inertializer.IsActive()) {
					mode = DriveMode::kInactive;
					activeBankMode = BankMode::kNone;
					releaseBankMode = BankMode::kNone;
					inertializer.Reset();
				} else {
					a_status.active = true;
				}
			} else if (additiveFlightEligible && airDynOut.IsNonZero()) {
				ApplyAdditiveAerialOverlayToLiveRig(a_modelNode, a_localBuf, airDynOut, yieldHeadNeck);
			}
		}

		// Advances BlendStack, evaluates airborne transitions or grounded motion-matching search,
		// samples per-slot SoA poses, runs TurnPhaseMatcher + RootMotionDrive publication,
		// and produces pre-warp displayedPose.
		bool SelectAndSampleClips(
			const RE::BGSModelNode*    a_modelNode,
			float*                     a_localBuf,
			const FrameContext&        a_ctx,
			float                      a_dt,
			float                      a_moveMag,
			bool                       a_effectiveSprint,
			bool                       a_walkMode,
			bool                       a_inReversalPivot,
			float                      a_preVisualHeading,
			bool                       a_combatMode,
			bool                       a_lowerBodyOnly,
			const Config::FeelProfile& a_feelCfg,
			const AirborneStepResult&  a_airStep,
			Matching::QueryFeatures&   a_query,
			SampledFrame&              a_out) noexcept
		{
			auto& bank = ActiveBank();
			const auto& db = bank.Motion().Database();
			const auto& clips = bank.Motion().Clips();

			const bool useExternalHandback =
				(mode == DriveMode::kInactive) &&
				hasExternalHandbackPose &&
				(externalHandbackSec >= 0.0) &&
				((a_ctx.nowSec - externalHandbackSec) <= 0.15) &&
				(externalHandbackPose.size() == static_cast<std::size_t>(clips.NumJoints()));

			// 1. Populate foot/hips pose features for the motion matcher.
			//    Prefer real live PoseHistory (post-BlendStack + DeadBlending FK in exact .mmdb space)
			//    or cached external ActionOverride foot FK so post-Parkour exits match the exact landing foot.
			if (mode == DriveMode::kActive && hasPoseHistory) {
				a_query.lFootLocal[0] = poseHistLFoot.x; a_query.lFootLocal[1] = poseHistLFoot.y; a_query.lFootLocal[2] = poseHistLFoot.z;
				a_query.rFootLocal[0] = poseHistRFoot.x; a_query.rFootLocal[1] = poseHistRFoot.y; a_query.rFootLocal[2] = poseHistRFoot.z;
				a_query.lFootVel[0] = poseHistLFootVel.x; a_query.lFootVel[1] = poseHistLFootVel.y; a_query.lFootVel[2] = poseHistLFootVel.z;
				a_query.rFootVel[0] = poseHistRFootVel.x; a_query.rFootVel[1] = poseHistRFootVel.y; a_query.rFootVel[2] = poseHistRFootVel.z;
				a_query.hipsVel[0] = poseHistHipsVel.x; a_query.hipsVel[1] = poseHistHipsVel.y; a_query.hipsVel[2] = poseHistHipsVel.z;
				hasPrevLiveFk = false;
			} else if (useExternalHandback && hasExternalHandbackFeet) {
				a_query.lFootLocal[0] = extHandbackLFoot.x; a_query.lFootLocal[1] = extHandbackLFoot.y; a_query.lFootLocal[2] = extHandbackLFoot.z;
				a_query.rFootLocal[0] = extHandbackRFoot.x; a_query.rFootLocal[1] = extHandbackRFoot.y; a_query.rFootLocal[2] = extHandbackRFoot.z;
				a_query.lFootVel[0] = extHandbackLFootVel.x; a_query.lFootVel[1] = extHandbackLFootVel.y; a_query.lFootVel[2] = extHandbackLFootVel.z;
				a_query.rFootVel[0] = extHandbackRFootVel.x; a_query.rFootVel[1] = extHandbackRFootVel.y; a_query.rFootVel[2] = extHandbackRFootVel.z;
				a_query.hipsVel[0] = extHandbackHipsVel.x; a_query.hipsVel[1] = extHandbackHipsVel.y; a_query.hipsVel[2] = extHandbackHipsVel.z;
				hasPrevLiveFk = false;
			} else if (mode == DriveMode::kActive && currentClip >= 0 &&
			           static_cast<std::size_t>(currentClip) < db.clips.size()) {
				const auto& curClip = db.clips[static_cast<std::size_t>(currentClip)];
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(localTimeSec * curClip.fps)),
					0, static_cast<int>(curClip.frameCount) - 1));
				const auto& mf = db.frames[curClip.startFrameIndex + curF];
				std::memcpy(a_query.lFootLocal, mf.lFootLocal, sizeof(a_query.lFootLocal));
				std::memcpy(a_query.rFootLocal, mf.rFootLocal, sizeof(a_query.rFootLocal));
				std::memcpy(a_query.lFootVel, mf.lFootVel, sizeof(a_query.lFootVel));
				std::memcpy(a_query.rFootVel, mf.rFootVel, sizeof(a_query.rFootVel));
				std::memcpy(a_query.hipsVel, mf.hipsVel, sizeof(a_query.hipsVel));
				hasPrevLiveFk = false;
			} else {
				ComputeLiveFootFeatures(a_modelNode, a_ctx, a_dt, a_query);
			}

			// 2. Advance all live BlendStack slots using each slot's own independent playRate.
			bool nearClipEnd = false;
			std::int32_t curLocalFrame = 0;
			if (mode == DriveMode::kActive && !blendStack.Empty()) {
				const auto* outgoing = currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size()
					? &db.clips[currentClip] : nullptr;
				blendStack.AdvanceSlots(a_dt, a_query.stopFacing.ContinuesReversal(outgoing));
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
			const bool inputChanged = (a_ctx.input.lastChangeNs != lastInputChangeNs);
			lastInputChangeNs = a_ctx.input.lastChangeNs;
			const bool hasMoveIntent = a_query.isMoving;
			const bool isMovingRisingEdge = hasMoveIntent && !prevIsMoving;
			prevIsMoving = hasMoveIntent;

			const bool curValid = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size());
			const Matching::ClipEntry* curClipPtr = curValid ? &db.clips[static_cast<std::size_t>(currentClip)] : nullptr;
			const bool curIsTurn180 = curClipPtr && curClipPtr->isTurn && curClipPtr->isTurn180;

			bool stopReady = false;
			const bool curFromStandOrStart = !curClipPtr ||
			                                 (curClipPtr->gait == Matching::ClipGait::kIdle) ||
			                                 curClipPtr->isStart;
			const double stopDebounceSec = (a_combatMode || (!a_ctx.isSneaking && curFromStandOrStart && db.hasMicroStepClips))
				? std::min(0.035, static_cast<double>(a_feelCfg.stopDebounceSec))
				: static_cast<double>(a_feelCfg.stopDebounceSec);
			const bool stoppingInput = (!hasMoveIntent && a_moveMag <= 0.08f) || (!a_combatMode && a_query.desiredSpeedXY < 0.15f);
			if (stoppingInput) {
				if (zeroInputSinceSec < 0.0) {
					zeroInputSinceSec = a_ctx.nowSec;
					if (a_query.actualSpeedXY > 0.25f || curIsTurn180 || a_query.stopFacing.style != Matching::StopStyle::kForward) {
						stopDebouncePending = true;
					}
				}
				if (stopDebouncePending && (a_query.stopFacing.ContinuesReversal(curClipPtr) ||
				    (a_ctx.nowSec - zeroInputSinceSec) >= stopDebounceSec)) {
					stopReady = true;
					stopDebouncePending = false;
				}
			} else if (hasMoveIntent) {
				zeroInputSinceSec = -1.0;
				stopDebouncePending = false;
			}

			// Single unified gait-change tracker (uses ADS/nativeSpeed-aware query flags in Combat mode
			// so holding RMB in ADS never falsely trips gaitChanged every frame).
			const bool trackedSprint = a_combatMode ? a_query.sprintHeld : a_effectiveSprint;
			const bool trackedWalk = a_combatMode ? a_query.walkMode : a_walkMode;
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
			const bool resumeStop = isMovingRisingEdge && curClipPtr && !a_combatMode &&
				curClipPtr->isStop && curClipPtr->stopStyle == Matching::StopStyle::kForward;

			std::uint32_t curTurn180LockEnd = 0u;
			if (curIsTurn180) {
				std::uint32_t lockStartUnused = 0u;
				Matching::MotionMatcher::Turn180LockWindow(*curClipPtr, a_query, lockStartUnused, curTurn180LockEnd);
			}
			bool futurePredicted = false;
			if (curIsTurn180 && hasMoveIntent) {
				trajectory.PredictFuture(a_query);
				futurePredicted = true;
			}
			const bool turn180Cancelled = curIsTurn180 && hasMoveIntent &&
				Matching::MotionMatcher::IsTurn180Cancelled(
					*curClipPtr, a_query, static_cast<std::uint32_t>(std::max(0, curLocalFrame)));
			const bool curCommittedTurn180 = curIsTurn180 && hasMoveIntent &&
				(curLocalFrame <= static_cast<std::int32_t>(curTurn180LockEnd)) && !turn180Cancelled;

			const bool inputMoveChanged = inputChanged && hasMoveIntent;
			const bool effectiveReversal = !a_combatMode && (a_inReversalPivot || a_query.inReversal);
			const bool reversalTriggered = effectiveReversal && !prevEffectiveReversal;
			prevEffectiveReversal = effectiveReversal;
			const bool strafeRevTriggered = a_combatMode && a_query.strafeReversal && !prevStrafeReversal;
			prevStrafeReversal = a_combatMode && a_query.strafeReversal;
			const bool strafeCut90Triggered = a_combatMode && a_query.strafeCut90 && !prevStrafeCut90;
			prevStrafeCut90 = a_combatMode && a_query.strafeCut90;
			const bool cut90Triggered = !a_combatMode && a_query.sustainedCut90 && !prevSustainedCut90;
			prevSustainedCut90 = !a_combatMode && a_query.sustainedCut90;

			const bool entering = (mode != DriveMode::kActive);
			const bool stanceChanged = !entering && (a_ctx.isSneaking != prevIsSneaking);
			prevIsSneaking = a_ctx.isSneaking;

			const std::int32_t stanceExitFrame = (curIsStanceTrans && curClipPtr->isCrouch) ? 32 : 34;
			const bool stanceTransDone = curIsStanceTrans && (curLocalFrame >= stanceExitFrame);
			const bool cancelIdleBreak = curIsIdleBreak && (hasMoveIntent || a_query.actualSpeedXY >= 0.25f || stanceChanged);
			const bool cancelStanceTrans = curIsStanceTrans && (hasMoveIntent || a_query.actualSpeedXY >= 0.30f || stanceChanged);

			const bool curIsStandTurn = curClipPtr && curClipPtr->isStandTurn;
			const bool loweredWeapon = (a_ctx.weaponState != 0u) && a_ctx.isWeaponLowered;
			const bool stationaryGroundedForGate =
				!hasMoveIntent && (a_query.actualSpeedXY < 0.30f) && !a_airStep.ownsPose &&
				!(curClipPtr && (curClipPtr->isStop || curClipPtr->isMicroStep));
			if (entering) {
				combatTurnGate.SyncHeading(a_ctx.headingRad);
			}
			const bool combatNoBodyTwist = a_combatMode && combatTurnGate.UpdateSuppressTwist(
				a_ctx.headingRad,
				a_dt,
				Movement::DirectionalController::GetSingleton().IsCameraFreeOrbiting(),
				loweredWeapon,
				stationaryGroundedForGate,
				curIsStandTurn);

			// 4. Airborne Jump/Fall/Land ownership OR grounded Stand<->Crouch + MotionMatcher::Search + IdleBreak.
			bool switchedClip = false;
			bool forceImmediateSwitch = false;
			bool releasePinsOnSwitch = false;
			// Keep movement and cancellation in the native trajectory path. These
			// clips only replace the pose while the measured direction still fits.
			const bool grounded = bank.hasGroundSelectors && !entering && !a_airStep.ownsPose && !a_airStep.justFinishedLanding &&
				!wall.Blocked() && !stanceChanged && !a_query.slopeState && !effectiveReversal &&
				!curCommittedTurn180 && !curIsStanceTrans && !curIsStandTurn && hasMoveIntent;
			float right = 0.0f, forward = 0.0f, moveX = 0.0f, moveY = 0.0f;
			if (grounded) {
				Math::WorldDeltaToActorLocal(trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
					a_preVisualHeading, right, forward);
				Math::WorldDeltaToActorLocal(a_ctx.input.moveX, a_ctx.input.moveY,
					a_preVisualHeading - a_ctx.cameraYawRad, moveX, moveY);
			}
			const auto curve = bank.sprintCurve.Select(db, a_query, {
				right, forward, a_ctx.input.moveX, a_ctx.input.moveY, a_query.headingYawRateCw,
				a_dt, grounded && !a_combatMode }, currentClip, curLocalFrame);
			const auto transfer = bank.footChange.Update(db, a_query, {
				grounded && !trackedSprint, a_dt, right, forward, moveX, moveY, currentClip, localTimeSec });
			const int preferred = transfer ? transfer->clipIndex : curve.clip;
			const bool leavingDirected = curClipPtr && curClipPtr->requiresGroundSelector && preferred < 0;
			if (a_airStep.ownsPose) {
				if (a_airStep.switchedClip &&
				    a_airStep.clipIndex >= 0 &&
				    static_cast<std::size_t>(a_airStep.clipIndex) < db.clips.size()) {
					currentClip = a_airStep.clipIndex;
					const auto& nextClip = db.clips[static_cast<std::size_t>(currentClip)];
					localTimeSec = std::clamp(a_airStep.entryTimeSec, 0.0f, nextClip.DurationSec());
					playRate = a_airStep.playRate;
					lastSwitchSec = a_ctx.nowSec;
					switchedClip = true;
					// Takeoff, StepOff, and PreLand keep crisp C1 frame-0 response (`kResponsive` + `a_dt`).
					// Touchdown (`kLanding`) stacks on top of PelvisDynamics's frame-0 vertical velocity impulse
					// and enters `Land_*`'s steepest downward squat, so use C2 `kQuintic` (`initialElapsed = 0`)
					// to eliminate the frame-0 pelvis acceleration jolt while still blending cleanly over ~170 ms.
					const bool ballisticTakeoff =
						(a_airStep.phase == AirbornePhase::kJumpStart) ||
						(a_airStep.phase == AirbornePhase::kStepOff) ||
						(a_airStep.phase == AirbornePhase::kPreLand);
					const float airBlend = entering
						? 0.05f
						: std::clamp(a_airStep.blendDurationSec * (0.90f + 0.10f * a_feelCfg.blendScale), 0.08f, 0.42f);
					blendStack.PushClip(
						currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
						a_airStep.playRate, airBlend, 0.0f,
						ballisticTakeoff ? BlendCurve::kResponsive : BlendCurve::kQuintic,
						ballisticTakeoff ? a_dt : 0.0f);
					if (!entering && !inertializer.IsActive() && blendStack.LastEvictedWeight() >= 0.03f) {
						stackInertializer.TriggerTransition(displayedPose, 0.09f);
					}
					footLock.SoftReleasePins();
					idleBreak.Reset();
					turnPhase.Reset();
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (a_airStep.phase != prevLoggedAirPhase && airborneLogCount < 24u) {
					++airborneLogCount;
					const char* clipName = (currentClip >= 0 && static_cast<std::size_t>(currentClip) < db.clips.size())
						? db.clips[static_cast<std::size_t>(currentClip)].name.c_str()
						: "<none>";
					REX::INFO("[Airborne] {} -> clip='{}' (js={}, inJ={}, air={}, gnd={}, lnd={}, g={:.2f}G, rate={:.2f}x, vz={:+.2f}, imp={:.2f}, drop={:.2f}m, heavy={})",
						AirborneController::PhaseName(a_airStep.phase),
						clipName,
						a_ctx.hasSyncJumpState ? a_ctx.syncJumpState : -1,
						a_ctx.inJumpState ? 1 : 0,
						a_ctx.isInAir ? 1 : 0,
						a_ctx.isTouchingGround ? 1 : 0,
						a_ctx.isLandingGraph ? 1 : 0,
						a_airStep.effectiveGravityG,
						a_airStep.playRate,
						a_airStep.verticalVelMps,
						a_airStep.peakImpactSpeedMps,
						a_airStep.fallDropM,
						a_airStep.isHeavyLanding ? 1 : 0);
				}
				prevLoggedAirPhase = a_airStep.phase;
			} else {
				prevLoggedAirPhase = AirbornePhase::kGrounded;
#else
			} else {
#endif

				if (stanceChanged && !hasMoveIntent && a_query.actualSpeedXY < 0.35f) {
					const std::int32_t transIdx = a_ctx.isSneaking ? bank.standToCrouchClip : bank.crouchToStandClip;
					if (transIdx >= 0 && static_cast<std::size_t>(transIdx) < db.clips.size()) {
						currentClip = transIdx;
						localTimeSec = 0.0f;
						lastSwitchSec = a_ctx.nowSec;
						switchedClip = true;
						const auto& nextClip = db.clips[static_cast<std::size_t>(transIdx)];
						blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.14f);
						footLock.SoftReleasePins();
						idleBreak.Reset();
					}
				}

				if (!a_combatMode || entering || hasMoveIntent || a_query.actualSpeedXY >= 0.30f) {
					standTurnStalled = false;
				} else if (standTurnStalled) {
					if (std::abs(Math::WrapPi(a_ctx.headingRad - standTurnStallHeading)) >= 0.12f ||
					    std::abs(Math::WrapPi(a_ctx.cameraYawRad - standTurnStallCamYaw)) >= 0.20f) {
						standTurnStalled = false;
					}
				}

				const std::int32_t curStandTurnSettle = (curIsStandTurn && curClipPtr->standTurnSettleFrame > 0u)
					? static_cast<std::int32_t>(curClipPtr->standTurnSettleFrame)
					: 24;
				const bool standTurnSettled = a_combatMode && curIsStandTurn && (curLocalFrame >= curStandTurnSettle);
				if (standTurnSettled && !hasMoveIntent && a_query.actualSpeedXY < 0.30f) {
					// If the capsule hasn't turned and the clip made less than about 8 degrees
					// of progress, return to idle. The capsule's twist limit can otherwise
					// leave the same stationary turn eligible indefinitely.
					const float turnCapDelta = std::abs(Math::WrapPi(a_ctx.headingRad - standTurnStartHeading));
					const float turnVisDelta = std::abs(Math::WrapPi(a_preVisualHeading - standTurnStartVisualHeading));
					if (turnCapDelta < 0.12f && turnVisDelta < 0.15f) {
						standTurnStalled = true;
						standTurnStallHeading = a_ctx.headingRad;
						standTurnStallCamYaw = a_ctx.cameraYawRad;
					}
				}
				if (standTurnStalled || (combatNoBodyTwist && !hasMoveIntent && a_query.actualSpeedXY < 0.30f)) {
					a_query.turnInPlaceDeltaCw = 0.0f;
				}
				const bool standTurnNoTwistExit = a_combatMode && curIsStandTurn && combatNoBodyTwist && !hasMoveIntent;
				const bool standTurnRevCancel = a_combatMode && curIsStandTurn && !hasMoveIntent && !standTurnStalled && !combatNoBodyTwist &&
				                                (std::abs(a_query.camErrCw) >= 0.66f) &&
				                                (curClipPtr->turnDir != 0) &&
				                                (((a_query.camErrCw > 0.0f) ? 1 : -1) != curClipPtr->turnDir);
				const std::uint32_t curLocalFrameU = static_cast<std::uint32_t>(std::max(0, curLocalFrame));
				const bool curIsActiveStopSettle = a_combatMode && curClipPtr && !hasMoveIntent &&
				                                   ((curClipPtr->isStop && curLocalFrameU < Matching::MotionMatcher::StrafeStopSettleFrame(*curClipPtr)) ||
				                                    (curClipPtr->isMicroStep && Matching::MotionMatcher::IsMicroStepStillCommitted(*curClipPtr, a_query, curLocalFrameU, /*a_strafeMode=*/true)));
				const bool wantStandTurn = a_combatMode && !hasMoveIntent && (a_query.actualSpeedXY < 0.30f) &&
				                           !curIsStandTurn && !curIsActiveStopSettle && !standTurnStalled && !combatNoBodyTwist &&
				                           (std::abs(a_query.turnInPlaceDeltaCw) >= 0.45f);
				const bool curCommittedStrafePivot = a_combatMode && curClipPtr &&
				                                     (curClipPtr->isPivot || curClipPtr->isBoxCut) && hasMoveIntent &&
				                                     (curLocalFrame < static_cast<std::int32_t>(Matching::MotionMatcher::StrafePivotExitFrame(*curClipPtr)));

				// Prevent rapid low-speed W<->S / A<->D key-mashing from bypassing hysteresis every 4 frames
				// mid-Start (which thrashed Reface_Start clips and flooded BlendStack), while keeping genuine
				// Idle launches and moving >1.35 m/s 180-deg reversals at 0 ms response.
				const bool minStartHoldClear = (lastSwitchSec < 0.0) || ((a_ctx.nowSec - lastSwitchSec) >= 0.11);
				const bool lowSpeedStart = curClipPtr && curClipPtr->isStart && (a_query.smoothedSpeedXY < 1.35f);
				const bool sameDirRefaceStart = curClipPtr && curClipPtr->isStart && curClipPtr->turnDir != 0 &&
				                                (a_query.capsuleTurnDir == 0 || curClipPtr->turnDir == a_query.capsuleTurnDir) &&
				                                curLocalFrame < 14;
				const bool allowInputForce = curIsIdleOrStand ||
				                             (effectiveReversal && !curCommittedTurn180 && !sameDirRefaceStart &&
				                              (!lowSpeedStart || minStartHoldClear));
				forceImmediateSwitch =
#if defined(OSF_PRIVATE_WALL)
					// A confirmed head-on plant ends any launch still in the blend.
					// Do not let its cooldown extend a stride into a stationary wall.
					(!a_combatMode && wall.Planted() && wall.CanReach() && !hasMoveIntent &&
					 curClipPtr && curClipPtr->isStart) ||
#endif
					leavingDirected || entering || a_airStep.justFinishedLanding || nearClipEnd || stopReady || stanceChanged || stanceTransDone ||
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
				const bool cooldownClear = (lastSwitchSec < 0.0) || ((a_ctx.nowSec - lastSwitchSec) >= (a_combatMode ? 0.08 : 0.10));
				const bool holdSpecialClip = (curIsIdleBreak || curIsStanceTrans) && !forceImmediateSwitch && !inputMoveChanged && !cut90Triggered;
				const bool searchDue = !switchedClip && preferred < 0 && !holdSpecialClip && (
					forceImmediateSwitch || inputMoveChanged || cut90Triggered ||
					(!stopDebouncePending && cooldownClear &&
					 (lastSearchSec < 0.0 || (a_ctx.nowSec - lastSearchSec) >= 0.035)));

				const bool directEntry = !switchedClip && preferred >= 0 && preferred != currentClip;
				if (searchDue || directEntry) {
					if (searchDue && !futurePredicted) {
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTrajectoryPredict);
						if (a_combatMode) {
							trajectory.PredictFutureStrafe(a_query);
						} else {
							trajectory.PredictFuture(a_query);
						}
						futurePredicted = true;
					}
					lastSearchSec = a_ctx.nowSec;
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
						match = a_combatMode
							? Matching::MotionMatcher::SearchStrafe(
								db,
								a_query,
								entering ? -1 : currentClip,
								entering ? 0 : curLocalFrame,
								/*a_forceImmediateSwitch=*/forceImmediateSwitch)
							: Matching::MotionMatcher::Search(
								db,
								a_query,
								entering ? -1 : currentClip,
								entering ? 0 : curLocalFrame,
								/*a_forceImmediateSwitch=*/forceImmediateSwitch);
					}

					if (entering || match.switched) {
						const bool wasIdleBreak = !entering && curIsIdleBreak;
						const bool wasStanceTrans = !entering && curIsStanceTrans;
						currentClip = static_cast<std::int32_t>(match.clipIndex);
						const auto& nextClip = db.clips[match.clipIndex];
						localTimeSec = static_cast<float>(match.localFrame) / std::max(nextClip.fps, 1.0f);
						lastSwitchSec = a_ctx.nowSec;
						switchedClip = true;
						if (nextClip.isStandTurn) {
							standTurnStartHeading = a_ctx.headingRad;
							standTurnStartVisualHeading = a_preVisualHeading;
						}

						float blendDur = a_combatMode ? 0.20f : 0.27f;
						if (entering) {
							blendDur = 0.05f;
						} else if (a_airStep.justFinishedLanding) {
							blendDur = (nextClip.gait == Matching::ClipGait::kIdle) ? 0.28f : 0.24f;
						} else if (wasIdleBreak && a_moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.45f;
						} else if (wasStanceTrans && a_moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.32f;
						} else if (curClipPtr && (curClipPtr->isStop || curClipPtr->isMicroStep) && a_moveMag <= 0.08f && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = Matching::MotionMatcher::StopToIdleBlendSec(*curClipPtr, a_query);
						} else if (stanceChanged) {
							blendDur = 0.28f;
						} else if (nextClip.isPivot || nextClip.isBoxCut) {
							blendDur = 0.14f;
						} else if (nextClip.isStandTurn) {
							blendDur = a_combatMode ? 0.11f : 0.20f;
						} else if (curIsStandTurn && nextClip.gait == Matching::ClipGait::kIdle) {
							blendDur = 0.20f;
						} else if (nextClip.isTurn) {
							blendDur = Matching::MotionMatcher::TurnEntryBlendSec(nextClip, a_query);
						} else if (nextClip.isStop) {
							blendDur = a_combatMode ? 0.16f : Matching::MotionMatcher::StopEntryBlendSec(nextClip, a_query);
						} else if (nextClip.isMicroStep) {
							blendDur = 0.14f;
						} else if (nextClip.isTransition || nextClip.isStart) {
							blendDur = 0.16f;
						} else if (forceImmediateSwitch) {
							blendDur = a_combatMode ? 0.16f : 0.20f;
						}
						if (!entering && !wasIdleBreak) {
							const float maxBlend = nextClip.isStandTurn
								? 0.14f
								: ((nextClip.isTurn && nextClip.isTurn180) ? 0.21f : 0.45f);
							blendDur = std::clamp(blendDur * a_feelCfg.blendScale, 0.08f, maxBlend);
						}
						if (directEntry) {
							blendDur = transfer ? 0.090f : (nextClip.isLoop ? 0.16f : 0.105f);
						} else if (leavingDirected && nextClip.isLoop) {
							blendDur = curClipPtr->isLoop ? 0.16f : 0.115f;
						}
						const auto& entryMf = db.frames[nextClip.startFrameIndex + match.localFrame];
						float entryVelDot = 1.0f;
						if (!a_combatMode && nextClip.isStart && hasMoveIntent) {
							const float tVx = trajectory.SmoothedVelX();
							const float tVy = trajectory.SmoothedVelY();
							const float tSpd = Math::FastHypot(tVx, tVy);
							if (tSpd > 0.25f) {
								const float desYaw = Math::Wrap2Pi(a_ctx.cameraYawRad + std::atan2(a_ctx.input.moveX, a_ctx.input.moveY));
								entryVelDot = std::clamp((tVx * std::sin(desYaw) + tVy * std::cos(desYaw)) / tSpd, -1.0f, 1.0f);
							}
						}
						const float standTurnUrgency = std::max(
							std::abs(a_query.camYawRateCw) / 2.20f,
							std::abs(a_query.camErrCw) / 1.40f);
						const bool useDistMatchedStopEntry =
							nextClip.isStop && !nextClip.isMicroStep && !hasMoveIntent &&
							a_query.predictedStopDistM >= 0.0f && nextClip.stopZeroSpeedFrame > 0u;
						const float entryDesYaw = hasMoveIntent
							? Math::Wrap2Pi(a_ctx.cameraYawRad + std::atan2(a_ctx.input.moveX, a_ctx.input.moveY))
							: a_preVisualHeading;
						const float entryRemTurnCw = Math::WrapPi(entryDesYaw - a_preVisualHeading);
						const bool entryIsRefacePivot =
							nextClip.isStart && nextClip.turnDir != 0 &&
							(std::abs(entryRemTurnCw) > 0.30f || (match.localFrame < 14u && a_query.actualSpeedXY >= 0.08f));
						const float standRate = a_combatMode ?
							std::clamp(0.95f + std::max(0.0f, standTurnUrgency - 0.85f) * 0.45f, 0.95f, 1.85f) : 1.0f;
						const float initRate = curve.clip >= 0 ? curve.rate : nextClip.isStandTurn
							? standRate
							: ((nextClip.isTurn && nextClip.isTurn180)
								? a_feelCfg.turn180SpeedScale
								: (useDistMatchedStopEntry
									? Matching::MotionMatcher::StopPlayRate(db, nextClip, localTimeSec, a_dt, a_query, a_combatMode)
									: Matching::MotionMatcher::ComputeGroundedPlayRate(
										a_query.actualSpeedXY, entryMf.rootSpeedXY, a_query.speedScale,
										a_combatMode, nextClip.isStart, nextClip.isLoop, hasMoveIntent, entryVelDot,
										/*a_isFadingOut=*/false, nextClip.isStop || nextClip.isMicroStep, a_query.crispStops,
										entryIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(nextClip, a_query, a_combatMode))));
						const float initOrientWeight = (nextClip.RefacingStop() || (nextClip.isTurn && nextClip.isTurn180) || nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn)
							? 0.0f
							: std::clamp(entryMf.enableWarping, 0.0f, 1.0f);
						OrientationWarper::Config initOrientCfg{};
						if (a_combatMode) initOrientCfg.maxWarpRad = 0.26f;
						const float initOrientWarpCw = entering
							? 0.0f
							: OrientationWarper::ComputeTargetWarpCw(
								trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
								a_preVisualHeading,
								curve.clip >= 0 ? 0.0f : entryMf.trajPosXY[1][0],
								curve.clip >= 0 ? 1.0f : entryMf.trajPosXY[1][1],
								initOrientWeight, initOrientCfg);
						playRate = initRate;
						const bool responsivePlant =
							nextClip.isPivot || nextClip.isBoxCut || nextClip.isStandTurn || nextClip.isMicroStep;
						// Let the upper body follow the legs more slowly on full-body transitions.
						// Use a shorter delay on pivots.
						const bool runningStop = !a_combatMode && !a_lowerBodyOnly &&
							Matching::MotionMatcher::IsSpringRunStop(nextClip, a_query);
						const float upperProfileScale = (a_combatMode || a_lowerBodyOnly)
							? 1.0f
							: ((nextClip.isTurn && nextClip.isTurn180) ? 1.22f : 1.38f);
						const float initElapsed = entering ? 0.0f : std::min(a_dt, blendDur * 0.25f);
						InterruptionDeadBlendDecision interruptDec{};
						if (!entering && curClipPtr) {
							interruptDec = blendStack.PrepareInterruption(
								db, currentClip, turn180Cancelled || standTurnRevCancel, a_feelCfg.blendScale);
						}
						const bool stopBlend = !entering && !a_combatMode && !a_lowerBodyOnly && !inertializer.IsActive() &&
							BeginStopBlend(blendStack, stackInertializer, curClipPtr, nextClip, a_query,
								currentClip, localTimeSec, initRate, initOrientWarpCw, blendDur);
						const int poseIndex = a_combatMode || a_lowerBodyOnly ? currentClip :
							SprintPivotPose(db, currentClip, a_query);
						if (!stopBlend && interruptDec.useDeadBlend && !inertializer.IsActive() && stackInertializer.HasHistory()) {
							auto& incoming = blendStack.ReplaceWithSingleClip(
								currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
								initRate, initOrientWarpCw);
							incoming.poseIndex = poseIndex;
							Matching::Inertializer::DeadBlendConfig deadCfg{};
							deadCfg.extrapHalfLifeSec = interruptDec.extrapHalfLifeSec;
							deadCfg.interruptionJoints = {
								leftLegChain.hips, leftLegChain.thigh, leftLegChain.calf, leftLegChain.foot,
								rightLegChain.thigh, rightLegChain.calf, rightLegChain.foot
							};
							// A paired sprint pose changes the leading leg. Give it the
							// usual entry blend even when an interrupted slot is evicted.
							// The movement clip and its braking clock start immediately.
							const float duration = poseIndex == currentClip ? interruptDec.durationSec :
								std::max(interruptDec.durationSec, blendDur);
							stackInertializer.TriggerTransition(displayedPose, duration, deadCfg);
						} else if (!stopBlend) {
							if (interruptDec.useDeadBlend) {
								blendStack.FreezeDemotedBlendIn();
							}
							auto& incoming = blendStack.PushClip(
								currentClip, localTimeSec, nextClip.isLoop, nextClip.DurationSec(),
								initRate, blendDur, initOrientWarpCw,
								responsivePlant ? BlendCurve::kResponsive : BlendCurve::kQuintic,
								initElapsed, runningStop ? 4.0f / 3.0f : upperProfileScale,
								Matching::MotionMatcher::StopRootBlendScale(nextClip, a_query));
							incoming.poseIndex = poseIndex;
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
						a_ctx.isSneaking ? "CROUCH" : "STAND",
						a_combatMode ? "combat" : "holstered",
						a_query.actualSpeedXY,
						clipName,
						clipFrame);
				}
#endif

				if (!a_combatMode && !a_lowerBodyOnly && !entering && !switchedClip) {
					std::int32_t breakClip = -1;
					const bool curCrouchIdle = curClipPtr && curClipPtr->isCrouch;
					if (idleBreak.Tick(curIsIdleLoop, hasMoveIntent || wall.Blocked(), a_query.actualSpeedXY, a_dt, breakClip, {}, curCrouchIdle)) {
						currentClip = breakClip;
						localTimeSec = 0.0f;
						lastSwitchSec = a_ctx.nowSec;
						switchedClip = true;
						const auto& nextClip = db.clips[static_cast<std::size_t>(breakClip)];
						blendStack.PushClip(currentClip, 0.0f, false, nextClip.DurationSec(), 1.0f, 0.48f);
						footLock.SoftReleasePins();
					}
				}
			}

			if (currentClip < 0 || blendStack.Empty()) {
				return false;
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

			a_out = {};
			float featureWeightSum = 0.0f;

			auto& slots = blendStack.MutableSlots();
			const bool useBlendProfile = !a_combatMode && !a_lowerBodyOnly && blendStack.HasSplitUpperWeights() &&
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
					a_out.clipRootSpeed += sf.rootSpeed * w;
					const auto& take = db.clips[slot.poseIndex];
					const auto& p0 = db.frames[take.startFrameIndex + std::min(sf0, take.frameCount - 1)];
					const auto& p1 = db.frames[take.startFrameIndex + std::min(sf1, take.frameCount - 1)];
					sf.yawRateCcw = p0.rootYawRate + (p1.rootYawRate - p0.rootYawRate) * sfrac;
					a_out.contactL += (p0.contactL + (p1.contactL - p0.contactL) * sfrac) * w;
					a_out.contactR += (p0.contactR + (p1.contactR - p0.contactR) * sfrac) * w;
					a_out.enableWarping += sf.enableWarping * w;
					a_out.disableAdditiveLeans += (m0.disableAdditiveLeans + (m1.disableAdditiveLeans - m0.disableAdditiveLeans) * sfrac) * w;
					featureWeightSum += w;
				}
			}
			if (sampledCount == 0) {
				return false;
			}

			// 6. TurnPhaseMatcher + Per-Slot Dynamic PlayRate + SmoothMover root-motion publication.
			const bool hasMoveInput = hasMoveIntent;
			const float desiredWorldYaw = hasMoveInput
				? Math::Wrap2Pi(a_ctx.cameraYawRad + std::atan2(a_ctx.input.moveX, a_ctx.input.moveY))
				: a_preVisualHeading;
			a_out.hasMoveInput = hasMoveInput;
			a_out.desiredWorldYaw = desiredWorldYaw;
			a_out.effectiveReversal = effectiveReversal;

			if (entering) {
				turnPhase.Reset();
			}
			const std::uint32_t turnExitFrame = activeClip.isTurn
				? Matching::MotionMatcher::TurnExitFrame(activeClip, a_query)
				: 44u;
			const float trajVx = trajectory.SmoothedVelX();
			const float trajVy = trajectory.SmoothedVelY();
			const float trajSpd = Math::FastHypot(trajVx, trajVy);
			const float velDotDesired = (trajSpd > 0.25f && hasMoveInput)
				? std::clamp((trajVx * std::sin(desiredWorldYaw) + trajVy * std::cos(desiredWorldYaw)) / trajSpd, -1.0f, 1.0f)
				: 1.0f;
			const float remDesiredTurnCw = Math::WrapPi(desiredWorldYaw - a_preVisualHeading);

			const auto turnCfg = a_feelCfg.TurnTiming(db, activeClip);
			a_out.turnMatch = turnPhase.Update(
				db, currentClip, activeClip, localTimeSec, turnExitFrame,
				a_query.smoothedSpeedXY, velDotDesired, remDesiredTurnCw, a_dt, turnCfg);

			const bool phaseMatchActive = !a_combatMode && !a_airStep.ownsPose && a_out.turnMatch.active && activeClip.isTurn180;
			// Proportional yaw-warp scale for Combat Stand_Turn: scales GASP's authored rootYawRate
			// cleanly within [0.65, 1.30] so visual feet land dead-on cameraYaw by the end of Step 1
			// while Step 2 replants cleanly in world space.
			float standTurnYawScale = 1.0f;
			if (a_combatMode && activeClip.isStandTurn && !a_airStep.ownsPose) {
				const std::uint32_t curF = static_cast<std::uint32_t>(std::clamp<int>(
					static_cast<int>(std::lround(localTimeSec * activeClip.fps)),
					0, static_cast<int>(activeClip.frameCount) - 1));
				const float remClipCw = -db.frameRemainingYawCcw[activeClip.startFrameIndex + curF];
				const float capCamErr = Math::WrapPi(a_ctx.cameraYawRad - a_ctx.headingRad);
				const float targetYaw = (std::abs(capCamErr) > OffsetRootBoneController::kMaxCombatComFromCapRad &&
				                         std::abs(a_query.headingYawRateCw) < 0.50f &&
				                         std::abs(a_query.camYawRateCw) < 0.50f)
					? Math::Wrap2Pi(a_ctx.headingRad + std::clamp(
						capCamErr,
						-OffsetRootBoneController::kMaxCombatComFromCapRad,
						OffsetRootBoneController::kMaxCombatComFromCapRad))
					: a_ctx.cameraYawRad;
				const float remCamCw = Math::WrapPi(targetYaw - a_preVisualHeading);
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
					if (a_airStep.isLandingPose && sc.jumpTargetGait >= 1u && slotFeat[slotIdx].rootSpeed > 0.5f) {
						// Match UE 5.8 GASP Get_DynamicPlayRate on moving Land_* clips so running/sprinting
						// recovery strides track actual capsule speed cleanly instead of ice-skating at 0.99x.
						const float speedRate = std::clamp(
							Matching::MotionMatcher::ComputePlayRate(a_query.actualSpeedXY, slotFeat[slotIdx].rootSpeed),
							0.88f, 1.28f);
						slotTargetRate = std::clamp(speedRate * std::clamp(a_airStep.playRate, 0.85f, 1.12f), 0.85f, 1.28f);
					} else {
						slotTargetRate = a_airStep.ownsPose ? a_airStep.playRate : 1.0f;
					}
					slotSmoothHalfLife = 0.050f;
				} else if (sc.isStandTurn && !a_combatMode) {
					slotTargetRate = 1.0f;
				} else if (sc.isStandTurn) {
					const float urgency = std::max(
						std::abs(a_query.camYawRateCw) / 2.20f,
						std::abs(a_query.camErrCw) / 1.40f);
					slotTargetRate = std::clamp(0.95f + std::max(0.0f, urgency - 0.85f) * 0.45f, 0.95f, 1.85f);
					slotSmoothHalfLife = 0.055f;
				} else if (useTurnRate) {
					slotTargetRate = a_out.turnMatch.playRate;
					slotSmoothHalfLife = 0.045f;
				} else if (slots[slotIdx].isPrimary && sc.isStop && !sc.isMicroStep && !hasMoveInput &&
				           a_query.predictedStopDistM >= 0.0f && sc.stopZeroSpeedFrame > 0u) {
					// Use the same clock at selection and on every subsequent tick.
					slotTargetRate = Matching::MotionMatcher::StopPlayRate(
						db, sc, slots[slotIdx].localTimeSec, a_dt, a_query, a_combatMode);
					slotSmoothHalfLife = 0.045f;
				} else {
					const float slotF = slots[slotIdx].localTimeSec * sc.fps;
					const bool slotIsRefacePivot =
						sc.isStart && sc.turnDir != 0 &&
						(std::abs(remDesiredTurnCw) > 0.30f || (slotF < 14.0f && a_query.actualSpeedXY >= 0.08f));
					slotTargetRate = Matching::MotionMatcher::ComputeGroundedPlayRate(
						a_query.actualSpeedXY, slotFeat[slotIdx].rootSpeed, a_query.speedScale,
						a_combatMode, sc.isStart, sc.isLoop, hasMoveInput, velDotDesired,
						isFadingOut, sc.isStop || sc.isMicroStep, a_query.crispStops,
						slotIsRefacePivot, Matching::MotionMatcher::GetGroundedLimits(sc, a_query, a_combatMode));
					if (isFadingOut && slotTargetRate < slots[slotIdx].playRate) {
						slotSmoothHalfLife = 0.035f;
					}
				}
				blendStack.UpdateSlotPlayRate(slotIdx, slotTargetRate, a_dt, slotSmoothHalfLife);
				if (slots[slotIdx].isPrimary) {
					playRate = slots[slotIdx].playRate;
				}
				const float w = slots[slotIdx].weight;
				const float yawScale = (slots[slotIdx].isPrimary && activeClip.isTurn)
					? a_out.turnMatch.yawScale
					: ((slots[slotIdx].isPrimary && activeClip.isStandTurn) ? standTurnYawScale : 1.0f);
				a_out.effectiveRootSpeed += slotFeat[slotIdx].rootSpeed * slots[slotIdx].playRate * w;
				// Never let a fading-out opposite-direction clip (e.g. outgoing Run_Turn_R_180 or
				// Reface_Start_180_R) inject stale opposite-sign root yaw into OffsetRootBone after
				// switching into a new direction or straight loop.
				float slotYawCcw = slotFeat[slotIdx].yawRateCcw * yawScale * slots[slotIdx].playRate;
				// The movement controller follows the stop's absolute heading. Never
				// apply that turn a second time through a fading pose slot.
				if (sc.RefacingStop() || (sc.isStandTurn && !a_combatMode)) slotYawCcw = 0.0f;
				if (!a_combatMode && isFadingOut && std::abs(slotYawCcw) > 0.10f) {
					const bool opposesCapsule = (a_query.capsuleTurnDir != 0) &&
					                            ((-slotYawCcw) * static_cast<float>(a_query.capsuleTurnDir) < 0.0f);
					const bool opposesPrimary = (std::abs(primaryYawRateCcw) > 0.35f) &&
					                            (slotYawCcw * primaryYawRateCcw < 0.0f);
					if (opposesCapsule || opposesPrimary) {
						slotYawCcw = 0.0f;
					}
				}
				a_out.effectiveYawRateCcw += slotYawCcw * w;
				rootYaw.Add(sc, useBlendProfile ? slots[slotIdx].rootWeight : w, slotYawCcw,
					slots[slotIdx].localTimeSec, remDesiredTurnCw,
					a_feelCfg.mover.smoothCamera && !a_combatMode);
			}
			if (featureWeightSum > 1e-4f) {
				const float invW = 1.0f / featureWeightSum;
				a_out.clipRootSpeed *= invW;
				a_out.effectiveRootSpeed *= invW;
				a_out.effectiveYawRateCcw *= invW;
				a_out.contactL *= invW;
				a_out.contactR *= invW;
				a_out.enableWarping *= invW;
				a_out.disableAdditiveLeans *= invW;
			}

			auto& dirCtrl = Movement::DirectionalController::GetSingleton();
			if ((!activeClip.isStop && !activeClip.isStandTurn) || hasMoveInput || a_combatMode || a_airStep.ownsPose || a_ctx.isSneaking) {
				stopRotation = {};
			} else if (switchedClip) {
				stopRotation.Begin(db, activeClip, a_query.stopFacing, a_ctx.headingRad, localTimeSec);
			}
			if (a_airStep.isLandingPose && activeClip.isJump && activeClip.jumpTargetGait == 0u) {
				// Standing / neutralized landing absorption: keep feet planted during the brief Land_Stand
				// impact squat instead of accelerating across 0 m/s planted feet when WASD is held.
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kLandHold, 0.0f, false);
			} else if (a_airStep.ownsPose || wall.Blocked()) {
				// A visual stop against a wall must never drive a physical stop or turn.
				dirCtrl.ClearRootMotionDrive();
			} else if (phaseMatchActive) {
				const float curClipF = localTimeSec * activeClip.fps;
				const bool clipPostApex = curClipF >= static_cast<float>(turnPhase.CachedApexFrame());
				const float scaledClipYawCw = -a_out.effectiveYawRateCcw;
				dirCtrl.UpdateRootMotionDrive(
					a_query.steerSprint ? Movement::RootMotionMode::kSteeredTurn180 : Movement::RootMotionMode::kTurn180,
					a_out.effectiveRootSpeed,
					clipPostApex,
					scaledClipYawCw,
					a_out.turnMatch.remainingClipYawRad >= 0.08f);
			} else if (stopRotation.Active()) {
				const float heading = stopRotation.HeadingAt(db, activeClip, localTimeSec + a_dt * playRate);
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (stopDebouncePending && !hasMoveInput && a_query.stopFacing.coastCw != 0.0f) {
				// Continue the current curve while waiting for a real release.
				// Only the selected clip may finish a turn toward the last movement input.
				const float heading = a_ctx.headingRad + a_query.stopFacing.Coast(a_dt);
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kStopFacing, 0.0f, false, 0.0f, false, heading);
			} else if (activeClip.isMicroStep && !hasMoveInput) {
				// Micro-steps are 0.6 m authored impulse steps; keep root-motion coupling active.
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kStop, a_out.effectiveRootSpeed, false);
			} else if (activeClip.isStop && !hasMoveInput &&
			           (activeClip.stopZeroSpeedFrame == 0u || a_query.predictedStopDistM < 0.0f)) {
				// Fallback when a Stop clip lacks distance-matching metadata.
				dirCtrl.UpdateRootMotionDrive(Movement::RootMotionMode::kStop, a_out.effectiveRootSpeed, false);
			} else {
				// SmoothMover controls braking distance. Feeding the warped stop back
				// into the mover would create a feedback loop.
				dirCtrl.ClearRootMotionDrive();
			}

			// Compute the root offset before blending so each slot can warp from its
			// own displacement and enable_warping curve. Rotation about COM's Z axis
			// commutes with the root offset applied after the blend.
			a_out.entering = entering;
			a_out.combatFreeOrbit = combatNoBodyTwist;
			a_out.switchedClip = switchedClip;
			if (entering) {
				offsetRoot.Reset();
				offsetRoot.SyncCapsuleHeading(a_ctx.headingRad);
				offsetRoot.SyncCapsulePosition(a_ctx.capsulePos.x, a_ctx.capsulePos.y);
				a_out.offsetRootCw = 0.0f;
			} else if (a_combatMode) {
				const bool combatSnapAlign = dirCtrl.IsCombatSnapAlignActive();
				const bool stationaryGrounded = !combatSnapAlign && !hasMoveInput && (a_query.actualSpeedXY < 0.30f) &&
				                                !a_airStep.ownsPose && !activeClip.isStop && !activeClip.isMicroStep;
				if (stationaryGrounded) {
					// Mask the capsule's initial wind-up and pivot around the planted foot.
					// Let the offset decay during free orbit and stationary lowered-weapon look-back.
					a_out.offsetRootCw = offsetRoot.UpdateCombatStationary(
						a_ctx.headingRad,
						a_ctx.cameraYawRad,
						activeClip.isStandTurn ? a_out.effectiveYawRateCcw : 0.0f,
						activeClip.isStandTurn,
						a_query.camYawRateCw,
						a_dt,
						1.31f,
						combatNoBodyTwist,
						loweredWeapon);
				} else {
					auto moveCfg = a_feelCfg.offsetRoot;
					moveCfg.idleHalfLifeSec = 0.075f;
					a_out.offsetRootCw = offsetRoot.Update(
						a_ctx.headingRad,
						0.0f,
						1.0f,
						OffsetRootMode::kInterpolate,
						false,
						a_dt,
						moveCfg,
						/*a_isIdleOrStopping=*/true);
				}
			} else if (a_airStep.isAirbornePose) {
				a_out.offsetRootCw = offsetRoot.Update(
					a_ctx.headingRad,
					0.0f,
					1.0f,
					OffsetRootMode::kInterpolate,
					false,
					a_dt,
					a_feelCfg.offsetRoot,
					/*a_isIdleOrStopping=*/true);
			} else {
				const bool isIdleOrStopping = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                              activeClip.isStop || activeClip.isStandTurn || activeClip.isMicroStep || a_airStep.isLandingPose;
				rootYaw.Resolve(activeClip, effectiveReversal, a_out.hasMoveInput, a_query.actualSpeedXY,
					a_airStep.isLandingPose, a_out.effectiveYawRateCcw, a_query.preparingWalkCut, a_query.steerSprint);
				const bool allowWideOffset = !a_airStep.isLandingPose && (
					effectiveReversal || (activeClip.isTurn && (activeClip.isTurn180 ||
						(a_query.springStops && activeClip.gait == Matching::ClipGait::kWalk))) || activeClip.isStart);
				const float curveLagFrac = a_feelCfg.CurveLag(!isIdleOrStopping && a_out.hasMoveInput, a_query.actualSpeedXY);
				auto offRootCfg = a_feelCfg.RootRotation(activeClip, stopRotation.plan);
				if (a_lowerBodyOnly) {
					// Keep lower-body COM yaw comfortably inside the 4-bone waist-bridge envelope
					// relative to Starfield's live lowered-weapon chest (prevents torso shear on 180° pivots).
					offRootCfg.maxOffsetTurnRad = std::min(offRootCfg.maxOffsetTurnRad, 0.88f);
					offRootCfg.maxOffsetNormalRad = std::min(offRootCfg.maxOffsetNormalRad, 0.62f);
				}
				a_out.offsetRootCw = offsetRoot.UpdateBlended(
					a_ctx.headingRad,
					rootYaw.authoredRateCcw,
					rootYaw.authoredWeight,
					allowWideOffset,
					a_dt,
					offRootCfg,
					isIdleOrStopping,
					curveLagFrac,
					a_query.steerSprint || (stopRotation.plan.fromTurn && stopRotation.Active()) || stackInertializer.IsActive(),
					!a_out.hasMoveInput && (a_query.stopFacing.cameraBrake || stopRotation.plan.cameraBrake));
			}
			a_out.postVisualHeading = offsetRoot.VisualWorldHeading(a_ctx.headingRad);

			const int numJoints = clips.NumJoints();
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverOffsetRootAndOrientWarp);
				OrientationWarper::Config slotOrientCfg{};
				if (a_combatMode) slotOrientCfg.maxWarpRad = 0.26f;
				else if (a_lowerBodyOnly) slotOrientCfg.maxWarpRad = 0.45f;
				for (std::size_t slotIdx = 0; slotIdx < BlendStack::kMaxSlots; ++slotIdx) {
					if (!slotFeat[slotIdx].sampled) continue;
					const auto& sc = db.clips[static_cast<std::size_t>(slots[slotIdx].clipIndex)];
					const bool sprintSlot = sc.requiresGroundSelector && bank.sprintCurve.Owns(slots[slotIdx].clipIndex);
					const float slotOrientWeight = (sc.RefacingStop() || (sc.isTurn && sc.isTurn180) || sc.isPivot || sc.isBoxCut || sc.isStandTurn ||
					                                (sc.isJump && a_airStep.isAirbornePose))
						? 0.0f
						: std::clamp(slotFeat[slotIdx].enableWarping, 0.0f, 1.0f);
					const float slotWarpCw = OrientationWarper::StepWarpAngle(
						slots[slotIdx].orientWarpCw,
						trajVx, trajVy,
						a_out.postVisualHeading,
						sprintSlot ? 0.0f : slotFeat[slotIdx].dispX, sprintSlot ? 1.0f : slotFeat[slotIdx].dispY,
						slotOrientWeight, a_dt, slotOrientCfg, &slots[slotIdx].hipWarpCw,
						!a_combatMode && !a_lowerBodyOnly && !a_airStep.ownsPose &&
							slots[slotIdx].UseHipWarp(a_query.cameraSteering, a_query.steerSprint && sc.isTurn));
					// Remove authored travel once, including while the old clip fades.
					// Filtering the Diamond's fast tangent would leave the feet moving sideways.
					const float tangent = sprintSlot ? bank.sprintCurve.HeadingCw(slots[slotIdx].clipIndex,
						slots[slotIdx].localTimeSec * sc.fps) : 0.0f;
					ApplySteeringWarpToSoa(slotSoa[slotIdx], numJoints, spineChain, slotWarpCw - tangent,
						*slots[slotIdx].hipWarpCw);
					a_out.orientWarpCw += slotWarpCw * slots[slotIdx].weight;
				}
				if (featureWeightSum > 1e-4f) {
					a_out.orientWarpCw /= featureWeightSum;
				}
			}

			// 7. SIMD SoA blend of pre-warped slots + single AoS unpack + Dead Blending entry transition.
			auto unpackBlendedInto = [&](std::vector<Matching::InertialPoseJoint>& a_dst) noexcept {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverBlendAndUnpack);
				if (sampledCount == 1) {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, a_dst);
					return;
				}
				ozz::animation::BlendingJob blendJob;
				blendJob.threshold = 0.01f;
				blendJob.layers = ozz::span<const ozz::animation::BlendingJob::Layer>(blendLayers, sampledCount);
				blendJob.rest_pose = clips.skeleton->joint_rest_poses();
				blendJob.output = ozz::make_span(blendedSoa);
				if (blendJob.Run()) {
					UnpackSoaToAoS(blendedSoa, numJoints, a_dst);
				} else {
					UnpackSoaToAoS(slotSoa[singleSlotIdx], numJoints, a_dst);
				}
			};

			if (entering) {
				unpackBlendedInto(targetPose);
				float entryBlendSec = a_combatMode ? 0.16f : 0.22f;
				if (mode == DriveMode::kInactive) {
					if (useExternalHandback) {
						inertializer.SeedDisplayed(externalHandbackPose);
						float hintSec = -1.0f;
						if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
							entryBlendSec = hintSec;
						}
					} else {
						CaptureLivePose(a_localBuf);
						inertializer.SeedDisplayed(livePose);
					}
				} else if (useExternalHandback) {
					float hintSec = -1.0f;
					if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
						entryBlendSec = hintSec;
					}
				}
				armClearance.BeginHandback(useExternalHandback && !a_lowerBodyOnly ? entryBlendSec : 0.0f);
				handbackFeet.Begin(useExternalHandback && !a_lowerBodyOnly ? entryBlendSec : 0.0f);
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
					inertializer.Update(targetPose, a_dt, displayedPose, /*a_recordHistory=*/false);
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
						inertializer.Update(targetPose, a_dt, displayedPose, /*a_recordHistory=*/false);
					}
					stackInertializer.Reset();
				} else if (stackInertializer.IsActive()) {
					unpackBlendedInto(targetPose);
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerUpdate);
						stackInertializer.Update(targetPose, a_dt, displayedPose, /*a_recordHistory=*/false);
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
				stackInertializer.RecordFinalDisplayedPose(displayedPose, a_dt, preWarpRecordIdx.data(), preWarpRecordIdx.size());
			}

			// Record live post-BlendStack / post-Inertializer PoseHistory in exact unwarped .mmdb space
			// (UE 5.8 AnimNode_PoseHistory equivalent) for next frame's MotionMatcher & Airborne queries.
			if (leftLegChain.Valid() && rightLegChain.Valid()) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverPoseHistoryFk);
				const LegFkSnapshot histL = ComputeLegFk(displayedPose, leftLegChain);
				const LegFkSnapshot histR = ComputeLegFk(displayedPose, rightLegChain);
				if (hasPoseHistory && a_dt > 1e-3f && a_dt < 0.25f) {
					const float invDt = 1.0f / a_dt;
					auto blendVel = [&](RigMath::Vec3& a_vel, const RigMath::Vec3& a_cur, const RigMath::Vec3& a_prev) noexcept {
						const float vx = std::clamp((a_cur.x - a_prev.x) * invDt, -8.0f, 8.0f);
						const float vy = std::clamp((a_cur.y - a_prev.y) * invDt, -8.0f, 8.0f);
						const float vz = std::clamp((a_cur.z - a_prev.z) * invDt, -8.0f, 8.0f);
						a_vel.x += (vx - a_vel.x) * 0.70f;
						a_vel.y += (vy - a_vel.y) * 0.70f;
						a_vel.z += (vz - a_vel.z) * 0.70f;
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
			return true;
		}

		// Applies live bone-length calibration, UE 5.8 GASP Pose Warping (OffsetRootBone rot+XY,
		// OrientationWarper, AdditiveLeanAndLook, ArmClearance), native Starfield TerrainProbe +
		// FootLockIK, post-warp history recording, rig->local stamping, and returns any pending
		// GASP contact-edge footstep to dispatch after releasing _impl->lock.
		[[nodiscard]] Audio::FootstepKind ApplyPoseWarpingAndIK(
			const RE::BGSModelNode*        a_modelNode,
			float*                         a_localBuf,
			const FrameContext&            a_ctx,
			float                          a_dt,
			bool                           a_combatMode,
			bool                           a_lowerBodyOnly,
			const Config::FeelProfile&     a_feelCfg,
			const AirborneStepResult&      a_airStep,
			float                          a_impactPenetrationM,
			const Matching::QueryFeatures& a_query,
			const SampledFrame&            a_sampled) noexcept
		{
			const auto& db = ActiveBank().Motion().Database();
			const auto& activeClip = db.clips[static_cast<std::size_t>(currentClip)];

			// Sync non-COM bone local translations directly from rig->local (skips 66x MatrixToUnitQuat).
			for (const auto& b : binding.bones) {
				if (!b.writeTranslation && b.ozzIndex < displayedPose.size()) {
					const float* slot = a_localBuf + static_cast<std::size_t>(b.rigIndex) * 16;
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
			CaptureBoneTraceStage(a_ctx.boneTrace, Telemetry::BoneTraceStage::kPostBlend);
#endif
			// Compensate Havok's transient 1-frame floor penetration (-6..-12 cm dip + rebound pop)
			// at touchdown so world hips compress monotonically onto the floor like UE 5.8's continuous sweep.
			float appliedPenCompM = 0.0f;
			if (comOzzIndex < displayedPose.size() &&
			    a_airStep.isLandingPose &&
			    a_airStep.landingElapsedSec < 0.08f &&
			    a_impactPenetrationM > 0.005f) {
				const float penFade = 1.0f - std::clamp((a_airStep.landingElapsedSec - 0.03f) / 0.05f, 0.0f, 1.0f);
				appliedPenCompM = std::clamp(a_impactPenetrationM, 0.0f, 0.15f) * penFade;
				displayedPose[comOzzIndex].pos[2] += appliedPenCompM;
			}

			// Clamp world pelvis yaw, including the hips' authored lag on 135 and
			// 180 degree turns. Clamping only the root lets those rotations add up
			// and twist the spine before upper-body preservation.
			const bool isIdleClip = (activeClip.gait == Matching::ClipGait::kIdle);
			const bool isIdleOrStopping = isIdleClip || activeClip.isStop || activeClip.isMicroStep;
			float offsetRootCw = a_sampled.offsetRootCw;
			const bool combatSnapAlign =
				a_combatMode && Movement::DirectionalController::GetSingleton().IsCombatSnapAlignActive();
			if (a_combatMode && !combatSnapAlign && !a_sampled.entering && !a_sampled.combatFreeOrbit &&
			    !a_airStep.ownsPose && !a_sampled.hasMoveInput && a_query.actualSpeedXY < 0.30f &&
			    !activeClip.isStop && !activeClip.isMicroStep && ActiveBank().hasIdleHipsRef &&
			    waistBridge.com >= 0 && waistBridge.hips >= 0 &&
			    static_cast<std::size_t>(waistBridge.com) < displayedPose.size() &&
			    static_cast<std::size_t>(waistBridge.hips) < displayedPose.size()) {
				const float* idleHipsRef = a_ctx.isSneaking
					? ActiveBank().crouchIdleHipsActorRef
					: ActiveBank().standIdleHipsActorRef;
				const float clipHipsYawCw = ComputeClipHipsYawDeltaCw(
					displayedPose[static_cast<std::size_t>(waistBridge.com)].rot,
					displayedPose[static_cast<std::size_t>(waistBridge.hips)].rot,
					idleHipsRef);
				const float pelvisRefYaw = (a_ctx.weaponState != 0u && a_ctx.isWeaponLowered)
					? a_ctx.headingRad
					: a_ctx.cameraYawRad;
				offsetRootCw = offsetRoot.ClampCombatPelvisTwist(
					a_ctx.headingRad, pelvisRefYaw, clipHipsYawCw, /*a_maxPelvisTwistRad=*/0.84f);
			}
			const float postVisualHeading = offsetRoot.VisualWorldHeading(a_ctx.headingRad);
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const float orientWarpCw = a_sampled.orientWarpCw;
#endif
			if (comOzzIndex < displayedPose.size()) {
				offsetRoot.ApplyToPose(displayedPose, static_cast<int>(comOzzIndex));
			}

			// Stage 2: OffsetRootBone XY Translation (Holstered full budget; Combat tight & ADS-faded to 0cm
			// so crosshair/cover stay exact while hipfire Starts/Stops/Pivots/BoxCuts stay grounded)
			// + Holstered-Only Upper-Body Pose Warping (AdditiveLeanAndLook, ArmClearance).
			float offsetRootPosM = 0.0f;
			if (a_combatMode) {
				auto combatPosCfg = a_feelCfg.offsetRoot;
				combatPosCfg.maxPosOffsetTurnM = 0.12f;
				combatPosCfg.maxPosOffsetNormalM = 0.07f;
				combatPosCfg.maxPosOffsetIdleM = 0.03f;
				combatPosCfg.posAccumulateHalfLifeSec = 0.10f;
				combatPosCfg.posInterpolateHalfLifeSec = 0.065f;
				combatPosCfg.posIdleStopHalfLifeSec = 0.055f;

				const bool adsOrAir = a_airStep.isAirbornePose || a_query.walkMode || activeClip.isStandTurn;
				const float speedGapMps = std::abs(a_query.actualSpeedXY - a_sampled.effectiveRootSpeed);
				const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.45f;
				const bool activeStopBrake = (activeClip.isStop || activeClip.isMicroStep) && a_query.actualSpeedXY >= 0.20f;
				const bool accumulatePosOffset = !adsOrAir && !a_airStep.isLandingPose && (
					activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart ||
					activeStopBrake || activeClip.isTransition ||
					(speedGapMps > speedGapThresh && a_query.actualSpeedXY > 0.35f));
				const bool allowWidePosOffset = !adsOrAir && !a_airStep.isLandingPose && (
					activeClip.isPivot || activeClip.isBoxCut || activeClip.isStart || activeStopBrake);
				offsetRootPosM = offsetRoot.UpdateTranslation(
					a_ctx.capsulePos.x, a_ctx.capsulePos.y,
					adsOrAir ? 0.0f : a_sampled.effectiveRootSpeed, 1.0f,
					accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
					allowWidePosOffset, a_dt, combatPosCfg,
					adsOrAir || isIdleOrStopping || a_airStep.isLandingPose);
				if (comOzzIndex < displayedPose.size() && offsetRootPosM > 1e-4f) {
					offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), a_ctx.headingRad);
				}
			} else {
				if (a_airStep.isAirbornePose) {
					offsetRootPosM = offsetRoot.UpdateTranslation(
						a_ctx.capsulePos.x, a_ctx.capsulePos.y,
						0.0f, 1.0f,
						OffsetRootMode::kInterpolate,
						false, a_dt, a_feelCfg.offsetRoot,
						/*a_isIdleOrStopping=*/true);
					if (comOzzIndex < displayedPose.size() && offsetRootPosM > 1e-4f) {
						offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), a_ctx.headingRad);
					}
				} else {
					const float translationSpeed = Matching::MotionMatcher::GetGroundedLimits(activeClip, a_query, false)
						.TranslationSpeed(a_sampled.effectiveRootSpeed, a_query.actualSpeedXY);
					const float speedGapMps = std::abs(a_query.actualSpeedXY - translationSpeed);
					const float speedGapThresh = activeClip.isLoop ? 0.85f : 0.35f;
					const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
					const bool stoppingDecel = !a_sampled.hasMoveInput && a_query.desiredSpeedXY < 0.15f && !activeClip.isMicroStep;
					const bool activeMicroBrake = activeClip.isMicroStep && a_query.actualSpeedXY >= 0.20f;
					const bool isMovingLand = a_airStep.isLandingPose && activeClip.jumpTargetGait >= 1u;
					const bool movingLandSettle = isMovingLand && (a_airStep.landingElapsedSec >= 0.06f);
					// Stop matching already accounts for braking distance. Accumulating
					// translation during debounce or braking makes the pelvis oscillate.
					// The threshold on loops must exceed the normal speed variation within a stride.
					const bool accumulatePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop &&
						(!a_airStep.isLandingPose || movingLandSettle) && (
						a_sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart ||
						activeMicroBrake || activeClip.isTransition || movingLandSettle ||
						(speedGapMps > speedGapThresh && a_query.actualSpeedXY > 0.25f));
					const bool allowWidePosOffset = !isTurn180 && !stoppingDecel && !activeClip.isStop && !a_airStep.isLandingPose && (
						a_sampled.effectiveReversal || activeClip.isTurn || activeClip.isStart || activeMicroBrake);
					auto posOffCfg = a_feelCfg.offsetRoot;
					if (a_lowerBodyOnly) {
						posOffCfg.maxPosOffsetTurnM = std::min(posOffCfg.maxPosOffsetTurnM, 0.16f);
						posOffCfg.maxPosOffsetNormalM = std::min(posOffCfg.maxPosOffsetNormalM, 0.10f);
						posOffCfg.maxPosOffsetIdleM = std::min(posOffCfg.maxPosOffsetIdleM, 0.05f);
					}
					offsetRootPosM = offsetRoot.UpdateTranslation(
						a_ctx.capsulePos.x, a_ctx.capsulePos.y,
						translationSpeed, 1.0f,
						accumulatePosOffset ? OffsetRootMode::kAccumulate : OffsetRootMode::kInterpolate,
						allowWidePosOffset, a_dt, posOffCfg,
						isIdleOrStopping || stoppingDecel || (a_airStep.isLandingPose && !isMovingLand));
					if (comOzzIndex < displayedPose.size()) {
						offsetRoot.ApplyTranslationToPose(displayedPose, static_cast<int>(comOzzIndex), a_ctx.headingRad);
					}
				}

				if (a_lowerBodyOnly) {
					leanAndLook.Reset();
				} else {
					auto leanCfg = a_feelCfg.leanAndLook;
					const bool leaseYieldHeadNeck = (a_ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
					const bool leaseYieldUpper = (a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
					if (leaseYieldHeadNeck) {
						// Preserve torso banking/pitch while letting an external headtracking / facial
						// behavior graph (or vanilla dialogue look-at) own C_Neck/C_Head cleanly.
						leanCfg.maxLookYawRad = 0.0f;
						leanCfg.maxLookPitchUpRad = 0.0f;
						leanCfg.maxLookPitchDownRad = 0.0f;
						leanCfg.lookPitchGain = 0.0f;
					}
					if (a_ctx.isSneaking) {
						constexpr float kCrouchLeanScale = 0.25f;
						leanCfg.maxBankRollRad *= kCrouchLeanScale;
						leanCfg.maxAccelPitchRad *= kCrouchLeanScale;
						leanCfg.maxBrakePitchRad *= kCrouchLeanScale;
						leanCfg.mocapLatBaseGain *= kCrouchLeanScale;
						leanCfg.mocapLatSpeedGain *= kCrouchLeanScale;
						leanCfg.mocapLonAccelGain *= kCrouchLeanScale;
					}
					float leanWeight = std::clamp(1.0f - a_sampled.disableAdditiveLeans, 0.0f, 1.0f);
					leanWeight *= 1.0f - wall.Brace();
					if (a_airStep.isAirbornePose) {
						leanWeight = 0.0f;
					} else if (a_airStep.isLandingPose) {
						leanWeight *= 0.35f;
					} else if (activeClip.isStop || activeClip.isMicroStep ||
					           (!a_sampled.hasMoveInput && a_query.desiredSpeedXY < 0.15f)) {
						// Stop clips already author full braking body mechanics; suppress additive braking lean
						// during stop deceleration and stop clips so Responsive's -10..-15 m/s^2 braking never
						// stacks an extra backward whip on top of Walk_Stop / Run_Stop / Sprint_Stop.
						leanWeight = 0.0f;
					} else if (activeClip.isArcLoop) {
						// Curved-arc mocap loops already bake inward curve bank; add subtle 40% speed-coupled lean.
						leanWeight *= 0.40f;
					} else if (activeClip.isTurn) {
						const float turnFloor = activeClip.isTurn180 ? 0.15f : 0.25f;
						const float turnCap = turnFloor + (1.0f - turnFloor) * std::clamp(a_sampled.enableWarping, 0.0f, 1.0f);
						leanWeight = std::min(leanWeight, turnCap);
					}
					const float postDesiredWorldYaw = a_sampled.hasMoveInput ? a_sampled.desiredWorldYaw : postVisualHeading;
					const float aoWeight = leaseYieldHeadNeck
						? 0.0f
						: (a_airStep.isAirbornePose ? 0.45f : 1.0f);

					// Optional cooperative look target from Character Bus v1.5 (e.g. external NPC gaze or headtracking mods).
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAdditiveLeanAndLook);
					const bool lookTargetAllowed =
						!a_combatMode && !a_lowerBodyOnly &&
						!leaseYieldHeadNeck && !leaseYieldUpper &&
						!a_ctx.isScannerOpen &&
						!curInteractYield.animObjHeld &&
						!curInteractYield.powerCastHeld;
					API::ResolvedLookTarget lookOut{};
					if (lookTargetAllowed) {
						const auto busLook = API::CharacterBus::GetSingleton().QueryLookTarget();
						if (busLook.active) {
							const float capPos[3]{ a_ctx.capsulePos.x, a_ctx.capsulePos.y, a_ctx.capsulePos.z };
							lookOut = API::ResolveLookTarget(busLook, capPos, a_ctx.isSneaking, postVisualHeading);
						}
					}

					leanAndLook.UpdateAndApply(
						displayedPose, upperBodyChain, postVisualHeading,
						trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
						a_ctx.cameraYawRad, a_ctx.cameraPitchRad, postDesiredWorldYaw,
						a_sampled.hasMoveInput, a_dt, leanCfg,
						leanLib.IsReady() ? &leanLib : nullptr,
						leanWeight,
						aimOffsetLib.IsReady() ? &aimOffsetLib : nullptr,
						a_ctx.isSneaking,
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
				const bool leaseYieldUpper = (a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool externalUpperYield = leaseYieldUpper ||
				                                curInteractYield.animObjHeld ||
				                                curInteractYield.powerCastHeld;
				const bool yieldHeadNeck = (a_ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;

				GroundedBodyDynamicsInput gbdIn{};
				gbdIn.dt = a_dt;
				gbdIn.groundedActive = !a_lowerBodyOnly && !externalUpperYield && !a_airStep.isAirbornePose;
				gbdIn.airbornePose = a_airStep.isAirbornePose;
				gbdIn.isLandingPose = a_airStep.isLandingPose;
				gbdIn.speedXY = a_query.actualSpeedXY;
				gbdIn.velX = trajectory.SmoothedVelX();
				gbdIn.velY = trajectory.SmoothedVelY();
				gbdIn.visualWorldHeadingRad = postVisualHeading;
				gbdIn.offsetRootYawCw = offsetRootCw;
				gbdIn.isSprinting = a_query.sprintHeld || a_ctx.isSprinting;
				gbdIn.isSneaking = a_ctx.isSneaking;
				gbdIn.isTurn180 = activeClip.isTurn && activeClip.isTurn180;
				gbdIn.isSlopeClip = (activeClip.slopeDir != 0);
				gbdIn.uphillSlopeClipWeight = uphillSlopeClipWeight;
				gbdIn.travelSlopeRad = slopeEstimator.SmoothedSlopeRad();
				gbdIn.hasGroundNormal = hasLastGroundNormal;
				gbdIn.groundNormalWorld[0] = lastGroundNormalWorld.x;
				gbdIn.groundNormalWorld[1] = lastGroundNormalWorld.y;
				gbdIn.groundNormalWorld[2] = lastGroundNormalWorld.z;

				gbdOut = groundedDynamics.Update(gbdIn, a_feelCfg.bodyDynamics);
				if (gbdIn.groundedActive && !a_airStep.ownsPose && wall.Brace() > 0.0f) {
					wall.ApplyPosture(postVisualHeading, gbdOut.postureFwdPitchRad, gbdOut.crossSlopeRollRad);
					gbdOut.blendAlpha = std::max(gbdOut.blendAlpha, wall.Brace());
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				secondaryDbg = {};
				secondaryDbg.isMicroStep = activeClip.isMicroStep;
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
				secondaryDbg.wallBrace = wall.Brace();
				secondaryDbg.wallBlocked = wall.Blocked();
#endif
#endif
				if (!a_lowerBodyOnly && !externalUpperYield && gbdOut.IsNonZero()) {
					GroundedBodyDynamicsController::ApplyToPose(
						displayedPose, groundedBodyChain, gbdOut, yieldHeadNeck, a_feelCfg.bodyDynamics);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					secondaryDbg.posturePitchDeg = gbdOut.postureFwdPitchRad * Math::kRadToDeg;
					secondaryDbg.slopeRollDeg = gbdOut.crossSlopeRollRad * Math::kRadToDeg;
#endif
				}
			}

			if (!a_lowerBodyOnly) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverArmClearance);
				ArmClearanceController::Config armCfg{};
				armCfg.userAbductDeg = a_feelCfg.armCarriageDeg;
				armClearance.UpdateAndApply(displayedPose, armClearanceChain, a_ctx.isWearingSpacesuit, a_dt, armCfg, a_query.actualSpeedXY);
				if (!a_airStep.ownsPose) {
					wall.ApplyArms(displayedPose, armClearanceChain, a_ctx.headingRad, a_ctx.isWearingSpacesuit);
				}
			}

			// Fade aerial banking and leg trail out at touchdown before foot IK.
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAerialBodyDyn);
				const bool yieldHeadNeck = (a_ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
				AerialDynamicsInput airDynIn{};
				airDynIn.mode = a_airStep.isAirbornePose ? AerialDynamicsMode::kFreefall : AerialDynamicsMode::kOff;
				airDynIn.dt = a_dt;
				airDynIn.headingRad = a_combatMode ? a_ctx.headingRad : postVisualHeading;
				airDynIn.cameraYawRad = a_ctx.cameraYawRad;
				airDynIn.cameraPitchRad = a_ctx.cameraPitchRad;
				airDynIn.velX = trajectory.SmoothedVelX();
				airDynIn.velY = trajectory.SmoothedVelY();
				airDynIn.velZ = a_airStep.verticalVelMps;
				airDynIn.gravityScaleG = a_airStep.effectiveGravityG;
				airDynIn.combatLowerOnly = a_lowerBodyOnly;
				airDynIn.yieldHeadNeck = yieldHeadNeck;
				airDynIn.wearingSpacesuit = a_ctx.isWearingSpacesuit;
				const AerialDynamicsOutput airDynOut = aerialDynamics.Update(airDynIn);
				if (airDynOut.IsNonZero()) {
					AerialBodyDynamicsController::ApplyToPose(
						displayedPose, aerialChain, airDynOut,
						/*a_combatLowerOnly=*/a_lowerBodyOnly,
						yieldHeadNeck,
						/*a_applyLegTrail=*/a_airStep.isAirbornePose,
						/*a_applyAdditiveGaze=*/false);
				}
			}

			// Stage 3: Unified Stride Warping + World-Space Foot-Lock IK + Native Starfield TerrainProbe.
			// Active in BOTH Holstered Full-Body and Combat Lower-Body modes.
			// Explicitly disabled during airborne phases so IK never pulls mid-air feet toward the ground.
#if OSF_LOCOMOTION_DEV_TELEMETRY
			CaptureBoneTraceStage(a_ctx.boneTrace, Telemetry::BoneTraceStage::kPostWarp);
			FootLockController::DebugState ikDbg{};
#endif
			if (a_airStep.isAirbornePose) {
				hasPrevGroundedSpeed = false;
				smoothedForwardDecelMps2 = 0.0f;
				footLock.ApplyAirborneRelease(displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot, a_dt);
			} else if (a_ctx.hasPreRoot && leftLegChain.Valid() && rightLegChain.Valid()) {
				const bool isTurn180 = activeClip.isTurn && activeClip.isTurn180;
				FootLockController::Config ikCfg{};
				ikCfg.pelvisDynamicsScale = a_feelCfg.pelvisDynamicsScale;
				if (!a_combatMode && (activeClip.isStop || isIdleClip)) ConfigureStopRecovery(ikCfg, db, blendStack, a_query);
				const auto limits = Matching::MotionMatcher::GetGroundedLimits(activeClip, a_query, a_combatMode);
				ikCfg.maxStrideScale = limits.maxStrideScale;
				ikCfg.followToeRoll = limits.followToeRoll;
				if (!a_combatMode && !a_lowerBodyOnly && !a_airStep.ownsPose && !a_query.slopeState &&
				    a_query.sprintHeld && activeClip.gait == Matching::ClipGait::kSprint &&
				    (activeClip.requiresGroundSelector || (activeClip.isLoop && blendStack.ActiveCount() > 1))) {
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
				ikCfg.isCrouching = a_ctx.isSneaking;
				ikCfg.rapidDescentBlend = Math::Smoothstep(1.6f, 3.6f, -a_airStep.verticalVelMps);
				ikCfg.clampAnkleFloor = a_airStep.isLandingPose;
				// Always guard against ankle floor penetration relative to live terrainZ (minFloorZ + terrainZ),
				// including Slope loops whose 30-deg baked trailing-foot Z can dip to 0.00 m on milder ramps.
				ikCfg.minAnkleFloorZ = 0.095f;
				if (isTurn180 || activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn ||
				    activeClip.isStop ||
				    (a_airStep.isLandingPose && activeClip.jumpTargetGait == 0u)) {
					ikCfg.minStrideScale = 1.0f;
					ikCfg.maxStrideScale = 1.0f;
				} else if (a_airStep.isLandingPose) {
					ikCfg.minStrideScale = 0.55f;
					ikCfg.maxStrideScale = 1.18f;
				} else if (activeClip.isMicroStep || activeClip.isStanceTransition ||
				           activeClip.gait == Matching::ClipGait::kIdle ||
				           activeClip.gait == Matching::ClipGait::kStandTurn) {
					ikCfg.maxStrideScale = 1.0f;
				}
				const bool turningInPlace = activeClip.isStandTurn ||
				                            (!activeClip.isStop && !a_combatMode && !a_sampled.hasMoveInput && a_query.actualSpeedXY < 0.30f &&
				                             std::abs(a_query.headingYawRateCw) >= 0.55f);
				const bool idleSettlingOrStill = isIdleClip &&
				                                 (blendStack.ActiveCount() > 1u || stackInertializer.IsActive() ||
				                                  a_query.actualSpeedXY < 0.08f);
				if (activeClip.isIdleBreak || activeClip.isStanceTransition || turningInPlace ||
				    inertializer.IsActive() || idleSettlingOrStill) {
					ikCfg.lockStrength = 0.0f;
				} else if (a_airStep.isLandingPose) {
					if (activeClip.jumpTargetGait == 0u) {
						// Stationary Land_Stand: pin boots early (25..80 ms) so crossfading from
						// StepOff/Fall -> Land_Stand doesn't drag planted feet across the floor at 0 m/s.
						ikCfg.lockStrength = std::clamp((a_airStep.landingElapsedSec - 0.025f) / 0.055f, 0.0f, 1.0f);
					} else {
						// Moving Land_Run / Land_Sprint: allow touchdown stride step to plant first (60..140 ms).
						ikCfg.lockStrength = std::clamp((a_airStep.landingElapsedSec - 0.06f) / 0.08f, 0.0f, 1.0f);
					}
				} else if (activeClip.isStop) {
					const auto* primSlot = blendStack.PrimarySlot();
					ConfigureStopFootLock(ikCfg, db, activeClip, a_query, localTimeSec, primSlot ? primSlot->weight : 1.0f);
				} else if (activeClip.isMicroStep || activeClip.isTurn || activeClip.isPivot || activeClip.isBoxCut) {
					ConfigurePivotFootLock(ikCfg, activeClip, a_query);
					if (isTurn180 && !a_combatMode && !a_lowerBodyOnly) {
						ConfigureSprintPivotClearance(ikCfg, db, activeClip, a_query, blendStack);
					}
				}

				if (!a_combatMode && !a_lowerBodyOnly && !a_airStep.isLandingPose && !turningInPlace)
					ConfigureWalkStop(ikCfg, db, activeClip, a_query, localTimeSec);

				// In Combat Lower-Body crouch, GASP's M_Neutral_Crouch_Idle_Loop kneels deeply at COM.z = 0.55 m
				// while Starfield's native weapon-drawn crouched upper body (and GASP Crouch_Loop_*) sit at
				// ~0.78..0.82 m. Smoothly lift COM.z to match Starfield's live crouched COM height and re-solve
				// both legs to their exact floor-planted ankles (eliminates double-crouch & 23 cm vertical bob).
				const float wantCombatCrouchLift = (a_lowerBodyOnly && a_ctx.isSneaking) ? 1.0f : 0.0f;
				if (a_sampled.entering) {
					combatCrouchLiftAlpha = wantCombatCrouchLift;
				} else {
					combatCrouchLiftAlpha += (wantCombatCrouchLift - combatCrouchLiftAlpha) * Math::ExpAlpha(a_dt, 0.045f);
					if (combatCrouchLiftAlpha < 1e-3f && wantCombatCrouchLift == 0.0f) {
						combatCrouchLiftAlpha = 0.0f;
					}
				}
				if (combatCrouchLiftAlpha > 1e-3f && a_ctx.isSneaking && a_localBuf &&
				    binding.comRig < binding.rigBoneCount) {
					const float liveComZ = a_localBuf[static_cast<std::size_t>(binding.comRig) * 16u + 14u];
					(void)ApplyCombatCrouchComHeightLift(
						displayedPose, leftLegChain, rightLegChain, liveComZ, combatCrouchLiftAlpha);
				}

				const LegFkSnapshot preL = ComputeLegFk(displayedPose, leftLegChain);
				const LegFkSnapshot preR = ComputeLegFk(displayedPose, rightLegChain);

				RigMath::Vec3 strideDirLocal{ std::sin(offsetRootCw), std::cos(offsetRootCw), 0.0f };
				const float velBlend = Math::Smoothstep(0.25f, 0.85f, a_query.actualSpeedXY);
				if (velBlend > 1e-4f) {
					float vLx = 0.0f, vLy = 1.0f;
					Math::WorldDeltaToActorLocal(
						trajectory.SmoothedVelX(), trajectory.SmoothedVelY(),
						a_ctx.headingRad, vLx, vLy);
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
				if (a_ctx.terrainProbeAllowed && a_ctx.player) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverTerrainFootRays);
					if (void* physWorld = StarfieldTerrainProbe::ResolvePhysicsWorld(a_ctx.player)) {
						const RigMath::Vec3 footWL = RigMath::TransformPoint(a_ctx.preRoot, preL.footPos);
						const RigMath::Vec3 footWR = RigMath::TransformPoint(a_ctx.preRoot, preR.footPos);
						auto makeFootProbeW = [&](std::size_t a_idx, const RigMath::Vec3& a_footW) noexcept -> RigMath::Vec3 {
							float pinX = 0.0f, pinY = 0.0f;
							if (footLock.TryGetLockedFootWorldXY(a_idx, pinX, pinY)) {
								const float dx = pinX - a_footW.x;
								const float dy = pinY - a_footW.y;
								if ((dx * dx + dy * dy) < (0.45f * 0.45f)) {
									return { pinX, pinY, a_ctx.preRoot.pos.z };
								}
							}
							return { a_footW.x, a_footW.y, a_ctx.preRoot.pos.z };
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
						const bool allowFootRayCache = !a_airStep.isAirbornePose && !a_airStep.isLandingPose;
						auto probeFootCached = [&](std::size_t a_footIdx, const RigMath::Vec3& a_probeW, float a_rayUp) noexcept -> TerrainProbeHit {
							auto& entry = footRayCache[a_footIdx];
							if (allowFootRayCache && entry.valid && entry.hit.valid && entry.physWorld == physWorld) {
								const double age = a_ctx.nowSec - entry.timeSec;
								if (age >= 0.0 && age < 0.12) {
									const float dx = a_probeW.x - entry.probeWorld.x;
									const float dy = a_probeW.y - entry.probeWorld.y;
									const float dz = std::abs(a_probeW.z - entry.probeWorld.z);
									if ((dx * dx + dy * dy) < (0.015f * 0.015f) &&
									    dz < 0.005f &&
									    std::abs(a_rayUp - entry.rayUp) < 0.04f) {
										return entry.hit;
									}
								}
							}
							const TerrainProbeHit hit = StarfieldTerrainProbe::CastFootRay(a_ctx.player, physWorld, a_probeW, a_rayUp);
							entry.valid = hit.valid;
							entry.physWorld = physWorld;
							entry.timeSec = a_ctx.nowSec;
							entry.probeWorld = a_probeW;
							entry.rayUp = a_rayUp;
							entry.hit = hit;
							return hit;
						};
						TerrainProbeHit hitL = probeFootCached(0u, probeL, rayUpL);
						TerrainProbeHit hitR = probeFootCached(1u, probeR, rayUpR);

						// Forefoot stair-nose look-ahead while moving uphill / over steps: the ankle ray sits
						// ~16 cm behind the toe tip, so without a forefoot probe the swinging/leading boot
						// plows into discrete stair risers before the ankle crosses the step edge.
						const bool probeForefootSteps =
							a_query.actualSpeedXY > 0.45f &&
							!a_airStep.isAirbornePose && !a_airStep.isLandingPose &&
							(slopeEstimator.SmoothedSlopeRad() > 0.06f ||
							 footLock.IsUphillClimbing() ||
							 (hitL.valid && (hitL.groundWorldZ - a_ctx.preRoot.pos.z) > 0.04f) ||
							 (hitR.valid && (hitR.groundWorldZ - a_ctx.preRoot.pos.z) > 0.04f));
						if (probeForefootSteps) {
							const RigMath::Vec3 strideDirW = ik_detail::Normalize({
								a_ctx.preRoot.row0.x * unitStrideLocal.x + a_ctx.preRoot.row1.x * unitStrideLocal.y,
								a_ctx.preRoot.row0.y * unitStrideLocal.x + a_ctx.preRoot.row1.y * unitStrideLocal.y,
								0.0f,
							}, { 0.0f, 1.0f, 0.0f });
							auto applyForefootProbe = [&](std::size_t a_idx, const LegFkSnapshot& a_pre, float a_contact, float a_rayUp, TerrainProbeHit& a_ioHit) noexcept {
								float dummyX = 0.0f, dummyY = 0.0f;
								if (footLock.TryGetLockedFootWorldXY(a_idx, dummyX, dummyY)) {
									return; // already planted & world-pinned on its tread; never yank up to Step N+1
								}
								const float fwd = (a_pre.footPos.x - a_pre.hipsPos.x) * unitStrideLocal.x +
								                  (a_pre.footPos.y - a_pre.hipsPos.y) * unitStrideLocal.y;
								// Smoothly engage forefoot probe ONLY as the foot moves forward past the
								// hips (never on trailing push-off). Keep grounded / high-arc landing feet
								// tight to the boot arch (+6.5 cm) so a foot landing on Step N never snags
								// Step N+1 and hovers 13 cm in mid-air (104 deg knee-in-chest!), expanding
								// smoothly to +12.5 cm (ball) only for low-swing riser clearance (flat clips).
								const float fwdW = Math::Smoothstep(-0.04f, 0.08f, fwd);
								if (fwdW <= 1e-3f) {
									return;
								}
								const float swingW = 1.0f - Math::Smoothstep(0.05f, 0.50f, a_contact);
								const float lowSwingW = 1.0f - Math::Smoothstep(0.24f, 0.36f, a_pre.footPos.z);
								const float lookAheadM = 0.065f + 0.060f * (swingW * lowSwingW);
								const RigMath::Vec3 footW = RigMath::TransformPoint(a_ctx.preRoot, a_pre.footPos);
								const RigMath::Vec3 toeProbeW{
									footW.x + strideDirW.x * lookAheadM,
									footW.y + strideDirW.y * lookAheadM,
									a_ctx.preRoot.pos.z,
								};
								const TerrainProbeHit toeHit = StarfieldTerrainProbe::CastFootRay(
									a_ctx.player, physWorld, toeProbeW, a_rayUp, 0.55f, /*a_allowMultiRay=*/false);
								if (toeHit.valid && toeHit.normalWorld.z > 0.72f) {
									const float baseZ = a_ioHit.valid ? a_ioHit.groundWorldZ : a_ctx.preRoot.pos.z;
									const float rise = toeHit.groundWorldZ - baseZ;
									if (rise > 0.02f && rise <= 0.27f) {
										a_ioHit.valid = true;
										a_ioHit.groundWorldZ = baseZ + rise * fwdW;
										if (a_contact < 0.50f && fwdW > 0.50f) {
											a_ioHit.normalWorld = toeHit.normalWorld;
										}
									}
								}
							};
							applyForefootProbe(0u, preL, a_sampled.contactL, rayUpL, hitL);
							applyForefootProbe(1u, preR, a_sampled.contactR, rayUpR, hitR);
						}

						// On steep uphill staircases with open/floating treads, a trailing-foot ray passing
						// through the air gap between risers can hit the floor 40+ cm beneath the stairs;
						// smoothly bound downward ray depth while actively climbing uphill.
						const float uphillOpenRiserBlend = Math::Smoothstep(0.12f, 0.22f, slopeEstimator.SmoothedSlopeRad());
						const float minUphillFootZ = -0.42f + (-0.22f - (-0.42f)) * uphillOpenRiserBlend;

						auto toLocalSample = [&](const RigMath::Vec3& a_probeW, const TerrainProbeHit& a_hit) noexcept {
							TerrainFootSample s{};
							if (!a_hit.valid) return s;
							const RigMath::Vec3 hitLocal = RigMath::InversePoint(
								a_ctx.preRoot, { a_probeW.x, a_probeW.y, a_hit.groundWorldZ });
							s.valid = true;
							s.groundLocalZ = std::max(hitLocal.z - appliedPenCompM, minUphillFootZ);
							s.normalLocal = ik_detail::Normalize({
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row0),
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row1),
								RigMath::Dot(a_hit.normalWorld, a_ctx.preRoot.row2),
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
				if (hasPrevGroundedSpeed && a_dt > 1e-4f) {
					const float rawDecel = std::clamp((prevGroundedSpeedXY - a_query.actualSpeedXY) / a_dt, 0.0f, 24.0f);
					smoothedForwardDecelMps2 += (rawDecel - smoothedForwardDecelMps2) * Math::ExpAlpha(a_dt, 0.030f);
				} else {
					smoothedForwardDecelMps2 = 0.0f;
				}
				prevGroundedSpeedXY = a_query.actualSpeedXY;
				hasPrevGroundedSpeed = true;

				PelvisDynamicsInput pelDyn{};
				pelDyn.enabled = true;
				pelDyn.gravityScaleG = a_airStep.effectiveGravityG;
				pelDyn.justTouchedDown = a_airStep.justTouchedDown;
				pelDyn.isLandingPose = a_airStep.isLandingPose;
				pelDyn.impactSpeedMps = a_airStep.peakImpactSpeedMps;
				pelDyn.isHeavyLanding = a_airStep.isHeavyLanding;
				pelDyn.inReversalBrake = a_sampled.effectiveReversal || isTurn180 || activeClip.isPivot;
				pelDyn.isStopping = activeClip.isStop || activeClip.isMicroStep ||
				                    (!a_sampled.hasMoveInput && a_query.desiredSpeedXY < 0.15f);
				pelDyn.forwardDecelMps2 = smoothedForwardDecelMps2;
				pelDyn.isCrouching = a_ctx.isSneaking;
				pelDyn.isCombatLowerOnly = a_lowerBodyOnly;
				pelDyn.wearingSpacesuit = a_ctx.isWearingSpacesuit;

#if OSF_LOCOMOTION_DEV_TELEMETRY
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootLockIK);
					ikDbg = footLock.Apply(
						displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot,
						a_sampled.contactL, a_sampled.contactR,
						a_query.actualSpeedXY, a_sampled.effectiveRootSpeed,
						a_dt, ikCfg, strideDirLocal, terrain, &preL, &preR, pelDyn);
				}
			}

			if (!a_combatMode && !a_lowerBodyOnly && !loggedIdleDiag && a_query.actualSpeedXY < 0.15f && !inertializer.IsActive()) {
				loggedIdleDiag = true;
				CaptureLivePose(a_localBuf);
				LogPoseSnapshot("FirstSteadyIdle", a_localBuf, a_modelNode);
			} else if (!a_combatMode && !a_lowerBodyOnly && !loggedRunDiag && a_query.actualSpeedXY > 3.2f) {
				loggedRunDiag = true;
				CaptureLivePose(a_localBuf);
				LogPoseSnapshot("FirstSteadyRun", a_localBuf, a_modelNode);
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
#else
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootLockIK);
					(void)footLock.Apply(
						displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot,
						a_sampled.contactL, a_sampled.contactR,
						a_query.actualSpeedXY, a_sampled.effectiveRootSpeed,
						a_dt, ikCfg, strideDirLocal, terrain, &preL, &preR, pelDyn);
				}
			}
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
			// ikDbg stays zeroed on airborne frames and when the leg chains are unbound.
			secondaryDbg.pelvisDynMm = ikDbg.pelvisDynZ * 1000.0f;
			secondaryDbg.toeBendDegL = ikDbg.toeBendDegL;
			secondaryDbg.toeBendDegR = ikDbg.toeBendDegR;
#endif

			if (a_airStep.isAirbornePose || !a_ctx.hasPreRoot || a_lowerBodyOnly) {
				handbackFeet.Begin(0.0f);
			} else {
				handbackFeet.Apply(displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot, a_dt);
			}

			// Preserve the native upper body during combat, prop animations and
			// power casts. An upper-body lease uses the same spine blend.
			const bool leaseYieldUpper = (a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
			const bool externalUpperYield = leaseYieldUpper ||
			                                curInteractYield.animObjHeld ||
			                                curInteractYield.powerCastHeld;
			const bool externalHeadNeckYield = (a_ctx.externalLeaseMask & kOSFLease_YieldHeadNeck) != 0u;
			bool stampUpperBody = !a_lowerBodyOnly && !externalUpperYield;
			if (a_lowerBodyOnly || externalUpperYield) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverWaistBridgeAndRelease);
				if (upperBodyRelease.IsReacquiring()) {
					upperBodyRelease.Reset();
				}
				const bool releasingUpper = !leaseYieldUpper && upperBodyRelease.IsReleasing();
				if (releasingUpper) {
					CaptureLivePose(a_localBuf);
				} else {
					CaptureWaistLivePose(a_localBuf);
				}
				ApplyUpperBodyPreservation(displayedPose, livePose, waistBridge, 0.30f);
				if (releasingUpper) {
					stampUpperBody = upperBodyRelease.UpdateAndBlend(
						livePose, binding.upperOnlyOzzIndices, waistBridge, a_dt, displayedPose);
				}

#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (a_lowerBodyOnly && !loggedCombatEntry) {
					loggedCombatEntry = true;
					REX::INFO("[Locomotion] Combat Lower-Body active (ws={}, clip='{}', lowerBones={}, waistBound={})",
						a_ctx.weaponState,
						activeClip.name,
						binding.lowerAndWaistOzzIndices.size(),
						waistBridge.HasFullFourBoneSpine()
							? "4-bone(C_Spine..C_Chest)"
							: (waistBridge.HasFullTwoBoneWaist() ? "2-bone(C_Spine+C_Spine1)" : "1-bone(C_Spine)"));
				}
#endif
			} else if (upperBodyRelease.IsReacquiring()) {
				(void)upperBodyRelease.UpdateReacquire(binding.upperOnlyOzzIndices, waistBridge, a_dt, displayedPose);
			} else if (upperBodyRelease.IsReleasing()) {
				upperBodyRelease.Reset();
			}

#if defined(OSF_PRIVATE_WALL)
			wall.Trace(secondaryDbg.wallStudy + 9);
			wallStep.Apply(displayedPose, leftLegChain, rightLegChain, a_ctx.preRoot,
				stampUpperBody && !a_airStep.ownsPose && !a_combatMode && !a_lowerBodyOnly &&
					a_ctx.hasPreRoot && !a_query.slopeState && ikDbg.flatWallFloor,
				wall.CanStep(wallReach.Sprint()) && wallReach.Active(), a_dt, secondaryDbg.wallStudy + 16,
				wallReach.Sprint() && wallReach.Active() && wall.CanReach(),
				wallReach.Active() && wall.Braking(), !wallReach.Sprint() && wallReach.Active() && wall.CanReach());
			secondaryDbg.wallStudy[22] = a_ctx.isWearingSpacesuit ? 1.f : 0.f;
			secondaryDbg.wallStudy[23] = a_ctx.isMantling ? 1.f : 0.f;
			secondaryDbg.wallStudy[24] = float(a_ctx.weaponState);
			secondaryDbg.wallStudy[25] = ikDbg.flatWallFloor ? 1.f : 0.f;
#endif
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverInertializerRecord);
				const auto& recordIndices = stampUpperBody ? binding.drivenOzzIndices : binding.lowerAndWaistOzzIndices;
				inertializer.RecordFinalDisplayedPose(displayedPose, a_dt, recordIndices.data(), recordIndices.size());
			}

#if defined(OSF_PRIVATE_WALL)
			// Keep this overlay out of the inertializer's source history, so an escape
			// never replays the contact pose on top of the movement transition.
			wallReach.Apply(displayedPose, armClearanceChain,
				stampUpperBody && !a_airStep.ownsPose && !a_combatMode && !upperBodyRelease.IsReacquiring(),
				wall.CanReach(), wall.Incoming(), wall.NormalX(), wall.NormalY(), wall.Plane(),
				a_ctx.headingRad, a_dt, a_ctx.isWearingSpacesuit, secondaryDbg.wallStudy);
#endif
			wasActiveLastFrame = true;
			lastStampedUpperBody = stampUpperBody;
			lastStampedHeadNeck = !externalHeadNeckYield;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (a_ctx.boneTrace) {
				auto& bt = *a_ctx.boneTrace;
				bt.simDtSec = a_dt;
				bt.clipRootSpeed = a_sampled.clipRootSpeed;
				bt.effectiveRootSpeed = a_sampled.effectiveRootSpeed;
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
				if (a_sampled.switchedClip)        bt.flags |= Telemetry::BoneTraceFlags::kSwitchedClip;
				if (a_sampled.entering)            bt.flags |= Telemetry::BoneTraceFlags::kEntering;
				if (inertializer.IsActive())       bt.flags |= Telemetry::BoneTraceFlags::kInertializerActive;
				if (stackInertializer.IsActive())  bt.flags |= Telemetry::BoneTraceFlags::kStackInertializerActive;
				if (ikDbg.lockedL)                 bt.flags |= Telemetry::BoneTraceFlags::kFootLockedL;
				if (ikDbg.lockedR)                 bt.flags |= Telemetry::BoneTraceFlags::kFootLockedR;
				if (a_combatMode)                  bt.flags |= Telemetry::BoneTraceFlags::kCombatMode;
				if (a_lowerBodyOnly)               bt.flags |= Telemetry::BoneTraceFlags::kLowerBodyOnly;
				if (a_airStep.isAirbornePose)      bt.flags |= Telemetry::BoneTraceFlags::kAirbornePose;
				if (a_airStep.isLandingPose)       bt.flags |= Telemetry::BoneTraceFlags::kLandingPose;
				CaptureBoneTraceStage(&bt, Telemetry::BoneTraceStage::kPostIK);
			}
#endif
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverStampDisplayedPose);
				StampDisplayedPose(a_modelNode, a_localBuf, stampUpperBody, !externalHeadNeckYield);
			}

			// Stage 4: GASP-synced contact-edge footstep detection (emitted after releasing _impl->lock).
			// While airborne, keep vanilla grounded footsteps muted while letting Starfield's native
			// JumpUp / JumpDown / JumpLand tags pass through untouched; apply a 150ms grace window on
			// touchdown so landing never double-thuds on top of JumpLand.
			OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverFootstepDetect);
			auto& footAudio = Audio::FootstepAudioBridge::GetSingleton();
			footAudio.SetLocomotionActive(true);
			if (a_airStep.isAirbornePose || wall.Planted()) {
				footstepCtrl.Reset();
				return Audio::FootstepKind::kNone;
			}
			if (a_airStep.justTouchedDown) {
				footstepCtrl.ResetWithGrace(0.15f);
				return Audio::FootstepKind::kNone;
			}
			if (footAudio.IsEnabled() && a_ctx.player) {
				const bool isActionStep = activeClip.isStart || activeClip.isStop || activeClip.isMicroStep || activeClip.isTurn ||
				                          activeClip.isPivot || activeClip.isBoxCut || activeClip.isStandTurn || a_airStep.isLandingPose;
				const bool isIdleSpecial = (activeClip.gait == Matching::ClipGait::kIdle) ||
				                           activeClip.isIdleBreak || activeClip.isStanceTransition;
				return footstepCtrl.Update(
					a_sampled.contactL, a_sampled.contactR, a_query.actualSpeedXY, a_dt,
					a_ctx.isSneaking, a_ctx.isSprinting, isActionStep, isIdleSpecial,
					{}, /*a_allowStationary=*/activeClip.isStandTurn || activeClip.isMicroStep);
			}
			return Audio::FootstepKind::kNone;
		}
	};

	LocomotionDriver::LocomotionDriver() :
		_impl(std::make_unique<Impl>())
	{}

	LocomotionDriver::~LocomotionDriver() = default;

	LocomotionDriver& LocomotionDriver::GetSingleton()
	{
		static LocomotionDriver instance;
		return instance;
	}

	bool LocomotionDriver::LoadDefaultDatabase()
	{
		const auto pluginDir = GetPluginDirectory();
		if (pluginDir.empty()) {
			REX::ERROR("[Locomotion] Could not resolve plugin DLL directory");
			return false;
		}
		const auto root = pluginDir / "OSF" / "Locomotion";
		std::scoped_lock l{ _impl->lock };
		_impl->loaded.store(false, std::memory_order_release);
		_impl->holsteredBank.loaded = false;
		_impl->combatBank.loaded = false;
		_impl->holsteredBank.variant = _impl->combatBank.variant = nullptr;
		_impl->selectByState = false;
		_impl->packs = {};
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
		InstallHolstered(path, assets);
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
		InstallHolstered(holsteredPath, assets);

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
			const auto report = _impl->packs.Load(root / "Packs", _impl->holsteredBank.base,
				_impl->combatBank.loaded ? _impl->combatBank.base : empty, PackEquipment::Resolve);
			for (const auto& message : report.warnings)
				REX::WARN("[Locomotion] Animation packs: {}", message);
			for (const auto& id : report.loaded)
				REX::INFO("[Locomotion] Loaded animation pack '{}'", id);
			_impl->selectByState = _impl->packs.HasSexOverrides() || _impl->packs.HasConditions();
			if (_impl->packs.NeedsEquipment() && !PackEquipment::Available())
				REX::WARN("[Locomotion] Primary equipment unavailable, ignoring equippedWeapon and weaponType conditions");
			_impl->weaponTypes = nullptr;
			if (_impl->packs.NeedsWeaponType() && PackEquipment::Available()) {
				// Immutable session IDs only. Queued reads may outlive the current world.
				static const auto types = []() -> std::optional<PackEquipment::TypeKeywords> {
					PackEquipment::TypeKeywords keys;
					if (!keys.Bind(PackEquipment::Resolve)) return {};
					return keys;
				}();
				if (types) _impl->weaponTypes = &*types;
				else REX::WARN("[Locomotion] Missing base category keywords, ignoring weaponType conditions");
			}
			PackEquipment::Reset();
			if (!_impl->packs.HasConditions()) {
				const auto initial = _impl->packs.Select({});
				_impl->holsteredBank.variant = initial.holstered;
				_impl->combatBank.variant = initial.combat;
				if (initial.combat) RefreshCombatIdle();
			}
		} catch (const std::exception& ex) {
			_impl->holsteredBank.variant = _impl->combatBank.variant = nullptr;
			_impl->selectByState = false;
			_impl->packs = {};
			REX::WARN("[Locomotion] Using built-in animations after pack error: {}", ex.what());
		}
		_impl->loaded.store(true, std::memory_order_release);
		return true;
	}

	void LocomotionDriver::InstallHolstered(const std::filesystem::path& source, LocomotionPack& assets)
	{
		_impl->holsteredBank.base.BindBase(BankKind::Holstered, std::move(assets.holsteredDb), std::move(assets.holsteredClips));
		const auto& hDb = _impl->holsteredBank.Motion().Database();
		const auto& hClips = _impl->holsteredBank.Motion().Clips();
		const int numJoints = hClips.NumJoints();
		const auto numSoaJoints = static_cast<std::size_t>(hClips.skeleton->num_soa_joints());
		for (auto& ctx : _impl->samplingCtxs) ctx.Resize(numJoints);
		for (auto& soa : _impl->slotSoa) soa.resize(numSoaJoints);
		for (auto& jw : _impl->slotJointWeights) jw.assign(numSoaJoints, ozz::math::simd_float4::one());
		_impl->ozzJointBlendTier.assign(static_cast<std::size_t>(numJoints), 0u);
		_impl->blendedSoa.resize(numSoaJoints);
		_impl->livePose.resize(static_cast<std::size_t>(numJoints));
		_impl->targetPose.resize(static_cast<std::size_t>(numJoints));
		_impl->displayedPose.resize(static_cast<std::size_t>(numJoints));
		_impl->blendStack.Reset();
		_impl->inertializer.Resize(static_cast<std::size_t>(numJoints));
		_impl->stackInertializer.Resize(static_cast<std::size_t>(numJoints));
		_impl->upperBodyRelease.Reset();

		_impl->ozzJointByLower.clear();
		_impl->comOzzIndex = UINT16_MAX;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		_impl->traceOzzJoints.fill(-1);
#endif
		const auto names = hClips.skeleton->joint_names();
		for (int i = 0; i < numJoints; ++i) {
			const auto lower = Math::ToLower(names[i]);
			_impl->ozzJointByLower[lower] = static_cast<std::uint16_t>(i);
			if (lower == "com") {
				_impl->comOzzIndex = static_cast<std::uint16_t>(i);
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			const auto tb = Telemetry::FindTrackedBoneIndex(lower);
			if (tb >= 0) {
				_impl->traceOzzJoints[static_cast<std::size_t>(tb)] = static_cast<std::int16_t>(i);
			}
#endif
			_impl->ozzJointBlendTier[static_cast<std::size_t>(i)] = BlendTier(lower);
		}
		BuildBlendTierFactors(_impl->ozzJointBlendTier, numSoaJoints, _impl->ozzBlendTierFactor);

		auto findJoint = [&](const char* a_name) -> int {
			const auto it = _impl->ozzJointByLower.find(a_name);
			return it != _impl->ozzJointByLower.end() ? static_cast<int>(it->second) : -1;
		};
		_impl->leftLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("l_thigh"),
			.calf = findJoint("l_calf"),
			.foot = findJoint("l_foot"),
			.toe = findJoint("l_toe"),
		};
		_impl->rightLegChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.thigh = findJoint("r_thigh"),
			.calf = findJoint("r_calf"),
			.foot = findJoint("r_foot"),
			.toe = findJoint("r_toe"),
		};
		_impl->spineChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = {
				findJoint("c_spine"),
				findJoint("c_spine1"),
				findJoint("c_spine2"),
				findJoint("c_chest"),
			},
		};
		_impl->waistBridge = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.waist = findJoint("c_waist"),
			.spine0 = findJoint("c_spine"),
			.spine1 = findJoint("c_spine1"),
			.spine2 = findJoint("c_spine2"),
			.chest = findJoint("c_chest"),
		};
		_impl->upperBodyChain = {
			.com = findJoint("com"),
			.hips = findJoint("c_hips"),
			.spine = _impl->spineChain.spine,
			.head = {
				findJoint("c_neck"),
				findJoint("c_neck1"),
				findJoint("c_head"),
			},
		};
		_impl->aerialChain = {
			.com = _impl->upperBodyChain.com,
			.hips = _impl->upperBodyChain.hips,
			.spine = _impl->upperBodyChain.spine,
			.head = _impl->upperBodyChain.head,
			.lThigh = _impl->leftLegChain.thigh,
			.rThigh = _impl->rightLegChain.thigh,
		};
		_impl->armClearanceChain = {
			.com = findJoint("com"),
			.spine = _impl->spineChain.spine,
			.lClavicle = findJoint("l_clavicle"),
			.lBiceps = findJoint("l_biceps"),
			.lForearm = findJoint("l_forearm"),
			.lWrist = findJoint("l_wrist"),
			.rClavicle = findJoint("r_clavicle"),
			.rBiceps = findJoint("r_biceps"),
			.rForearm = findJoint("r_forearm"),
			.rWrist = findJoint("r_wrist"),
		};

#if defined(OSF_PRIVATE_WALL)
		_impl->wallReach.Bind(findJoint);
#endif
		if (_impl->armClearanceChain.Valid()) {
			float bindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
			const auto comIdx = static_cast<std::size_t>(_impl->armClearanceChain.com);
			if (comIdx < hClips.restPose.size()) {
				for (int k = 0; k < 4; ++k) bindW[k] = hClips.restPose[comIdx].rot[k];
			}
			for (int idx : _impl->armClearanceChain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < hClips.restPose.size()) {
					float nextW[4];
					Matching::detail::QuatMul(bindW, hClips.restPose[static_cast<std::size_t>(idx)].rot, nextW);
					for (int k = 0; k < 4; ++k) bindW[k] = nextW[k];
				}
			}
			for (int k = 0; k < 4; ++k) _impl->armClearanceChain.chestBindW[k] = bindW[k];
		}
		_impl->groundedBodyChain = {
			.com = _impl->upperBodyChain.com,
			.spine = _impl->upperBodyChain.spine,
			.head = _impl->upperBodyChain.head,
		};
		_impl->restLegSpan = 0.0f;
		if (_impl->leftLegChain.Valid()) {
			std::vector<Matching::InertialPoseJoint> restJoints(hClips.restPose.size());
			for (std::size_t i = 0; i < hClips.restPose.size(); ++i) {
				for (int k = 0; k < 3; ++k) restJoints[i].pos[k] = hClips.restPose[i].pos[k];
				for (int k = 0; k < 4; ++k) restJoints[i].rot[k] = hClips.restPose[i].rot[k];
			}
			_impl->restLegSpan = Impl::MeasureLegSpan(restJoints, _impl->leftLegChain);
		}
		_impl->offsetRoot.Reset();
		_impl->combatTurnGate.Reset();
		_impl->leanLib = std::move(assets.leans);
		_impl->aimOffsetLib = std::move(assets.aimOffset);
		if (_impl->leanLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded additive leans ({} poses, {}/{} upper-body bones bound)",
				AdditiveLeanLibrary::kPoseCount, _impl->leanLib.BoundBoneCount(), _impl->leanLib.BoneCount());
		}
		if (_impl->aimOffsetLib.IsLoaded()) {
			REX::INFO("[Locomotion] Loaded 2D AimOffset ({} poses, {}/{} upper-body bones bound)",
				_impl->aimOffsetLib.PoseCount(), _impl->aimOffsetLib.BoundBoneCount(), _impl->aimOffsetLib.BoneCount());
		}
		_impl->leanAndLook.Reset();
		_impl->groundedDynamics.Reset();
		_impl->aerialDynamics.Reset();
		_impl->armClearance.Reset();
		_impl->footLock.Reset();
		_impl->hasPrevGroundedSpeed = false;
		_impl->smoothedForwardDecelMps2 = 0.0f;
		_impl->combatCrouchLiftAlpha = 0.0f;
		_impl->footstepCtrl.Reset();
		_impl->holsteredBank.airborne.Configure(hDb);
		_impl->holsteredBank.BindGroundSelectors();
		_impl->turnPhase.Reset();
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::error_code noBreakEc;
		const auto devPluginDir = GetPluginDirectory();
		if (devPluginDir.empty() || !std::filesystem::exists(devPluginDir / ".no-idle-breaks", noBreakEc)) {
			_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
		} else {
			REX::INFO("[Locomotion] Dev marker '.no-idle-breaks' present — idle breaks disabled for steady-pose audit");
		}
#else
		_impl->idleBreak.Configure(hDb, static_cast<std::uint32_t>(GetTickCount64() ^ 0x5A17E3C1u));
#endif
		_impl->holsteredBank.standToCrouchClip = -1;
		_impl->holsteredBank.crouchToStandClip = -1;
		for (std::size_t i = 0; i < hDb.clips.size(); ++i) {
			const auto& c = hDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) _impl->holsteredBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else _impl->holsteredBank.crouchToStandClip = static_cast<std::int32_t>(i);
			}
		}

		_impl->holsteredBank.loaded = true;
		_impl->binding.Invalidate();
		_impl->mode = DriveMode::kInactive;
		_impl->activeBankMode = BankMode::kNone;
		_impl->releaseBankMode = BankMode::kNone;
		_impl->currentClip = -1;

		std::size_t arcLoopCount = 0;
		for (const auto& c : hDb.clips) {
			if (c.isArcLoop) ++arcLoopCount;
		}
		REX::INFO("[Locomotion] Loaded holstered bank '{}' ({} clips [{} idle breaks ({} stand + {} crouch), {} jump/fall/land, {} curved arcs], {} frames, {} joints)",
			source.string(), hDb.clips.size(), _impl->idleBreak.BreakClipCount(),
			_impl->idleBreak.StandBreakClipCount(), _impl->idleBreak.CrouchBreakClipCount(),
			_impl->holsteredBank.airborne.JumpClipCount(),
			arcLoopCount, hDb.frames.size(), numJoints);
	}

	bool LocomotionDriver::InstallCombat(const std::filesystem::path& source, LocomotionPack& assets)
	{
		auto& newClips = assets.combatClips;
		// Verify skeleton compatibility with holstered bank so shared ozz joint indices stay exact.
		const int expectedJoints = _impl->holsteredBank.Motion().Clips().NumJoints();
		if (newClips.NumJoints() != expectedJoints) {
			REX::ERROR("[Locomotion] Combat skeleton joint count mismatch ({} vs expected {})",
				newClips.NumJoints(), expectedJoints);
			return false;
		}
		const auto hNames = _impl->holsteredBank.Motion().Clips().skeleton->joint_names();
		const auto cNames = newClips.skeleton->joint_names();
		for (int i = 0; i < expectedJoints; ++i) {
			if (Math::ToLower(hNames[i]) != Math::ToLower(cNames[i])) {
				REX::ERROR("[Locomotion] Combat skeleton joint #{} mismatch ('{}' vs '{}')",
					i, cNames[i], hNames[i]);
				return false;
			}
		}

		_impl->combatBank.base.BindBase(BankKind::Combat, std::move(assets.combatDb), std::move(newClips));
		const auto& cDb = _impl->combatBank.Motion().Database();
		_impl->combatBank.airborne.Configure(cDb);
		_impl->combatBank.BindGroundSelectors();
		_impl->combatBank.standToCrouchClip = -1;
		_impl->combatBank.crouchToStandClip = -1;
		auto& standIdleClip = _impl->combatBank.standIdle;
		auto& crouchIdleClip = _impl->combatBank.crouchIdle;
		standIdleClip = crouchIdleClip = -1;
		std::size_t pivotCount = 0;
		std::size_t boxCount = 0;
		std::size_t standTurnCount = 0;
		for (std::size_t i = 0; i < cDb.clips.size(); ++i) {
			const auto& c = cDb.clips[i];
			if (c.isStanceTransition) {
				if (c.isCrouch) _impl->combatBank.standToCrouchClip = static_cast<std::int32_t>(i);
				else _impl->combatBank.crouchToStandClip = static_cast<std::int32_t>(i);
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
		_impl->combatBank.loaded = true;

		REX::INFO("[Locomotion] Loaded combat bank '{}' ({} clips [{} pivots, {} boxCuts, {} standTurns, {} jump/fall/land], {} frames)",
			source.string(), cDb.clips.size(), pivotCount, boxCount, standTurnCount,
			_impl->combatBank.airborne.JumpClipCount(), cDb.frames.size());
		return true;
	}

	void LocomotionDriver::RefreshCombatIdle()
	{
		const auto& cClips = _impl->combatBank.Motion().Clips();
		const int expectedJoints = cClips.NumJoints();
		_impl->combatBank.hasIdleHipsRef = false;
		if (_impl->waistBridge.com >= 0 && _impl->waistBridge.hips >= 0) {
			auto captureIdleHipsRef = [&](std::int32_t a_clipIdx, float a_outRef[4]) -> bool {
				if (a_clipIdx < 0 || static_cast<std::size_t>(a_clipIdx) >= cClips.animations.size()) {
					return false;
				}
				ozz::animation::SamplingJob job;
				job.animation = cClips.animations[static_cast<std::size_t>(a_clipIdx)].get();
				job.context = &_impl->samplingCtxs[0];
				job.ratio = 0.0f;
				job.output = ozz::make_span(_impl->slotSoa[0]);
				if (!job.Run()) {
					return false;
				}
				UnpackSoaToAoS(_impl->slotSoa[0], expectedJoints, _impl->targetPose);
				const auto comI = static_cast<std::size_t>(_impl->waistBridge.com);
				const auto hipsI = static_cast<std::size_t>(_impl->waistBridge.hips);
				Math::QuatMul(_impl->targetPose[comI].rot, _impl->targetPose[hipsI].rot, a_outRef);
				Math::QuatNormalize(a_outRef);
				return true;
			};
			const bool okStand = captureIdleHipsRef(_impl->combatBank.standIdle, _impl->combatBank.standIdleHipsActorRef);
			const bool okCrouch = captureIdleHipsRef(_impl->combatBank.crouchIdle, _impl->combatBank.crouchIdleHipsActorRef);
			if (okStand && !okCrouch) {
				std::memcpy(_impl->combatBank.crouchIdleHipsActorRef, _impl->combatBank.standIdleHipsActorRef, sizeof(_impl->combatBank.standIdleHipsActorRef));
			}
			_impl->combatBank.hasIdleHipsRef = okStand;
		}
	}

	bool LocomotionDriver::SelectPlayerPacks(const FrameContext& ctx, bool combat, std::string_view surface)
	{
		PackState state;
		if (_impl->packs.HasSexOverrides() && ctx.player) {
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
		if (_impl->packs.NeedsEquipment()) {
			const auto primary = PackEquipment::Sample(ctx.nowSec, _impl->weaponTypes);
			state.weapon = primary.id;
			state.weaponType = primary.type;
		}
		state.surface = surface;
		const auto selected = _impl->packs.Select(state);
		auto& bank = combat ? _impl->combatBank : _impl->holsteredBank;
		const auto* next = combat ? selected.combat : selected.holstered;
		if (bank.variant == next) return false;
		for (auto& cursor : _impl->samplingCtxs) cursor.Invalidate();
		bank.variant = next;
		bank.BindGroundSelectors();
		if (combat) RefreshCombatIdle();
		REX::DEBUG("[Locomotion] Animation pack transition (bank={}, sex={}, suit={}, drawn={}, lowG={}, surface={}, primary={:08X}, type={})",
			combat ? "combat" : "holstered", static_cast<unsigned>(state.player), state.spacesuit, state.weaponDrawn,
			state.lowGravity ? int(*state.lowGravity) : -1, state.surface, state.weapon, kWeaponTypes[static_cast<unsigned>(state.weaponType)]);
		return true;
	}

	void LocomotionDriver::SetEnabled(bool a_enabled) noexcept
	{
		_impl->enabled.store(a_enabled, std::memory_order_relaxed);
	}

	bool LocomotionDriver::IsEnabled() const noexcept
	{
		return _impl->enabled.load(std::memory_order_relaxed);
	}

	bool LocomotionDriver::IsLoaded() const noexcept
	{
		return _impl->loaded.load(std::memory_order_acquire);
	}

	void LocomotionDriver::OnWorldReset()
	{
		std::scoped_lock l{ _impl->lock };
		auto& dirCtrl = Movement::DirectionalController::GetSingleton();
		dirCtrl.SetSmoothMoverAllowed(false);
		dirCtrl.SetCombatSmoothMoverAllowed(false);
		dirCtrl.SetNativeMovementOverride(false);
		dirCtrl.SetPowerTargetAimActive(false);
		PackEquipment::Reset();
		_impl->binding.Invalidate();
		_impl->trajectory.Reset();
		_impl->stopRotation = {};
		_impl->wall.Reset();
#if defined(OSF_PRIVATE_WALL)
		_impl->wallReach.Reset();
		_impl->wallStep.Reset();
#endif
		_impl->turnPhase.Reset();
		_impl->blendStack.Reset();
		_impl->inertializer.Reset();
		_impl->stackInertializer.Reset();
		_impl->upperBodyRelease.Reset();
		_impl->offsetRoot.Reset();
		_impl->leanAndLook.Reset();
		_impl->groundedDynamics.Reset();
		_impl->aerialDynamics.Reset();
		_impl->armClearance.Reset();
		_impl->footLock.Reset();
		_impl->hasPrevGroundedSpeed = false;
		_impl->smoothedForwardDecelMps2 = 0.0f;
		_impl->combatCrouchLiftAlpha = 0.0f;
		_impl->footstepCtrl.Reset();
		_impl->holsteredBank.airborne.Reset();
		_impl->combatBank.airborne.Reset();
		_impl->idleBreak.Reset();
		_impl->mode = DriveMode::kInactive;
		_impl->activeBankMode = BankMode::kNone;
		_impl->releaseBankMode = BankMode::kNone;
		_impl->lastStampedUpperBody = true;
		_impl->lastStampedHeadNeck = true;
		_impl->currentClip = -1;
		_impl->localTimeSec = 0.0f;
		_impl->playRate = 1.0f;
		_impl->lastFrameSec = -1.0;
		_impl->lastSearchSec = -1.0;
		_impl->lastSwitchSec = -1.0;
		_impl->lastInputChangeNs = 0;
		_impl->dtSmoother.Reset();
		_impl->zeroInputSinceSec = -1.0;
		_impl->stopDebouncePending = false;
		_impl->prevEffectiveSprint = false;
		_impl->prevWalkMode = false;
		_impl->prevIsSneaking = false;
		_impl->prevSustainedCut90 = false;
		_impl->prevEffectiveReversal = false;
		_impl->prevStrafeReversal = false;
		_impl->prevStrafeCut90 = false;
		_impl->prevIsMoving = false;
		_impl->standTurnStalled = false;
		_impl->combatTurnGate.Reset();
		_impl->slopeEstimator.Reset();
		_impl->hasPrevLiveFk = false;
		_impl->hasPoseHistory = false;
		_impl->wasActiveLastFrame = false;
		_impl->failedRig = {};
		_impl->rigIncompatible = false;
		_impl->interactionGuard.Reset();
		_impl->curInteractYield = {};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		_impl->loggedCombatEntry = false;
		_impl->yieldLogCount = 0;
		_impl->stanceLogCount = 0;
		_impl->airborneLogCount = 0;
		_impl->prevLoggedAirPhase = AirbornePhase::kGrounded;
		_impl->rebindLogCount = 0;
		_impl->loggedIdleDiag = false;
		_impl->loggedRunDiag = false;
		_impl->loggedTerrainDiag = false;
#endif
		_impl->lastGroundNormalWorld = { 0.0f, 0.0f, 1.0f };
		_impl->hasLastGroundNormal = false;
		_impl->footRayCache[0].valid = false;
		_impl->footRayCache[1].valid = false;
		_impl->heightScaleComputed = false;
		_impl->liveHeightScale = 1.0f;
		_impl->externalHandbackPose.clear();
		_impl->externalHandbackSec = -1.0;
		_impl->hasExternalHandbackPose = false;
		_impl->hasExternalHandbackFeet = false;
	}

	void LocomotionDriver::CaptureExternalHandbackPose(RE::BGSModelNode* a_modelNode, double a_nowSec, float a_dt) noexcept
	{
		std::scoped_lock l{ _impl->lock };
		if (!_impl->loaded.load(std::memory_order_relaxed) || !_impl->holsteredBank.loaded ||
		    _impl->mode != DriveMode::kInactive || !a_modelNode ||
		    !_impl->EnsureBound(a_modelNode, /*a_allowIncompatibleNotice=*/false)) {
			return;
		}
		const float* localBuf = reinterpret_cast<const float*>(a_modelNode->rig->local->data);
		_impl->CaptureExternalHandbackSnapshot(localBuf, a_nowSec, a_dt);
	}

	bool LocomotionDriver::RestampCachedPose(RE::BGSModelNode* a_modelNode,
		const OSFLocomotionBlackboardV1& a_replay) noexcept
	{
		std::scoped_lock l{ _impl->lock };
		if (_impl->mode == DriveMode::kInactive || !a_modelNode || !a_modelNode->rig ||
		    !a_modelNode->rig->local || !a_modelNode->rig->local->data ||
		    !_impl->binding.MatchesSkeleton(a_modelNode) || _impl->binding.nodeCount != a_modelNode->nodes.size()) {
			return false;
		}
		auto* localBuf = reinterpret_cast<float*>(a_modelNode->rig->local->data);
		return _impl->StampDisplayedPose(a_modelNode, localBuf, _impl->lastStampedUpperBody,
			_impl->lastStampedHeadNeck, &a_replay);
	}

	DriverStatus LocomotionDriver::PreComposeUpdate(RE::BGSModelNode* a_modelNode, const FrameContext& a_rawCtx)
	{
		auto a_ctx = a_rawCtx;  // Matching may project intent along a wall. Leave input and the movement filter untouched.
		DriverStatus status{};
		Audio::FootstepKind pendingFootstep = Audio::FootstepKind::kNone;
		{
			std::scoped_lock l{ _impl->lock };
			status.loaded = _impl->loaded.load(std::memory_order_relaxed);
			status.enabled = _impl->enabled.load(std::memory_order_relaxed);
			status.visualHeadingRad = a_ctx.headingRad;
			const bool allowRigWarn = !a_ctx.isFirstPerson && (a_ctx.cameraState == RE::CameraState::kThirdPerson);
			if (!status.loaded || !a_modelNode || !_impl->EnsureBound(a_modelNode, allowRigWarn)) {
				_impl->wall.Reset();
#if defined(OSF_PRIVATE_WALL)
				_impl->wallReach.Reset();
				_impl->wallStep.Reset();
#endif
				status.yieldReason = !status.loaded ? "dbUnloaded" : "incompatibleRig";
				auto& dirCtrl = Movement::DirectionalController::GetSingleton();
				dirCtrl.SetRigCompatible(!_impl->rigIncompatible);
				dirCtrl.SetSmoothMoverAllowed(false);
				dirCtrl.SetCombatSmoothMoverAllowed(false);
				dirCtrl.SetNativeMovementOverride(false);
				dirCtrl.SetPowerTargetAimActive(false);
				dirCtrl.SetLoweredWeapon360Blocked(false);
				dirCtrl.SetInteractionFacingBlocked(false);
				Audio::FootstepAudioBridge::GetSingleton().SetLocomotionActive(false);
				return status;
			}
			Movement::DirectionalController::GetSingleton().SetRigCompatible(true);

			float* localBuf = reinterpret_cast<float*>(a_modelNode->rig->local->data);
			auto& dirCtrl = Movement::DirectionalController::GetSingleton();
			const auto& authMotion = a_ctx.motion;

			float clampedDt = 1.0f / 60.0f;
			_impl->AdvanceClockAndZHistory(a_ctx, clampedDt, authMotion.hasSimDt, authMotion.simDt);
			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(_impl->cachedFeelVersion, _impl->cachedFeel);
			const auto& feelCfg = _impl->cachedFeel;

			const auto interactYield = _impl->interactionGuard.Update({
				.nowSec = a_ctx.nowSec,
				.animObjActive = a_ctx.animObjActive,
				.powerCastActive = a_ctx.isPowerCasting,
				.furnitureExit = a_ctx.isFurnitureExit,
				.pairedAnim = a_ctx.isPairedAnim,
				.staggered = a_ctx.isStaggered,
				.bleedingOut = a_ctx.isBleedingOut,
				.holdSec = 0.20,
				.powerCastHoldSec = 0.12,
			});
			_impl->curInteractYield = interactYield;

			const float rawMoveMag = Math::FastHypot(a_ctx.input.moveX, a_ctx.input.moveY);
			const bool rawHasMoveInput = Movement::HasActiveMoveInput(rawMoveMag);
			const bool stationaryAnimObj = interactYield.animObjHeld &&
			                               !rawHasMoveInput &&
			                               (_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			// Player_Melee.agx (holstered) plays CastSelf/CastTarget full-body when Standing and
			// UpperBody_BoneWeights-masked when moving. Yield full-body when holstered & stationary
			// (covers full-body cast stances & Moon Form), while keeping combat lower-body legs steady
			// when weapon-drawn (where GunActions/MeleeActions always layer casts on the upper body).
			const bool stationaryPowerCast = (a_ctx.weaponState == 0) &&
			                                 interactYield.powerCastHeld &&
			                                 !rawHasMoveInput &&
			                                 (_impl->trajectory.SmoothedSpeedXY() < 0.25f);
			const bool leaseYieldMovement = (a_ctx.externalLeaseMask & kOSFLease_YieldMovement) != 0u;
			const bool leaseYieldFullBody = (a_ctx.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
			const bool leaseYieldAirborne = (a_ctx.externalLeaseMask & kOSFLease_YieldAirbornePose) != 0u;
			const bool baseCommon =
				status.enabled &&
				feelCfg.enableMotionMatching &&
				a_ctx.cameraState == RE::CameraState::kThirdPerson &&
				!a_ctx.isFirstPerson &&
				!a_ctx.isSittingOrSleeping && !a_ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!stationaryAnimObj &&
				!stationaryPowerCast &&
				!a_ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody;
			const bool wantsHolstered = baseCommon && (a_ctx.weaponState == 0) && !a_ctx.input.drawHeld;
			const bool loweredWeapon360Active = (a_ctx.weaponState != 0) && dirCtrl.IsLoweredWeapon360Active();
			const bool forceTargetStrafe = a_ctx.isPowerTargetAim && interactYield.powerCastHeld;
			BankMode targetBankMode = BankMode::kNone;
			if (baseCommon && a_ctx.weaponState != 0) {
				const auto weaponPolicy = Movement::ResolveWeaponDrawnMotionPolicy(
					feelCfg.enableCombatLocomotion,
					loweredWeapon360Active,
					forceTargetStrafe,
					_impl->holsteredBank.loaded,
					_impl->combatBank.loaded);
				if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kLowered360LowerBody) {
					targetBankMode = BankMode::kWeaponLowered360LowerBody;
				} else if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kCombatStrafeLowerBody) {
					targetBankMode = BankMode::kCombatLowerBody;
				}
			} else if (wantsHolstered) {
				const bool forceHolsteredTargetStrafe = forceTargetStrafe && _impl->combatBank.loaded;
				const auto holsteredPolicy = Movement::ResolveHolsteredMotionPolicy(
					dirCtrl.IsEnabled() && !forceHolsteredTargetStrafe,
					_impl->combatBank.loaded);
				if (holsteredPolicy == Movement::HolsteredMotionPolicy::kFree360FullBody) {
					targetBankMode = BankMode::kHolsteredFullBody;
				} else if (holsteredPolicy == Movement::HolsteredMotionPolicy::kCameraStrafeFullBody) {
					targetBankMode = BankMode::kHolsteredStrafeFullBody;
				}
			}
			const bool combatMode = IsStrafeBankMode(targetBankMode);
			const bool lowerBodyOnly = IsLowerBodyOnlyBankMode(targetBankMode);
			const DriveMode prevMode = _impl->mode;
			const bool prevStampedUpper = _impl->lastStampedUpperBody;

			// Only the advancing player pass can select a new table. Use the same
			// inertialized transition as a bank switch, keeping clock, trajectory,
			// rig binding, action holds and ownership intact.
			const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
			const bool packChanged = targetBankMode != BankMode::kNone && _impl->selectByState &&
				SelectPlayerPacks(a_ctx, combatMode, surface.context.View());
			if (targetBankMode != BankMode::kNone && (packChanged || targetBankMode != _impl->activeBankMode)) {
				if (_impl->mode == DriveMode::kActive &&
				    IsFullBodyBankMode(_impl->activeBankMode) &&
				    IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Drawing weapon while active in Full-Body: smoothly fade upper body into
					// Starfield's live draw pose over 120ms while inertializing lower body into the weapon bank.
					_impl->upperBodyRelease.Start(_impl->displayedPose, 0.12f);
					_impl->ResetTransientBankState(a_ctx.headingRad, a_ctx.capsulePos, /*a_resetUpperBodyRelease=*/false);
				} else if (_impl->mode == DriveMode::kActive &&
				           IsLowerBodyOnlyBankMode(_impl->activeBankMode) &&
				           IsFullBodyBankMode(targetBankMode)) {
					// Finished sheathing weapon: seed inertializer with exact composite on-screen pose
					// (live vanilla upper body + displayed lower body & waist) so holstered entry has 0 pop.
					_impl->CaptureLivePose(localBuf);
					for (std::uint16_t idx : _impl->binding.lowerAndWaistOzzIndices) {
						if (idx < _impl->livePose.size() && idx < _impl->displayedPose.size()) {
							_impl->livePose[idx] = _impl->displayedPose[idx];
						}
					}
					_impl->inertializer.SeedDisplayed(_impl->livePose);
					_impl->ResetTransientBankState(a_ctx.headingRad, a_ctx.capsulePos, /*a_resetUpperBodyRelease=*/true);
				} else if (_impl->mode == DriveMode::kActive &&
				           IsLowerBodyOnlyBankMode(_impl->activeBankMode) &&
				           IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Both banks leave the upper body to Starfield. Blend from the displayed legs and waist.
					_impl->inertializer.SeedDisplayed(_impl->displayedPose);
					_impl->ResetTransientBankState(a_ctx.headingRad, a_ctx.capsulePos, /*a_resetUpperBodyRelease=*/true);
				} else if (_impl->mode == DriveMode::kActive &&
				           IsFullBodyBankMode(_impl->activeBankMode) &&
				           IsFullBodyBankMode(targetBankMode)) {
					// Switching live between 360-deg full-body and camera-facing 8-way strafe full-body
					// (e.g. toggling 360 movement off OR entering/exiting holstered CastTarget aim-strafe):
					// preserve composite on-screen pose when upper body was yielded to vanilla (Cast/AnimObj).
					if (!prevStampedUpper) {
						_impl->CaptureLivePose(localBuf);
						for (std::uint16_t idx : _impl->binding.lowerAndWaistOzzIndices) {
							if (idx < _impl->livePose.size() && idx < _impl->displayedPose.size()) {
								_impl->livePose[idx] = _impl->displayedPose[idx];
							}
						}
						_impl->inertializer.SeedDisplayed(_impl->livePose);
					} else {
						_impl->inertializer.SeedDisplayed(_impl->displayedPose);
					}
					_impl->ResetTransientBankState(a_ctx.headingRad, a_ctx.capsulePos, /*a_resetUpperBodyRelease=*/true);
				} else if (_impl->mode == DriveMode::kReleasing &&
				           IsFullBodyBankMode(_impl->releaseBankMode) &&
				           IsLowerBodyOnlyBankMode(targetBankMode)) {
					// Player tapped R to draw: brief 1-2 frame drawHeld release into weaponState != 0.
					_impl->upperBodyRelease.Start(_impl->displayedPose, 0.10f);
					_impl->currentClip = -1;
				} else {
					_impl->upperBodyRelease.Reset();
					_impl->currentClip = -1;
				}
				_impl->activeBankMode = targetBankMode;
				_impl->hasPoseHistory = false;
				_impl->lastSearchSec = -1.0;
				_impl->lastSwitchSec = -1.0;
				_impl->prevStrafeReversal = false;
				_impl->prevStrafeCut90 = false;
				_impl->standTurnStalled = false;
				_impl->combatTurnGate.SyncHeading(a_ctx.headingRad);
			}

			// Start smooth upper-body transitions BEFORE SelectAndSampleClips overwrites displayedPose:
			//   - Entering Starborn Power cast / AnimObj upper-body yield while active in full-body -> 90ms fade out.
			//   - Exiting upper-body yield back into full-body while staying active -> 160ms fade back in.
			if (targetBankMode != BankMode::kNone && !lowerBodyOnly && prevMode == DriveMode::kActive) {
				const bool leaseYieldUpperNow = (a_ctx.externalLeaseMask & kOSFLease_YieldUpperBody) != 0u;
				const bool vanillaUpperYieldNow = interactYield.animObjHeld || interactYield.powerCastHeld;
				const bool wantsUpperYieldNow = leaseYieldUpperNow || vanillaUpperYieldNow;
				if (!leaseYieldUpperNow && vanillaUpperYieldNow && prevStampedUpper && !_impl->upperBodyRelease.IsReleasing()) {
					_impl->upperBodyRelease.Start(_impl->displayedPose, 0.09f);
				} else if (!wantsUpperYieldNow && !prevStampedUpper && !_impl->upperBodyRelease.IsReacquiring()) {
					_impl->CaptureLivePose(localBuf);
					_impl->upperBodyRelease.StartReacquire(_impl->livePose, 0.16f);
				}
			}

			auto& activeBank = _impl->ActiveBank();
			const bool extDriveActive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active;
			const bool allowWall = targetBankMode == BankMode::kHolsteredFullBody &&
				a_ctx.terrainProbeAllowed && a_ctx.player && authMotion.hasVelocity &&
				!leaseYieldMovement && !leaseYieldAirborne && !extDriveActive &&
				!(a_ctx.externalLeaseMask & (kOSFLease_YieldUpperBody | kOSFLease_PreserveTeleportVel)) &&
				!interactYield.animObjHeld && !interactYield.powerCastHeld &&
				!a_ctx.isSneaking && !a_ctx.input.jumpHeld && !a_ctx.input.activateHeld &&
				!activeBank.airborne.IsAirborneOrLanding() && !a_ctx.inJumpState && !a_ctx.isInAir &&
				(!a_ctx.hasSyncJumpState || a_ctx.syncJumpState == 0) &&
				(!a_ctx.hasIsTouchingGround || a_ctx.isTouchingGround) &&
				!a_ctx.isLandingGraph && !a_ctx.isMantling && !a_ctx.isZeroG && !a_ctx.isSwimming &&
				!a_ctx.isClimbingLadder && !a_ctx.isInCover && !a_ctx.isSliding &&
				!a_ctx.isGravDashing && !a_ctx.isExternalGlide;
			const auto& pos = a_ctx.capsulePos;
			_impl->wall.Update(allowWall, a_ctx.nowSec, clampedDt, pos.x, pos.y, pos.z, a_ctx.cameraYawRad,
				a_ctx.input.moveX, a_ctx.input.moveY, a_ctx.motion.velX, a_ctx.motion.velY,
				[&](float ux, float uy, float reach, float height) noexcept -> WallHit {
					void* world = StarfieldTerrainProbe::ResolvePhysicsWorld(a_ctx.player);
					if (!world) return {};
					const RigMath::Vec3 start{ pos.x, pos.y, pos.z + height };
					const RigMath::Vec3 end{ pos.x + ux * reach, pos.y + uy * reach, start.z };
					const auto hit = StarfieldTerrainProbe::CastWorldRay(a_ctx.player, world, start, end);
					if (!hit.valid) return {};
					const auto& n = hit.normalWorld;
					const auto contact = dirCtrl.ReadPlayerHavokContact();
					const bool touching = contact.valid && contact.wallContact &&
						contact.wallNormal[0] * n.x + contact.wallNormal[1] * n.y > 0.75f;
					return { hit.distanceM, n.x, n.y, n.z, contact.capsuleRadiusM, touching };
				});

#if defined(OSF_PRIVATE_WALL)
			if (!allowWall) { _impl->wallReach.Reset(); _impl->wallStep.Reset(); }
#endif
			const bool blocked = _impl->wall.Blocked();
			const float matchMoveMag = blocked ? Math::FastHypot(a_ctx.input.moveX, a_ctx.input.moveY) : rawMoveMag;
			const bool inReversalPivot = !combatMode && !blocked && dirCtrl.InReversalPivot();
			const float committedTurnSign = !combatMode && !blocked ? dirCtrl.CommittedTurnSign() : 0.0f;
			const float activeTurnSign = !combatMode && !blocked ? dirCtrl.ActiveTurnSign() : 0.0f;
			const bool walkMode = dirCtrl.IsWalkMode();
			const float liveSpeedScale = dirCtrl.LiveSpeedScale();
			const float desiredPhysSpeed = blocked ? Math::FastHypot(authMotion.velX, authMotion.velY) : dirCtrl.DesiredTargetSpeedMps();
			// A held sprint may have been denied by the native walk cap. Match the resolved gait.
			const bool effectiveSprint = !a_ctx.isSneaking && Movement::HasActiveMoveInput(matchMoveMag) && !walkMode &&
			                             (a_ctx.isSprinting || (!combatMode && dirCtrl.IsSprinting()));
			const bool likelyStationaryCombat = combatMode && (_impl->mode == DriveMode::kActive) &&
			                                    !rawHasMoveInput &&
			                                    (_impl->trajectory.SmoothedSpeedXY() < 0.30f);
			const float combatPreOffsetCw = (combatMode && _impl->mode == DriveMode::kActive)
				? (likelyStationaryCombat
					? _impl->offsetRoot.AbsorbedYawOffsetCw(a_ctx.headingRad)
					: _impl->offsetRoot.VisualYawOffsetCw())
				: 0.0f;
			const float preVisualHeading = (_impl->mode == DriveMode::kActive)
				? (combatMode
					? Math::Wrap2Pi(a_ctx.headingRad + combatPreOffsetCw)
					: _impl->offsetRoot.VisualWorldHeading(a_ctx.headingRad))
				: a_ctx.headingRad;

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
					// Always feed live cameraYawRad so TrajectoryPredictor::_smoothedCamYawRateCw stays
					// continuous (zero artificial velocity spike when combatTurnGate opens on frame 1 of a
					// lowered-weapon turn or when leaving free-orbit); suppression zeroes turnInPlaceDeltaCw.
					_impl->trajectory.UpdateHistoryStrafe(
						a_ctx.nowSec, a_ctx.capsulePos.x, a_ctx.capsulePos.y,
						a_ctx.headingRad, a_ctx.cameraYawRad, a_ctx.input.moveX, a_ctx.input.moveY,
						effectiveSprint, walkMode, query, trajCfg,
						a_ctx.isSneaking, a_ctx.hasNativeSpeed, a_ctx.nativeSpeed, combatPreOffsetCw,
						authMotion.hasVelocity, authMotion.velX, authMotion.velY, clampedDt);
				} else {
					_impl->trajectory.UpdateHistory(
						a_ctx.nowSec, a_ctx.capsulePos.x, a_ctx.capsulePos.y,
						preVisualHeading, a_ctx.cameraYawRad, a_ctx.input.moveX, a_ctx.input.moveY,
						effectiveSprint, walkMode, query, trajCfg,
						inReversalPivot, a_ctx.isSneaking, committedTurnSign,
						authMotion.hasVelocity, authMotion.velX, authMotion.velY,
						liveSpeedScale, desiredPhysSpeed, activeTurnSign, clampedDt,
						authMotion.hasMoverState && !blocked ? &authMotion.moverState : nullptr,
						static_cast<std::size_t>(_impl->currentClip) < activeDb.clips.size() ?
							&activeDb.clips[_impl->currentClip] : nullptr);
					CarryWalkSupport(query, _impl->footLock);
				}
			}
			dirCtrl.UpdateCapsuleVelocity(blocked ? a_rawCtx.motion.velX : _impl->trajectory.SmoothedVelX(),
				blocked ? a_rawCtx.motion.velY : _impl->trajectory.SmoothedVelY());

			// Gather current 3D actor-local foot positions for exact Lfoot/Rfoot pose matching against .mmdb.
			// Prefer real live PoseHistory (post-BlendStack + DeadBlending FK) over unblended primary clip rows.
			float liveLFoot[3]{ _impl->prevLiveLFoot.x, _impl->prevLiveLFoot.y, _impl->prevLiveLFoot.z };
			float liveRFoot[3]{ _impl->prevLiveRFoot.x, _impl->prevLiveRFoot.y, _impl->prevLiveRFoot.z };
			bool  hasLiveFeet3D = _impl->hasPrevLiveFk;
			if (_impl->mode == DriveMode::kActive && _impl->hasPoseHistory) {
				liveLFoot[0] = _impl->poseHistLFoot.x; liveLFoot[1] = _impl->poseHistLFoot.y; liveLFoot[2] = _impl->poseHistLFoot.z;
				liveRFoot[0] = _impl->poseHistRFoot.x; liveRFoot[1] = _impl->poseHistRFoot.y; liveRFoot[2] = _impl->poseHistRFoot.z;
				hasLiveFeet3D = true;
			} else if (_impl->mode == DriveMode::kActive &&
			           _impl->currentClip >= 0 &&
			           static_cast<std::size_t>(_impl->currentClip) < activeDb.clips.size()) {
				const auto& curC = activeDb.clips[static_cast<std::size_t>(_impl->currentClip)];
				float sampleT = _impl->localTimeSec + clampedDt * _impl->playRate;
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
			airIn.nowSec = a_ctx.nowSec;
			airIn.dt = clampedDt;
			airIn.capsuleZ = a_ctx.capsulePos.z;
			airIn.actualSpeedXY = query.actualSpeedXY;
			airIn.desiredSpeedXY = query.desiredSpeedXY;
			if (targetBankMode == BankMode::kHolsteredFullBody && !a_ctx.isSneaking &&
			    !extDriveActive && !leaseYieldMovement && !leaseYieldAirborne && !leaseYieldFullBody) {
				airIn.travel.enabled = true;
				airIn.travel.visualHeading = preVisualHeading;
				airIn.travel.velX = _impl->trajectory.SmoothedVelX();
				airIn.travel.velY = _impl->trajectory.SmoothedVelY();
				airIn.travel.cameraYaw = a_ctx.cameraYawRad;
				airIn.travel.moveX = a_ctx.input.moveX;
				airIn.travel.moveY = a_ctx.input.moveY;
			}
			airIn.hasMoveIntent = query.isMoving;
			airIn.walkMode = combatMode ? query.walkMode : walkMode;
			airIn.sprintHeld = combatMode ? query.sprintHeld : effectiveSprint;
			airIn.isSneaking = a_ctx.isSneaking;
			airIn.jumpPressed = a_ctx.input.jumpHeld;
			airIn.inReversal = combatMode ? query.strafeReversal : (inReversalPivot || query.inReversal);
			airIn.enteringFromYield = (_impl->mode != DriveMode::kActive);
			airIn.inJumpState = a_ctx.inJumpState;
			airIn.hasSyncJumpState = a_ctx.hasSyncJumpState;
			airIn.syncJumpState = a_ctx.syncJumpState;
			airIn.hasIsTouchingGround = a_ctx.hasIsTouchingGround;
			airIn.isTouchingGround = a_ctx.isTouchingGround;
			airIn.isInAir = a_ctx.isInAir;
			airIn.isLandingGraph = a_ctx.isLandingGraph;
			airIn.hasGravityScale = a_ctx.hasGravityScale;
			airIn.nativeGravityScale = a_ctx.nativeGravityScale;
			airIn.isMantling = a_ctx.isMantling;
			airIn.isZeroG = a_ctx.isZeroG;
			airIn.isSwimming = a_ctx.isSwimming;
			airIn.isClimbingLadder = a_ctx.isClimbingLadder;
			airIn.isInCover = a_ctx.isInCover;
			airIn.isSliding = a_ctx.isSliding;
			airIn.isGravDashing = a_ctx.isGravDashing;
			airIn.isExternalGlide = a_ctx.isExternalGlide;
			airIn.externalYieldAirborne = leaseYieldAirborne || leaseYieldFullBody;
			airIn.liveLFootY = liveLFoot[1];
			airIn.liveRFootY = liveRFoot[1];
			airIn.hasLiveFeet3D = hasLiveFeet3D;
			std::memcpy(airIn.liveLFootLocal, liveLFoot, sizeof(liveLFoot));
			std::memcpy(airIn.liveRFootLocal, liveRFoot, sizeof(liveRFoot));

			// Cast single downward ground-distance ray when airborne or during early landing settle.
			const bool probeAirGround =
				activeBank.airborne.IsAirborneOrLanding() || a_ctx.inJumpState || a_ctx.isInAir ||
				(a_ctx.hasSyncJumpState && a_ctx.syncJumpState != 0);
			if (probeAirGround) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneGroundRay);
				airIn.hasGroundDistance = _impl->ProbeAirborneGroundDistance(
					a_ctx, airIn.groundDistanceM, airIn.groundPenetrationM);
			}

			const float projLocalTime = _impl->localTimeSec + clampedDt * _impl->playRate;
			AirborneStepResult airStep{};
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kDriverAirborneUpdate);
				airStep = activeBank.airborne.Update(
					activeDb, airIn, _impl->currentClip, projLocalTime);
			}

			const std::int8_t rawSlopeState = _impl->UpdateSlopeGrade(a_ctx, clampedDt, airStep.isAirbornePose || airStep.isLandingPose);
			query.slopeState = combatMode ? 0 : rawSlopeState;

			const bool wantsActive = (targetBankMode != BankMode::kNone) && !airStep.shouldYieldToVanilla;
			const bool holsteredSmoothActive =
				wantsActive &&
				(targetBankMode == BankMode::kHolsteredFullBody ||
				 targetBankMode == BankMode::kWeaponLowered360LowerBody ||
				 (targetBankMode == BankMode::kHolsteredStrafeFullBody && dirCtrl.IsEnabled()));
			const bool combatSmoothActive =
				wantsActive && !holsteredSmoothActive && combatMode;
			const bool externalMoveYield = leaseYieldMovement || extDriveActive || a_ctx.isGravDashing || a_ctx.isExternalGlide;

			// Populate authoritative blackboard telemetry regardless of active/yielded state.
			status.smoothedVelX = _impl->trajectory.SmoothedVelX();
			status.smoothedVelY = _impl->trajectory.SmoothedVelY();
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
			if (_impl->hasLastGroundNormal) {
				status.groundNormal[0] = _impl->lastGroundNormalWorld.x;
				status.groundNormal[1] = _impl->lastGroundNormalWorld.y;
				status.groundNormal[2] = _impl->lastGroundNormalWorld.z;
			}
			if (a_ctx.isSneaking) {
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

			dirCtrl.SetSneaking(a_ctx.isSneaking);
			// Note: when MotionMatching is OFF while 360° directional is ON (3-way A/B test mode:
			// "360° + vanilla anim"), SmoothMover yields so vanilla root-motion plays cleanly along
			// 360° heading, while real native overrides (airborne/mantle/slide/cover/bleedout/sit)
			// still yield 360° redirection cleanly.
			const bool realNativeOverride =
				airStep.isAirbornePose ||
				airStep.shouldYieldToVanilla ||
				externalMoveYield ||
				a_ctx.isSittingOrSleeping || a_ctx.isScannerOpen ||
				interactYield.fullBodyActionHeld ||
				stationaryAnimObj ||
				stationaryPowerCast ||
				a_ctx.osfBlocksLocomotion ||
				leaseYieldFullBody;
			const bool allowPowerTargetAim =
				(a_ctx.weaponState == 0) &&
				!a_ctx.isFirstPerson &&
				a_ctx.cameraState == RE::CameraState::kThirdPerson &&
				!a_ctx.isSittingOrSleeping && !a_ctx.isScannerOpen &&
				!interactYield.fullBodyActionHeld &&
				!a_ctx.osfBlocksLocomotion &&
				!leaseYieldFullBody &&
				!externalMoveYield &&
				!airStep.isAirbornePose &&
				!airStep.shouldYieldToVanilla &&
				a_ctx.isPowerTargetAim &&
				interactYield.powerCastHeld;
			const bool isBoostOrGlide =
				(a_ctx.hasSyncJumpState && a_ctx.syncJumpState == 3) ||
				a_ctx.isExternalGlide ||
				airStep.yieldReason == AirborneYieldReason::kBoostPack ||
				airStep.yieldReason == AirborneYieldReason::kModdedJetpack ||
				airStep.yieldReason == AirborneYieldReason::kExternalGlide;
			const bool blockLowered360Special =
				a_ctx.isInCover || a_ctx.isSliding || a_ctx.isZeroG || a_ctx.isSwimming ||
				a_ctx.isClimbingLadder || a_ctx.isMantling || a_ctx.isGravDashing ||
				isBoostOrGlide || a_ctx.isFurnitureExit || a_ctx.isPairedAnim ||
				a_ctx.isStaggered || a_ctx.isBleedingOut || interactYield.fullBodyActionHeld;
			dirCtrl.SetInteractionFacingBlocked(interactYield.fullBodyActionHeld || stationaryAnimObj ||
				(stationaryPowerCast && !allowPowerTargetAim) || a_ctx.isInCover || a_ctx.isSliding ||
				a_ctx.isMantling || a_ctx.isClimbingLadder);
			dirCtrl.SetLoweredWeapon360Blocked(blockLowered360Special);
			dirCtrl.SetPowerTargetAimActive(allowPowerTargetAim);
			dirCtrl.SetNativeMovementOverride(realNativeOverride);
			// Pre-authorize the paired weapon-drawn SmoothMover mode while grounded so Frame-0 transitions
			// between Weapon-Lowered Free-360° and 8-Way Combat Strafe carry velocity with zero 1-frame gap.
			const bool allow360Smooth =
				(holsteredSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kCombatLowerBody && _impl->holsteredBank.loaded)) &&
				!airStep.isAirbornePose && !externalMoveYield;
			const bool allowCombatSmooth =
				(combatSmoothActive ||
				 (wantsActive && targetBankMode == BankMode::kWeaponLowered360LowerBody && _impl->combatBank.loaded)) &&
				!airStep.isAirbornePose && !externalMoveYield;
			dirCtrl.SetSmoothMoverAllowed(allow360Smooth);
			dirCtrl.SetCombatSmoothMoverAllowed(allowCombatSmooth);
			if (blocked || !allow360Smooth || combatMode || realNativeOverride || blockLowered360Special ||
			    allowPowerTargetAim || airStep.ownsPose || !activeDb.hasDirectionalStops) {
				query.stopFacing = {};
				_impl->stopRotation = {};
			}

			if (!wantsActive) {
				_impl->HandleYieldAndRelease(a_modelNode, localBuf, a_ctx, clampedDt, airStep, query, status);
				status.bankMode = ToPublicBankMode(_impl->activeBankMode);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				status.lowerOwner = _impl->ActiveLowerOwnerName();
				status.upperOwner = _impl->ActiveUpperOwnerName(a_ctx, IsLowerBodyOnlyBankMode(_impl->releaseBankMode));
#endif
			} else {
				Impl::SampledFrame sampled{};
				if (_impl->SelectAndSampleClips(
						a_modelNode, localBuf, a_ctx, clampedDt, matchMoveMag,
						effectiveSprint, walkMode, inReversalPivot, preVisualHeading,
						combatMode, lowerBodyOnly, feelCfg, airStep, query, sampled)) {
					pendingFootstep = _impl->ApplyPoseWarpingAndIK(
						a_modelNode, localBuf, a_ctx, clampedDt, combatMode, lowerBodyOnly, feelCfg, airStep, airIn.groundPenetrationM, query, sampled);

					status.active = true;
					const auto* primary = _impl->blendStack.PrimarySlot();
					status.clipIndex = static_cast<std::int16_t>(primary ? primary->poseIndex : _impl->currentClip);
					status.localTimeSec = _impl->localTimeSec;
					status.localFrame = _impl->localTimeSec * activeDb.clips[static_cast<std::size_t>(_impl->currentClip)].fps;
					status.playRate = _impl->playRate;
					status.bankMode = ToPublicBankMode(_impl->activeBankMode);
					status.visualHeadingRad = _impl->offsetRoot.VisualWorldHeading(a_ctx.headingRad);
#if OSF_LOCOMOTION_DEV_TELEMETRY
					status.lowerOwner = _impl->ActiveLowerOwnerName();
					status.upperOwner = _impl->ActiveUpperOwnerName(a_ctx, lowerBodyOnly);
					status.yieldReason = "none";
					status.secondary = _impl->secondaryDbg;
#if defined(OSF_PRIVATE_WALL)
					status.secondary.wallStudy[26] = _impl->wall.Braking() ? 1.f : 0.f;
					status.secondary.wallStudy[27] = static_cast<float>(airStep.phase);
					status.secondary.wallStudy[28] = preVisualHeading;
					status.secondary.wallStudy[29] = airIn.travel.velX;
					status.secondary.wallStudy[30] = airIn.travel.velY;
					status.secondary.wallStudy[31] = status.visualHeadingRad;
#endif
#endif
				}
			}
		}

		// Dispatch native BGSFootstepManager outside _impl->lock so our
		// mutex is never held across Starfield systems.
		if (pendingFootstep != Audio::FootstepKind::kNone && a_ctx.player) {
			Audio::FootstepAudioBridge::GetSingleton().EmitFootstep(a_ctx.player, pendingFootstep);
		}
		return status;
	}
}
