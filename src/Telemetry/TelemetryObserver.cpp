#include "Telemetry/TelemetryObserver.h"
#include "State/EngineBindings.h"

#include "API/CharacterBus.h"
#include "API/ComposeCallbacks.h"
#include "Animation/LocomotionDriver.h"
#include "Animation/PoseWarping.h"
#include "Audio/FootstepAudioBridge.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "Movement/DirectionalMath.h"
#include "RE/P/ThirdPersonState.h"
#include "State/ActorState.h"
#include "State/InterOp.h"
#include "Telemetry/GraphVarCache.h"
#if OSF_LOCOMOTION_DEV_TELEMETRY
#	include "Telemetry/RecentCapture.h"
#	include <memory>
#endif
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RigMath.h"
#include "Telemetry/RuntimeProfiler.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#if OSF_LOCOMOTION_DEV_TELEMETRY
#include <ShlObj.h>
#ifdef ERROR
#undef ERROR
#endif
#include <ctime>
#endif

namespace OSF::Locomotion::Telemetry
{
	namespace
	{
		Compose::Callbacks g_compose{ [](std::size_t index, const char* phase) noexcept {
			static std::atomic_uint32_t failures{};
			if (failures.fetch_add(1, std::memory_order_relaxed) < 8) {
				REX::WARN("[Compose] Subscriber #{} threw during {}-compose", index, phase);
			}
		} };
		bool g_hookInstalled = false;

		constexpr auto kBGSModelNodeVtbl = RE::VTABLE::BGSModelNode[0];
		constexpr std::ptrdiff_t kUpdateDataFrameStampOffset = 0x44;
		constexpr std::ptrdiff_t kModelNodeOwnerHandleOffset = 0x88;  // verified 1.16.244.0 @ 0x14064e7c7
#if OSF_LOCOMOTION_DEV_TELEMETRY
		constexpr std::size_t    kInitialRowReserve = 16384;
		// A full stress route exceeds 36,000 rows at 165 Hz. Keep the 16K
		// initial allocation and allow five minutes at up to 240 Hz.
		constexpr std::size_t    kMaxRecordedRows = 72000;
		constexpr std::size_t    kInitialBoneReserve = 4096;
		constexpr std::size_t    kMaxBoneFrames = 24000;    // ~6.5 min at 60 fps (~68 MB max while recording)
#endif

		constexpr REL::ID        kActorIsSneakingId{ 100547 };  // verified 1.16.244.0 RVA 0x18E7660 (Papyrus Actor.IsSneaking & SneakHandler)
		using ActorIsSneaking_t = bool (*)(RE::Actor*);

		std::atomic_bool                     g_rawLayoutSupported{ false };
		std::atomic<const RE::BGSModelNode*> g_cachedPlayerModelNode{ nullptr };
		std::atomic<std::uint32_t>           g_cachedPlayerOwnerHandle{ 0u };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic_bool                     g_recording{ false };
		std::atomic_bool                     g_historyEnabled{ false };
		std::atomic_bool                     g_savingRecent{ false };
		std::atomic_uint64_t                 g_captureWorld{ 0 };
		std::atomic<std::uint32_t>           g_selfHealLogCount{ 0u };
		std::atomic<std::uint32_t>           g_pendingReplayCount{ 0u };
#endif
		std::atomic<ActorIsSneaking_t>       g_nativeIsSneakingFn{ nullptr };
		std::atomic_bool                     g_cachedPlayerSneaking{ false };
		std::atomic_bool                     g_hasCachedPlayerSneaking{ false };

		struct SpacesuitProbeCache
		{
			std::mutex                          lock;
			std::atomic<const RE::BSFadeNode*>  fastRoot{ nullptr };
			std::atomic<const RE::BGSModelNode*> fastModel{ nullptr };
			std::atomic<std::uint32_t>          fastRigNodes{ 0 };
			std::atomic<std::uint16_t>          fastRootChildren{ 0 };
			std::atomic<std::uint64_t>          fastNextProbeNs{ 0 };
			std::atomic_bool                    fastValid{ false };
			std::atomic_bool                    fastWearing{ false };
			const RE::BSFadeNode*               rootNode = nullptr;
			const RE::BGSModelNode*             modelNode = nullptr;
			std::uint32_t                       rigNodeCount = 0;
			std::uint16_t                       rootChildCount = 0;
			std::uint64_t                       lastProbeNs = 0;
			bool                                hasResult = false;
			bool                                wearingSpacesuit = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::uint32_t                       logCount = 0;
			std::string                         lastMatchedName;
#endif
		};
		SpacesuitProbeCache g_spacesuitProbe;

#if OSF_LOCOMOTION_DEV_TELEMETRY
		struct BoneCache
		{
			const RE::BGSModelNode*      modelNode = nullptr;
			const RE::BGSModelNode::Rig* rig = nullptr;
			const void*                  localData = nullptr;
			std::uint32_t                nodeCount = 0;
			std::uint16_t                rigBoneCount = 0;
			std::uint16_t                lFoot = UINT16_MAX;
			std::uint16_t                rFoot = UINT16_MAX;
			std::uint16_t                cHips = UINT16_MAX;
			std::array<std::uint16_t, kBoneTraceBoneCount> trackedRig{};
		};

		struct CaptureSession
		{
			std::mutex                      lock;
			BoneCache                       bones{};
			std::optional<RecentCapture>    history;
			std::vector<RigMath::TelemetryRow> rows;
			std::vector<BoneTraceFrame>     boneFrames;
			RigMath::FootSlipTracker        slipTracker{};
			std::uint64_t                   startNs = 0;
			std::uint64_t                   prevFrameNs = 0;
			bool                            hasPrev = false;
			RigMath::Vec3                   prevCapsulePos{};
			RigMath::Vec3                   prevLFootWorld{};
			RigMath::Vec3                   prevRFootWorld{};
		};

		CaptureSession g_session;
#endif

		std::uint64_t NowNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		bool IsPrimaryVtable(REL::ID id) noexcept
		{
			const auto  vtbl = REL::Relocation<std::uintptr_t>{ id }.address();
			if (!vtbl) return false;
			const auto* locator = *reinterpret_cast<const std::uint32_t* const*>(vtbl - sizeof(void*));
			return locator && locator[1] == 0;
		}

		bool VptrMatches(const void* obj, REL::ID vtableId) noexcept
		{
			if (!obj || vtableId.id() == 0) {
				return false;
			}
			const auto live = *reinterpret_cast<const std::uintptr_t*>(obj);
			const auto expected = REL::Relocation<std::uintptr_t>{ vtableId }.address();
			return live == expected;
		}

		bool NameIndicatesVisibleSpacesuit(std::string_view name) noexcept
		{
			if (name.empty()) {
				return false;
			}
			char lower[128];
			const std::size_t n = std::min(name.size(), sizeof(lower) - 1);
			for (std::size_t i = 0; i < n; ++i) {
				const char c = name[i];
				lower[i] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
			}
			lower[n] = '\0';
			const std::string_view sv(lower, n);

			constexpr std::string_view kTokens[] = {
				"spacesuit", "space_suit", "starborn", "boostpack",
				"jetpack", "backpack", "exosuit", "mechsuit",
				"pauldron", "suit_body", "suitbody", "mantis_body", "mark1_body",
				"pirateset", "ucmarine", "ssminer", "monster_costume",
			};
			for (const auto tok : kTokens) {
				if (sv.find(tok) != std::string_view::npos) {
					return true;
				}
			}
			return false;
		}

		// Inspects Starfield's live visible 3D scene graph (runtime-proven NiNode::children +
		// BGSModelNode::nodes) to detect whether a spacesuit is currently visibly rendered on the
		// player — automatically respecting Starfield's "Hide Spacesuit in Settlements" setting.
		bool ProbeVisibleSpacesuit(
			const RE::BSFadeNode*   rootNode,
			const RE::BGSModelNode* modelNode,
			std::uint64_t           nowNs) noexcept
		{
			if (!rootNode || !modelNode) {
				return false;
			}
			const std::uint32_t rigNodes = modelNode->nodes.size();
			const std::uint16_t rootChildren = rootNode->childrenSize;
			// Lock-free hot-path hit (~99% of frames): skip mutex completely when root/model/children & 500ms interval unchanged.
			// Ignore transient VFX/attachment rigNodes jitter (e.g. 320 <-> 323); periodic 500ms probes catch bone-only changes.
			if (g_spacesuitProbe.fastValid.load(std::memory_order_acquire) &&
				g_spacesuitProbe.fastRoot.load(std::memory_order_relaxed) == rootNode &&
				g_spacesuitProbe.fastModel.load(std::memory_order_relaxed) == modelNode &&
				g_spacesuitProbe.fastRootChildren.load(std::memory_order_relaxed) == rootChildren &&
				nowNs < g_spacesuitProbe.fastNextProbeNs.load(std::memory_order_relaxed)) {
				return g_spacesuitProbe.fastWearing.load(std::memory_order_relaxed);
			}

			std::scoped_lock l{ g_spacesuitProbe.lock };
			const bool structuralChange =
				!g_spacesuitProbe.hasResult ||
				g_spacesuitProbe.rootNode != rootNode ||
				g_spacesuitProbe.modelNode != modelNode ||
				g_spacesuitProbe.rootChildCount != rootChildren;
			const bool periodicDue = (nowNs >= g_spacesuitProbe.lastProbeNs + 500'000'000ull);
			if (!structuralChange && !periodicDue) {
				return g_spacesuitProbe.wearingSpacesuit;
			}

			bool detected = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::string matchedName;
			const char* matchedSrc = "-";
			std::string sampleChildren;
			std::uint32_t sampleCount = 0;
#endif

			// 1. Inspect non-culled visible 3D meshes attached under rootNode (NiTObjectArray proven ID 497983).
			const auto expectedArrVtbl = REL::Relocation<std::uintptr_t>{ RE::VTABLE::NiTObjectArray_NiPointer_NiAVObject__[0] }.address();
			const auto inspectNodeChildren = [&](const RE::NiNode* node, int depth, auto& self) -> void {
				if (!node || !node->children) return;
				if (reinterpret_cast<std::uintptr_t>(node->childrenVtbl) != expectedArrVtbl) return;
				if (node->childrenSize > node->childrenMaxSize || node->childrenSize > 512u) return;

				const std::uint16_t limit = std::min<std::uint16_t>(node->childrenSize, 128u);
				for (std::uint16_t i = 0; i < limit; ++i) {
					const auto* child = node->children[i];
					if (!child) continue;
					// Bit 0 of NiAVObject::flags = kAppCulled (hidden mesh).
					if ((child->flags & 1ull) != 0ull) continue;

					const bool isContainerNode =
						VptrMatches(child, RE::VTABLE::NiNode[0]) ||
						VptrMatches(child, RE::VTABLE::BSFadeNode[0]);
					const char* rawName = child->name.c_str();
					if (rawName && rawName[0] != '\0') {
#if OSF_LOCOMOTION_DEV_TELEMETRY
						if (depth == 0 && sampleCount < 14u) {
							if (!sampleChildren.empty()) sampleChildren += ", ";
							sampleChildren += rawName;
							++sampleCount;
						}
#endif
						// Match only visible leaf geometry (BSGeometry), never container NiNodes:
						// unequipping Starborn armor leaves an empty 'Starborn_Cape_Cloth' NiNode under rootNode.
						if (!detected && !isContainerNode && NameIndicatesVisibleSpacesuit(rawName)) {
							detected = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
							matchedName = rawName;
							matchedSrc = (depth == 0) ? "root" : "child";
#endif
						}
					}

					if (!detected && depth < 2 && isContainerNode) {
						self(static_cast<const RE::NiNode*>(child), depth + 1, self);
					}
				}
			};
			inspectNodeChildren(rootNode, 0, inspectNodeChildren);

			// Note: Do NOT scan BGSModelNode::nodes skeleton bones — Starfield's base human skeleton
			// permanently contains 'C_BackPack' even when naked or wearing civilian clothes.

#if OSF_LOCOMOTION_DEV_TELEMETRY
			const bool stateChanged =
				!g_spacesuitProbe.hasResult ||
				(detected != g_spacesuitProbe.wearingSpacesuit) ||
				(matchedName != g_spacesuitProbe.lastMatchedName);
#endif
			g_spacesuitProbe.rootNode = rootNode;
			g_spacesuitProbe.modelNode = modelNode;
			g_spacesuitProbe.rigNodeCount = rigNodes;
			g_spacesuitProbe.rootChildCount = rootChildren;
			g_spacesuitProbe.lastProbeNs = nowNs;
			g_spacesuitProbe.hasResult = true;
			g_spacesuitProbe.wearingSpacesuit = detected;
			g_spacesuitProbe.fastRoot.store(rootNode, std::memory_order_relaxed);
			g_spacesuitProbe.fastModel.store(modelNode, std::memory_order_relaxed);
			g_spacesuitProbe.fastRigNodes.store(rigNodes, std::memory_order_relaxed);
			g_spacesuitProbe.fastRootChildren.store(rootChildren, std::memory_order_relaxed);
			g_spacesuitProbe.fastNextProbeNs.store(nowNs + 500'000'000ull, std::memory_order_relaxed);
			g_spacesuitProbe.fastWearing.store(detected, std::memory_order_relaxed);
			g_spacesuitProbe.fastValid.store(true, std::memory_order_release);

#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (stateChanged && g_spacesuitProbe.logCount < 256u) {
				++g_spacesuitProbe.logCount;
				g_spacesuitProbe.lastMatchedName = matchedName;
				REX::INFO("[Outfit] Visible spacesuit={} (src={}, hit='{}', rootChildren={}, rigNodes={}, sample=[{}])",
					detected ? "YES" : "NO",
					matchedSrc,
					matchedName.empty() ? "-" : matchedName,
					rootChildren,
					rigNodes,
					sampleChildren);
			}
#endif
			return detected;
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::filesystem::path ResolveCaptureDirectory()
		{
			PWSTR docsPath = nullptr;
			std::filesystem::path dir;
			if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &docsPath)) && docsPath) {
				dir = std::filesystem::path(docsPath) / "My Games" / "Starfield" / "SFSE" / "Logs" / "OSF Locomotion";
				CoTaskMemFree(docsPath);
			}
			if (dir.empty()) {
				dir = std::filesystem::current_path() / "OSF Locomotion Telemetry";
			}
			std::error_code ec;
			std::filesystem::create_directories(dir, ec);
			return dir;
		}

		std::string Timestamp()
		{
			const auto now = std::chrono::system_clock::now();
			const std::time_t tt = std::chrono::system_clock::to_time_t(now);
			std::tm localTm{};
			localtime_s(&localTm, &tt);
			char buf[64];
			std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
				localTm.tm_year + 1900, localTm.tm_mon + 1, localTm.tm_mday,
				localTm.tm_hour, localTm.tm_min, localTm.tm_sec);
			return std::string(buf);
		}

		struct RecentWrite
		{
			CaptureFrames frames;
			std::uint64_t triggerNs;
			std::uint64_t world;
		};

		void CALLBACK WriteRecent(PTP_CALLBACK_INSTANCE, void* context) noexcept
		{
			const std::unique_ptr<RecentWrite> job{ static_cast<RecentWrite*>(context) };
			bool saved = false;
			try {
				const auto directory = ResolveCaptureDirectory();
				// Distinguish rapid presses and F7 stops in the same second.
				const auto suffix = Timestamp() + "_recent_" + std::to_string(job->triggerNs);
				const auto csv = directory / ("locomotion_" + suffix + ".csv");
				const auto bones = directory / ("bones_" + suffix + ".bin");
				saved = WriteCaptureCsv(csv, job->frames.rows) && WriteBoneTraceFile(bones, job->frames.bones);
				if (saved) {
					REX::INFO("[Telemetry] Recent capture saved: {} frames ({:.2f}s) -> '{}' and '{}'",
						job->frames.rows.size(), job->frames.rows.back().timeSec, csv.string(), bones.string());
				} else {
					REX::ERROR("[Telemetry] Incomplete recent capture: '{}' and '{}'", csv.string(), bones.string());
				}
			} catch (const std::exception& e) {
				REX::ERROR("[Telemetry] Recent capture write failed: {}", e.what());
			}
			if (job->world == g_captureWorld.load()) {
				State::InterOp::QueueHudNotice(saved ? "OSF Locomotion: Recent capture saved" :
					"OSF Locomotion: Capture failed, check log");
			}
			g_savingRecent.store(false);
		}

		void EnsureBonesBound(BoneCache& cache, const RE::BGSModelNode* model) noexcept
		{
			const auto* rig = model ? model->rig : nullptr;
			const void* localData = (rig && rig->local) ? rig->local->data : nullptr;
			if (cache.modelNode == model && cache.rig == rig &&
				cache.localData == localData &&
				cache.nodeCount == model->nodes.size() &&
				cache.rigBoneCount == model->rigBoneCount) {
				return;
			}
			cache = {};
			cache.trackedRig.fill(UINT16_MAX);
			cache.modelNode = model;
			cache.rig = rig;
			cache.localData = localData;
			cache.nodeCount = model->nodes.size();
			cache.rigBoneCount = model->rigBoneCount;

			std::string lowerBuf;
			for (const auto& entry : model->nodes) {
				if (!entry.node || entry.rigIndex >= model->rigBoneCount) {
					continue;
				}
				const char* name = entry.node->name.c_str();
				if (!name) {
					continue;
				}
				Math::ToLowerInto(name, lowerBuf);
				const auto tb = FindTrackedBoneIndex(lowerBuf);
				if (tb >= 0) {
					cache.trackedRig[static_cast<std::size_t>(tb)] = entry.rigIndex;
				}
				if (lowerBuf == "l_foot") {
					cache.lFoot = entry.rigIndex;
				} else if (lowerBuf == "r_foot") {
					cache.rFoot = entry.rigIndex;
				} else if (lowerBuf == "c_hips") {
					cache.cHips = entry.rigIndex;
				}
			}
			REX::DEBUG("[Telemetry] bound player rig (nodes={}, rigBones={}, L_Foot={}, R_Foot={}, C_Hips={})",
				cache.nodeCount, cache.rigBoneCount, cache.lFoot, cache.rFoot, cache.cHips);
		}
#endif

		struct GraphVarNames
		{
			RE::BSFixedString speed{ "Speed" };
#if OSF_LOCOMOTION_DEV_TELEMETRY
			RE::BSFixedString currentSpeed{ "CurrentSpeed" };
			RE::BSFixedString direction{ "Direction" };
			RE::BSFixedString directionSmoothed{ "DirectionSmoothed" };
			RE::BSFixedString sprintState{ "iSyncSprintState" };
			RE::BSFixedString idleLocomotion{ "iSyncIdleLocomotion" };
#endif
			RE::BSFixedString isFirstPerson{ "bIsFirstPerson" };
			RE::BSFixedString inJumpState{ "bInJumpState" };
			RE::BSFixedString syncJumpState{ "iSyncJumpState" };
			RE::BSFixedString isTouchingGround{ "bIsTouchingGround" };
			RE::BSFixedString isInAir{ "bIsInAir" };
			RE::BSFixedString isLanding{ "bIsLanding" };
			RE::BSFixedString gravityScale{ "fGravityScale" };
			RE::BSFixedString isMantling{ "bIsMantling" };
			RE::BSFixedString syncGravity{ "iSyncGravity" };
			RE::BSFixedString state{ "iState" };
			RE::BSFixedString syncSwimState{ "iSyncSwimState" };
			RE::BSFixedString ladderClimbState{ "iLadderClimbState" };
			RE::BSFixedString isInCover{ "bIsInCover" };
			RE::BSFixedString isEnteringCover{ "bIsEnteringCover" };
			RE::BSFixedString isExitingCover{ "bIsExitingCover" };
			RE::BSFixedString isSliding{ "bIsSliding" };
			RE::BSFixedString isBleedingOut{ "bIsBleedingOut" };
			RE::BSFixedString isStaggered{ "bIsStaggered" };
			RE::BSFixedString isFurnitureExit{ "bIsFurnitureExit" };
			RE::BSFixedString pairedLead{ "bPairedLead" };
			RE::BSFixedString animObjActive{ "AnimObjActive" };
			RE::BSFixedString hasAnimObjVisible{ "bHasAnimObjectVisible" };
			RE::BSFixedString leftHandCasting{ "bLeftHandCasting" };
			RE::BSFixedString rightHandCasting{ "bRightHandCasting" };
			RE::BSFixedString syncRelaxReadySneak{ "iSyncRelaxReadySneak" };
			RE::BSFixedString syncActorStance{ "iSyncActorStance" };
			RE::BSFixedString isGunDown{ "iIsGunDown" };
			RE::BSFixedString syncGunDown{ "iSyncGunDown" };
			RE::BSFixedString syncRelaxedReadyAlert{ "iSyncRelaxedReadyAlert" };
			RE::BSFixedString isSighted{ "iIsSighted" };
		};

		enum GraphSlot : std::size_t
		{
			kSlotIsFirstPerson = 0,
			kSlotInJumpState,
			kSlotSyncJumpState,
			kSlotIsTouchingGround,
			kSlotIsInAir,
			kSlotIsLanding,
			kSlotGravityScale,
			kSlotSpeed,
			kSlotIsMantling,
			kSlotSyncGravity,
			kSlotState,
			kSlotSyncSwimState,
			kSlotLadderClimbState,
			kSlotIsInCover,
			kSlotIsEnteringCover,
			kSlotIsExitingCover,
			kSlotIsSliding,
			kSlotIsBleedingOut,
			kSlotIsStaggered,
			kSlotIsFurnitureExit,
			kSlotPairedLead,
			kSlotAnimObjActive,
			kSlotHasAnimObjVisible,
			kSlotLeftHandCasting,
			kSlotRightHandCasting,
			kSlotIsSighted,
			kSlotIsGunDown,
			kSlotSyncGunDown,
			kSlotSyncRelaxedReadyAlert,
			kSlotCount
		};

		GraphVarCache<kSlotCount> g_graphVarCache{};
		std::atomic_bool        g_prevSliding{ false };

		const GraphVarNames& VarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new GraphVarNames();
			return *instance;
		}

		bool QueryGraphSneakingFallback(const RE::IAnimationGraphManagerHolder* holder) noexcept
		{
			if (!holder) {
				return false;
			}
			const auto& vars = VarNames();
			std::int32_t iv = 0;
			// Verified 1.16.244.0 ActorStateController.agx combiner output: 0=relaxed, 1=ready, 2=sneak, 3=alert.
			if (holder->GetGraphVariableImplInt(vars.syncRelaxReadySneak, iv)) {
				return iv == 2;
			}
			if (holder->GetGraphVariableImplInt(vars.syncActorStance, iv)) {
				return iv == 1;
			}
			return false;
		}

		void ReadCameraInfo(std::uint32_t& outState, float& outYaw, float& outPitch) noexcept
		{
			outState = 999u;
			outYaw = 0.0f;
			outPitch = 0.0f;
			auto* cam = RE::PlayerCamera::GetSingleton();
			if (!cam) {
				return;
			}
			for (std::uint32_t i = 0; i < RE::CameraState::kTotal; ++i) {
				if (cam->currentState == cam->cameraStates[i]) {
					outState = i;
					break;
				}
			}
			if (!Movement::Directional::TryGetCameraWorldPitch(outPitch)) {
				if (const auto* camRoot = cam->cameraRoot.get()) {
					const auto& fwd = camRoot->world.rotate.entry[1];
					if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::isfinite(fwd.z)) {
						const float horiz = std::hypot(fwd.x, fwd.y);
						if (horiz > 1e-4f || std::abs(fwd.z) > 1e-4f) {
							outPitch = std::atan2(fwd.z, horiz);
						}
					}
				}
			}
			if (Movement::Directional::TryGetCameraWorldYaw(outYaw)) {
				return;
			}
			if (outState != RE::CameraState::kThirdPerson) {
				if (const auto* camRoot = cam->cameraRoot.get()) {
					const auto& fwd = camRoot->world.rotate.entry[1];
					if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::hypot(fwd.x, fwd.y) > 1e-4f) {
						outYaw = Movement::Wrap2Pi(std::atan2(fwd.x, fwd.y));
						return;
					}
				}
			}
			if (g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				const auto* tp = static_cast<const RE::ThirdPersonState*>(cam->cameraStates[RE::CameraState::kThirdPerson]);
				if (tp && VptrMatches(tp, RE::VTABLE::ThirdPersonState[0])) {
					outYaw = Movement::Wrap2Pi(tp->currentYaw);
				}
			}
		}

		RE::BGSModelNode* ResolvePlayerModelNode(RE::PlayerCharacter* player, RE::BSFadeNode** outRoot) noexcept
		{
			if (outRoot) *outRoot = nullptr;
			if (!player) return nullptr;
			auto loaded = player->loadedData.LockRead();
			if (!*loaded || !(*loaded)->data3D) return nullptr;
			auto* root = static_cast<RE::BSFadeNode*>((*loaded)->data3D.get());
			if (!root) return nullptr;
			if (outRoot) *outRoot = root;
			return root->bgsModelNode.get();
		}

		std::uint64_t DriveModel(RE::BGSModelNode* self, void* parentTransform,
			void* updateData, void* outputTransform, Compose::ComposeModel compose)
		{
			// Lock-free fast reject for ALL non-player skeletons game-wide (500-2000+ calls/frame across
			// Starfield's parallel worker threads): check cached BGSModelNode* AND verified owner handle
			// (+0x88, 0x14064e7c7) so mid-frame player 3D reallocations self-heal on frame 0 with zero
			// 1-frame vanilla flash and zero player->loadedData.LockRead() cross-core contention.
#if OSF_LOCOMOTION_PROFILING
			const bool perfOn = RuntimeProfiler::GetSingleton().IsActive();
			const std::int64_t hookStartTicks = perfOn ? RuntimeProfiler::NowTicks() : 0;
#endif
			if (!self || !State::InterOp::GameplayReady()) {
#if OSF_LOCOMOTION_PROFILING
				if (perfOn) RuntimeProfiler::GetSingleton().RecordTicks(PerfStage::kHookModelNodeNonPlayerReject, RuntimeProfiler::NowTicks() - hookStartTicks);
#endif
				return compose(self, parentTransform, updateData, outputTransform, nullptr);
			}
			const auto* cachedModel = g_cachedPlayerModelNode.load(std::memory_order_acquire);
			bool maybePlayer = (self == cachedModel);
			bool matchedByOwnerHandle = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::uint32_t matchedOwnerHandle = 0u;
#endif
			if (!maybePlayer && g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				const auto playerHandle = g_cachedPlayerOwnerHandle.load(std::memory_order_relaxed);
				if (playerHandle != 0u) {
					const auto nodeHandle = *reinterpret_cast<const std::uint32_t*>(
						reinterpret_cast<const std::byte*>(self) + kModelNodeOwnerHandleOffset);
					if (nodeHandle == playerHandle) {
						maybePlayer = true;
						matchedByOwnerHandle = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
						matchedOwnerHandle = playerHandle;
#endif
					}
				}
			}
			if (!maybePlayer) {
#if OSF_LOCOMOTION_PROFILING
				if (perfOn) RuntimeProfiler::GetSingleton().RecordTicks(PerfStage::kHookModelNodeNonPlayerReject, RuntimeProfiler::NowTicks() - hookStartTicks);
#endif
				return compose(self, parentTransform, updateData, outputTransform, nullptr);
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			const bool capturing = Observer::IsCapturing();
			const auto captureWorld = g_captureWorld.load();
#endif
			auto& driver = Animation::LocomotionDriver::GetSingleton();
			const bool driverLoaded = driver.IsLoaded();
			auto& bus = API::CharacterBus::GetSingleton();

			auto* player = RE::PlayerCharacter::GetSingleton();
			RE::BSFadeNode* rootNode = nullptr;
			auto* playerModel = ResolvePlayerModelNode(player, &rootNode);
			if (!player || !rootNode || playerModel != self) {
#if OSF_LOCOMOTION_PROFILING
				if (perfOn) RuntimeProfiler::GetSingleton().RecordTicks(PerfStage::kHookModelNodeNonPlayerReject, RuntimeProfiler::NowTicks() - hookStartTicks);
#endif
				return compose(self, parentTransform, updateData, outputTransform, nullptr);
			}
#if OSF_LOCOMOTION_PROFILING
			RuntimeProfiler::ScopedTimer playerHookScope(PerfStage::kHookModelNodePlayerTotal);
#endif
			if (matchedByOwnerHandle) {
				g_cachedPlayerModelNode.store(self, std::memory_order_release);
				g_graphVarCache.Reset();
				g_prevSliding.store(false);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (g_selfHealLogCount.fetch_add(1u, std::memory_order_relaxed) < 8u) {
					REX::INFO("[Telemetry] Self-healed mid-frame player BGSModelNode* swap ({} -> {}) via ownerHandle 0x{:08X}",
						static_cast<const void*>(cachedModel), static_cast<const void*>(self), matchedOwnerHandle);
				}
#endif
			}

			const bool isPaused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
			if (isPaused) Audio::Footsteps::PauseSlideAndCover();
			std::uint32_t engineFrameStamp = 0;
			bool hasEngineFrameStamp = false;
			if (updateData && g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				engineFrameStamp = *reinterpret_cast<const std::uint32_t*>(
					reinterpret_cast<const std::byte*>(updateData) + kUpdateDataFrameStampOffset);
				hasEngineFrameStamp = true;
			}

			// The owner invokes stage 200 after Animation's blend, root pin and
			// contact edits. This stack frame (including the exact blackboard for
			// replay/paused updates) stays live through the synchronous call.
			auto composePlayer = [&](const OSFLocomotionBlackboardV1& current,
				void (*inspect)(void*) = nullptr, void* inspector = nullptr) {
				auto dispatch = [&] {
					bus.DispatchPoseStage(kOSFPoseStage_PreComposeFinal, player, self, current,
						static_cast<const float*>(parentTransform));
				};
				const Compose::FinalLayer layer{ player,
					[](void* ctx) { (*static_cast<decltype(dispatch)*>(ctx))(); }, &dispatch, inspect, inspector };
				return compose(self, parentTransform, updateData, outputTransform, &layer);
			};
			const auto nowNs = NowNs();
			OSFLocomotionBlackboardV1 replay{};
			if (!bus.Core().BeginCompose(nowNs, isPaused, hasEngineFrameStamp, engineFrameStamp, replay)) {
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (capturing && !isPaused) {
					g_pendingReplayCount.fetch_add(1u, std::memory_order_relaxed);
				}
#endif
				const float* root = reinterpret_cast<const float*>(parentTransform);
				auto refreshLease = [&] {
					replay.activeLeaseMask = bus.ActiveLeaseMask();
					if ((replay.activeLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) {
						replay.extFlags2 |= kOSFBBExt2_ExternalPoseActive;
					} else {
						replay.extFlags2 &= ~kOSFBBExt2_ExternalPoseActive;
					}
				};
				refreshLease();
				bus.DispatchPoseStage(kOSFPoseStage_ActionOverride, player, self, replay, root);
				refreshLease();
				replay.locomotionActive = driverLoaded && driver.RestampCachedPose(self, replay) ? 1u : 0u;
				if (isPaused) {
					bus.PublishBlackboard(replay);
				}
				bus.DispatchPoseStage(kOSFPoseStage_PostLocomotion, player, self, replay, root);
				return composePlayer(replay);
			}

			const auto input = Input::ReadSnapshot();

			std::uint32_t camState = 999u;
			float camYaw = 0.0f;
			float camPitch = 0.0f;
			ReadCameraInfo(camState, camYaw, camPitch);

			std::uint8_t weaponState = 0;
			bool isSittingOrSleeping = false;
			bool isSprinting = false;
			if (g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				isSprinting = State::IsSprinting(*player);
				isSittingOrSleeping = State::IsSittingOrSleeping(*player);
				weaponState = State::WeaponState(*player);
			}
			const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
			const auto osfDecision = Movement::EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
			const bool osfSceneActive = osfDecision.playing;
			bus.Core().SetActionsBlocked(osfDecision.blocksLocomotion);

			std::int32_t gvIsFirstPerson = -1;
			bool inJumpState = false;
			bool hasSyncJumpState = false;
			std::int32_t syncJumpState = 0;
			bool hasIsTouchingGround = false;
			bool isTouchingGround = true;
			bool isInAir = false;
			bool isLandingGraph = false;
			bool hasGravityScale = false;
			float nativeGravityScale = 1.0f;
			bool hasNativeSpeed = false;
			float nativeSpeed = 0.0f;
			bool isMantling = false;
			bool isZeroG = false;
			bool isSwimming = false;
			bool isClimbingLadder = false;
			bool isInCover = false;
			bool gvIsSliding = false;
			bool isBleedingOut = false;
			bool isStaggered = false;
			bool isFurnitureExit = false;
			bool isPairedAnim = false;
			bool animObjActive = false;
			bool gvIsCasting = false;
			Animation::WeaponLoweredInput gunPosture{};
			gunPosture.weaponState = weaponState;
			bool isSneaking = g_hasCachedPlayerSneaking.load(std::memory_order_acquire)
				? g_cachedPlayerSneaking.load(std::memory_order_relaxed)
				: false;
			const auto authMotion = Movement::Directional::ReadAuthoritativeMotion();
			using CastState = Movement::PowerCast::State;
			const auto cast = Audio::Footsteps::AdvancePowerCast(nowNs, authMotion.hasSimDt ? authMotion.simDt : 0.0f);

			if (const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
				OSF_PERF_SCOPE(PerfStage::kComposeGraphVarReads);
				const auto& vars = VarNames();
				const std::uint32_t gvFrame = g_graphVarCache.NextFrame();
				const std::uint8_t prevWeapon = g_graphVarCache.ExchangePrevWeaponState(weaponState);
				const bool weaponChanged = (prevWeapon != weaponState);
				const bool actionTrigger = input.IsHeld(Input::Action::kActivate) || isSittingOrSleeping || weaponChanged;
				const bool airTrigger = input.IsHeld(Input::Action::kJump) || g_graphVarCache.PrevAirborneOrLanding();

				bool bv = false;
				std::int32_t iv = 0;
				float fv = 0.0f;

				if (g_graphVarCache.ReadBool(kSlotIsFirstPerson, *holder, vars.isFirstPerson, bv, gvFrame, /*forceProbe=*/true)) {
					gvIsFirstPerson = bv ? 1 : 0;
				}
				if (g_graphVarCache.ReadBool(kSlotInJumpState, *holder, vars.inJumpState, bv, gvFrame, airTrigger)) {
					inJumpState = bv;
				}
				if (g_graphVarCache.ReadInt(kSlotSyncJumpState, *holder, vars.syncJumpState, iv, gvFrame, airTrigger)) {
					hasSyncJumpState = true;
					syncJumpState = iv;
				}
				if (g_graphVarCache.ReadBool(kSlotIsTouchingGround, *holder, vars.isTouchingGround, bv, gvFrame, /*forceProbe=*/true)) {
					hasIsTouchingGround = true;
					isTouchingGround = bv;
				}
				if (g_graphVarCache.ReadBool(kSlotIsInAir, *holder, vars.isInAir, bv, gvFrame, airTrigger)) {
					isInAir = bv;
				}
				const bool airborneOrTouchdownCheck =
					inJumpState || isInAir || (hasSyncJumpState && syncJumpState != 0) ||
					(hasIsTouchingGround && !isTouchingGround) || g_graphVarCache.PrevAirborneOrLanding();
				if (airborneOrTouchdownCheck) {
					if (g_graphVarCache.ReadBool(kSlotIsLanding, *holder, vars.isLanding, bv, gvFrame, /*forceProbe=*/true)) {
						isLandingGraph = bv;
					}
				}
				g_graphVarCache.SetPrevAirborneOrLanding(
					inJumpState || isInAir || isLandingGraph ||
					(hasSyncJumpState && syncJumpState != 0) ||
					(hasIsTouchingGround && !isTouchingGround));

				std::int32_t curStateVal = -1;
				if (g_graphVarCache.ReadInt(kSlotState, *holder, vars.state, iv, gvFrame, /*forceProbe=*/true)) {
					curStateVal = iv;
					if (iv == 6) isBleedingOut = true;
					if (iv == 7) isZeroG = true;
					if (iv == 8) isSwimming = true;
				}
				const std::int32_t prevStateVal = g_graphVarCache.ExchangePrevState(curStateVal);
				const bool stateChanged = (prevStateVal != curStateVal);
				const bool forceAll = stateChanged || actionTrigger;

				// Planet gravity & slow env states: externally throttled (~4 Hz / ~8 Hz), so pass absentPeriod=1
				// to probe immediately on every scheduled outer poll without double-modulo phase mismatch.
				const bool pollGravity = !g_graphVarCache.HasCachedGravity() || stateChanged || isZeroG || ((gvFrame & 15u) == 0u);
				if (pollGravity) {
					if (g_graphVarCache.ReadFloat(kSlotGravityScale, *holder, vars.gravityScale, fv, gvFrame, stateChanged, 1u) && std::isfinite(fv)) {
						g_graphVarCache.SetCachedGravityScale(fv);
					}
				}
				if (g_graphVarCache.HasCachedGravity()) {
					hasGravityScale = true;
					nativeGravityScale = g_graphVarCache.CachedGravityScale();
				}

				// Native Speed is only consumed by combat strafe trajectory prediction (skipped when holstered).
				if (weaponState != 0u) {
					if (g_graphVarCache.ReadFloat(kSlotSpeed, *holder, vars.speed, fv, gvFrame, weaponChanged) && std::isfinite(fv)) {
						hasNativeSpeed = true;
						nativeSpeed = fv;
					}
				}

				if (g_graphVarCache.ReadBool(kSlotIsMantling, *holder, vars.isMantling, bv, gvFrame, airTrigger || forceAll, 8u)) {
					isMantling = bv;
				}

				if (isZeroG || stateChanged || g_graphVarCache.CachedSyncGravity() == 1 || ((gvFrame & 7u) == 0u)) {
					if (g_graphVarCache.ReadInt(kSlotSyncGravity, *holder, vars.syncGravity, iv, gvFrame, stateChanged, 1u)) {
						g_graphVarCache.SetCachedSyncGravity(iv);
					}
				}
				if (g_graphVarCache.CachedSyncGravity() == 1 || (hasGravityScale && nativeGravityScale <= 0.02f)) {
					isZeroG = true;
					nativeGravityScale = 0.0f;
					hasGravityScale = true;
				}

				if (isSwimming || stateChanged || g_graphVarCache.CachedSyncSwim() != 0 || ((gvFrame & 7u) == 1u)) {
					if (g_graphVarCache.ReadInt(kSlotSyncSwimState, *holder, vars.syncSwimState, iv, gvFrame, stateChanged, 1u)) {
						g_graphVarCache.SetCachedSyncSwim(iv);
					}
				}
				if (g_graphVarCache.CachedSyncSwim() != 0) {
					isSwimming = true;
				}

				if (g_graphVarCache.ReadInt(kSlotLadderClimbState, *holder, vars.ladderClimbState, iv, gvFrame, forceAll, 8u) && iv != 0) {
					isClimbingLadder = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotIsInCover, *holder, vars.isInCover, gvFrame, forceAll, 8u) ||
				    g_graphVarCache.ReadFlag(kSlotIsEnteringCover, *holder, vars.isEnteringCover, gvFrame, forceAll, 16u) ||
				    g_graphVarCache.ReadFlag(kSlotIsExitingCover, *holder, vars.isExitingCover, gvFrame, forceAll, 16u)) {
					isInCover = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotIsSliding, *holder, vars.isSliding, gvFrame,
				        isSprinting || input.IsHeld(Input::Action::kSneak) || stateChanged || g_prevSliding.load(), 16u)) {
					gvIsSliding = true;
				}
				if (!isBleedingOut &&
				    g_graphVarCache.ReadFlag(kSlotIsBleedingOut, *holder, vars.isBleedingOut, gvFrame, stateChanged, 16u)) {
					isBleedingOut = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotIsStaggered, *holder, vars.isStaggered, gvFrame, stateChanged, 16u)) {
					isStaggered = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotIsFurnitureExit, *holder, vars.isFurnitureExit, gvFrame, forceAll, 16u)) {
					isFurnitureExit = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotPairedLead, *holder, vars.pairedLead, gvFrame, forceAll, 16u)) {
					isPairedAnim = true;
				}
				if (g_graphVarCache.ReadFlag(kSlotAnimObjActive, *holder, vars.animObjActive, gvFrame, forceAll, 8u) ||
				    g_graphVarCache.ReadFlag(kSlotHasAnimObjVisible, *holder, vars.hasAnimObjVisible, gvFrame, forceAll, 16u)) {
					animObjActive = true;
				}
				if (cast == CastState::kIdle &&
				    (g_graphVarCache.ReadFlag(kSlotLeftHandCasting, *holder, vars.leftHandCasting, gvFrame, stateChanged, 16u) ||
				     g_graphVarCache.ReadFlag(kSlotRightHandCasting, *holder, vars.rightHandCasting, gvFrame, stateChanged, 16u))) {
					gvIsCasting = true;
				}
				if (weaponState != 0u) {
					if (g_graphVarCache.ReadInt(kSlotIsSighted, *holder, vars.isSighted, iv, gvFrame, weaponChanged) && iv != 0) {
						gunPosture.isSighted = true;
					}
					if ((g_graphVarCache.ReadInt(kSlotIsGunDown, *holder, vars.isGunDown, iv, gvFrame, weaponChanged) && iv > 0) ||
					    (g_graphVarCache.ReadInt(kSlotSyncGunDown, *holder, vars.syncGunDown, iv, gvFrame, weaponChanged) && iv > 0)) {
						gunPosture.isGunDown = true;
					}
					if (g_graphVarCache.ReadInt(kSlotSyncRelaxedReadyAlert, *holder, vars.syncRelaxedReadyAlert, iv, gvFrame, weaponChanged)) {
						gunPosture.hasRelaxedReadyAlert = true;
						gunPosture.relaxedReadyAlert = iv;
					}
				}
				if (!g_hasCachedPlayerSneaking.load(std::memory_order_acquire)) {
					isSneaking = QueryGraphSneakingFallback(holder);
				}
			}
			const bool isWeaponLowered = Animation::IsWeaponLoweredPosture(gunPosture);
			const auto guarded = Audio::Footsteps::UpdateSlideAndCover(nowNs, gvIsSliding, isInCover,
				hasSyncJumpState && syncJumpState == 1);
			const bool isSliding = guarded.sliding;
			g_prevSliding.store(isSliding);
			isInCover = guarded.inCover;
			const bool isGravDashing = cast == CastState::kDash;
			const bool isPowerCasting = gvIsCasting || cast == CastState::kCasting || cast == CastState::kAiming;
			const bool isPowerTargetAim = cast == CastState::kAiming;
			if (hasSyncJumpState && syncJumpState == 0 && !isInAir && Audio::Footsteps::IsExternalGlideActive()) {
				Audio::Footsteps::ClearExternalGlide();
			}
			const bool isExternalGlide = Audio::Footsteps::IsExternalGlideActive();
			std::uint32_t externalLeaseMask = bus.ActiveLeaseMask();
			bool wearingSpacesuit = false;
			{
				OSF_PERF_SCOPE(PerfStage::kComposeSpacesuitProbe);
				wearingSpacesuit = ProbeVisibleSpacesuit(rootNode, self, nowNs);
			}
			const bool scannerOpen = Movement::Directional::IsScannerOpen();
			const float* actorRootPtr = reinterpret_cast<const float*>(parentTransform);
			const double nowSec = static_cast<double>(nowNs) * 1e-9;

			std::uint32_t inputFlags = kOSFInput_None;
			if (input.usingGamepadStick) inputFlags |= kOSFInput_UsingGamepad;
			if (input.IsHeld(Input::Action::kSprint))        inputFlags |= kOSFInput_SprintHeld;
			if (input.IsHeld(Input::Action::kJump))          inputFlags |= kOSFInput_JumpHeld;
			if (input.IsHeld(Input::Action::kSneak))        inputFlags |= kOSFInput_CrouchHeld;
			if (input.IsHeld(Input::Action::kActivate))      inputFlags |= kOSFInput_ActivateHeld;
			if (input.IsHeld(Input::Action::kDraw))          inputFlags |= kOSFInput_DrawHeld;

			auto populateCommonBb = [&](OSFLocomotionBlackboardV1& bb, std::uint32_t leaseMask, bool preservePostDriverBits) noexcept {
				const std::uint32_t priorPostBits = preservePostDriverBits
					? (bb.extFlags2 & (kOSFBBExt2_BoostPackActive | kOSFBBExt2_HeavyLanding | kOSFBBExt2_JustTouchedDown))
					: 0u;
				bb.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
				bb.engineFrameStamp = engineFrameStamp;
				bb.timestampSec = nowSec;
				bb.capsulePos[0] = rootNode->world.translate.x;
				bb.capsulePos[1] = rootNode->world.translate.y;
				bb.capsulePos[2] = rootNode->world.translate.z;
				bb.headingRad = player->data.angle.z;
				bb.cameraYawRad = camYaw;
				bb.cameraPitchRad = camPitch;
				bb.weaponState = weaponState;
				bb.cameraState = static_cast<std::uint8_t>(camState & 0xFFu);
				bb.flags = 0u;
				if (gvIsFirstPerson == 1) bb.flags |= kOSFBB_FirstPerson;
				if (isSneaking)           bb.flags |= kOSFBB_Sneaking;
				if (isSprinting)          bb.flags |= kOSFBB_Sprinting;
				if (isInAir || (hasSyncJumpState && syncJumpState != 0)) bb.flags |= kOSFBB_InAir;
				if (isZeroG)              bb.flags |= kOSFBB_ZeroG;
				if (isSwimming)           bb.flags |= kOSFBB_Swimming;
				if (isInCover)            bb.flags |= kOSFBB_InCover;
				if (isMantling)           bb.flags |= kOSFBB_Mantling;
				bb.extFlags = 0u;
				if (isSliding)            bb.extFlags |= kOSFBBExt_Sliding;
				if (isGravDashing)        bb.extFlags |= kOSFBBExt_GravDashing;
				if (isExternalGlide)      bb.extFlags |= kOSFBBExt_ExternalGlide;
				if (isSittingOrSleeping)  bb.extFlags |= kOSFBBExt_SittingOrSleep;
				if (wearingSpacesuit)     bb.extFlags |= kOSFBBExt_WearingSpacesuit;
				if (osfSceneActive)       bb.extFlags |= kOSFBBExt_OSFSceneActive;
				bb.activeLeaseMask = leaseMask;
				bb.simDtSec = authMotion.hasSimDt ? authMotion.simDt : 0.0f;
				bb.inputMoveX = input.moveX;
				bb.inputMoveY = input.moveY;
				bb.inputFlags = inputFlags;
				bb.externalMoveDriveActive = bus.QueryActiveMovementDrive().active ? 1u : 0u;
				const auto havokContact = Movement::Directional::ReadPlayerHavokContact();
				bb.havokWallContact = (havokContact.valid && havokContact.wallContact) ? 1u : 0u;
				bb.havokCapsuleRadiusM = havokContact.valid ? havokContact.capsuleRadiusM : 0.35f;
				bb.havokWallNormal[0] = havokContact.wallNormal[0];
				bb.havokWallNormal[1] = havokContact.wallNormal[1];
				bb.havokWallNormal[2] = havokContact.wallNormal[2];
				if (!preservePostDriverBits) {
					bb.visualHeadingRad = player->data.angle.z;
				}
				bb.extFlags2 = priorPostBits;
				if (hasSyncJumpState && syncJumpState == 3)           bb.extFlags2 |= kOSFBBExt2_BoostPackActive;
				if (bus.QueryTeleportCarry(false).active)             bb.extFlags2 |= kOSFBBExt2_TeleportCarryActive;
				if (scannerOpen)                                      bb.extFlags2 |= kOSFBBExt2_ScannerOpen;
				if (isClimbingLadder)                                 bb.extFlags2 |= kOSFBBExt2_ClimbingLadder;
				if (isStaggered)                                      bb.extFlags2 |= kOSFBBExt2_Staggered;
				if (isBleedingOut)                                    bb.extFlags2 |= kOSFBBExt2_BleedingOut;
				if (animObjActive)                                    bb.extFlags2 |= kOSFBBExt2_AnimObjActive;
				if ((leaseMask & kOSFLease_YieldFullBodyPose) != 0u) bb.extFlags2 |= kOSFBBExt2_ExternalPoseActive;
				if (isPowerCasting || isGravDashing)                  bb.extFlags2 |= kOSFBBExt2_PowerCasting;
				if (isFurnitureExit)                                  bb.extFlags2 |= kOSFBBExt2_FurnitureExit;
				if (isPairedAnim)                                     bb.extFlags2 |= kOSFBBExt2_PairedAnim;
				if (isWeaponLowered)                                  bb.extFlags2 |= kOSFBBExt2_WeaponLowered;
			};

			// Action layers can claim the pose using current input before the driver runs.
			if (bus.Core().HasStageLayers(kOSFPoseStage_ActionOverride)) {
				OSF_PERF_SCOPE(PerfStage::kComposeBusActionOverride);
				OSFLocomotionBlackboardV1 preBb{};
				preBb.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
				if (!bus.Core().CopyBlackboard(&preBb)) {
					preBb.groundNormal[2] = 1.0f;
					preBb.speedScale = 1.0f;
					preBb.gravityScaleG = hasGravityScale ? nativeGravityScale : 1.0f;
					preBb.groundDistanceM = -1.0f;
					preBb.clipIndex = -1;
					preBb.visualHeadingRad = player->data.angle.z;
				}
				populateCommonBb(preBb, externalLeaseMask, /*preservePostDriverBits=*/true);
				bus.DispatchPoseStage(kOSFPoseStage_ActionOverride, player, self, preBb, actorRootPtr);
				// Include lease changes from this update.
				externalLeaseMask = bus.ActiveLeaseMask();
			}
			const bool extSuppressSteps =
				((externalLeaseMask & kOSFLease_SuppressVanillaFootsteps) != 0u) ||
				(((externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) && bus.QueryActiveMovementDrive().active);
			Audio::Footsteps::SetExternalStepSuppression(extSuppressSteps);

			std::optional<RigMath::Transform> preRoot;
			if (parentTransform) {
				preRoot = RigMath::ReadNiTransform(actorRootPtr);
			}

			// Write local transforms before Starfield composes the world pose.
			Animation::DriverStatus mmStatus{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
			alignas(BoneTraceFrame) std::byte boneTraceStorage[sizeof(BoneTraceFrame)];
			BoneTraceFrame* boneTracePtr = nullptr;
			if (capturing) {
				boneTracePtr = new (boneTraceStorage) BoneTraceFrame{};
			}
#endif
			if (driverLoaded) {
				Animation::FrameContext ctx{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
				ctx.boneTrace = boneTracePtr;
#endif
				ctx.nowSec = nowSec;
				ctx.motion = authMotion;
				ctx.capsulePos = { rootNode->world.translate.x, rootNode->world.translate.y, rootNode->world.translate.z };
				ctx.headingRad = player->data.angle.z;
				ctx.cameraYawRad = camYaw;
				ctx.cameraPitchRad = camPitch;
				ctx.cameraState = camState;
				ctx.weaponState = weaponState;
				ctx.isWeaponLowered = isWeaponLowered;
				ctx.isFirstPerson = (gvIsFirstPerson == 1);
				ctx.inJumpState = inJumpState;
				ctx.hasSyncJumpState = hasSyncJumpState;
				ctx.syncJumpState = syncJumpState;
				ctx.hasIsTouchingGround = hasIsTouchingGround;
				ctx.isTouchingGround = isTouchingGround;
				ctx.isInAir = isInAir;
				ctx.isLandingGraph = isLandingGraph;
				ctx.hasGravityScale = hasGravityScale;
				ctx.nativeGravityScale = nativeGravityScale;
				ctx.hasNativeSpeed = hasNativeSpeed;
				ctx.nativeSpeed = nativeSpeed;
				ctx.isMantling = isMantling;
				ctx.isZeroG = isZeroG;
				ctx.isSwimming = isSwimming;
				ctx.isClimbingLadder = isClimbingLadder;
				ctx.isInCover = isInCover;
				ctx.isSliding = isSliding;
				ctx.isGravDashing = isGravDashing;
				ctx.isExternalGlide = isExternalGlide;
				ctx.externalLeaseMask = externalLeaseMask;
				ctx.isSneaking = isSneaking;
				ctx.isSprinting = isSprinting;
				ctx.isSittingOrSleeping = isSittingOrSleeping;
				ctx.isFurnitureExit = isFurnitureExit;
				ctx.isPairedAnim = isPairedAnim;
				ctx.isBleedingOut = isBleedingOut;
				ctx.isStaggered = isStaggered;
				ctx.animObjActive = animObjActive;
				ctx.isPowerCasting = isPowerCasting;
				ctx.isPowerTargetAim = isPowerTargetAim;
				ctx.isScannerOpen = scannerOpen;
				ctx.isWearingSpacesuit = wearingSpacesuit;
				ctx.osfBlocksLocomotion = osfDecision.blocksLocomotion;
				ctx.hasPreRoot = preRoot.has_value();
				ctx.terrainProbeAllowed = g_rawLayoutSupported.load(std::memory_order_relaxed);
				ctx.player = player;
				if (preRoot) ctx.preRoot = *preRoot;
				ctx.input = input;
				// Do not suppress a newer direction if the UI caught up after filtering.
				if (authMotion.hasVelocity && authMotion.releasedKey && authMotion.releasedKey == input.held.buttons.ReleaseId()) {
					ctx.input.moveX = ctx.input.moveY = 0.0f;
				}
				{
					OSF_PERF_SCOPE(PerfStage::kComposeDriverUpdate);
					mmStatus = driver.PreComposeUpdate(self, ctx);
				}
			}

			// Stage 100 precedes scene stamping. Stage 200 is deferred to composePlayer.
			OSFLocomotionBlackboardV1 bb{};
			{
				OSF_PERF_SCOPE(PerfStage::kComposeCharacterBus);
				populateCommonBb(bb, externalLeaseMask, /*preservePostDriverBits=*/false);
				bb.capsuleVel[0] = mmStatus.smoothedVelX;
				bb.capsuleVel[1] = mmStatus.smoothedVelY;
				bb.capsuleVel[2] = mmStatus.verticalVelZ;
				bb.horizontalSpeedMps = mmStatus.horizontalSpeedMps;
				bb.desiredSpeedMps = mmStatus.desiredSpeedMps;
				bb.gravityScaleG = driverLoaded ? mmStatus.effectiveGravityG : (hasGravityScale ? nativeGravityScale : 1.0f);
				bb.groundDistanceM = mmStatus.groundDistanceM;
				bb.playRate = mmStatus.playRate;
				bb.localTimeSec = mmStatus.localTimeSec;
				bb.clipIndex = mmStatus.clipIndex;
				bb.locomotionActive = mmStatus.active ? 1u : 0u;
				bb.bankMode = mmStatus.bankMode;
				bb.airbornePhase = mmStatus.airbornePhase;
				bb.gait = mmStatus.gait;
				if (mmStatus.inReversalPivot) bb.extFlags |= kOSFBBExt_InReversalPivot;
				bb.landingImpactSpeedMps = mmStatus.landingImpactSpeedMps;
				bb.speedScale = driverLoaded ? mmStatus.speedScale : 1.0f;
				bb.groundNormal[0] = mmStatus.groundNormal[0];
				bb.groundNormal[1] = mmStatus.groundNormal[1];
				bb.groundNormal[2] = mmStatus.groundNormal[2];
				bb.slopeGrade = mmStatus.slopeGrade;
				bb.visualHeadingRad = driverLoaded ? mmStatus.visualHeadingRad : player->data.angle.z;
				const bool boostPackNow = driverLoaded
					? mmStatus.boostPackActive
					: (hasSyncJumpState && syncJumpState == 3);
				if (boostPackNow)            bb.extFlags2 |= kOSFBBExt2_BoostPackActive;
				if (mmStatus.isHeavyLanding) bb.extFlags2 |= kOSFBBExt2_HeavyLanding;
				if (mmStatus.justTouchedDown) bb.extFlags2 |= kOSFBBExt2_JustTouchedDown;
				bus.Core().PublishBlackboardForFrame(bb, hasEngineFrameStamp, false);
				bus.DispatchPoseStage(kOSFPoseStage_PostLocomotion, player, self, bb, actorRootPtr);
				if (driverLoaded && !mmStatus.active &&
				    (externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) {
					driver.CaptureExternalHandbackPose(self, nowSec, bb.simDtSec);
				}
			}

			State::InterOp::FlushQueuedHudNotices();
#if OSF_LOCOMOTION_PROFILING
			playerHookScope.FinishNow();
#endif
#if !OSF_LOCOMOTION_DEV_TELEMETRY
#if OSF_LOCOMOTION_PROFILING
			const std::int64_t origStart = perfOn ? RuntimeProfiler::NowTicks() : 0;
			std::uint64_t origResult = 0;
			{
				OSF_PERF_SCOPE(PerfStage::kHookModelNodeOrigCompose);
				origResult = composePlayer(bb);
			}
			if (perfOn) {
				RuntimeProfiler::GetSingleton().AttachOrigComposeToRecentFrame(RuntimeProfiler::NowTicks() - origStart);
			}
			return origResult;
#else
			return composePlayer(bb);
#endif
#else
			if (!capturing) {
				const std::int64_t origStart = perfOn ? RuntimeProfiler::NowTicks() : 0;
				std::uint64_t origResult = 0;
				{
					OSF_PERF_SCOPE(PerfStage::kHookModelNodeOrigCompose);
					origResult = composePlayer(bb);
				}
				if (perfOn) {
					RuntimeProfiler::GetSingleton().AttachOrigComposeToRecentFrame(RuntimeProfiler::NowTicks() - origStart);
				}
				return origResult;
			}

			const std::int64_t telemPreTicks = perfOn ? RuntimeProfiler::NowTicks() : 0;

			std::optional<RigMath::Transform> preLFootFk;
			std::optional<RigMath::Transform> preRFootFk;
			std::uint16_t lFootIdx = UINT16_MAX;
			std::uint16_t rFootIdx = UINT16_MAX;
			std::uint16_t hipsIdx = UINT16_MAX;
			std::array<std::uint16_t, kBoneTraceBoneCount> trackedRigIdx{};
			trackedRigIdx.fill(UINT16_MAX);

			{
				std::scoped_lock l{ g_session.lock };
				EnsureBonesBound(g_session.bones, self);
				lFootIdx = g_session.bones.lFoot;
				rFootIdx = g_session.bones.rFoot;
				hipsIdx = g_session.bones.cHips;
				trackedRigIdx = g_session.bones.trackedRig;
			}

			// Read the pinned root and final locals after all pose writers, including
			// the shared API. The driver's earlier preRoot can precede a scene pin.
			auto captureFinal = [&] {
				if (!actorRootPtr || !self->rig || !self->rig->local ||
					!self->rig->local->data || !self->rig->parents) return;
				const auto finalRoot = RigMath::ReadNiTransform(actorRootPtr);
				if (!finalRoot) return;
				const std::uint32_t rootCount = static_cast<std::uint32_t>(self->rootGroupA) + self->rootGroupB;
				if (rootCount > 0) {
					const float* locals = reinterpret_cast<const float*>(self->rig->local->data);
					if (lFootIdx < self->rigBoneCount) {
						preLFootFk = RigMath::ComposeBoneWorld(locals, self->rig->parents, self->rig->order,
							rootCount, self->rigBoneCount, lFootIdx, *finalRoot);
					}
					if (rFootIdx < self->rigBoneCount) {
						preRFootFk = RigMath::ComposeBoneWorld(locals, self->rig->parents, self->rig->order,
							rootCount, self->rigBoneCount, rFootIdx, *finalRoot);
					}
				}
			};

			// Run Starfield's unmodified compose so rig->world is freshly populated from rig->local.
			const std::int64_t origStart = perfOn ? RuntimeProfiler::NowTicks() : 0;
			if (perfOn) {
				RuntimeProfiler::GetSingleton().RecordTicks(PerfStage::kComposeTelemetryCapture, origStart - telemPreTicks);
			}
			std::uint64_t result = 0;
			{
				OSF_PERF_SCOPE(PerfStage::kHookModelNodeOrigCompose);
				result = composePlayer(bb, [](void* ctx) {
					(*static_cast<decltype(captureFinal)*>(ctx))();
				}, &captureFinal);
			}
			if (perfOn) {
				RuntimeProfiler::GetSingleton().AttachOrigComposeToRecentFrame(RuntimeProfiler::NowTicks() - origStart);
			}

			if (!Observer::IsCapturing()) return result;
			OSF_PERF_SCOPE(PerfStage::kComposeTelemetryCapture);

			RigMath::TelemetryRow row{};
			row.marker = input.markerId;
			row.moveX = input.moveX;
			row.moveY = input.moveY;
			row.sprintHeld = input.IsHeld(Input::Action::kSprint) ? 1u : 0u;
			row.jumpHeld = input.IsHeld(Input::Action::kJump) ? 1u : 0u;
			row.crouchHeld = input.IsHeld(Input::Action::kSneak) ? 1u : 0u;
			row.activateHeld = input.IsHeld(Input::Action::kActivate) ? 1u : 0u;
			row.drawHeld = input.IsHeld(Input::Action::kDraw) ? 1u : 0u;
			if (input.lastChangeNs > 0 && nowNs >= input.lastChangeNs) {
				row.msSinceInputChange = static_cast<float>(nowNs - input.lastChangeNs) * 1e-6f;
			}

			row.cameraState = camState;
			row.cameraYawRad = camYaw;
			row.weaponState = weaponState;
			row.osfSceneActive = osfSceneActive ? 1u : 0u;
			row.gvIsFirstPerson = gvIsFirstPerson;

			row.mmActive = mmStatus.active ? 1u : 0u;
			row.mmClip = mmStatus.clipIndex;
			row.mmFrame = mmStatus.localFrame;
			row.mmRate = mmStatus.playRate;
			row.speedScale = mmStatus.speedScale;
			row.mmLowerOwner = mmStatus.lowerOwner;
			row.mmUpperOwner = mmStatus.upperOwner;
			row.mmYieldReason = mmStatus.yieldReason;

			row.gravityG = mmStatus.effectiveGravityG;
			row.landImpactMps = mmStatus.landingImpactSpeedMps;
			row.pelvisDynMm = mmStatus.secondary.pelvisDynMm;
			row.toeBendDegL = mmStatus.secondary.toeBendDegL;
			row.toeBendDegR = mmStatus.secondary.toeBendDegR;
			row.posturePitchDeg = mmStatus.secondary.posturePitchDeg;
			row.slopeRollDeg = mmStatus.secondary.slopeRollDeg;
			row.mmMicroStep = mmStatus.secondary.isMicroStep ? 1u : 0u;
#if defined(OSF_PRIVATE_WALL) || (defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH)
			row.wallBrace = mmStatus.secondary.wallBrace;
			row.wallBlocked = mmStatus.secondary.wallBlocked;
#endif
#if defined(OSF_PRIVATE_WALL)
			std::copy_n(mmStatus.secondary.wallStudy, 32, row.wallStudy);
			row.steps = Audio::Footsteps::ReadStepCounts();
#endif
			row.movement = authMotion.trace;
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
			{
				std::scoped_lock lock{ controllerTraceLock };
				row.controller = lastControllerTrace;
			}
#endif

			row.capsulePos = { rootNode->world.translate.x, rootNode->world.translate.y, rootNode->world.translate.z };
			row.logicalPos = { player->data.location.x, player->data.location.y, player->data.location.z };
			row.headingRad = player->data.angle.z;

			// Read native locomotion graph variables via proven IAnimationGraphManagerHolder slots.
			if (const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
				const auto& vars = VarNames();
				float fv = 0.0f;
				std::int32_t iv = 0;
				if (holder->GetGraphVariableImplFloat(vars.speed, fv)) row.gvSpeed = fv;
				if (holder->GetGraphVariableImplFloat(vars.currentSpeed, fv)) row.gvCurrentSpeed = fv;
				if (holder->GetGraphVariableImplFloat(vars.direction, fv)) row.gvDirection = fv;
				if (holder->GetGraphVariableImplFloat(vars.directionSmoothed, fv)) row.gvDirectionSmoothed = fv;
				if (holder->GetGraphVariableImplInt(vars.sprintState, iv)) row.gvSprintState = iv;
				if (holder->GetGraphVariableImplInt(vars.idleLocomotion, iv)) row.gvIdleLocomotion = iv;
			}

			// Read freshly composed post-compose rig->world foot/hips positions.
			const auto actorWorld = RigMath::ReadNiTransform(reinterpret_cast<const float*>(&rootNode->world));
			if (self->rig && self->rig->world && self->rig->world->data) {
				const auto* worldBuf = self->rig->world->data;
				if (lFootIdx < self->rigBoneCount) {
					const auto& t = worldBuf[lFootIdx].translate;
					row.lFootWorld = { t.x, t.y, t.z };
					if (actorWorld) row.lFootLocal = RigMath::InversePoint(*actorWorld, row.lFootWorld);
					if (preLFootFk) row.preFkErrL = RigMath::Length(preLFootFk->pos - row.lFootWorld);
				}
				if (rFootIdx < self->rigBoneCount) {
					const auto& t = worldBuf[rFootIdx].translate;
					row.rFootWorld = { t.x, t.y, t.z };
					if (actorWorld) row.rFootLocal = RigMath::InversePoint(*actorWorld, row.rFootWorld);
					if (preRFootFk) row.preFkErrR = RigMath::Length(preRFootFk->pos - row.rFootWorld);
				}
				if (hipsIdx < self->rigBoneCount && actorWorld) {
					const auto& t = worldBuf[hipsIdx].translate;
					row.hipsLocal = RigMath::InversePoint(*actorWorld, { t.x, t.y, t.z });
				}
				if (boneTracePtr) {
					constexpr auto s3 = static_cast<std::size_t>(BoneTraceStage::kFinalWorld);
					std::uint32_t mask3 = 0u;
					for (std::size_t b = 0; b < kBoneTraceBoneCount; ++b) {
						const std::uint16_t rIdx = trackedRigIdx[b];
						if (rIdx < self->rigBoneCount) {
							FillPoseFromNiMatrix16(reinterpret_cast<const float*>(&worldBuf[rIdx]), boneTracePtr->stages[s3][b]);
							mask3 |= (1u << static_cast<std::uint32_t>(b));
						}
					}
					boneTracePtr->validBoneMask[s3] = mask3;
					if (mask3 != 0u) {
						boneTracePtr->flags |= BoneTraceFlags::kHasStage3;
					}
				}
			}

			bool autoStop = false;
			{
				std::scoped_lock l{ g_session.lock };
				if (captureWorld != g_captureWorld.load()) return result;
				const bool recording = Observer::IsRecording();
				if (!recording && !g_session.history) return result;
				if (g_session.hasPrev) {
					if (nowNs <= g_session.prevFrameNs) return result;
					row.dt = static_cast<float>(nowNs - g_session.prevFrameNs) * 1e-9f;
					if (row.dt > 1e-4f && row.dt < 0.25f) {
						row.velX = (row.capsulePos.x - g_session.prevCapsulePos.x) / row.dt;
						row.velY = (row.capsulePos.y - g_session.prevCapsulePos.y) / row.dt;
						row.speedXY = std::hypot(row.velX, row.velY);
						row.lFootSpeedXY = RigMath::LengthXY(row.lFootWorld - g_session.prevLFootWorld) / row.dt;
						row.rFootSpeedXY = RigMath::LengthXY(row.rFootWorld - g_session.prevRFootWorld) / row.dt;
					}
				}
				g_session.prevFrameNs = nowNs;
				g_session.prevCapsulePos = row.capsulePos;
				g_session.prevLFootWorld = row.lFootWorld;
				g_session.prevRFootWorld = row.rFootWorld;
				g_session.hasPrev = true;

				if (recording) {
					if (g_session.rows.empty()) g_session.startNs = nowNs;
					row.frame = static_cast<std::uint32_t>(g_session.rows.size());
					row.timeSec = static_cast<double>(nowNs - g_session.startNs) * 1e-9;
					g_session.slipTracker.Update(
						row.dt, row.speedXY, row.capsulePos.z,
						row.lFootWorld, row.rFootWorld, row.preFkErrL, row.preFkErrR);
					g_session.rows.push_back(row);
					autoStop = g_session.rows.size() >= kMaxRecordedRows;
				}
				if (boneTracePtr) {
					auto& bt = *boneTracePtr;
					bt.timeSec = row.timeSec;
					bt.frameIndex = row.frame;
					bt.marker = row.marker;
					if (row.mmActive != 0u) bt.flags |= BoneTraceFlags::kMmActive;
					bt.clipIndex = row.mmClip;
					bt.wallDtSec = row.dt;
					bt.filterDtSec = authMotion.hasSimDt ? authMotion.simDt : 0.0f;
					bt.localFrame = row.mmFrame;
					bt.playRate = row.mmRate;
					bt.speedXY = row.speedXY;
					bt.cmdSpeedXY = std::hypot(row.movement.cmdVelX, row.movement.cmdVelY);
					bt.actorHeadingRad = row.headingRad;
					bt.cameraYawRad = row.cameraYawRad;
					FillPoseFromNiMatrix16(reinterpret_cast<const float*>(&rootNode->world), bt.actorRoot);
					bt.actorRootScale = rootNode->world.scale;
					bt.bankMode = mmStatus.bankMode;
					bt.gait = mmStatus.gait;
					bt.engineFrameStamp = hasEngineFrameStamp ? engineFrameStamp : 0u;
					bt.replayCountSincePrev = g_pendingReplayCount.exchange(0u, std::memory_order_relaxed);
					if (g_session.history) g_session.history->Push(nowNs, row, bt);
					if (recording && g_session.boneFrames.size() < kMaxBoneFrames) {
						g_session.boneFrames.push_back(bt);
					}
				}
			}

			if (autoStop) {
				Observer::StopAndFlush("max-row-cap");
			}
			return result;
#endif
		}

		struct ModelNodeUpdate
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Compose] BGSModelNode::Update", kBGSModelNodeVtbl, 2, Modified };
				return hook;
			}

			static std::uint64_t Standalone(RE::BGSModelNode* model, void* parent, void* data, void* output,
				const Compose::FinalLayer* layer)
			{
				return g_compose.Compose(model, nullptr, parent, layer, [&] {
					return Original()(model, parent, data, output);
				});
			}

			static std::uint64_t Modified(RE::BGSModelNode* model, void* parent, void* data, void* output)
			{
				return DriveModel(model, parent, data, output, &Standalone);
			}
		};
	}

	void Observer::SetRawLayoutSupport(bool supported) noexcept
	{
		g_rawLayoutSupported.store(supported, std::memory_order_relaxed);
	}

	bool Observer::InstallHook()
	{
		if (g_hookInstalled) {
			return true;
		}
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Telemetry] Raw 1.16.244.0 layout unsupported — refusing BGSModelNode::Update hook");
			return false;
		}
		if (!IsPrimaryVtable(kBGSModelNodeVtbl)) {
			REX::ERROR("[Telemetry] AddressLib ID {} is not BGSModelNode primary vtable — refusing hook",
				kBGSModelNodeVtbl.id());
			return false;
		}
		const auto animation = REX::W32::GetModuleHandleW(L"OSF Animation.dll");
		const auto attach = animation ? reinterpret_cast<Compose::Attach>(
			REX::W32::GetProcAddress(animation, Compose::kAttach)) : nullptr;
		if (attach) {
			if (!attach(&DriveModel)) {
				REX::ERROR("[Compose] Animation refused shared hook registration");
				return false;
			}
			REX::INFO("[Compose] BGSModelNode::Update owner: Animation (shared)");
		} else {
			// Resolve the standalone predecessor only after ruling out Animation ownership.
			auto& hook = ModelNodeUpdate::Original();
			if (!hook.Init() || !hook.Enable()) {
				REX::ERROR("[Compose] Failed to install BGSModelNode::Update hook");
				return false;
			}
			if (animation) {
				REX::WARN("[Compose] Legacy Animation hook chain. Update Animation to enable final compose callbacks.");
			} else {
				REX::INFO("[Compose] BGSModelNode::Update owner: Locomotion (standalone)");
			}
		}
		// Actor::IsSneaking is ID zero on this pin. The verified worker is optional.
		const auto sneak = reinterpret_cast<ActorIsSneaking_t>(State::OptionalBinding::Code(kActorIsSneakingId));
		g_nativeIsSneakingFn.store(sneak, std::memory_order_release);
		if (!sneak) {
			REX::WARN("[Telemetry] Native sneak query unavailable, using animation graph flags");
		}
		g_hookInstalled = true;
		return true;
	}

	bool Observer::IsRecording() noexcept
	{
#if OSF_LOCOMOTION_DEV_TELEMETRY
		return g_recording.load(std::memory_order_relaxed);
#else
		return false;
#endif
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
	bool Observer::IsCapturing() noexcept
	{
		return g_historyEnabled.load(std::memory_order_relaxed) || IsRecording();
	}

	void Observer::EnableHistory() noexcept
	{
		try {
			std::scoped_lock lock{ g_session.lock };
			g_session.history.emplace();
			g_historyEnabled.store(true);
		} catch (const std::bad_alloc&) {
			REX::ERROR("[Telemetry] Insufficient memory for recent capture history");
			return;
		}
		REX::INFO("[Telemetry] Rolling three-second movement and pose history enabled");
	}

	void Observer::SaveRecent() noexcept
	{
		if (g_savingRecent.exchange(true)) {
			State::InterOp::QueueHudNotice("OSF Locomotion: Previous capture still saving, try again");
			return;
		}
		const auto triggerNs = NowNs();
		try {
			auto job = std::make_unique<RecentWrite>();
			job->triggerNs = triggerNs;
			job->frames.rows.reserve(RecentCapture::kCapacity);
			job->frames.bones.reserve(RecentCapture::kCapacity);
			{
				std::scoped_lock lock{ g_session.lock };
				job->world = g_captureWorld.load();
				if (g_session.history) g_session.history->CopyWindow(triggerNs, job->frames);
			}
			if (job->frames.rows.empty()) {
				State::InterOp::QueueHudNotice("OSF Locomotion: No recent gameplay frames");
				g_savingRecent.store(false);
				return;
			}
			auto* context = job.release();
			if (::TrySubmitThreadpoolCallback(WriteRecent, context, nullptr)) return;
			const auto error = ::GetLastError();
			job.reset(context);
			REX::ERROR("[Telemetry] Cannot queue recent capture: {}", error);
		} catch (const std::bad_alloc&) {
			REX::ERROR("[Telemetry] Insufficient memory to copy recent capture");
		}
		g_savingRecent.store(false);
		State::InterOp::QueueHudNotice("OSF Locomotion: Could not save recent capture");
	}
#endif

	void Observer::RefreshPlayerModelCache() noexcept
	{
		auto* player = RE::PlayerCharacter::GetSingleton();
		if (player) {
			bool sneakingNow = false;
			if (auto* sneakFn = g_nativeIsSneakingFn.load(std::memory_order_acquire); sneakFn && player->currentProcess) {
				sneakingNow = sneakFn(player);
			} else {
				sneakingNow = QueryGraphSneakingFallback(static_cast<const RE::IAnimationGraphManagerHolder*>(player));
			}
			g_cachedPlayerSneaking.store(sneakingNow, std::memory_order_relaxed);
			g_hasCachedPlayerSneaking.store(true, std::memory_order_release);
			Movement::Directional::SetSneaking(sneakingNow);
		} else {
			g_cachedPlayerSneaking.store(false, std::memory_order_relaxed);
			g_hasCachedPlayerSneaking.store(false, std::memory_order_release);
		}
		RE::BSFadeNode* root = nullptr;
		auto* model = ResolvePlayerModelNode(player, &root);
		if (model) {
			if (g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				const auto ownerHandle = *reinterpret_cast<const std::uint32_t*>(
					reinterpret_cast<const std::byte*>(model) + kModelNodeOwnerHandleOffset);
				if (ownerHandle != 0u) {
					g_cachedPlayerOwnerHandle.store(ownerHandle, std::memory_order_relaxed);
				}
			}
			g_cachedPlayerModelNode.store(model, std::memory_order_release);
		} else if (!player) {
			g_cachedPlayerModelNode.store(nullptr, std::memory_order_release);
		}
	}

	void Observer::InvalidatePlayerModelCache() noexcept
	{
		g_cachedPlayerModelNode.store(nullptr, std::memory_order_release);
		g_cachedPlayerOwnerHandle.store(0u, std::memory_order_relaxed);
		g_cachedPlayerSneaking.store(false, std::memory_order_relaxed);
		g_hasCachedPlayerSneaking.store(false, std::memory_order_release);
		g_graphVarCache.Reset();
		g_prevSliding.store(false);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		{
			std::scoped_lock lock{ g_session.lock };
			++g_captureWorld;
			if (g_session.history) g_session.history->Clear();
			g_session.hasPrev = false;
			g_session.bones = {};
			g_pendingReplayCount.store(0u);
		}
#endif
		std::scoped_lock l{ g_spacesuitProbe.lock };
		g_spacesuitProbe.fastValid.store(false, std::memory_order_release);
		g_spacesuitProbe.rootNode = nullptr;
		g_spacesuitProbe.modelNode = nullptr;
		g_spacesuitProbe.hasResult = false;
		g_spacesuitProbe.wearingSpacesuit = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_spacesuitProbe.logCount = 0;
#endif
	}

	void Observer::ToggleRecording()
	{
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (g_recording.load(std::memory_order_relaxed)) {
			StopAndFlush("F7-toggle");
			return;
		}
		{
			std::scoped_lock l{ g_session.lock };
			g_session.rows.clear();
			g_session.rows.reserve(kInitialRowReserve);
			g_session.boneFrames.clear();
			g_session.boneFrames.reserve(kInitialBoneReserve);
			g_session.slipTracker.Reset();
			g_session.hasPrev = false;
			g_pendingReplayCount.store(0u, std::memory_order_relaxed);
		}
		Input::ResetState();
		if (!ProfilerHost::IsIpcManagedSession()) {
			RuntimeProfiler::GetSingleton().StartSession(ProfilerMode::kStats, "f7-session");
		}
		g_recording.store(true, std::memory_order_release);
		REX::INFO("[Telemetry] Recording + RuntimePerfProfiler STARTED (Stride={}, OSFAnimation={})",
			State::InterOp::IsStridePresent() ? "yes" : "no",
			State::InterOp::IsOSFAnimationPresent() ? "yes" : "no");
		State::InterOp::ShowHudNotice("OSF Locomotion: Recording + PerfAudit started (F7 stop, F8 marker)");
#endif
	}

	void Observer::StopAndFlush(const char* reason)
	{
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (!g_recording.exchange(false, std::memory_order_acq_rel)) {
			return;
		}
		const PerfSnapshot perfSnap = ProfilerHost::IsIpcManagedSession()
			? RuntimeProfiler::GetSingleton().Snapshot(/*stopSession=*/false, reason ? reason : "f7-stop")
			: RuntimeProfiler::GetSingleton().StopAndSnapshot(reason ? reason : "f7-stop");

		std::vector<RigMath::TelemetryRow> captured;
		std::vector<BoneTraceFrame>        capturedBones;
		RigMath::FootSlipTracker           stats;
		{
			std::scoped_lock l{ g_session.lock };
			captured.swap(g_session.rows);
			capturedBones.swap(g_session.boneFrames);
			stats = g_session.slipTracker;
		}

		if (captured.empty()) {
			REX::INFO("[Telemetry] Recording stopped ({}): 0 frames captured", reason ? reason : "?");
			State::InterOp::ShowHudNotice("OSF Locomotion: Recording stopped (0 frames)");
			return;
		}

		const auto path = ResolveCaptureDirectory() / ("locomotion_" + Timestamp() + ".csv");
		if (!WriteCaptureCsv(path, captured)) {
			REX::ERROR("[Telemetry] Capture write failed for '{}'", path.string());
			return;
		}

		if (!capturedBones.empty()) {
			auto bonesPath = path;
			std::string stem = bonesPath.stem().string();
			if (stem.starts_with("locomotion_")) {
				stem = "bones_" + stem.substr(11);
			} else {
				stem += "_bones";
			}
			bonesPath.replace_filename(stem + ".bin");
			if (WriteBoneTraceFile(bonesPath, capturedBones)) {
				const double sizeMb = static_cast<double>(sizeof(BoneTraceHeader) + capturedBones.size() * sizeof(BoneTraceFrame)) / (1024.0 * 1024.0);
				REX::INFO("[Telemetry] Saved per-frame bone trace ({} frames, {:.2f} MB) -> '{}'",
					capturedBones.size(), sizeMb, bonesPath.string());
			} else {
				REX::ERROR("[Telemetry] Failed to write bone trace to '{}'", bonesPath.string());
			}
		}

		if (perfSnap.playerFrames > 0u || !perfSnap.stages.empty()) {
			auto perfPath = path;
			std::string stem = perfPath.stem().string();
			if (stem.starts_with("locomotion_")) {
				stem = "perf_" + stem.substr(11);
			} else {
				stem += "_perf";
			}
			perfPath.replace_filename(stem + ".json");
			if (RuntimeProfiler::WriteJson(perfSnap, perfPath)) {
				REX::INFO("[PerfAudit] Saved runtime profile -> '{}'", perfPath.string());
			}
			const std::string summary = RuntimeProfiler::FormatLogSummary(perfSnap);
			std::istringstream iss(summary);
			std::string line;
			while (std::getline(iss, line)) {
				if (!line.empty()) {
					REX::INFO("{}", line);
				}
			}
		}

		const auto left = stats.Left();
		const auto right = stats.Right();
		REX::INFO(
			"[Telemetry] Recording SAVED ({}): {} frames ({:.2f}s) -> '{}' | "
			"peakSpeed={:.2f} m/s | maxPreFkErr={:.4f} m | "
			"L_Foot planted={} win={} maxWinDrift={:.1f} cm peakSlip={:.2f} m/s | "
			"R_Foot planted={} win={} maxWinDrift={:.1f} cm peakSlip={:.2f} m/s",
			reason ? reason : "?",
			captured.size(), captured.back().timeSec, path.string(),
			stats.PeakCapsuleSpeedMps(), stats.MaxPreFkErrM(),
			left.plantedFrames, left.contactWindows, left.maxWindowDriftM * 100.0f, left.peakSlipSpeedMps,
			right.plantedFrames, right.contactWindows, right.maxWindowDriftM * 100.0f, right.peakSlipSpeedMps);

		State::InterOp::ShowHudNotice("OSF Locomotion: Capture saved");
#else
		(void)reason;
#endif
	}
}

extern "C" __declspec(dllexport) bool __cdecl OSF_RegisterComposeV1(
	OSF::API::PreComposeCallbackV1 pre, OSF::API::PostComposeCallbackV1 post, void* userData) noexcept
{
	try {
		// Older Animation builds can still stamp after us, so never promise
		// final-pose ordering through the standalone path when Animation is present.
		if (auto animation = REX::W32::GetModuleHandleW(L"OSF Animation.dll")) {
			auto add = reinterpret_cast<OSF::API::RegisterComposeV1>(
				REX::W32::GetProcAddress(animation, OSF::API::kRegisterComposeV1));
			return add && add(pre, post, userData);
		}
		return OSF::Locomotion::State::InterOp::GameplayReady() &&
			OSF::Locomotion::Telemetry::g_compose.Register(pre, post, userData);
	} catch (...) {
		static std::atomic_flag reported{};
		if (!reported.test_and_set()) REX::WARN("[Compose] Subscriber registration failed");
		return false;
	}
}
