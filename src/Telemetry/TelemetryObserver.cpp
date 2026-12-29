#include "Telemetry/TelemetryObserver.h"

#include "API/CharacterBus.h"
#include "API/ComposeCallbacks.h"
#include "API/ComposeRelay.h"
#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalController.h"
#include "State/ActorState.h"
#include "State/EngineBindings.h"
#include "State/InterOp.h"
#include "Telemetry/CaptureRecorder.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/PlayerStateProbe.h"
#include "Telemetry/RigMath.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/SpacesuitProbe.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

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

		constexpr auto           kBGSModelNodeVtbl = RE::VTABLE::BGSModelNode[0];
		constexpr std::ptrdiff_t kUpdateDataFrameStampOffset = 0x44;
		constexpr std::ptrdiff_t kModelNodeOwnerHandleOffset = 0x88;  // verified 1.16.244.0 @ 0x14064e7c7

		constexpr REL::ID kActorIsSneakingId{ 100547 };  // verified 1.16.244.0 RVA 0x18E7660
		using ActorIsSneaking_t = bool (*)(RE::Actor*);

		std::atomic<const RE::BGSModelNode*> g_cachedPlayerModelNode{ nullptr };
		std::atomic<std::uint32_t>           g_cachedPlayerOwnerHandle{ 0u };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t>           g_selfHealLogCount{ 0u };
#endif
		std::atomic<ActorIsSneaking_t>       g_nativeIsSneakingFn{ nullptr };
		std::atomic_bool                     g_cachedPlayerSneaking{ false };
		std::atomic_bool                     g_hasCachedPlayerSneaking{ false };

		// Either the input refresh or the compose hook can see a new model first.
		void CachePlayerModel(const RE::BGSModelNode* model) noexcept
		{
			if (g_cachedPlayerModelNode.load(std::memory_order_acquire) == model) return;
			ResetPlayerStateProbeCache();
			g_cachedPlayerModelNode.store(model, std::memory_order_release);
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

		void PopulateBlackboardCommon(
			OSFLocomotionBlackboardV1&  bb,
			const RE::PlayerCharacter&  player,
			const RE::BSFadeNode&       rootNode,
			const PlayerFrameSample&    s,
			API::CharacterBus&          bus,
			std::uint32_t               engineFrameStamp,
			double                      nowSec,
			std::uint32_t               leaseMask,
			bool                        preservePostDriverBits) noexcept
		{
			const std::uint32_t priorPostBits = preservePostDriverBits
				? (bb.extFlags2 & (kOSFBBExt2_BoostPackActive | kOSFBBExt2_HeavyLanding | kOSFBBExt2_JustTouchedDown))
				: 0u;
			bb.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			bb.engineFrameStamp = engineFrameStamp;
			bb.timestampSec = nowSec;
			bb.capsulePos[0] = rootNode.world.translate.x;
			bb.capsulePos[1] = rootNode.world.translate.y;
			bb.capsulePos[2] = rootNode.world.translate.z;
			bb.headingRad = player.data.angle.z;
			bb.cameraYawRad = s.camYaw;
			bb.cameraPitchRad = s.camPitch;
			bb.weaponState = s.weaponState;
			bb.cameraState = static_cast<std::uint8_t>(s.camState & 0xFFu);

			bb.flags = 0u;
			if (s.gvIsFirstPerson == 1)                                bb.flags |= kOSFBB_FirstPerson;
			if (s.isSneaking)                                          bb.flags |= kOSFBB_Sneaking;
			if (s.isSprinting)                                         bb.flags |= kOSFBB_Sprinting;
			if (s.isInAir || (s.hasSyncJumpState && s.syncJumpState != 0)) bb.flags |= kOSFBB_InAir;
			if (s.isZeroG)                                             bb.flags |= kOSFBB_ZeroG;
			if (s.isSwimming)                                          bb.flags |= kOSFBB_Swimming;
			if (s.isInCover)                                           bb.flags |= kOSFBB_InCover;
			if (s.isMantling)                                          bb.flags |= kOSFBB_Mantling;

			bb.extFlags = 0u;
			if (s.isSliding)           bb.extFlags |= kOSFBBExt_Sliding;
			if (s.isGravDashing)       bb.extFlags |= kOSFBBExt_GravDashing;
			if (s.isExternalGlide)     bb.extFlags |= kOSFBBExt_ExternalGlide;
			if (s.isSittingOrSleeping) bb.extFlags |= kOSFBBExt_SittingOrSleep;
			if (s.wearingSpacesuit)    bb.extFlags |= kOSFBBExt_WearingSpacesuit;
			if (s.osfSceneActive)      bb.extFlags |= kOSFBBExt_OSFSceneActive;

			bb.activeLeaseMask = leaseMask;
			bb.simDtSec = s.movement.motion.hasSimDt ? s.movement.motion.simDt : 0.0f;
			bb.inputMoveX = s.input.moveX;
			bb.inputMoveY = s.input.moveY;
			bb.inputFlags = s.inputFlags;
			bb.externalMoveDriveActive = bus.QueryActiveMovementDrive().active ? 1u : 0u;

			const auto havokContact = Movement::Directional::ReadPlayerHavokContact();
			bb.havokWallContact = (havokContact.valid && havokContact.wallContact) ? 1u : 0u;
			bb.havokCapsuleRadiusM = havokContact.valid ? havokContact.capsuleRadiusM : 0.35f;
			bb.havokWallNormal[0] = havokContact.wallNormal[0];
			bb.havokWallNormal[1] = havokContact.wallNormal[1];
			bb.havokWallNormal[2] = havokContact.wallNormal[2];
			if (!preservePostDriverBits) {
				bb.visualHeadingRad = player.data.angle.z;
			}

			bb.extFlags2 = priorPostBits;
			if (s.hasSyncJumpState && s.syncJumpState == 3)          bb.extFlags2 |= kOSFBBExt2_BoostPackActive;
			if (bus.QueryTeleportCarry(false).active)                bb.extFlags2 |= kOSFBBExt2_TeleportCarryActive;
			if (s.movement.camera.scannerOpen)                                       bb.extFlags2 |= kOSFBBExt2_ScannerOpen;
			if (s.isClimbingLadder)                                  bb.extFlags2 |= kOSFBBExt2_ClimbingLadder;
			if (s.isStaggered)                                       bb.extFlags2 |= kOSFBBExt2_Staggered;
			if (s.isBleedingOut)                                     bb.extFlags2 |= kOSFBBExt2_BleedingOut;
			if (s.animObjActive)                                     bb.extFlags2 |= kOSFBBExt2_AnimObjActive;
			if ((leaseMask & kOSFLease_YieldFullBodyPose) != 0u)     bb.extFlags2 |= kOSFBBExt2_ExternalPoseActive;
			if (s.isPowerCasting || s.isGravDashing)                 bb.extFlags2 |= kOSFBBExt2_PowerCasting;
			if (s.isFurnitureExit)                                   bb.extFlags2 |= kOSFBBExt2_FurnitureExit;
			if (s.isPairedAnim)                                      bb.extFlags2 |= kOSFBBExt2_PairedAnim;
			if (s.isWeaponLowered)                                   bb.extFlags2 |= kOSFBBExt2_WeaponLowered;
		}

		// A steered cut turns the body to an enemy and steps any way from there. The strafe legs do the same for a body that
		// faces the camera, so they get its own heading as the camera and its velocity as the stick.
		void FaceSteeredCut(Animation::FrameContext& ctx) noexcept
		{
			constexpr float kWalksBelowMps = 2.4f;
			auto& [settings, motion, steering, camera] = ctx.movement;
			if (!motion.steeredCut || !motion.hasVelocity) return;
			camera.loweredWeapon360 = false;
			ctx.cameraYawRad = ctx.headingRad;
			ctx.isWeaponLowered = ctx.isSprinting = ctx.hasNativeSpeed = false;
			ctx.input.moveX = ctx.input.moveY = 0.0f;
			const float speed = Math::FastHypot(motion.velX, motion.velY);
			steering.walkMode = speed < kWalksBelowMps;
			if (motion.cutWalks && speed > 0.0f) {
				Math::WorldDeltaToActorLocal(motion.velX / speed, motion.velY / speed, ctx.headingRad, ctx.input.moveX, ctx.input.moveY);
			}
		}

		Animation::FrameContext BuildDriverFrameContext(
			RE::PlayerCharacter*                     player,
			const RE::BSFadeNode&                    rootNode,
			const PlayerFrameSample&                 s,
			double                                   nowSec,
			std::uint32_t                            externalLeaseMask,
			const std::optional<RigMath::Transform>& preRoot) noexcept
		{
			Animation::FrameContext ctx{};
			ctx.nowSec = nowSec;
			ctx.movement = s.movement;
			ctx.capsulePos = { rootNode.world.translate.x, rootNode.world.translate.y, rootNode.world.translate.z };
			ctx.headingRad = player->data.angle.z;
			ctx.cameraYawRad = s.camYaw;
			ctx.cameraPitchRad = s.camPitch;
			ctx.cameraState = s.camState;
			ctx.weaponState = s.weaponState;
			ctx.isWeaponLowered = s.isWeaponLowered;
			ctx.isAttackingOrBlocking = s.isAttackingOrBlocking;
			ctx.isFirstPerson = (s.gvIsFirstPerson == 1);
			ctx.inJumpState = s.inJumpState;
			ctx.hasSyncJumpState = s.hasSyncJumpState;
			ctx.syncJumpState = s.syncJumpState;
			ctx.hasIsTouchingGround = s.hasIsTouchingGround;
			ctx.isTouchingGround = s.isTouchingGround;
			ctx.isInAir = s.isInAir;
			ctx.isLandingGraph = s.isLandingGraph;
			ctx.hasGravityScale = s.hasGravityScale;
			ctx.nativeGravityScale = s.nativeGravityScale;
			ctx.hasNativeSpeed = s.hasNativeSpeed;
			ctx.nativeSpeed = s.nativeSpeed;
			ctx.isMantling = s.isMantling;
			ctx.isZeroG = s.isZeroG;
			ctx.isSwimming = s.isSwimming;
			ctx.isClimbingLadder = s.isClimbingLadder;
			ctx.isInCover = s.isInCover;
			ctx.isSliding = s.isSliding;
			ctx.isGravDashing = s.isGravDashing;
			ctx.isExternalGlide = s.isExternalGlide;
			ctx.externalLeaseMask = externalLeaseMask;
			ctx.isSneaking = s.isSneaking;
			ctx.isSprinting = s.isSprinting;
			ctx.isSittingOrSleeping = s.isSittingOrSleeping;
			ctx.furnitureStage = s.furnitureStage;
			ctx.isFurnitureExit = s.isFurnitureExit;
			ctx.isPairedAnim = s.isPairedAnim;
			ctx.isBleedingOut = s.isBleedingOut;
			ctx.isStaggered = s.isStaggered;
			ctx.animObjActive = s.animObjActive;
			ctx.isPowerCasting = s.isPowerCasting;
			ctx.isPowerTargetAim = s.isPowerTargetAim;
			ctx.isScannerOpen = s.movement.camera.scannerOpen;
			ctx.isCarryingObject = State::IsCarryingObject(*player);
			ctx.isWearingSpacesuit = s.wearingSpacesuit;
			ctx.osfBlocksLocomotion = s.osfBlocksLocomotion;
			ctx.hasPreRoot = preRoot.has_value();
			ctx.player = player;
			if (preRoot) ctx.preRoot = *preRoot;
			ctx.input = s.input;
			// Do not suppress a newer direction if the UI caught up after filtering.
			if (s.movement.motion.hasVelocity && s.movement.motion.releasedKey &&
			    s.movement.motion.releasedKey == s.input.held.buttons.ReleaseId()) {
				ctx.input.moveX = ctx.input.moveY = 0.0f;
			}
			FaceSteeredCut(ctx);
			return ctx;
		}

		void PopulatePostDriverBlackboard(
			OSFLocomotionBlackboardV1&     bb,
			const RE::PlayerCharacter&     player,
			const PlayerFrameSample&       s,
			const Animation::DriverStatus& mmStatus,
			bool                           driverLoaded) noexcept
		{
			bb.capsuleVel[0] = mmStatus.smoothedVelX;
			bb.capsuleVel[1] = mmStatus.smoothedVelY;
			bb.capsuleVel[2] = mmStatus.verticalVelZ;
			bb.horizontalSpeedMps = mmStatus.horizontalSpeedMps;
			bb.desiredSpeedMps = mmStatus.desiredSpeedMps;
			bb.gravityScaleG = driverLoaded ? mmStatus.effectiveGravityG : (s.hasGravityScale ? s.nativeGravityScale : 1.0f);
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
			bb.visualHeadingRad = driverLoaded ? mmStatus.visualHeadingRad : player.data.angle.z;
			const bool boostPackNow = driverLoaded
				? mmStatus.boostPackActive
				: (s.hasSyncJumpState && s.syncJumpState == 3);
			if (boostPackNow)             bb.extFlags2 |= kOSFBBExt2_BoostPackActive;
			if (mmStatus.isHeavyLanding)  bb.extFlags2 |= kOSFBBExt2_HeavyLanding;
			if (mmStatus.justTouchedDown) bb.extFlags2 |= kOSFBBExt2_JustTouchedDown;
		}

		std::uint64_t DriveModel(RE::BGSModelNode* self, void* parentTransform,
			void* updateData, void* outputTransform, Compose::ComposeModel compose)
		{
			// Lock-free fast reject for non-player skeletons across parallel worker threads.
#if OSF_LOCOMOTION_PROFILING
			const bool perfOn = RuntimeProfiler::GetSingleton().IsActive();
			const std::int64_t hookStartTicks = perfOn ? RuntimeProfiler::NowTicks() : 0;
#endif
			auto rejectNonPlayer = [&]() -> std::uint64_t {
#if OSF_LOCOMOTION_PROFILING
				if (perfOn) {
					RuntimeProfiler::GetSingleton().RecordTicks(
						PerfStage::kHookModelNodeNonPlayerReject, RuntimeProfiler::NowTicks() - hookStartTicks);
				}
#endif
				return compose(self, parentTransform, updateData, outputTransform, nullptr);
			};

			if (!self || !State::InterOp::GameplayReady()) {
				return rejectNonPlayer();
			}
			const auto* cachedModel = g_cachedPlayerModelNode.load(std::memory_order_acquire);
			bool maybePlayer = (self == cachedModel);
			bool matchedByOwnerHandle = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::uint32_t matchedOwnerHandle = 0u;
#endif
			if (!maybePlayer) {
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
				return rejectNonPlayer();
			}

#if OSF_LOCOMOTION_DEV_TELEMETRY
			const bool capturing = CaptureRecorder::IsCapturing();
			const auto captureWorld = CaptureRecorder::CurrentWorld();
#endif
			auto& driver = Animation::LocomotionDriver::GetSingleton();
			const bool driverLoaded = driver.IsLoaded();
			auto& bus = API::CharacterBus::GetSingleton();

			auto* player = RE::PlayerCharacter::GetSingleton();
			RE::BSFadeNode* rootNode = nullptr;
			auto* playerModel = ResolvePlayerModelNode(player, &rootNode);
			if (!player || !rootNode || playerModel != self) {
				return rejectNonPlayer();
			}
#if OSF_LOCOMOTION_PROFILING
			RuntimeProfiler::ScopedTimer playerHookScope(PerfStage::kHookModelNodePlayerTotal);
#endif
			if (matchedByOwnerHandle) {
				CachePlayerModel(self);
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
			if (updateData) {
				engineFrameStamp = *reinterpret_cast<const std::uint32_t*>(
					reinterpret_cast<const std::byte*>(updateData) + kUpdateDataFrameStampOffset);
				hasEngineFrameStamp = true;
			}

			// The compose owner invokes stage 200 after Animation's blend, root pin and
			// contact edits while this stack frame remains live.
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

			const auto nowNs = Math::NowSteadyNs();
			OSFLocomotionBlackboardV1 replay{};
			if (!bus.Core().BeginCompose(nowNs, isPaused, hasEngineFrameStamp, engineFrameStamp, replay)) {
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (capturing && !isPaused) {
					CaptureRecorder::NoteReplayFrame();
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

			const bool hasCachedSneaking = g_hasCachedPlayerSneaking.load(std::memory_order_acquire);
			DiagLog::Count(DiagLog::kPoseFrame);
			const bool cachedSneaking = hasCachedSneaking ? g_cachedPlayerSneaking.load(std::memory_order_relaxed) : false;
			const PlayerFrameSample sample = ProbePlayerFrame(player, rootNode, self, nowNs, hasCachedSneaking, cachedSneaking);
			bus.Core().SetActionsBlocked(sample.osfBlocksLocomotion);

			std::uint32_t externalLeaseMask = bus.ActiveLeaseMask();
			const float* actorRootPtr = reinterpret_cast<const float*>(parentTransform);
			const double nowSec = static_cast<double>(nowNs) * 1e-9;

			// Action layers can claim the pose using current input before the driver runs.
			if (bus.Core().HasStageLayers(kOSFPoseStage_ActionOverride)) {
				OSF_PERF_SCOPE(PerfStage::kComposeBusActionOverride);
				OSFLocomotionBlackboardV1 preBb{};
				preBb.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
				if (!bus.Core().CopyBlackboard(&preBb)) {
					preBb.groundNormal[2] = 1.0f;
					preBb.speedScale = 1.0f;
					preBb.gravityScaleG = sample.hasGravityScale ? sample.nativeGravityScale : 1.0f;
					preBb.groundDistanceM = -1.0f;
					preBb.clipIndex = -1;
					preBb.visualHeadingRad = player->data.angle.z;
				}
				PopulateBlackboardCommon(preBb, *player, *rootNode, sample, bus, engineFrameStamp, nowSec,
					externalLeaseMask, /*preservePostDriverBits=*/true);
				bus.DispatchPoseStage(kOSFPoseStage_ActionOverride, player, self, preBb, actorRootPtr);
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

			Animation::DriverStatus mmStatus{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
			CaptureRecorder::FrameScratch captureScratch{};
			captureScratch.captureWorld = captureWorld;
			if (capturing) {
				captureScratch.InitBoneTrace();
			}
#endif
			if (driverLoaded) {
				Animation::FrameContext ctx = BuildDriverFrameContext(
					player, *rootNode, sample, nowSec, externalLeaseMask, preRoot);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				ctx.boneTrace = captureScratch.boneTrace;
#endif
				OSF_PERF_SCOPE(PerfStage::kComposeDriverUpdate);
				mmStatus = driver.PreComposeUpdate(self, ctx);
			}

			// Stage 100 precedes scene stamping. Stage 200 is deferred to composePlayer.
			OSFLocomotionBlackboardV1 bb{};
			{
				OSF_PERF_SCOPE(PerfStage::kComposeCharacterBus);
				PopulateBlackboardCommon(bb, *player, *rootNode, sample, bus, engineFrameStamp, nowSec,
					externalLeaseMask, /*preservePostDriverBits=*/false);
				PopulatePostDriverBlackboard(bb, *player, sample, mmStatus, driverLoaded);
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

			auto runOrigCompose = [&](void (*inspect)(void*) = nullptr, void* inspector = nullptr) -> std::uint64_t {
#if OSF_LOCOMOTION_PROFILING
				const std::int64_t origStart = perfOn ? RuntimeProfiler::NowTicks() : 0;
				std::uint64_t origResult = 0;
				{
					OSF_PERF_SCOPE(PerfStage::kHookModelNodeOrigCompose);
					origResult = composePlayer(bb, inspect, inspector);
				}
				if (perfOn) {
					RuntimeProfiler::GetSingleton().AttachOrigComposeToRecentFrame(RuntimeProfiler::NowTicks() - origStart);
				}
				return origResult;
#else
				return composePlayer(bb, inspect, inspector);
#endif
			};

#if !OSF_LOCOMOTION_DEV_TELEMETRY
			return runOrigCompose();
#else
			if (!capturing) {
				return runOrigCompose();
			}

			const std::int64_t telemPreTicks = perfOn ? RuntimeProfiler::NowTicks() : 0;
			CaptureRecorder::PrepareBones(self, captureScratch);

			auto captureFinal = [&] {
				CaptureRecorder::SamplePreComposeFeet(self, actorRootPtr, captureScratch);
			};

			if (perfOn) {
				RuntimeProfiler::GetSingleton().RecordTicks(
					PerfStage::kComposeTelemetryCapture, RuntimeProfiler::NowTicks() - telemPreTicks);
			}
			const std::uint64_t result = runOrigCompose(
				[](void* ctx) { (*static_cast<decltype(captureFinal)*>(ctx))(); }, &captureFinal);

			CaptureRecorder::FinishAndStoreFrame(
				player, rootNode, self, nowNs, hasEngineFrameStamp, engineFrameStamp, sample, mmStatus, captureScratch);
			return result;
#endif
		}

		// The compose owner's driver. A model already driven above a pose layer only
		// needs its final stage and the engine update.
		std::uint64_t DriveOrRelay(RE::BGSModelNode* model, void* parent,
			void* data, void* output, Compose::ComposeModel compose)
		{
			if (const auto layer = Compose::Relay::Take(model)) {
				return compose(model, parent, data, output, *layer);
			}
			return DriveModel(model, parent, data, output, compose);
		}

		template <auto Modified>
		auto& ModelNodeUpdate()
		{
			static REL::THookVFT hook{ "[Compose] BGSModelNode::Update", kBGSModelNodeVtbl, 2, Modified };
			return hook;
		}

		struct StandaloneOwner
		{
			static std::uint64_t Next(RE::BGSModelNode* model, void* parent, void* data, void* output,
				const Compose::FinalLayer* layer)
			{
				return g_compose.Compose(model, nullptr, parent, layer, [&] {
					return ModelNodeUpdate<&Modified>()(model, parent, data, output);
				});
			}

			static std::uint64_t Modified(RE::BGSModelNode* model, void* parent, void* data, void* output)
			{
				return DriveOrRelay(model, parent, data, output, &Next);
			}
		};

		// Null without Animation, and with one too old to share its hook.
		[[nodiscard]] Compose::Attach AnimationAttach()
		{
			const auto animation = REX::W32::GetModuleHandleW(L"OSF Animation.dll");
			return animation ? reinterpret_cast<Compose::Attach>(REX::W32::GetProcAddress(animation, Compose::kAttach)) : nullptr;
		}

		// SFHeels raises COM and adjusts the feet, then calls the previous hook. It
		// installs after Locomotion and Animation, so the locomotion pose would erase
		// those edits. Drive the pose above it and let the owner below finish.
		struct AboveHeels
		{
			static std::uint64_t Next(RE::BGSModelNode* model, void* parent, void* data, void* output,
				const Compose::FinalLayer* layer)
			{
				return Compose::Relay::Forward(model, layer, [&] {
					return ModelNodeUpdate<&Modified>()(model, parent, data, output);
				});
			}

			static std::uint64_t Modified(RE::BGSModelNode* model, void* parent, void* data, void* output)
			{
				return DriveModel(model, parent, data, output, &Next);
			}
		};
	}

	bool Observer::InstallHook()
	{
		const auto sneak = reinterpret_cast<ActorIsSneaking_t>(State::OptionalBinding::Code(kActorIsSneakingId));
		g_nativeIsSneakingFn.store(sneak, std::memory_order_release);
		if (!sneak) {
			REX::WARN("[Telemetry] Native sneak query unavailable, using animation graph flags");
		}
		if (AnimationAttach()) return true;

		auto& hook = ModelNodeUpdate<&StandaloneOwner::Modified>();
		if (!hook.Init() || !hook.Enable()) {
			REX::ERROR("[Compose] Failed to install BGSModelNode::Update hook");
			return false;
		}
		if (REX::W32::GetModuleHandleW(L"OSF Animation.dll")) {
			REX::WARN("[Compose] Legacy Animation hook chain. Update Animation to enable final compose callbacks.");
		} else {
			REX::INFO("[Compose] BGSModelNode::Update owner: Locomotion (standalone)");
		}
		g_hookInstalled = true;
		return true;
	}

	void Observer::JoinAnimation()
	{
		const auto attach = AnimationAttach();
		if (g_hookInstalled || !attach) return;
		if (!attach(&DriveOrRelay)) {
			REX::ERROR("[Compose] Animation refused shared hook registration");
			return;
		}
		REX::INFO("[Compose] BGSModelNode::Update owner: Animation (shared)");
		g_hookInstalled = true;
	}

	bool Observer::IsHooked() noexcept { return g_hookInstalled; }

	void Observer::JoinPoseLayers()
	{
		static bool settled = false;
		if (settled || !g_hookInstalled) return;
		const auto heels = REX::W32::GetModuleHandleW(L"SFHeels.dll");
		if (heels) {
			// Wait until SFHeels owns the slot. Hooking earlier would leave it on top again.
			static const void* checked = nullptr;
			const void* current = reinterpret_cast<void* const*>(kBGSModelNodeVtbl.address())[2];
			if (std::exchange(checked, current) == current) return;
			REX::W32::MEMORY_BASIC_INFORMATION region{};
			if (!REX::W32::VirtualQuery(current, &region, sizeof(region)) || region.allocationBase != heels) return;
			auto& hook = ModelNodeUpdate<&AboveHeels::Modified>();
			if (hook.Init() && hook.Enable()) {
				REX::INFO("[Compose] Applying locomotion before SFHeels");
			} else {
				REX::WARN("[Compose] Could not order the pose before SFHeels. Heel height may be lost while moving.");
			}
		}
		settled = true;
	}

	bool Observer::IsRecording() noexcept { return CaptureRecorder::IsRecording(); }
	void Observer::ToggleRecording() { CaptureRecorder::ToggleRecording(); }
	void Observer::StopAndFlush(const char* reason) { CaptureRecorder::StopAndFlush(reason); }

#if OSF_LOCOMOTION_DEV_TELEMETRY
	bool Observer::IsCapturing() noexcept { return CaptureRecorder::IsCapturing(); }
	void Observer::EnableHistory() noexcept { CaptureRecorder::EnableHistory(); }
	void Observer::SaveRecent() noexcept { CaptureRecorder::SaveRecent(); }
#endif

	bool Observer::HasCachedPlayerModel() noexcept
	{
		return g_cachedPlayerModelNode.load(std::memory_order_acquire) != nullptr;
	}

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
			const auto ownerHandle = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(model) + kModelNodeOwnerHandleOffset);
			if (ownerHandle != 0u) {
				g_cachedPlayerOwnerHandle.store(ownerHandle, std::memory_order_relaxed);
			}
			CachePlayerModel(model);
		} else if (!player) {
			CachePlayerModel(nullptr);
		}
	}

	void Observer::InvalidatePlayerModelCache() noexcept
	{
		g_cachedPlayerModelNode.store(nullptr, std::memory_order_release);
		g_cachedPlayerOwnerHandle.store(0u, std::memory_order_relaxed);
		g_cachedPlayerSneaking.store(false, std::memory_order_relaxed);
		g_hasCachedPlayerSneaking.store(false, std::memory_order_release);
		ResetPlayerStateProbeCache();
#if OSF_LOCOMOTION_DEV_TELEMETRY
		CaptureRecorder::OnWorldReset();
#endif
		InvalidateSpacesuitProbe();
	}
}

std::uint8_t __cdecl OSF::Compose::RegisterCallbacks(
	OSFPreComposeCallbackV1 pre, OSFPostComposeCallbackV1 post, void* userData) noexcept
{
	try {
		if (auto animation = REX::W32::GetModuleHandleW(L"OSF Animation.dll")) {
			auto add = reinterpret_cast<OSF::Compose::Register>(
				REX::W32::GetProcAddress(animation, OSF::Compose::kRegister));
			return add && add(pre, post, userData);
		}
		return OSF::Locomotion::Telemetry::g_hookInstalled &&
			OSF::Locomotion::Telemetry::g_compose.Register(pre, post, userData);
	} catch (...) {
		static std::atomic_flag reported{};
		if (!reported.test_and_set()) REX::WARN("[Compose] Subscriber registration failed");
		return false;
	}
}
