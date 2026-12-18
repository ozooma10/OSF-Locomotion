#include "Movement/DirectionalController.h"

#include "API/CharacterBus.h"
#include "Animation/PoseWarping.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalMath.h"
#include "Movement/GroundPosition.h"
#include "Movement/SmoothMover.h"
#include "State/ActorState.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
#	include "Telemetry/ControllerTrace.h"
#endif

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <intrin.h>
#include <mutex>
#include <optional>
#include <ranges>
#include <string_view>
#include <utility>

namespace OSF::Locomotion::Movement
{
	namespace
	{
		// Verified on 1.16.244.0 with versionlib and exe_query.
		// Actor::IsUsingScreenSpaceMovement (0x141926970) checks the furniture
		// camera (0x141e8f590, cameraStates[21]), weapon states 2..5, combat,
		// aim and bUseScreenSpaceMovement:Controls (ID 923352 at 0x145f44850 + 0x08).
		//
		// The native check misses first person. ThirdPersonState::Update stops
		// on camera exit, so check currentState in each hook. Leave the setting
		// off at startup and outside third person. Clear it and reset movement
		// in ThirdPersonState::End (slot 11), SyncMenuAndCameraState and OnWorldReset.
		constexpr REL::ID        kScreenSpaceSettingId{ 923352 };
		constexpr const char*    kExpectedSettingName = "bUseScreenSpaceMovement:Controls";

		constexpr auto kThirdPersonStateVtbl = RE::VTABLE::ThirdPersonState[0];
		constexpr std::size_t    kThirdPersonIsFreeRotSlot = 22;     // +0xB0 = 0x141e95320 (verified 1.16.244.0)
		constexpr std::ptrdiff_t kTpStateIdOffset = 0x50;
		constexpr std::ptrdiff_t kTpFreeRotXOffset = 0x1E4;
		constexpr std::ptrdiff_t kTpTargetYawOffset = 0x22C;
		constexpr std::ptrdiff_t kTpCurrentYawOffset = 0x230;
		constexpr std::ptrdiff_t kTpPrevFreeRotXOffset = 0x248;
		constexpr std::ptrdiff_t kTpVanityBlendOffset = 0x264;       // vanity camera blend [0..1] (0x141e959b0)
		constexpr std::ptrdiff_t kTpFreeRotEnabledOffset = 0x288;
		constexpr std::ptrdiff_t kTpPrevFreeRotEnabledOffset = 0x289;
		constexpr std::ptrdiff_t kTpScreenSpaceFreeRotOffset = 0x28F;// verified 0x141e94ccc / 0x141e94d81 / 0x141e9a40c / 0x141e9a4a6
		constexpr std::ptrdiff_t kTpIsAimingOffset = 0x290;          // native 3P ADS flag (0x141e95dce / 0x141e95ef9)

		// Mouse look forces camera-relative heading through both virtual and direct calls.
		constexpr auto kPlayerCharacterVtbl = RE::VTABLE::PlayerCharacter[41];
		// Target: PlayerCharacter::ShouldTurnWithCamera (ID 102676, RVA 0x1a338b0)

		constexpr REL::ID        kFilterMovementDataId{ 102905 };

		constexpr REL::ID        kSmoothScreenSpaceTurnId{ 102908 };

		constexpr REL::ID        kYawRateHelperId{ 102708 };

		constexpr REL::ID        kTpCameraNodeUpdateId{ 113343 };

		constexpr REL::ID        kGraphVarsUpdateId{ 102724 };
		constexpr REL::ID        kApplyMovementId{ 82091 };
		constexpr std::ptrdiff_t kApplyMoveShouldTurnOff = 0x4A4;    // 0x1412b0614 (6-byte virtual call [rax+0xbf0])
		constexpr std::ptrdiff_t kApplyMoveShouldTurnLen = 6;

		constexpr REL::ID        kActorCharMoveId{ 1016717 };
		constexpr REL::ID        kCommitMoveHelperId{ 57401 };
		constexpr std::ptrdiff_t kMoveInputAllowVerticalOffset = 0x2A;
		constexpr std::ptrdiff_t kCharCtrlWallNormalOffset = 0x120;  // outward world wall contact normal (float[4]; negated @ 0x141a2ee1c)
		constexpr std::ptrdiff_t kCharCtrlContextOffset = 0x2C0;     // hkpCharacterContext subobject (@ 0x141954131 / 0x1423f17cd)
		constexpr std::ptrdiff_t kCharCtrlStateOffset = 0x2E8;       // hkpCharacterContext::m_currentState (0=OnGround, 2=InAir; @ 0x1402b5f30)
		constexpr std::ptrdiff_t kCharCtrlFlagsOffset = 0x320;       // bhkCharacterController flags (bit 8 / 0x100 = isSupported; @ 0x1423b2656)
		constexpr std::ptrdiff_t kCharCtrlDesiredStateOffset = 0x328;// queued state transition (0=OnGround, 2=InAir, 0xB=none; @ 0x1423ad7b6)
		constexpr std::ptrdiff_t kCharCtrlFallTimeOffset = 0x34C;    // airborne fall timer (zeroed on controlled 3D climb; @ 0x1423f17a8)
		constexpr std::ptrdiff_t kCharCtrlRadiusOffset = 0x3B0;      // live Havok capsule radius in meters (@ 0x141a2efb9)
		constexpr std::ptrdiff_t kCharCtrlWallContactOffset = 0x4B3; // native Havok wall-contact/mantle-ready byte (@ 0x1419543b3 / 0x1423d67af)
		constexpr std::ptrdiff_t kCharCtrlUseFull3DVelOffset = 0x4B4;// native IsMantling / full-3D-velocity byte (@ 0x14195412a / 0x1423ae35e)
		constexpr std::uint32_t  kCharStateOnGround = 0u;
		constexpr std::uint32_t  kCharStateInAir = 2u;
		constexpr std::uint32_t  kCharStateNone = 0xBu;
		constexpr std::uint32_t  kCharFlagSupported = 0x100u;
		constexpr std::uint64_t  kGraphFlagIsMantling = 0x400000000ull;

		constexpr REL::ID        kTryStartMantleCallerId{ 101218 };
		constexpr REL::ID        kInAirUpdateId{ 126402 };
		constexpr REL::ID        kJumpHandlerId{ 82233 };
		constexpr REL::ID        kJetpackStateActiveId{ 96532 };
		constexpr REL::ID        kJetpackEffectId{ 96558 };

		constexpr auto kPlayerApplyMoveVtbl = RE::VTABLE::PlayerCharacter[39];
		constexpr auto kArbiterSetDeltaVtbl = RE::VTABLE::MovementPostUpdateArbiter[2];
		constexpr std::ptrdiff_t kPlayerApplyMoveSubobjOffset = 0x38;

		constexpr auto kPlayerFilterVtbl = RE::VTABLE::PlayerCharacter[0];
		constexpr std::ptrdiff_t kPlayerFilterSubobjectOffset = 0x6A0;
		constexpr std::ptrdiff_t kMovementOutputAngVelZOffset = 0x18;
		constexpr std::ptrdiff_t kMovementOutputSpeedOffset = 0x30;

		constexpr std::ptrdiff_t kMiddleHighIronSightsOffset = 0x518;   // verified 1.16.244.0 @ 0x141a33937 / 0x141e95db6

		// Verified 1.16.244.0 Actor::IsUsingScreenSpaceMovement (AddressLib ID 100943, RVA 0x1926970):
		// Vanilla rejects weaponState in {2..5}. Returning true ONLY for the player while Lowered-Weapon
		// Free-360° is active in kThirdPerson lets all 15 engine screen-space paths (ThirdPersonState
		// free-orbit, FilterMovementData, SmoothScreenSpaceTurn) work with a lowered weapon.
		// First 6 bytes are non-RIP-relative (`push rbx; sub rsp, 0x20`); if another plugin already
		// installed a JMP5/JMP6/JMP14 detour at entry, we chain directly onto its target.
		constexpr REL::ID     kIsUsingScreenSpaceMovementId{ 100943 };
		constexpr std::size_t kIsUsingScreenSpaceStealLen = 6;
		using IsUsingScreenSpace_t = bool (*)(void*);

		// bhkCharProxyController+0x20, 1.16.244.0. The post-step call at
		// 0x1423BE899 supplies the position dispatched at 0x1423BEAFA.
		// Leave the separate query at 0x141B02D85 and all other callers alone.
		constexpr auto kProxyControllerVtbl = RE::VTABLE::bhkCharProxyController[0];
		constexpr REL::ID kActorSyncId{ 125886 };
		constexpr std::ptrdiff_t kActorSyncReturn = 0xCF;
		using ControllerPosition = void(void*, float*, bool);

		std::atomic<std::uintptr_t>                          g_isUsingScreenSpaceGateway{ 0 };
		std::atomic_bool                                     g_isUsingScreenSpaceHooked{ false };
		std::uintptr_t                                       g_applyMoveShouldTurnRetAddr = 0;
		std::atomic_bool                                     g_extDrive3DActive{ false };
		std::atomic_bool                                     g_extDriveLeftGround{ false };
		std::atomic<std::uint64_t>                           g_lastExtDriveActiveNs{ 0 };
		std::atomic<void*>                                   g_cachedPlayerCharCtrl{ nullptr };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t>                           g_ext3DDriveLogCount{ 0u };
#endif
		struct PlayerMove
		{
			bool active = false;
			bool appliedDelta = false;
			bool smoothGround = false;
		};
		thread_local PlayerMove g_playerMove;

		std::uintptr_t                                       g_actorSyncReturn = 0;
		std::atomic<std::uintptr_t>                          g_pendingGroundSync{ 0 };
		std::atomic_bool                                     g_pendingSmoothMove{ false };
		std::uintptr_t                                       g_groundController = 0;  // g_stateLock, identity only
		GroundPosition                                       g_groundPosition;  // g_stateLock

		std::atomic_bool   g_rawLayoutSupported{ false };
		std::atomic_bool   g_settingVerified{ false };
		std::atomic_bool   g_enabled{ true };
		std::atomic_bool   g_rigCompatible{ true };
		std::atomic_bool   g_effectiveDirectionalEnabled{ false };
		std::atomic_bool   g_active{ false };
		std::atomic_bool   g_loweredWeapon360Active{ false };
		std::atomic_bool   g_lowered360Blocked{ false };
		std::atomic_bool   g_interactionFacingBlocked{ false };
		std::atomic_bool   g_combatSmoothActive{ false };
		std::atomic_bool   g_combatAimCatchUpActive{ false };
		std::atomic_bool   g_combatSnapAlignActive{ false };
		std::atomic_bool   g_thirdPersonStateDirty{ false };
		std::atomic_bool   g_scannerOpen{ false };
		std::atomic_bool   g_osfMovementLocked{ false };
		std::atomic_bool   g_nativeMovementOverride{ false };
		std::atomic_bool   g_smoothMoverAllowed{ false };
		std::atomic_bool   g_combatSmoothAllowed{ false };
		std::atomic_bool   g_smoothValid{ false };
		std::atomic_bool   g_walkMode{ false };
		std::atomic_bool   g_sprinting{ false };
		std::atomic_bool   g_sneaking{ false };
		std::atomic_bool   g_powerTargetAimActive{ false };
		std::atomic_bool   g_inReversalBrake{ false };
		std::atomic_bool   g_inReversalPivot{ false };
		std::atomic<float> g_committedTurnSign{ 0.0f };
		std::atomic<float> g_activeTurnSign{ 0.0f };
		std::atomic<float> g_liveSpeedScale{ 1.0f };
		std::atomic_bool   g_groundMovementLocked{ false };
		std::atomic<float> g_desiredTargetSpeed{ -1.0f };
		std::atomic<float> g_velX{ 0.0f };
		std::atomic<float> g_velY{ 0.0f };
		std::atomic<float> g_cmdVelX{ 0.0f };
		std::atomic<float> g_cmdVelY{ 0.0f };
		std::atomic<float> g_camWorldYaw{ 0.0f };
		std::atomic_bool   g_hasCamWorldYaw{ false };
		std::atomic<float> g_camWorldPitch{ 0.0f };
		std::atomic_bool   g_hasCamWorldPitch{ false };
		std::atomic_bool   g_cameraFreeOrbiting{ false };
		std::atomic<float>        g_lastFilterDt{ 1.0f / 60.0f };
		std::atomic<double>       g_qpcInvFreqAtomic{ 0.0 };

		// One physics sample per filter tick. Readers never need the controller lock.
		// Only the writer may nest these locks, always g_stateLock then g_motionLock.
		std::mutex g_motionLock;
		std::int64_t g_lastFilterQpc = 0;
		Directional::AuthoritativeMotionSample g_motion{};
		std::atomic_bool g_hasStopHeading{ false };

		void PublishMotion(std::int64_t qpc, float deltaTime,
			Directional::AuthoritativeMotionSample sample = {}) noexcept
		{
			if (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.08f) {
				sample.hasSimDt = true;
				sample.simDt = deltaTime;
			}
			std::scoped_lock lock{ g_motionLock };
			g_motion = sample;
			g_lastFilterQpc = qpc;
			g_hasStopHeading.store(sample.stopHeading.Active(), std::memory_order_release);
		}

		struct RootMotionSlot
		{
			RootMotionDrive drive{};
			std::int64_t    qpc = 0;
		};
		std::mutex         g_rmLock;
		RootMotionSlot     g_rmSlot{};

		std::mutex             g_stateLock;
		std::uint32_t          g_cachedFeelVersion = 0;
		Config::FeelProfile    g_cachedFeelProfile = Config::FeelProfile::MakePreset(Config::FeelPreset::kResponsive);
		DirectionalMath             g_math;
		GaitSpeedResolver           g_gaitResolver;
		KeyboardReleaseGuard        g_releaseGuard;
		SmoothMover                 g_smoothMover;
		LoweredWeapon360Controller  g_lowered360Ctrl;
		double                      g_qpcInvFreq = 0.0;
		bool                        g_wasScreenSpaceApplied = false;
		bool                        g_was360ActiveIn3P = false;
		bool                        g_wasSmoothDriving = false;

		std::uint64_t NowSteadyNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		struct LoweredPostureVars
		{
			RE::BSFixedString isSighted{ "iIsSighted" };
			RE::BSFixedString sightedRequested{ "iSightedRequested" };
			RE::BSFixedString isGunDown{ "iIsGunDown" };
			RE::BSFixedString syncGunDown{ "iSyncGunDown" };
			RE::BSFixedString syncRelaxedReadyAlert{ "iSyncRelaxedReadyAlert" };
			RE::BSFixedString isReloading{ "bIsReloading" };
			RE::BSFixedString isEquipping{ "bIsEquipping" };
			RE::BSFixedString attackState{ "iAttackState" };
			RE::BSFixedString isBlindFiring{ "iIsBlindFiring" };
		};

		const LoweredPostureVars& PostureVarNames()
		{
			// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
			static const auto* const instance = new LoweredPostureVars();
			return *instance;
		}

		struct WeaponPostureProbe
		{
			bool isWeaponLowered = false;
			bool combatGraphBusy = false;
		};

		static_assert(offsetof(RE::Actor, currentProcess) == 0x228);
		static_assert(offsetof(RE::AIProcess, middleHigh) == 0x08);

		const RE::MiddleHighProcessData* MiddleHigh(const RE::PlayerCharacter* player) noexcept
		{
			if (!player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) return nullptr;
			const auto* process = player->currentProcess;
			return process ? process->middleHigh : nullptr;
		}

		bool ProbePlayerNativeAiming(const RE::PlayerCharacter* player) noexcept
		{
			const auto* data = MiddleHigh(player);
			// The native iron-sights word is distinct from the exposed aimingTarget flag.
			return data && *reinterpret_cast<const std::int32_t*>(
				reinterpret_cast<const std::byte*>(data) + kMiddleHighIronSightsOffset) != 0;
		}

		void* ReadPlayerCharController(const RE::PlayerCharacter* player) noexcept
		{
			const auto* data = MiddleHigh(player);
			return data ? data->charController.get() : nullptr;
		}

		WeaponPostureProbe ProbePlayerWeaponPosture(
			const RE::PlayerCharacter* player,
			std::uint8_t               weaponState,
			bool                       nativeAiming) noexcept
		{
			WeaponPostureProbe out{};
			if (!player || weaponState == 0u) {
				return out;
			}
			const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(player);
			if (!holder) {
				return out;
			}
			const auto& vars = PostureVarNames();
			Animation::WeaponLoweredInput posture{};
			posture.weaponState = weaponState;
			std::int32_t iv = 0;
			bool         bv = false;
			if (nativeAiming ||
			    (holder->GetGraphVariableImplInt(vars.isSighted, iv) && iv != 0) ||
			    (holder->GetGraphVariableImplInt(vars.sightedRequested, iv) && iv != 0)) {
				posture.isSighted = true;
				out.combatGraphBusy = true;
			}
			if ((holder->GetGraphVariableImplBool(vars.isReloading, bv) && bv) ||
			    (holder->GetGraphVariableImplBool(vars.isEquipping, bv) && bv) ||
			    (holder->GetGraphVariableImplInt(vars.attackState, iv) && iv != 0) ||
			    (holder->GetGraphVariableImplInt(vars.isBlindFiring, iv) && iv != 0)) {
				out.combatGraphBusy = true;
			}
			if (!out.combatGraphBusy) {
				if ((holder->GetGraphVariableImplInt(vars.isGunDown, iv) && iv > 0) ||
				    (holder->GetGraphVariableImplInt(vars.syncGunDown, iv) && iv > 0)) {
					posture.isGunDown = true;
				}
				if (holder->GetGraphVariableImplInt(vars.syncRelaxedReadyAlert, iv)) {
					posture.hasRelaxedReadyAlert = true;
					posture.relaxedReadyAlert = iv;
				}
				out.isWeaponLowered = Animation::IsWeaponLoweredPosture(posture);
			}
			return out;
		}

		bool HasVtableSubobjectOffset(REL::ID id, std::uint32_t expectedOffset) noexcept
		{
			const auto  vtbl = REL::Relocation<std::uintptr_t>{ id }.address();
			if (!vtbl) return false;
			const auto* locator = *reinterpret_cast<const std::uint32_t* const*>(vtbl - sizeof(void*));
			return locator && locator[1] == expectedOffset;
		}

		bool IsInThirdPersonCameraNow() noexcept
		{
			const auto* cam = RE::PlayerCamera::GetSingleton();
			return cam && (cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
		}

		bool Hook_IsUsingScreenSpaceMovement(void* actor)
		{
			if (actor &&
			    g_loweredWeapon360Active.load(std::memory_order_relaxed) &&
			    g_active.load(std::memory_order_relaxed) &&
			    IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && actor == static_cast<const void*>(player)) {
					return true;
				}
			}
			const auto fn = reinterpret_cast<IsUsingScreenSpace_t>(
				g_isUsingScreenSpaceGateway.load(std::memory_order_acquire));
			return fn ? fn(actor) : false;
		}

		bool InstallIsUsingScreenSpaceHook()
		{
			if (g_isUsingScreenSpaceHooked.load(std::memory_order_acquire)) {
				return true;
			}
			REL::Relocation<std::uintptr_t> entryReloc{ kIsUsingScreenSpaceMovementId };
			const auto entryAddr = entryReloc.address();
			if (!entryAddr) {
				REX::WARN("[Directional] Failed to resolve Actor::IsUsingScreenSpaceMovement (ID 100943); Weapon-Lowered Free-360 disabled");
				return false;
			}
			const auto* entryBytes = reinterpret_cast<const std::uint8_t*>(entryAddr);
			bool chainedExisting = false;
			std::uintptr_t nextTarget = 0;
			if (entryBytes[0] == 0xE9) {
				chainedExisting = true;
				nextTarget = REL::ASM::JMP5::TARGET(entryAddr);
			} else if (entryBytes[0] == 0xFF && entryBytes[1] == 0x25) {
				chainedExisting = true;
				std::int32_t disp = 0;
				std::memcpy(&disp, entryBytes + 2, sizeof(disp));
				const auto ptrAddr = static_cast<std::uintptr_t>(
					static_cast<std::intptr_t>(entryAddr + 6) + static_cast<std::intptr_t>(disp));
				nextTarget = *reinterpret_cast<const std::uintptr_t*>(ptrAddr);
			} else {
				auto& trampoline = REL::GetTrampoline();
				auto* gateway = static_cast<std::byte*>(
					trampoline.allocate(kIsUsingScreenSpaceStealLen + sizeof(REL::ASM::JMP14)));
				if (!gateway) {
					REX::WARN("[Directional] Trampoline allocation failed for Actor::IsUsingScreenSpaceMovement; Weapon-Lowered Free-360 disabled");
					return false;
				}
				std::memcpy(gateway, reinterpret_cast<const void*>(entryAddr), kIsUsingScreenSpaceStealLen);
				const REL::ASM::JMP14 jumpBack{ entryAddr + kIsUsingScreenSpaceStealLen };
				std::memcpy(gateway + kIsUsingScreenSpaceStealLen, &jumpBack, sizeof(jumpBack));
				nextTarget = reinterpret_cast<std::uintptr_t>(gateway);
			}
			if (!nextTarget) {
				REX::WARN("[Directional] Invalid chain target for Actor::IsUsingScreenSpaceMovement (ID 100943); Weapon-Lowered Free-360 disabled");
				return false;
			}
			g_isUsingScreenSpaceGateway.store(nextTarget, std::memory_order_release);

			entryReloc.write_jmp<5>(&Hook_IsUsingScreenSpaceMovement);
			if (!chainedExisting) {
				entryReloc.write_fill<5>(0x90, 1);
			}
			g_isUsingScreenSpaceHooked.store(true, std::memory_order_release);
			REX::INFO("[Directional] Actor::IsUsingScreenSpaceMovement hook INSTALLED (ID 100943{}; Weapon-Lowered Free-360 ready)",
				chainedExisting ? "; chained onto existing detour" : "");
			return true;
		}

		bool ShouldSuppressPlayerTurnWithCamera(const void* actor) noexcept
		{
			if (!g_active.load(std::memory_order_relaxed) || !IsInThirdPersonCameraNow()) {
				return false;
			}
			const auto* player = RE::PlayerCharacter::GetSingleton();
			return player && actor == static_cast<const void*>(player);
		}

		// ApplyMovement needs yaw velocity on the first stride. Other callers must allow free orbit.
		struct TurnWithCamera
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::ShouldTurnWithCamera (VFT)",
					kPlayerCharacterVtbl, 382, Modified };
				return hook;
			}

			static bool Modified(void* actor)
			{
				if (reinterpret_cast<std::uintptr_t>(_ReturnAddress()) == g_applyMoveShouldTurnRetAddr) {
					if (ShouldSuppressPlayerTurnWithCamera(actor)) {
						return true;
					}
					// Let active external Character Bus heading/yaw drives rotate the player from Frame 0
					// even if 360° directional movement is toggled off.
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && actor == static_cast<const void*>(player)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_TargetHeading | kOSFMoveDrive_YawRate)) != 0u)) {
							return true;
						}
					}
					return Original()(actor);
				}
				if (ShouldSuppressPlayerTurnWithCamera(actor)) {
					return false;
				}
				return Original()(actor);
			}
		};

		struct TurnWithCameraCalls
		{
			using Hook = REL::THook<bool(void*)>;

			static Hook& OriginalFilter()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (FilterMovementData CALL5)",
					kFilterMovementDataId, 0x334, Modified<OriginalFilter> };
				return hook;
			}

			static Hook& OriginalSmooth()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (SmoothScreenSpaceTurn CALL5)",
					kSmoothScreenSpaceTurnId, 0x25, Modified<OriginalSmooth> };
				return hook;
			}

			static Hook& OriginalYawRate()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (YawRateHelper CALL5)",
					kYawRateHelperId, 0x20, Modified<OriginalYawRate> };
				return hook;
			}

			static Hook& OriginalCameraNode()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (TpCamNode CALL5)",
					kTpCameraNodeUpdateId, 0x86f, Modified<OriginalCameraNode> };
				return hook;
			}

			static Hook& OriginalGraphVars()
			{
				static Hook hook{ "[Directional] ShouldTurnWithCamera (GraphVarsUpdate CALL5)",
					kGraphVarsUpdateId, 0x253, Modified<OriginalGraphVars> };
				return hook;
			}

			template <auto Original>
			static bool Modified(void* actor)
			{
				if (ShouldSuppressPlayerTurnWithCamera(actor)) {
					return false;
				}
				return Original()(actor);
			}
		};

		// Keep extracted root motion aligned with character heading while the camera orbits.
		struct SetLookHeadingOffset
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] SetGraphVarFloat (LookHeadingOffset CALL5)",
					kGraphVarsUpdateId, 0x837, Modified };
				return hook;
			}

			static bool Modified(void* graphHolder, const void* varName, float value, bool flag)
			{
				if (graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return Original()(graphHolder, varName, 0.0f, flag);
					}
				}
				return Original()(graphHolder, varName, value, flag);
			}
		};

		struct SetLookHeading
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] SetGraphVarFloat (LookHeading CALL5)",
					kGraphVarsUpdateId, 0x85B, Modified };
				return hook;
			}

			static bool Modified(void* graphHolder, const void* varName, float value, bool flag)
			{
				if (graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return Original()(graphHolder, varName, WrapPi(player->data.angle.z), flag);
					}
				}
				return Original()(graphHolder, varName, value, flag);
			}
		};

		RE::Setting& ScreenSpaceSetting() noexcept
		{
			static const REL::Relocation<RE::Setting*> setting{ kScreenSpaceSettingId };
			return *setting.get();
		}

		void WriteScreenSpaceSetting(bool enable) noexcept
		{
			if (g_settingVerified.load(std::memory_order_relaxed)) {
				ScreenSpaceSetting().SetBool(enable);
			}
		}

		bool IsValidThirdPersonState(const void* tp) noexcept
		{
			if (!tp) return false;
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(tp);
			const auto expected = REL::Relocation<std::uintptr_t>{ kThirdPersonStateVtbl }.address();
			if (liveVptr != expected) return false;
			const auto stateId = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(tp) + kTpStateIdOffset);
			return stateId == RE::CameraState::kThirdPerson;
		}

		ThirdPersonFreeRotState ReadThirdPersonFreeRot(const std::byte* bytes) noexcept
		{
			return {
				.freeRotX = *reinterpret_cast<const float*>(bytes + kTpFreeRotXOffset),
				.prevFreeRotX = *reinterpret_cast<const float*>(bytes + kTpPrevFreeRotXOffset),
				.targetYaw = *reinterpret_cast<const float*>(bytes + kTpTargetYawOffset),
				.currentYaw = *reinterpret_cast<const float*>(bytes + kTpCurrentYawOffset),
				.freeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) != 0u),
				.prevFreeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) != 0u),
				.isScreenSpaceFreeRot = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) != 0u),
			};
		}

		void WriteThirdPersonFreeRot(std::byte* bytes, const ThirdPersonFreeRotState& state) noexcept
		{
			*reinterpret_cast<float*>(bytes + kTpFreeRotXOffset) = state.freeRotX;
			*reinterpret_cast<float*>(bytes + kTpPrevFreeRotXOffset) = state.prevFreeRotX;
			*reinterpret_cast<float*>(bytes + kTpTargetYawOffset) = state.targetYaw;
			*reinterpret_cast<float*>(bytes + kTpCurrentYawOffset) = state.currentYaw;
			*reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset) = state.freeRotEnabled ? 1u : 0u;
			*reinterpret_cast<std::uint8_t*>(bytes + kTpPrevFreeRotEnabledOffset) = state.prevFreeRotEnabled ? 1u : 0u;
			*reinterpret_cast<std::uint8_t*>(bytes + kTpScreenSpaceFreeRotOffset) = state.isScreenSpaceFreeRot ? 1u : 0u;
		}

		void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* player) noexcept
		{
			if (auto* ctrl = static_cast<std::byte*>(ReadPlayerCharController(player))) {
				ctrl[kCharCtrlUseFull3DVelOffset] = std::byte{};
			}
		}

		// Immediately disarms ALL third-person directional, SmoothMover, screen-space setting,
		// and free-orbit ownership whenever leaving kThirdPerson (e.g. switching
		// to 1st person, dialogue, furniture, auto-vanity, flight, photo mode, or PCTransition).
		void DisarmThirdPersonOwnership(void* tpState) noexcept
		{
			if (g_extDrive3DActive.load(std::memory_order_acquire) &&
			    !API::CharacterBus::GetSingleton().QueryActiveMovementDrive().active) {
				if (g_extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
					g_extDriveLeftGround.store(false, std::memory_order_relaxed);
					ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter::GetSingleton());
				}
			}
			g_active.store(false, std::memory_order_relaxed);
			g_loweredWeapon360Active.store(false, std::memory_order_relaxed);
			g_combatSmoothActive.store(false, std::memory_order_relaxed);
			g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
			g_powerTargetAimActive.store(false, std::memory_order_relaxed);
			g_inReversalBrake.store(false, std::memory_order_relaxed);
			g_inReversalPivot.store(false, std::memory_order_relaxed);
			g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
			g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
			g_smoothValid.store(false, std::memory_order_relaxed);
			g_walkMode.store(false, std::memory_order_relaxed);
			g_sprinting.store(false, std::memory_order_relaxed);
			g_desiredTargetSpeed.store(-1.0f, std::memory_order_relaxed);
			g_hasCamWorldYaw.store(false, std::memory_order_relaxed);
			g_hasCamWorldPitch.store(false, std::memory_order_relaxed);
			g_cameraFreeOrbiting.store(false, std::memory_order_relaxed);

			{
				std::scoped_lock rml{ g_rmLock };
				g_rmSlot.drive = {};
				g_rmSlot.qpc = 0;
			}

			std::scoped_lock l{ g_stateLock };
			g_math.Reset();
			g_gaitResolver.Reset();
			g_lowered360Ctrl.Reset();

			const bool hadOurOwnership = g_wasScreenSpaceApplied || g_was360ActiveIn3P;
			if (g_wasScreenSpaceApplied) {
				WriteScreenSpaceSetting(false);
				g_wasScreenSpaceApplied = false;
			}
			if (hadOurOwnership && g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(tpState)) {
				auto* bytes = reinterpret_cast<std::byte*>(tpState);
				auto  tpFreeRot = ReadThirdPersonFreeRot(bytes);
				DisarmScreenSpaceFreeRotation(tpFreeRot);
				WriteThirdPersonFreeRot(bytes, tpFreeRot);
			}
			g_was360ActiveIn3P = false;
			g_wasSmoothDriving = false;
			g_thirdPersonStateDirty.store(false, std::memory_order_release);
		}

		struct ThirdPersonEnd
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] ThirdPersonState::End",
					kThirdPersonStateVtbl, 11, Modified };
				return hook;
			}

			static void Modified(void* self)
			{
				if (g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(self)) {
					DisarmThirdPersonOwnership(self);
				}
				Original()(self);
			}
		};

		// Verified 1.16.244.0 ControlMap vtable for safe active-context inspection (Hand Scanner kMonocle).
		constexpr auto kControlMapVtbl = RE::VTABLE::ControlMap[0];

		bool ProbeHandScannerOpenMainThread() noexcept
		{
			if (auto* ui = RE::UI::GetSingleton()) {
				static const auto* const monocleMenu = new RE::BSFixedString("MonocleMenu");
				if (ui->IsMenuOpen(*monocleMenu)) {
					return true;
				}
			}
			if (g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				if (const auto* cm = RE::ControlMap::GetSingleton()) {
					const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(cm);
					const auto expectedVptr = REL::Relocation<std::uintptr_t>{ kControlMapVtbl }.address();
					if (liveVptr == expectedVptr) {
						const auto active = cm->GetActiveInputContexts();
						if (active.size() <= 64u) {
							for (const auto& entry : active) {
								if (entry.inputContextID == RE::UserEvents::INPUT_CONTEXT_ID::kMonocle) {
									return true;
								}
							}
						}
					}
				}
			}
			return false;
		}

		// Reads Starfield's live SpeedMult ActorValue (ActorValue::GetSingleton() ID 43134, speedMult +0x270,
		// ActorValueOwner subobject at TESObjectREFR +0x70 — verified 1.16.244.0).
		float ReadPlayerSpeedMultScale(RE::PlayerCharacter* player) noexcept
		{
			if (!player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return 1.0f;
			}
			const auto* avs = RE::ActorValue::GetSingleton();
			if (!avs || !avs->speedMult) {
				return 1.0f;
			}
			auto& avOwner = static_cast<RE::ActorValueOwner&>(static_cast<RE::TESObjectREFR&>(*player));
			const float cur = avOwner.GetActorValue(*avs->speedMult);
			const float base = avOwner.GetBaseActorValue(*avs->speedMult);
			return NormalizeSpeedMult(cur, base);
		}

		bool ShouldYieldFacing(bool seated, bool scanner, const OsfPlaybackDecision& scene) noexcept
		{
			return FacingHandoff{
				.seated = seated,
				.scanner = scanner,
				.blocksLocomotion = scene.blocksLocomotion,
				.interaction = g_interactionFacingBlocked.load(std::memory_order_relaxed),
				.movementLease = (API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u,
			}.Blocked();
		}

		bool ComputeEffectiveDirectionalEnabled(const Config::FeelProfile& feel) noexcept
		{
			return g_enabled.load(std::memory_order_relaxed) &&
			       g_rigCompatible.load(std::memory_order_relaxed) &&
			       feel.enableDirectional;
		}

		bool IsPlayerHolstered(const RE::PlayerCharacter* player, const Input::Snapshot& input) noexcept
		{
			if (!player) return false;
			const std::uint8_t weaponState = State::WeaponState(*player);
			return weaponState == 0 && !input.IsHeld(Input::Action::kDraw);
		}

		struct ThirdPersonUpdate
		{
			static void Modified(void* self, void* cameraNode);

			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] ThirdPersonState::Update",
					kThirdPersonStateVtbl, 12, Modified };
				return hook;
			}
		};

		void ThirdPersonUpdate::Modified(void* self, void* cameraNode)
		{
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed) || !IsValidThirdPersonState(self)) {
				Original()(self, cameraNode);
				return;
			}
#if OSF_LOCOMOTION_PROFILING
			Telemetry::RuntimeProfiler::ScopedTimer tpPreScope(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
#endif

			auto* player = RE::PlayerCharacter::GetSingleton();
			auto* bytes = reinterpret_cast<std::byte*>(self);
			auto& currentYaw = *reinterpret_cast<float*>(bytes + kTpCurrentYawOffset);
			auto& freeRotEnabled = *reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset);

			auto* cam = RE::PlayerCamera::GetSingleton();
			const bool inThirdPersonNow = cam && (cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
			const auto input = Input::ReadSnapshot();
			const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
			const auto osfQuery = player ? State::InterOp::QueryOSFPlaybackOn(player) : State::OSFPlaybackQuery{};
			const auto osfDecision = EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
			const bool osfScene = osfDecision.playing;
			const bool holstered = player && IsPlayerHolstered(player, input);
			const bool scannerOpen = ProbeHandScannerOpenMainThread();
			g_scannerOpen.store(scannerOpen, std::memory_order_relaxed);
			if (player && !paused) {
				if (g_extDrive3DActive.load(std::memory_order_acquire)) {
					const auto liveDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
					const bool wants3DNow = liveDrive.active &&
						((liveDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
					if (!wants3DNow && g_extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
						g_extDriveLeftGround.store(false, std::memory_order_relaxed);
						ClearPlayerCharCtrl3DVelFlag(player);
					}
				}
			}

			bool isSittingOrSleeping = false;
			bool weaponDrawn = false;
			std::uint8_t weaponState = 0u;
			if (player) {
				isSittingOrSleeping = State::IsSittingOrSleeping(*player);
				weaponState = State::WeaponState(*player);
				weaponDrawn = (weaponState != 0u);
			}

			const auto nowNs = NowSteadyNs();
			const double nowSec = static_cast<double>(nowNs) * 1e-9;
			const bool preIsAiming = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u) ||
			                         ProbePlayerNativeAiming(player);
			const auto weaponPosture = weaponDrawn
				? ProbePlayerWeaponPosture(player, weaponState, preIsAiming)
				: WeaponPostureProbe{};
			const bool recentCombatInput =
				input.lastCombatInputNs != 0ull &&
				nowNs >= input.lastCombatInputNs &&
				(nowNs - input.lastCombatInputNs) <= 150'000'000ull;
			const bool combatEventNow = Audio::Footsteps::IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy;
			const bool powerTargetAimNow = Audio::Footsteps::IsPowerTargetAimActive();

			const bool facingBlocked = ShouldYieldFacing(isSittingOrSleeping, scannerOpen, osfDecision);
			bool enabledNow = false;
			bool motionMatchingEnabled = false;
			bool combatLocomotionEnabled = false;
			LoweredWeapon360Controller::Output lowered360Out{};
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				enabledNow = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
				motionMatchingEnabled = g_cachedFeelProfile.enableMotionMatching;
				combatLocomotionEnabled = g_cachedFeelProfile.enableCombatLocomotion;
				const bool loweredFeatureEnabled =
					enabledNow &&
					g_cachedFeelProfile.enableLoweredWeapon360 &&
					g_isUsingScreenSpaceHooked.load(std::memory_order_relaxed);
				lowered360Out = g_lowered360Ctrl.Update({
					.nowSec = nowSec,
					.featureEnabled = loweredFeatureEnabled,
					.inThirdPerson = inThirdPersonNow,
					.paused = paused,
					.weaponState = weaponState,
					.isWeaponLowered = weaponPosture.isWeaponLowered,
					.isAimingNative = preIsAiming,
					.aimHeld = input.IsHeld(Input::Action::kSecondaryAttack),
					.attackHeld = input.IsHeld(Input::Action::kPrimaryAttack),
					.meleeHeld = input.IsHeld(Input::Action::kMelee),
					.altAttackHeld = input.IsHeld(Input::Action::kAltAttack),
					.recentCombatInput = recentCombatInput,
					.combatEventActive = combatEventNow,
					.blockedBySpecialState = g_lowered360Blocked.load(std::memory_order_relaxed),
					.powerTargetAim = powerTargetAimNow,
					.isSittingOrSleeping = isSittingOrSleeping,
					.osfBlocksLocomotion = facingBlocked,
				});
			}
			g_effectiveDirectionalEnabled.store(enabledNow, std::memory_order_relaxed);
			const bool masterEnabled = g_enabled.load(std::memory_order_relaxed) &&
			                           g_rigCompatible.load(std::memory_order_relaxed);
			const auto gate = EvaluateDirectionalGate({
				.enabled = enabledNow,
				.inThirdPersonState = inThirdPersonNow,
				.holstered = holstered,
				.loweredWeapon360 = lowered360Out.active,
				.paused = paused,
				.facingBlocked = facingBlocked,
			});
			const bool wantsSettingOn = gate.wantsScreenSpaceSetting;
			const bool activeNow = gate.active;
			const bool lowered360ActiveNow = activeNow && !holstered && lowered360Out.active;

			if (!osfDecision.locksMovement && !osfScene) {
				g_osfMovementLocked.store(false, std::memory_order_relaxed);
			}

			const bool  holsteredCameraStrafeEligible = !weaponDrawn && !enabledNow;
			const bool  strafeMovementEligible =
				(weaponDrawn && combatLocomotionEnabled) || holsteredCameraStrafeEligible;
			const bool  combatSmoothGateNow =
				!activeNow && masterEnabled && motionMatchingEnabled && strafeMovementEligible &&
				inThirdPersonNow && !paused && !facingBlocked && g_combatSmoothAllowed.load(std::memory_order_relaxed);

			float               preCamWorldYaw = 0.0f;
			{
				std::scoped_lock l{ g_stateLock };
				auto tpFreeRot = ReadThirdPersonFreeRot(bytes);
				bool tpFreeRotModified = false;

				if (wantsSettingOn != g_wasScreenSpaceApplied) {
					WriteScreenSpaceSetting(wantsSettingOn);
					if (!wantsSettingOn) {
						// Pop-free handback when disabling via F6 or leaving kThirdPerson (e.g. kPCTransition).
						DisarmScreenSpaceFreeRotation(tpFreeRot);
						tpFreeRotModified = true;
						g_math.Reset();
					}
					g_wasScreenSpaceApplied = wantsSettingOn;
				} else if (!activeNow && g_was360ActiveIn3P) {
					// Leaving Holstered or Weapon-Lowered 360 mode while staying in 3P (e.g. drawing weapon
					// or aiming/firing from a lowered weapon): clear our forced freeRotEnabled so Starfield
					// immediately restores native combat aim lock at the exact current camera world yaw.
					DisarmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					g_math.Reset();
				}

				// Seed freeRotX with world yaw when entering 360 movement. Set both
				// freeRotEnabled and prevFreeRotEnabled so Update (0x141e95818) skips
				// heading subtraction. Set isScreenSpaceFreeRot (+0x28F) in the same
				// update or SetFreeRotationMode (0x141e9a40c) adds the heading twice.
				if (activeNow && (!g_was360ActiveIn3P || !tpFreeRot.freeRotEnabled || !tpFreeRot.isScreenSpaceFreeRot)) {
					ArmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					if (!g_was360ActiveIn3P) {
						g_math.Reset();
					}
				}
				if (tpFreeRotModified) {
					WriteThirdPersonFreeRot(bytes, tpFreeRot);
				}
				preCamWorldYaw = tpFreeRot.ResolveWorldYaw();
				if (!activeNow && !combatSmoothGateNow) {
					g_wasSmoothDriving = false;
				}
				g_was360ActiveIn3P = activeNow;
			}

			if (inThirdPersonNow && !g_hasCamWorldYaw.load(std::memory_order_relaxed)) {
				g_camWorldYaw.store(preCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
			}
			g_active.store(activeNow, std::memory_order_relaxed);
			g_loweredWeapon360Active.store(lowered360ActiveNow, std::memory_order_relaxed);
			g_combatSmoothActive.store(combatSmoothGateNow, std::memory_order_relaxed);
			g_thirdPersonStateDirty.store(inThirdPersonNow, std::memory_order_release);
			if (!activeNow && !combatSmoothGateNow) {
				g_inReversalBrake.store(false, std::memory_order_relaxed);
				g_inReversalPivot.store(false, std::memory_order_relaxed);
				g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
				g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
				g_smoothValid.store(false, std::memory_order_relaxed);
				g_walkMode.store(false, std::memory_order_relaxed);
				g_sprinting.store(false, std::memory_order_relaxed);
				{
					std::scoped_lock rml{ g_rmLock };
					g_rmSlot.drive = {};
					g_rmSlot.qpc = 0;
				}
			} else if (!activeNow) {
				g_inReversalBrake.store(false, std::memory_order_relaxed);
				g_inReversalPivot.store(false, std::memory_order_relaxed);
				g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
				g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
			}

#if OSF_LOCOMOTION_PROFILING
			tpPreScope.FinishNow();
#endif
			Original()(self, cameraNode);

			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
			// Post-UpdateRotation, currentYaw (+0x230) holds the exact live world camera yaw
			// (Wrap2Pi(freeRotX) in screen-space mode, or vanilla camera yaw when disabled).
			const float postCamWorldYaw = Wrap2Pi(currentYaw);
			if (inThirdPersonNow) {
				g_camWorldYaw.store(postCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
				using IsFreeRotFn = bool (*)(const void*);
				const auto* tpVtbl = *reinterpret_cast<const std::uintptr_t* const*>(self);
				const bool  nativeFreeRot = tpVtbl && reinterpret_cast<IsFreeRotFn>(tpVtbl[kThirdPersonIsFreeRotSlot])(self);
				const float postVanityBlend = *reinterpret_cast<const float*>(bytes + kTpVanityBlendOffset);
				const bool  postFreeOrbit = nativeFreeRot || (freeRotEnabled != 0u) || (postVanityBlend >= 0.01f);
				const bool  postIsAiming = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u) ||
				                           ProbePlayerNativeAiming(player);
				g_cameraFreeOrbiting.store(postFreeOrbit, std::memory_order_relaxed);
				const bool  aimCatchUpNow =
					!activeNow && masterEnabled && weaponDrawn && !paused && !facingBlocked && !postFreeOrbit &&
					(postIsAiming || weaponState == 2u || lowered360Out.combatRaiseHeld || lowered360Out.combatSnapAlignActive) &&
					CanCorrectCombatAim(enabledNow, motionMatchingEnabled, combatLocomotionEnabled);
				const bool  combatSnapAlignNow = aimCatchUpNow && lowered360Out.combatSnapAlignActive;
				g_combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);
				g_combatSnapAlignActive.store(combatSnapAlignNow, std::memory_order_relaxed);
			} else {
				g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
				g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
			}

			if (auto* camRoot = cam ? cam->cameraRoot.get() : nullptr) {
				// Starfield row-vector NiMatrix3: row 1 = world forward (+Y in model space).
				// local.rotate is freshly written by ThirdPersonState::Update in world space.
				const auto& fwd = camRoot->local.rotate.entry[1];
				if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::isfinite(fwd.z)) {
					const float horiz = std::hypot(fwd.x, fwd.y);
					if (horiz > 1e-4f || std::abs(fwd.z) > 1e-4f) {
						g_camWorldPitch.store(std::atan2(fwd.z, horiz), std::memory_order_relaxed);
						g_hasCamWorldPitch.store(true, std::memory_order_relaxed);
					}
				}
			}
		}

		struct PlayerApplyMovement
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::ApplyMovement",
					kPlayerApplyMoveVtbl, 1, Modified };
				return hook;
			}

			static std::uint64_t Modified(void* sink, void* motionData)
			{
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player || sink != static_cast<const RE::BSTEventSink<RE::BSTransformDeltaEvent>*>(player)) {
					return Original()(sink, motionData);
				}

				// Nested movement dispatch must resume its caller's delta and grounding state.
				const auto previous = g_playerMove;
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirApplyMovement);
					g_playerMove = { .active = true };
				}
				const REX::TScopeExit restore{ [previous]() noexcept { g_playerMove = previous; } };
				return Original()(sink, motionData);
			}
		};

		[[nodiscard]] bool IsExternalMovementYielded() noexcept
		{
			if ((API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u) {
				return true;
			}
			return Audio::Footsteps::IsGravDashActive() || Audio::Footsteps::IsExternalGlideActive();
		}

		struct ArbiterSetDelta
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] MovementPostUpdateArbiter::SetDelta",
					kArbiterSetDeltaVtbl, 1, Modified };
				return hook;
			}

			static void Modified(void* arbiter, float* dPos, const float* dRot)
			{
				if (g_playerMove.active && dPos && dRot) {
					auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && !g_osfMovementLocked.load(std::memory_order_relaxed)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u)) {
							g_playerMove.appliedDelta = true;
							const float dt = std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
							const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
							if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
								SmoothMover::WorldDeltaToActorLocal(
									extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, dPos[0], dPos[1]);
							}
							if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
								dPos[2] = extDrive.velWorld[2] * dt;
							} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
								dPos[2] += extDrive.velWorld[2] * dt;
							}
							Original()(arbiter, dPos, dRot);
							return;
						}
					}
				}

				const bool holsteredActive = g_active.load(std::memory_order_relaxed);
				const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
				if (g_playerMove.active && dPos && dRot && (holsteredActive || combatSmoothActive) &&
				    IsInThirdPersonCameraNow()) {
					g_playerMove.appliedDelta = true;
					const float dt = std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
					const auto input = Input::ReadSnapshot();
					auto* player = RE::PlayerCharacter::GetSingleton();
					// A one-frame Z change can be a stair or curb. Use the native state,
					// sustained falls, direct input and external control flags to decide when to yield.
					const bool specialInput = input.IsHeld(Input::Action::kJump) ||
					                          g_nativeMovementOverride.load(std::memory_order_relaxed) ||
					                          IsExternalMovementYielded();

					if (player && !specialInput) {
						const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
						const bool useSmooth =
							(holsteredActive
								? g_smoothMoverAllowed.load(std::memory_order_relaxed)
								: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
							g_smoothValid.load(std::memory_order_relaxed);

						if (useSmooth) {
							g_playerMove.smoothGround = holsteredActive;
							// Write horizontal movement in actor space. Preserve the game's vertical
							// delta and its rotation during combat.
							const float cmdVx = g_cmdVelX.load(std::memory_order_relaxed);
							const float cmdVy = g_cmdVelY.load(std::memory_order_relaxed);
							SmoothMover::WorldDeltaToActorLocal(
								cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
						} else if (holsteredActive && !g_osfMovementLocked.load(std::memory_order_relaxed)) {
							// Fallback (e.g. OSF followActor overlay or SmoothMover yielded): align vanilla root motion cleanly along desired 360-deg yaw.
							const float stepDist = std::hypot(dPos[0], dPos[1]);
							const float inputMag = std::hypot(input.moveX, input.moveY);
							if (inputMag > 0.08f && stepDist > 1e-6f) {
								const float camWorldYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
									? g_camWorldYaw.load(std::memory_order_relaxed)
									: actorHeading;
								const float desiredWorldYaw = Wrap2Pi(camWorldYaw + std::atan2(input.moveX, input.moveY));
								const float headingErr = WrapPi(desiredWorldYaw - actorHeading);
								if (std::abs(headingErr) > 0.005f) {
									dPos[0] = std::sin(headingErr) * stepDist;
									dPos[1] = std::cos(headingErr) * stepDist;
								}
							}
						}
					}
				}
				Original()(arbiter, dPos, dRot);
			}
		};

		// Touchdown can commit motion directly without passing through the delta arbiter.
		struct CommitMovementDelta
		{
			static void Modified(
				void* actor, void* moveCtrl, float deltaTime, float* dPos, float* dRot, void* unk6);

			static auto& Original()
			{
				static REL::THook hook{ "[Directional] ApplyMovement::CommitMovementDelta (CALL5)",
					kApplyMovementId, 0x899, Modified };
				return hook;
			}
		};

		void CommitMovementDelta::Modified(
			void* actor, void* moveCtrl, float deltaTime, float* dPos, float* dRot, void* unk6)
		{
			// Ultra-fast non-player pass-through: never touch profiler/trace ring on 500k+ NPC physics ticks.
			if (!g_playerMove.active || !dPos || !dRot) {
				Original()(actor, moveCtrl, deltaTime, dPos, dRot, unk6);
				return;
			}
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCommitMoveDelta);
				bool handledExternalDrive = false;
				if (!g_osfMovementLocked.load(std::memory_order_relaxed)) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && actor == static_cast<const void*>(player)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
						                        kOSFMoveDrive_AdditiveZ | kOSFMoveDrive_TargetHeading |
						                        kOSFMoveDrive_YawRate)) != 0u)) {
							const float dt = (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.1f)
								? deltaTime
								: std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
							float driveAngVelZ = 0.0f;
							if (ComputeExternalDriveAngVelZ(
									extDrive.flags,
									extDrive.targetHeadingRad,
									extDrive.maxYawRateRadS,
									extDrive.yawRateRadS,
									Wrap2Pi(player->data.angle.z),
									dt,
									driveAngVelZ)) {
								dRot[2] = driveAngVelZ * dt;
							}
							const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
							if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
								SmoothMover::WorldDeltaToActorLocal(
									extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, dPos[0], dPos[1]);
							}
							if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
								dPos[2] = extDrive.velWorld[2] * dt;
							} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
								dPos[2] += extDrive.velWorld[2] * dt;
							}
							g_playerMove.smoothGround = false;
							handledExternalDrive = true;
						}
					}
				}

				const bool checkStop = g_hasStopHeading.load(std::memory_order_acquire) &&
					!g_osfMovementLocked.load(std::memory_order_relaxed) &&
					!g_groundMovementLocked.load(std::memory_order_relaxed) &&
					!g_sneaking.load(std::memory_order_relaxed) && !g_powerTargetAimActive.load(std::memory_order_relaxed);
				bool appliedSmoothThisCall = false;
				if (!handledExternalDrive && (!g_playerMove.appliedDelta || checkStop)) {
					const bool holsteredActive = g_active.load(std::memory_order_relaxed);
					const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
					if ((holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
						const auto* player = RE::PlayerCharacter::GetSingleton();
						if (player && actor == static_cast<const void*>(player)) {
							const auto input = Input::ReadSnapshot();
							const bool specialInput = input.IsHeld(Input::Action::kJump) ||
							                          g_nativeMovementOverride.load(std::memory_order_relaxed) ||
							                          IsExternalMovementYielded();
							const bool useSmooth =
								(holsteredActive
									? g_smoothMoverAllowed.load(std::memory_order_relaxed)
									: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
								g_smoothValid.load(std::memory_order_relaxed);
							if (!specialInput && useSmooth) {
								const float dt = (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.1f)
									? deltaTime
									: std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
								// ApplyMovement can submit zero rotation on neutral input.
								// Restore only the filtered stop target, also on the arbiter path.
								if (checkStop && holsteredActive) {
									const auto motion = Directional::ReadAuthoritativeMotion();
									if (motion.hasVelocity) {
										motion.stopHeading.Commit(player->data.angle.z, dt,
											std::hypot(input.moveX, input.moveY), dRot[2],
											g_playerMove.appliedDelta, dPos[0], dPos[1]);
									}
								}
								if (!g_playerMove.appliedDelta) {
									g_playerMove.smoothGround = holsteredActive;
									appliedSmoothThisCall = true;
									const float actorHeading = Wrap2Pi(player->data.angle.z + dRot[2]);
									const float cmdVx = g_cmdVelX.load(std::memory_order_relaxed);
									const float cmdVy = g_cmdVelY.load(std::memory_order_relaxed);
									SmoothMover::WorldDeltaToActorLocal(
										cmdVx * dt, cmdVy * dt, actorHeading, dPos[0], dPos[1]);
								}
							}
						}
					}
				}
				// Native movement (including first person) bypasses SmoothMover.
				// Read the live handle here so expiry works even if the filter did not run.
				if (!handledExternalDrive && !g_playerMove.appliedDelta && !appliedSmoothThisCall &&
				    !g_osfMovementLocked.load(std::memory_order_relaxed) && !IsExternalMovementYielded()) {
					const auto surface = API::CharacterBus::GetSingleton().QuerySurfaceModifier();
					if (surface.active) {
						const auto* player = RE::PlayerCharacter::GetSingleton();
						if (player && actor == static_cast<const void*>(player)) {
							const auto input = Input::ReadSnapshot();
							if (!input.IsHeld(Input::Action::kJump)) {
								const float dt = (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.1f)
									? deltaTime
									: std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
								const float stepXY = std::hypot(dPos[0], dPos[1]);
								if (stepXY > 1e-6f && dt > 1e-4f) {
									const float mult = NativeSurfaceScale(surface.motion, stepXY / dt);
									dPos[0] *= mult;
									dPos[1] *= mult;
								}
							}
						}
					}
				}
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			// Record the local delta actually submitted to the game, including the
			// arbiter path. Keep it distinct from the resulting capsule displacement.
			if (Telemetry::Observer::IsRecording()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && actor == static_cast<const void*>(player)) {
					LARGE_INTEGER now{};
					QueryPerformanceCounter(&now);
					const float heading = Wrap2Pi(player->data.angle.z + dRot[2]);
					std::scoped_lock lock{ g_motionLock };
					auto& trace = g_motion.trace;
					if (trace.filterQpc && now.QuadPart >= trace.filterQpc) {
						trace.commitQpc = now.QuadPart;
						trace.commitLocalX = dPos[0];
						trace.commitLocalY = dPos[1];
						trace.commitHeading = heading;
					}
				}
			}
#endif
			Original()(actor, moveCtrl, deltaTime, dPos, dRot, unk6);
		}

		bool IsExternal3DTraversalActive() noexcept
		{
			if (g_osfMovementLocked.load(std::memory_order_relaxed)) {
				return false;
			}
			const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
			return extDrive.active &&
			       ((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
		}

		// Keep jump and boost guards active through the entire traversal lease.
		// OverrideZ can end while the player is still pulling up onto a ledge.
		bool IsExternalTraversalOwned() noexcept
		{
			if (g_osfMovementLocked.load(std::memory_order_relaxed)) {
				return false;
			}
			auto& bus = API::CharacterBus::GetSingleton();
			if (bus.QueryActiveMovementDrive().active) {
				return true;
			}
			return (bus.ActiveLeaseMask() & kOSFLease_YieldFullBodyPose) != 0u;
		}

		void ApplyExternal3DMoveState(void* ctrl, void* moveInput) noexcept
		{
			if (!g_playerMove.active || !ctrl || !moveInput) {
				return;
			}
			g_cachedPlayerCharCtrl.store(ctrl, std::memory_order_relaxed);
			auto& bus = API::CharacterBus::GetSingleton();
			const auto extDrive = bus.QueryActiveMovementDrive();
			const bool wants3D =
				!g_osfMovementLocked.load(std::memory_order_relaxed) &&
				extDrive.active &&
				((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
			auto* ctrlBytes = reinterpret_cast<std::byte*>(ctrl);
			auto* inputBytes = reinterpret_cast<std::byte*>(moveInput);
			if (wants3D) {
				*reinterpret_cast<std::uint8_t*>(inputBytes + kMoveInputAllowVerticalOffset) = 1u;
				*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 1u;
				// Suppress fall-time accumulation while controlled 3D traversal owns vertical motion
				// (climbing up a ledge must never accumulate fall damage; released vaults accumulate naturally).
				*reinterpret_cast<float*>(ctrlBytes + kCharCtrlFallTimeOffset) = 0.0f;

				const bool rising = !g_extDrive3DActive.exchange(true, std::memory_order_acq_rel);
				if (rising) {
					g_extDriveLeftGround.store(false, std::memory_order_relaxed);
				}

				// Stay airborne from takeoff until OverrideZ ends. OnGround can step up
				// 35 cm or snap down 45 cm at an edge, and InAir::update (0x1423f17c7)
				// can clear +0x4B4 on a wall seam.
				const auto curState = *reinterpret_cast<const std::uint32_t*>(ctrlBytes + kCharCtrlStateOffset);
				bool leftGround = g_extDriveLeftGround.load(std::memory_order_relaxed);
				if (!leftGround && ((curState == kCharStateInAir) || (std::abs(extDrive.velWorld[2]) > 0.05f))) {
					leftGround = true;
					g_extDriveLeftGround.store(true, std::memory_order_relaxed);
				}
				if (leftGround) {
					*reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlFlagsOffset) &= ~kCharFlagSupported;
					if (curState != kCharStateInAir) {
						*reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlDesiredStateOffset) = kCharStateInAir;
					} else {
						auto* desiredState = reinterpret_cast<std::uint32_t*>(ctrlBytes + kCharCtrlDesiredStateOffset);
						if (*desiredState == kCharStateOnGround) {
							*desiredState = kCharStateNone;
						}
					}
				}

				g_lastExtDriveActiveNs.store(NowSteadyNs(), std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (rising && g_ext3DDriveLogCount.fetch_add(1u, std::memory_order_relaxed) < 12u) {
					const auto* dPos = reinterpret_cast<const float*>(inputBytes + 0x10);
					const float moveDt = *reinterpret_cast<const float*>(inputBytes + 0x20);
					const auto  useFixed = *reinterpret_cast<const std::uint8_t*>(inputBytes + 0x29);
					REX::INFO("[Directional] 3D Havok drive ENGAGED: vel=({:+.2f},{:+.2f},{:+.2f}) dPos=({:+.3f},{:+.3f},{:+.3f}) dt={:.4f} fixed={} st={}",
						extDrive.velWorld[0], extDrive.velWorld[1], extDrive.velWorld[2],
						dPos[0], dPos[1], dPos[2], moveDt, useFixed, curState);
				}
#else
				(void)rising;
#endif
			} else {
				if (extDrive.active) {
					g_lastExtDriveActiveNs.store(NowSteadyNs(), std::memory_order_relaxed);
				}
				if (g_extDrive3DActive.exchange(false, std::memory_order_acq_rel)) {
					g_extDriveLeftGround.store(false, std::memory_order_relaxed);
					*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 0u;
				}
			}
		}

		// Use the same clock and offset-adjusted position as Move (0x1423ADDB9)
		// and Actor (0x141913589). The world subtracts completed fixed steps
		// from its accumulator at 0x142355758..0x1423557A6.
		struct ControllerClock
		{
			std::uint32_t steps;
			float stepDt;
			float remainder;
		};

		bool ReadControllerClock(void* ctrl, ControllerClock& clock)
		{
			using World = const std::byte* (*)(void*);
			auto** vt = *static_cast<void***>(ctrl);
			const auto* world = reinterpret_cast<World>(vt[0x2A8 / sizeof(void*)])(ctrl);
			if (!world) {
				return false;
			}
			clock.steps = *reinterpret_cast<const std::uint32_t*>(world + 0x7E8);
			clock.stepDt = *reinterpret_cast<const float*>(world + 0x7D4);
			clock.remainder = *reinterpret_cast<const float*>(world + 0x7DC);
			return true;
		}

		void ReadControllerPosition(void* ctrl, float* out)
		{
			auto** vt = *static_cast<void***>(ctrl);
			reinterpret_cast<ControllerPosition*>(vt[0x238 / sizeof(void*)])(ctrl, out, true);
		}

		// Match one player Move to one actor sync. The identity is compared only,
		// never used to access a controller. A traversal can inherit only the
		// preceding move's display delay, never a different controller's history.
		void PrepareGroundSync(void* ctrl, bool hasInput)
		{
			const auto tag = hasInput ? reinterpret_cast<std::uintptr_t>(ctrl) : 0;
			g_pendingSmoothMove.store(g_playerMove.smoothGround, std::memory_order_relaxed);
			const bool missed = g_pendingGroundSync.exchange(tag, std::memory_order_acq_rel) != 0;
			if (missed || !tag || !g_playerMove.smoothGround) {
				std::scoped_lock lock{ g_stateLock };
				if (missed || !tag || tag != g_groundController) g_groundPosition.Reset();
				if (!g_playerMove.smoothGround && !g_groundPosition.HasDelay()) {
					g_pendingGroundSync.store(0, std::memory_order_release);
					g_groundPosition.Reset();
				}
			}
		}

		// Only the post-step sync reads corrected XY. Leave other proxy callers alone.
		struct ProxyPosition
		{
			static auto& Original()
			{
				static REL::THookVFT<ControllerPosition> hook{ "[Directional] bhkCharProxyController::GetInterpolatedPosition",
					kProxyControllerVtbl, 0x248 / sizeof(void*), Modified };
				return hook;
			}

			static void Modified(void* ctrl, float* out, bool offset) noexcept
			{
				try {
					Original()(ctrl, out, offset);
					if (!ctrl || !out || !offset ||
						reinterpret_cast<std::uintptr_t>(_ReturnAddress()) != g_actorSyncReturn ||
						g_pendingGroundSync.load(std::memory_order_acquire) != reinterpret_cast<std::uintptr_t>(ctrl)) {
						return;
					}

					// Native +0x248 projects velocity through the unconsumed time
					// (0x1423B9A4F). Change only this caller's XY copy. Preserve Z,
					// the proxy cache, the controller and its collision response.
					ControllerClock clock{};
					alignas(16) float end[4]{};
					const bool unlocked = !g_osfMovementLocked.load(std::memory_order_relaxed);
					const bool eligible = g_pendingSmoothMove.load(std::memory_order_relaxed) &&
						g_active.load(std::memory_order_relaxed) &&
						g_smoothValid.load(std::memory_order_relaxed) &&
						unlocked &&
						!g_nativeMovementOverride.load(std::memory_order_relaxed) &&
						*reinterpret_cast<const std::uint32_t*>(static_cast<const std::byte*>(ctrl) + kCharCtrlStateOffset) == 0 &&
						ReadControllerClock(ctrl, clock);
					if (eligible) {
						ReadControllerPosition(ctrl, end);
					}

					// The mantle guard covers the jump frame before the action can
					// acquire its drive. Never call into the bus under g_stateLock.
					const bool traversal = !eligible && unlocked &&
						(API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_TakeOverVanillaMantle);
					std::scoped_lock lock{ g_stateLock };
					auto tag = reinterpret_cast<std::uintptr_t>(ctrl);
					if (!g_pendingGroundSync.compare_exchange_strong(tag, 0)) {
						return;
					}
					if (tag != g_groundController) {
						g_groundController = tag;
						g_groundPosition.Reset();
					}
					if (!eligible && !traversal) {
						g_groundPosition.Reset();
						return;
					}
					const GroundPosition::XY native{ out[0], out[1] };
					const auto xy = traversal ?
						g_groundPosition.ReleaseToTraversal(native, g_lastFilterDt.load(std::memory_order_relaxed)) :
						g_groundPosition.Sample({ end[0], end[1] }, native, clock.steps, clock.stepDt,
							clock.remainder, g_groundMovementLocked.load(std::memory_order_relaxed));
					if (xy) {
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
						std::scoped_lock traceLock{ Telemetry::controllerTraceLock };
						auto& trace = Telemetry::lastControllerTrace;
						trace.interpolated = true;
						trace.projectedX = out[0];
						trace.projectedY = out[1];
#endif
						out[0] = xy->x;
						out[1] = xy->y;
					}
				} catch (...) {
					g_pendingGroundSync.store(0, std::memory_order_release);
					static std::atomic_flag reported{};
					if (!reported.test_and_set()) {
						REX::WARN("[Directional] Ground synchronization interrupted in the proxy position hook");
					}
				}
			}
		};

#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		std::uint32_t TraceControllerMove(REL::THook<std::uint32_t(void*, void*)>& original, void* controller, void* moveInput, const RE::PlayerCharacter* player)
		{
			ControllerClock clock{};
			if (!ReadControllerClock(controller, clock)) {
				return original(controller, moveInput);
			}

			Telemetry::ControllerTrace sample{};
			LARGE_INTEGER now{};
			QueryPerformanceCounter(&now);
			sample.qpc = now.QuadPart;
			// Timing selection at 23AE1A6..23AE1EE, displacement to
			// desired velocity at 23AE27A..23AE38F.
			const auto* input = static_cast<const std::byte*>(moveInput);
			const auto* ctrl = static_cast<const std::byte*>(controller);
			sample.steps = clock.steps;
			sample.stepDt = clock.stepDt;
			sample.remainder = clock.remainder;
			sample.inputDt = *reinterpret_cast<const float*>(input + 0x20);
			sample.inputX = *reinterpret_cast<const float*>(input + 0x10);
			sample.inputY = *reinterpret_cast<const float*>(input + 0x14);
			sample.actorX = player->data.location.x;
			sample.actorY = player->data.location.y;
			ReadControllerPosition(controller, sample.before);
			const auto result = original(controller, moveInput);
			ReadControllerPosition(controller, sample.after);
			sample.controllerDt = *reinterpret_cast<const float*>(ctrl + 0xC8);
			sample.desiredX = *reinterpret_cast<const float*>(ctrl + 0x100);
			sample.desiredY = *reinterpret_cast<const float*>(ctrl + 0x104);
			std::scoped_lock lock{ Telemetry::controllerTraceLock };
			Telemetry::lastControllerTrace = sample;
			return result;
		}
#endif

		struct ControllerMove
		{
			using Hook = REL::THook<std::uint32_t(void*, void*)>;

			static Hook& OriginalPrimary()
			{
				static Hook hook{ "[Directional] ActorCharMove::BhkCharCtrlMove primary (CALL5)",
					kActorCharMoveId, 0x79D, Modified<OriginalPrimary> };
				return hook;
			}

			static Hook& OriginalSecondary()
			{
				static Hook hook{ "[Directional] ActorCharMove::BhkCharCtrlMove secondary (CALL5)",
					kActorCharMoveId, 0xB2E, Modified<OriginalSecondary> };
				return hook;
			}

			static Hook& OriginalEcs()
			{
				static Hook hook{ "[Directional] CommitMovementDelta::BhkCharCtrlMove ECS (CALL5)",
					kCommitMoveHelperId, 0x9DA, Modified<OriginalEcs> };
				return hook;
			}

			template <auto Original>
			static std::uint32_t Modified(void* ctrl, void* moveInput)
			{
				if (g_playerMove.active) {
					{
						OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCharCtrlMove);
						ApplyExternal3DMoveState(ctrl, moveInput);
						PrepareGroundSync(ctrl, moveInput != nullptr);
					}
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (ctrl && moveInput && Telemetry::Observer::IsRecording() &&
					    ctrl == ReadPlayerCharController(player)) {
						return TraceControllerMove(Original(), ctrl, moveInput, player);
					}
#endif
				}
				return Original()(ctrl, moveInput);
			}
		};

		// Only the native mantle sync writes the full-3D flag. Jump and boost yield for the entire lease.
		struct ExternalMantle
		{
			using Hook = REL::THook<bool(void*, std::uint64_t)>;

			static Hook& OriginalSync()
			{
				static Hook hook{ "[Directional] UpdateMantleState::HasGraphFlag(IsMantling) (CALL5)",
					kTryStartMantleCallerId, 0x1C5, Modified<OriginalSync, true> };
				return hook;
			}

			static Hook& OriginalJump()
			{
				static Hook hook{ "[Directional] JumpHandler::HasGraphFlag(IsMantling) (CALL5)",
					kJumpHandlerId, 0x81, Modified<OriginalJump, false> };
				return hook;
			}

			static Hook& OriginalJetpackActive()
			{
				static Hook hook{ "[Directional] JetpackSM::Active::HasGraphFlag(IsMantling) (CALL5)",
					kJetpackStateActiveId, 0x113, Modified<OriginalJetpackActive, false> };
				return hook;
			}

			static Hook& OriginalJetpackEffect()
			{
				static Hook hook{ "[Directional] JetpackEffect::HasGraphFlag(IsMantling) (CALL5)",
					kJetpackEffectId, 0x14C, Modified<OriginalJetpackEffect, false> };
				return hook;
			}

			template <auto Original, bool Require3DVel>
			static bool Modified(void* graphHolder, std::uint64_t flagMask)
			{
				const bool active = Require3DVel ? IsExternal3DTraversalActive() : IsExternalTraversalOwned();
				if (flagMask == kGraphFlagIsMantling && graphHolder && active) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && graphHolder == static_cast<const RE::IAnimationGraphManagerHolder*>(player)) {
						return true;
					}
				}
				return Original()(graphHolder, flagMask);
			}
		};

		struct InAirState
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] InAir::update::GetCharState(Guard3D) (CALL5)",
					kInAirUpdateId, 0x14B, Modified };
				return hook;
			}

			static std::uint32_t Modified(void* charContext)
			{
				if (charContext && IsExternal3DTraversalActive()) {
					auto* ctrlBytes = reinterpret_cast<std::byte*>(charContext) - kCharCtrlContextOffset;
					void* playerCtrl = g_cachedPlayerCharCtrl.load(std::memory_order_relaxed);
					if (!playerCtrl) {
						playerCtrl = ReadPlayerCharController(RE::PlayerCharacter::GetSingleton());
						if (playerCtrl) {
							g_cachedPlayerCharCtrl.store(playerCtrl, std::memory_order_relaxed);
						}
					}
					if (playerCtrl && static_cast<void*>(ctrlBytes) == playerCtrl) {
						// Counteract InAir::update @ 0x1423f17c7 (`mov byte ptr [rdi+0x4b4], 0`) immediately
						// before OnGround::update executes so stray ledge brushes never snap the capsule.
						*reinterpret_cast<std::uint8_t*>(ctrlBytes + kCharCtrlUseFull3DVelOffset) = 1u;
					}
				}
				return Original()(charContext);
			}
		};

		struct TryStartMantle
		{
			static auto& Original()
			{
				static REL::THook hook{ "[Directional] PlayerCharacter::TryStartMantle (CALL5)",
					kTryStartMantleCallerId, 0x49D, Modified };
				return hook;
			}

			static void Modified(void* playerObject)
			{
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && playerObject == static_cast<const void*>(player)) {
					auto& bus = API::CharacterBus::GetSingleton();
					const std::uint32_t leaseMask = bus.ActiveLeaseMask();
					if ((leaseMask & kOSFLease_TakeOverVanillaMantle) != 0u) {
						return;
					}
					const bool hasExternalTraversal =
						bus.QueryActiveMovementDrive().active ||
						((leaseMask & kOSFLease_YieldFullBodyPose) != 0u);
					if (hasExternalTraversal) {
						g_lastExtDriveActiveNs.store(NowSteadyNs(), std::memory_order_relaxed);
						return;
					}
					const std::uint64_t lastNs = g_lastExtDriveActiveNs.load(std::memory_order_relaxed);
					if (lastNs != 0ull) {
						const std::uint64_t nowNs = NowSteadyNs();
						if (nowNs >= lastNs && (nowNs - lastNs) <= 250'000'000ull) {
							return;
						}
					}
				}
				Original()(playerObject);
			}
		};

		struct FilterCanPickIdle
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::CanPickStartOrTurnIdle",
					kPlayerFilterVtbl, 2, Modified };
				return hook;
			}

			static bool Modified(void* thisPlus6A0)
			{
				if (thisPlus6A0 && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					const auto* owner = reinterpret_cast<const std::byte*>(thisPlus6A0) - kPlayerFilterSubobjectOffset;
					if (player && owner == reinterpret_cast<const std::byte*>(player)) {
						return false;
					}
				}
				return Original()(thisPlus6A0);
			}
		};

		// Only resolve an ambiguous zero-speed sample. Never start movement from
		// async input, and never treat a disabled walking layer as a key release.
		[[nodiscard]] bool ConfirmKeyboardRelease(Input::MovementButtons buttons) noexcept
		{
			DWORD pid = 0;
			if (!::GetWindowThreadProcessId(::GetForegroundWindow(), &pid) || pid != ::GetCurrentProcessId()) {
				return false;
			}
			if (!buttons.ReleasedOrCancelled([](int vk) { return (::GetAsyncKeyState(vk) & 0x8000) != 0; })) {
				return false;
			}
			auto* manager = RE::BSInputEnableManager::GetSingleton();
			if (!manager) return false;
			RE::BSAutoLock lock{ manager->m_cacheLock };
			return (manager->m_cachedUserEventFlags & RE::USER_EVENT_FLAG::Walking) == RE::USER_EVENT_FLAG::Walking;
		}

		struct FilterMovementData
		{
			static void Modified(void* thisPlus6A0, const void* inData, void* outData, float deltaTime);

			static auto& Original()
			{
				static REL::THookVFT hook{ "[Directional] PlayerCharacter::FilterMovementData",
					kPlayerFilterVtbl, 1, Modified };
				return hook;
			}
		};

		void FilterMovementData::Modified(void* thisPlus6A0, const void* inData, void* outData, float deltaTime)
		{
			Original()(thisPlus6A0, inData, outData, deltaTime);

			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirFilterMovement);
			if (!thisPlus6A0 || !outData || deltaTime <= 1e-4f || deltaTime >= 0.25f) {
				return;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return;
			}
			const auto* owner = reinterpret_cast<const std::byte*>(thisPlus6A0) - kPlayerFilterSubobjectOffset;
			if (owner != reinterpret_cast<const std::byte*>(player)) {
				return;
			}

			auto& bus = API::CharacterBus::GetSingleton();
			const auto extDrive = bus.QueryActiveMovementDrive();
			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			const bool aimCatchUpActive = !holsteredActive && g_combatAimCatchUpActive.load(std::memory_order_relaxed);
			const bool inThirdPerson = IsInThirdPersonCameraNow();

			// Always keep authoritative physics dt fresh when an external drive or 3P locomotion is active.
			if (!extDrive.active && ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson)) {
				g_lastFilterDt.store(deltaTime, std::memory_order_relaxed);
				return;
			}

			auto input = Input::ReadSnapshot();
			const float actorHeading = Wrap2Pi(player->data.angle.z);
			const float camWorldYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
				? g_camWorldYaw.load(std::memory_order_relaxed)
				: actorHeading;
			const float measuredVx = g_velX.load(std::memory_order_relaxed);
			const float measuredVy = g_velY.load(std::memory_order_relaxed);
			const float inputMag = std::hypot(input.moveX, input.moveY);
			g_lastFilterDt.store(deltaTime, std::memory_order_relaxed);
			LARGE_INTEGER nowFilterQpc{};
			QueryPerformanceCounter(&nowFilterQpc);

			auto* outBytes = reinterpret_cast<std::byte*>(outData);
			const float vanillaOutSpeed = *reinterpret_cast<const float*>(outBytes + kMovementOutputSpeedOffset);
			const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
			const auto osfDecision = EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying, vanillaOutSpeed);
			const bool osfMoveLocked = osfDecision.locksMovement;
			g_osfMovementLocked.store(osfMoveLocked, std::memory_order_relaxed);

			if (extDrive.active && !osfDecision.blocksLocomotion && !osfMoveLocked) {
				float driveAngVelZ = 0.0f;
				if (ComputeExternalDriveAngVelZ(
						extDrive.flags,
						extDrive.targetHeadingRad,
						extDrive.maxYawRateRadS,
						extDrive.yawRateRadS,
						actorHeading,
						deltaTime,
						driveAngVelZ)) {
					*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = driveAngVelZ;
				}
				const float capX = player->data.location.x;
				const float capY = player->data.location.y;
				const float seedVx = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[0] : measuredVx;
				const float seedVy = ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) ? extDrive.velWorld[1] : measuredVy;
				{
					std::scoped_lock l{ g_stateLock };
					g_smoothMover.SyncFromActual(capX, capY, seedVx, seedVy);
					g_wasSmoothDriving = false;
				}
				g_cmdVelX.store(seedVx, std::memory_order_relaxed);
				g_cmdVelY.store(seedVy, std::memory_order_relaxed);
				g_smoothValid.store(false, std::memory_order_relaxed);
				PublishMotion(nowFilterQpc.QuadPart, deltaTime);
				g_inReversalBrake.store(false, std::memory_order_relaxed);
				g_inReversalPivot.store(false, std::memory_order_relaxed);
				return;
			}
			if ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson) {
				PublishMotion(nowFilterQpc.QuadPart, deltaTime);
				return;
			}

			// Read Starfield's exact native ActorState::IsSprinting() flag (actor+0xF8 bit 8, statically proven
			// on 1.16.244.0 via Actor.IsSprinting @ 0x141fd1430 -> ActorState::IsSprinting @ 0x1419acaa0).
			// Never drops out of toggle-sprint during curves, slopes, turns, or brief speed dips.
			const bool weaponDrawnNow = State::WeaponState(*player) != 0u;
			const bool sneaking = g_sneaking.load(std::memory_order_relaxed);
			const bool nativeSprinting = State::IsSprinting(*player);
			const bool nativeOverride = g_nativeMovementOverride.load(std::memory_order_relaxed) ||
			                            IsExternalMovementYielded();
			const bool powerTargetAim = holsteredActive && !weaponDrawnNow && g_powerTargetAimActive.load(std::memory_order_relaxed);
			auto applyCombatAimCatchUp = [&]() noexcept {
				bool snapAlignNow = g_combatSnapAlignActive.load(std::memory_order_relaxed);
				if (snapAlignNow && std::abs(WrapPi(camWorldYaw - actorHeading)) <= 0.05f) {
					std::scoped_lock l{ g_stateLock };
					g_lowered360Ctrl.NotifySnapAligned();
					g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
					snapAlignNow = false;
				}
				auto* angVelZPtr = reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset);
				*angVelZPtr = ComputeCombatStationaryAimAngVel(
					camWorldYaw,
					actorHeading,
					*angVelZPtr,
					deltaTime,
					/*isAimingOrDrawing=*/true,
					g_cameraFreeOrbiting.load(std::memory_order_relaxed),
					inputMag,
					std::hypot(measuredVx, measuredVy),
					/*allowMovingSnap=*/snapAlignNow,
					/*maxCatchUpRateRadS=*/snapAlignNow ? 12.0f : 8.0f);
			};
			if (!holsteredActive && !combatSmoothActive) {
				PublishMotion(nowFilterQpc.QuadPart, deltaTime);
				if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
					applyCombatAimCatchUp();
				}
				return;
			}
			const bool smoothAllowed =
				!osfDecision.blocksLocomotion &&
				!nativeOverride &&
				(holsteredActive
					? g_smoothMoverAllowed.load(std::memory_order_relaxed)
					: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
				!input.IsHeld(Input::Action::kJump);

			// Read root-motion drive snapshot outside g_stateLock so locks never nest and reads never tear.
			RootMotionSlot rmSnap{};
			if (smoothAllowed) {
				std::scoped_lock rml{ g_rmLock };
				rmSnap = g_rmSlot;
			}

			// Read Starfield's live SpeedMult ActorValue outside g_stateLock.
			const auto surface = bus.QuerySurfaceModifier().motion;
			const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player);
			const bool driving = smoothAllowed && !osfMoveLocked && !extDrive.active && rawSpeedMultScale > 0.01f;
			const auto key = driving ? input.held.buttons.ReleaseId() : std::uint16_t{ 0 };
			const bool continuing = driving && g_smoothValid.load(std::memory_order_relaxed);
			const bool confirmedNeutral = continuing && key && vanillaOutSpeed == 0.0f &&
			                              ConfirmKeyboardRelease(input.held.buttons);

			SmoothMover::StepOutput smoothOut{};
			GaitSpeedResolver::Output gaitOut{};
			Directional::AuthoritativeMotionSample sample{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
			sample.trace.inputX = input.moveX;
			sample.trace.inputY = input.moveY;
#endif
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				auto moverCfg = g_cachedFeelProfile.mover;
				surface.ApplyTo(moverCfg);
				const bool earlyRelease = g_releaseGuard.Update(key, vanillaOutSpeed,
					continuing && g_wasSmoothDriving && g_smoothMover.Speed() > 0.0f, confirmedNeutral);
				if (earlyRelease) {
					input.moveX = input.moveY = 0.0f;
				}
				gaitOut = g_gaitResolver.Resolve({
					.inputMag = earlyRelease ? 0.0f : inputMag,
					.usingGamepadStick = input.usingGamepadStick,
					.sprinting = nativeSprinting || input.IsHeld(Input::Action::kSprint),
					.sneaking = sneaking,
					.holstered = !weaponDrawnNow,
					.vanillaOutSpeed = vanillaOutSpeed,
					.speedScale = rawSpeedMultScale,
					.surface = surface,
					.walkSpeedMps = g_cachedFeelProfile.mover.walkSpeedMps,
					.crouchSpeedMps = g_cachedFeelProfile.mover.crouchSpeedMps,
					.crouchWalkSpeedMps = g_cachedFeelProfile.mover.crouchWalkSpeedMps,
					.jogSpeedMps = g_cachedFeelProfile.mover.jogSpeedMps,
					.sprintSpeedMps = g_cachedFeelProfile.mover.sprintSpeedMps,
				});

				const float capX = player->data.location.x;
				const float capY = player->data.location.y;

				if (smoothAllowed) {
					const auto teleportCarry = bus.QueryTeleportCarry(true);
					const auto pendingExitVel = bus.ConsumePendingExitVelocity();
					if (!g_wasSmoothDriving) {
						g_smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
					} else {
						g_smoothMover.ObserveCapsulePosition(capX, capY, deltaTime, teleportCarry.active);
					}
					if (pendingExitVel.hasVelocity) {
						g_smoothMover.SeedVelocity(pendingExitVel.velX, pendingExitVel.velY);
					}
					if (teleportCarry.hasVelocity) {
						g_smoothMover.SeedVelocity(teleportCarry.velX, teleportCarry.velY);
					}
					RootMotionDrive rmDrive{};
					if (rmSnap.drive.mode != RootMotionMode::kNone) {
						if (g_qpcInvFreq <= 0.0) {
							LARGE_INTEGER freq{};
							QueryPerformanceFrequency(&freq);
							g_qpcInvFreq = (freq.QuadPart > 0) ? (1.0 / static_cast<double>(freq.QuadPart)) : 0.0;
						}
						LARGE_INTEGER nowQpc{};
						QueryPerformanceCounter(&nowQpc);
						const double ageSec = (rmSnap.qpc != 0 && g_qpcInvFreq > 0.0)
							? static_cast<double>(nowQpc.QuadPart - rmSnap.qpc) * g_qpcInvFreq
							: 1.0;
						if (ageSec >= -0.01 && ageSec <= 0.12) {
							rmDrive = rmSnap.drive;
						}
					}
					if (rmDrive.mode == RootMotionMode::kStopFacing &&
					    (!driving || !continuing || powerTargetAim || !holsteredActive || sneaking ||
					     gaitOut.movementLocked || teleportCarry.active || pendingExitVel.hasVelocity)) {
						rmDrive = {};
					}
					if (holsteredActive && powerTargetAim) {
						// Aimed Starborn Power (CastTargetStart -> SpellFireLeftHand + follow-through)
						// during holstered 360-deg play: keep SmoothMover velocity fluid in 8-way camera
						// strafe while smoothly turning the player toward the crosshair before firing.
						smoothOut = g_smoothMover.StepStrafe(
							input.moveX,
							input.moveY,
							gaitOut.movementLocked ? 0.0f : gaitOut.targetSpeedMps,
							camWorldYaw,
							deltaTime,
							moverCfg,
							sneaking,
							rmDrive);
						smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime);
					} else if (holsteredActive) {
						smoothOut = g_smoothMover.Step(
							input.moveX,
							input.moveY,
							gaitOut.sprinting,
							gaitOut.walkMode,
							camWorldYaw,
							actorHeading,
							deltaTime,
							moverCfg,
							sneaking,
							rmDrive,
							gaitOut.effectiveSpeedScale,
							gaitOut.SpeedOverride());
					} else {
						// Combat / Weapon-Drawn 8-way Strafe SmoothMover (velocity-only): honors Starfield's
						// exact vanillaOutSpeed (ADS, crouch, directional speed, sprint, buffs, movement locks)
						// scaled by any active surface drag, keeping native combat aiming crisp.
						const float strafeSurf = NativeSurfaceScale(surface, vanillaOutSpeed);
						smoothOut = g_smoothMover.StepStrafe(
							input.moveX,
							input.moveY,
							gaitOut.movementLocked ? 0.0f : (vanillaOutSpeed * strafeSurf),
							camWorldYaw,
							deltaTime,
							moverCfg,
							sneaking,
							rmDrive);
					}
					g_wasSmoothDriving = true;
				} else {
					g_smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
					g_wasSmoothDriving = false;

					if (!holsteredActive || osfMoveLocked || nativeOverride) {
						g_math.Reset();
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = (powerTargetAim && !osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded())
							? ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime)
							: 0.0f;
						smoothOut.inReversalBrake = false;
						smoothOut.inReversalPivot = false;
					} else if (powerTargetAim) {
						g_math.Reset();
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, deltaTime);
						smoothOut.inReversalBrake = false;
						smoothOut.inReversalPivot = false;
					} else {
						const auto step = g_math.Step(
							input.moveX,
							input.moveY,
							gaitOut.sprinting,
							camWorldYaw,
							actorHeading,
							measuredVx,
							measuredVy,
							deltaTime);
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = (inputMag <= 0.08f) ? 0.0f : (step.deltaHeadingRad / deltaTime);
						smoothOut.inReversalBrake = step.inReversalBrake;
						smoothOut.inReversalPivot = step.inReversalBrake;
					}
				}
				if (smoothAllowed && std::isfinite(smoothOut.velX) && std::isfinite(smoothOut.velY)) {
					sample.hasVelocity = true;
					sample.velX = smoothOut.velX;
					sample.velY = smoothOut.velY;
					sample.stopHeading = smoothOut.stopHeading;
					sample.releasedKey = earlyRelease ? key : 0;
					if (holsteredActive && !powerTargetAim) {
						sample.moverState = g_smoothMover.CapturePredictionState();
						sample.hasMoverState = sample.moverState.valid;
					}
#if OSF_LOCOMOTION_DEV_TELEMETRY
					sample.trace.filterQpc = nowFilterQpc.QuadPart;
					sample.trace.nativeSpeed = vanillaOutSpeed;
					sample.trace.movementLocked = gaitOut.movementLocked;
					sample.trace.earlyRelease = earlyRelease;
					sample.trace.cmdVelX = smoothOut.velX;
					sample.trace.cmdVelY = smoothOut.velY;
					sample.trace.stopHeading = smoothOut.stopHeading.target;
#endif
				}
				PublishMotion(nowFilterQpc.QuadPart, deltaTime, sample);
			}

			g_sprinting.store(gaitOut.sprinting, std::memory_order_relaxed);
			g_walkMode.store(gaitOut.walkMode, std::memory_order_relaxed);
			g_liveSpeedScale.store(gaitOut.effectiveSpeedScale, std::memory_order_relaxed);
			g_groundMovementLocked.store(gaitOut.movementLocked, std::memory_order_relaxed);
			g_desiredTargetSpeed.store(
				holsteredActive ? gaitOut.SpeedOverride() : -1.0f,
				std::memory_order_relaxed);

			if (holsteredActive && (!nativeOverride || (powerTargetAim && !osfMoveLocked && !osfDecision.blocksLocomotion && !IsExternalMovementYielded()))) {
				*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = smoothOut.yawVelRadS;
			} else if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
				applyCombatAimCatchUp();
			}

			g_cmdVelX.store(smoothOut.velX, std::memory_order_relaxed);
			g_cmdVelY.store(smoothOut.velY, std::memory_order_relaxed);
			g_smoothValid.store(smoothAllowed, std::memory_order_relaxed);
			if (holsteredActive) {
				g_inReversalBrake.store(smoothOut.inReversalBrake, std::memory_order_relaxed);
				g_inReversalPivot.store(smoothOut.inReversalPivot, std::memory_order_relaxed);
				g_committedTurnSign.store(smoothOut.committedTurnSign, std::memory_order_relaxed);
				g_activeTurnSign.store(smoothOut.activeTurnSign, std::memory_order_relaxed);
			} else {
				g_inReversalBrake.store(false, std::memory_order_relaxed);
				g_inReversalPivot.store(false, std::memory_order_relaxed);
				g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
				g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
			}
		}
	}

	void Directional::SetRawLayoutSupport(bool supported) noexcept
	{
		g_rawLayoutSupported.store(supported, std::memory_order_relaxed);
	}

	bool Directional::CheckRuntimeLayout() noexcept
	{
		if (!HasVtableSubobjectOffset(kThirdPersonStateVtbl, 0)) {
			REX::ERROR("[Directional] AddressLib ID {} is not ThirdPersonState primary vtable — refusing hooks",
				kThirdPersonStateVtbl.id());
			return false;
		}
		if (!HasVtableSubobjectOffset(kPlayerCharacterVtbl, 0)) {
			REX::ERROR("[Directional] AddressLib ID {} is not PlayerCharacter primary vtable — refusing hooks",
				kPlayerCharacterVtbl.id());
			return false;
		}
		if (!HasVtableSubobjectOffset(kPlayerFilterVtbl, static_cast<std::uint32_t>(kPlayerFilterSubobjectOffset))) {
			REX::ERROR("[Directional] AddressLib ID {} is not PlayerCharacter+0x6A0 IMovementPlayerControlsFilter vtable — refusing hooks",
				kPlayerFilterVtbl.id());
			return false;
		}
		if (!HasVtableSubobjectOffset(kPlayerApplyMoveVtbl, static_cast<std::uint32_t>(kPlayerApplyMoveSubobjOffset)) ||
			!HasVtableSubobjectOffset(kArbiterSetDeltaVtbl, 0x20u)) {
			REX::ERROR("[Directional] ApplyMovement/SetDelta vtable COL check failed — refusing hooks");
			return false;
		}
		if (!HasVtableSubobjectOffset(kProxyControllerVtbl, 0x20u)) {
			REX::ERROR("[Directional] Invalid character proxy subobject");
			return false;
		}
		if (ScreenSpaceSetting().GetKey() != kExpectedSettingName) {
			REX::ERROR("[Directional] AddressLib ID {} did not match '{}' — directional movement disabled",
				kScreenSpaceSettingId.id(), kExpectedSettingName);
			return false;
		}

		return true;
	}

	bool Directional::InstallHooks()
	{
		if (!g_rawLayoutSupported.load(std::memory_order_acquire)) {
			return false;
		}
		g_settingVerified.store(true, std::memory_order_relaxed);
		g_applyMoveShouldTurnRetAddr = kApplyMovementId.address() + kApplyMoveShouldTurnOff + kApplyMoveShouldTurnLen;
		g_actorSyncReturn = kActorSyncId.address() + kActorSyncReturn;

		// Capture after the layout gate and earlier plugins' patches. Each function-local
		// hook constructs its store first and keeps its own predecessor through teardown.
		const auto hooks = std::to_array<REL::IHook*>({
			&ProxyPosition::Original(),
			&ThirdPersonEnd::Original(),
			&ThirdPersonUpdate::Original(),
			&TurnWithCamera::Original(),
			&TurnWithCameraCalls::OriginalFilter(),
			&TurnWithCameraCalls::OriginalSmooth(),
			&TurnWithCameraCalls::OriginalYawRate(),
			&TurnWithCameraCalls::OriginalCameraNode(),
			&TurnWithCameraCalls::OriginalGraphVars(),
			&SetLookHeadingOffset::Original(),
			&SetLookHeading::Original(),
			&FilterMovementData::Original(),
			&FilterCanPickIdle::Original(),
			&PlayerApplyMovement::Original(),
			&ArbiterSetDelta::Original(),
			&CommitMovementDelta::Original(),
			&ControllerMove::OriginalPrimary(),
			&ControllerMove::OriginalSecondary(),
			&ControllerMove::OriginalEcs(),
			&TryStartMantle::Original(),
			&ExternalMantle::OriginalSync(),
			&InAirState::Original(),
			&ExternalMantle::OriginalJump(),
			&ExternalMantle::OriginalJetpackActive(),
			&ExternalMantle::OriginalJetpackEffect(),
		});
		for (auto* hook : hooks) {
			if (!hook->Init()) {
				REX::ERROR("{} initialization failed", hook->GetName());
				return false;
			}
		}

		REX::TScopeExit rollback{ [&hooks]() noexcept {
			for (auto* hook : std::views::reverse(hooks)) {
				if (hook->GetEnabled()) {
					// This pin's THook::Disable returns false even after restoring the call.
					(void)hook->Disable();
					if (hook->GetEnabled()) {
						REX::ERROR("{} remained enabled after rollback", hook->GetName());
					}
				}
			}
		} };
		for (auto* hook : hooks) {
			if (!hook->Enable()) {
				REX::ERROR("{} could not be enabled, rolling back movement hooks", hook->GetName());
				return false;
			}
		}
		rollback.release();

		g_enabled.store(true, std::memory_order_relaxed);
		(void)InstallIsUsingScreenSpaceHook();

		bool enableByDefault = false;
		{
			std::scoped_lock l{ g_stateLock };
			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
			enableByDefault = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
			// Never enable bUseScreenSpaceMovement:Controls at boot (before entering kThirdPerson):
			// Actor::IsUsingScreenSpaceMovement (0x141926970) does not check kFirstPerson, so setting it
			// before 3rd person breaks saves loaded directly into 1st person. ThirdPersonUpdate enables
			// it on frame 1 of kThirdPerson, and ThirdPersonEnd / SyncMenuAndCameraState clear it on exit.
			g_wasScreenSpaceApplied = false;
		}
		g_effectiveDirectionalEnabled.store(enableByDefault, std::memory_order_relaxed);

		if (!enableByDefault) {
			REX::INFO("[Directional] Hooks INSTALLED — 360 directional mode DISABLED by config (DirectionalMovement=false; 3D Havok Drive + MantleGuard ACTIVE)");
		} else {
			REX::INFO("[Directional] Hooks INSTALLED — native bUseScreenSpaceMovement:Controls 360 mode + SmoothMover + 3D Havok Drive + MantleGuard ACTIVE");
		}
		return true;
	}

	void Directional::SetEnabled(bool enabled) noexcept
	{
		g_enabled.store(enabled, std::memory_order_relaxed);
	}

	void Directional::SetRigCompatible(bool compatible) noexcept
	{
		g_rigCompatible.store(compatible, std::memory_order_relaxed);
	}

	bool Directional::IsEnabled() noexcept
	{
		return g_effectiveDirectionalEnabled.load(std::memory_order_relaxed);
	}

	bool Directional::IsLoweredWeapon360Active() noexcept
	{
		return g_loweredWeapon360Active.load(std::memory_order_relaxed);
	}

	bool Directional::IsCombatSnapAlignActive() noexcept
	{
		return g_combatSnapAlignActive.load(std::memory_order_relaxed);
	}

	bool Directional::InReversalBrake() noexcept
	{
		return g_inReversalBrake.load(std::memory_order_relaxed);
	}

	bool Directional::InReversalPivot() noexcept
	{
		return g_inReversalPivot.load(std::memory_order_relaxed);
	}

	float Directional::CommittedTurnSign() noexcept
	{
		return g_committedTurnSign.load(std::memory_order_relaxed);
	}

	float Directional::ActiveTurnSign() noexcept
	{
		return g_activeTurnSign.load(std::memory_order_relaxed);
	}

	bool Directional::IsWalkMode() noexcept
	{
		return g_walkMode.load(std::memory_order_relaxed);
	}

	bool Directional::IsSprinting() noexcept
	{
		return g_sprinting.load(std::memory_order_relaxed);
	}

	float Directional::LiveSpeedScale() noexcept
	{
		return g_liveSpeedScale.load(std::memory_order_relaxed);
	}

	float Directional::DesiredTargetSpeedMps() noexcept
	{
		return g_desiredTargetSpeed.load(std::memory_order_relaxed);
	}

	bool Directional::IsScannerOpen() noexcept
	{
		return g_scannerOpen.load(std::memory_order_relaxed);
	}

	void Directional::SetSmoothMoverAllowed(bool allowed) noexcept
	{
		g_smoothMoverAllowed.store(allowed, std::memory_order_relaxed);
		if (!allowed && !g_combatSmoothAllowed.load(std::memory_order_relaxed)) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetCombatSmoothMoverAllowed(bool allowed) noexcept
	{
		g_combatSmoothAllowed.store(allowed, std::memory_order_relaxed);
		if (!allowed && !g_smoothMoverAllowed.load(std::memory_order_relaxed)) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetNativeMovementOverride(bool overrideNative) noexcept
	{
		g_nativeMovementOverride.store(overrideNative, std::memory_order_relaxed);
		if (overrideNative) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void Directional::SetSneaking(bool sneaking) noexcept
	{
		g_sneaking.store(sneaking, std::memory_order_relaxed);
	}

	void Directional::SetPowerTargetAimActive(bool active) noexcept
	{
		g_powerTargetAimActive.store(active, std::memory_order_relaxed);
	}

	void Directional::SetInteractionFacingBlocked(bool blocked) noexcept
	{
		g_interactionFacingBlocked.store(blocked, std::memory_order_relaxed);
		if (blocked) {
			// Stop the turn and look hooks immediately. The camera thread owns the yaw handback.
			g_active.store(false, std::memory_order_relaxed);
			g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
		}
	}

	void Directional::SetLoweredWeapon360Blocked(bool blocked) noexcept
	{
		g_lowered360Blocked.store(blocked, std::memory_order_relaxed);
	}

	void Directional::UpdateCapsuleVelocity(float velX, float velY) noexcept
	{
		g_velX.store(velX, std::memory_order_relaxed);
		g_velY.store(velY, std::memory_order_relaxed);
	}

	Directional::AuthoritativeMotionSample Directional::ReadAuthoritativeMotion() noexcept
	{
		AuthoritativeMotionSample out{};
		double invFreq = g_qpcInvFreqAtomic.load(std::memory_order_relaxed);
		if (invFreq <= 0.0) {
			LARGE_INTEGER freq{};
			QueryPerformanceFrequency(&freq);
			invFreq = (freq.QuadPart > 0) ? (1.0 / static_cast<double>(freq.QuadPart)) : 0.0;
			if (invFreq > 0.0) {
				g_qpcInvFreqAtomic.store(invFreq, std::memory_order_relaxed);
			}
		}
		std::int64_t lastQpc;
		{
			std::scoped_lock lock{ g_motionLock };
			lastQpc = g_lastFilterQpc;
			out = g_motion;
		}
		if (lastQpc == 0 || invFreq <= 0.0) {
			return {};
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		const double ageSec = static_cast<double>(nowQpc.QuadPart - lastQpc) * invFreq;
		if (ageSec < -0.005 || ageSec > 0.065) {
			return {};
		}
		if (!g_smoothValid.load(std::memory_order_relaxed) || g_nativeMovementOverride.load(std::memory_order_relaxed)) {
			out.hasVelocity = false;
			out.hasMoverState = false;
		}
		return out;
	}

	void Directional::UpdateRootMotionDrive(
		RootMotionMode mode,
		float          speedMps,
		bool           postApex,
		float          yawRateCw,
		bool           hasYawRate,
		float          stopHeadingRad) noexcept
	{
		if (mode == RootMotionMode::kNone || !std::isfinite(speedMps) || !std::isfinite(stopHeadingRad)) {
			ClearRootMotionDrive();
			return;
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		RootMotionSlot next{};
		next.drive.mode = mode;
		next.drive.speedMps = std::clamp(speedMps, 0.0f, 10.0f);
		next.drive.postApex = postApex;
		next.drive.yawRateCw = std::isfinite(yawRateCw) ? std::clamp(yawRateCw, -12.0f, 12.0f) : 0.0f;
		next.drive.hasYawRate = hasYawRate && std::isfinite(yawRateCw);
		next.drive.stopHeadingRad = stopHeadingRad;
		next.qpc = nowQpc.QuadPart;
		std::scoped_lock rml{ g_rmLock };
		g_rmSlot = next;
	}

	void Directional::ClearRootMotionDrive() noexcept
	{
		std::scoped_lock rml{ g_rmLock };
		g_hasStopHeading.store(false, std::memory_order_release);
		g_rmSlot.drive = {};
		g_rmSlot.qpc = 0;
	}

	bool Directional::TryGetCameraWorldYaw(float& outYawRad) noexcept
	{
		if (!g_hasCamWorldYaw.load(std::memory_order_acquire)) {
			return false;
		}
		outYawRad = g_camWorldYaw.load(std::memory_order_relaxed);
		return true;
	}

	bool Directional::TryGetCameraWorldPitch(float& outPitchRad) noexcept
	{
		if (!g_hasCamWorldPitch.load(std::memory_order_relaxed)) {
			return false;
		}
		outPitchRad = g_camWorldPitch.load(std::memory_order_relaxed);
		return true;
	}

	bool Directional::IsCameraFreeOrbiting() noexcept
	{
		return g_cameraFreeOrbiting.load(std::memory_order_relaxed);
	}

	void Directional::SyncMenuAndCameraState() noexcept
	{
		const bool scannerOpen = ProbeHandScannerOpenMainThread();
		g_scannerOpen.store(scannerOpen, std::memory_order_relaxed);

		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool inThirdPerson = (cam && cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
		if (!inThirdPerson) {
			const bool needsDisarm =
				g_thirdPersonStateDirty.load(std::memory_order_acquire) ||
				g_active.load(std::memory_order_relaxed) ||
				g_loweredWeapon360Active.load(std::memory_order_relaxed) ||
				g_combatSmoothActive.load(std::memory_order_relaxed) ||
				g_combatAimCatchUpActive.load(std::memory_order_relaxed);
			if (needsDisarm) {
				void* tpState = cam ? cam->cameraStates[RE::CameraState::kThirdPerson] : nullptr;
				DisarmThirdPersonOwnership(tpState);
			}
			return;
		}

		// UI::PerformInputProcessing runs before PlayerCamera::Update. Release
		// free orbit on combat input here so SetFreeRotationMode sees the
		// correct camera state in the same update.
		if (!g_loweredWeapon360Active.load(std::memory_order_relaxed) ||
		    !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			return;
		}

		auto* player = RE::PlayerCharacter::GetSingleton();
		if (!player) {
			return;
		}
		const bool  isSittingOrSleeping = State::IsSittingOrSleeping(*player);
		const std::uint8_t weaponState = State::WeaponState(*player);
		if (weaponState == 0u) {
			// Seamless handoff into holstered 360° handled in ThirdPersonUpdate without disarming camera.
			return;
		}

		const auto input = Input::ReadSnapshot();
		const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
		const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
		const auto osfDecision = EvaluateOsfPlayback(
			osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
		const auto nowNs = NowSteadyNs();
		const double nowSec = static_cast<double>(nowNs) * 1e-9;
		const bool recentCombatInput =
			input.lastCombatInputNs != 0ull &&
			nowNs >= input.lastCombatInputNs &&
			(nowNs - input.lastCombatInputNs) <= 150'000'000ull;
		void* tpState = cam ? cam->cameraStates[RE::CameraState::kThirdPerson] : nullptr;
		const bool tpValid = IsValidThirdPersonState(tpState);
		const bool preIsAiming =
			(tpValid && (*reinterpret_cast<const std::uint8_t*>(reinterpret_cast<const std::byte*>(tpState) + kTpIsAimingOffset) != 0u)) ||
			ProbePlayerNativeAiming(player);
		const auto weaponPosture = ProbePlayerWeaponPosture(player, weaponState, preIsAiming);

		LoweredWeapon360Controller::Output out{};
		bool  snappedOut = false;
		bool  enabledNow = false;
		const bool facingBlocked = ShouldYieldFacing(isSittingOrSleeping, scannerOpen, osfDecision);
		bool  motionMatchingEnabled = false;
		bool  combatLocomotionEnabled = false;
		float snappedCamWorldYaw = 0.0f;
		bool  hasSnappedCamYaw = false;
		bool  vanityBlending = false;
		{
			std::scoped_lock l{ g_stateLock };
			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
			enabledNow = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
			motionMatchingEnabled = g_cachedFeelProfile.enableMotionMatching;
			combatLocomotionEnabled = g_cachedFeelProfile.enableCombatLocomotion;
			const bool loweredFeatureEnabled =
				enabledNow &&
				g_cachedFeelProfile.enableLoweredWeapon360 &&
				g_isUsingScreenSpaceHooked.load(std::memory_order_relaxed);
			out = g_lowered360Ctrl.Update({
				.nowSec = nowSec,
				.featureEnabled = loweredFeatureEnabled,
				.inThirdPerson = true,
				.paused = paused,
				.weaponState = weaponState,
				.isWeaponLowered = weaponPosture.isWeaponLowered,
				.isAimingNative = preIsAiming,
				.aimHeld = input.IsHeld(Input::Action::kSecondaryAttack),
				.attackHeld = input.IsHeld(Input::Action::kPrimaryAttack),
				.meleeHeld = input.IsHeld(Input::Action::kMelee),
				.altAttackHeld = input.IsHeld(Input::Action::kAltAttack),
				.recentCombatInput = recentCombatInput,
				.combatEventActive = Audio::Footsteps::IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy,
				.blockedBySpecialState = g_lowered360Blocked.load(std::memory_order_relaxed),
				.powerTargetAim = Audio::Footsteps::IsPowerTargetAimActive(),
				.isSittingOrSleeping = isSittingOrSleeping,
				.osfBlocksLocomotion = facingBlocked,
			});
			if (!out.active) {
				snappedOut = true;
				if (tpValid) {
					auto* tpBytes = reinterpret_cast<std::byte*>(tpState);
					vanityBlending = (*reinterpret_cast<const float*>(tpBytes + kTpVanityBlendOffset) >= 0.01f);
					if (g_was360ActiveIn3P) {
						auto tpFreeRot = ReadThirdPersonFreeRot(tpBytes);
						DisarmScreenSpaceFreeRotation(tpFreeRot);
						WriteThirdPersonFreeRot(tpBytes, tpFreeRot);
						snappedCamWorldYaw = tpFreeRot.ResolveWorldYaw();
						hasSnappedCamYaw = true;
						g_math.Reset();
					}
				}
				g_was360ActiveIn3P = false;
			}
		}
		if (snappedOut) {
			const bool masterEnabled = g_enabled.load(std::memory_order_relaxed) &&
			                           g_rigCompatible.load(std::memory_order_relaxed);
			const bool combatSmoothNow =
				masterEnabled && motionMatchingEnabled && combatLocomotionEnabled && !paused &&
				!facingBlocked && g_combatSmoothAllowed.load(std::memory_order_relaxed);
			const bool aimCatchUpNow =
				masterEnabled && !paused && !facingBlocked && !vanityBlending &&
				(preIsAiming || weaponState == 2u || out.combatRaiseHeld || out.combatSnapAlignActive) &&
				CanCorrectCombatAim(enabledNow, motionMatchingEnabled, combatLocomotionEnabled);
			if (hasSnappedCamYaw) {
				g_camWorldYaw.store(snappedCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
			}
			g_loweredWeapon360Active.store(false, std::memory_order_relaxed);
			g_active.store(false, std::memory_order_relaxed);
			g_cameraFreeOrbiting.store(vanityBlending, std::memory_order_relaxed);
			g_combatSmoothActive.store(combatSmoothNow, std::memory_order_relaxed);
			g_combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);
			g_combatSnapAlignActive.store(aimCatchUpNow && out.combatSnapAlignActive, std::memory_order_relaxed);
			g_inReversalBrake.store(false, std::memory_order_relaxed);
			g_inReversalPivot.store(false, std::memory_order_relaxed);
			g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
			g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
		}
	}

	Directional::HavokContactSnapshot Directional::ReadPlayerHavokContact() noexcept
	{
		HavokContactSnapshot out{};
		const auto* player = RE::PlayerCharacter::GetSingleton();
		void* ctrl = ReadPlayerCharController(player);
		if (!ctrl) {
			return out;
		}
		g_cachedPlayerCharCtrl.store(ctrl, std::memory_order_relaxed);
		const auto* ctrlBytes = reinterpret_cast<const std::byte*>(ctrl);
		out.valid = true;
		out.wallContact = (*reinterpret_cast<const std::uint8_t*>(ctrlBytes + kCharCtrlWallContactOffset) != 0u);
		const float rad = *reinterpret_cast<const float*>(ctrlBytes + kCharCtrlRadiusOffset);
		out.capsuleRadiusM = (std::isfinite(rad) && rad >= 0.12f && rad <= 0.75f) ? rad : 0.35f;
		const auto* wn = reinterpret_cast<const float*>(ctrlBytes + kCharCtrlWallNormalOffset);
		if (std::isfinite(wn[0]) && std::isfinite(wn[1]) && std::isfinite(wn[2])) {
			const float lenSq = wn[0] * wn[0] + wn[1] * wn[1] + wn[2] * wn[2];
			if (lenSq > 1e-4f && lenSq < 4.0f) {
				const float invLen = 1.0f / std::sqrt(lenSq);
				out.wallNormal[0] = wn[0] * invLen;
				out.wallNormal[1] = wn[1] * invLen;
				out.wallNormal[2] = wn[2] * invLen;
			}
		}
		return out;
	}

	void Directional::OnWorldReset()
	{
		{
			std::scoped_lock rml{ g_rmLock };
			g_rmSlot = {};
		}
		std::scoped_lock l{ g_stateLock };
		if (g_wasScreenSpaceApplied) {
			WriteScreenSpaceSetting(false);
			g_wasScreenSpaceApplied = false;
		}
		g_math.Reset();
		g_gaitResolver.Reset();
		g_smoothMover.Reset();
		g_pendingGroundSync.store(0, std::memory_order_release);
		g_groundController = 0;
		g_groundPosition.Reset();
		g_lowered360Ctrl.Reset();
		g_was360ActiveIn3P = false;
		g_wasSmoothDriving = false;
		g_thirdPersonStateDirty.store(false, std::memory_order_release);
		g_rigCompatible.store(true, std::memory_order_relaxed);
		g_active.store(false, std::memory_order_relaxed);
		g_loweredWeapon360Active.store(false, std::memory_order_relaxed);
		g_lowered360Blocked.store(false, std::memory_order_relaxed);
		g_interactionFacingBlocked.store(false, std::memory_order_relaxed);
		g_combatSmoothActive.store(false, std::memory_order_relaxed);
		g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
		g_scannerOpen.store(false, std::memory_order_relaxed);
		g_osfMovementLocked.store(false, std::memory_order_relaxed);
		g_nativeMovementOverride.store(false, std::memory_order_relaxed);
		g_smoothMoverAllowed.store(false, std::memory_order_relaxed);
		g_combatSmoothAllowed.store(false, std::memory_order_relaxed);
		g_smoothValid.store(false, std::memory_order_relaxed);
		g_walkMode.store(false, std::memory_order_relaxed);
		g_sprinting.store(false, std::memory_order_relaxed);
		g_sneaking.store(false, std::memory_order_relaxed);
		g_powerTargetAimActive.store(false, std::memory_order_relaxed);
		g_inReversalBrake.store(false, std::memory_order_relaxed);
		g_inReversalPivot.store(false, std::memory_order_relaxed);
		g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
		g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
		g_liveSpeedScale.store(1.0f, std::memory_order_relaxed);
		g_groundMovementLocked.store(false, std::memory_order_relaxed);
		g_desiredTargetSpeed.store(-1.0f, std::memory_order_relaxed);
		g_velX.store(0.0f, std::memory_order_relaxed);
		g_velY.store(0.0f, std::memory_order_relaxed);
		g_cmdVelX.store(0.0f, std::memory_order_relaxed);
		g_cmdVelY.store(0.0f, std::memory_order_relaxed);
		PublishMotion(0, 0.0f);
		g_hasCamWorldYaw.store(false, std::memory_order_relaxed);
		g_hasCamWorldPitch.store(false, std::memory_order_relaxed);
		g_cameraFreeOrbiting.store(false, std::memory_order_relaxed);
		g_extDrive3DActive.store(false, std::memory_order_relaxed);
		g_extDriveLeftGround.store(false, std::memory_order_relaxed);
		g_lastExtDriveActiveNs.store(0, std::memory_order_relaxed);
		g_cachedPlayerCharCtrl.store(nullptr, std::memory_order_relaxed);
	}
}
