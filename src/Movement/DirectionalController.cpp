#include "Movement/DirectionalController.h"

#include "API/CharacterBus.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Movement/CameraFraming.h"
#include "Movement/CameraSpring.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "State/InterOp.h"
#include "Telemetry/TelemetryObserver.h"

#include "RE/A/ActorValueOwner.h"
#include "RE/A/ActorValues.h"
#include "RE/C/ControlMap.h"
#include "RE/M/Main.h"
#include "RE/N/NiNode.h"
#include "RE/N/NiUpdateData.h"
#include "RE/P/PlayerCamera.h"
#include "RE/P/PlayerCharacter.h"
#include "RE/U/UI.h"
#include "REL/THook.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <intrin.h>
#include <mutex>
#include <optional>

namespace OSF::Locomotion::Movement
{
	namespace
	{
		// Verified 1.16.244.0 IDs & offsets (static-proven via versionlib-1-16-244-0.bin + exe_query).
		//
		// Starfield 1.16.244.0 contains a complete native 360-degree camera-relative orient-to-movement
		// subsystem gated by Actor::IsUsingScreenSpaceMovement (0x141926970), which checks:
		//   - not furniture camera (0x141e8f590 checks cameraStates[21] kFurniture; does NOT check kFirstPerson!)
		//   - weapon holstered (weaponState not in {2..5}) and not in combat/aim
		//   - bUseScreenSpaceMovement:Controls Setting bool at AddressLib ID 923352 (0x145f44850) + 0x08.
		// Because Actor::IsUsingScreenSpaceMovement does NOT check kFirstPerson and ThirdPersonState::Update
		// stops ticking the moment PlayerCamera leaves kThirdPerson, OSF Locomotion MUST:
		//   1. Never enable bUseScreenSpaceMovement:Controls at boot or while outside kThirdPerson
		//   2. Immediately disarm all 360/SmoothMover state & clear bUseScreenSpaceMovement:Controls in
		//      ThirdPersonState::End (vtable slot 11), SyncMenuAndCameraState, and OnWorldReset
		//   3. Guard every movement/look/graph-var hook live on PlayerCamera::currentState == kThirdPerson.
		constexpr REL::ID        kScreenSpaceSettingId{ 923352 };  // RVA 0x5f44850
		constexpr std::ptrdiff_t kSettingValueOffset = 0x08;
		constexpr std::ptrdiff_t kSettingNamePtrOffset = 0x18;
		constexpr const char*    kExpectedSettingName = "bUseScreenSpaceMovement:Controls";

		// Verified 1.16.244.0 camera framing & FOV Setting globals (each verified via +0x18 Setting::name at init).
		constexpr REL::ID        kTpWorldFovSettingId{ 915728 };     // RVA 0x5f27468 ("fTPWorldFOV:Camera")
		constexpr REL::ID        kAimFovSettingId{ 912659 };         // RVA 0x5f06dd8 ("f3rdPersonAimFOV:ThirdPersonCam")
		constexpr REL::ID        kAimFovSecSettingId{ 912662 };      // RVA 0x5f06df8 ("f3rdPersonAimFOVAnimateSec:ThirdPersonCam")
		constexpr REL::ID        kFarCamDistSettingId{ 926257 };     // RVA 0x5f561f8 ("fFarCameraDistanceOffset:Camera")
		constexpr REL::ID        kPitchFarZoomSettingId{ 926260 };   // RVA 0x5f56218 ("fPitchFarCameraZoomScalar:Camera")
		constexpr const char*    kExpectedTpWorldFovName = "fTPWorldFOV:Camera";
		constexpr const char*    kExpectedAimFovName = "f3rdPersonAimFOV:ThirdPersonCam";
		constexpr const char*    kExpectedAimFovSecName = "f3rdPersonAimFOVAnimateSec:ThirdPersonCam";
		constexpr const char*    kExpectedFarCamDistName = "fFarCameraDistanceOffset:Camera";
		constexpr const char*    kExpectedPitchFarZoomName = "fPitchFarCameraZoomScalar:Camera";

		constexpr REL::ID        kThirdPersonStateVtbl{ 459751 };
		constexpr std::size_t    kThirdPersonEndSlot = 11;           // +0x58 = 0x141e951b0 (verified 1.16.244.0)
		constexpr std::size_t    kThirdPersonUpdateSlot = 12;        // +0x60 = 0x141e954a0 (verified 1.16.244.0)
		constexpr std::size_t    kNiNodeUpdateUpwardSlot = 93;       // +0x2e8 verified in 0x141e96413 -> 0x142bd2990
		constexpr std::ptrdiff_t kTpStateIdOffset = 0x50;
		constexpr std::ptrdiff_t kTpTranslationOffset = 0x190;       // verified 0x141e9588b / 0x141e96331
		constexpr std::ptrdiff_t kTpFreeRotXOffset = 0x1E4;
		constexpr std::ptrdiff_t kTpCameraNodeOffset = 0x1F8;        // Camera3rd NiAVObject* (0x141e9b92f)
		constexpr std::ptrdiff_t kTpCameraTargetNodeOffset = 0x200;  // Camera3rdTarget NiAVObject* (0x141e9b93f / 0x141e957f0)
		constexpr std::ptrdiff_t kTpAnimatedCamNodeOffset = 0x210;   // cutscene/furniture camera node override (0x141e9b959)
		constexpr std::ptrdiff_t kTpTargetZoomOffset = 0x224;
		constexpr std::ptrdiff_t kTpCurrentZoomOffset = 0x228;
		constexpr std::ptrdiff_t kTpTargetYawOffset = 0x22C;
		constexpr std::ptrdiff_t kTpCurrentYawOffset = 0x230;
		constexpr std::ptrdiff_t kTpPrevFreeRotXOffset = 0x248;
		constexpr std::ptrdiff_t kTpVanityBlendOffset = 0x264;       // vanity camera blend [0..1] (0x141e959b0)
		constexpr std::ptrdiff_t kTpFreeRotEnabledOffset = 0x288;
		constexpr std::ptrdiff_t kTpPrevFreeRotEnabledOffset = 0x289;
		constexpr std::ptrdiff_t kTpIsFarCameraOffset = 0x28A;       // Starfield V-key Close 3P (0) vs Far 3P (1) (0x141e9ba48)
		constexpr std::ptrdiff_t kTpScreenSpaceFreeRotOffset = 0x28F;// verified 0x141e94ccc / 0x141e94d81 / 0x141e9a40c / 0x141e9a4a6
		constexpr std::ptrdiff_t kTpIsAimingOffset = 0x290;          // native 3P ADS flag (0x141e95dce / 0x141e95ef9)

		// PlayerCharacter primary vtable (RVA 0x4cbc448, ID 452447, COL subobject offset 0),
		// slot 382 (+0xBF0) = ShouldTurnWithCamera (0x141a338b0, ID 102676).
		// Even with bUseScreenSpaceMovement:Controls = 1, ShouldTurnWithCamera returns true whenever
		// mouse look is active without vanity-cam held ([PlayerControls+0x220]+0x58 && ![+0xB2]).
		// When ShouldTurnWithCamera is true:
		//   1. ThirdPersonState::HandleLookInput (0x141e9a71a, virtual) zeroes freeRotX every frame
		//      so the camera cannot orbit.
		//   2. PlayerCharacter::FilterMovementData (0x141a64a34, direct CALL5) reads PlayerControls+0x64
		//      (mouse look) to turn the player in place and snaps heading to currentYaw on WASD.
		//   3. PlayerCharacter+0x6A0 slot 4 (0x141a65155, direct CALL5) returns false, disabling
		//      MovementHandlerAgentPlayerControls smooth screen-space yaw convergence.
		//   4. YawRateHelper (0x141a3bdc0, direct CALL5) & camera node update (0x141e8753f, direct CALL5)
		//      treat the player as camera-locked.
		// Returning false from ShouldTurnWithCamera while holstered in 3rd person lets all 15
		// bUseScreenSpaceMovement engine paths operate cleanly end-to-end.
		constexpr REL::ID        kPlayerCharacterVtbl{ 452447 };
		constexpr std::size_t    kPlayerShouldTurnWithCameraSlot = 382;
		constexpr REL::ID        kShouldTurnWithCameraId{ 102676 };  // RVA 0x1a338b0

		constexpr REL::ID        kFilterMovementDataId{ 102905 };    // RVA 0x1a64700
		constexpr std::ptrdiff_t kFilterShouldTurnCallOff = 0x334;   // 0x141a64a34

		constexpr REL::ID        kSmoothScreenSpaceTurnId{ 102908 }; // RVA 0x1a65130 (vtbl 452435 slot 4)
		constexpr std::ptrdiff_t kSmoothTurnShouldTurnCallOff = 0x25;// 0x141a65155

		constexpr REL::ID        kYawRateHelperId{ 102708 };         // RVA 0x1a3bda0
		constexpr std::ptrdiff_t kYawRateShouldTurnCallOff = 0x20;   // 0x141a3bdc0

		constexpr REL::ID        kTpCameraNodeUpdateId{ 113343 };    // RVA 0x1e86cd0
		constexpr std::ptrdiff_t kTpCamNodeShouldTurnCallOff = 0x86f;// 0x141e8753f

		// PlayerCharacter::UpdateGraphVariables (RVA 0x1a3ce80, ID 102724) + 0x253 -> 0x141a3d0d3:
		// Direct CALL5 to ShouldTurnWithCamera (0x141a338b0). Feeds the result into SetGraphVariableBool
		// (0x141a3d668); when true, Havok's locomotion graph rotates extracted root motion (anim dPos)
		// by camYaw - head so WASD moves along camYaw instead of character heading!
		constexpr REL::ID        kGraphVarsUpdateId{ 102724 };       // RVA 0x1a3ce80
		constexpr std::ptrdiff_t kGraphVarsShouldTurnCallOff = 0x253;// 0x141a3d0d3
		// SetGraphVariableFloat (RVA 0xf0a450, ID 73225):
		//   ID 102724 + 0x837 (0x141a3d6b7) writes "LookHeadingOffset" = WrapPi(camYaw - head)
		//   ID 102724 + 0x85B (0x141a3d6db) writes "LookHeading"       = WrapPi(camYaw)
		// When LookHeadingOffset != 0, Starfield's Havok locomotion graph rotates extracted root motion
		// (BSTransformDeltaEvent.deltaPos) by LookHeadingOffset so the capsule moves along camYaw instead
		// of character heading. Zeroing LookHeadingOffset (and setting LookHeading = WrapPi(head)) while
		// holstered 360 mode is active keeps Havok root motion aligned with the character's forward heading.
		constexpr REL::ID        kSetGraphVarFloatId{ 73225 };       // RVA 0xf0a450
		constexpr std::ptrdiff_t kLookHeadingOffsetCallOff = 0x837;  // 0x141a3d6b7
		constexpr std::ptrdiff_t kLookHeadingCallOff = 0x85B;        // 0x141a3d6db
		constexpr std::ptrdiff_t kActorGraphHolderOffset = 0x60;

		// ApplyMovement (0x1412b0170, ID 82091) + 0x4A4 -> 0x1412b0614: `call qword ptr [rax + 0xbf0]`.
		// During vanilla Idle -> Run_Start (~0.9s), the behavior graph sets actor flag 0x800; if this
		// call site sees ShouldTurnWithCamera() == false (r12b = 0), ApplyMovement zeroes dt * yawVel
		// (0x1412b0681) and keeps only vanilla Run_Start's 0-yaw root motion. Returning true at THIS
		// specific call site (0x1412b0614 -> ret 0x1412b061a) tells ApplyMovement to apply
		// MovementController.angVel (0 when standing still, ±9.6 rad/s when turning) from frame 1.
		//
		// ApplyMovement + 0x899 -> 0x1412b0a09: direct CALL5 to CommitMovementDelta (0x1412afaf0, ID 82089).
		// During Starfield's ~1.0s post-touchdown JumpLand graph state, ApplyMovement takes its motion-driven
		// branch (0x1412b09a5) which bypasses MovementPostUpdateArbiter::SetDelta and commits vanilla 5.0 m/s
		// straight-ahead delta directly into CommitMovementDelta. Hooking this CALL5 closes that ~1.0s blind
		// spot so SmoothMover owns horizontal velocity seamlessly from frame 0 of landing (leaving airborne,
		// boostpack, mantle, and vertical a_dPos[2] untouched).
		constexpr REL::ID        kApplyMovementId{ 82091 };          // RVA 0x12b0170
		constexpr std::ptrdiff_t kApplyMoveShouldTurnOff = 0x4A4;    // 0x1412b0614 (FF 90 F0 0B 00 00)
		constexpr REL::ID        kCommitMovementDeltaId{ 82089 };    // RVA 0x12afaf0
		constexpr std::ptrdiff_t kApplyMoveCommitCallOff = 0x899;    // 0x1412b0a09 (E8 E2 F0 FF FF)

		// PlayerCharacter + 0x38 BSTEventSink<BSTransformDeltaEvent> (RVA 0x4cbc418, ID 452443,
		// COL +0x38, slot 1 = ApplyMovement) and MovementPostUpdateArbiter + 0x20 (RVA 0x4d938e0,
		// ID 478990, COL +0x20, slot 1 = SetDelta):
		// Used to eliminate the wide sideways U-turn arc during sharp 180-deg W->S reversals while
		// keeping Havok's DirectionSmoothed at 0 deg (zero post-turn overshoot).
		constexpr REL::ID        kPlayerApplyMoveVtbl{ 452443 };     // RVA 0x4cbc418 (COL +0x38)
		constexpr REL::ID        kArbiterSetDeltaVtbl{ 478990 };     // RVA 0x4d938e0 (COL +0x20)
		constexpr std::ptrdiff_t kPlayerApplyMoveSubobjOffset = 0x38;

		// PlayerCharacter + 0x6A0 IMovementPlayerControlsFilter vtable (RVA 0x4cbbcd0, ID 452435,
		// COL subobject offset 0x6A0):
		//   slot 1 (+0x08) = FilterMovementData (0x141a64700, ID 102905): reversal braking speed scale.
		//   slot 2 (+0x10) = CanPickStartOrTurnIdle (0x141a650d0): gates MovementHandlerAgentPlayerControls
		//                    0x14068d0ae -> 0x14068d910 (bDoPlayerControlsPickIdle:Controls). Returning false
		//                    while holstered 360-deg mode is active prevents vanilla PickIdle from locking
		//                    r15b=1 and bypassing outData.yawVel during 180-deg pivots.
		constexpr REL::ID        kPlayerFilterVtbl{ 452435 };
		constexpr std::size_t    kPlayerFilterMovementDataSlot = 1;
		constexpr std::size_t    kPlayerFilterCanPickIdleSlot = 2;
		constexpr std::ptrdiff_t kPlayerFilterSubobjectOffset = 0x6A0;
		constexpr std::ptrdiff_t kMovementOutputAngVelZOffset = 0x18;
		constexpr std::ptrdiff_t kMovementOutputSpeedOffset = 0x30;

		constexpr std::ptrdiff_t kActorState1Offset = 0xF8;      // verified 1.16.244.0: bit 8 = ActorState::IsSprinting (0x1419acaa0)
		constexpr std::ptrdiff_t kActorWeaponStateOffset = 0xFC;

		using TpEnd_t = void(void*);
		using TpUpdate_t = void(void*, void*);
		using ShouldTurnWithCamera_t = bool(void*);
		using FilterMovementData_t = void(void*, const void*, void*, float);
		using FilterCanPickIdle_t = bool(void*);
		using SetGraphVarFloat_t = bool(void*, const void*, float, bool);
		using ApplyMovement_t = std::uint64_t(void*, void*);
		using ArbiterSetDelta_t = void(void*, float*, const float*);
		using CommitMovementDelta_t = void(void*, void*, float, float*, const float*, void*);

		std::optional<REL::THookVFT<TpEnd_t>>                g_tpEndHook;
		std::optional<REL::THookVFT<TpUpdate_t>>             g_tpUpdateHook;
		std::optional<REL::THookVFT<ShouldTurnWithCamera_t>> g_shouldTurnVftHook;
		std::optional<REL::THook<ShouldTurnWithCamera_t>>    g_shouldTurnFilterCallHook;
		std::optional<REL::THook<ShouldTurnWithCamera_t>>    g_shouldTurnSmoothCallHook;
		std::optional<REL::THook<ShouldTurnWithCamera_t>>    g_shouldTurnYawRateCallHook;
		std::optional<REL::THook<ShouldTurnWithCamera_t>>    g_shouldTurnCamNodeCallHook;
		std::optional<REL::THook<ShouldTurnWithCamera_t>>    g_shouldTurnGraphVarsCallHook;
		std::optional<REL::THook<SetGraphVarFloat_t>>        g_lookHeadingOffsetCallHook;
		std::optional<REL::THook<SetGraphVarFloat_t>>        g_lookHeadingCallHook;
		std::optional<REL::THookVFT<FilterMovementData_t>>   g_filterMoveVftHook;
		std::optional<REL::THookVFT<FilterCanPickIdle_t>>    g_filterCanPickIdleVftHook;
		std::optional<REL::THookVFT<ApplyMovement_t>>        g_applyMoveVftHook;
		std::optional<REL::THookVFT<ArbiterSetDelta_t>>      g_arbiterSetDeltaVftHook;
		std::optional<REL::THook<CommitMovementDelta_t>>     g_commitMoveDeltaCallHook;
		std::uintptr_t                                       g_applyMoveShouldTurnRetAddr = 0;
		thread_local bool                                    t_inPlayerApplyMove = false;
		thread_local bool                                    t_appliedDeltaThisMove = false;

		std::atomic_bool   g_rawLayoutSupported{ false };
		std::atomic_bool   g_settingVerified{ false };
		std::atomic_bool   g_fovSettingsVerified{ false };
		std::atomic_bool   g_farZoomSettingsVerified{ false };
		std::atomic_bool   g_fovOverrideOwnedAtomic{ false };
		std::atomic<std::uint8_t> g_lastLoggedFramingPreset{ 0u };
		std::atomic_bool   g_stridePresent{ false };
		std::atomic_bool   g_masterToggleOverrideStride{ false };
		std::atomic_bool   g_enabled{ true };
		std::atomic_bool   g_effectiveDirectionalEnabled{ false };
		std::atomic_bool   g_active{ false };
		std::atomic_bool   g_combatSmoothActive{ false };
		std::atomic_bool   g_combatAimCatchUpActive{ false };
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
		std::atomic_bool   g_airborneForCamera{ false };
		std::atomic_bool   g_inReversalBrake{ false };
		std::atomic_bool   g_inReversalPivot{ false };
		std::atomic<float> g_committedTurnSign{ 0.0f };
		std::atomic<float> g_activeTurnSign{ 0.0f };
		std::atomic<float> g_liveSpeedScale{ 1.0f };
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
		std::atomic<std::int64_t> g_lastFilterQpc{ 0 };
		std::atomic<double>       g_qpcInvFreqAtomic{ 0.0 };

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
		DirectionalMath         g_math;
		GaitSpeedResolver       g_gaitResolver;
		SmoothMover             g_smoothMover;
		CameraSpringController  g_cameraSpring;
		CameraFramingController g_cameraFraming;
		bool                    g_fovOverrideOwned = false;
		float                   g_savedTpWorldFov = 90.0f;
		float                   g_savedAimFov = 50.0f;
		float                   g_savedAimFovSec = 0.15f;
		std::int64_t                g_lastCamQpc = 0;
		double                      g_qpcInvFreq = 0.0;
		Math::RollingDtSmoother<4>  g_camDtSmoother;
		bool                        g_wasScreenSpaceApplied = false;
		bool                   g_wasHolsteredIn3P = false;
		bool                   g_wasSmoothDriving = false;

		bool HasVtableSubobjectOffset(REL::ID a_id, std::uint32_t a_expectedOffset) noexcept
		{
			const auto  vtbl = REL::Relocation<std::uintptr_t>{ a_id }.address();
			const auto* locator = *reinterpret_cast<const std::uint32_t* const*>(vtbl - sizeof(void*));
			return locator && locator[1] == a_expectedOffset;
		}

		bool IsCall5To(std::uintptr_t a_callSite, std::uintptr_t a_expectedTarget) noexcept
		{
			const auto* bytes = reinterpret_cast<const std::uint8_t*>(a_callSite);
			if (bytes[0] != 0xE8) {
				return false;
			}
			std::int32_t rel = 0;
			std::memcpy(&rel, bytes + 1, sizeof(rel));
			const auto actualTarget = static_cast<std::uintptr_t>(
				static_cast<std::intptr_t>(a_callSite + 5) + static_cast<std::intptr_t>(rel));
			return actualTarget == a_expectedTarget;
		}

		bool IsInThirdPersonCameraNow() noexcept
		{
			const auto* cam = RE::PlayerCamera::GetSingleton();
			return cam && (cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
		}

		bool ShouldSuppressPlayerTurnWithCamera(const void* a_actor) noexcept
		{
			if (!g_active.load(std::memory_order_relaxed) || !IsInThirdPersonCameraNow()) {
				return false;
			}
			const auto* player = RE::PlayerCharacter::GetSingleton();
			return player && a_actor == static_cast<const void*>(player);
		}

		bool Hook_ShouldTurnWithCamera_VFT(void* a_actor)
		{
			if (ShouldSuppressPlayerTurnWithCamera(a_actor)) {
				if (g_applyMoveShouldTurnRetAddr != 0 &&
					reinterpret_cast<std::uintptr_t>(_ReturnAddress()) == g_applyMoveShouldTurnRetAddr) {
					return true;
				}
				return false;
			}
			return (*g_shouldTurnVftHook)(a_actor);
		}

		template <auto& HookOpt>
		bool Hook_ShouldTurnWithCamera_Call(void* a_actor)
		{
			if (ShouldSuppressPlayerTurnWithCamera(a_actor)) {
				return false;
			}
			return (*HookOpt)(a_actor);
		}

		bool Hook_SetLookHeadingOffset(void* a_graphHolder, const void* a_varName, float a_value, bool a_flag)
		{
			if (a_graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto* owner = reinterpret_cast<const std::byte*>(a_graphHolder) - kActorGraphHolderOffset;
				if (player && owner == reinterpret_cast<const std::byte*>(player)) {
					return (*g_lookHeadingOffsetCallHook)(a_graphHolder, a_varName, 0.0f, a_flag);
				}
			}
			return (*g_lookHeadingOffsetCallHook)(a_graphHolder, a_varName, a_value, a_flag);
		}

		bool Hook_SetLookHeading(void* a_graphHolder, const void* a_varName, float a_value, bool a_flag)
		{
			if (a_graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto* owner = reinterpret_cast<const std::byte*>(a_graphHolder) - kActorGraphHolderOffset;
				if (player && owner == reinterpret_cast<const std::byte*>(player)) {
					return (*g_lookHeadingCallHook)(a_graphHolder, a_varName, WrapPi(player->data.angle.z), a_flag);
				}
			}
			return (*g_lookHeadingCallHook)(a_graphHolder, a_varName, a_value, a_flag);
		}

		bool VerifyNamedSetting(REL::ID a_id, const char* a_expectedName) noexcept
		{
			const auto  addr = REL::Relocation<std::uintptr_t>{ a_id }.address();
			const auto* bytes = reinterpret_cast<const std::byte*>(addr);
			const auto* name = *reinterpret_cast<const char* const*>(bytes + kSettingNamePtrOffset);
			return name && std::strcmp(name, a_expectedName) == 0;
		}

		float ReadFloatSetting(REL::ID a_id) noexcept
		{
			const auto addr = REL::Relocation<std::uintptr_t>{ a_id }.address();
			return *reinterpret_cast<const float*>(addr + kSettingValueOffset);
		}

		void WriteFloatSetting(REL::ID a_id, float a_value) noexcept
		{
			const auto addr = REL::Relocation<std::uintptr_t>{ a_id }.address();
			*reinterpret_cast<float*>(addr + kSettingValueOffset) = a_value;
		}

		void RestoreVanillaFovSettingsLocked() noexcept
		{
			if (!g_fovOverrideOwned) {
				return;
			}
			if (g_fovSettingsVerified.load(std::memory_order_relaxed)) {
				WriteFloatSetting(kTpWorldFovSettingId, g_savedTpWorldFov);
				WriteFloatSetting(kAimFovSettingId, g_savedAimFov);
				WriteFloatSetting(kAimFovSecSettingId, g_savedAimFovSec);
			}
			g_fovOverrideOwned = false;
			g_fovOverrideOwnedAtomic.store(false, std::memory_order_relaxed);
		}

		bool VerifyScreenSpaceSetting() noexcept
		{
			return VerifyNamedSetting(kScreenSpaceSettingId, kExpectedSettingName);
		}

		void WriteScreenSpaceSetting(bool a_enable) noexcept
		{
			if (!g_settingVerified.load(std::memory_order_relaxed)) {
				return;
			}
			const auto addr = REL::Relocation<std::uintptr_t>{ kScreenSpaceSettingId }.address();
			auto*      valPtr = reinterpret_cast<std::uint8_t*>(addr + kSettingValueOffset);
			*valPtr = a_enable ? 1u : 0u;
		}

		bool IsValidThirdPersonState(const void* a_tp) noexcept
		{
			if (!a_tp) return false;
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(a_tp);
			const auto expected = REL::Relocation<std::uintptr_t>{ kThirdPersonStateVtbl }.address();
			if (liveVptr != expected) return false;
			const auto stateId = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(a_tp) + kTpStateIdOffset);
			return stateId == RE::CameraState::kThirdPerson;
		}

		ThirdPersonFreeRotState ReadThirdPersonFreeRot(const std::byte* a_bytes) noexcept
		{
			return {
				.freeRotX = *reinterpret_cast<const float*>(a_bytes + kTpFreeRotXOffset),
				.prevFreeRotX = *reinterpret_cast<const float*>(a_bytes + kTpPrevFreeRotXOffset),
				.targetYaw = *reinterpret_cast<const float*>(a_bytes + kTpTargetYawOffset),
				.currentYaw = *reinterpret_cast<const float*>(a_bytes + kTpCurrentYawOffset),
				.freeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(a_bytes + kTpFreeRotEnabledOffset) != 0u),
				.prevFreeRotEnabled = (*reinterpret_cast<const std::uint8_t*>(a_bytes + kTpPrevFreeRotEnabledOffset) != 0u),
				.isScreenSpaceFreeRot = (*reinterpret_cast<const std::uint8_t*>(a_bytes + kTpScreenSpaceFreeRotOffset) != 0u),
			};
		}

		void WriteThirdPersonFreeRot(std::byte* a_bytes, const ThirdPersonFreeRotState& a_state) noexcept
		{
			*reinterpret_cast<float*>(a_bytes + kTpFreeRotXOffset) = a_state.freeRotX;
			*reinterpret_cast<float*>(a_bytes + kTpPrevFreeRotXOffset) = a_state.prevFreeRotX;
			*reinterpret_cast<float*>(a_bytes + kTpTargetYawOffset) = a_state.targetYaw;
			*reinterpret_cast<float*>(a_bytes + kTpCurrentYawOffset) = a_state.currentYaw;
			*reinterpret_cast<std::uint8_t*>(a_bytes + kTpFreeRotEnabledOffset) = a_state.freeRotEnabled ? 1u : 0u;
			*reinterpret_cast<std::uint8_t*>(a_bytes + kTpPrevFreeRotEnabledOffset) = a_state.prevFreeRotEnabled ? 1u : 0u;
			*reinterpret_cast<std::uint8_t*>(a_bytes + kTpScreenSpaceFreeRotOffset) = a_state.isScreenSpaceFreeRot ? 1u : 0u;
		}

		// Immediately disarms ALL third-person directional, SmoothMover, screen-space setting,
		// free-orbit, FOV, and camera-framing ownership whenever leaving kThirdPerson (e.g. switching
		// to 1st person, dialogue, furniture, auto-vanity, flight, photo mode, or PCTransition).
		void DisarmThirdPersonOwnership(void* a_tpState) noexcept
		{
			g_active.store(false, std::memory_order_relaxed);
			g_combatSmoothActive.store(false, std::memory_order_relaxed);
			g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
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
			RestoreVanillaFovSettingsLocked();
			g_cameraFraming.Reset();
			g_cameraSpring.Reset();
			g_camDtSmoother.Reset();
			g_math.Reset();
			g_gaitResolver.Reset();
			g_lastCamQpc = 0;

			const bool hadOurOwnership = g_wasScreenSpaceApplied || g_wasHolsteredIn3P;
			if (g_wasScreenSpaceApplied) {
				WriteScreenSpaceSetting(false);
				g_wasScreenSpaceApplied = false;
			}
			if (hadOurOwnership && g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(a_tpState)) {
				auto* bytes = reinterpret_cast<std::byte*>(a_tpState);
				auto  tpFreeRot = ReadThirdPersonFreeRot(bytes);
				DisarmScreenSpaceFreeRotation(tpFreeRot);
				WriteThirdPersonFreeRot(bytes, tpFreeRot);
			}
			g_wasHolsteredIn3P = false;
			g_wasSmoothDriving = false;
			g_thirdPersonStateDirty.store(false, std::memory_order_release);
		}

		void Hook_ThirdPersonEnd(void* a_this)
		{
			if (g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(a_this)) {
				DisarmThirdPersonOwnership(a_this);
			}
			(*g_tpEndHook)(a_this);
		}

		// Verified 1.16.244.0 ControlMap vtable for safe active-context inspection (Hand Scanner kMonocle).
		constexpr REL::ID kControlMapVtbl{ 469954 };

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
		float ReadPlayerSpeedMultScale(RE::PlayerCharacter* a_player) noexcept
		{
			if (!a_player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return 1.0f;
			}
			const auto* avs = RE::ActorValue::GetSingleton();
			if (!avs || !avs->speedMult) {
				return 1.0f;
			}
			auto& avOwner = static_cast<RE::ActorValueOwner&>(static_cast<RE::TESObjectREFR&>(*a_player));
			const float cur = avOwner.GetActorValue(*avs->speedMult);
			const float base = avOwner.GetBaseActorValue(*avs->speedMult);
			return NormalizeSpeedMult(cur, base);
		}

		bool ComputeEffectiveDirectionalEnabled(const Config::FeelProfile& a_feel) noexcept
		{
			if (!g_enabled.load(std::memory_order_relaxed)) {
				return false;
			}
			if (a_feel.directionalMode == Config::DirectionalMode::kAuto &&
			    g_masterToggleOverrideStride.load(std::memory_order_relaxed)) {
				return true;
			}
			return Config::ResolveDirectionalEnabled(
				a_feel.directionalMode,
				g_stridePresent.load(std::memory_order_relaxed));
		}

		bool IsPlayerHolstered(const RE::PlayerCharacter* a_player, const Input::Snapshot& a_input) noexcept
		{
			if (!a_player) return false;
			const auto rawWeapon = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(a_player) + kActorWeaponStateOffset);
			const std::uint8_t weaponState = static_cast<std::uint8_t>(rawWeapon & 0x7u);
			return weaponState == 0 && !a_input.drawHeld;
		}

		void Hook_ThirdPersonUpdate(void* a_this, void* a_cameraNode)
		{
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed) || !IsValidThirdPersonState(a_this)) {
				(*g_tpUpdateHook)(a_this, a_cameraNode);
				return;
			}

			auto* player = RE::PlayerCharacter::GetSingleton();
			auto* bytes = reinterpret_cast<std::byte*>(a_this);
			auto& currentYaw = *reinterpret_cast<float*>(bytes + kTpCurrentYawOffset);
			auto& freeRotEnabled = *reinterpret_cast<std::uint8_t*>(bytes + kTpFreeRotEnabledOffset);

			auto* cam = RE::PlayerCamera::GetSingleton();
			const bool inThirdPersonNow = cam && (cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
			const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
			const bool paused = (RE::Main::GetSingleton() && RE::Main::GetSingleton()->isGameMenuPaused);
			const auto osfQuery = player ? State::InterOp::QueryOSFPlaybackOn(player) : State::OSFPlaybackQuery{};
			const auto osfDecision = EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying);
			const bool osfScene = osfDecision.playing;
			const bool osfBlocksCamera = osfDecision.blocksLocomotion;
			const bool holstered = player && IsPlayerHolstered(player, input);
			const bool scannerOpen = ProbeHandScannerOpenMainThread();
			g_scannerOpen.store(scannerOpen, std::memory_order_relaxed);

			bool enabledNow = false;
			bool combatLocomotionEnabled = true;
			bool scannerCameraFacing = false;
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				enabledNow = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
				combatLocomotionEnabled = g_cachedFeelProfile.enableCombatLocomotion;
				scannerCameraFacing = g_cachedFeelProfile.scannerCameraFacing;
			}
			g_effectiveDirectionalEnabled.store(enabledNow, std::memory_order_relaxed);
			const bool masterEnabled = g_enabled.load(std::memory_order_relaxed);
			const auto gate = EvaluateDirectionalGate({
				.enabled = enabledNow,
				.inThirdPersonState = inThirdPersonNow,
				.holstered = holstered,
				.paused = paused,
				.osfScenePlaying = osfScene,
				.scannerForcesCameraFacing = scannerOpen && scannerCameraFacing,
			});
			const bool wantsSettingOn = gate.wantsScreenSpaceSetting;
			const bool activeNow = gate.active;

			if (!osfDecision.locksMovement && !osfScene) {
				g_osfMovementLocked.store(false, std::memory_order_relaxed);
			}

			bool isSittingOrSleeping = false;
			bool isSprintingNow = false;
			bool weaponDrawn = false;
			std::uint8_t weaponState = 0u;
			if (player) {
				const auto* playerBytes = reinterpret_cast<const std::byte*>(player);
				const auto  rawState1 = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorState1Offset);
				isSprintingNow = (((rawState1 >> 8) & 1u) != 0u);
				isSittingOrSleeping = (((rawState1 >> 14) & 0x7u) != 0u);
				const auto  rawWeapon = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorWeaponStateOffset);
				weaponState = static_cast<std::uint8_t>(rawWeapon & 0x7u);
				weaponDrawn = (weaponState != 0u);
			}

			auto*       tpCamNode = *reinterpret_cast<RE::NiAVObject* const*>(bytes + kTpCameraNodeOffset);
			auto*       tpTargetNode = *reinterpret_cast<RE::NiAVObject* const*>(bytes + kTpCameraTargetNodeOffset);
			const auto* tpAnimCamNode = *reinterpret_cast<const RE::NiAVObject* const*>(bytes + kTpAnimatedCamNodeOffset);
			const float vanityBlend = *reinterpret_cast<const float*>(bytes + kTpVanityBlendOffset);
			const bool  isFarCamera = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsFarCameraOffset) != 0u);
			const bool  isAiming = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u);
			const float targetZoom = *reinterpret_cast<const float*>(bytes + kTpTargetZoomOffset);
			const float currentZoom = *reinterpret_cast<const float*>(bytes + kTpCurrentZoomOffset);
			const bool  tpCameraEligible =
				masterEnabled && inThirdPersonNow && !paused && !osfBlocksCamera &&
				!isSittingOrSleeping && (tpAnimCamNode == nullptr) && (vanityBlend < 0.01f);
			const bool  holsteredCameraStrafeEligible =
				!weaponDrawn &&
				((scannerOpen && scannerCameraFacing) || (!enabledNow && !State::InterOp::IsStridePresent()));
			const bool  strafeMovementEligible =
				(weaponDrawn && combatLocomotionEnabled) || holsteredCameraStrafeEligible;
			const bool  combatSmoothGateNow =
				!activeNow && masterEnabled && strafeMovementEligible && inThirdPersonNow && !paused && !osfBlocksCamera &&
				!isSittingOrSleeping && g_combatSmoothAllowed.load(std::memory_order_relaxed);

			float               camDt = 1.0f / 60.0f;
			float               rawCamDt = 1.0f / 60.0f;
			float               springDt = 1.0f / 60.0f;
			CameraFramingOutput framingOut{};
			RE::NiPoint3        savedCamNodeLocal{};
			RE::NiPoint3        savedTargetNodeLocal{};
			bool                modifiedCameraNodes = false;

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
				} else if (!activeNow && g_wasHolsteredIn3P) {
					// Leaving Holstered 360 mode while staying in 3P (e.g. drawing weapon while standing still):
					// clear our forced freeRotEnabled so Starfield immediately restores native combat aim lock
					// instead of leaving camera stuck in free-orbit with a frozen actor heading!
					DisarmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					g_math.Reset();
				}

				// When transitioning into holstered 360 mode (returning from 1st person, load, F6 ON,
				// sheathing a weapon, or returning from kPCTransition), seed freeRotX with the current world
				// camera yaw AND set isScreenSpaceFreeRot (+0x28F) = 1 alongside freeRotEnabled/prevFreeRotEnabled = 1:
				//   - prevFreeRotEnabled = 1 prevents ThirdPersonState::Update (0x141e95818) from subtracting
				//     actorHeading and popping the camera.
				//   - isScreenSpaceFreeRot (+0x28F) = 1 prevents ThirdPersonState::SetFreeRotationMode (0x141e9a40c)
				//     on the next frame from treating world-yaw freeRotX as a relative offset and executing
				//     player->SetHeading(heading + freeRotX), which doubled heading (~180-deg turnaround when facing South).
				if (activeNow && (!g_wasHolsteredIn3P || !tpFreeRot.freeRotEnabled || !tpFreeRot.isScreenSpaceFreeRot)) {
					ArmScreenSpaceFreeRotation(tpFreeRot);
					tpFreeRotModified = true;
					if (!g_wasHolsteredIn3P) {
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
				g_wasHolsteredIn3P = activeNow;

				// Unified simulation dt for pre-collision GASP framing & post-collision CameraSpring.
				if (paused || !inThirdPersonNow) {
					// Restore user's exact vanilla FOV settings while paused/in Settings menu or outside 3P
					// so Starfield's FOV slider displays & edits the true baseline cleanly.
					RestoreVanillaFovSettingsLocked();
					if (!inThirdPersonNow) {
						g_cameraFraming.Reset();
					}
				} else if (player) {
					LARGE_INTEGER nowQpc{};
					QueryPerformanceCounter(&nowQpc);
					if (g_qpcInvFreq <= 0.0) {
						LARGE_INTEGER freq{};
						QueryPerformanceFrequency(&freq);
						g_qpcInvFreq = (freq.QuadPart > 0) ? (1.0 / static_cast<double>(freq.QuadPart)) : 0.0;
						g_qpcInvFreqAtomic.store(g_qpcInvFreq, std::memory_order_relaxed);
					}
					if (g_lastCamQpc != 0 && g_qpcInvFreq > 0.0) {
						const double rawDt = static_cast<double>(nowQpc.QuadPart - g_lastCamQpc) * g_qpcInvFreq;
						if (rawDt >= 0.25) {
							// Returning from 1st-person, dialogue, pilot seat, menu, or loading screen:
							// re-seed camera spring & clear framing damper velocity cleanly.
							g_cameraSpring.Reset();
							g_camDtSmoother.Reset();
							g_cameraFraming.ClearVelocities();
							camDt = 0.0f;
							rawCamDt = 0.0f;
							springDt = 0.0f;
						} else if (rawDt > 0.0005 && rawDt < 0.25) {
							// Synchronize CameraSpring & framing dt to Starfield's authoritative physics a_dt
							// (filterDt) whenever fresh so dPivot / springDt equals exact true SmoothMover velocity
							// with zero QPC thread-wake jitter AND zero hitch spikes! Fall back to rawCamDt when stale.
							rawCamDt = std::clamp(static_cast<float>(rawDt), 0.001f, 0.05f);
							const auto filterQpc = g_lastFilterQpc.load(std::memory_order_relaxed);
							const float filterDt = g_lastFilterDt.load(std::memory_order_relaxed);
							const double filterAge = (filterQpc != 0 && g_qpcInvFreq > 0.0)
								? static_cast<double>(nowQpc.QuadPart - filterQpc) * g_qpcInvFreq
								: 1.0;
							if (filterAge >= -0.005 && filterAge <= 0.060 && filterDt > 0.001f && filterDt < 0.08f) {
								camDt = filterDt;
								springDt = filterDt;
							} else {
								camDt = (rawDt < 0.10) ? g_camDtSmoother.Smooth(static_cast<float>(rawDt)) : rawCamDt;
								springDt = rawCamDt;
							}
						} else {
							camDt = 0.0f;
							rawCamDt = 0.0f;
							springDt = 0.0f;
						}
					}
					g_lastCamQpc = nowQpc.QuadPart;

					Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);

					// Pass A (pre-collision): Opt-in UE 5.8 GASP Camera Framing & FOV on Starfield's native
					// Camera3rd (+0x1f8) / Camera3rdTarget (+0x200) rig so Starfield's native Havok sphere-cast
					// wall collision & water clamp validate the exact GASP boom-arm with zero wall clipping.
					const bool camCrouching = g_sneaking.load(std::memory_order_relaxed) &&
					                          !g_nativeMovementOverride.load(std::memory_order_relaxed);
					CameraFramingInput framingIn{};
					framingIn.canApply = tpCameraEligible;
					framingIn.weaponDrawn = weaponDrawn;
					framingIn.isAiming = isAiming;
					framingIn.isCrouching = camCrouching;
					framingIn.isSprinting = isSprintingNow;
					framingIn.isAirborne = g_airborneForCamera.load(std::memory_order_relaxed);
					const bool useAuthCamVel = g_smoothValid.load(std::memory_order_relaxed) &&
					                           !g_nativeMovementOverride.load(std::memory_order_relaxed);
					const float liveCamVx = useAuthCamVel
						? g_cmdVelX.load(std::memory_order_relaxed)
						: g_velX.load(std::memory_order_relaxed);
					const float liveCamVy = useAuthCamVel
						? g_cmdVelY.load(std::memory_order_relaxed)
						: g_velY.load(std::memory_order_relaxed);
					const float preCamYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
						? g_camWorldYaw.load(std::memory_order_relaxed)
						: preCamWorldYaw;
					framingIn.horizontalSpeedMps = std::hypot(liveCamVx, liveCamVy);
					framingIn.cameraLateralSpeedMps = liveCamVx * std::cos(preCamYaw) - liveCamVy * std::sin(preCamYaw);
					framingIn.prevWallArmDistM = g_cameraSpring.EasedArmDistanceM();
					framingIn.isFarCamera = isFarCamera;
					framingIn.currentZoom = std::isfinite(currentZoom) ? currentZoom : 0.0f;
					if (g_farZoomSettingsVerified.load(std::memory_order_relaxed)) {
						framingIn.farDistSettingM = ReadFloatSetting(kFarCamDistSettingId);
						framingIn.pitchZoomScalar = ReadFloatSetting(kPitchFarZoomSettingId);
					}
					framingIn.enginePitchRad = std::isfinite(player->data.angle.x) ? player->data.angle.x : 0.0f;
					framingIn.dt = camDt;
					if (tpCamNode && tpTargetNode) {
						framingIn.hasValidNodes = true;
						framingIn.vanillaCamX = tpCamNode->local.translate.x;
						framingIn.vanillaCamY = tpCamNode->local.translate.y;
						framingIn.vanillaCamZ = tpCamNode->local.translate.z;
						framingIn.vanillaTgtX = tpTargetNode->local.translate.x;
						framingIn.vanillaTgtY = tpTargetNode->local.translate.y;
						framingIn.vanillaTgtZ = tpTargetNode->local.translate.z;
					}
					if (g_fovSettingsVerified.load(std::memory_order_relaxed)) {
						framingIn.vanillaWorldFovDeg = g_fovOverrideOwned
							? g_savedTpWorldFov
							: ReadFloatSetting(kTpWorldFovSettingId);
					}

					framingOut = g_cameraFraming.Step(framingIn, g_cachedFeelProfile.cameraFraming);

					if (framingOut.applyNodeOverride && tpCamNode && tpTargetNode) {
						savedCamNodeLocal = tpCamNode->local.translate;
						savedTargetNodeLocal = tpTargetNode->local.translate;
						tpCamNode->local.translate.x = framingOut.camX;
						tpCamNode->local.translate.y = framingOut.camY;
						tpCamNode->local.translate.z = framingOut.camZ;
						tpTargetNode->local.translate.x = framingOut.tgtX;
						tpTargetNode->local.translate.y = framingOut.tgtY;
						tpTargetNode->local.translate.z = framingOut.tgtZ;
						modifiedCameraNodes = true;
						const auto presetByte = static_cast<std::uint8_t>(g_cachedFeelProfile.cameraFraming.preset);
						if (presetByte != 0u && framingOut.framingWeight >= 0.98f && !framingOut.transitioning &&
						    g_lastLoggedFramingPreset.load(std::memory_order_relaxed) != presetByte) {
							g_lastLoggedFramingPreset.store(presetByte, std::memory_order_relaxed);
							const float engSubY = CameraFramingController::ComputeEngineFarZoomSubtraction(
								framingIn.isFarCamera, framingIn.currentZoom,
								framingIn.farDistSettingM, framingIn.pitchZoomScalar, framingIn.enginePitchRad);
							REX::INFO("[Camera] GASP Framing settled ({}, dyn={}): vanillaCam=({:.2f},{:.2f},{:.2f}) vanillaTgt=({:.2f},{:.2f},{:.2f}) -> gaspCam=({:.2f},{:.2f},{:.2f}) gaspTgt=({:.2f},{:.2f},{:.2f}) effArm={:.2f}m far={} zoom={:.2f} fov={:.1f}->{:.1f}",
								CameraFramingController::PresetName(g_cachedFeelProfile.cameraFraming.preset),
								g_cachedFeelProfile.cameraFraming.enableDynamicFraming ? "ON" : "OFF",
								savedCamNodeLocal.x, savedCamNodeLocal.y, savedCamNodeLocal.z,
								savedTargetNodeLocal.x, savedTargetNodeLocal.y, savedTargetNodeLocal.z,
								framingOut.camX, framingOut.camY, framingOut.camZ,
								framingOut.tgtX, framingOut.tgtY, framingOut.tgtZ,
								framingOut.camY - engSubY,
								isFarCamera ? 1 : 0, framingIn.currentZoom,
								framingIn.vanillaWorldFovDeg,
								framingOut.applyFovOverride ? framingOut.worldFovDeg : framingIn.vanillaWorldFovDeg);
						}
					} else if (g_cachedFeelProfile.cameraFraming.preset == CameraFramingPreset::kOff) {
						g_lastLoggedFramingPreset.store(0u, std::memory_order_relaxed);
					}

					const float speedFovSurge =
						(tpCameraEligible && g_cachedFeelProfile.cameraFollow && !framingIn.isAiming)
						? g_cameraSpring.SpeedFovSurgeDeg()
						: 0.0f;
					if (framingOut.applyFovOverride && g_fovSettingsVerified.load(std::memory_order_relaxed)) {
						if (!g_fovOverrideOwned) {
							g_savedTpWorldFov = ReadFloatSetting(kTpWorldFovSettingId);
							g_savedAimFov = ReadFloatSetting(kAimFovSettingId);
							g_savedAimFovSec = ReadFloatSetting(kAimFovSecSettingId);
							g_fovOverrideOwned = true;
							g_fovOverrideOwnedAtomic.store(true, std::memory_order_relaxed);
						}
						const float targetWorldFov = std::min(115.0f, framingOut.worldFovDeg + speedFovSurge);
						WriteFloatSetting(kTpWorldFovSettingId, targetWorldFov);
						WriteFloatSetting(kAimFovSettingId, framingOut.aimFovDeg);
						WriteFloatSetting(kAimFovSecSettingId, framingOut.aimFovBlendSec);
					} else if (speedFovSurge > 0.02f && g_fovSettingsVerified.load(std::memory_order_relaxed)) {
						if (!g_fovOverrideOwned) {
							g_savedTpWorldFov = ReadFloatSetting(kTpWorldFovSettingId);
							g_savedAimFov = ReadFloatSetting(kAimFovSettingId);
							g_savedAimFovSec = ReadFloatSetting(kAimFovSecSettingId);
							g_fovOverrideOwned = true;
							g_fovOverrideOwnedAtomic.store(true, std::memory_order_relaxed);
						}
						WriteFloatSetting(kTpWorldFovSettingId, std::min(115.0f, g_savedTpWorldFov + speedFovSurge));
					} else if (g_fovOverrideOwned) {
						RestoreVanillaFovSettingsLocked();
					}
				}
			}

			if (inThirdPersonNow && !g_hasCamWorldYaw.load(std::memory_order_relaxed)) {
				g_camWorldYaw.store(preCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
			}
			g_active.store(activeNow, std::memory_order_relaxed);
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

			(*g_tpUpdateHook)(a_this, a_cameraNode);

			// Restore Starfield's skeleton Camera3rd / Camera3rdTarget bones immediately so Havok never sees mutated local transforms.
			if (modifiedCameraNodes) {
				tpCamNode->local.translate = savedCamNodeLocal;
				tpTargetNode->local.translate = savedTargetNodeLocal;
			}

			// Post-UpdateRotation, currentYaw (+0x230) holds the exact live world camera yaw
			// (Wrap2Pi(freeRotX) in screen-space mode, or vanilla camera yaw when disabled).
			const float postCamWorldYaw = Wrap2Pi(currentYaw);
			if (inThirdPersonNow) {
				g_camWorldYaw.store(postCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
				const float postVanityBlend = *reinterpret_cast<const float*>(bytes + kTpVanityBlendOffset);
				const bool  postFreeOrbit = (freeRotEnabled != 0u) || (postVanityBlend >= 0.01f);
				const bool  postIsAiming = (*reinterpret_cast<const std::uint8_t*>(bytes + kTpIsAimingOffset) != 0u);
				g_cameraFreeOrbiting.store(postFreeOrbit, std::memory_order_relaxed);
				const bool  aimCatchUpNow =
					!activeNow && masterEnabled && weaponDrawn && !paused && !osfBlocksCamera &&
					!isSittingOrSleeping && !postFreeOrbit && (postIsAiming || weaponState == 2u) &&
					(combatLocomotionEnabled || enabledNow);
				g_combatAimCatchUpActive.store(aimCatchUpNow, std::memory_order_relaxed);
			} else {
				g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			}

			// Pass B (post-collision): UE 5.8 GASP-style third-person camera follow, Pull=10 wall ease-out &
			// crouch offset on cameraRoot->local.translate ONLY — mouse yaw/pitch stay 100% crisp zero-lag,
			// combat hip-fire uses tighter Strafe damping (30), ADS uses exact 0 follow lag (aim-ray safe),
			// and 1P / seats / pauses / teleports / F6 OFF settle or snap cleanly.
			auto* camRoot = cam ? cam->cameraRoot.get() : nullptr;
			float postCamWorldPitch = g_camWorldPitch.load(std::memory_order_relaxed);
			if (camRoot) {
				// Starfield row-vector NiMatrix3: row 1 = world forward (+Y in model space).
				// local.rotate is freshly written by ThirdPersonState::Update in world space.
				const auto& fwd = camRoot->local.rotate.entry[1];
				if (std::isfinite(fwd.x) && std::isfinite(fwd.y) && std::isfinite(fwd.z)) {
					const float horiz = std::hypot(fwd.x, fwd.y);
					if (horiz > 1e-4f || std::abs(fwd.z) > 1e-4f) {
						postCamWorldPitch = std::atan2(fwd.z, horiz);
						g_camWorldPitch.store(postCamWorldPitch, std::memory_order_relaxed);
						g_hasCamWorldPitch.store(true, std::memory_order_relaxed);
					}
				}
			}
			if (inThirdPersonNow && camRoot && player && !paused) {
				CameraVec3 dampedPos{};
				bool applyNudge = false;
				float camPitchRotRad = 0.0f;
				float camRollRotRad = 0.0f;
				{
					std::scoped_lock l{ g_stateLock };

					const CameraVec3 rawPos{
						camRoot->local.translate.x,
						camRoot->local.translate.y,
						camRoot->local.translate.z
					};
					const CameraVec3 playerPos{
						player->data.location.x,
						player->data.location.y,
						player->data.location.z
					};
					const bool userZooming =
						(std::isfinite(targetZoom) && std::isfinite(currentZoom) &&
						 (std::abs(targetZoom - currentZoom) > 0.008f)) ||
						framingOut.transitioning;
					const bool camFollowActive = tpCameraEligible && g_cachedFeelProfile.cameraFollow && !scannerOpen;
					const bool camCrouching = g_sneaking.load(std::memory_order_relaxed) &&
					                          !g_nativeMovementOverride.load(std::memory_order_relaxed);
					// When pre-collision GASP framing owns crouch offset, blend out post-collision crouch to avoid doubling.
					const float postCrouchScale = 1.0f - framingOut.framingWeight;
					const float carrySpeedMps = std::hypot(
						g_velX.load(std::memory_order_relaxed),
						g_velY.load(std::memory_order_relaxed));
					const bool allowBlinkGlide = API::CharacterBus::GetSingleton().QueryTeleportCarry(false).active;
					const float expectedArmDistM = (framingOut.framingWeight >= 0.98f && !framingOut.transitioning)
						? g_cameraFraming.ExpectedCamDist3D()
						: 0.0f;
					const bool allowCurveRoll = !weaponDrawn && !isAiming && !scannerOpen;
					const CameraVec3 lagOff = g_cameraSpring.ComputeLagOffset(
						playerPos,
						rawPos,
						postCamWorldYaw,
						camFollowActive,
						springDt,
						g_cachedFeelProfile.camera,
						camCrouching,
						postCamWorldPitch,
						userZooming,
						framingOut.followDampingScale,
						postCrouchScale,
						carrySpeedMps,
						allowBlinkGlide,
						expectedArmDistM,
						allowCurveRoll);
					dampedPos = { rawPos.x + lagOff.x, rawPos.y + lagOff.y, rawPos.z + lagOff.z };
					const float diffSq = lagOff.x * lagOff.x + lagOff.y * lagOff.y + lagOff.z * lagOff.z;
					applyNudge = (diffSq > 1e-8f) &&
					             std::isfinite(dampedPos.x) && std::isfinite(dampedPos.y) && std::isfinite(dampedPos.z);
					if (!weaponDrawn && !isAiming) {
						camPitchRotRad = g_cameraSpring.TotalPitchOffsetRad();
						camRollRotRad = g_cameraSpring.TotalRollOffsetRad();
					}
				}

				const bool applyRot =
					(std::isfinite(camPitchRotRad) && std::abs(camPitchRotRad) > 1e-5f) ||
					(std::isfinite(camRollRotRad) && std::abs(camRollRotRad) > 1e-5f);
				if (applyNudge || applyRot) {
					if (applyNudge) {
						camRoot->local.translate.x = dampedPos.x;
						camRoot->local.translate.y = dampedPos.y;
						camRoot->local.translate.z = dampedPos.z;
						auto* tpTrans = reinterpret_cast<float*>(bytes + kTpTranslationOffset);
						tpTrans[0] = dampedPos.x;
						tpTrans[1] = dampedPos.y;
						tpTrans[2] = dampedPos.z;
					}
					if (applyRot) {
						CameraVec3 right{
							camRoot->local.rotate.entry[0].x,
							camRoot->local.rotate.entry[0].y,
							camRoot->local.rotate.entry[0].z
						};
						CameraVec3 fwd{
							camRoot->local.rotate.entry[1].x,
							camRoot->local.rotate.entry[1].y,
							camRoot->local.rotate.entry[1].z
						};
						CameraVec3 up{
							camRoot->local.rotate.entry[2].x,
							camRoot->local.rotate.entry[2].y,
							camRoot->local.rotate.entry[2].z
						};
						if (CameraSpringController::ApplyLocalPitchAndRoll(right, fwd, up, camPitchRotRad, camRollRotRad)) {
							camRoot->local.rotate.entry[0].x = right.x;
							camRoot->local.rotate.entry[0].y = right.y;
							camRoot->local.rotate.entry[0].z = right.z;
							camRoot->local.rotate.entry[1].x = fwd.x;
							camRoot->local.rotate.entry[1].y = fwd.y;
							camRoot->local.rotate.entry[1].z = fwd.z;
							camRoot->local.rotate.entry[2].x = up.x;
							camRoot->local.rotate.entry[2].y = up.y;
							camRoot->local.rotate.entry[2].z = up.z;
						}
					}
					RE::NiUpdateData ud{};
					ud.delta = 0.0f;
					ud.flags = 0;
					ud.flags2 = 0;
					ud.flags3 = 0;
					camRoot->Update(&ud);
					if (camRoot->parent) {
						using UpdateUpwardPass_t = void (*)(RE::NiNode*, RE::NiUpdateData*);
						const auto parentVtbl = *reinterpret_cast<const std::uintptr_t* const*>(camRoot->parent);
						reinterpret_cast<UpdateUpwardPass_t>(parentVtbl[kNiNodeUpdateUpwardSlot])(camRoot->parent, &ud);
					}
				}
			}
		}

		std::uint64_t Hook_PlayerApplyMovement(void* a_thisPlus38, void* a_motionData)
		{
			const auto* player = RE::PlayerCharacter::GetSingleton();
			const bool isPlayer = player && a_thisPlus38 &&
				(reinterpret_cast<const std::byte*>(a_thisPlus38) - kPlayerApplyMoveSubobjOffset ==
				 reinterpret_cast<const std::byte*>(player));
			if (isPlayer) {
				t_inPlayerApplyMove = true;
				t_appliedDeltaThisMove = false;
			}
			const auto res = (*g_applyMoveVftHook)(a_thisPlus38, a_motionData);
			if (isPlayer) {
				t_inPlayerApplyMove = false;
				t_appliedDeltaThisMove = false;
			}
			return res;
		}

		[[nodiscard]] bool IsExternalMovementYielded() noexcept
		{
			if ((API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u) {
				return true;
			}
			const auto& footAudio = Audio::FootstepAudioBridge::GetSingleton();
			return footAudio.IsGravDashActive() || footAudio.IsExternalGlideActive();
		}

		void Hook_ArbiterSetDelta(void* a_arbiter, float* a_dPos, const float* a_dRot)
		{
			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			if (t_inPlayerApplyMove && a_dPos && a_dRot && (holsteredActive || combatSmoothActive) &&
			    IsInThirdPersonCameraNow()) {
				t_appliedDeltaThisMove = true;
				const float dt = std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
				const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
				auto* player = RE::PlayerCharacter::GetSingleton();
				// Never yield SmoothMover on single-frame stair/curb a_dPos[2] bumps — rely on
				// g_smoothMoverAllowed / g_combatSmoothAllowed + g_nativeMovementOverride (which carry
				// native iSyncJumpState, bIsMantling, boostpack, Zero-G, combat slide, and sustained
				// falling) plus direct jump/activate keys and 0-frame external movement yields!
				const bool specialInput = input.jumpHeld ||
				                          g_nativeMovementOverride.load(std::memory_order_relaxed) ||
				                          IsExternalMovementYielded();

				if (player && !specialInput) {
					const float actorHeading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
					const bool useSmooth =
						(holsteredActive
							? g_smoothMoverAllowed.load(std::memory_order_relaxed)
							: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
						g_smoothValid.load(std::memory_order_relaxed);

					if (useSmooth) {
						// UE 5.8 SmoothMover: write unified C1 2D world velocity straight into actor-local
						// horizontal a_dPos[0..1] (0 ms startup lag, smooth 90-deg curves / box cuts,
						// straight-line 180-deg braking through 0 m/s, exact 1:1 stop braking; vertical
						// a_dPos[2] and combat a_dRot untouched!).
						const float cmdVx = g_cmdVelX.load(std::memory_order_relaxed);
						const float cmdVy = g_cmdVelY.load(std::memory_order_relaxed);
						SmoothMover::WorldDeltaToActorLocal(
							cmdVx * dt, cmdVy * dt, actorHeading, a_dPos[0], a_dPos[1]);
					} else if (holsteredActive && !g_osfMovementLocked.load(std::memory_order_relaxed)) {
						// Fallback (e.g. OSF followActor overlay or SmoothMover yielded): align vanilla root motion cleanly along desired 360-deg yaw.
						const float stepDist = std::hypot(a_dPos[0], a_dPos[1]);
						const float inputMag = std::hypot(input.moveX, input.moveY);
						if (inputMag > 0.08f && stepDist > 1e-6f) {
							const float camWorldYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
								? g_camWorldYaw.load(std::memory_order_relaxed)
								: actorHeading;
							const float desiredWorldYaw = Wrap2Pi(camWorldYaw + std::atan2(input.moveX, input.moveY));
							const float headingErr = WrapPi(desiredWorldYaw - actorHeading);
							if (std::abs(headingErr) > 0.005f) {
								a_dPos[0] = std::sin(headingErr) * stepDist;
								a_dPos[1] = std::cos(headingErr) * stepDist;
							}
						}
					}
				}
			}
			(*g_arbiterSetDeltaVftHook)(a_arbiter, a_dPos, a_dRot);
		}

		void Hook_CommitMovementDelta(
			void* a_actor, void* a_moveCtrl, float a_dt, float* a_dPos, const float* a_dRot, void* a_unk6)
		{
			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			if (t_inPlayerApplyMove && !t_appliedDeltaThisMove && a_dPos && a_dRot &&
			    (holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && a_actor == static_cast<const void*>(player)) {
					const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
					const bool specialInput = input.jumpHeld ||
					                          g_nativeMovementOverride.load(std::memory_order_relaxed) ||
					                          IsExternalMovementYielded();
					const bool useSmooth =
						(holsteredActive
							? g_smoothMoverAllowed.load(std::memory_order_relaxed)
							: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
						g_smoothValid.load(std::memory_order_relaxed);
					if (!specialInput && useSmooth) {
						const float dt = (std::isfinite(a_dt) && a_dt > 0.001f && a_dt < 0.1f)
							? a_dt
							: std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
						const float actorHeading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
						const float cmdVx = g_cmdVelX.load(std::memory_order_relaxed);
						const float cmdVy = g_cmdVelY.load(std::memory_order_relaxed);
						SmoothMover::WorldDeltaToActorLocal(
							cmdVx * dt, cmdVy * dt, actorHeading, a_dPos[0], a_dPos[1]);
					}
				}
			}
			(*g_commitMoveDeltaCallHook)(a_actor, a_moveCtrl, a_dt, a_dPos, a_dRot, a_unk6);
		}

		bool Hook_FilterCanPickIdle(void* a_thisPlus6A0)
		{
			if (a_thisPlus6A0 && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto* owner = reinterpret_cast<const std::byte*>(a_thisPlus6A0) - kPlayerFilterSubobjectOffset;
				if (player && owner == reinterpret_cast<const std::byte*>(player)) {
					return false;
				}
			}
			return (*g_filterCanPickIdleVftHook)(a_thisPlus6A0);
		}

		void Hook_FilterMovementData(void* a_thisPlus6A0, const void* a_inData, void* a_outData, float a_dt)
		{
			(*g_filterMoveVftHook)(a_thisPlus6A0, a_inData, a_outData, a_dt);

			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			const bool aimCatchUpActive = !holsteredActive && g_combatAimCatchUpActive.load(std::memory_order_relaxed);
			if (!a_thisPlus6A0 || !a_outData || (!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !IsInThirdPersonCameraNow()) {
				return;
			}
			if (a_dt <= 1e-4f || a_dt >= 0.25f) {
				return;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return;
			}
			const auto* owner = reinterpret_cast<const std::byte*>(a_thisPlus6A0) - kPlayerFilterSubobjectOffset;
			if (owner != reinterpret_cast<const std::byte*>(player)) {
				return;
			}

			const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
			const float actorHeading = Wrap2Pi(player->data.angle.z);
			const float camWorldYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
				? g_camWorldYaw.load(std::memory_order_relaxed)
				: actorHeading;
			const float measuredVx = g_velX.load(std::memory_order_relaxed);
			const float measuredVy = g_velY.load(std::memory_order_relaxed);
			const float inputMag = std::hypot(input.moveX, input.moveY);
			g_lastFilterDt.store(a_dt, std::memory_order_relaxed);
			{
				LARGE_INTEGER nowFilterQpc{};
				QueryPerformanceCounter(&nowFilterQpc);
				g_lastFilterQpc.store(nowFilterQpc.QuadPart, std::memory_order_relaxed);
			}

			auto* outBytes = reinterpret_cast<std::byte*>(a_outData);
			const float vanillaOutSpeed = *reinterpret_cast<const float*>(outBytes + kMovementOutputSpeedOffset);
			// Read Starfield's exact native ActorState::IsSprinting() flag (actor+0xF8 bit 8, statically proven
			// on 1.16.244.0 via Actor.IsSprinting @ 0x141fd1430 -> ActorState::IsSprinting @ 0x1419acaa0).
			// Never drops out of toggle-sprint during curves, slopes, turns, or brief speed dips!
			const auto rawState1 = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(player) + kActorState1Offset);
			const bool sneaking = g_sneaking.load(std::memory_order_relaxed);
			const bool nativeSprinting = ((rawState1 >> 8) & 1u) != 0u;
			const bool sprinting = !sneaking && (inputMag > 0.08f) && (nativeSprinting || input.sprintHeld);

			const auto osfQuery = State::InterOp::QueryOSFPlaybackOn(player);
			const auto osfDecision = EvaluateOsfPlayback(
				osfQuery.flags, osfQuery.hasDetailedFlags, osfQuery.legacyPlaying, vanillaOutSpeed);
			const bool osfMoveLocked = osfDecision.locksMovement;
			g_osfMovementLocked.store(osfMoveLocked, std::memory_order_relaxed);

			const bool nativeOverride = g_nativeMovementOverride.load(std::memory_order_relaxed) ||
			                            IsExternalMovementYielded();
			if (!holsteredActive && !combatSmoothActive) {
				if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
					auto* angVelZPtr = reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset);
					*angVelZPtr = ComputeCombatStationaryAimAngVel(
						camWorldYaw,
						actorHeading,
						*angVelZPtr,
						a_dt,
						/*a_isAimingOrDrawing=*/true,
						g_cameraFreeOrbiting.load(std::memory_order_relaxed),
						inputMag,
						std::hypot(measuredVx, measuredVy));
				}
				return;
			}
			const bool smoothAllowed =
				!osfDecision.blocksLocomotion &&
				!nativeOverride &&
				(holsteredActive
					? g_smoothMoverAllowed.load(std::memory_order_relaxed)
					: g_combatSmoothAllowed.load(std::memory_order_relaxed)) &&
				!input.jumpHeld;

			// Read root-motion drive snapshot outside g_stateLock so locks never nest and reads never tear.
			RootMotionSlot rmSnap{};
			if (smoothAllowed) {
				std::scoped_lock rml{ g_rmLock };
				rmSnap = g_rmSlot;
			}

			// Read Starfield's live SpeedMult ActorValue outside g_stateLock.
			const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player);

			SmoothMover::StepOutput smoothOut{};
			GaitSpeedResolver::Output gaitOut{};
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				const float effectiveSpeedScale = g_cachedFeelProfile.scaleWithNativeSpeed ? rawSpeedMultScale : 1.0f;
				gaitOut = g_gaitResolver.Resolve({
					.inputMag = inputMag,
					.usingGamepadStick = input.usingGamepadStick,
					.sprinting = sprinting,
					.sneaking = sneaking,
					.holstered = holsteredActive,
					.vanillaOutSpeed = vanillaOutSpeed,
					.speedScale = effectiveSpeedScale,
					.walkSpeedMps = g_cachedFeelProfile.mover.walkSpeedMps,
					.crouchSpeedMps = g_cachedFeelProfile.mover.crouchSpeedMps,
					.crouchWalkSpeedMps = g_cachedFeelProfile.mover.crouchWalkSpeedMps,
					.jogSpeedMps = g_cachedFeelProfile.mover.jogSpeedMps,
					.sprintSpeedMps = g_cachedFeelProfile.mover.sprintSpeedMps,
				});

				const float capX = player->data.location.x;
				const float capY = player->data.location.y;

				const auto teleportCarry = API::CharacterBus::GetSingleton().QueryTeleportCarry(true);
				if (smoothAllowed) {
					if (!g_wasSmoothDriving) {
						g_smoothMover.SyncFromActual(capX, capY, measuredVx, measuredVy);
					} else {
						g_smoothMover.ObserveCapsulePosition(capX, capY, a_dt, teleportCarry.active);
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
					if (holsteredActive) {
						smoothOut = g_smoothMover.Step(
							input.moveX,
							input.moveY,
							sprinting,
							gaitOut.walkMode,
							camWorldYaw,
							actorHeading,
							a_dt,
							g_cachedFeelProfile.mover,
							sneaking,
							rmDrive,
							gaitOut.effectiveSpeedScale,
							gaitOut.movementLocked ? 0.0f : gaitOut.targetSpeedMps);
					} else {
						// Combat / Weapon-Drawn 8-way Strafe SmoothMover (velocity-only): honors Starfield's
						// exact vanillaOutSpeed (ADS, crouch, directional speed, sprint, buffs, movement locks)
						// and never writes yawVelRadS so native combat facing & aiming remain 100% crisp.
						smoothOut = g_smoothMover.StepStrafe(
							input.moveX,
							input.moveY,
							vanillaOutSpeed,
							camWorldYaw,
							a_dt,
							g_cachedFeelProfile.mover,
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
						smoothOut.yawVelRadS = 0.0f;
						smoothOut.inReversalBrake = false;
						smoothOut.inReversalPivot = false;
					} else {
						const auto step = g_math.Step(
							input.moveX,
							input.moveY,
							sprinting,
							camWorldYaw,
							actorHeading,
							measuredVx,
							measuredVy,
							a_dt);
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = (inputMag <= 0.08f) ? 0.0f : (step.deltaHeadingRad / a_dt);
						smoothOut.inReversalBrake = step.inReversalBrake;
						smoothOut.inReversalPivot = step.inReversalBrake;
					}
				}
			}

			g_sprinting.store(sprinting, std::memory_order_relaxed);
			g_walkMode.store(gaitOut.walkMode, std::memory_order_relaxed);
			g_liveSpeedScale.store(gaitOut.effectiveSpeedScale, std::memory_order_relaxed);
			g_desiredTargetSpeed.store(
				(holsteredActive && inputMag > 0.08f) ? (gaitOut.movementLocked ? 0.0f : gaitOut.targetSpeedMps) : -1.0f,
				std::memory_order_relaxed);

			if (holsteredActive && !nativeOverride) {
				*reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset) = smoothOut.yawVelRadS;
			} else if (aimCatchUpActive && !nativeOverride && !osfMoveLocked && !osfDecision.blocksLocomotion) {
				auto* angVelZPtr = reinterpret_cast<float*>(outBytes + kMovementOutputAngVelZOffset);
				*angVelZPtr = ComputeCombatStationaryAimAngVel(
					camWorldYaw,
					actorHeading,
					*angVelZPtr,
					a_dt,
					/*a_isAimingOrDrawing=*/true,
					g_cameraFreeOrbiting.load(std::memory_order_relaxed),
					inputMag,
					std::hypot(measuredVx, measuredVy));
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

	DirectionalController& DirectionalController::GetSingleton()
	{
		static DirectionalController instance;
		return instance;
	}

	void DirectionalController::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	bool DirectionalController::InstallHooks()
	{
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Directional] Game version != 1.16.244.0 — skipping Phase 3 360-degree controller");
			return false;
		}
		if (!VerifyScreenSpaceSetting()) {
			REX::ERROR("[Directional] AddressLib ID {} did not match '{}' — refusing Phase 3 activation",
				kScreenSpaceSettingId.id(), kExpectedSettingName);
			return false;
		}
		g_settingVerified.store(true, std::memory_order_relaxed);

		const bool fovVerified =
			VerifyNamedSetting(kTpWorldFovSettingId, kExpectedTpWorldFovName) &&
			VerifyNamedSetting(kAimFovSettingId, kExpectedAimFovName) &&
			VerifyNamedSetting(kAimFovSecSettingId, kExpectedAimFovSecName);
		g_fovSettingsVerified.store(fovVerified, std::memory_order_relaxed);

		const bool farZoomVerified =
			VerifyNamedSetting(kFarCamDistSettingId, kExpectedFarCamDistName) &&
			VerifyNamedSetting(kPitchFarZoomSettingId, kExpectedPitchFarZoomName);
		g_farZoomSettingsVerified.store(farZoomVerified, std::memory_order_relaxed);

		REX::INFO("[Camera] Native framing seams — FOV settings: {}, FarZoom settings: {}",
			fovVerified ? "VERIFIED" : "UNAVAILABLE",
			farZoomVerified ? "VERIFIED" : "UNAVAILABLE");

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
		// Verify ApplyMovement virtual call `FF 90 F0 0B 00 00` (call qword ptr [rax + 0xbf0]).
		const auto applyMoveCallAddr = REL::Relocation<std::uintptr_t>{ kApplyMovementId, kApplyMoveShouldTurnOff }.address();
		static constexpr std::uint8_t kExpectedVCallBf0[6] = { 0xFF, 0x90, 0xF0, 0x0B, 0x00, 0x00 };
		if (std::memcmp(reinterpret_cast<const void*>(applyMoveCallAddr), kExpectedVCallBf0, sizeof(kExpectedVCallBf0)) != 0) {
			REX::ERROR("[Directional] ApplyMovement + 0x4A4 did not match `call [rax+0xbf0]` — refusing hooks");
			return false;
		}
		g_applyMoveShouldTurnRetAddr = applyMoveCallAddr + sizeof(kExpectedVCallBf0);

		const auto expectedShouldTurn = REL::Relocation<std::uintptr_t>{ kShouldTurnWithCameraId }.address();
		const auto filterCallAddr = REL::Relocation<std::uintptr_t>{ kFilterMovementDataId, kFilterShouldTurnCallOff }.address();
		const auto smoothCallAddr = REL::Relocation<std::uintptr_t>{ kSmoothScreenSpaceTurnId, kSmoothTurnShouldTurnCallOff }.address();
		const auto yawRateCallAddr = REL::Relocation<std::uintptr_t>{ kYawRateHelperId, kYawRateShouldTurnCallOff }.address();
		const auto camNodeCallAddr = REL::Relocation<std::uintptr_t>{ kTpCameraNodeUpdateId, kTpCamNodeShouldTurnCallOff }.address();
		const auto graphVarsCallAddr = REL::Relocation<std::uintptr_t>{ kGraphVarsUpdateId, kGraphVarsShouldTurnCallOff }.address();
		const auto expectedSetGvFloat = REL::Relocation<std::uintptr_t>{ kSetGraphVarFloatId }.address();
		const auto lookHeadingOffAddr = REL::Relocation<std::uintptr_t>{ kGraphVarsUpdateId, kLookHeadingOffsetCallOff }.address();
		const auto lookHeadingAddr = REL::Relocation<std::uintptr_t>{ kGraphVarsUpdateId, kLookHeadingCallOff }.address();
		const auto expectedCommitDelta = REL::Relocation<std::uintptr_t>{ kCommitMovementDeltaId }.address();
		const auto commitDeltaCallAddr = REL::Relocation<std::uintptr_t>{ kApplyMovementId, kApplyMoveCommitCallOff }.address();

		if (!IsCall5To(filterCallAddr, expectedShouldTurn) ||
			!IsCall5To(smoothCallAddr, expectedShouldTurn) ||
			!IsCall5To(yawRateCallAddr, expectedShouldTurn) ||
			!IsCall5To(camNodeCallAddr, expectedShouldTurn) ||
			!IsCall5To(graphVarsCallAddr, expectedShouldTurn) ||
			!IsCall5To(lookHeadingOffAddr, expectedSetGvFloat) ||
			!IsCall5To(lookHeadingAddr, expectedSetGvFloat) ||
			!IsCall5To(commitDeltaCallAddr, expectedCommitDelta)) {
			REX::ERROR("[Directional] Direct CALL5 verification failed — refusing hooks");
			return false;
		}

		g_tpEndHook.emplace("[Directional] ThirdPersonState::End",
			kThirdPersonStateVtbl, kThirdPersonEndSlot, &Hook_ThirdPersonEnd);
		g_tpUpdateHook.emplace("[Directional] ThirdPersonState::Update",
			kThirdPersonStateVtbl, kThirdPersonUpdateSlot, &Hook_ThirdPersonUpdate);
		g_shouldTurnVftHook.emplace("[Directional] PlayerCharacter::ShouldTurnWithCamera (VFT)",
			kPlayerCharacterVtbl, kPlayerShouldTurnWithCameraSlot, &Hook_ShouldTurnWithCamera_VFT);
		g_shouldTurnFilterCallHook.emplace("[Directional] ShouldTurnWithCamera (FilterMovementData CALL5)",
			kFilterMovementDataId, kFilterShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<g_shouldTurnFilterCallHook>);
		g_shouldTurnSmoothCallHook.emplace("[Directional] ShouldTurnWithCamera (SmoothScreenSpaceTurn CALL5)",
			kSmoothScreenSpaceTurnId, kSmoothTurnShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<g_shouldTurnSmoothCallHook>);
		g_shouldTurnYawRateCallHook.emplace("[Directional] ShouldTurnWithCamera (YawRateHelper CALL5)",
			kYawRateHelperId, kYawRateShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<g_shouldTurnYawRateCallHook>);
		g_shouldTurnCamNodeCallHook.emplace("[Directional] ShouldTurnWithCamera (TpCamNode CALL5)",
			kTpCameraNodeUpdateId, kTpCamNodeShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<g_shouldTurnCamNodeCallHook>);
		g_shouldTurnGraphVarsCallHook.emplace("[Directional] ShouldTurnWithCamera (GraphVarsUpdate CALL5)",
			kGraphVarsUpdateId, kGraphVarsShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<g_shouldTurnGraphVarsCallHook>);
		g_lookHeadingOffsetCallHook.emplace("[Directional] SetGraphVarFloat (LookHeadingOffset CALL5)",
			kGraphVarsUpdateId, kLookHeadingOffsetCallOff, &Hook_SetLookHeadingOffset);
		g_lookHeadingCallHook.emplace("[Directional] SetGraphVarFloat (LookHeading CALL5)",
			kGraphVarsUpdateId, kLookHeadingCallOff, &Hook_SetLookHeading);
		g_filterMoveVftHook.emplace("[Directional] PlayerCharacter::FilterMovementData",
			kPlayerFilterVtbl, kPlayerFilterMovementDataSlot, &Hook_FilterMovementData);
		g_filterCanPickIdleVftHook.emplace("[Directional] PlayerCharacter::CanPickStartOrTurnIdle",
			kPlayerFilterVtbl, kPlayerFilterCanPickIdleSlot, &Hook_FilterCanPickIdle);
		g_applyMoveVftHook.emplace("[Directional] PlayerCharacter::ApplyMovement",
			kPlayerApplyMoveVtbl, 1, &Hook_PlayerApplyMovement);
		g_arbiterSetDeltaVftHook.emplace("[Directional] MovementPostUpdateArbiter::SetDelta",
			kArbiterSetDeltaVtbl, 1, &Hook_ArbiterSetDelta);
		g_commitMoveDeltaCallHook.emplace("[Directional] ApplyMovement::CommitMovementDelta (CALL5)",
			kApplyMovementId, kApplyMoveCommitCallOff, &Hook_CommitMovementDelta);

		auto disableAllHooks = []() {
			auto disableOpt = [](auto& a_opt) {
				if (a_opt && a_opt->GetEnabled()) {
					a_opt->Disable();
				}
			};
			disableOpt(g_tpEndHook);
			disableOpt(g_tpUpdateHook);
			disableOpt(g_shouldTurnVftHook);
			disableOpt(g_shouldTurnFilterCallHook);
			disableOpt(g_shouldTurnSmoothCallHook);
			disableOpt(g_shouldTurnYawRateCallHook);
			disableOpt(g_shouldTurnCamNodeCallHook);
			disableOpt(g_shouldTurnGraphVarsCallHook);
			disableOpt(g_lookHeadingOffsetCallHook);
			disableOpt(g_lookHeadingCallHook);
			disableOpt(g_filterMoveVftHook);
			disableOpt(g_filterCanPickIdleVftHook);
			disableOpt(g_applyMoveVftHook);
			disableOpt(g_arbiterSetDeltaVftHook);
			disableOpt(g_commitMoveDeltaCallHook);
		};

		if (!g_shouldTurnFilterCallHook->Init() ||
			!g_shouldTurnSmoothCallHook->Init() ||
			!g_shouldTurnYawRateCallHook->Init() ||
			!g_shouldTurnCamNodeCallHook->Init() ||
			!g_shouldTurnGraphVarsCallHook->Init() ||
			!g_lookHeadingOffsetCallHook->Init() ||
			!g_lookHeadingCallHook->Init() ||
			!g_commitMoveDeltaCallHook->Init()) {
			REX::ERROR("[Directional] Failed to initialize CALL5 hooks");
			return false;
		}

		if (!g_tpEndHook->Enable() ||
			!g_tpUpdateHook->Enable() ||
			!g_shouldTurnVftHook->Enable() ||
			!g_shouldTurnFilterCallHook->Enable() ||
			!g_shouldTurnSmoothCallHook->Enable() ||
			!g_shouldTurnYawRateCallHook->Enable() ||
			!g_shouldTurnCamNodeCallHook->Enable() ||
			!g_shouldTurnGraphVarsCallHook->Enable() ||
			!g_lookHeadingOffsetCallHook->Enable() ||
			!g_lookHeadingCallHook->Enable() ||
			!g_filterMoveVftHook->Enable() ||
			!g_filterCanPickIdleVftHook->Enable() ||
			!g_applyMoveVftHook->Enable() ||
			!g_arbiterSetDeltaVftHook->Enable() ||
			!g_commitMoveDeltaCallHook->Enable()) {
			disableAllHooks();
			REX::ERROR("[Directional] Failed to enable Phase 3 hooks (rolled back)");
			return false;
		}

		const bool stridePresent = State::InterOp::IsStridePresent();
		g_stridePresent.store(stridePresent, std::memory_order_relaxed);
		g_masterToggleOverrideStride.store(false, std::memory_order_relaxed);
		g_enabled.store(true, std::memory_order_relaxed);

		bool enableByDefault = false;
		Config::DirectionalMode dirMode = Config::DirectionalMode::kAuto;
		{
			std::scoped_lock l{ g_stateLock };
			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
			dirMode = g_cachedFeelProfile.directionalMode;
			enableByDefault = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
			// Never enable bUseScreenSpaceMovement:Controls at boot (before entering kThirdPerson):
			// Actor::IsUsingScreenSpaceMovement (0x141926970) does not check kFirstPerson, so setting it
			// before 3rd person breaks saves loaded directly into 1st person. Hook_ThirdPersonUpdate enables
			// it on frame 1 of kThirdPerson, and Hook_ThirdPersonEnd / SyncMenuAndCameraState clear it on exit.
			g_wasScreenSpaceApplied = false;
		}
		g_effectiveDirectionalEnabled.store(enableByDefault, std::memory_order_relaxed);

		if (!enableByDefault && stridePresent && dirMode == Config::DirectionalMode::kAuto) {
			REX::INFO("[Directional] Hooks INSTALLED — Stride (DyMC.dll) detected, native 360 mode in STANDBY (DirectionalMode=Auto; disable Stride, set DirectionalMode=On, or press F6)");
		} else if (!enableByDefault) {
			REX::INFO("[Directional] Hooks INSTALLED — 360 directional mode DISABLED by config (DirectionalMode={})",
				Config::FeelProfile::DirectionalModeName(dirMode));
		} else {
			REX::INFO("[Directional] Hooks INSTALLED — native bUseScreenSpaceMovement:Controls 360 mode + SmoothMover ACTIVE (DirectionalMode={})",
				Config::FeelProfile::DirectionalModeName(dirMode));
		}
		return true;
	}

	void DirectionalController::SetEnabled(bool a_enabled) noexcept
	{
		g_enabled.store(a_enabled, std::memory_order_relaxed);
	}

	void DirectionalController::SetMasterToggle(bool a_enabled) noexcept
	{
		g_enabled.store(a_enabled, std::memory_order_relaxed);
		if (a_enabled && g_stridePresent.load(std::memory_order_relaxed)) {
			g_masterToggleOverrideStride.store(true, std::memory_order_relaxed);
		} else if (!a_enabled) {
			g_masterToggleOverrideStride.store(false, std::memory_order_relaxed);
		}
	}

	bool DirectionalController::IsEnabled() const noexcept
	{
		return g_effectiveDirectionalEnabled.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsActive() const noexcept
	{
		return g_active.load(std::memory_order_relaxed);
	}

	bool DirectionalController::InReversalBrake() const noexcept
	{
		return g_inReversalBrake.load(std::memory_order_relaxed);
	}

	bool DirectionalController::InReversalPivot() const noexcept
	{
		return g_inReversalPivot.load(std::memory_order_relaxed);
	}

	float DirectionalController::CommittedTurnSign() const noexcept
	{
		return g_committedTurnSign.load(std::memory_order_relaxed);
	}

	float DirectionalController::ActiveTurnSign() const noexcept
	{
		return g_activeTurnSign.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsWalkMode() const noexcept
	{
		return g_walkMode.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsSprinting() const noexcept
	{
		return g_sprinting.load(std::memory_order_relaxed);
	}

	float DirectionalController::LiveSpeedScale() const noexcept
	{
		return g_liveSpeedScale.load(std::memory_order_relaxed);
	}

	float DirectionalController::DesiredTargetSpeedMps() const noexcept
	{
		return g_desiredTargetSpeed.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsScannerOpen() const noexcept
	{
		return g_scannerOpen.load(std::memory_order_relaxed);
	}

	void DirectionalController::SetSmoothMoverAllowed(bool a_allowed) noexcept
	{
		g_smoothMoverAllowed.store(a_allowed, std::memory_order_relaxed);
		if (!a_allowed && !g_combatSmoothAllowed.load(std::memory_order_relaxed)) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void DirectionalController::SetCombatSmoothMoverAllowed(bool a_allowed) noexcept
	{
		g_combatSmoothAllowed.store(a_allowed, std::memory_order_relaxed);
		if (!a_allowed && !g_smoothMoverAllowed.load(std::memory_order_relaxed)) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void DirectionalController::SetNativeMovementOverride(bool a_override) noexcept
	{
		g_nativeMovementOverride.store(a_override, std::memory_order_relaxed);
		if (a_override) {
			g_smoothValid.store(false, std::memory_order_relaxed);
			ClearRootMotionDrive();
		}
	}

	void DirectionalController::SetSneaking(bool a_sneaking) noexcept
	{
		g_sneaking.store(a_sneaking, std::memory_order_relaxed);
	}

	void DirectionalController::SetAirborneForCamera(bool a_airborne) noexcept
	{
		g_airborneForCamera.store(a_airborne, std::memory_order_relaxed);
	}

	void DirectionalController::UpdateCapsuleVelocity(float a_velX, float a_velY) noexcept
	{
		g_velX.store(a_velX, std::memory_order_relaxed);
		g_velY.store(a_velY, std::memory_order_relaxed);
	}

	DirectionalController::AuthoritativeMotionSample DirectionalController::ReadAuthoritativeMotion() const noexcept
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
		const auto lastQpc = g_lastFilterQpc.load(std::memory_order_relaxed);
		if (lastQpc == 0 || invFreq <= 0.0) {
			return out;
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		const double ageSec = static_cast<double>(nowQpc.QuadPart - lastQpc) * invFreq;
		if (ageSec < -0.005 || ageSec > 0.065) {
			return out;
		}
		const float dt = g_lastFilterDt.load(std::memory_order_relaxed);
		if (std::isfinite(dt) && dt > 0.001f && dt < 0.08f) {
			out.hasSimDt = true;
			out.simDt = dt;
		}
		if (g_smoothValid.load(std::memory_order_relaxed) &&
		    !g_nativeMovementOverride.load(std::memory_order_relaxed)) {
			const float vx = g_cmdVelX.load(std::memory_order_relaxed);
			const float vy = g_cmdVelY.load(std::memory_order_relaxed);
			if (std::isfinite(vx) && std::isfinite(vy)) {
				out.hasVelocity = true;
				out.velX = vx;
				out.velY = vy;
			}
		}
		return out;
	}

	void DirectionalController::NotifyLandingImpact(
		float a_impactSpeedMps,
		bool  a_isHeavyLanding,
		bool  a_wearingSpacesuit) noexcept
	{
		std::scoped_lock l{ g_stateLock };
		if (!g_cachedFeelProfile.cameraFollow) {
			return;
		}
		g_cameraSpring.TriggerLandingImpact(
			a_impactSpeedMps, a_isHeavyLanding, a_wearingSpacesuit, g_cachedFeelProfile.camera);
	}

	void DirectionalController::NotifyThrustKick(bool a_isGravDash) noexcept
	{
		std::scoped_lock l{ g_stateLock };
		if (!g_cachedFeelProfile.cameraFollow) {
			return;
		}
		g_cameraSpring.TriggerThrustKick(a_isGravDash, g_cachedFeelProfile.camera);
	}

	void DirectionalController::UpdateRootMotionDrive(
		RootMotionMode a_mode,
		float          a_speedMps,
		bool           a_postApex,
		float          a_yawRateCw,
		bool           a_hasYawRate) noexcept
	{
		if (a_mode == RootMotionMode::kNone || !std::isfinite(a_speedMps)) {
			ClearRootMotionDrive();
			return;
		}
		LARGE_INTEGER nowQpc{};
		QueryPerformanceCounter(&nowQpc);
		RootMotionSlot next{};
		next.drive.mode = a_mode;
		next.drive.speedMps = std::clamp(a_speedMps, 0.0f, 10.0f);
		next.drive.postApex = a_postApex;
		next.drive.yawRateCw = std::isfinite(a_yawRateCw) ? std::clamp(a_yawRateCw, -12.0f, 12.0f) : 0.0f;
		next.drive.hasYawRate = a_hasYawRate && std::isfinite(a_yawRateCw);
		next.qpc = nowQpc.QuadPart;
		std::scoped_lock rml{ g_rmLock };
		g_rmSlot = next;
	}

	void DirectionalController::ClearRootMotionDrive() noexcept
	{
		std::scoped_lock rml{ g_rmLock };
		g_rmSlot.drive = {};
		g_rmSlot.qpc = 0;
	}

	bool DirectionalController::TryGetCameraWorldYaw(float& a_outYawRad) const noexcept
	{
		if (!g_hasCamWorldYaw.load(std::memory_order_acquire)) {
			return false;
		}
		a_outYawRad = g_camWorldYaw.load(std::memory_order_relaxed);
		return true;
	}

	bool DirectionalController::TryGetCameraWorldPitch(float& a_outPitchRad) const noexcept
	{
		if (!g_hasCamWorldPitch.load(std::memory_order_relaxed)) {
			return false;
		}
		a_outPitchRad = g_camWorldPitch.load(std::memory_order_relaxed);
		return true;
	}

	bool DirectionalController::IsCameraFreeOrbiting() const noexcept
	{
		return g_cameraFreeOrbiting.load(std::memory_order_relaxed);
	}

	void DirectionalController::SyncMenuAndCameraState() noexcept
	{
		g_scannerOpen.store(ProbeHandScannerOpenMainThread(), std::memory_order_relaxed);

		auto* cam = RE::PlayerCamera::GetSingleton();
		const bool inThirdPerson = (cam && cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
		if (!inThirdPerson) {
			const bool needsDisarm =
				g_thirdPersonStateDirty.load(std::memory_order_acquire) ||
				g_active.load(std::memory_order_relaxed) ||
				g_combatSmoothActive.load(std::memory_order_relaxed) ||
				g_combatAimCatchUpActive.load(std::memory_order_relaxed) ||
				g_fovOverrideOwnedAtomic.load(std::memory_order_relaxed);
			if (needsDisarm) {
				void* tpState = cam ? cam->cameraStates[RE::CameraState::kThirdPerson] : nullptr;
				DisarmThirdPersonOwnership(tpState);
			}
			return;
		}

		if (!g_fovOverrideOwnedAtomic.load(std::memory_order_relaxed)) {
			return;
		}
		auto* main = RE::Main::GetSingleton();
		const bool paused = (main && main->isGameMenuPaused);
		if (!paused) {
			return;
		}
		std::scoped_lock l{ g_stateLock };
		RestoreVanillaFovSettingsLocked();
	}

	void DirectionalController::OnWorldReset()
	{
		{
			std::scoped_lock rml{ g_rmLock };
			g_rmSlot = {};
		}
		std::scoped_lock l{ g_stateLock };
		RestoreVanillaFovSettingsLocked();
		if (g_wasScreenSpaceApplied) {
			WriteScreenSpaceSetting(false);
			g_wasScreenSpaceApplied = false;
		}
		g_math.Reset();
		g_gaitResolver.Reset();
		g_smoothMover.Reset();
		g_cameraSpring.Reset();
		g_cameraFraming.Reset();
		g_lastCamQpc = 0;
		g_camDtSmoother.Reset();
		g_wasHolsteredIn3P = false;
		g_wasSmoothDriving = false;
		g_thirdPersonStateDirty.store(false, std::memory_order_release);
		g_active.store(false, std::memory_order_relaxed);
		g_combatSmoothActive.store(false, std::memory_order_relaxed);
		g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
		g_scannerOpen.store(false, std::memory_order_relaxed);
		g_osfMovementLocked.store(false, std::memory_order_relaxed);
		g_nativeMovementOverride.store(false, std::memory_order_relaxed);
		g_smoothMoverAllowed.store(false, std::memory_order_relaxed);
		g_combatSmoothAllowed.store(false, std::memory_order_relaxed);
		g_smoothValid.store(false, std::memory_order_relaxed);
		g_walkMode.store(false, std::memory_order_relaxed);
		g_sprinting.store(false, std::memory_order_relaxed);
		g_sneaking.store(false, std::memory_order_relaxed);
		g_airborneForCamera.store(false, std::memory_order_relaxed);
		g_inReversalBrake.store(false, std::memory_order_relaxed);
		g_inReversalPivot.store(false, std::memory_order_relaxed);
		g_committedTurnSign.store(0.0f, std::memory_order_relaxed);
		g_activeTurnSign.store(0.0f, std::memory_order_relaxed);
		g_liveSpeedScale.store(1.0f, std::memory_order_relaxed);
		g_desiredTargetSpeed.store(-1.0f, std::memory_order_relaxed);
		g_velX.store(0.0f, std::memory_order_relaxed);
		g_velY.store(0.0f, std::memory_order_relaxed);
		g_cmdVelX.store(0.0f, std::memory_order_relaxed);
		g_cmdVelY.store(0.0f, std::memory_order_relaxed);
		g_lastFilterQpc.store(0, std::memory_order_relaxed);
		g_hasCamWorldYaw.store(false, std::memory_order_relaxed);
		g_hasCamWorldPitch.store(false, std::memory_order_relaxed);
		g_cameraFreeOrbiting.store(false, std::memory_order_relaxed);
	}
}
