#include "Movement/DirectionalController.h"

#include "API/CharacterBus.h"
#include "Animation/PoseWarping.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalMath.h"
#include "Movement/GroundPosition.h"
#include "Movement/SmoothMover.h"
#include "State/InterOp.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
#	include "Telemetry/ControllerTrace.h"
#endif

#include "RE/A/ActorValueInfo.h"
#include "RE/A/ActorValueOwner.h"
#include "RE/A/ActorValues.h"
#include "RE/B/BGSModelNode.h"
#include "RE/B/BSFadeNode.h"
#include "RE/B/BSFixedString.h"
#include "RE/B/BSInputEnableManager.h"
#include "RE/C/ControlMap.h"
#include "RE/M/Main.h"
#include "RE/N/NiNode.h"
#include "RE/P/PlayerCamera.h"
#include "RE/P/PlayerCharacter.h"
#include "RE/P/ProcessLists.h"
#include "RE/U/UI.h"
#include "REL/ASM.h"
#include "REL/FHookStore.h"
#include "REL/THook.h"
#include "REL/Trampoline.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <intrin.h>
#include <mutex>
#include <optional>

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
		constexpr REL::ID        kScreenSpaceSettingId{ 923352 };  // RVA 0x5f44850
		constexpr std::ptrdiff_t kSettingValueOffset = 0x08;
		constexpr std::ptrdiff_t kSettingNamePtrOffset = 0x18;
		constexpr const char*    kExpectedSettingName = "bUseScreenSpaceMovement:Controls";

		constexpr REL::ID        kThirdPersonStateVtbl{ 459751 };
		constexpr std::size_t    kThirdPersonEndSlot = 11;           // +0x58 = 0x141e951b0 (verified 1.16.244.0)
		constexpr std::size_t    kThirdPersonUpdateSlot = 12;        // +0x60 = 0x141e954a0 (verified 1.16.244.0)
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
		// Target: PlayerCharacter::ShouldTurnWithCamera (ID 102676, RVA 0x1a338b0)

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
		// by camYaw - head so WASD moves along camYaw instead of character heading.
		constexpr REL::ID        kGraphVarsUpdateId{ 102724 };       // RVA 0x1a3ce80
		constexpr std::ptrdiff_t kGraphVarsShouldTurnCallOff = 0x253;// 0x141a3d0d3
		// SetGraphVariableFloat (RVA 0xf0a450, ID 73225):
		//   ID 102724 + 0x837 (0x141a3d6b7) writes "LookHeadingOffset" = WrapPi(camYaw - head)
		//   ID 102724 + 0x85B (0x141a3d6db) writes "LookHeading"       = WrapPi(camYaw)
		// When LookHeadingOffset != 0, Starfield's Havok locomotion graph rotates extracted root motion
		// (BSTransformDeltaEvent.deltaPos) by LookHeadingOffset so the capsule moves along camYaw instead
		// of character heading. Zeroing LookHeadingOffset (and setting LookHeading = WrapPi(head)) while
		// holstered 360 mode is active keeps Havok root motion aligned with the character's forward heading.
		constexpr std::ptrdiff_t kLookHeadingOffsetCallOff = 0x837;  // 0x141a3d6b7 -> SetGraphVariableFloat (ID 73225)
		constexpr std::ptrdiff_t kLookHeadingCallOff = 0x85B;        // 0x141a3d6db -> SetGraphVariableFloat (ID 73225)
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
		// spot so SmoothMover controls horizontal velocity on touchdown (leaving airborne,
		// boostpack, mantle, and vertical a_dPos[2] untouched).
		constexpr REL::ID        kApplyMovementId{ 82091 };          // RVA 0x12b0170
		constexpr std::ptrdiff_t kApplyMoveShouldTurnOff = 0x4A4;    // 0x1412b0614 (6-byte virtual call [rax+0xbf0])
		constexpr std::ptrdiff_t kApplyMoveShouldTurnLen = 6;
		constexpr std::ptrdiff_t kApplyMoveCommitCallOff = 0x899;    // 0x1412b0a09 -> CommitMovementDelta (ID 82089)

		// Verified 1.16.244.0 bhkCharacterController 3D velocity override & native mantle suppression:
		//   - Actor::UpdateCharacterControllerMove (ID 1016717, RVA 0x1912c20):
		//       + 0x79D -> 0x1419133bd: primary human/player CALL5 to bhkCharacterController::Move (ID 125747, RVA 0x23ad990)
		//       + 0xB2E -> 0x14191374e: secondary CALL5 to bhkCharacterController::Move
		//     CommitMovementDelta (0x1412afaf0) dispatches human actors (no ECS body at 0x1412afc5a)
		//     via PlayerCharacter::vtable[+0x6A0] (0x1418eae50) -> 0x141912c20, which zeroes
		//     moveInput+0x2A at 0x141913181 before calling bhkCharacterController::Move.
		//   - CommitMovementDeltaHelper (ID 57401, RVA 0x0938cb0) + 0x9DA -> 0x14093968a:
		//     ECS-body CALL5 to bhkCharacterController::Move (also clears moveInput+0x2A at 0x140939661).
		//     When moveInput+0x2A = 1 AND bhkCharacterController+0x4B4 = 1 during an active
		//     kOSFMoveDrive_OverrideZ/AdditiveZ drive, bhkCharacterController::Move (0x1423ae352..0x1423ae373)
		//     preserves vel.z and OnGround (0x1423f0c16), Jumping (0x1423f1ddd), and InAir (0x1423f1825)
		//     all route the exact 3D desiredVelocity straight into outVelocity while preserving full
		//     Havok capsule collision.
		//   - TryStartMantleCaller (ID 101218, RVA 0x1953f60) + 0x49D -> 0x1419543fd:
		//     Sole direct CALL5 to PlayerCharacter::TryStartMantle (ID 102663, RVA 0x1a2ed80).
		//     Suppressed strictly while an external full-body traversal lease or MovementDrive owns
		//     the player (plus a brief 250ms post-traversal grace window) so Starfield's native mantle
		//     cannot hijack custom parkour climbs/catches mid-maneuver.
		constexpr REL::ID        kActorCharMoveId{ 1016717 };        // RVA 0x1912c20 (human/player path)
		constexpr std::ptrdiff_t kActorCharMovePrimaryCallOff = 0x79D;   // 0x1419133bd (E8 CE A5 A9 00)
		constexpr std::ptrdiff_t kActorCharMoveSecondaryCallOff = 0xB2E; // 0x14191374e (E8 3D A2 A9 00)
		constexpr REL::ID        kCommitMoveHelperId{ 57401 };       // RVA 0x0938cb0 (ECS path)
		constexpr std::ptrdiff_t kCommitMoveBhkMoveCallOff = 0x9DA;  // 0x14093968a -> bhkCharacterController::Move (ID 125747)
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
		constexpr std::ptrdiff_t kMiddleHighCharCtrlOffset = 0x458;  // verified @ 0x141a2ee00
		constexpr std::uint32_t  kCharStateOnGround = 0u;
		constexpr std::uint32_t  kCharStateInAir = 2u;
		constexpr std::uint32_t  kCharStateNone = 0xBu;
		constexpr std::uint32_t  kCharFlagSupported = 0x100u;
		constexpr std::uint64_t  kGraphFlagIsMantling = 0x400000000ull;

		// Verified 1.16.244.0 vanilla Mantle takeover & ctrl+0x4B4 source ownership:
		//   1. Actor::ProcessEvent(BSTransformDeltaEvent) (ID 101218, RVA 0x1953f60):
		//        + 0x1C5 -> 0x141954125: CALL5 to HasGraphFlag (ID 73240, RVA 0x0f0c480) with bit 34 (IsMantling).
		//          The very next instruction (`0x14195412a: mov [r14+0x4b4], al`) overwrites bhkCharacterController+0x4B4
		//          every single frame! Returning true here during active external 3D traversal keeps ctrl+0x4B4 = 1
		//          continuously instead of fighting Havok gravity at 72 Hz.
		//        + 0x49D -> 0x1419543fd: Sole direct CALL5 to PlayerCharacter::TryStartMantle (ID 102663, RVA 0x1a2ed80).
		//   2. InAir::update (ID 126402, RVA 0x23f1690) + 0x14B -> 0x1423f17db: CALL5 to GetCharState (ID 35615, RVA 0x02b5f30)
		//      immediately after `0x1423f17c7: mov byte ptr [rdi+0x4b4], 0` and before calling OnGround::update.
		//      Restoring ctrl+0x4B4 = 1 here prevents stray ledge touches from snapping the capsule to ground mid-climb.
		//   3. PlayerControls::JumpHandler (ID 82233 + 0x81), JetpackSM::JetpackState<Active> (ID 96532 + 0x113), and
		//      JetpackEffect (ID 96558 + 0x14C): exact vanilla IsMantling CALL5 guards suppressing jump/boostpack conflicts.
		constexpr REL::ID        kTryStartMantleCallerId{ 101218 };  // RVA 0x1953f60
		constexpr std::ptrdiff_t kMantleFlagSyncCallOff = 0x1C5;     // 0x141954125 -> HasGraphFlag (ID 73240)
		constexpr std::ptrdiff_t kTryStartMantleCallOff = 0x49D;     // 0x1419543fd -> TryStartMantle (ID 102663)
		constexpr REL::ID        kInAirUpdateId{ 126402 };           // RVA 0x23f1690
		constexpr std::ptrdiff_t kInAirPostClearStateCallOff = 0x14B;// 0x1423f17db -> GetCharState (ID 35615)
		constexpr REL::ID        kJumpHandlerId{ 82233 };            // RVA 0x12bc2f0
		constexpr std::ptrdiff_t kJumpHandlerMantleCallOff = 0x81;   // 0x1412bc371 -> HasGraphFlag
		constexpr REL::ID        kJetpackStateActiveId{ 96532 };     // RVA 0x17518f0
		constexpr std::ptrdiff_t kJetpackActiveMantleCallOff = 0x113;// 0x141751a03 -> HasGraphFlag
		constexpr REL::ID        kJetpackEffectId{ 96558 };          // RVA 0x1752d20
		constexpr std::ptrdiff_t kJetpackEffectMantleCallOff = 0x14C;// 0x141752e6c -> HasGraphFlag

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
		constexpr std::ptrdiff_t kActorCurrentProcessOffset = 0x228;    // verified 1.16.244.0 @ 0x141a33922 / 0x141e95da1
		constexpr std::ptrdiff_t kProcessMiddleHighOffset = 0x08;       // verified 1.16.244.0 @ 0x141a3392e / 0x141e95dad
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

		using TpEnd_t = void(void*);
		using TpUpdate_t = void(void*, void*);
		using ShouldTurnWithCamera_t = bool(void*);
		using FilterMovementData_t = void(void*, const void*, void*, float);
		using FilterCanPickIdle_t = bool(void*);
		using SetGraphVarFloat_t = bool(void*, const void*, float, bool);
		using ApplyMovement_t = std::uint64_t(void*, void*);
		using ArbiterSetDelta_t = void(void*, float*, const float*);
		using CommitMovementDelta_t = void(void*, void*, float, float*, float*, void*);
		using BhkCharCtrlMove_t = std::uint32_t(void*, void*);
		using TryStartMantle_t = void(void*);
		using HasGraphFlag_t = bool(void*, std::uint64_t);
		using GetCharState_t = std::uint32_t(void*);

		// bhkCharProxyController+0x20, 1.16.244.0. The post-step call at
		// 0x1423BE899 supplies the position dispatched at 0x1423BEAFA.
		// Leave the separate query at 0x141B02D85 and all other callers alone.
		constexpr REL::ID kProxyControllerVtbl{ 471419 };
		constexpr REL::ID kActorSyncId{ 125886 };
		constexpr std::ptrdiff_t kActorSyncReturn = 0xCF;
		using ControllerPosition = void(void*, float*, bool);

		struct DirectionalHooks
		{
			std::optional<REL::THookVFT<ControllerPosition>>     proxyPosition;
			std::optional<REL::THookVFT<TpEnd_t>>                tpEnd;
			std::optional<REL::THookVFT<TpUpdate_t>>             tpUpdate;
			std::optional<REL::THookVFT<ShouldTurnWithCamera_t>> shouldTurnVft;
			std::optional<REL::THook<ShouldTurnWithCamera_t>>    shouldTurnFilterCall;
			std::optional<REL::THook<ShouldTurnWithCamera_t>>    shouldTurnSmoothCall;
			std::optional<REL::THook<ShouldTurnWithCamera_t>>    shouldTurnYawRateCall;
			std::optional<REL::THook<ShouldTurnWithCamera_t>>    shouldTurnCamNodeCall;
			std::optional<REL::THook<ShouldTurnWithCamera_t>>    shouldTurnGraphVarsCall;
			std::optional<REL::THook<SetGraphVarFloat_t>>        lookHeadingOffsetCall;
			std::optional<REL::THook<SetGraphVarFloat_t>>        lookHeadingCall;
			std::optional<REL::THookVFT<FilterMovementData_t>>   filterMoveVft;
			std::optional<REL::THookVFT<FilterCanPickIdle_t>>    filterCanPickIdleVft;
			std::optional<REL::THookVFT<ApplyMovement_t>>        applyMoveVft;
			std::optional<REL::THookVFT<ArbiterSetDelta_t>>      arbiterSetDeltaVft;
			std::optional<REL::THook<CommitMovementDelta_t>>     commitMoveDeltaCall;
			std::optional<REL::THook<BhkCharCtrlMove_t>>         bhkCharMovePrimary;
			std::optional<REL::THook<BhkCharCtrlMove_t>>         bhkCharMoveSecondary;
			std::optional<REL::THook<BhkCharCtrlMove_t>>         bhkCharMoveEcs;
			std::optional<REL::THook<TryStartMantle_t>>          tryStartMantleCall;
			std::optional<REL::THook<HasGraphFlag_t>>            mantleFlagSyncCall;
			std::optional<REL::THook<GetCharState_t>>            inAirGuard3DCall;
			std::optional<REL::THook<HasGraphFlag_t>>            jumpMantleGuardCall;
			std::optional<REL::THook<HasGraphFlag_t>>            jetpackActiveMantleGuard;
			std::optional<REL::THook<HasGraphFlag_t>>            jetpackEffectMantleGuard;
		};

		DirectionalHooks& HookSlots()
		{
			(void)REL::FHookStore::GetSingleton();
			static DirectionalHooks hooks;
			return hooks;
		}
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
		thread_local bool                                    t_inPlayerApplyMove = false;
		thread_local bool                                    t_appliedDeltaThisMove = false;
		thread_local bool                                    t_smoothGroundMove = false;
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
		DirectionalController::AuthoritativeMotionSample g_motion{};
		std::atomic_bool g_hasStopHeading{ false };

		void PublishMotion(std::int64_t a_qpc, float a_dt,
			DirectionalController::AuthoritativeMotionSample sample = {}) noexcept
		{
			if (std::isfinite(a_dt) && a_dt > 0.001f && a_dt < 0.08f) {
				sample.hasSimDt = true;
				sample.simDt = a_dt;
			}
			std::scoped_lock lock{ g_motionLock };
			g_motion = sample;
			g_lastFilterQpc = a_qpc;
			g_hasStopHeading.store(sample.stopHeading.Active(), std::memory_order_release);
		}

		struct RootMotionSlot
		{
			RootMotionDrive drive{};
			std::int64_t    qpc = 0;
		};
		std::mutex         g_rmLock;
		RootMotionSlot     g_rmSlot{};

		std::mutex                 g_gazePoiLock;
		Animation::GazePoiSnapshot g_gazePoiSnapshot{};
		std::uint32_t              g_gazePoiGen = 0u;
		double                     g_lastGazeProbeSec = -1.0;  // protected by g_gazePoiLock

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
		float                       g_surfaceSpeedMult = 1.0f;
		float                       g_surfaceAccelMult = 1.0f;
		std::atomic<float>          g_liveSurfaceSpeedMult{ 1.0f };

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

		bool ProbePlayerNativeAiming(const RE::PlayerCharacter* a_player) noexcept
		{
			if (!a_player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return false;
			}
			const auto* pBytes = reinterpret_cast<const std::byte*>(a_player);
			const auto* curProc = *reinterpret_cast<const std::byte* const*>(pBytes + kActorCurrentProcessOffset);
			if (!curProc) {
				return false;
			}
			const auto* midHigh = *reinterpret_cast<const std::byte* const*>(curProc + kProcessMiddleHighOffset);
			if (!midHigh) {
				return false;
			}
			return *reinterpret_cast<const std::int32_t*>(midHigh + kMiddleHighIronSightsOffset) != 0;
		}

		WeaponPostureProbe ProbePlayerWeaponPosture(
			const RE::PlayerCharacter* a_player,
			std::uint8_t               a_weaponState,
			bool                       a_nativeAiming) noexcept
		{
			WeaponPostureProbe out{};
			if (!a_player || a_weaponState == 0u) {
				return out;
			}
			const auto* holder = static_cast<const RE::IAnimationGraphManagerHolder*>(a_player);
			if (!holder) {
				return out;
			}
			const auto& vars = PostureVarNames();
			Animation::WeaponLoweredInput posture{};
			posture.weaponState = a_weaponState;
			std::int32_t iv = 0;
			bool         bv = false;
			if (a_nativeAiming ||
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

		bool HasVtableSubobjectOffset(REL::ID a_id, std::uint32_t a_expectedOffset) noexcept
		{
			const auto  vtbl = REL::Relocation<std::uintptr_t>{ a_id }.address();
			if (!vtbl) return false;
			const auto* locator = *reinterpret_cast<const std::uint32_t* const*>(vtbl - sizeof(void*));
			return locator && locator[1] == a_expectedOffset;
		}

		bool IsInThirdPersonCameraNow() noexcept
		{
			const auto* cam = RE::PlayerCamera::GetSingleton();
			return cam && (cam->currentState == cam->cameraStates[RE::CameraState::kThirdPerson]);
		}

		bool Hook_IsUsingScreenSpaceMovement(void* a_actor)
		{
			if (a_actor &&
			    g_loweredWeapon360Active.load(std::memory_order_relaxed) &&
			    g_active.load(std::memory_order_relaxed) &&
			    IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && a_actor == static_cast<const void*>(player)) {
					return true;
				}
			}
			const auto fn = reinterpret_cast<IsUsingScreenSpace_t>(
				g_isUsingScreenSpaceGateway.load(std::memory_order_acquire));
			return fn ? fn(a_actor) : false;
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
			if (g_applyMoveShouldTurnRetAddr != 0 &&
				reinterpret_cast<std::uintptr_t>(_ReturnAddress()) == g_applyMoveShouldTurnRetAddr) {
				if (ShouldSuppressPlayerTurnWithCamera(a_actor)) {
					return true;
				}
				// Let active external Character Bus heading/yaw drives rotate the player from Frame 0
				// even if 360° directional movement is toggled off.
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && a_actor == static_cast<const void*>(player)) {
					const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
					if (extDrive.active &&
					    ((extDrive.flags & (kOSFMoveDrive_TargetHeading | kOSFMoveDrive_YawRate)) != 0u)) {
						return true;
					}
				}
				return (*HookSlots().shouldTurnVft)(a_actor);
			}
			if (ShouldSuppressPlayerTurnWithCamera(a_actor)) {
				return false;
			}
			return (*HookSlots().shouldTurnVft)(a_actor);
		}

		template <auto HookMember>
		bool Hook_ShouldTurnWithCamera_Call(void* a_actor)
		{
			if (ShouldSuppressPlayerTurnWithCamera(a_actor)) {
				return false;
			}
			return (*(HookSlots().*HookMember))(a_actor);
		}

		bool Hook_SetLookHeadingOffset(void* a_graphHolder, const void* a_varName, float a_value, bool a_flag)
		{
			if (a_graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto* owner = reinterpret_cast<const std::byte*>(a_graphHolder) - kActorGraphHolderOffset;
				if (player && owner == reinterpret_cast<const std::byte*>(player)) {
					return (*HookSlots().lookHeadingOffsetCall)(a_graphHolder, a_varName, 0.0f, a_flag);
				}
			}
			return (*HookSlots().lookHeadingOffsetCall)(a_graphHolder, a_varName, a_value, a_flag);
		}

		bool Hook_SetLookHeading(void* a_graphHolder, const void* a_varName, float a_value, bool a_flag)
		{
			if (a_graphHolder && g_active.load(std::memory_order_relaxed) && IsInThirdPersonCameraNow()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto* owner = reinterpret_cast<const std::byte*>(a_graphHolder) - kActorGraphHolderOffset;
				if (player && owner == reinterpret_cast<const std::byte*>(player)) {
					return (*HookSlots().lookHeadingCall)(a_graphHolder, a_varName, WrapPi(player->data.angle.z), a_flag);
				}
			}
			return (*HookSlots().lookHeadingCall)(a_graphHolder, a_varName, a_value, a_flag);
		}

		bool VerifyNamedSetting(REL::ID a_id, const char* a_expectedName) noexcept
		{
			const auto  addr = REL::Relocation<std::uintptr_t>{ a_id }.address();
			if (!addr) return false;
			const auto* bytes = reinterpret_cast<const std::byte*>(addr);
			const auto* name = *reinterpret_cast<const char* const*>(bytes + kSettingNamePtrOffset);
			return name && std::strcmp(name, a_expectedName) == 0;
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

		void ClearPlayerCharCtrl3DVelFlag(RE::PlayerCharacter* a_player) noexcept
		{
			if (!a_player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return;
			}
			const auto* pBytes = reinterpret_cast<const std::byte*>(a_player);
			const auto* curProc = *reinterpret_cast<const std::byte* const*>(pBytes + kActorCurrentProcessOffset);
			if (!curProc) {
				return;
			}
			const auto* midHigh = *reinterpret_cast<const std::byte* const*>(curProc + kProcessMiddleHighOffset);
			if (!midHigh) {
				return;
			}
			auto* charCtrl = *reinterpret_cast<std::byte* const*>(midHigh + kMiddleHighCharCtrlOffset);
			if (charCtrl) {
				*reinterpret_cast<std::uint8_t*>(charCtrl + kCharCtrlUseFull3DVelOffset) = 0u;
			}
		}

		// Immediately disarms ALL third-person directional, SmoothMover, screen-space setting,
		// and free-orbit ownership whenever leaving kThirdPerson (e.g. switching
		// to 1st person, dialogue, furniture, auto-vanity, flight, photo mode, or PCTransition).
		void DisarmThirdPersonOwnership(void* a_tpState) noexcept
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
			{
				std::scoped_lock gl{ g_gazePoiLock };
				g_gazePoiSnapshot = {};
				if (++g_gazePoiGen == 0u) ++g_gazePoiGen;
				g_gazePoiSnapshot.generation = g_gazePoiGen;
				g_lastGazeProbeSec = -1.0;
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
			if (hadOurOwnership && g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(a_tpState)) {
				auto* bytes = reinterpret_cast<std::byte*>(a_tpState);
				auto  tpFreeRot = ReadThirdPersonFreeRot(bytes);
				DisarmScreenSpaceFreeRotation(tpFreeRot);
				WriteThirdPersonFreeRot(bytes, tpFreeRot);
			}
			g_was360ActiveIn3P = false;
			g_wasSmoothDriving = false;
			g_thirdPersonStateDirty.store(false, std::memory_order_release);
		}

		void Hook_ThirdPersonEnd(void* a_this)
		{
			if (g_rawLayoutSupported.load(std::memory_order_relaxed) && IsValidThirdPersonState(a_this)) {
				DisarmThirdPersonOwnership(a_this);
			}
			(*HookSlots().tpEnd)(a_this);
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

		bool EqualsIgnoreCaseAscii(const char* a_lhs, const char* a_rhs) noexcept
		{
			if (!a_lhs || !a_rhs) return false;
			while (*a_lhs && *a_rhs) {
				unsigned char c1 = static_cast<unsigned char>(*a_lhs++);
				unsigned char c2 = static_cast<unsigned char>(*a_rhs++);
				if (c1 >= 'A' && c1 <= 'Z') c1 = static_cast<unsigned char>(c1 - 'A' + 'a');
				if (c2 >= 'A' && c2 <= 'Z') c2 = static_cast<unsigned char>(c2 - 'A' + 'a');
				if (c1 != c2) return false;
			}
			return *a_lhs == '\0' && *a_rhs == '\0';
		}

		// Resolves an NPC's head world position on the main thread from its composed BGSModelNode
		// (`C_Head` for humanoids, fallback `Head` for robots), falling back cleanly to capsule + eye height.
		void ResolveActorHeadWorldPos(RE::Actor* a_actor, float a_outHead[3]) noexcept
		{
			const auto feet = a_actor->GetPosition();
			a_outHead[0] = feet.x;
			a_outHead[1] = feet.y;
			a_outHead[2] = feet.z + 1.58f;

			static const auto kExpectedFadeNodeVtbl =
				REL::Relocation<std::uintptr_t>{ RE::VTABLE::BSFadeNode[0] }.address();
			static const auto kExpectedModelNodeVtbl =
				REL::Relocation<std::uintptr_t>{ RE::VTABLE::BGSModelNode[0] }.address();

			auto loaded = a_actor->loadedData.LockRead();
			if (!*loaded || !(*loaded)->data3D) {
				return;
			}
			auto* data3D = (*loaded)->data3D.get();
			if (*reinterpret_cast<const std::uintptr_t*>(data3D) != kExpectedFadeNodeVtbl) {
				return;
			}
			auto* model = static_cast<RE::BSFadeNode*>(data3D)->bgsModelNode.get();
			if (!model || *reinterpret_cast<const std::uintptr_t*>(model) != kExpectedModelNodeVtbl) {
				return;
			}
			if (!model->nodes.data() || model->nodes.empty()) {
				return;
			}

			const std::uint32_t count = std::min<std::uint32_t>(model->nodes.size(), 512u);
			const RE::NiAVObject* fallbackHead = nullptr;
			for (std::uint32_t i = 0u; i < count; ++i) {
				const auto& entry = model->nodes[i];
				if (!entry.node) continue;
				const char* name = entry.node->name.c_str();
				if (!name || name[0] == '\0') continue;
				if (EqualsIgnoreCaseAscii(name, "C_Head")) {
					const auto& p = entry.node->world.translate;
					if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
						const float dx = p.x - feet.x;
						const float dy = p.y - feet.y;
						const float dz = p.z - feet.z;
						if ((dx * dx + dy * dy) < (1.5f * 1.5f) && dz >= 0.35f && dz <= 2.80f) {
							a_outHead[0] = p.x;
							a_outHead[1] = p.y;
							a_outHead[2] = p.z;
							return;
						}
					}
				} else if (!fallbackHead && EqualsIgnoreCaseAscii(name, "Head")) {
					fallbackHead = entry.node;
				}
			}
			if (fallbackHead) {
				const auto& p = fallbackHead->world.translate;
				if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
					const float dx = p.x - feet.x;
					const float dy = p.y - feet.y;
					const float dz = p.z - feet.z;
					if ((dx * dx + dy * dy) < (1.5f * 1.5f) && dz >= 0.35f && dz <= 2.80f) {
						a_outHead[0] = p.x;
						a_outHead[1] = p.y;
						a_outHead[2] = p.z;
					}
				}
			}
		}

		// Main-thread ~6 Hz scan of ProcessLists::highActorHandles for nearby speaking NPCs & companions.
		// All offsets/vtable slots verified on Starfield 1.16.244.0:
		//   - ProcessLists Singleton ID 937584, VTABLE[0] ID 452618, highActorHandles +0x60
		//   - BSPointerHandle::get() ID 35638
		//   - Actor::boolBits +0x208 (kDead bit 11, kPlayerTeammate bit 26), combatController +0x250
		//   - TESObjectREFR::IsTalking slot 0x68 (+0x340), IsDead slot 0x10D (+0x868)
		void ProbeNearbyGazePoisMainThread(RE::PlayerCharacter* a_player, double a_nowSec, bool a_eligible) noexcept
		{
			constexpr double kGazeProbeIntervalSec = 0.16;  // ~6.25 Hz
			if (!a_eligible || !a_player) {
				std::scoped_lock gl{ g_gazePoiLock };
				if (g_lastGazeProbeSec >= 0.0 || g_gazePoiSnapshot.count > 0u) {
					g_lastGazeProbeSec = -1.0;
					g_gazePoiSnapshot = {};
					if (++g_gazePoiGen == 0u) ++g_gazePoiGen;
					g_gazePoiSnapshot.generation = g_gazePoiGen;
				}
				return;
			}
			{
				std::scoped_lock gl{ g_gazePoiLock };
				if (g_lastGazeProbeSec >= 0.0 && (a_nowSec - g_lastGazeProbeSec) < kGazeProbeIntervalSec) {
					return;
				}
				g_lastGazeProbeSec = a_nowSec;
			}

			auto* pl = RE::ProcessLists::GetSingleton();
			static const auto kExpectedProcessListsVtbl =
				REL::Relocation<std::uintptr_t>{ RE::VTABLE::ProcessLists[0] }.address();
			if (!pl || *reinterpret_cast<const std::uintptr_t*>(pl) != kExpectedProcessListsVtbl) {
				return;
			}

			Animation::GazePoiSnapshot snap{};
			std::array<float, Animation::GazePoiSnapshot::kMaxCandidates> bestScore{};
			bestScore.fill(-1e9f);

			const auto pPos = a_player->GetPosition();
			const float playerHeading = WrapPi(a_player->GetAngleZ());
			constexpr float kFrontPreFilterRad = 115.0f * (3.14159265f / 180.0f);
			constexpr float kRadToDeg = 180.0f / 3.14159265f;
			if (std::isfinite(pPos.x) && std::isfinite(pPos.y) && std::isfinite(pPos.z) &&
			    std::isfinite(playerHeading) &&
			    pl->highActorHandles.data() && !pl->highActorHandles.empty()) {
				const std::uint32_t maxScan = std::min<std::uint32_t>(pl->highActorHandles.size(), 256u);
				for (std::uint32_t i = 0u; i < maxScan; ++i) {
					const auto& handle = pl->highActorHandles[i];
					if (!handle) continue;
					auto actorPtr = handle.get();
					auto* actor = actorPtr.get();
					if (!actor || actor == a_player || !actor->IsActor()) continue;
					if (actor->IsDeleted() || actor->IsDisabled()) continue;
					const auto formId = actor->GetFormID();
					if (formId == 0u) continue;
					if (actor->boolBits.all(RE::Actor::BOOL_BITS::kDead)) continue;
					if (actor->combatController != nullptr) continue;  // skip combatants (avoids CLSF slot 0x16C shift)

					const auto aPos = actor->GetPosition();
					const float dx = aPos.x - pPos.x;
					const float dy = aPos.y - pPos.y;
					const float dz = aPos.z - pPos.z;
					if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) continue;
					const float distSq = dx * dx + dy * dy + dz * dz;
					if (distSq > (6.5f * 6.5f) || distSq < (0.25f * 0.25f)) continue;

					// Pre-filter actors well behind the player (+-115 deg margin absorbs OffsetRootBone yaw lag)
					// so crowd NPCs behind our back never displace speaking NPCs in front of our eyes.
					const float absYawRad = std::abs(WrapPi(std::atan2(dx, dy) - playerHeading));
					if (absYawRad > kFrontPreFilterRad) continue;

					if (actor->IsDead()) continue;

					const bool isCompanion = actor->boolBits.all(RE::Actor::BOOL_BITS::kPlayerTeammate);
					const bool isTalking = actor->IsTalking();
					// Include speaking NPCs (<= 6.5m), companions (<= 5.2m), and close front-facing friendly NPCs
					// (<= 3.5m, +-75 deg) for standstill face-to-face eye contact (ContextualGazeController gates
					// silent non-companion NPCs strictly to speed <= 0.45 m/s so crowds never ping-pong).
					constexpr float kNearbyNpcPreFilterRad = 75.0f * (3.14159265f / 180.0f);
					const bool closeFriendly = (distSq <= (3.5f * 3.5f)) && (absYawRad <= kNearbyNpcPreFilterRad);
					if (!isTalking && !isCompanion && !closeFriendly) continue;

					const float dist = std::sqrt(distSq);
					const float baseScore = isTalking ? 100.0f : (isCompanion ? 40.0f : 15.0f);
					const float score = baseScore +
					                    (isTalking && isCompanion ? 12.0f : 0.0f) -
					                    6.0f * dist -
					                    0.18f * (absYawRad * kRadToDeg);

					// Find insertion slot among top 4 candidates.
					std::size_t slot = snap.count;
					if (slot >= Animation::GazePoiSnapshot::kMaxCandidates) {
						std::size_t worstIdx = 0u;
						for (std::size_t k = 1u; k < Animation::GazePoiSnapshot::kMaxCandidates; ++k) {
							if (bestScore[k] < bestScore[worstIdx]) worstIdx = k;
						}
						if (score <= bestScore[worstIdx]) {
							continue;
						}
						slot = worstIdx;
					} else {
						++snap.count;
					}

					Animation::GazePoiCandidate cand{};
					cand.formId = formId;
					cand.isSpeaking = isTalking;
					cand.isCompanion = isCompanion;
					cand.valid = true;
					ResolveActorHeadWorldPos(actor, cand.headWorld);
					snap.candidates[slot] = cand;
					bestScore[slot] = score;
				}
			}

			std::scoped_lock gl{ g_gazePoiLock };
			if (++g_gazePoiGen == 0u) ++g_gazePoiGen;
			snap.generation = g_gazePoiGen;
			g_gazePoiSnapshot = snap;
		}

		bool ShouldYieldFacing(bool a_seated, bool a_scanner, const OsfPlaybackDecision& a_scene) noexcept
		{
			return FacingHandoff{
				.seated = a_seated,
				.scanner = a_scanner,
				.blocksLocomotion = a_scene.blocksLocomotion,
				.interaction = g_interactionFacingBlocked.load(std::memory_order_relaxed),
				.movementLease = (API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_YieldMovement) != 0u,
			}.Blocked();
		}

		bool ComputeEffectiveDirectionalEnabled(const Config::FeelProfile& a_feel) noexcept
		{
			return g_enabled.load(std::memory_order_relaxed) &&
			       g_rigCompatible.load(std::memory_order_relaxed) &&
			       a_feel.enableDirectional;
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
				(*HookSlots().tpUpdate)(a_this, a_cameraNode);
				return;
			}
#if OSF_LOCOMOTION_PROFILING
			Telemetry::RuntimeProfiler::ScopedTimer tpPreScope(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
#endif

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
				const auto* playerBytes = reinterpret_cast<const std::byte*>(player);
				const auto  rawState1 = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorState1Offset);
				isSittingOrSleeping = (((rawState1 >> 14) & 0x7u) != 0u);
				const auto  rawWeapon = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorWeaponStateOffset);
				weaponState = static_cast<std::uint8_t>(rawWeapon & 0x7u);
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
			const auto& footAudio = Audio::FootstepAudioBridge::GetSingleton();
			const bool combatEventNow = footAudio.IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy;
			const bool powerTargetAimNow = footAudio.IsPowerTargetAimActive();

			const bool facingBlocked = ShouldYieldFacing(isSittingOrSleeping, scannerOpen, osfDecision);
			bool enabledNow = false;
			bool motionMatchingEnabled = false;
			bool combatLocomotionEnabled = false;
			bool contextualGazeEnabled = true;
			LoweredWeapon360Controller::Output lowered360Out{};
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				enabledNow = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
				motionMatchingEnabled = g_cachedFeelProfile.enableMotionMatching;
				combatLocomotionEnabled = g_cachedFeelProfile.enableCombatLocomotion;
				contextualGazeEnabled = g_cachedFeelProfile.enableContextualGaze;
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
					.aimHeld = input.aimHeld,
					.attackHeld = input.attackHeld,
					.meleeHeld = input.meleeHeld,
					.altAttackHeld = input.altAttackHeld,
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
			const bool gazeProbeEligible =
				player && inThirdPersonNow && !paused && holstered && !weaponDrawn &&
				!facingBlocked && !osfScene && contextualGazeEnabled && enabledNow;
			ProbeNearbyGazePoisMainThread(player, nowSec, gazeProbeEligible);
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
			(*HookSlots().tpUpdate)(a_this, a_cameraNode);

			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirThirdPersonUpdate);
			// Post-UpdateRotation, currentYaw (+0x230) holds the exact live world camera yaw
			// (Wrap2Pi(freeRotX) in screen-space mode, or vanilla camera yaw when disabled).
			const float postCamWorldYaw = Wrap2Pi(currentYaw);
			if (inThirdPersonNow) {
				g_camWorldYaw.store(postCamWorldYaw, std::memory_order_relaxed);
				g_hasCamWorldYaw.store(true, std::memory_order_release);
				using IsFreeRotFn = bool (*)(const void*);
				const auto* tpVtbl = *reinterpret_cast<const std::uintptr_t* const*>(a_this);
				const bool  nativeFreeRot = tpVtbl && reinterpret_cast<IsFreeRotFn>(tpVtbl[kThirdPersonIsFreeRotSlot])(a_this);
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

		std::uint64_t Hook_PlayerApplyMovement(void* a_thisPlus38, void* a_motionData)
		{
			bool isPlayer = false;
			{
				const auto* player = RE::PlayerCharacter::GetSingleton();
				isPlayer = player && a_thisPlus38 &&
					(reinterpret_cast<const std::byte*>(a_thisPlus38) - kPlayerApplyMoveSubobjOffset ==
					 reinterpret_cast<const std::byte*>(player));
			}
			if (isPlayer) {
				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirApplyMovement);
				t_inPlayerApplyMove = true;
				t_appliedDeltaThisMove = false;
				t_smoothGroundMove = false;
			}
			const auto res = (*HookSlots().applyMoveVft)(a_thisPlus38, a_motionData);
			if (isPlayer) {
				t_inPlayerApplyMove = false;
				t_appliedDeltaThisMove = false;
				t_smoothGroundMove = false;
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
			if (t_inPlayerApplyMove && a_dPos && a_dRot) {
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && !g_osfMovementLocked.load(std::memory_order_relaxed)) {
					const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
					if (extDrive.active &&
					    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u)) {
						t_appliedDeltaThisMove = true;
						const float dt = std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
						const float actorHeading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
						if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
							SmoothMover::WorldDeltaToActorLocal(
								extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, a_dPos[0], a_dPos[1]);
						}
						if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
							a_dPos[2] = extDrive.velWorld[2] * dt;
						} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
							a_dPos[2] += extDrive.velWorld[2] * dt;
						}
						(*HookSlots().arbiterSetDeltaVft)(a_arbiter, a_dPos, a_dRot);
						return;
					}
				}
			}

			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			if (t_inPlayerApplyMove && a_dPos && a_dRot && (holsteredActive || combatSmoothActive) &&
			    IsInThirdPersonCameraNow()) {
				t_appliedDeltaThisMove = true;
				const float dt = std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
				const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
				auto* player = RE::PlayerCharacter::GetSingleton();
				// A one-frame Z change can be a stair or curb. Use the native state,
				// sustained falls, direct input and external control flags to decide when to yield.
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
						t_smoothGroundMove = holsteredActive;
						// Write horizontal movement in actor space. Preserve the game's vertical
						// delta and its rotation during combat.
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
			(*HookSlots().arbiterSetDeltaVft)(a_arbiter, a_dPos, a_dRot);
		}

		void Hook_CommitMovementDelta(
			void* a_actor, void* a_moveCtrl, float a_dt, float* a_dPos, float* a_dRot, void* a_unk6)
		{
			// Ultra-fast non-player pass-through: never touch profiler/trace ring on 500k+ NPC physics ticks.
			if (!t_inPlayerApplyMove || !a_dPos || !a_dRot) {
				(*HookSlots().commitMoveDeltaCall)(a_actor, a_moveCtrl, a_dt, a_dPos, a_dRot, a_unk6);
				return;
			}
			{
				OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCommitMoveDelta);
				bool handledExternalDrive = false;
				if (!g_osfMovementLocked.load(std::memory_order_relaxed)) {
					const auto* player = RE::PlayerCharacter::GetSingleton();
					if (player && a_actor == static_cast<const void*>(player)) {
						const auto extDrive = API::CharacterBus::GetSingleton().QueryActiveMovementDrive();
						if (extDrive.active &&
						    ((extDrive.flags & (kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
						                        kOSFMoveDrive_AdditiveZ | kOSFMoveDrive_TargetHeading |
						                        kOSFMoveDrive_YawRate)) != 0u)) {
							const float dt = (std::isfinite(a_dt) && a_dt > 0.001f && a_dt < 0.1f)
								? a_dt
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
								a_dRot[2] = driveAngVelZ * dt;
							}
							const float actorHeading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
							if ((extDrive.flags & kOSFMoveDrive_OverrideXY) != 0u) {
								SmoothMover::WorldDeltaToActorLocal(
									extDrive.velWorld[0] * dt, extDrive.velWorld[1] * dt, actorHeading, a_dPos[0], a_dPos[1]);
							}
							if ((extDrive.flags & kOSFMoveDrive_OverrideZ) != 0u) {
								a_dPos[2] = extDrive.velWorld[2] * dt;
							} else if ((extDrive.flags & kOSFMoveDrive_AdditiveZ) != 0u) {
								a_dPos[2] += extDrive.velWorld[2] * dt;
							}
							t_smoothGroundMove = false;
							handledExternalDrive = true;
						}
					}
				}

				const bool checkStop = g_hasStopHeading.load(std::memory_order_acquire) &&
					!g_osfMovementLocked.load(std::memory_order_relaxed) &&
					!g_groundMovementLocked.load(std::memory_order_relaxed) &&
					!g_sneaking.load(std::memory_order_relaxed) && !g_powerTargetAimActive.load(std::memory_order_relaxed);
				bool appliedSmoothThisCall = false;
				if (!handledExternalDrive && (!t_appliedDeltaThisMove || checkStop)) {
					const bool holsteredActive = g_active.load(std::memory_order_relaxed);
					const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
					if ((holsteredActive || combatSmoothActive) && IsInThirdPersonCameraNow()) {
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
								// ApplyMovement can submit zero rotation on neutral input.
								// Restore only the filtered stop target, also on the arbiter path.
								if (checkStop && holsteredActive) {
									const auto motion = DirectionalController::GetSingleton().ReadAuthoritativeMotion();
									if (motion.hasVelocity) {
										motion.stopHeading.Commit(player->data.angle.z, dt,
											std::hypot(input.moveX, input.moveY), a_dRot[2],
											t_appliedDeltaThisMove, a_dPos[0], a_dPos[1]);
									}
								}
								if (!t_appliedDeltaThisMove) {
									t_smoothGroundMove = holsteredActive;
									appliedSmoothThisCall = true;
									const float actorHeading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
									const float cmdVx = g_cmdVelX.load(std::memory_order_relaxed);
									const float cmdVy = g_cmdVelY.load(std::memory_order_relaxed);
									SmoothMover::WorldDeltaToActorLocal(
										cmdVx * dt, cmdVy * dt, actorHeading, a_dPos[0], a_dPos[1]);
								}
							}
						}
					}
				}
				// Apply environmental surface drag (e.g. deep snow) in first person and any
				// non-SmoothMover fallback path so 1P wading matches 3P resistance cleanly.
				if (!handledExternalDrive && !t_appliedDeltaThisMove && !appliedSmoothThisCall &&
				    !g_osfMovementLocked.load(std::memory_order_relaxed) && !IsExternalMovementYielded()) {
					const float surfSpd = g_liveSurfaceSpeedMult.load(std::memory_order_relaxed);
					if (surfSpd < 0.999f) {
						const auto* player = RE::PlayerCharacter::GetSingleton();
						if (player && a_actor == static_cast<const void*>(player)) {
							const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
							if (!input.jumpHeld) {
								const float dt = (std::isfinite(a_dt) && a_dt > 0.001f && a_dt < 0.1f)
									? a_dt
									: std::clamp(g_lastFilterDt.load(std::memory_order_relaxed), 0.002f, 0.05f);
								const float stepXY = std::hypot(a_dPos[0], a_dPos[1]);
								if (stepXY > 1e-6f && dt > 1e-4f) {
									const float mult = ComputeSurfaceGaitSpeedScale(surfSpd, stepXY / dt);
									a_dPos[0] *= mult;
									a_dPos[1] *= mult;
								}
							}
						}
					}
				}
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			// Record the local delta actually submitted to the game, including the
			// arbiter path. Keep it distinct from the resulting capsule displacement.
			if (Telemetry::TelemetryObserver::GetSingleton().IsRecording()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && a_actor == static_cast<const void*>(player)) {
					LARGE_INTEGER now{};
					QueryPerformanceCounter(&now);
					const float heading = Wrap2Pi(player->data.angle.z + a_dRot[2]);
					std::scoped_lock lock{ g_motionLock };
					auto& trace = g_motion.trace;
					if (trace.filterQpc && now.QuadPart >= trace.filterQpc) {
						trace.commitQpc = now.QuadPart;
						trace.commitLocalX = a_dPos[0];
						trace.commitLocalY = a_dPos[1];
						trace.commitHeading = heading;
					}
				}
			}
#endif
			(*HookSlots().commitMoveDeltaCall)(a_actor, a_moveCtrl, a_dt, a_dPos, a_dRot, a_unk6);
		}

		void* ReadPlayerCharController(const RE::PlayerCharacter* a_player) noexcept
		{
			if (!a_player || !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				return nullptr;
			}
			const auto* pBytes = reinterpret_cast<const std::byte*>(a_player);
			const auto* curProc = *reinterpret_cast<const std::byte* const*>(pBytes + kActorCurrentProcessOffset);
			if (!curProc) {
				return nullptr;
			}
			const auto* midHigh = *reinterpret_cast<const std::byte* const*>(curProc + kProcessMiddleHighOffset);
			if (!midHigh) {
				return nullptr;
			}
			return *reinterpret_cast<void* const*>(midHigh + kMiddleHighCharCtrlOffset);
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

		void ApplyExternal3DMoveState(void* a_ctrl, void* a_moveInput) noexcept
		{
			if (!t_inPlayerApplyMove || !a_ctrl || !a_moveInput) {
				return;
			}
			g_cachedPlayerCharCtrl.store(a_ctrl, std::memory_order_relaxed);
			auto& bus = API::CharacterBus::GetSingleton();
			const auto extDrive = bus.QueryActiveMovementDrive();
			const bool wants3D =
				!g_osfMovementLocked.load(std::memory_order_relaxed) &&
				extDrive.active &&
				((extDrive.flags & (kOSFMoveDrive_OverrideZ | kOSFMoveDrive_AdditiveZ)) != 0u);
			auto* ctrlBytes = reinterpret_cast<std::byte*>(a_ctrl);
			auto* inputBytes = reinterpret_cast<std::byte*>(a_moveInput);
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

		bool ReadControllerClock(void* a_ctrl, ControllerClock& a_clock)
		{
			using World = const std::byte* (*)(void*);
			auto** vt = *static_cast<void***>(a_ctrl);
			const auto* world = reinterpret_cast<World>(vt[0x2A8 / sizeof(void*)])(a_ctrl);
			if (!world) {
				return false;
			}
			a_clock.steps = *reinterpret_cast<const std::uint32_t*>(world + 0x7E8);
			a_clock.stepDt = *reinterpret_cast<const float*>(world + 0x7D4);
			a_clock.remainder = *reinterpret_cast<const float*>(world + 0x7DC);
			return true;
		}

		void ReadControllerPosition(void* a_ctrl, float* a_out)
		{
			auto** vt = *static_cast<void***>(a_ctrl);
			reinterpret_cast<ControllerPosition*>(vt[0x238 / sizeof(void*)])(a_ctrl, a_out, true);
		}

		// Match one player Move to one actor sync. The identity is compared only,
		// never used to access a controller. A traversal can inherit only the
		// preceding move's display delay, never a different controller's history.
		void PrepareGroundSync(void* a_ctrl, bool a_hasInput)
		{
			const auto tag = a_hasInput ? reinterpret_cast<std::uintptr_t>(a_ctrl) : 0;
			g_pendingSmoothMove.store(t_smoothGroundMove, std::memory_order_relaxed);
			const bool missed = g_pendingGroundSync.exchange(tag, std::memory_order_acq_rel) != 0;
			if (missed || !tag || !t_smoothGroundMove) {
				std::scoped_lock lock{ g_stateLock };
				if (missed || !tag || tag != g_groundController) g_groundPosition.Reset();
				if (!t_smoothGroundMove && !g_groundPosition.HasDelay()) {
					g_pendingGroundSync.store(0, std::memory_order_release);
					g_groundPosition.Reset();
				}
			}
		}

		void Hook_ProxyPosition(void* a_ctrl, float* a_out, bool a_offset) noexcept
		{
			try {
				(*HookSlots().proxyPosition)(a_ctrl, a_out, a_offset);
				if (!a_ctrl || !a_out || !a_offset ||
					reinterpret_cast<std::uintptr_t>(_ReturnAddress()) != g_actorSyncReturn ||
					g_pendingGroundSync.load(std::memory_order_acquire) != reinterpret_cast<std::uintptr_t>(a_ctrl)) {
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
					*reinterpret_cast<const std::uint32_t*>(static_cast<const std::byte*>(a_ctrl) + kCharCtrlStateOffset) == 0 &&
					ReadControllerClock(a_ctrl, clock);
				if (eligible) {
					ReadControllerPosition(a_ctrl, end);
				}

				// The mantle guard covers the jump frame before the action can
				// acquire its drive. Never call into the bus under g_stateLock.
				const bool traversal = !eligible && unlocked &&
					(API::CharacterBus::GetSingleton().ActiveLeaseMask() & kOSFLease_TakeOverVanillaMantle);
				std::scoped_lock lock{ g_stateLock };
				auto tag = reinterpret_cast<std::uintptr_t>(a_ctrl);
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
				const GroundPosition::XY native{ a_out[0], a_out[1] };
				const auto xy = traversal ?
					g_groundPosition.ReleaseToTraversal(native, g_lastFilterDt.load(std::memory_order_relaxed)) :
					g_groundPosition.Sample({ end[0], end[1] }, native, clock.steps, clock.stepDt,
						clock.remainder, g_groundMovementLocked.load(std::memory_order_relaxed));
				if (xy) {
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
					std::scoped_lock traceLock{ Telemetry::controllerTraceLock };
					auto& trace = Telemetry::lastControllerTrace;
					trace.interpolated = true;
					trace.projectedX = a_out[0];
					trace.projectedY = a_out[1];
#endif
					a_out[0] = xy->x;
					a_out[1] = xy->y;
				}
			} catch (...) {
				g_pendingGroundSync.store(0, std::memory_order_release);
			}
		}

#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		template <auto HookMember>
		std::uint32_t TraceControllerMove(void* a_ctrl, void* a_moveInput, const RE::PlayerCharacter* a_player)
		{
			ControllerClock clock{};
			if (!ReadControllerClock(a_ctrl, clock)) {
				return (*(HookSlots().*HookMember))(a_ctrl, a_moveInput);
			}

			Telemetry::ControllerTrace sample{};
			LARGE_INTEGER now{};
			QueryPerformanceCounter(&now);
			sample.qpc = now.QuadPart;
			// Timing selection at 23AE1A6..23AE1EE, displacement to
			// desired velocity at 23AE27A..23AE38F.
			const auto* input = static_cast<const std::byte*>(a_moveInput);
			const auto* ctrl = static_cast<const std::byte*>(a_ctrl);
			sample.steps = clock.steps;
			sample.stepDt = clock.stepDt;
			sample.remainder = clock.remainder;
			sample.inputDt = *reinterpret_cast<const float*>(input + 0x20);
			sample.inputX = *reinterpret_cast<const float*>(input + 0x10);
			sample.inputY = *reinterpret_cast<const float*>(input + 0x14);
			sample.actorX = a_player->data.location.x;
			sample.actorY = a_player->data.location.y;
			ReadControllerPosition(a_ctrl, sample.before);
			const auto result = (*(HookSlots().*HookMember))(a_ctrl, a_moveInput);
			ReadControllerPosition(a_ctrl, sample.after);
			sample.controllerDt = *reinterpret_cast<const float*>(ctrl + 0xC8);
			sample.desiredX = *reinterpret_cast<const float*>(ctrl + 0x100);
			sample.desiredY = *reinterpret_cast<const float*>(ctrl + 0x104);
			std::scoped_lock lock{ Telemetry::controllerTraceLock };
			Telemetry::lastControllerTrace = sample;
			return result;
		}
#endif

		template <auto HookMember>
		std::uint32_t Hook_BhkCharacterControllerMove(void* a_ctrl, void* a_moveInput)
		{
			if (t_inPlayerApplyMove) {
				{
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirCharCtrlMove);
					ApplyExternal3DMoveState(a_ctrl, a_moveInput);
					PrepareGroundSync(a_ctrl, a_moveInput != nullptr);
				}
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (a_ctrl && a_moveInput && Telemetry::TelemetryObserver::GetSingleton().IsRecording() &&
				    a_ctrl == ReadPlayerCharController(player)) {
					return TraceControllerMove<HookMember>(a_ctrl, a_moveInput, player);
				}
#endif
			}
			return (*(HookSlots().*HookMember))(a_ctrl, a_moveInput);
		}

		template <auto HookMember, bool Require3DVel>
		bool Hook_HasGraphFlag_ExternalMantle(void* a_graphHolder, std::uint64_t a_flagMask)
		{
			const bool active = Require3DVel ? IsExternal3DTraversalActive() : IsExternalTraversalOwned();
			if (a_flagMask == kGraphFlagIsMantling && a_graphHolder && active) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player &&
				    reinterpret_cast<const std::byte*>(a_graphHolder) - kActorGraphHolderOffset ==
				        reinterpret_cast<const std::byte*>(player)) {
					return true;
				}
			}
			return (*(HookSlots().*HookMember))(a_graphHolder, a_flagMask);
		}

		std::uint32_t Hook_InAirGetCharState_Guard3D(void* a_charContext)
		{
			if (a_charContext && IsExternal3DTraversalActive()) {
				auto* ctrlBytes = reinterpret_cast<std::byte*>(a_charContext) - kCharCtrlContextOffset;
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
			return (*HookSlots().inAirGuard3DCall)(a_charContext);
		}

		void Hook_TryStartMantle(void* a_player)
		{
			const auto* player = RE::PlayerCharacter::GetSingleton();
			if (player && a_player == static_cast<const void*>(player)) {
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
			(*HookSlots().tryStartMantleCall)(a_player);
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
			return (*HookSlots().filterCanPickIdleVft)(a_thisPlus6A0);
		}

		// Only resolve an ambiguous zero-speed sample. Never start movement from
		// async input, and never treat a disabled walking layer as a key release.
		[[nodiscard]] bool ConfirmKeyboardRelease(Input::MovementButtons a_buttons) noexcept
		{
			DWORD pid = 0;
			if (!::GetWindowThreadProcessId(::GetForegroundWindow(), &pid) || pid != ::GetCurrentProcessId()) {
				return false;
			}
			if (!a_buttons.ReleasedOrCancelled([](int vk) { return (::GetAsyncKeyState(vk) & 0x8000) != 0; })) {
				return false;
			}
			auto* manager = RE::BSInputEnableManager::GetSingleton();
			if (!manager) return false;
			RE::BSAutoLock lock{ manager->m_cacheLock };
			return (manager->m_cachedUserEventFlags & RE::USER_EVENT_FLAG::Walking) == RE::USER_EVENT_FLAG::Walking;
		}

		void Hook_FilterMovementData(void* a_thisPlus6A0, const void* a_inData, void* a_outData, float a_dt)
		{
			(*HookSlots().filterMoveVft)(a_thisPlus6A0, a_inData, a_outData, a_dt);

			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookDirFilterMovement);
			if (!a_thisPlus6A0 || !a_outData || a_dt <= 1e-4f || a_dt >= 0.25f) {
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

			auto& bus = API::CharacterBus::GetSingleton();
			const auto extDrive = bus.QueryActiveMovementDrive();
			const auto surfaceMod = bus.QuerySurfaceModifier();
			const float targetSurfaceSpeed = surfaceMod.active ? surfaceMod.speedMultiplier : 1.0f;
			const float targetSurfaceAccel = surfaceMod.active ? surfaceMod.accelMultiplier : 1.0f;
			float smoothedSurfaceSpeed = 1.0f;
			float smoothedSurfaceAccel = 1.0f;
			{
				std::scoped_lock l{ g_stateLock };
				const float surfAlpha = (a_dt > 1e-4f) ? Math::ExpAlpha(a_dt, 0.22f) : 1.0f;
				g_surfaceSpeedMult += (targetSurfaceSpeed - g_surfaceSpeedMult) * surfAlpha;
				g_surfaceAccelMult += (targetSurfaceAccel - g_surfaceAccelMult) * surfAlpha;
				if (std::abs(g_surfaceSpeedMult - 1.0f) < 1e-3f && targetSurfaceSpeed >= 0.999f) g_surfaceSpeedMult = 1.0f;
				if (std::abs(g_surfaceAccelMult - 1.0f) < 1e-3f && targetSurfaceAccel >= 0.999f) g_surfaceAccelMult = 1.0f;
				smoothedSurfaceSpeed = g_surfaceSpeedMult;
				smoothedSurfaceAccel = g_surfaceAccelMult;
			}
			g_liveSurfaceSpeedMult.store(smoothedSurfaceSpeed, std::memory_order_relaxed);
			const bool holsteredActive = g_active.load(std::memory_order_relaxed);
			const bool combatSmoothActive = !holsteredActive && g_combatSmoothActive.load(std::memory_order_relaxed);
			const bool aimCatchUpActive = !holsteredActive && g_combatAimCatchUpActive.load(std::memory_order_relaxed);
			const bool inThirdPerson = IsInThirdPersonCameraNow();

			// Always keep authoritative physics dt fresh when an external drive or 3P locomotion is active.
			if (!extDrive.active && ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson)) {
				g_lastFilterDt.store(a_dt, std::memory_order_relaxed);
				return;
			}

			auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
			const float actorHeading = Wrap2Pi(player->data.angle.z);
			const float camWorldYaw = g_hasCamWorldYaw.load(std::memory_order_acquire)
				? g_camWorldYaw.load(std::memory_order_relaxed)
				: actorHeading;
			const float measuredVx = g_velX.load(std::memory_order_relaxed);
			const float measuredVy = g_velY.load(std::memory_order_relaxed);
			const float inputMag = std::hypot(input.moveX, input.moveY);
			g_lastFilterDt.store(a_dt, std::memory_order_relaxed);
			LARGE_INTEGER nowFilterQpc{};
			QueryPerformanceCounter(&nowFilterQpc);

			auto* outBytes = reinterpret_cast<std::byte*>(a_outData);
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
						a_dt,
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
				PublishMotion(nowFilterQpc.QuadPart, a_dt);
				g_inReversalBrake.store(false, std::memory_order_relaxed);
				g_inReversalPivot.store(false, std::memory_order_relaxed);
				return;
			}
			if ((!holsteredActive && !combatSmoothActive && !aimCatchUpActive) || !inThirdPerson) {
				PublishMotion(nowFilterQpc.QuadPart, a_dt);
				return;
			}

			// Read Starfield's exact native ActorState::IsSprinting() flag (actor+0xF8 bit 8, statically proven
			// on 1.16.244.0 via Actor.IsSprinting @ 0x141fd1430 -> ActorState::IsSprinting @ 0x1419acaa0).
			// Never drops out of toggle-sprint during curves, slopes, turns, or brief speed dips.
			const auto rawState1 = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(player) + kActorState1Offset);
			const auto rawWeaponNow = *reinterpret_cast<const std::uint32_t*>(
				reinterpret_cast<const std::byte*>(player) + kActorWeaponStateOffset);
			const bool weaponDrawnNow = (rawWeaponNow & 0x7u) != 0u;
			const bool sneaking = g_sneaking.load(std::memory_order_relaxed);
			const bool nativeSprinting = ((rawState1 >> 8) & 1u) != 0u;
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
					a_dt,
					/*a_isAimingOrDrawing=*/true,
					g_cameraFreeOrbiting.load(std::memory_order_relaxed),
					inputMag,
					std::hypot(measuredVx, measuredVy),
					/*a_allowMovingSnap=*/snapAlignNow,
					/*a_maxCatchUpRateRadS=*/snapAlignNow ? 12.0f : 8.0f);
			};
			if (!holsteredActive && !combatSmoothActive) {
				PublishMotion(nowFilterQpc.QuadPart, a_dt);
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
				!input.jumpHeld;

			// Read root-motion drive snapshot outside g_stateLock so locks never nest and reads never tear.
			RootMotionSlot rmSnap{};
			if (smoothAllowed) {
				std::scoped_lock rml{ g_rmLock };
				rmSnap = g_rmSlot;
			}

			// Read Starfield's live SpeedMult ActorValue outside g_stateLock.
			const float rawSpeedMultScale = ReadPlayerSpeedMultScale(player);
			const bool driving = smoothAllowed && !osfMoveLocked && !extDrive.active && rawSpeedMultScale > 0.01f;
			const auto key = driving ? input.buttons.ReleaseId() : std::uint16_t{ 0 };
			const bool continuing = driving && g_smoothValid.load(std::memory_order_relaxed);
			const bool confirmedNeutral = continuing && key && vanillaOutSpeed == 0.0f &&
			                              ConfirmKeyboardRelease(input.buttons);

			SmoothMover::StepOutput smoothOut{};
			GaitSpeedResolver::Output gaitOut{};
			DirectionalController::AuthoritativeMotionSample sample{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
			sample.trace.inputX = input.moveX;
			sample.trace.inputY = input.moveY;
#endif
			{
				std::scoped_lock l{ g_stateLock };
				Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
				auto moverCfg = g_cachedFeelProfile.mover;
				if (smoothedSurfaceAccel < 0.999f) {
					const float stopBoost = ComputeSurfaceStopDragScale(smoothedSurfaceAccel);
					moverCfg.walkAccelMps2 *= smoothedSurfaceAccel;
					moverCfg.maxStartAccelMps2 *= smoothedSurfaceAccel;
					moverCfg.sprintAccelMps2 *= smoothedSurfaceAccel;
					moverCfg.maxExitAccelMps2 *= smoothedSurfaceAccel;
					moverCfg.lateralFrictionRate *= smoothedSurfaceAccel;
					moverCfg.sprintLateralFrictionRate *= smoothedSurfaceAccel;
					moverCfg.jogTurnRateRadS *= (0.40f + 0.60f * smoothedSurfaceAccel);
					moverCfg.sprintTurnRateRadS *= (0.40f + 0.60f * smoothedSurfaceAccel);
					moverCfg.stopDragRate *= stopBoost;
					moverCfg.stopLinearDecelMps2 *= stopBoost;
				}
				const bool earlyRelease = g_releaseGuard.Update(key, vanillaOutSpeed,
					continuing && g_wasSmoothDriving && g_smoothMover.Speed() > 0.0f, confirmedNeutral);
				if (earlyRelease) {
					input.moveX = input.moveY = 0.0f;
				}
				gaitOut = g_gaitResolver.Resolve({
					.inputMag = earlyRelease ? 0.0f : inputMag,
					.usingGamepadStick = input.usingGamepadStick,
					.sprinting = nativeSprinting || input.sprintHeld,
					.sneaking = sneaking,
					.holstered = !weaponDrawnNow,
					.vanillaOutSpeed = vanillaOutSpeed,
					.speedScale = rawSpeedMultScale,
					.surfaceSpeedScale = smoothedSurfaceSpeed,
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
						g_smoothMover.ObserveCapsulePosition(capX, capY, a_dt, teleportCarry.active);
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
							a_dt,
							moverCfg,
							sneaking,
							rmDrive);
						smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, a_dt);
					} else if (holsteredActive) {
						smoothOut = g_smoothMover.Step(
							input.moveX,
							input.moveY,
							gaitOut.sprinting,
							gaitOut.walkMode,
							camWorldYaw,
							actorHeading,
							a_dt,
							moverCfg,
							sneaking,
							rmDrive,
							gaitOut.effectiveSpeedScale,
							gaitOut.SpeedOverride());
					} else {
						// Combat / Weapon-Drawn 8-way Strafe SmoothMover (velocity-only): honors Starfield's
						// exact vanillaOutSpeed (ADS, crouch, directional speed, sprint, buffs, movement locks)
						// scaled by any active environmental drag (e.g. deep snow), keeping native combat aiming crisp.
						const float strafeSurf = ComputeSurfaceGaitSpeedScale(smoothedSurfaceSpeed, vanillaOutSpeed);
						smoothOut = g_smoothMover.StepStrafe(
							input.moveX,
							input.moveY,
							gaitOut.movementLocked ? 0.0f : (vanillaOutSpeed * strafeSurf),
							camWorldYaw,
							a_dt,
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
							? ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, a_dt)
							: 0.0f;
						smoothOut.inReversalBrake = false;
						smoothOut.inReversalPivot = false;
					} else if (powerTargetAim) {
						g_math.Reset();
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = ComputeTargetCastAimYawVel(camWorldYaw, actorHeading, a_dt);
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
							a_dt);
						smoothOut.velX = measuredVx;
						smoothOut.velY = measuredVy;
						smoothOut.speed = std::hypot(measuredVx, measuredVy);
						smoothOut.yawVelRadS = (inputMag <= 0.08f) ? 0.0f : (step.deltaHeadingRad / a_dt);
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
				PublishMotion(nowFilterQpc.QuadPart, a_dt, sample);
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

	DirectionalController& DirectionalController::GetSingleton()
	{
		static DirectionalController instance;
		return instance;
	}

	void DirectionalController::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	bool DirectionalController::CheckRuntimeLayout() const noexcept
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
		if (!HasVtableSubobjectOffset(kProxyControllerVtbl, 0x20u) ||
			!REL::Relocation<std::uintptr_t>{ kActorSyncId }.address()) {
			REX::ERROR("[Directional] Missing character proxy or actor sync binding");
			return false;
		}
		if (!VerifyScreenSpaceSetting()) {
			REX::ERROR("[Directional] AddressLib ID {} did not match '{}' — directional movement disabled",
				kScreenSpaceSettingId.id(), kExpectedSettingName);
			return false;
		}

		const auto applyMoveCallAddr = REL::Relocation<std::uintptr_t>{ kApplyMovementId, kApplyMoveShouldTurnOff }.address();
		if (!applyMoveCallAddr) {
			REX::ERROR("[Directional] Failed to resolve ApplyMovement (ID {}) — refusing hooks", kApplyMovementId.id());
			return false;
		}
		g_applyMoveShouldTurnRetAddr = applyMoveCallAddr + static_cast<std::uintptr_t>(kApplyMoveShouldTurnLen);

		return true;
	}

	bool DirectionalController::InstallHooks()
	{
		if (!g_rawLayoutSupported.load(std::memory_order_acquire)) {
			return false;
		}
		g_settingVerified.store(true, std::memory_order_relaxed);
		auto& hooks = HookSlots();
		g_actorSyncReturn = REL::Relocation<std::uintptr_t>{ kActorSyncId }.address() + kActorSyncReturn;
		hooks.proxyPosition.emplace("[Directional] bhkCharProxyController::GetInterpolatedPosition",
			kProxyControllerVtbl, 0x248 / sizeof(void*), &Hook_ProxyPosition);
		hooks.tpEnd.emplace("[Directional] ThirdPersonState::End",
			kThirdPersonStateVtbl, kThirdPersonEndSlot, &Hook_ThirdPersonEnd);
		hooks.tpUpdate.emplace("[Directional] ThirdPersonState::Update",
			kThirdPersonStateVtbl, kThirdPersonUpdateSlot, &Hook_ThirdPersonUpdate);
		hooks.shouldTurnVft.emplace("[Directional] PlayerCharacter::ShouldTurnWithCamera (VFT)",
			kPlayerCharacterVtbl, kPlayerShouldTurnWithCameraSlot, &Hook_ShouldTurnWithCamera_VFT);
		hooks.shouldTurnFilterCall.emplace("[Directional] ShouldTurnWithCamera (FilterMovementData CALL5)",
			kFilterMovementDataId, kFilterShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<&DirectionalHooks::shouldTurnFilterCall>);
		hooks.shouldTurnSmoothCall.emplace("[Directional] ShouldTurnWithCamera (SmoothScreenSpaceTurn CALL5)",
			kSmoothScreenSpaceTurnId, kSmoothTurnShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<&DirectionalHooks::shouldTurnSmoothCall>);
		hooks.shouldTurnYawRateCall.emplace("[Directional] ShouldTurnWithCamera (YawRateHelper CALL5)",
			kYawRateHelperId, kYawRateShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<&DirectionalHooks::shouldTurnYawRateCall>);
		hooks.shouldTurnCamNodeCall.emplace("[Directional] ShouldTurnWithCamera (TpCamNode CALL5)",
			kTpCameraNodeUpdateId, kTpCamNodeShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<&DirectionalHooks::shouldTurnCamNodeCall>);
		hooks.shouldTurnGraphVarsCall.emplace("[Directional] ShouldTurnWithCamera (GraphVarsUpdate CALL5)",
			kGraphVarsUpdateId, kGraphVarsShouldTurnCallOff, &Hook_ShouldTurnWithCamera_Call<&DirectionalHooks::shouldTurnGraphVarsCall>);
		hooks.lookHeadingOffsetCall.emplace("[Directional] SetGraphVarFloat (LookHeadingOffset CALL5)",
			kGraphVarsUpdateId, kLookHeadingOffsetCallOff, &Hook_SetLookHeadingOffset);
		hooks.lookHeadingCall.emplace("[Directional] SetGraphVarFloat (LookHeading CALL5)",
			kGraphVarsUpdateId, kLookHeadingCallOff, &Hook_SetLookHeading);
		hooks.filterMoveVft.emplace("[Directional] PlayerCharacter::FilterMovementData",
			kPlayerFilterVtbl, kPlayerFilterMovementDataSlot, &Hook_FilterMovementData);
		hooks.filterCanPickIdleVft.emplace("[Directional] PlayerCharacter::CanPickStartOrTurnIdle",
			kPlayerFilterVtbl, kPlayerFilterCanPickIdleSlot, &Hook_FilterCanPickIdle);
		hooks.applyMoveVft.emplace("[Directional] PlayerCharacter::ApplyMovement",
			kPlayerApplyMoveVtbl, 1, &Hook_PlayerApplyMovement);
		hooks.arbiterSetDeltaVft.emplace("[Directional] MovementPostUpdateArbiter::SetDelta",
			kArbiterSetDeltaVtbl, 1, &Hook_ArbiterSetDelta);
		hooks.commitMoveDeltaCall.emplace("[Directional] ApplyMovement::CommitMovementDelta (CALL5)",
			kApplyMovementId, kApplyMoveCommitCallOff, &Hook_CommitMovementDelta);
		hooks.bhkCharMovePrimary.emplace("[Directional] ActorCharMove::BhkCharCtrlMove primary (CALL5)",
			kActorCharMoveId, kActorCharMovePrimaryCallOff, &Hook_BhkCharacterControllerMove<&DirectionalHooks::bhkCharMovePrimary>);
		hooks.bhkCharMoveSecondary.emplace("[Directional] ActorCharMove::BhkCharCtrlMove secondary (CALL5)",
			kActorCharMoveId, kActorCharMoveSecondaryCallOff, &Hook_BhkCharacterControllerMove<&DirectionalHooks::bhkCharMoveSecondary>);
		hooks.bhkCharMoveEcs.emplace("[Directional] CommitMovementDelta::BhkCharCtrlMove ECS (CALL5)",
			kCommitMoveHelperId, kCommitMoveBhkMoveCallOff, &Hook_BhkCharacterControllerMove<&DirectionalHooks::bhkCharMoveEcs>);
		hooks.tryStartMantleCall.emplace("[Directional] PlayerCharacter::TryStartMantle (CALL5)",
			kTryStartMantleCallerId, kTryStartMantleCallOff, &Hook_TryStartMantle);
		hooks.mantleFlagSyncCall.emplace("[Directional] UpdateMantleState::HasGraphFlag(IsMantling) (CALL5)",
			kTryStartMantleCallerId, kMantleFlagSyncCallOff, &Hook_HasGraphFlag_ExternalMantle<&DirectionalHooks::mantleFlagSyncCall, true>);
		hooks.inAirGuard3DCall.emplace("[Directional] InAir::update::GetCharState(Guard3D) (CALL5)",
			kInAirUpdateId, kInAirPostClearStateCallOff, &Hook_InAirGetCharState_Guard3D);
		hooks.jumpMantleGuardCall.emplace("[Directional] JumpHandler::HasGraphFlag(IsMantling) (CALL5)",
			kJumpHandlerId, kJumpHandlerMantleCallOff, &Hook_HasGraphFlag_ExternalMantle<&DirectionalHooks::jumpMantleGuardCall, false>);
		hooks.jetpackActiveMantleGuard.emplace("[Directional] JetpackSM::Active::HasGraphFlag(IsMantling) (CALL5)",
			kJetpackStateActiveId, kJetpackActiveMantleCallOff, &Hook_HasGraphFlag_ExternalMantle<&DirectionalHooks::jetpackActiveMantleGuard, false>);
		hooks.jetpackEffectMantleGuard.emplace("[Directional] JetpackEffect::HasGraphFlag(IsMantling) (CALL5)",
			kJetpackEffectId, kJetpackEffectMantleCallOff, &Hook_HasGraphFlag_ExternalMantle<&DirectionalHooks::jetpackEffectMantleGuard, false>);

		auto resetAllHooks = [&hooks]() {
			auto resetOpt = [](auto& a_opt) {
				if (a_opt && a_opt->GetEnabled()) {
					a_opt->Disable();
				}
				a_opt.reset();
			};
			resetOpt(hooks.proxyPosition);
			resetOpt(hooks.tpEnd);
			resetOpt(hooks.tpUpdate);
			resetOpt(hooks.shouldTurnVft);
			resetOpt(hooks.shouldTurnFilterCall);
			resetOpt(hooks.shouldTurnSmoothCall);
			resetOpt(hooks.shouldTurnYawRateCall);
			resetOpt(hooks.shouldTurnCamNodeCall);
			resetOpt(hooks.shouldTurnGraphVarsCall);
			resetOpt(hooks.lookHeadingOffsetCall);
			resetOpt(hooks.lookHeadingCall);
			resetOpt(hooks.filterMoveVft);
			resetOpt(hooks.filterCanPickIdleVft);
			resetOpt(hooks.applyMoveVft);
			resetOpt(hooks.arbiterSetDeltaVft);
			resetOpt(hooks.commitMoveDeltaCall);
			resetOpt(hooks.bhkCharMovePrimary);
			resetOpt(hooks.bhkCharMoveSecondary);
			resetOpt(hooks.bhkCharMoveEcs);
			resetOpt(hooks.tryStartMantleCall);
			resetOpt(hooks.mantleFlagSyncCall);
			resetOpt(hooks.inAirGuard3DCall);
			resetOpt(hooks.jumpMantleGuardCall);
			resetOpt(hooks.jetpackActiveMantleGuard);
			resetOpt(hooks.jetpackEffectMantleGuard);
		};

		if (!hooks.shouldTurnFilterCall->Init() ||
			!hooks.shouldTurnSmoothCall->Init() ||
			!hooks.shouldTurnYawRateCall->Init() ||
			!hooks.shouldTurnCamNodeCall->Init() ||
			!hooks.shouldTurnGraphVarsCall->Init() ||
			!hooks.lookHeadingOffsetCall->Init() ||
			!hooks.lookHeadingCall->Init() ||
			!hooks.commitMoveDeltaCall->Init() ||
			!hooks.bhkCharMovePrimary->Init() ||
			!hooks.bhkCharMoveSecondary->Init() ||
			!hooks.bhkCharMoveEcs->Init() ||
			!hooks.tryStartMantleCall->Init() ||
			!hooks.mantleFlagSyncCall->Init() ||
			!hooks.inAirGuard3DCall->Init() ||
			!hooks.jumpMantleGuardCall->Init() ||
			!hooks.jetpackActiveMantleGuard->Init() ||
			!hooks.jetpackEffectMantleGuard->Init()) {
			resetAllHooks();
			REX::ERROR("[Directional] Failed to initialize CALL5 hooks");
			return false;
		}

		if (!hooks.proxyPosition->Enable() ||
			!hooks.tpEnd->Enable() ||
			!hooks.tpUpdate->Enable() ||
			!hooks.shouldTurnVft->Enable() ||
			!hooks.shouldTurnFilterCall->Enable() ||
			!hooks.shouldTurnSmoothCall->Enable() ||
			!hooks.shouldTurnYawRateCall->Enable() ||
			!hooks.shouldTurnCamNodeCall->Enable() ||
			!hooks.shouldTurnGraphVarsCall->Enable() ||
			!hooks.lookHeadingOffsetCall->Enable() ||
			!hooks.lookHeadingCall->Enable() ||
			!hooks.filterMoveVft->Enable() ||
			!hooks.filterCanPickIdleVft->Enable() ||
			!hooks.applyMoveVft->Enable() ||
			!hooks.arbiterSetDeltaVft->Enable() ||
			!hooks.commitMoveDeltaCall->Enable() ||
			!hooks.bhkCharMovePrimary->Enable() ||
			!hooks.bhkCharMoveSecondary->Enable() ||
			!hooks.bhkCharMoveEcs->Enable() ||
			!hooks.tryStartMantleCall->Enable() ||
			!hooks.mantleFlagSyncCall->Enable() ||
			!hooks.inAirGuard3DCall->Enable() ||
			!hooks.jumpMantleGuardCall->Enable() ||
			!hooks.jetpackActiveMantleGuard->Enable() ||
			!hooks.jetpackEffectMantleGuard->Enable()) {
			resetAllHooks();
			REX::ERROR("[Directional] Failed to enable movement hooks (rolled back)");
			return false;
		}

		g_enabled.store(true, std::memory_order_relaxed);
		(void)InstallIsUsingScreenSpaceHook();

		bool enableByDefault = false;
		{
			std::scoped_lock l{ g_stateLock };
			Config::RuntimeConfig::GetSingleton().SnapshotIfChanged(g_cachedFeelVersion, g_cachedFeelProfile);
			enableByDefault = ComputeEffectiveDirectionalEnabled(g_cachedFeelProfile);
			// Never enable bUseScreenSpaceMovement:Controls at boot (before entering kThirdPerson):
			// Actor::IsUsingScreenSpaceMovement (0x141926970) does not check kFirstPerson, so setting it
			// before 3rd person breaks saves loaded directly into 1st person. Hook_ThirdPersonUpdate enables
			// it on frame 1 of kThirdPerson, and Hook_ThirdPersonEnd / SyncMenuAndCameraState clear it on exit.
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

	void DirectionalController::SetEnabled(bool a_enabled) noexcept
	{
		g_enabled.store(a_enabled, std::memory_order_relaxed);
	}

	void DirectionalController::SetRigCompatible(bool a_compatible) noexcept
	{
		g_rigCompatible.store(a_compatible, std::memory_order_relaxed);
	}

	bool DirectionalController::IsEnabled() const noexcept
	{
		return g_effectiveDirectionalEnabled.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsActive() const noexcept
	{
		return g_active.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsLoweredWeapon360Active() const noexcept
	{
		return g_loweredWeapon360Active.load(std::memory_order_relaxed);
	}

	bool DirectionalController::IsCombatSnapAlignActive() const noexcept
	{
		return g_combatSnapAlignActive.load(std::memory_order_relaxed);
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

	void DirectionalController::SetPowerTargetAimActive(bool a_active) noexcept
	{
		g_powerTargetAimActive.store(a_active, std::memory_order_relaxed);
	}

	void DirectionalController::SetInteractionFacingBlocked(bool a_blocked) noexcept
	{
		g_interactionFacingBlocked.store(a_blocked, std::memory_order_relaxed);
		if (a_blocked) {
			// Stop the turn and look hooks immediately. The camera thread owns the yaw handback.
			g_active.store(false, std::memory_order_relaxed);
			g_combatAimCatchUpActive.store(false, std::memory_order_relaxed);
			g_combatSnapAlignActive.store(false, std::memory_order_relaxed);
		}
	}

	void DirectionalController::SetLoweredWeapon360Blocked(bool a_blocked) noexcept
	{
		g_lowered360Blocked.store(a_blocked, std::memory_order_relaxed);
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

	void DirectionalController::UpdateRootMotionDrive(
		RootMotionMode a_mode,
		float          a_speedMps,
		bool           a_postApex,
		float          a_yawRateCw,
		bool           a_hasYawRate,
		float          a_stopHeadingRad) noexcept
	{
		if (a_mode == RootMotionMode::kNone || !std::isfinite(a_speedMps) || !std::isfinite(a_stopHeadingRad)) {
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
		next.drive.stopHeadingRad = a_stopHeadingRad;
		next.qpc = nowQpc.QuadPart;
		std::scoped_lock rml{ g_rmLock };
		g_rmSlot = next;
	}

	void DirectionalController::ClearRootMotionDrive() noexcept
	{
		std::scoped_lock rml{ g_rmLock };
		g_hasStopHeading.store(false, std::memory_order_release);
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

	Animation::GazePoiSnapshot DirectionalController::ReadGazePoiSnapshot() const noexcept
	{
		std::scoped_lock gl{ g_gazePoiLock };
		return g_gazePoiSnapshot;
	}

	void DirectionalController::SyncMenuAndCameraState() noexcept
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
		const auto* playerBytes = reinterpret_cast<const std::byte*>(player);
		const auto  rawState1 = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorState1Offset);
		const bool  isSittingOrSleeping = (((rawState1 >> 14) & 0x7u) != 0u);
		const auto  rawWeapon = *reinterpret_cast<const std::uint32_t*>(playerBytes + kActorWeaponStateOffset);
		const std::uint8_t weaponState = static_cast<std::uint8_t>(rawWeapon & 0x7u);
		if (weaponState == 0u) {
			// Seamless handoff into holstered 360° handled in Hook_ThirdPersonUpdate without disarming camera.
			return;
		}

		const auto input = Input::InputObserver::GetSingleton().ReadSnapshot();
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
		const auto& footAudio = Audio::FootstepAudioBridge::GetSingleton();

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
				.aimHeld = input.aimHeld,
				.attackHeld = input.attackHeld,
				.meleeHeld = input.meleeHeld,
				.altAttackHeld = input.altAttackHeld,
				.recentCombatInput = recentCombatInput,
				.combatEventActive = footAudio.IsCombatRaiseEventActive() || weaponPosture.combatGraphBusy,
				.blockedBySpecialState = g_lowered360Blocked.load(std::memory_order_relaxed),
				.powerTargetAim = footAudio.IsPowerTargetAimActive(),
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

	DirectionalController::HavokContactSnapshot DirectionalController::ReadPlayerHavokContact() const noexcept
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

	void DirectionalController::OnWorldReset()
	{
		{
			std::scoped_lock rml{ g_rmLock };
			g_rmSlot = {};
		}
		{
			std::scoped_lock gl{ g_gazePoiLock };
			g_gazePoiSnapshot = {};
			if (++g_gazePoiGen == 0u) ++g_gazePoiGen;
			g_gazePoiSnapshot.generation = g_gazePoiGen;
			g_lastGazeProbeSec = -1.0;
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
		g_surfaceSpeedMult = 1.0f;
		g_surfaceAccelMult = 1.0f;
		g_liveSurfaceSpeedMult.store(1.0f, std::memory_order_relaxed);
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
