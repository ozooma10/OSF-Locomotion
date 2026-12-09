# OSF Locomotion — Character Bus v1.0 & Aerial Movement Integration Spec

**Target Runtime:** Starfield `1.16.244.0` (SFSE)  
**Public Single-Header C-ABI:** [include/OSF/LocomotionAPI.h](../include/OSF/LocomotionAPI.h) (zero link dependency, zero CommonLibSF headers required)  
**Exported Symbol:** `OSF_RequestLocomotionAPI` from `OSF Locomotion.dll`

---

## 1. What Already Works Automatically (Layer A — Zero Changes Required)

When `OSF Locomotion.dll` and `Aerial Movement Framework` (`GravDashMomentumFix.dll`) are loaded together:

1. **Hook Separation:**
   - `OSF Locomotion` owns grounded movement (`SmoothMover` / `ThirdPersonState` / `IMovementPlayerControlsFilter`) and `BGSModelNode::Update` posing.
   - `GravDashMomentumFix.dll` owns `bhkCharProxyController` in `State 2` (`InAir`) and `State 6` (`Floating` / Boost / Zero-G).
   - `OSF Locomotion` already yields all movement control during airborne jump/fall, boost, and Zero-G, and yields both movement and pose during boost and Zero-G.
2. **Passive Graph-Event Yielding:**
   - `GravDashStart_Short` / `GravDashStart_Medium` / `GravDashStart_Long` automatically trigger a clean movement + pose yield (`550 / 700 / 850 ms`) so grounded Grav Dash launches cleanly without `SmoothMover` fighting the dash impulse.
   - `ORLFlightGlideOn` / `ORLFlightGlideOff` (plus grounded `JumpLand` / `iSyncJumpState == 0` safety clear) automatically yield `OSF Locomotion`'s airborne pose & movement while Glide is active.
3. **High-Speed Touchdown Carry:**
   - `SmoothMover::SyncFromActual` inherits carried landing speeds up to `±28 m/s` per axis and smoothly bleeds excess speed down into grounded run/sprint instead of clamping at `10 m/s`.

---

## 2. Explicit Interop via Character Bus v1.0 (Layer B)

Drop [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) into your plugin and resolve the API after `SFSE::MessagingInterface::kPostDataLoad` (or lazily on first use):

```cpp
#include "OSF/LocomotionAPI.h"
#include <Windows.h>

static const OSFLocomotionAPIv1* ResolveOSFLocomotionAPI() noexcept
{
    HMODULE mod = GetModuleHandleW(L"OSF Locomotion.dll");
    if (!mod) return nullptr;
    auto req = reinterpret_cast<OSF_RequestLocomotionAPI_t>(
        GetProcAddress(mod, "OSF_RequestLocomotionAPI"));
    if (!req) return nullptr;
    const auto* api = req(OSF_LOCOMOTION_API_VERSION_1);
    if (!api || (api->apiVersion >> 16) != OSF_LOCOMOTION_API_MAJOR) return nullptr;
    return api;
}
```

### Pattern 1 — Glide / Calm Fall / Custom Aerial Abilities (Control Leases)

Use a **Control Lease** whenever your plugin owns airborne movement or pose. Setting a short `ttlMs` heartbeat (e.g. `250 ms`) guarantees the lease auto-expires if an exit event is ever missed, and default options (`kOSFLeaseOpt_Default`) auto-clear on `SaveLoadEvent` / `TESLoadGameEvent`.

```cpp
// While Glide is active: yield movement + airborne pose (keeps grounded MM intact)
constexpr uint32_t kGlideFlags = kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose;

if (glideActive) {
    if (g_glideLease == OSF_LOCOMOTION_INVALID_HANDLE) {
        g_glideLease = api->AcquireLease("FlightFramework.Glide", kGlideFlags, 250, kOSFLeaseOpt_Default);
    } else {
        api->RefreshLease(g_glideLease, kGlideFlags, 250);
    }
} else if (g_glideLease != OSF_LOCOMOTION_INVALID_HANDLE) {
    api->ReleaseLease(g_glideLease);
    g_glideLease = OSF_LOCOMOTION_INVALID_HANDLE;
}
```

If an ability also plays a custom full-body animation (e.g., Blink 3P pull), combine `kOSFLease_YieldFullBodyPose` (triggers a smooth ~140 ms inertialized release) or `kOSFLease_YieldUpperBody` (keeps GASP legs moving underneath your upper-body anim with mathematically exact `C_Spine` + `C_Spine1` aim preservation).

### Pattern 2 — Momentum-Preserving Blink (`NotifyTeleportCarry`)

`SmoothMover` normally zeroes velocity when capsule displacement exceeds `2.0 m` in a single frame (fast-travel / cell-load guard). Right before or on the frame Blink teleports the player:

```cpp
// Suppresses SmoothMover's >2.0m teleport velocity wipe for 150ms and seeds exit XY velocity (m/s).
api->NotifyTeleportCarry(exitVelX, exitVelY, /*hasVelocity=*/1, /*durationMs=*/150);
```

If you only want to preserve whatever velocity `SmoothMover` already has without overriding it, pass `hasVelocity = 0` (or hold `kOSFLease_PreserveTeleportVel`).

### Pattern 3 — Breathing, Headtracking & Facial Behavior Graph

Systemic behavior plugins can read the shared per-frame **Blackboard**, claim `kOSFLease_YieldHeadNeck` across save/loads, and register into `kOSFPoseStage_PostLocomotion` so their chest/neck/head transforms layer deterministically **after** `OSF Locomotion` stamps the body and **before** Starfield composes `rig->world` (0-frame lag):

```cpp
// 1. Persist head/neck ownership across save loads (OSF Locomotion keeps torso lean alive,
//    disables its own head look-at, and stops overwriting C_Neck / C_Neck1 / C_Head).
auto headLease = api->AcquireLease(
    "OpenRigLogic.HeadTrack",
    kOSFLease_YieldHeadNeck,
    /*ttlMs=*/0,
    kOSFLeaseOpt_PersistAcrossLoads);

// 2. Register ordered pre-compose pose layers (lower priority runs earlier).
//    Example: Breathing additive at priority 10 -> Headtracking at priority 20.
auto breathLayer = api->RegisterPoseLayer(
    "OpenRigLogic.Breathing", kOSFPoseStage_PostLocomotion, 10, &OnBreathingPose, nullptr);
auto headLayer = api->RegisterPoseLayer(
    "OpenRigLogic.HeadTrack", kOSFPoseStage_PostLocomotion, 20, &OnHeadTrackPose, nullptr);
```

Inside a pose-layer callback:

```cpp
void __cdecl OnHeadTrackPose(const OSFPoseLayerContextV1* ctx, void*)
{
    const auto* bb = ctx->blackboard;
    if (!bb || (bb->flags & kOSFBB_FirstPerson)) return;

    // Cache rigIndex per (ctx->bgsModelNode, ctx->rigBoneCount) in production.
    const int32_t headIdx = g_api->FindBoneRigIndex(ctx->bgsModelNode, "C_Head");
    if (headIdx < 0 || headIdx >= ctx->rigBoneCount) return;

    // Modify 3x3 rotation in rigLocalTransforms[headIdx * 16 + 0..11] (preserve slot[15] scale!).
    float* slot = ctx->rigLocalTransforms + static_cast<size_t>(headIdx) * 16;
    ApplyHeadRotation3x3(slot, bb->cameraYawRad, bb->cameraPitchRad, bb->horizontalSpeedMps);

    // Mirror into NiAVObject::local so fallback BSFadeNode::Update paths stay pop-free.
    g_api->MirrorBoneLocalToNode(ctx->bgsModelNode, static_cast<uint16_t>(headIdx), /*copyTranslation=*/0);
}
```

And from any thread (e.g., facial morph update or OSF UI panel), read the latest blackboard snapshot without touching Starfield offsets:

```cpp
OSFLocomotionBlackboardV1 bb{};
bb.structSize = sizeof(OSFLocomotionBlackboardV1);
if (api->GetPlayerBlackboard(&bb)) {
    // bb.horizontalSpeedMps, bb.capsuleVel[0..2], bb.gait, bb.airbornePhase,
    // bb.gravityScaleG, bb.groundDistanceM, bb.cameraYawRad, bb.cameraPitchRad, ...
}
```

### Pattern 4 — MetaHuman / External Rig Consumer (`PreComposeFinal`)

Register in `kOSFPoseStage_PreComposeFinal` to read the **single unified final pose** after Starfield AnimGraph → `OSF Locomotion` → `PostLocomotion` (breathing / headtracking / overlays) have all settled, immediately before `BGSModelNode::Update` composes `rig->world`:

```cpp
auto consumer = api->RegisterPoseLayer(
    "OpenRigLogic.MetaHumanSink", kOSFPoseStage_PreComposeFinal, 0, &OnFinalPoseReady, nullptr);
```

---

## 3. Contract & Safety Rules

- **Coordinate convention:** Starfield right-handed Z-up (`+X` right, `+Y` forward, `+Z` up). Headings (`headingRad`, `cameraYawRad`) are clockwise from `+Y` (`forward = (sin H, cos H)`).
- **`rigLocalTransforms` layout:** Array of `rigBoneCount` 16-float `NiTransform` slots (`[0..11]` = 3×3 rotation rows padded to 4 floats each, `[12..14]` = local translation XYZ, `[15]` = uniform scale). Always preserve `slot[15]` so character scaling/morphs stay intact.
- **Stage execution order per frame (synchronous on player `BGSModelNode::Update`):**
  1. Starfield native AnimGraph base pose
  2. `OSF Locomotion` (`LocomotionDriver::PreComposeUpdate`)
  3. `kOSFPoseStage_PostLocomotion` callbacks (ascending `priority`, then registration order)
  4. `kOSFPoseStage_PreComposeFinal` callbacks (ascending `priority`, then registration order)
  5. Original `BGSModelNode::Update` composes `rig->world`
- **Re-entrancy & Locking:** All pose-layer callbacks run with internal bus mutexes unlocked—calling `GetPlayerBlackboard`, `RefreshLease`, or `FindBoneRigIndex` inside a callback is deadlock-free.
- **Pause frames:** Callbacks also run when `kOSFBBExt_Paused` is set in `blackboard->extFlags` (using the frozen pose/blackboard) so Photo Mode and pause overlays never flash back to vanilla.
- **Teardown:** Always call `UnregisterPoseLayer` before your DLL unloads (or if disabling a feature).
