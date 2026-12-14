# OSF Locomotion — Character Bus v1.1 Integration Spec (Parkour, Aerial, Camera & Rig Extensions)

**Target Runtime:** Starfield `1.16.244.0` (SFSE)  
**Public Single-Header C-ABI:** [include/OSF/LocomotionAPI.h](../include/OSF/LocomotionAPI.h) (zero link dependency, zero CommonLibSF headers required)  
**Exported Symbol:** `OSF_RequestLocomotionAPI` from `OSF Locomotion.dll`

---

## 1. Architecture Overview

OSF Locomotion exposes movement, pose and graph services to companion plugins.
It installs its own `BGSModelNode::Update` hook when running alone. With a compatible
OSF Animation, it joins Animation's hook. The [player compose API](COMPOSE_API.md)
is available through either DLL for clients that also need the composed world pose.

1. **Shared Per-Frame Blackboard (`OSFLocomotionBlackboardV1`):** Authoritative velocity, heading, camera yaw/pitch, live `ControlMap` inputs (`inputMoveX/Y`, `inputFlags`), gravity, ground clearance, walkable ground normal, slope grade, `SpeedMult` scale, gait, airborne/landing phase, state flags (`flags`, `extFlags`, `extFlags2` incl. `PowerCasting`, `FurnitureExit`, `PairedAnim`, `WeaponLowered`), and v1.1 Havok wall-contact telemetry (`havokWallContact`, `havokCapsuleRadiusM`, `havokWallNormal`).
2. **Bitmask Control Leases (`AcquireLease` / `RefreshLease` / `ReleaseLease`):** TTL-guarded, load-scoped ownership handoffs (`YieldMovement`, `YieldFullBodyPose`, `YieldAirbornePose`, `YieldUpperBody`, `YieldHeadNeck`, `PreserveTeleportVel`, `SuppressVanillaFootsteps`, and v1.1 `TakeOverVanillaMantle`).
3. **Hook-Free External Movement Drive (`SubmitMovementDrive` / `UpdateMovementDrive` / `ReleaseMovementDrive`):** Prioritized, TTL-guarded 3D velocity & heading drives routed straight through Havok `ApplyMovement`/`ArbiterSetDelta`/`bhkCharacterController::Move` (preserves full world collision, keeps Havok in `InAir` and suppresses native `JumpHandler`/Jetpack across full 3D `OverrideZ` arcs, and carries exit velocity straight back into `SmoothMover`).
4. **3-Stage Ordered Pre-Compose Pose Pipeline + Two-Way Dead Blending:**
   - `kOSFPoseStage_ActionOverride` (`50`) — Full-body Parkour / Traversal / Dodge overrides (automatic Locomotion → Action and Action → Locomotion Dead Blending + exact foot-phase matching on return).
   - `kOSFPoseStage_PostLocomotion` (`100`) — Breathing, headtracking, procedural recoil, upper-body overlays (layers cleanly over both Locomotion and Parkour).
   - `kOSFPoseStage_PreComposeFinal` (`200`) — MetaHuman / external rig consumers & final observers.
5. **Batch World Raycasts & Native Havok Sphere Sweeps (`CastWorldRays`, v1.1 `SweepWorldSpheres`):** Up to 32 player-ignoring Havok world rays or `hknpWorld::castShape` sphere sweeps per call (with vanilla `TryStartMantle`'s static/keyframed filter `kOSFSweep_StaticOrKeyframedOnly`; `bhkWorld*` resolved once per batch and safe inside `BGSModelNode::Update` worker threads).
6. **Shared AnimGraph Event Bus & Native Audio (`RegisterGraphEventListener`, `EmitFootstep`, `NotifyPlayerAnimGraph`):** Subscribe to `NotifyAnimationGraphImpl` and `BSAnimationGraphEvent` tags, emit material-aware footsteps/jumps/landings (while suppressing native footsteps via `kOSFLease_SuppressVanillaFootsteps`), and trigger native graph tags without re-hooking player sinks.

---

## 2. Runtime Discovery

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
    const auto* api = req(OSF_LOCOMOTION_API_VERSION_1_1);
    if (!api || (api->apiVersion >> 16) != OSF_LOCOMOTION_API_MAJOR) return nullptr;
    return api;
}
```

> **v1.1 Feature Guard:** `OSF_RequestLocomotionAPI` returns the v1.1 table for any v1.x request. Before calling `SweepWorldSpheres`, guard on `api->structSize >= offsetof(OSFLocomotionAPIv1, SweepWorldSpheres) + sizeof(api->SweepWorldSpheres) && api->SweepWorldSpheres != nullptr`. Similarly, v1.1 blackboard tail fields (`havokWallContact`, `havokCapsuleRadiusM`, `havokWallNormal`) are populated automatically when `bb.structSize == sizeof(OSFLocomotionBlackboardV1)`.

---

## 3. Building `OSF Parkour` on Top (Zero Engine Hooks)

A full Parkour plugin (vaults, dynamic mantles, ledge climbs, wall-runs, power slides, landing rolls) needs **zero** Starfield hooks of its own:

### Step A — Register in `kOSFPoseStage_ActionOverride` & Subscribe to AnimGraph Events

```cpp
auto g_poseLayer = api->RegisterPoseLayer(
    "OSFParkour.Pose", kOSFPoseStage_ActionOverride, 0, &OnParkourPreCompose, nullptr);
auto g_graphEvents = api->RegisterGraphEventListener(
    "OSFParkour.Events", kOSFGraphEvent_All, &OnPlayerGraphEvent, nullptr);
// Optional persistent takeover of Starfield's native TryStartMantle so one traversal system owns mantling:
auto g_mantleTakeover = api->AcquireLease(
    "OSFParkour.Mantle", kOSFLease_TakeOverVanillaMantle, 0u, kOSFLeaseOpt_PersistAcrossLoads);
```

### Step B — Batch Obstacle / Ledge / Wall-Run Probes (`CastWorldRays` & v1.1 `SweepWorldSpheres`)

Inside `OnParkourPreCompose` (or a throttled detector), cast rays (`CastWorldRays`) or 3D Havok capsule-radius sphere sweeps (`SweepWorldSpheres`, v1.1) in a single batch call (no CommonLibSF or `bhkWorld` offsets needed). Use `kOSFSweep_StaticOrKeyframedOnly` to ignore loose clutter props, and read `bb->havokWallContact` / `bb->havokWallNormal` / `bb->havokCapsuleRadiusM` directly from the blackboard:

```cpp
const float fwdX = sinf(bb->headingRad);
const float fwdY = cosf(bb->headingRad);

OSFWorldRayRequestV1 reqs[3]{};
// 1. Forward chest ray (detect vaultable obstacle or wall face; accept vertical walls with minNormalZ = -1)
reqs[0] = { { bb->capsulePos[0], bb->capsulePos[1], bb->capsulePos[2] + 0.90f },
            { bb->capsulePos[0] + fwdX * 1.15f, bb->capsulePos[1] + fwdY * 1.15f, bb->capsulePos[2] + 0.90f },
            kOSFRay_None, -1.0f };
// 2. Forward head ray (verify top clearance above obstacle)
reqs[1] = { { bb->capsulePos[0], bb->capsulePos[1], bb->capsulePos[2] + 1.65f },
            { bb->capsulePos[0] + fwdX * 1.25f, bb->capsulePos[1] + fwdY * 1.25f, bb->capsulePos[2] + 1.65f },
            kOSFRay_None, -1.0f };
// 3. Downward ledge-top ray (8-point stair/ledge fallback + walkable filter minNormalZ = 0.45)
reqs[2] = { { bb->capsulePos[0] + fwdX * 0.90f, bb->capsulePos[1] + fwdY * 0.90f, bb->capsulePos[2] + 1.65f },
            { bb->capsulePos[0] + fwdX * 0.90f, bb->capsulePos[1] + fwdY * 0.90f, bb->capsulePos[2] + 0.35f },
            kOSFRay_AllowMultiRay, 0.45f };

OSFWorldRayHitV1 hits[3]{};
api->CastWorldRays(reqs, hits, 3);
const bool canVault = hits[0].hit && !hits[1].hit && hits[2].hit;
```

### Step C — Enter Maneuver With 0-Frame Latency & Two-Way Dead Blending

Because `TelemetryObserver` refreshes `ActiveLeaseMask()` immediately after `kOSFPoseStage_ActionOverride` returns, acquiring `kOSFLease_YieldFullBodyPose`, configuring blend durations, submitting a movement drive, and writing Frame 0 of your Parkour clip all take effect on the **same frame**:

```cpp
// Entering a Vault / Slide / Climb / Roll inside OnParkourPreCompose:
api->SetPoseHandoffBlend(/*entryBlendSec=*/0.09f, /*exitBlendSec=*/0.18f, /*ttlMs=*/3000u);
g_parkourLease = api->AcquireLease(
    "OSFParkour.Vault",
    kOSFLease_YieldFullBodyPose | kOSFLease_SuppressVanillaFootsteps,
    /*ttlMs=*/250u,
    kOSFLeaseOpt_Default);

OSFMovementDriveV1 drive{};
drive.structSize = sizeof(OSFMovementDriveV1);
drive.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
              kOSFMoveDrive_TargetHeading | kOSFMoveDrive_SeedExitVelocity;
drive.priority = 100;
drive.ttlMs = 150u;
drive.velWorld[0] = fwdX * vaultSpeedXY;
drive.velWorld[1] = fwdY * vaultSpeedXY;
drive.velWorld[2] = vaultVelZ;
drive.targetHeadingRad = vaultHeadingRad;
drive.maxYawRateRadS = 14.0f;
g_parkourDrive = api->SubmitMovementDrive("OSFParkour.Vault", &drive);

// Write your sampled vault pose directly into ctx->rigLocalTransforms (using GetBoneName /
// GetBoneParentIndex / ctx->actorRootWorld for optional ledge Hand-IK, and MirrorBoneLocalToNode).
StampParkourClipIntoRig(ctx);
api->EmitFootstep(kOSFFootstep_JumpUp); // native surface-material vault push-off audio
```

**What `OSF Locomotion` does automatically for you:**
- **Entry (Locomotion → Parkour):** `LocomotionDriver` captures your Stage 50 Frame 0 pose and runs its Dead-Blending inertializer from GASP Sprint straight into your Vault/Slide clip over `entryBlendSec` (`0.09s`, or `0.0f` for instant cut).
- **During Maneuver:** `DirectionalController` routes your 3D velocity & heading through Starfield's native Havok capsule collision (works even if the user disabled 360° or Combat Locomotion, and in 1P or 3P). `PostLocomotion` layers (breathing/headtracking) and `PreComposeFinal` (MetaHuman) continue layering cleanly on top of your Parkour pose.
- **Exit (Parkour → Locomotion):** On the frame you call `ReleaseLease(g_parkourLease)` and `ReleaseMovementDrive(g_parkourDrive)`:
  1. `SmoothMover` is automatically seeded with your drive's final XY velocity (`kOSFMoveDrive_SeedExitVelocity`) so landing out of a Vault, Slide, or Roll flows straight into Sprint/Run with zero speed drop.
  2. `LocomotionDriver` feeds your **cached final Parkour foot positions & velocities** (in `.mmdb` space) into `MotionMatcher::Search` so it picks the exact matching landing foot phase.
  3. `LocomotionDriver` dead-blends from **your final Parkour pose** (never Starfield's stale vanilla pose!) straight into the matched GASP clip over `exitBlendSec` (`0.18s`).

### Step D — Safe Gameplay Yield Checks for Parkour Triggers

Before triggering any Parkour maneuver, check the Blackboard's built-in yield bits:

```cpp
const bool blocked =
    (bb->flags & (kOSFBB_ZeroG | kOSFBB_Swimming | kOSFBB_Mantling)) != 0u ||
    (bb->extFlags & (kOSFBBExt_SittingOrSleep | kOSFBBExt_Paused | kOSFBBExt_OSFSceneActive | kOSFBBExt_GravDashing)) != 0u ||
    (bb->extFlags2 & (kOSFBBExt2_ClimbingLadder | kOSFBBExt2_Staggered | kOSFBBExt2_BleedingOut | kOSFBBExt2_BoostPackActive)) != 0u;
```

---

## 4. Sibling Integration Patterns (Aerial, Camera, Facial & MetaHuman)

### Pattern 1 — Glide / Aerial Abilities (Control Leases + Passive Compat)

When `OSF Locomotion.dll` and `Aerial Movement Framework` (`GravDashMomentumFix.dll`) are co-installed, `GravDashStart_Short/Medium/Long` and `ORLFlightGlideOn/Off` already yield automatically and `SmoothMover` carries landing velocities up to `±28 m/s`. For explicit interop:

```cpp
constexpr uint32_t kGlideFlags = kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose;
if (glideActive) {
    if (g_glideLease == OSF_LOCOMOTION_INVALID_HANDLE)
        g_glideLease = api->AcquireLease("FlightFramework.Glide", kGlideFlags, 250, kOSFLeaseOpt_Default);
    else
        api->RefreshLease(g_glideLease, kGlideFlags, 250);
} else if (g_glideLease != OSF_LOCOMOTION_INVALID_HANDLE) {
    api->ReleaseLease(g_glideLease);
    g_glideLease = OSF_LOCOMOTION_INVALID_HANDLE;
}
```

### Pattern 2 — Momentum-Preserving Blink (`NotifyTeleportCarry`)

```cpp
// Suppresses SmoothMover's >2.0m teleport velocity wipe for 150ms and seeds exit XY velocity (m/s).
api->NotifyTeleportCarry(exitVelX, exitVelY, /*hasVelocity=*/1, /*durationMs=*/150);
```

### Pattern 3 — Third-Person Camera Mods (Read-Only Blackboard)

Read `simDtSec`, `capsulePos`, `capsuleVel`, `horizontalSpeedMps`, `gait`, `airbornePhase`, `landingImpactSpeedMps`, `externalMoveDriveActive`, and `extFlags2` (`BoostPackActive`, `TeleportCarryActive`, `HeavyLanding`, `ScannerOpen`, `JustTouchedDown`, `ExternalPoseActive`) via `GetPlayerBlackboard` with zero Starfield offsets.

### Pattern 4 — Breathing, Headtracking & MetaHuman Rig Consumers

Register persistent `kOSFLease_YieldHeadNeck` (`kOSFLeaseOpt_PersistAcrossLoads`), layer breathing/headtracking in `kOSFPoseStage_PostLocomotion` (`100`), and attach final rig consumers (MetaHuman IK retargeters) in `kOSFPoseStage_PreComposeFinal` (`200`). They automatically compose cleanly over both `OSF Locomotion` and `OSF Parkour`.

---

## 5. Contract & Safety Rules

- **Coordinate convention:** Starfield right-handed Z-up (`+X` right, `+Y` forward, `+Z` up). Headings (`headingRad`, `cameraYawRad`, `targetHeadingRad`) are clockwise from `+Y` (`forward = (sin H, cos H)`). Positive `yawRateRadS` rotates clockwise.
- **`rigLocalTransforms` & `actorRootWorld` layout:** 16-float `NiTransform` slots (`[0..11]` = 3×3 rotation rows padded to 4 floats each, `[12..14]` = translation XYZ, `[15]` = uniform scale). Always preserve `slot[15]` so character scaling/morphs stay intact.
- **Stage order for each player model update with the shared hook**
  1. Starfield native AnimGraph base pose
  2. `kOSFPoseStage_ActionOverride` (`50`) callbacks (ascending `priority`, then registration order) → `ActiveLeaseMask()` refreshed immediately
  3. `OSF Locomotion` (`LocomotionDriver::PreComposeUpdate`)
  4. `kOSFPoseStage_PostLocomotion` (`100`) callbacks (ascending `priority`, then registration order)
  5. Animation scene blending, root pinning and contact adjustments when applicable
  6. `kOSFPoseStage_PreComposeFinal` (`200`) callbacks (ascending `priority`, then registration order)
  7. Shared pre-compose callbacks
  8. Original `BGSModelNode::Update` composes `rig->world`
  9. Shared post-compose callbacks, then Animation contact cleanup
- **Re-entrancy & Locking:** All pose-layer and graph-event callbacks execute with internal bus mutexes unlocked — calling `GetPlayerBlackboard`, `AcquireLease`, `SubmitMovementDrive`, `CastWorldRays`, `FindBoneRigIndex`, or `EmitFootstep` inside callbacks is deadlock-free.
- **Safety expiry & save/load resets:** Movement drives enforce a mandatory heartbeat TTL (`[16, 2000] ms`) and auto-clear alongside transient leases, handoff blend hints, and teleport carry on `SaveLoadEvent` / `TESLoadGameEvent`.
- **Pause / Photo Mode frames:** All 3 pose stages execute on pause frames (`kOSFBBExt_Paused` set) so frozen Parkour, Locomotion, and headtracking poses never snap back to vanilla in Photo Mode.
- **Teardown:** Always call `UnregisterPoseLayer` and `UnregisterGraphEventListener` before your DLL unloads.
