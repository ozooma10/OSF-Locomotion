# OSF Locomotion API v1

Use [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) to read player state, control movement and work with the third-person player pose. Use [pose stages](#choose-a-pose-stage) for ordered edits and [compose callbacks](#compose-callbacks) for the last local edits or the resulting world transforms.

## Read player state

Add `include` to your include path. Request the `OSFLocomotionAPIv1` table once after SFSE startup and cache it. The table contains every API function. If the DLL or export is missing or the table fails validation, the API is unavailable.

```cpp
#include <Windows.h>
#include "OSF/LocomotionAPI.h"

const OSFLocomotionAPIv1* FindLocomotion()
{
    auto mod = GetModuleHandleW(L"OSF Locomotion.dll");
    if (!mod) return nullptr;
    auto request = reinterpret_cast<OSF_RequestLocomotionAPI_t>(
        GetProcAddress(mod, "OSF_RequestLocomotionAPI"));
    if (!request) return nullptr;

    auto api = request(OSF_LOCOMOTION_API_VERSION_1);
    return OSF_IsLocomotionAPIv1(api) ? api : nullptr;
}

bool ReadPlayer(const OSFLocomotionAPIv1* api, OSFLocomotionBlackboardV1& state)
{
    state = {};
    state.structSize = sizeof(state);
    return api && api->GetPlayerBlackboard(&state);
}
```

The version is the integer `1`. Set `structSize` to the full size of each request or output structure. The API rejects mismatched sizes. `GetPlayerBlackboard` returns false until the first player update after startup or a world reset.

- Positions use meters and velocities use m/s. Z points up. Heading increases clockwise from +Y in radians, so forward is `(sin H, cos H)`. `visualHeadingRad` reports the live visual body facing after root-offset lag.
- `inputMoveX` and `inputMoveY` are camera-relative, from −1 to 1. Positive values mean right and forward. Check `inputFlags` for actions.
- Use `havokWallContact` and `havokWallNormal` for current contact. To check ahead, batch up to 32 requests with `CastWorldRays` or `SweepWorldSpheres`. Both ignore the player. Check each hit separately.

## Named surfaces

Use a surface modifier to change ground movement or activate a [conditional animation pack](ANIMATION_PACKS.md#conditional-animation-packs). A provider decides when a surface applies and computes its movement response. Locomotion applies the latest submitted values without additional smoothing. You can supply a name, movement scales or both. No movement drive or pose lease is needed.

```cpp
// One handle per active contribution. Call from a single owner with fresh samples.
void UpdateMud(const OSFLocomotionAPIv1* api, OSFSurfaceHandle& handle, bool deep)
{
    if (!api) return;
    if (!deep) {
        if (handle) api->ReleaseSurfaceModifier(handle);
        handle = 0;
        return;
    }

    OSFSurfaceModifierV1 mod{
        .structSize = sizeof(OSFSurfaceModifierV1),
        .ttlMs = 350,
        .priority = 10,
        .walkMultiplier = 0.80f,
        .jogMultiplier = 0.65f,
        .sprintMultiplier = 0.55f,
        .accelMultiplier = 0.70f,
        .turnMultiplier = 0.85f,
        .brakeMultiplier = 1.20f,
        .context = "DynamicMud.Deep"
    };
    if (!handle || !api->UpdateSurfaceModifier(handle, &mod))
        handle = api->SubmitSurfaceModifier("DynamicMud", &mod);
}
```

- Zero-initialize the request and set `structSize`. Inputs are copied synchronously. Use `speedMultiplier` alone for uniform drag. A zero gait multiplier inherits it. Other zero scales select 1. Positive gait, speed, acceleration and turn scales clamp to 0.30–1. Braking clamps to 1–3. Negative or nonfinite values reject the entire request.
- The mover uses gait endpoints for keyboard and analog movement. Combat and first-person native deltas interpolate speed scales between the reference gait speeds. Acceleration, turning and braking affect the third-person mover and its prediction. Native first-person movement receives only horizontal speed scaling. External movement drives keep ownership.
- Use an empty context for movement alone. Names have at least two nonempty dot-separated segments, up to 63 ASCII bytes total, with letters, digits, underscores and hyphens. Names ignore ASCII case. Use a provider prefix to avoid collisions. The pack tool accepts `surface.DynamicMud.Deep/` or a [manifest](../tools/pack/examples/named-surface.json) with `when.surface` set to `DynamicMud.Deep`.
- Up to 16 handles coexist. The smallest multiplier for each gait, acceleration and turning wins independently. The largest braking multiplier wins. The highest-priority nonempty context selects the animation condition. Ties favor the oldest live handle. An unknown context uses ordinary pack selection. Pack priority still determines each slot.
- A zero timeout selects 300 ms. Other timeouts clamp to 50–2,000 ms of steady time. An update replaces the whole request and renews the timeout. A rejected update leaves any unexpired request untouched. Zero on submission means refusal. Stop publishing stale samples, release on exit and reacquire from fresh data after expiry or a world reset.

## Cooperative look targets

Use a look target to steer the character's head, neck and upper torso through Locomotion's AimOffset (for example, an NPC gaze, point-of-interest or headtracking mod). No pose lease or rig hook is needed, and active look targets never block exclusive full-body actions.

```cpp
// Submit a world-space point (e.g. an NPC's head) from a game-thread scan or stage 50 callback.
void UpdateNpcGaze(const OSFLocomotionAPIv1* api, OSFLookTargetHandle& handle,
                   bool active, const float headWorld[3], float weight)
{
    if (!api) return;
    if (!active) {
        if (handle) api->ReleaseLookTarget(handle);
        handle = 0;
        return;
    }

    OSFLookTargetV1 target{
        .structSize = sizeof(OSFLookTargetV1),
        .mode = kOSFLookTarget_WorldPosition,
        .priority = 10,
        .ttlMs = 350,
        .weight = weight,
        .targetWorld = { headWorld[0], headWorld[1], headWorld[2] }
    };
    if (!handle || !api->UpdateLookTarget(handle, &target))
        handle = api->SubmitLookTarget("MyGazeMod", &target);
}
```

- Zero-initialize the request and set `structSize` and `mode`. Negative or nonfinite inputs reject the request. `weight` clamps to 0–1; zero keeps the handle alive without preempting lower-priority nonzero targets.
- `kOSFLookTarget_WorldPosition` re-projects `targetWorld` every animation frame against the live eye height and `visualHeadingRad`, fading smoothly over 0.25–0.45 m close range and 95°–130° behind the character so turning past a point never snaps. `kOSFLookTarget_WorldAngles` takes world `yawRad` (CW from +Y) and `pitchRad` (+up) with the same rear fade. `kOSFLookTarget_RelativeAngles` takes body-relative angles directly. Resolved angles clamp to ±90° yaw and −55° to +50° pitch and inherit AimOffset's cascaded Head → Chest lead-lag springs.
- Up to 16 handles coexist. The highest-priority nonzero weight wins; the oldest live handle breaks ties. A zero timeout selects 300 ms; other timeouts clamp to 50–2,000 ms of steady time. Updates replace the whole request and renew the timeout. A rejected update leaves any unexpired handle untouched. Expiry and world reset invalidate handles.
- Locomotion automatically yields cooperative look targets during weapon-drawn/combat play, scenes, the scanner, AnimObjects, power casts, or active full-body, upper-body, or head/neck leases, and glides smoothly back to camera look on release or expiry. Use `CastWorldRays` for line-of-sight checks. For direct bone writes outside holstered AimOffset, pair `kOSFLease_YieldHeadNeck` with a `kOSFPoseStage_PostLocomotion` or `kOSFPoseStage_PreComposeFinal` pose layer instead.

## Exclusive full-body actions

Use one action token for the player's full-body pose, optional movement drive and blend settings. Other plugins can still observe the player and run pose callbacks. Every writer must respect ownership. The API cannot prevent a plugin from directly writing to a rig.

| Priority constant after `kOSFActionPriority_` | Value | Example |
| --- | ---: | --- |
| Ambient | 50 | Idle gesture |
| Traversal | 100 | Parkour vault or climb |
| Evasion | 200 | Player dodge |
| Reaction | 300 | Forced stagger |
| Scripted | 400 | Scripted full-body sequence |

Only these five values are valid. A different owner with higher priority replaces the current action. Equal priority keeps the incumbent. One owner cannot start a second action before ending the first. A blocking scene takes precedence over every tier. A world reset ends the action and blocks acquisition until the next fresh, unblocked player update.

1. Call `RegisterActionOwner` once with a diagnostic name, interruption callback and stable context. Keep this registration across loads. Store the returned owner handle separately from the token for each maneuver.
2. At stage 50, fill `OSFActionRequestV1` including `structSize`, priority, timeout and both blend times. Pass an optional sized `OSFMovementDriveV1` to `AcquireAction`. The action supplies its priority and timeout. The full-body pose flag is implicit. Optional flags suppress vanilla steps or take over native mantling. A zero token means refusal. Skip the pose, movement and audio for that action.
3. Call `UpdateAction` with the token, a timeout of 16–2,000 ms and the next drive. A null drive drops the previous movement command while retaining pose ownership. Use this during pause. Recheck `GetActionPriority(token)` before a pose write, including cached replays. A zero result or failed update means stop. Require a new trigger before requesting another action. Passing zero as the token queries the current priority globally.
4. Call `ReleaseAction(token, 1)` on completion. Only this path applies the exit blend hint and honors `kOSFMoveDrive_SeedExitVelocity`. Cancel with `ReleaseAction(token, 0)` on a stall, failed animation sample or voluntary yield. Retired tokens cannot update or release their replacements.
5. Call `UnregisterActionOwner` before unloading. It cancels any outstanding action. Follow the same drain rules as pose callbacks below.

### Interruptions

Locomotion removes the old pose flags, drive and blend hints together. It sends the former owner one notification for preemption, timeout, world reset or a blocking scene. Locomotion detects expiry the next time it checks the action. Voluntary release and unregister are silent. Unregistering can suppress a pending delivery.

Callbacks run outside the internal lock on the thread observing the change, possibly inside a call your plugin made. A notification includes the retired token, reason, old priority and preempting priority (zero for other reasons). Use a token check so a delayed event cannot cancel a newer action. Avoid engine calls and locks in this callback. Clear local playback and IK state in your next pose update.

```cpp
#include <atomic>

void __cdecl Interrupted(const OSFActionInterruptedV1* event, void* data) noexcept
{
    if (!event || event->structSize < sizeof(*event) || !data) return;
    auto lost = event->action;
    static_cast<std::atomic<OSFActionHandle>*>(data)->compare_exchange_strong(lost, 0);
}
```

Pass the address of a long-lived atomic token to `RegisterActionOwner` for this example. Recheck ownership after storing a new token because a competing request can win before `AcquireAction` returns.

### Cooperative leases and independent drives

Existing independent drives and leases covered by `OSF_ACTION_CONFLICTING_LEASES` block exclusive acquisition. These cover movement and any pose region. While an action is active, the API rejects conflicting leases, lease changes and independent drives, and ignores standalone blend hints.

A **lease** asks Locomotion to yield specific controls. For example, call the following helper on each update while providing head tracking. Start with a zero handle and write the pose only if the call succeeds.

```cpp
bool HoldHead(const OSFLocomotionAPIv1& api, OSFLocomotionLeaseHandle& handle)
{
    constexpr auto flags = kOSFLease_YieldHeadNeck;
    if (handle && api.RefreshLease(handle, flags, 250)) return true;
    handle = api.AcquireLease("MyPlugin.Look", flags, 250, kOSFLeaseOpt_Default);
    return handle != 0;
}
```

Call `api.ReleaseLease(handle)` and clear the handle on completion or cancellation. The 250 ms timeout covers missed cleanup. A zero timeout requires manual release. Leases combine by bitwise OR, so other plugins can still hold the same flag. Use `SetPoseHandoffBlend` to adjust entry and exit times in seconds. Zero cuts immediately.

A **movement drive** supplies velocity or heading through Locomotion. Use `kOSFLease_YieldMovement` only if your plugin moves the player independently.

1. Set `OSFMovementDriveV1::structSize`, the override flags, world velocity or heading, priority and `ttlMs`. Call `SubmitMovementDrive` and check for a nonzero handle.
2. Refresh with `UpdateMovementDrive` before expiry. Timeouts range from 16 to 2,000 ms. Zero selects 100 ms. Highest priority wins, then most recent update.
3. Call `ReleaseMovementDrive` on exit. Set `kOSFMoveDrive_SeedExitVelocity` to carry momentum. For a teleport, use `NotifyTeleportCarry` instead.

A world reset clears drives, blend hints, teleport carry and default leases. Only leases with `kOSFLeaseOpt_PersistAcrossLoads` survive. Pose and event registrations remain active.

## Choose a pose stage

Call `RegisterPoseLayer` with a stage and priority. Lower priorities run first within a stage. Ties follow registration order.

| Stage | When it runs | Typical use |
| --- | --- | --- |
| `kOSFPoseStage_ActionOverride` (50) | After Starfield's base pose, before Locomotion. The driver reads the lease mask again after this stage. | Read live input from `ctx->blackboard`, acquire a lease and apply an action in the same update. Driver outputs still reflect the previous update. |
| `kOSFPoseStage_PostLocomotion` (100) | After motion matching and foot IK, before scene blending. | Add breathing or head tracking. |
| `kOSFPoseStage_PreComposeFinal` (200) | After scene blending, root pinning and contact edits, before pre-compose callbacks. | Adjust extra joints against the final pose. |

Resolve joints with `FindBoneRigIndex` after a model change. Each `rigLocalTransforms` entry holds 16 floats. Rotation occupies slots 0–11 and translation 12–14. Preserve scale at 15. Check `hasActorRootWorld` before reading `actorRootWorld`.

## Compose callbacks

Starfield combines each bone's local transform with its parents' transforms to calculate its position and orientation in the world. This is **composition**. All three pose stages run before it. Use `RegisterComposeCallbacks` on the same API table when you need the pose immediately before or after this calculation.

For example, a footprint mod can read gait and resolve ankle and toe indices at stage 200. In post-compose it copies the world positions of those bones. The ankle locates the print and the direction from ankle to toe orients it.

```cpp
void __cdecl ReadPose(const OSFPostComposeV1* pose, void*) noexcept
{
    if (!pose->world || !pose->boneCount) return;
    // Copy the transforms you need before returning.
}

bool Subscribe(const OSFLocomotionAPIv1* api)
{
    return api && api->RegisterComposeCallbacks(nullptr, ReadPose, nullptr);
}
```

Register once after SFSE finishes dispatching `kPostPostDataLoad`. Supply either callback or both, followed by your user data. An early attempt may fail during startup. If registration still returns zero after startup, skip this feature.

- **Pre-compose** runs after stage 200. Write only joints you own in `OSFPreComposeV1::locals`. The `root` and `parents` pointers can be null.
- **Post-compose** runs immediately after the model update, before contact cleanup. Both `locals` and `world` are read-only. Skip missing `world` data. If the rig or local buffer changed during the update, both views are null and `boneCount` is zero. Resolve joint indices again on the new model.

Both buffers use the same 16-float layout as pose layers. Each phase runs in registration order and shares a `composeId` with its matching phase. The third-person player model can update several times per frame, including during vanilla playback. NPCs and the separate first-person skeleton are outside these callbacks.

**Compose registrations last until the game exits.** Keep callback code and user data alive for that entire time. There is no unregister function. The registry holds 32 entries. Registering the same callbacks and user data again succeeds without duplication. Callbacks run synchronously on engine jobs. Never block, throw, re-enter the engine or retain pose pointers.

## Events and cleanup

Use `RegisterGraphEventListener` with `kOSFGraphEvent_Notify` for incoming triggers or `kOSFGraphEvent_Sink` for events the graph emits. Pair `kOSFLease_SuppressVanillaFootsteps` with `EmitFootstep` when your animation supplies its own step timing.

Callbacks run synchronously. Avoid blocking, throwing or retaining pointers. Pose stages can repeat within a frame and while paused. On these passes Locomotion rechecks leases after stage 50 and only replays cached joints it still owns. Advance your clip once per simulation tick and skip paused passes (`extFlags & kOSFBBExt_Paused`).

`UnregisterPoseLayer`, `UnregisterGraphEventListener` and `UnregisterActionOwner` prevent new calls, including later calls in the same dispatch. Outside an API callback, they wait for active calls to finish. Release any locks your callback needs before unregistering.

Inside an API callback, removal returns immediately to allow self-removal. Keep the handle and call unregister again outside the callback before freeing the context or unloading the DLL.
