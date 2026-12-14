# Character Bus v1.1

Use [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) to read player state, drive movement or edit the third-person pose. For the final local pose or composed world transforms, use [player compose callbacks](COMPOSE_API.md).

## Read player state

Add `include` to your include path. Resolve the API after SFSE startup and cache the returned table. This example requires v1.1 so it can use wall contact data and sphere sweeps.

```cpp
#include <Windows.h>
#include <cstddef>
#include "OSF/LocomotionAPI.h"

const OSFLocomotionAPIv1* FindLocomotion()
{
    auto mod = GetModuleHandleW(L"OSF Locomotion.dll");
    if (!mod) return nullptr;
    auto request = reinterpret_cast<OSF_RequestLocomotionAPI_t>(
        GetProcAddress(mod, "OSF_RequestLocomotionAPI"));
    if (!request) return nullptr;

    auto api = request(OSF_LOCOMOTION_API_VERSION_1_1);
    if (!api || (api->apiVersion >> 16) != OSF_LOCOMOTION_API_MAJOR ||
        api->apiVersion < OSF_LOCOMOTION_API_VERSION_1_1 ||
        api->structSize < offsetof(OSFLocomotionAPIv1, SweepWorldSpheres)
                          + sizeof(api->SweepWorldSpheres) ||
        !api->SweepWorldSpheres) return nullptr;
    return api;
}

bool ReadPlayer(const OSFLocomotionAPIv1* api, OSFLocomotionBlackboardV1& state)
{
    state = {};
    state.structSize = sizeof(state);
    return api && api->GetPlayerBlackboard(&state) && state.structSize >= sizeof(state);
}
```

The export checks only the major version. Check the returned version and table size before using a newer member. `GetPlayerBlackboard` returns false until the first player update after startup or a world reset. On success, `structSize` is the number of bytes copied.

- Positions use meters and velocities use m/s. Z points up. Heading increases clockwise from +Y in radians, so forward is `(sin H, cos H)`.
- `inputMoveX` and `inputMoveY` are camera-relative, from −1 to 1. Positive values mean right and forward. Check `inputFlags` for actions.
- Use `havokWallContact` and `havokWallNormal` for current contact. To check ahead, batch up to 32 requests with `CastWorldRays` or `SweepWorldSpheres`. Both ignore the player. Check each hit separately.

## Take control during an action

A **lease** asks Locomotion to yield specific controls. For example, call the following helper on each update while playing a full-body action. Keep a zero-initialized handle per action and write the pose only if the call succeeds.

```cpp
bool HoldPose(const OSFLocomotionAPIv1& api, OSFLocomotionLeaseHandle& handle)
{
    constexpr auto flags = kOSFLease_YieldFullBodyPose;
    if (handle && api.RefreshLease(handle, flags, 250)) return true;
    handle = api.AcquireLease("MyPlugin.Climb", flags, 250, kOSFLeaseOpt_Default);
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
| `kOSFPoseStage_PostLocomotion` (100) | After motion matching and foot IK, before Animation blends a scene. | Add breathing or head tracking. |
| `kOSFPoseStage_PreComposeFinal` (200) | After scene blending, root pinning and contact edits, before shared pre-compose callbacks. | Adjust extra joints against the final pose. |

Resolve joints with `FindBoneRigIndex` after a model change. Each `rigLocalTransforms` entry holds 16 floats. Rotation occupies slots 0–11 and translation 12–14. Preserve scale at 15. Check `hasActorRootWorld` before reading `actorRootWorld`.

## Events and cleanup

Use `RegisterGraphEventListener` with `kOSFGraphEvent_Notify` for incoming triggers or `kOSFGraphEvent_Sink` for events the graph emits. Pair `kOSFLease_SuppressVanillaFootsteps` with `EmitFootstep` when your animation supplies its own step timing.

Callbacks run synchronously. Avoid blocking, throwing or retaining pointers. Pose stages can repeat within a frame and while paused. On these passes Locomotion rechecks leases after stage 50 and only replays cached joints it still owns. Advance your clip once per simulation tick and skip paused passes (`extFlags & kOSFBBExt_Paused`).

`UnregisterPoseLayer` and `UnregisterGraphEventListener` prevent new calls, including later calls in the same dispatch. Outside a Bus callback they wait for active calls to finish. Release any locks your callback needs before unregistering.

Inside a Bus callback, removal returns immediately to allow self-removal. Keep the handle and call unregister again outside the callback before freeing the context or unloading the DLL.
