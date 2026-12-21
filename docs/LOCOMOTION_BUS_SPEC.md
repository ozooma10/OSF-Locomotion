# OSF Locomotion API v1

## Overview

The OSF Locomotion API gives SFSE plugins a shared way to read and control player movement and third-person animation. Locomotion coordinates requests when several plugins affect the player at once.

- **Observe the player.** Read a snapshot of speed, input and ground contact, or listen for animation events.
- **Influence movement or gaze.** Tell Locomotion how much to slow the player in mud or where to look. Locomotion handles the animation.
- **Supply your own animation.** A *lease* asks Locomotion to leave part of the body, such as the head and neck, to your plugin. For a vault, an *exclusive action* lets your plugin control the whole pose and movement together.

The [advanced API guide](LOCOMOTION_API_ADVANCED.md) explains how plugins share control, when callbacks run and what happens if another mod interrupts an action.

## Pick a task

[Connect once](#connect-once), then choose an example below. For animation swaps without code, see [animation packs](ANIMATION_PACKS.md).

| I want to… | Use |
| --- | --- |
| Detect a sprint or a wall ahead | [Player state and probes](#read-player-state) |
| Slow the player in mud and change their walk | [Named surfaces](#named-surfaces) |
| Make the player glance at an NPC | [Look targets](#cooperative-look-targets) |
| Turn toward a door or keep speed through a teleport | [Movement controls](#control-movement) |
| Play a vault that a dodge can interrupt | [Full-body actions](#exclusive-full-body-actions) |
| Animate just the head | [Pose layers and leases](#choose-a-pose-stage) |
| Place footprints | [Compose callbacks](#compose-callbacks) |
| Sync footsteps to my clip | [Graph events and footsteps](#events-and-cleanup) |

## Connect once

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
```

If `auto api = FindLocomotion()` succeeds, pass `*api` to the C++20 examples below. Zero-initialize each structure and set `structSize` where [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) requires it.

## Read player state

**Is the player sprinting?** Check the latest [player snapshot](LOCOMOTION_API_ADVANCED.md#snapshots-and-input) (the *blackboard*).

```cpp
bool IsSprinting(const OSFLocomotionAPIv1& api)
{
    OSFLocomotionBlackboardV1 state{ .structSize = sizeof(state) };
    if (!api.GetPlayerBlackboard(&state)) return false;
    return (state.flags & kOSFBB_Sprinting) != 0;
}
```

Until the first update after startup or a world reset, `GetPlayerBlackboard` returns `false`.

| To check… | Read |
| --- | --- |
| Sprint button held | `state.inputFlags & kOSFInput_SprintHeld` |
| Movement input relative to the camera | `inputMoveX` (+right) and `inputMoveY` (+forward), each from −1 to 1 |
| Current speed | `horizontalSpeedMps` in m/s |
| Body facing after animation lag | `visualHeadingRad` in radians, clockwise from +Y |
| Current wall contact | `havokWallContact`, then `havokWallNormal` |

<details>
<summary>Check for an obstacle one meter ahead</summary>

Cast a horizontal ray in the direction the body faces, 1.2 m above the capsule position. World coordinates use meters with +Z up.

```cpp
#include <cmath>

bool ObstacleAhead(const OSFLocomotionAPIv1& api, const OSFLocomotionBlackboardV1& state)
{
    const auto& p = state.capsulePos;
    const float h = state.visualHeadingRad;
    const float z = p[2] + 1.2f;
    OSFWorldRayRequestV1 ray{
        .startWorld = { p[0], p[1], z },
        .endWorld = { p[0] + std::sin(h), p[1] + std::cos(h), z },
        .minNormalZ = -1.0f
    };
    OSFWorldRayHitV1 hit{};
    api.CastWorldRays(&ray, &hit, 1);
    return hit.hit != 0;
}
```

A miss only describes that line. Use `SweepWorldSpheres` to [check clearance for a vault](LOCOMOTION_API_ADVANCED.md#terrain-probes). Both calls ignore the player and accept up to 32 probes. Check each result's `hit` flag.

</details>

## Named surfaces

**Slow the player to 65% speed in mud.** Start with `OSFSurfaceHandle handle = 0` and keep it between calls. Call `UpdateMud` on each terrain check, passing `false` on dry ground. Refresh within 350 ms or the effect expires.

```cpp
void UpdateMud(const OSFLocomotionAPIv1& api, OSFSurfaceHandle& handle, bool inMud)
{
    if (!inMud) {
        if (handle) api.ReleaseSurfaceModifier(handle);
        handle = 0;
        return;
    }

    OSFSurfaceModifierV1 mud{
        .structSize = sizeof(mud),
        .ttlMs = 350,
        .speedMultiplier = 0.65f,
        .context = "DynamicMud.Deep"
    };
    if (!handle || !api.UpdateSurfaceModifier(handle, &mud))
        handle = api.SubmitSurfaceModifier("DynamicMud", &mud);
}
```

For a heavier walk, add `surface.DynamicMud.Deep/walk.forward.glb` to your [animation pack](ANIMATION_PACKS.md#conditional-animation-packs) or use the [example manifest](../tools/pack/examples/named-surface.json). Omit `speedMultiplier` for animation alone or `context` for slowdown alone.

See [how surface names and movement scales combine](LOCOMOTION_API_ADVANCED.md#surfaces) when several mods affect the player.

## Cooperative look targets

**Glance at an NPC for half a second.** Pass their head position in world meters once. Locomotion turns the head, neck and upper torso, then eases back to the camera direction.

```cpp
OSFLookTargetHandle GlanceAt(const OSFLocomotionAPIv1& api, const float head[3])
{
    OSFLookTargetV1 look{
        .structSize = sizeof(look),
        .mode = kOSFLookTarget_WorldPosition,
        .ttlMs = 500,
        .weight = 1.0f,
        .targetWorld = { head[0], head[1], head[2] }
    };
    return api.SubmitLookTarget("MyGazeMod", &look);
}
```

To follow a speaker, refresh their position with `UpdateLookTarget(handle, &look)` before expiry. Stop early with `ReleaseLookTarget(handle)`.

Gaze never blocks an action. It yields to drawn weapons, combat, scenes, scanning, AnimObjects, power casts and full-body, upper-body or head/neck leases.

See [how Locomotion chooses a look target](LOCOMOTION_API_ADVANCED.md#look-targets) and [when handles expire](LOCOMOTION_API_ADVANCED.md#handles-and-timeouts).

## Control movement

**Turn toward a doorway.** A [movement drive](LOCOMOTION_API_ADVANCED.md#movement-drives) with only the heading flag leaves speed under player control.

```cpp
OSFMovementDriveHandle TurnToward(const OSFLocomotionAPIv1& api, float yawRad)
{
    OSFMovementDriveV1 drive{
        .structSize = sizeof(drive),
        .flags = kOSFMoveDrive_TargetHeading,
        .ttlMs = 250,
        .targetHeadingRad = yawRad,
        .maxYawRateRadS = 2.0f
    };
    return api.SubmitMovementDrive("AutoTurn", &drive);
}
```

If the handle is nonzero, refresh with `UpdateMovementDrive` before the 250 ms timeout. Call `ReleaseMovementDrive` when the player faces the door.

**Teleport without losing momentum.** Call `api.NotifyTeleportCarry(vx, vy, 1, 150)` once to preserve horizontal velocity (m/s) for 150 ms.

## Exclusive full-body actions

**Let a dodge interrupt a vault.** Register the vault and dodge separately with `RegisterActionOwner`. A dodge at `kOSFActionPriority_Evasion` can take over the pose and optional drive from a vault at `kOSFActionPriority_Traversal`. Your plugin supplies the animation.

1. **Start** at [stage 50](#choose-a-pose-stage) with `AcquireAction`. A zero token means skip the vault, including movement and sound.
2. **Refresh** with `UpdateAction(token, 250, &drive)`. Pass `nullptr` to clear movement while paused.
3. **Check ownership** before every pose write or replay. Copy the token to `id` and test `id && api.GetActionPriority(id)`. Passing zero queries any owner. If the check or update fails, stop until a new trigger.
4. **Finish** with `ReleaseAction(token, 1)` or cancel with `ReleaseAction(token, 0)`. Only completion applies the exit blend and optional `kOSFMoveDrive_SeedExitVelocity`.

<details>
<summary>Example request and interruption callback</summary>

Create a long-lived `Token token{0}`. Call `api.RegisterActionOwner("Vault", Interrupted, &token)` once. Keep the returned owner across loads. Pass `StartVault` a valid owner and either a sized drive or `nullptr` for pose alone. The drive inherits the action priority and timeout (16–2,000 ms).

```cpp
#include <atomic>

using Token = std::atomic<OSFActionHandle>;

void __cdecl Interrupted(const OSFActionInterruptedV1* event, void* data) noexcept
{
    auto lost = event->action;
    static_cast<Token*>(data)->compare_exchange_strong(lost, 0);
}

bool StartVault(const OSFLocomotionAPIv1& api, OSFActionOwnerHandle owner,
                Token& token, const OSFMovementDriveV1* drive)
{
    OSFActionRequestV1 vault{
        .structSize = sizeof(vault),
        .priority = kOSFActionPriority_Traversal,
        .ttlMs = 250,
        .entryBlendSec = 0.1f,
        .exitBlendSec = 0.2f
    };
    auto id = api.AcquireAction(owner, &vault, drive);
    if (!id) return false;
    token.store(id);
    if (api.GetActionPriority(id)) return true;
    token.compare_exchange_strong(id, 0);
    return false;
}
```

Interruptions can arrive on any thread, even before `AcquireAction` returns. Avoid locks and engine calls. The callback clears only the retired token. Clear playback and IK on the next pose update. Clear the token on voluntary release.

</details>

See [what can block a vault](LOCOMOTION_API_ADVANCED.md#leases-and-actions) and [how a dodge takes over](LOCOMOTION_API_ADVANCED.md#action-priority).

## Choose a pose stage

**Animate just the head.** Use `RegisterPoseLayer` twice. At stage 50, ask Locomotion to yield the head and neck. At stage 100, write those joints only if you got the lease.

| Stage | Example | Timing |
| --- | --- | --- |
| 50 · `kOSFPoseStage_ActionOverride` | Read `ctx->blackboard` and start a vault | After the base pose, before the lease check. Input is current. Driver output is one update behind. |
| 100 · `kOSFPoseStage_PostLocomotion` | Add breathing or head tracking | After foot IK, before scene blending |
| 200 · `kOSFPoseStage_PreComposeFinal` | Adjust an extra joint | After scene blending, root pinning and contact edits |

Lower priorities run first, then registration order. [Stages can repeat](LOCOMOTION_API_ADVANCED.md#repeated-updates). Advance clips once per simulation tick and hold the pose while paused (`extFlags & kOSFBBExt_Paused`).

<details>
<summary>Hold and release the head lease</summary>

```cpp
bool HoldHead(const OSFLocomotionAPIv1& api, OSFLocomotionLeaseHandle& handle)
{
    constexpr auto flags = kOSFLease_YieldHeadNeck;
    if (handle && api.RefreshLease(handle, flags, 250)) return true;
    handle = api.AcquireLease("MyPlugin.Look", flags, 250, kOSFLeaseOpt_Default);
    return handle != 0;
}
```

Start with a zero handle. Call `api.ReleaseLease(handle)` and clear it on exit. A zero timeout disables expiry. [Leases can overlap](LOCOMOTION_API_ADVANCED.md#leases-and-actions) with other plugins' claims.

</details>

## Compose callbacks

**Place a footprint.** Starfield calculates bone positions in world space during *composition*, after stage 200. These callbacks cover the third-person player only.

1. At stage 200, resolve `L_Foot` and `L_Toe` with `FindBoneRigIndex` for the current model.
2. In post-compose, copy both world positions. Place the print at the foot, pointing toward the toe.

Register your callback with `api.RegisterComposeCallbacks(nullptr, OnPost, data)` after SFSE finishes dispatching `kPostPostDataLoad`. Skip the feature on failure. **There is no unregister.** Keep code and data alive until process exit. Never call engine services here.

<details>
<summary>Copy a bone position and handle model changes</summary>

```cpp
bool CopyPosition(const OSFPostComposeV1& pose, int index, float xyz[3])
{
    if (!pose.world || index < 0 || static_cast<uint32_t>(index) >= pose.boneCount)
        return false;
    const float* p = pose.world + 16 * index + 12;
    xyz[0] = p[0];
    xyz[1] = p[1];
    xyz[2] = p[2];
    return true;
}
```

Skip the print if either lookup fails. Resolve both joints again after a model change.

</details>

See [when each callback runs](LOCOMOTION_API_ADVANCED.md#pose-order) and [how to read bone transforms](LOCOMOTION_API_ADVANCED.md#bone-transforms).

## Events and cleanup

**Match footsteps to a custom clip.** Request `kOSFLease_SuppressVanillaFootsteps` in your action or lease. Call `api.EmitFootstep(kOSFFootstep_Left)` once per left foot contact. Use `kOSFFootstep_Right` for the other foot.

To [listen for graph events](LOCOMOTION_API_ADVANCED.md#graph-events-and-footsteps), call `RegisterGraphEventListener` with `kOSFGraphEvent_Notify` for incoming triggers or `kOSFGraphEvent_Sink` for events the graph emits.

- **During callbacks**, copy what you need. Never retain borrowed pointers, block or throw.
- **On [world reset](LOCOMOTION_API_ADVANCED.md#world-resets-and-cleanup)**, registrations survive. Other state clears except leases marked `kOSFLeaseOpt_PersistAcrossLoads`.
- **Before unloading**, call `UnregisterPoseLayer`, `UnregisterGraphEventListener` and `UnregisterActionOwner` as applicable. These stop new calls and wait for active ones outside callbacks. Release locks first. If you unregister inside a callback, keep the handle and unregister again outside before freeing data.
