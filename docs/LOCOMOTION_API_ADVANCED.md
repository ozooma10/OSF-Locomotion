# OSF Locomotion API v1 for advanced integrations

Use the [quick guide](LOCOMOTION_BUS_SPEC.md) for C++ examples and [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) for exact signatures. This guide explains what happens between calls.

For a vault, your plugin reads jump input, checks the ledge and requests control. If Locomotion grants the request, your plugin supplies the pose and velocity. Locomotion coordinates competing requests and blends back into walking when the vault ends.

| Question | Where to start |
| --- | --- |
| Which data is current? | [Snapshots and input](#snapshots-and-input) · [Terrain probes](#terrain-probes) |
| How do mods share control? | [Leases and actions](#leases-and-actions) · [Timeouts](#handles-and-timeouts) |
| Which request wins? | [Surfaces](#surfaces) · [Look targets](#look-targets) · [Movement drives](#movement-drives) · [Action priority](#action-priority) |
| Where do I change or read bones? | [Pose order](#pose-order) · [Bone transforms](#bone-transforms) |
| Why did my clip or sound play twice? | [Repeated updates](#repeated-updates) · [Graph events and footsteps](#graph-events-and-footsteps) |
| What survives a load? | [World resets and cleanup](#world-resets-and-cleanup) |

## Snapshots and input

[Connect once](LOCOMOTION_BUS_SPEC.md#connect-once) after SFSE startup. Version 1 requires an exact table size and exact sizes for structures with `structSize`. The table can be valid before there is a player to observe. If the first read fails, wait for a player update before trying again.

`GetPlayerBlackboard` copies the latest published snapshot. Use it when polling. Inside a pose layer, use `ctx->blackboard` for that pass. At stage 50 the player may have just pressed jump while the snapshot available to polling still shows the previous update. Read the updated clip and gait at stage 100, after Locomotion runs.

**Trigger a forward vault.** Check `inputFlags & kOSFInput_JumpHeld` and positive `inputMoveY`. Detect a new press by comparing with the previous tick. Holding jump should not request another vault after an interruption.

- Input axes are camera-relative. Use `cameraYawRad` for camera forward, `headingRad` for actor facing or `visualHeadingRad` for the visible body after turn lag.
- World positions use meters with +Z up. For heading H in radians clockwise from +Y, forward is `(sin H, cos H, 0)`.
- `desiredSpeedMps` describes intent. `horizontalSpeedMps` describes motion. Pushing into a wall can give you a high value for the first and a low value for the second.

## Terrain probes

`havokWallContact` reports contact now. To decide whether a vault would fit, test the path ahead.

1. **Find the obstacle.** Cast a [horizontal ray](LOCOMOTION_BUS_SPEC.md#read-player-state) with `minNormalZ = -1` to accept walls.
2. **Find the top.** Cast down from above the obstacle. A positive `minNormalZ` filters out steep faces. `kOSFRay_AllowMultiRay` allows nearby samples on uneven ledges.
3. **Check clearance.** Use `SweepWorldSpheres` along the proposed path. A ray can pass through a gap too narrow for the player. `initialPenetration` means the sphere already overlaps geometry at the start. Use `kOSFSweep_StaticOrKeyframedOnly` to exclude loose props when choosing a support.

Both calls ignore the player and accept up to 32 requests. The return value counts hits. Check each output by request index. A zero count can also mean the physics world is unavailable, so require positive evidence of a landing surface.

## Leases and actions

A **pose layer** determines when your callback runs. A **lease** asks Locomotion to yield particular controls. Registering a layer alone gives you no ownership.

| Goal | Request | Effect on other plugins |
| --- | --- | --- |
| Turn toward a speaker | [Look target](#look-targets) | Full-body actions can start. |
| Write your own head rotation | `kOSFLease_YieldHeadNeck` | Other head leases can coexist. Full-body actions must wait. |
| Supply a jump pose but keep the usual walk | `kOSFLease_YieldAirbornePose` | Grounded matching continues. The lease blocks exclusive actions while held. |
| Move using your own controller outside Locomotion | `kOSFLease_YieldMovement` | Locomotion yields movement. This also blocks exclusive actions. |
| Play a vault with a velocity curve | [Exclusive action](#action-priority) with a drive | A higher-priority owner can interrupt both together. |

Locomotion combines lease flags with bitwise OR. If two plugins hold the same flag, releasing one leaves the other active. `GetActiveLeaseMask` reports the combined flags. Keep your own handle to track your claim. Two plugins that write the same bones still need to coordinate.

**Why a vault can be refused.** Any independent drive or lease covered by `OSF_ACTION_CONFLICTING_LEASES` blocks even the highest-priority action. The reverse also applies, including attempts to add conflicting flags through `RefreshLease`. Put the vault's drive in `AcquireAction` so your own drive won't block it.

## Handles and timeouts

Keep one handle per live request. A zero handle means refusal. Update that handle while your data is fresh and release it when the effect ends. `ttlMs` limits how long a request can remain active without a refresh. It uses elapsed real time, so a paused animation can outlast its request.

| Request | Timeout in ms | What zero means |
| --- | --- | --- |
| Surface or look target | 50–2,000 | 300 ms |
| Independent drive | 16–2,000 | 100 ms |
| Exclusive action | 16–2,000 required | Invalid |
| Lease | Caller chooses | No automatic expiry |

Surface and look requests have 16 slots each. An update replaces the whole request and renews the timer. Invalid input leaves any unexpired request unchanged. After expiry, submit a fresh sample. For an interrupted action, wait for a new trigger.

## Surfaces

[Submit a surface](LOCOMOTION_BUS_SPEC.md#named-surfaces) with movement scales, an animation context, or both. Locomotion combines motion separately from pack selection.

| Active modifier | Walk | Sprint | Braking | Context priority |
| --- | ---: | ---: | ---: | ---: |
| `DynamicMud.Deep` | 0.80 | 0.55 | 1.20 | 10 |
| `Weather.Snow` | 0.70 | 0.75 | 1.50 | 5 |
| **Result** | **0.70** | **0.55** | **1.50** | **DynamicMud.Deep** |

The smallest multiplier wins independently for each gait, acceleration and turning. The largest wins for braking. The highest-priority nonempty name wins. Ties favor the oldest live handle. Here the snow slows walking even though mud selects the animation condition. [Pack priority](ANIMATION_PACKS.md#which-pack-wins) still determines each slot. An unknown name leaves ordinary pack selection in place.

- **Names** use at least two nonempty parts separated by dots, up to 63 ASCII bytes total. Use letters, digits, underscores and hyphens within each part. Matching ignores case.
- **Scales** of zero for walk, jog or sprint inherit `speedMultiplier`. Other zero scales mean 1. Positive speed, gait, acceleration and turn scales clamp to 0.30–1. Braking clamps to 1–3. Negative or nonfinite scales invalidate the request.
- **Transitions** belong to your plugin. Locomotion applies accepted values directly. The third-person mover and its prediction use all scales. Combat and native first-person movement interpolate horizontal speed scales between gaits. External drives keep control.

## Look targets

Choose what should stay fixed when the player turns.

| Mode | What stays fixed | Example |
| --- | --- | --- |
| `kOSFLookTarget_WorldPosition` | A point in the world | [Glance at an NPC](LOCOMOTION_BUS_SPEC.md#cooperative-look-targets). Update the point if the NPC moves. |
| `kOSFLookTarget_WorldAngles` | A compass direction | Keep looking toward the horizon at world yaw 0. |
| `kOSFLookTarget_RelativeAngles` | An offset from the visible body | Keep looking 30° right as the body turns. |

Angles use radians with positive yaw clockwise and positive pitch up. Coordinates and angles may be negative and must be finite. World targets fade behind the body from 95° to 130°. Points also fade as they approach the eyes from 0.45 m to 0.25 m. Yaw is limited to ±90° and pitch ranges from −55° to +50°.

**Priority chooses the target. Weight blends it with normal camera look.** A priority 10 target at weight 0.2 wins over a priority 5 target at weight 1. Setting the first weight to zero keeps its handle alive and lets the second win. Ties favor the oldest live handle. Weights above 1 clamp to 1. Negative or nonfinite weights fail.

## Movement drives

An independent [movement drive](LOCOMOTION_BUS_SPEC.md#control-movement) supplies velocity or turning through Locomotion. Only one drive wins, even if one plugin requests turning and another requests speed. Combine both flags in a single request when you need both. Highest priority wins, then the most recent update. A lower-priority drive can resume if still live when the winner ends.

| Flag after `kOSFMoveDrive_` | Effect |
| --- | --- |
| `OverrideXY` | Replace horizontal velocity with world X and Y in m/s. |
| `OverrideZ` or `AdditiveZ` | Replace vertical velocity or add to native motion. Override wins if both are set. |
| `TargetHeading` or `YawRate` | Steer toward a heading or turn at a rate in rad/s. Rate wins if both are set. |
| `SeedExitVelocity` | With `OverrideXY`, carry the final horizontal velocity into normal movement. |

**Example.** A slide requests 5 m/s forward and a higher-priority drive requests a turn. While the turn wins, the slide's velocity override is inactive. If you need the slide to keep moving at 5 m/s through the turn, set both `OverrideXY` and `TargetHeading` on the winning drive.

A superseded drive cannot seed exit velocity. For a teleport, `NotifyTeleportCarry` protects momentum across the sudden position change for 16–1,000 ms. It can also supply the initial X and Y velocity. Your plugin performs the teleport.

## Action priority

An **owner** is a lasting registration. A **token** identifies one run of an action. Register each owner once and keep the token separate. Only these priorities are valid, listed from lowest to highest.

| Priority after `kOSFActionPriority_` | Value | Example |
| --- | ---: | --- |
| Ambient | 50 | Idle gesture |
| Traversal | 100 | Vault |
| Evasion | 200 | Dodge |
| Reaction | 300 | Stagger |
| Scripted | 400 | Scripted sequence |

**To interrupt a vault with a dodge**, give the dodge a different owner and higher priority. Equal priority keeps the current action. One owner cannot replace itself. A blocking scene takes precedence over every tier. Here is what happens when the dodge wins.

1. Locomotion retires the vault's pose claim, drive and blend hints together. The dodge gets a new token. Calls with the old token can no longer change the action.
2. The vault's [interruption callback](LOCOMOTION_BUS_SPEC.md#exclusive-full-body-actions) receives the old token, reason and priorities. It can run on any thread, even inside an API call. Clear only a matching token. Clean up playback and inverse kinematics (IK) on the next pose update.
3. Before writing a cached pose, check the saved nonzero token again. A delayed notification for a previous vault must never stop a newer one.

Expiry, world reset and blocking scenes also trigger interruptions. Expiry is detected on the next check. Voluntary release and unregister are silent. Unregister can suppress a pending notification.

**Ending normally** with `ReleaseAction(token, 1)` allows the exit blend and optional velocity carry. Cancellation, interruption and timeout discard both. Use the action request for blend times. Zero cuts immediately and negative values select defaults. Standalone `SetPoseHandoffBlend` hints apply to independent full-body handoffs and are ignored during actions.

## Pose order

Starfield starts with a base pose. Each bone has a *local transform* relative to its parent. During *composition*, Starfield combines the chain of parents to calculate that bone's world transform.

| When | What your plugin can do |
| --- | --- |
| Stage 50 · ActionOverride | Read current input and claim or release controls. Locomotion rechecks leases before it applies movement poses. |
| Stage 100 · PostLocomotion | Edit the result after motion matching and foot IK, before scene blending. |
| Stage 200 · PreComposeFinal | Adjust extra joints after scene blending, root pinning and contact edits. |
| Pre-compose | Make the last local edits to joints you own. |
| Post-compose | Read final local and world transforms before contact cleanup. |

[Pose layers](LOCOMOTION_BUS_SPEC.md#choose-a-pose-stage) run in ascending priority within each stage. Equal priorities follow registration order. A lower number runs **earlier**. Action priority has no effect on this order.

[Compose callbacks](LOCOMOTION_BUS_SPEC.md#compose-callbacks) run in registration order for the third-person player, including vanilla playback. They exclude NPCs and the separate first-person skeleton. Register either phase or both after SFSE finishes dispatching `kPostPostDataLoad`. The registry holds 32 entries and ignores duplicate callback and user-data combinations.

## Bone transforms

Resolve the joint with `FindBoneRigIndex` on the current model. A missing bone returns −1. Check the index against the current bone count and resolve it again after a model swap. `GetBoneParentIndex` and `GetBoneName` help verify the chain.

Each transform occupies 16 floats starting at `16 * index`. Rotation occupies offsets 0–11 and translation occupies 12–14. Preserve scale at 15. Write only your joints in `rigLocalTransforms` or pre-compose `locals`. Replacing the whole buffer can erase another layer's work.

- **Pose layer.** Check `hasActorRootWorld` before reading `actorRootWorld`.
- **Pre-compose.** The `root` and `parents` pointers can be null.
- **Post-compose.** Both buffers are read-only. Skip missing `world` data. If the rig or local buffer changes during composition, both views are null and `boneCount` is zero.

For a footprint, local foot translation tells you where the foot is relative to the leg. Copy the post-compose world position to locate the print in the scene.

## Repeated updates

One simulation tick can produce several model updates. `composeId` pairs pre- and post-compose callbacks for one model update. Counting those IDs as simulation ticks can speed up your clip and double its footsteps.

- **New tick.** Advance your clip once. Save the pose and emit any contact sounds once.
- **Repeat or pause.** Hold the clip clock. If the same rig and ownership are still valid, reapply the held pose as needed. Replays set `simDtSec` to zero and clear `kOSFBBExt2_JustTouchedDown` in the callback snapshot. A zero delta can also mean timing is unavailable.
- **Pause during an action.** Check `extFlags & kOSFBBExt_Paused`. To retain the pose without continuing a velocity command, refresh with `UpdateAction(token, 250, nullptr)`. If it expires, discard the cached action.

## Graph events and footsteps

`RegisterGraphEventListener` lets you observe either side of the player's animation graph.

- `kOSFGraphEvent_Notify` observes incoming triggers. `NotifyPlayerAnimGraph` sends a trigger without echoing it to these listeners.
- `kOSFGraphEvent_Sink` observes events the graph emits. A trigger and its resulting event can describe the same movement.

For a custom clip, choose one source of timing. Request `kOSFLease_SuppressVanillaFootsteps` and [emit a native step](LOCOMOTION_BUS_SPEC.md#events-and-cleanup) when the clip crosses a contact marker. `EmitFootstep` bypasses that suppression and returns zero if the audio bridge is unavailable.

## World resets and cleanup

After a world reset, keep the API table and registrations. Drop cached poses, bone indices, action tokens and all drive, surface and look handles. Locomotion also clears the blackboard, blend hints, teleport carry and default leases. A lease marked `kOSFLeaseOpt_PersistAcrossLoads` keeps its original expiry. Wait for a fresh, unblocked player update before starting an action.

Callback data is borrowed for the duration of the call. Copy values you need later. Never block, throw or retain engine pointers. Compose callbacks run on engine jobs and must not call engine services.

| Registration | How to retire it |
| --- | --- |
| Pose layer, graph listener or action owner | Call the matching unregister function outside callbacks. This stops new calls and waits for active ones. Release locks first. Unregistering an owner also cancels its action. |
| Self-removal during a callback | Removal returns immediately. Keep the handle and unregister again outside the callback before freeing data or unloading. |
| Compose callbacks | No unregister exists. Keep callback code and user data alive until process exit. |
