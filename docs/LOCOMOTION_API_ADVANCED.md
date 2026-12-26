# OSF Locomotion API v1 for advanced integrations

## Glossary

The **[blackboard](#snapshots-and-input)** is a read-only snapshot of the player's input, movement and animation for one update. It records [input and movement](#input-and-actual-movement) separately, so you can check whether the sprint control is held and whether the player is actually sprinting.

`GetPlayerBlackboard` copies that snapshot into an `OSFLocomotionBlackboardV1` structure. Changing your copy has no effect on the player.

### Player state and animation

| Term | Meaning |
| --- | --- |
| [Flag](#input-and-actual-movement) | A yes/no value stored as one bit in a field. Several flags can be set at once. |
| [Gait](#input-and-actual-movement) | The player's movement category (idle, walk, run, sprint or crouch). |
| [Terrain probe](#terrain-probes) | A test for solid objects along a line or the path of a moving sphere. |
| [Rig and pose](#bone-transforms) | The rig is the character's skeleton. A pose is the arrangement of its bones at one instant. |
| [Clip](#input-and-actual-movement) | A sequence of poses played over time. Motion matching picks the part of a clip that best fits the player's movement. |
| [Transform](#bone-transforms) | A bone's position, rotation and scale. A local transform is relative to its parent. A world transform places it in the scene. |
| [Composition](#pose-order) | The step where Starfield combines local transforms along the skeleton to calculate world transforms. |
| [Simulation tick](#repeated-updates) | One step forward in game time. Starfield can update the character model several times in that step. |
| [Animation graph](#graph-events-and-footsteps) | Starfield's system for controlling animation playback. It receives triggers and sends events. |

### Plugin requests and callbacks

| Term | Meaning |
| --- | --- |
| [Callback](#world-resets-and-cleanup) | A function your plugin registers for Locomotion to call when an event or update occurs. |
| [Pose layer and stage](#pose-order) | A pose layer is a callback that can read or edit the pose. Its stage determines when it runs. |
| [Handle](#handles-and-timeouts) | An ID you use to refer to a request or registration in later calls. |
| [Time to live (TTL)](#handles-and-timeouts) | How long a request stays active without a refresh. `ttlMs` gives this time in milliseconds. |
| [Surface modifier](#surfaces) | A request to scale ground movement, select an animation pack condition by name, or both. |
| [Look target](#look-targets) | A point or direction that guides the player's head and upper body. |
| [Movement drive](#movement-drives) | A command that supplies velocity, turning or both through Locomotion. |
| [Lease](#leases-and-actions) | A request for Locomotion to leave specific controls to your plugin. Several plugins can hold the same lease flag. |
| [Exclusive action](#action-priority) | One plugin takes control of the full-body pose and, optionally, movement until the action ends. |
| [Owner and token](#action-priority) | The owner identifies who registered to run actions. The token identifies one run of one action. |
| [World reset](#world-resets-and-cleanup) | A change of game world, such as loading a save, that clears the snapshot and most active requests. |

See the [quick guide](LOCOMOTION_BUS_SPEC.md) for C++ examples and [LocomotionAPI.h](../include/OSF/LocomotionAPI.h) for exact signatures.

## Snapshots and input

[Connect once](LOCOMOTION_BUS_SPEC.md#connect-once) after SFSE startup. Version 1 requires exact sizes for the API table and all structures with `structSize`. The table can be available before the first player update.

| Where you read the blackboard | What you get |
| --- | --- |
| `GetPlayerBlackboard` | A copy of the latest published snapshot. The call returns zero until the first player update after startup or a world reset. |
| `ctx->blackboard` at stage 50 | Current input on a new tick. Animation results still reflect the previous update. |
| `ctx->blackboard` at stage 100 | The result after Locomotion has updated the pose, including the current gait and clip. |

Use the callback's blackboard during a pose layer. Copy any values you need before returning.

### Input and actual movement

| Question | Blackboard field or test |
| --- | --- |
| Is the sprint control held? | `inputFlags & kOSFInput_SprintHeld` |
| Is the player sprinting? | `flags & kOSFBB_Sprinting` |
| Which direction is the player requesting? | `inputMoveX` (right) and `inputMoveY` (forward), relative to the camera. Auto-move counts as full forward |
| How fast does the player want to move? | `desiredSpeedMps` |
| How fast is the player moving horizontally? | `horizontalSpeedMps` |
| Which movement animation is playing? | `gait` gives the movement category. `clipIndex` identifies the clip within the active animation set, or −1 if none. |

A held flag can stay set for many ticks. To detect a new press, check that the flag was clear on the previous tick and is set now.

World positions use meters with +Z up. Heading H increases clockwise from +Y in radians, so forward is `(sin H, cos H, 0)`. Use `cameraYawRad` for the camera, `headingRad` for actor facing and `visualHeadingRad` for the visible body's facing after turn lag.

## Terrain probes

The blackboard reports current wall contact in `havokWallContact` and the wall's outward direction in `havokWallNormal`. Use a probe to check geometry elsewhere.

| Call | What it tests | Options |
| --- | --- | --- |
| `CastWorldRays` | Contact along a line | `kOSFRay_AllowMultiRay` permits nearby samples on uneven ground. |
| `SweepWorldSpheres` | Clearance along a path for a sphere of the given radius | `kOSFSweep_StaticOrKeyframedOnly` excludes loose objects. `initialPenetration` means the sphere already overlaps geometry at the start. |

`minNormalZ` filters hits by how much the surface faces upward. Set it to −1 to accept any direction, including walls and ceilings. A positive threshold filters out steep faces.

Both calls ignore the player and accept up to 32 requests. The return value counts hits. Check each output by request index. Zero hits can also mean the physics world is unavailable.

## Leases and actions

Registering a pose layer determines when your code runs. To ask Locomotion to leave certain controls to your plugin, acquire a lease with the corresponding flags.

| Flag after `kOSFLease_` | What Locomotion yields |
| --- | --- |
| `YieldMovement` | Velocity and facing to an external controller |
| `YieldHeadNeck` | Head and neck joints |
| `YieldUpperBody` | Upper body above the lower spine, keeping lower-body matching active |
| `YieldAirbornePose` | Jump, fall and landing poses, keeping grounded matching active |
| `YieldFullBodyPose` | The entire pose |

Locomotion combines flags with bitwise OR. Releasing a lease clears a flag only when no other claim uses it. `GetActiveLeaseMask` reports the combined flags. Keep your own handle to track your claim. Plugins that write the same bones still need to coordinate.

**Conflicts with exclusive actions.** All five of these flags belong to `OSF_ACTION_CONFLICTING_LEASES`. Any of them or an independent drive blocks an exclusive action at every priority. An active action also blocks independent drives and conflicting lease changes. To control pose and movement together, pass the drive to `AcquireAction`.

### First-person body

Starfield keeps updating the third-person player model in first person, but hides it and leaves it unanimated. Your pose and compose callbacks still run there. `kOSFLease_FirstPersonPose` asks Locomotion to animate that model so your plugin can show it.

- **What you get.** The full body follows movement, crouching, jumping, sliding and turning with calm clips, armed or not. The body turns into its travel, up to about 110° from the view, and plays the same clips as third person, including those from animation packs. Backing away strafes and keeps the body facing the view. `visualHeadingRad` minus `headingRad` is the turn of the hips. Versions up to 1.3.0 never turn the body, and strafe sideways too. Starfield keeps movement, the camera and its own first-person arms. Footstep sounds follow the body's feet, and Starfield's own first-person steps are muted meanwhile. Versions up to 1.2.0 play Starfield's steps, which do not match the feet.
- **What you do.** Show the model, hide the parts that would block the view and fit it under the camera. Locomotion does none of this.
- **When to show it.** Only while the blackboard has both `kOSFBB_FirstPerson` and `locomotionActive`. The pose stops for scenes, full-body actions, swimming, zero gravity and other states that Locomotion leaves alone. It continues while the player uses the scanner, an item, a power or the boost pack, or staggers, and `extFlags2` reports each of them. Starfield may draw its own arms then, so hide the model's. Versions up to 1.2.0 stop for all of these and for slides. The pose also stays off when motion matching is off and on versions without this flag.
- **While the player slides.** The blackboard has `kOSFBBExt_Sliding`. The body leans back with the legs ahead, and Starfield lowers the camera to about 1 m.
- **While the player sits.** Starfield sits the player down in third person. Locomotion keeps the last pose from there and holds it still in first person, with `kOSFBBExt_SittingOrSleep` set. Fit it differently from a standing body, because the seat holds the hips. `locomotionActive` stays off if the player has not sat in third person since sitting down or loading a save, on the way in and out of the seat, and on versions up to 1.2.0. It also stays off in a pilot seat, where Starfield shows and animates the model itself.

The flag does nothing in third person and never blocks an exclusive action, so you can hold one lease with no timeout and `kOSFLeaseOpt_PersistAcrossLoads`.

Without this flag, first person has no Locomotion pose. If your callback should only affect third person, check `kOSFBB_FirstPerson`. Another plugin may be showing the body.

## Handles and timeouts

Keep one handle per live request. A zero handle means refusal. Refresh the request while your data is fresh and release it when the effect ends. Timeouts use elapsed real time, so a request can expire while the game is paused.

| Request | Timeout in ms | What zero means |
| --- | --- | --- |
| Surface or look target | 50–2,000 | 300 ms |
| Independent drive | 16–2,000 | 100 ms |
| Exclusive action | 16–2,000 required | Invalid |
| Lease | Caller chooses | No automatic expiry |

Surface and look requests have 16 slots each. An update replaces the whole request and renews the timer. Invalid input leaves any unexpired request unchanged. After expiry, submit a fresh sample. For an interrupted action, wait for a new trigger.

## Surfaces

Locomotion combines movement scales separately from the name used for [animation pack selection](ANIMATION_PACKS.md#which-pack-wins). Surface priority affects only the name.

| Field | How Locomotion combines active requests |
| --- | --- |
| Walk, jog, sprint, acceleration and turning | Lowest multiplier for each field independently |
| Braking | Highest multiplier |
| `context` | Highest-priority nonempty name. Ties favor the oldest live handle. |

Names use at least two nonempty parts separated by dots, up to 63 ASCII bytes total. Each part accepts letters, digits, underscores and hyphens. Matching ignores case. An unknown name leaves ordinary pack selection in place.

Zero walk, jog or sprint scales inherit `speedMultiplier`. Other zero scales mean 1. Positive speed, gait, acceleration and turn scales clamp to 0.30–1. Braking clamps to 1–3. Negative or nonfinite scales invalidate the request.

Locomotion applies accepted values directly. Your plugin controls how gradually they change. Third-person movement and its prediction use all scales. Combat and native first-person movement interpolate horizontal speed scales between gaits. External drives keep control.

## Look targets

| Mode | Input | How Locomotion interprets it |
| --- | --- | --- |
| `kOSFLookTarget_WorldPosition` | `targetWorld` | A point in world space. Update it when the point moves. |
| `kOSFLookTarget_WorldAngles` | `yawRad`, `pitchRad` | A fixed direction in world space. |
| `kOSFLookTarget_RelativeAngles` | `yawRad`, `pitchRad` | An offset from the visible body's facing that turns with the player. |

**Priority selects the target. Weight controls how strongly it affects the pose.** The highest priority with positive weight wins. Ties favor the oldest live handle. A weight of zero keeps the handle alive without competing. Weights above 1 clamp to 1. Negative or nonfinite weights fail.

Angles use radians with positive yaw clockwise and positive pitch up. Coordinates and angles may be negative and must be finite. World targets fade behind the body from 95° to 130°. Points also fade as they approach the eyes from 0.45 m to 0.25 m. Yaw is limited to ±90° and pitch ranges from −55° to +50°.

## Movement drives

Locomotion selects one complete independent drive by highest priority, then most recent update. To control velocity and turning together, include both flags in one drive. A lower-priority drive can resume if still live when the winner ends.

| Flag after `kOSFMoveDrive_` | Effect |
| --- | --- |
| `OverrideXY` | Replace horizontal velocity with world X and Y in m/s. |
| `OverrideZ` or `AdditiveZ` | Replace vertical velocity or add to native motion. Override wins if both are set. |
| `TargetHeading` or `YawRate` | Steer toward a heading or turn at a rate in rad/s. Rate wins if both are set. |
| `SeedExitVelocity` | With `OverrideXY`, carry the final horizontal velocity into normal movement. |

Each player movement step uses one drive selection. `AdditiveZ` contributes once per step, including on touchdown. A superseded drive must resume during a movement step before it can seed exit velocity again. Reading telemetry alone cannot restore that eligibility.

For a teleport, `NotifyTeleportCarry` protects momentum across the sudden position change for 16–1,000 ms. It can also supply the initial X and Y velocity. Your plugin performs the teleport.

## Action priority

Register each owner once and keep its handle separate from the token returned by `AcquireAction`. The action sets the priority and timeout for its drive.

The five valid priorities in ascending order are `Ambient` (50), `Traversal` (100), `Evasion` (200), `Reaction` (300) and `Scripted` (400). The constants use the prefix `kOSFActionPriority_`.

**Taking over an action** requires a different owner and a higher priority. A tie leaves the current action in control. Blocking scenes take precedence over every tier.

### Interruptions

Locomotion retires the pose claim, drive and blend settings together on takeover, expiry, world reset or a blocking scene. Expiry is detected on the next check.

1. The [interruption callback](LOCOMOTION_BUS_SPEC.md#exclusive-full-body-actions) receives the retired token, reason and priorities. It can run on any thread, even inside an API call.
2. Clear only a matching token so a delayed notification cannot stop a newer action. Clean up playback and inverse kinematics (IK) on the next pose update.
3. Before each pose write, including replays, check that the token is nonzero and `GetActionPriority(token)` still returns a priority. Passing zero queries the current action regardless of owner.

Voluntary release and unregister are silent. Unregister can suppress a pending notification.

### Returning control

`ReleaseAction(token, 1)` allows the exit blend and optional velocity carry. Cancelling with `ReleaseAction(token, 0)`, interruption and timeout discard both. Set blend times in the action request. Zero cuts immediately and negative values select defaults. Locomotion ignores standalone `SetPoseHandoffBlend` hints during actions.

## Pose order

The third-person player model starts with Starfield's base pose. The three pose stages run before Starfield computes bone positions in world space.

| When | What your plugin can do |
| --- | --- |
| Stage 50 · ActionOverride | Read current input and claim or release controls. Locomotion rechecks leases before it applies movement poses. |
| Stage 100 · PostLocomotion | Edit the result after motion matching and foot IK, before scene blending. |
| Stage 200 · PreComposeFinal | Adjust extra joints after scene blending, root pinning and contact edits. |
| Pre-compose | Make the last local edits to joints you own. |
| Post-compose | Read final local and world transforms before contact cleanup. |

[Pose layers](LOCOMOTION_BUS_SPEC.md#choose-a-pose-stage) run in ascending priority within each stage. Equal priorities follow registration order. A lower number runs **earlier**. Action priority has no effect on this order.

[Compose callbacks](LOCOMOTION_BUS_SPEC.md#compose-callbacks) run in registration order for the third-person player, including vanilla playback. They exclude NPCs and the separate first-person skeleton. Register either phase or both from SFSE's `kPostPostLoad` on. They stay silent until gameplay is ready. The registry holds 32 entries and ignores duplicate callback and user-data combinations.

## Bone transforms

Resolve the joint with `FindBoneRigIndex` on the current model. A missing bone returns −1. Check the index against the current bone count and resolve it again after a model swap. `GetBoneParentIndex` and `GetBoneName` help verify the chain.

Each transform occupies 16 floats starting at `16 * index`. Rotation occupies offsets 0–11 and translation occupies 12–14. Preserve scale at 15 unless you [hide a joint](#hide-a-joint). Write only your joints in `rigLocalTransforms` or pre-compose `locals`. Replacing the whole buffer can erase another layer's work.

- **Pose layer.** Check `hasActorRootWorld` before reading `actorRootWorld`.
- **Pre-compose.** The `root` and `parents` pointers can be null.
- **Post-compose.** Both buffers are read-only, except to undo your own pre-compose edits. Skip missing `world` data. If the rig or local buffer changes during composition, both views are null and `boneCount` is zero.

### Hide a joint

In pre-compose, set scale to a small nonzero value such as `0.0001`. This shrinks the joint and everything attached to it. Zero would break inverse transforms. Save the old value and put it back in post-compose, so the edit cannot build up when Starfield updates the model again. Skip the restore when `locals` is null because the buffer was replaced.

## Repeated updates

One simulation tick can produce several model updates. `composeId` pairs pre- and post-compose callbacks for one model update. Counting those IDs as simulation ticks can speed up your clip and double its footsteps.

- **New tick.** Advance your clip, save the pose and emit any contact sounds once.
- **Repeat or pause.** Hold the clip clock. If the same rig and ownership are still valid, reapply the held pose as needed. Replays set `simDtSec` to zero and clear `kOSFBBExt2_JustTouchedDown` in the callback snapshot. A zero time step can also mean timing is unavailable.
- **Pause during an action.** Check `extFlags & kOSFBBExt_Paused`. To retain the pose without continuing a velocity command, refresh with `UpdateAction(token, 250, nullptr)`. If it expires, discard the cached action.

## Graph events and footsteps

`RegisterGraphEventListener` lets you observe either side of the player's animation graph.

- `kOSFGraphEvent_Notify` observes incoming triggers. `NotifyPlayerAnimGraph` sends a trigger without echoing it to these listeners.
- `kOSFGraphEvent_Sink` observes events the graph emits. A trigger and its resulting event can describe the same movement.

For a custom clip, choose one source of timing. Request `kOSFLease_SuppressVanillaFootsteps` and [emit a native step](LOCOMOTION_BUS_SPEC.md#events-and-cleanup) when the clip crosses a contact marker. `EmitFootstep` bypasses that suppression and returns zero if the audio bridge is unavailable.

## World resets and cleanup

After a world reset, keep the API table and registrations. Discard cached poses, bone indices, action tokens and all drive, surface and look handles. Locomotion also clears the blackboard, blend hints, teleport carry and default leases. A lease marked `kOSFLeaseOpt_PersistAcrossLoads` keeps its original expiry. Wait for a fresh, unblocked player update before starting an action.

Callback data is borrowed for the duration of the call. Copy values you need later. Never block, throw or retain engine pointers. Compose callbacks run on engine jobs and must not call engine services.

| Registration | How to retire it |
| --- | --- |
| Pose layer, graph listener or action owner | Call the matching unregister function outside callbacks. This stops new calls and waits for active ones. Release locks first. Unregistering an owner also cancels its action. |
| Self-removal during a callback | Removal returns immediately. Keep the handle and unregister again outside the callback before freeing data or unloading. |
| Compose callbacks | No unregister exists. Keep callback code and user data alive until process exit. |
