# Animation packs

Start with a set of GLB animations and the [standalone pack tool](../tools/pack/README.md). Choose when the set should play.

- **[Replace animations in the default movement set](#replace-the-default-movement-set)**
- **[Add a set for a game state](#conditional-animation-packs)**, such as wearing a spacesuit, carrying a rifle or moving in low gravity.

You can ship either set on its own or both in the same pack.

## Replace the default movement set

Create a folder named after your pack. Put your [exported GLBs](../tools/pack/README.md#prepare-the-animation) directly inside. This example replaces the standing idle, forward walk and forward run.

```text
Frontier Movement/
  idle.standing.glb
  walk.forward.glb
  run.forward.glb
```

### Animation slots

A **slot** is a specific movement, such as a forward walk. Name each GLB after its slot. The tool's `slots.txt` lists the names and which clips loop. Slots you leave out keep their animations from other packs or OSF Locomotion.

<details>
<summary>Adding starts, stops, turns and other movements</summary>

The three files above cover the loops. For matching starts and stops, include both feet. For example, add these files for the forward walk.

```text
walk.start.forward.left_foot.glb
walk.start.forward.right_foot.glb
walk.stop.forward.left_foot.glb
walk.stop.forward.right_foot.glb
```

Look for `run.start.` and `run.stop.` in `slots.txt` for the running equivalents. Turns and sprints have their own slots. The `uphill` and `downhill` slots still load but no longer play. Slopes use the same clips as level ground, and the feet follow the ground. Slots starting with `combat.` cover strafe movement. In first person, only backward movement uses them. Every other direction uses `walk.forward`, `run.forward`, `sprint.forward` and `crouch.forward`, as in third person.

</details>

## Conditional animation packs

For a heavier stance and stride **only while a spacesuit is visible**, put the entire set in `spacesuit/`.

```text
Frontier Movement/
  spacesuit/
    idle.standing.glb
    walk.forward.glb
    run.forward.glb
```

When the suit is hidden, the player goes back to their usual animations.

### Multiple sets in one pack

To ship both sets, keep the default files at the top level and put the suit versions in `spacesuit/` with the same filenames. Locomotion chooses [each slot separately](#which-pack-wins), so you can leave out `spacesuit/idle.standing.glb` to share the default idle.

| When the set should play | Subfolder |
| --- | --- |
| A spacesuit is visible | `spacesuit/` |
| Gravity is above 0.02 G and below 0.8 G | `lowGravity/` |
| A [weapon type](#weapon-types) is equipped, even if holstered | `pistol/`, `rifle/`, `shotgun/`, `heavy/`, `melee/` |
| The weapon is drawn or put away | `weaponDrawn/`, `holstered/` |
| The primary weapon slot is empty | `unarmed/` |
| The player is male or female | `male/`, `female/` |
| A plugin reports a [named surface](LOCOMOTION_BUS_SPEC.md#named-surfaces) | `surface.DynamicMud.Deep/` for `DynamicMud.Deep` |

The tool reads one level of subfolders. Separate `spacesuit/` and `lowGravity/` folders create independent sets. To require both conditions, [use a manifest](#combine-conditions-in-a-manifest).

## Build an animation pack

Drag the **parent folder** `Frontier Movement/` onto `osf-locomotion-pack.exe`. The tool writes `frontier_movement.ozzpack` next to it. Distribute just this file.

[Install the pack](../README.md#optional-animation-packs) in `Data/SFSE/Plugins/OSF/Locomotion/Packs/` and restart Starfield.

**Test the set** in third person with your weapon holstered. Stand still, walk straight on level ground for at least eight seconds to get past the start animation, then run. For the suit set, compare the same movements with the suit visible and hidden.

If nothing changes, check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` for your pack ID and warnings. Two packs with the same ID are both skipped.

## Combine conditions in a manifest

For a suit set that only plays in low gravity with the weapon holstered, put all three conditions in the same `when` block.

```json
{ "when": { "spacesuit": true, "lowGravity": true, "weaponDrawn": false } }
```

The [complete manifest](../tools/pack/examples/suit-movement.json) applies this rule to 11 built-in clips covering idle, walking, running, starts and stops. The [manifest guide](../tools/pack/examples/README.md) shows how to build it using a source checkout and a generated motion database.

## Which pack wins?

Locomotion picks the highest-priority match **for each slot**. At equal priority, a suit set beats a default set when the suit is visible. A missing slot falls back to another matching set or the built-in animation. See [priorities and tie rules](../tools/pack/examples/README.md#which-pack-wins).

## Weapon types

A `rifle/` set can play with a rifle holstered. For a rifle strafe set, use slots such as `combat.idle.standing`, `combat.walk.forward` and `combat.run.forward`. To require a drawn rifle, combine `"weaponType": "rifle"` and `"weaponDrawn": true` in [the same condition block](../tools/pack/examples/README.md#conditions). The [drawn pistol example](../tools/pack/examples/pistol-walk.json) uses the same pattern.

### Melee attacks

For third-person attacks that turn the hips with the swing, place an empty file named `MyPack.fullbody` beside `MyPack.ozzpack` and restart the game. This applies only when the pack supplies `combat.idle.standing` for the drawn melee weapon. Starfield poses the whole body while `iAttackState0` is active or the clip sets the integer `bDontAllowBlock` above zero. The latter covers Genesis attacks that leave the attack state at zero. Locomotion waits 200 ms after the last signal to bridge gaps between cuts. Changing weapon or leaving third person cancels that delay. The steering assist for the five original Genesis cuts stays off for these packs.

To drive the swing and its stride together, install `MyPack.melee` alongside the marker. This is an opt-in for the
Genesis player graph. The matching provider uses camera-relative combat travel and can pose the arms on its own
travel clips. When the pack supplies the run loop, Locomotion uses its speed in the requested direction to
select the gait and limit faster native strafes. Releasing movement on the ground blends the standing player
back into the pack's ready stance so the saber keeps its carry through the stop. On wide steps in a
full-body combat run, a planted foot can stay put as the knee bends. Reach limits still release the
foot if the player travels too far away.

A committed attack starts on a new `bTailAttack` lead with the block lock held. The lead selects the light
chain (11, 12, 13), standing power (16), forward power (22) or sprint (17). A shared power tail of 6 never starts a
new attack. The graph's hit marker synchronizes contact. A follow-up can take over before the outgoing free frame.
The movement controller uses the local step from the displayed pose to the next pose and preserves height,
turning and collision. Travel pauses with the pose at the hit marker and resumes as the graph starts recovery.
If consecutive cuts share exactly one planted foot, the controller aligns the two clips over
the entry blend. Both poses must put that ankle below 15 cm with at most 24 cm between its horizontal
positions. Blocked travel is never repaid. Guard, scene, external movement and pose owners take precedence.
An absent or invalid track falls back to the native attack.

#### Free movement during lights

OSFM v2 through v7 opt the matching pack into free movement during the three grounded player lights (leads 11–13).
The graph must allow guard throughout those clips. Keep the original movement exit in the graph, since
advancing it can end a swing before contact. The lead starts the pose, the tail resynchronizes it to
contact and the free frame ends the pose. A cleared windup, guard or an external pose owner releases the light.
The graph still owns the actual attack and its hit events.

OSFM v5 through v7 support independent facing in third person with 360 movement on. The camera can orbit a stationary
character. Outside attacks the body accelerates toward camera-relative movement over 50 ms at up to 720°/s.
The travel axis changes immediately. Turning slows near the target. Guard follows the camera.
Each light turns the whole body toward camera yaw during wind-up, accelerating over 33 ms at up to 1080°/s.
The first pose that reaches contact holds its aim through recovery. The next cut takes fresh aim.
Movement changes and key releases never retarget the swing. After a light, moving turns the body
back toward travel. Committed attacks keep their launch direction, including while the camera
orbits. A stationary heavy uses the initial view. A sprint released just before its lead keeps its last travel axis.

The forward gait uses the travel axis for starts and stops. Changing course sharply under a launch lets
the combat mover brake and redirect the stride. The direction shown by a light comes from world travel
relative to the turning body. The initial step keeps its travel axis while the landing loop uses
body-relative direction so starting a cut while circling does not trigger a second pivot.
Guard uses the camera-facing combat strides. With 360 movement off or the
screen-space hook unavailable, the pack plays with v4 facing.

During a travel-facing carry the last blended contacts drive the same ground solver through
starts, tap-stops, light attacks and their exits. A low boot can plant at 65% contact and release
below 35%, on lift or at its reach limit. A world-space forefoot anchor lets the heel rise.
On a fast descent the solver estimates touchdown from the last two steps of toe travel. Within
65 ms of landing it can lead the incoming toe by up to 7 cm and then brake it. A reversal cancels
that prediction. The solver seats the sole before fitting the terrain and shifts the hips laterally by up to 2 cm.
During a fast change of body heading it keeps one support, favoring the inside foot on a tie,
rolls the heel and clears the free boot. It favors a new support beyond 14 cm of correction.
During hit holds the ball stays put until lift, loss of contact, reach or a 25 cm limit.
The boot catches its world heading on the same tick as the ball. A flat heel resists
turning. As it lifts, the boot pivots toward the clip with up to 0.70 radians of correction.
On release the heading correction eases back to zero with a 90 ms damping half-life.
Only angular velocity toward the clip can carry over, up to 4 radians per second.
The departing boot also inherits the position correction velocity needed to leave the plant smoothly.
The pivot reads the actual actor turn, independently of the camera and
animated spins. The mover and attack clocks keep their existing authority.

For the private 441-frame capture, run `osf-locomotion-footlock-test --replay-saber <bones_20261230_143059.bin>`.
This replays the recorded pre-IK legs through the production solver on level ground with estimated
contacts from lock flags. It scores toe motion, landing and takeoff. It cannot evaluate new source
clips or steering because the original pre-IK poses and root path are inputs to the replay.

OSFM v4 through v7 use full-body poses for the complete light chain (11–13). The travel step supplies local velocity during
starts, turns and stops. At steady pace the mover supplies it. The sampler interpolates between
adjacent sectors, then between ready, walk and run at their authored speeds. It blends the complete
pose and both foot contacts before ground IK. In v4 and v5 the opener blends from frame 0.75 through frame 6. The return cut starts
its blend at the graph entry (frame 1.5), reaching full weight at the left plant on frame 5 ahead of contact at 7.
On a moving v5 A-to-B handoff, the left boot releases after frame 1.5 and can plant again at B5.
The release fades in from 0.10 to 0.50 m/s so stationary cuts retain their contact curves.
The finisher normally blends through frame 3. During a v5 B-to-C chain, B12 matches C0.
The outgoing B phase offsets the incoming pose by up to 1.5 frames. That offset vanishes
by C10, before C11 contact. Late chains after B15 extend the blend as far as C4.5.
If C starts directly from gait or A, it blends from C1.5 to C5.5 and slows the incoming spin
until the hips can clear the previous stance. The body and weapon grip catch up at C11.
Each handoff carries the outgoing pose and retains any
gait already visible in a late recovery. Each cut releases over four frames into the loop aligned to the landing foot.
The spin belongs to the authored skeleton. The camera and travel axes stay independent.
The mover supplies all XY
travel during the strike, even while the hit marker holds. During the last 50 ms of a moving step
under a light, the strafe mover takes the step's world velocity. Otherwise a reversal can slow
again after the push-off. Movement locks, external exit velocity and teleport carry take priority.
A dodge's new block lock discards the light. Guard cancels the strike immediately. The displayed
pose eases toward the authored guard for 150 ms and gives the arms back to the native block over
the next 120 ms. This keeps the graph's outgoing swing out of the transition. In a large stance change
the higher foot steps first. With camera-facing footwork the second cut uses its left ankle as support at contact and the third
lands on the right. Each ankle stays pinned in world space through a held hit marker and releases
as the boot lifts.

In v6 and v7 each light specifies its own entry window and which feet must be free during a direct follow-up.
Release fades in from 0.10 to 0.50 m/s. Any turn into a spin is already in the samples. A second
HitFrame shares the first hit's aim and recovery clock. It neither relaunches the attack nor
generates an extra strike. The graph dispatches both hits. If 360 movement is off, the contact
weights pick the supporting foot around each impact. A v7 single-hit finisher with a measured spin,
frame 11 impact, zero entry start and no transfer mask can use the original single-saber
handoff when its ready COM starts at the preceding B12 pose. The same adjusted
frame drives the pose, grip, movement speed lookup and published attack phase.

In v7 each cut also supplies one speed curve across the 17 tracks. While steering a grounded light,
the mover multiplies the walk or jog velocity by the average pace over the upcoming simulation tick.
It samples from the displayed frame so a held contact keeps its impact speed, and a marker jump
never triggers catch-up travel. A scripted start or turn uses the same factor on its own displacement.
Pose selection, landing phase and steering use the underlying gait. Capsule feedback and release
braking use physical speed. Releasing input, guarding or dodging ends the speed override. Standing
attacks add no displacement. Sprint and power cuts retain their own paths.

For v6 and v7, integrate the clockwise heading of the hip axis on the ready track up to the first hit.
A net turn of at least 270° identifies a spin. Distribute steering over the remaining windup.
If the initial aim error would add over 108° in the spin direction, take the equivalent path around
the other side. Track changes to the endpoint across the angle wrap. Movement still uses the
camera-relative stick. A native dodge taking over a full-body carry or light gets a 110 ms
release of the displayed arms and legs, even if the matching bank normally owns only the legs.
The graph can move the actor immediately. An external pose owner retains its own handoff rules.

Run `osf-locomotion-pack-test <path.melee>` from this checkout with the combat rig available.
It checks the moving A-to-B handoff through foot IK at 60 Hz, the direct spin at four frame rates,
the ordinary chain, its cancels and the landing phases. The synthetic forward run assumes level ground
and steady 3.83 m/s travel. The character bus test checks steering and controller travel separately.
For v6 and v7 the test also exercises late transitions, skipped middle cuts, second hits, guard lengths,
malformed timing data and committed travel on both rigs. At 60 Hz it checks a first step under
10 cm after each plant releases in the fully weighted part of each directional cut.
For v7 the mover must follow each exported root within 1 mm on level ground at 30, 60, 120 and 144 Hz.

For B and C in v3, and all lights in v2, the regular combat matcher and travel steps supply the legs.
After foot IK, compensate C_Spine and C_Waist for the difference between the moving COM and the attack COM.
The arm pose carries the wrist-relative grip. No light stride or plant correction enters the controller.
Standing power, moving power and sprint attacks (16, 22 and 17) retain the full-body path above.
All three advance at the weapon rate of 1.25×. The sprint uses the hit and release keys from its
own clip. Entry takes 85 ms, extended to 150 ms for v6 and v7 sprints with at least 200 ms from lead to
contact. These sprint tracks retain their authored pose through the last recovery key. The next gait takes
over directly from the displayed landing with the grounded ankle and toe clearance guards for
160 ms. Mixing the vanilla sprint into those last keys can pull a planted boot through the floor.
If a graph interruption gives control
back to Starfield before the matcher resumes, blend out from the last attack pose over 140 ms.
OSFM v1 continues to use it for all six.

#### Travel transitions

A matching optional `MyPack.steps` adds short full-body starts, stops and direction or gait changes for
the same drawn melee set. Input stays camera-relative. The transition matches the current vector from
left to right ankle against both support poses. Ties use the lower ankle or trailing leg. Successive root
samples set horizontal travel. For a change while moving, the low support ankle keeps its outgoing world
position through the first two frames. The pin fades out by 180 ms or releases as the boot rises.
The matcher keeps running through the handoff. The transition supplies joint rotations, COM and both contact
curves before terrain and foot IK. New input can redirect a step immediately. Attacks, air, crouch and
external movement take priority. A missing or rejected file leaves regular locomotion and attacks intact.

With the Survivor single saber drawn in third-person 360° travel, a sharp change within the same gait
can pair two existing steps. `TravelPivot` requires a 45° change against recent intent and at least
67.5° against incoming motion. The minimum entry speeds are 0.8 m/s walking, 1.6 running and 2.5 sprinting.
Braking starts on release. A quick key change or stick crossing retains intent for up to 80 ms.

The outgoing step starts forward and turns toward the nearest 90°, 135° or 180° sector. Its partner
starts in the opposite sector relative to the new heading and lands forward. Sprint uses running
side or back poses between the sprint strides. Both steps use the same support foot, chosen from a single
world pin or the ankle match. The incoming speed comes from capsule travel when available. Blend the two
root deltas in world space once, ease facing over the same intervals and land on the partner's gait phase.
A further change over 35° drops the paired displacement immediately and fades the pose over 80 ms.
Releasing during a turn brakes along its current velocity. Guard and attack input interrupt the turn.
The other packs, camera-facing movement and the OSFT format are unchanged.

When a second input interrupts a step, pick support from the outgoing body pose. The matcher's own
history must stay separate because it continues evaluating the hidden gait. Blend the last step pose
and both contact weights into the replacement over 150 ms, before the light attack and terrain passes.
A launch cut short in its first 160 ms brakes toward the ready stance with travel scaled by the
current momentum. An early reversal pushes off in the new direction. On a stop the matching ready
loop takes over underneath the last plant. Unless the brake was phase matched, keep the final
plant for four frames and ease into idle over three more at 30 fps. This adds no root travel and
new input can interrupt the settle immediately. During a light attack, limit
changes in the velocity used to select the directional pose to 38 m/s². This keeps opposite strides
from swapping in a single tick. Controller travel and hit timing still follow their original clocks.
While walking with a step-enabled weapon, keep the matching directional loop from the same provider
as the ready pose. This preserves the saber carry when the finisher releases its last foot plant.

Where extra entry phases are available, compare both ankle positions relative to the hips, including their
height. With at most 12 cm RMS entry error the matched step controls the pose through the final interval.
Its own contacts handle lift-off and landing. There is no extra outgoing pin or crossfade into a different
stride. A distant match during an interruption keeps the usual blend and support pin.

For matched brakes the runtime compares each requested root interval with capsule travel along that
interval's world direction. The controller can shorten a decelerating step even on open ground. Only
small, aligned differences carry into the next interval, at most 3 cm. The speed adjustment is limited
to 20 percent of the current sample and 0.8 m/s. A blocked or deflected interval clears the correction.
Interruptions, long simulation gaps and the end of the track discard any remaining difference. The
previewer shows the authored curve. Terrain IK and collision stay active in the game. On arrival at
ready after a phase-matched brake, the last plant blends out over two 30 Hz intervals. This pose carries
no movement request and a new input interrupts it immediately.

OSFT is little-endian. Its header contains `OSFT`, then version, joint count and record count as three uint32
values, then the same 32-byte joint names as OSFM. There are 20 states. State 0 is ready, 1–8 walk and
9–16 run clockwise from forward. States 17–19 sprint forward, forward right and forward left. Every ordered
pair of different states has two required records. Each v1 record starts with four uint32 values (from, to, support 0 left or 1 right,
frame count), a float32 landing phase in [0, 1), three float32 values for the initial ankle vector in actor
space, and 30 Hz samples of root XY, two foot weights, COM XYZ and 71 parent-local xyzw rotations
(291 float32 values per sample). Root starts at zero, in metres with +Y forward. Clips and the reference
viewer are generated together in OSF Melee from the same supplied poses. While the step fully covers the
primary loop, its clock is aligned so the opposite foot receives the weight at the authored phase.

Version 2 inserts a uint32 phase tag after frame count and three float32 values for the initial ankle
midpoint relative to the hips after the ankle vector. A zero tag identifies each of the 760 required records.
Additional tags are one plus the source frame index, unique per ordered state pair, in the range 1–128.
The file accepts up to 2,048 additional records. Sample layout is unchanged. The single-saber pack adds
366 phases for sprint stops and same-direction run-to-walk changes. Older v1 files keep their original
two-support selection.

#### Attack pose for contact

`OSF_ReadMeleePoseV1` in `include/OSF/MeleePoseAPI.h` copies the last completed third-person attack.
The sequence stays constant from entry through the hit marker until release. A linked attack gets
a fresh sequence. A cancellation, model change, world reset or 150 ms without a fresh compose
invalidates the sample. Consumers must match the equipped weapon and sample its actual transform.
The optional export leaves the size of the existing character bus unchanged.

#### Attack data

The private exporter in OSF Melee reads the final AF and AFX aliases and both player rigs. All OSFM versions are little-endian.
The header contains the four bytes `OSFM`, version 1 through 7, bone count and clip count (three uint32 values), followed by
32-byte NUL-padded names in `kDrivenLocomotionBones` order. Each clip has five uint32 values (audience 1 male or
2 female, lead, sample count, hit frame, free frame) and a float32 rate of 30. Each sample has 296 float32 values
in order, root XY, COM XYZ, wrist-relative grip XYZ and xyzw, then 71 local xyzw rotations. Distances use metres,
+Y forward. After the last clip, v3 appends 17 shared tracks for lead 11. Versions 4 through 7 append all
three sets in lead order. Both audiences must agree on hit and release. Versions 3 through 5 use these fixed frames.

| Lead | Hit | Release | Samples per track |
|---|---:|---:|---:|
| 11 | 12 | 30 | 31 |
| 12 | 7 | 24 | 25 |
| 13 | 11 | 29 | 30 |

Each set follows the first 17 travel states. Each track contains one float32 landing phase in [0,1)
and OSFT StepFrame samples with root XY, contact weights, COM and rotations. Divide the final
displacement by the equivalent travel time in seconds to recover its nominal speed. Through v6 this is
the track duration. After the third set v4 and v5
end with 21 guard-entry samples, each in the same 296-float layout as a regular attack frame.

Versions 6 and 7 take each light's first hit and release from the matching clips. Each of the three
sets starts with a 16-byte record before the first landing phase.

| Field | Type | Constraint |
|---|---|---|
| Entry start and end | Two float32 frames | Start at or above zero, end after start and no later than the first hit |
| Release mask | uint32 | Bit 0 frees the left foot and bit 1 the right. Zero on the opener. Applies only from the preceding cut. |
| Second hit | uint32 | Zero or a frame after the first hit. The last hit leaves at least four frames before release. |

Version 7 inserts release frame + 1 float32 values immediately after each 16-byte record and before
the first landing phase. These are cumulative frames of travel at nominal speed. Start at zero,
advance by 0.20 to 1.30 per interval and use 1.0 for the first and last intervals. Divide the final
value by 30 to get equivalent travel time. Each root key must match its nominal velocity times
the corresponding travel value divided by 30 within 1 mm. Interpolate linearly between keys.

Each track contains release frame + 1 samples. Root paths start at zero and travel at most 8 m/s per
interval. Cumulative travel may exceed 4 m on long cuts. The third set is followed by a uint32 guard
sample count (10–90) and that many attack frames. The 270 ms guard bridge interpolates up through key 9.
Keep the same 71-bone order and 30 Hz sampling across the clips, directional tracks and guard.

Regenerate with the graph files. Do not combine tracks from different moveset revisions.
