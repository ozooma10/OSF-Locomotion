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

### Full-body melee attacks

For third-person attacks that turn the hips with the swing, place an empty file named `MyPack.fullbody` beside `MyPack.ozzpack` and restart the game. This applies only when the pack supplies `combat.idle.standing` for the drawn melee weapon. Starfield poses the whole body while `iAttackState0` is active or the clip sets the integer `bDontAllowBlock` above zero. The latter covers Genesis attacks that leave the attack state at zero. Locomotion waits 200 ms after the last signal to bridge gaps between cuts. Changing weapon or leaving third person cancels that delay. The steering assist for the five original Genesis cuts stays off for these packs.
