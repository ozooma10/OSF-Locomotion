# Make an animation pack

Use this tool to replace the default movement set, add sets for specific game states or do both in one pack. All you need is this tool folder and your [exported GLBs](#prepare-the-animation).

## Organize your sets

Name a folder after your pack. Put the default set directly inside. For a heavier idle, walk and run while a spacesuit is visible, put the suit versions in `spacesuit/` with the same filenames.

```text
Frontier Movement/
  idle.standing.glb
  walk.forward.glb
  run.forward.glb
  spacesuit/
    idle.standing.glb
    walk.forward.glb
    run.forward.glb
```

For a suit-only pack, keep just the `spacesuit/` subfolder inside `Frontier Movement/`. When the suit is hidden, the usual animations return.

Each filename matches a slot in `slots.txt`. Use that list to check which clips loop and to add starts, stops, turns or other movements. Slots starting with `combat.` play while strafing. Any slot you omit keeps its next matching animation.

## Limit a replacement

Use one subfolder per condition. The tool reads only the first level of subfolders.

| Subfolder | Applies to |
| --- | --- |
| `male`, `female` | Player sex |
| `pistol`, `rifle`, `shotgun`, `heavy`, `melee` | Equipped weapon, even when holstered |
| `unarmed` | Empty primary weapon slot |
| `weaponDrawn`, `holstered` | Weapon drawn or put away |
| `spacesuit` | A visible spacesuit |
| `lowGravity` | Above 0.02 G and below 0.8 G |
| `surface.Provider.State` | Named surface from a plugin using the OSF Locomotion API v1 |

For a named surface, put the set under `surface.DynamicMud.Deep/` if the provider reports `DynamicMud.Deep`. Use the provider's name with letters, digits, underscores or hyphens in dot-separated segments, up to 63 ASCII bytes. Case is ignored.

To require several conditions at once or set priorities, use the [manifest workflow](https://github.com/ozooma10/OSF-Locomotion/blob/main/docs/ANIMATION_PACKS.md#combine-conditions-in-a-manifest). It requires a source checkout and a motion database.

## Build and install

1. Drag the **parent folder** `Frontier Movement/` onto `osf-locomotion-pack.exe`.
2. Find `frontier_movement.ozzpack` next to the folder. This file contains all your sets.
3. Put it in `Data/SFSE/Plugins/OSF/Locomotion/Packs/` and restart Starfield.

## Prepare the animation

- Use the Starfield human skeleton with its original bone names. `rig.glb` contains every bone you need. The tool uses `skeleton.glb`, so keep that file next to it.
- Animate the distance traveled on `Root`. The tool reads speed and turning from it, then removes it for playback. Keep `COM` above `Root`. A walk with no `Root` movement is rejected.
- Put the first key on frame 0. In a loop, the last frame must repeat the first.
- Export one animation per GLB.

In Blender, import `rig.glb` and export with the default glTF settings. The character faces +Y, so a forward walk moves `Root` toward +Y. These steps were tested with Blender 5.1.

The tool prints the speed, distance and turn it found for each clip. Check that they match your animation. If something is wrong, it names the file and the problem, and leaves any earlier pack in place.

## If it does not show up in game

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` for your pack ID. Compare the idle, walk and run in third person with the suit visible and hidden. Walk straight on level ground for at least eight seconds so the walk start finishes and the loop plays.
