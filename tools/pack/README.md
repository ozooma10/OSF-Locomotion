# Make an animation pack

Replace OSF Locomotion's animations with your own GLB files. You need only this folder, not the source code.

1. Make a folder named after your pack, such as `My Walk`.
2. Name each animation after the slot it replaces and put it inside. For the normal walk, use `walk.forward.glb`. `slots.txt` lists every slot, the built-in clip it replaces and whether it loops.
3. Drag the folder onto `osf-locomotion-pack.exe`.

The tool writes `my_walk.ozzpack` next to your folder. Put that file in `Data/SFSE/Plugins/OSF/Locomotion/Packs/` and restart Starfield. Slots you leave out keep their current animations.

## Limit a replacement

Animations directly in the folder apply to everyone. Use these subfolders for anything more specific:

| Subfolder | Applies to |
| --- | --- |
| `male`, `female` | Player sex |
| `pistol`, `rifle`, `shotgun`, `heavy`, `melee`, `unarmed` | Equipped weapon, even when holstered |
| `weaponDrawn`, `holstered` | Weapon drawn or put away |
| `spacesuit` | A visible spacesuit |
| `lowGravity` | Low gravity |
| `surface.Provider.State` | Named surface from a plugin using Locomotion API v1.4 |

```text
My Walk/
  walk.forward.glb
  female/
    walk.forward.glb
    run.forward.glb
```

A surface provider can supply its own name. For example, put a replacement at `My Walk/surface.DynamicMud.Deep/walk.forward.glb` to match `DynamicMud.Deep`. Match the provider's name using letters, digits, underscores or hyphens in dot-separated segments, up to 63 ASCII bytes. Case is ignored. Without that active context the ordinary packs remain in effect. Use the parent pack folder as input.

Slots starting with `combat.` play while strafing with a weapon. The others play during normal movement.

## Prepare the animation

- Use the Starfield human skeleton with its original bone names. `rig.glb` contains every bone you need. The tool uses `skeleton.glb`, so keep that file next to it.
- Animate the distance traveled on `Root`. The tool reads speed and turning from it, then removes it for playback. Keep `COM` above `Root`. A walk with no `Root` movement is rejected.
- Put the first key on frame 0. In a loop, the last frame must repeat the first.
- Export one animation per GLB.

In Blender, import `rig.glb` and export with the default glTF settings. The character faces +Y, so a forward walk moves `Root` toward +Y. These steps were tested with Blender 5.1.

The tool prints the speed, distance and turn it found for each clip. Check that they match your animation. If something is wrong, it names the file and the problem, and leaves any earlier pack in place.

## If it does not show up in game

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` for your pack ID. Test `walk.forward` by walking straight on level ground in third person for at least eight seconds, because the walk start plays first.

For priorities or combined conditions, see the [animation pack guide](https://github.com/ozooma10/OSF-Locomotion/blob/main/docs/ANIMATION_PACKS.md#build-an-animation-pack).
