# Compatibility checks

Use the same save, camera settings, bindings and route for each comparison. Start with the other mod alone, then enable the OSF Locomotion release. Record both versions, the preset and the first action that produces a difference. The [workbench](WORKBENCH.md) covers repeatable input sequences. These checks cover behavior that needs a person, physical hardware or another mod.

## Who controls movement?

- Locomotion logs when **Stride** (`DyMC.dll`) loads and keeps its own 360° controller enabled. If Stride controls facing, disable **360 movement** in OSF Settings or set `DirectionalMovement = false`.
- If another mod supplies slide animations, turn off **Slides** ([Combat slides](../README.md#combat-slides)) or set `SlideAnimations = false`. Leave **Combat footwork** at your preferred setting.
- An **OSF Animation** scene that controls the lower body, pins the root or locks player input takes priority. Compare a full-body scene with an unlocked upper-body overlay. The overlay should leave movement available.
- For **traversal plugins**, use [exclusive actions](LOCOMOTION_BUS_SPEC.md#exclusive-full-body-actions) for full-body control. Test a higher-priority takeover, a rejected second action, and a normal exit. Check that only the normal exit carries momentum. Use cooperative leases for individual joints.
- Use a single **camera mod** for shoulder swap, field of view and zoom. Check for doubled lean and conflicting keys.

## Manual test cases

| Area | Try | Watch for |
| --- | --- | --- |
| Keyboard and gamepad | Remap movement, swap jump and interact, reconnect the pad, then sweep the stick slowly. | Old bindings still firing, duplicate actions or a missing walk range. |
| Game speed rules | Hold sprint during forced walking. Repeat with a speed modifier, moving forward, backward and sideways. | Sprint bypassing the restriction, unexpected stalls or different speeds by heading. |
| Combat slides | With Gymnastics rank 1 and motion matching on, sprint and press Sneak. Try all four combinations of Slides and Combat footwork, holstered and drawn. Change the slide option mid-slide, then slide again. | A change before the next slide, a locked heading with OSF slides off, or the wrong footwork after recovery. |
| Slide interruptions and cover | Try hold and toggle sprint, cancel a slide, pause mid-slide, then enter and exit high and low cover from both sides. | A pose ending early, feet sticking or a delayed return to the chosen gait. |
| Airborne movement | Open Favorites during a jump, change input, then close it. Repeat near a ledge and during a sustained hover. | Extra speed, missed input, redirected mantles or foot planting before landing. |
| Camera and saves | Enter a seat, cockpit, dialogue, scanner and workbench. Change view, quickload and switch characters. | Stale heading, lost pitch or zoom, unexpected orbit or controls requiring a second keypress. |
| Props and aiming | Use a helmet, aid or food animation at rest and while moving. Raise, aim, reload and holster with each camera shoulder. | Hands leaving the prop, a grip that corrects only on the second aim or a lower-body pop. |
| Clothing and terrain | Compare clothing and a spacesuit on stairs, slopes, tight turns and wall approaches. | Arms clipping the torso, foot sliding, extra footsteps and the camera entering the character. |
| Obstacles | With a holstered weapon, sprint at a wall, slide along it diagonally, hold into a corner, back out and pass through a doorway. Try a low railing, a step and a mantle with and without a traversal plugin. | Continued running in place, an arm catching on the edge, a brace on stairs, delayed release or a blocked mantle. Repeat during slow time. |
| Frame time | Repeat a crowded route near clutter with and without the release. Keep CSV recording off. | Repeated spikes or a change in median or p95 frame time. [Profile](PROFILING.md) the affected section separately. |

For a report, include the plugin log and a short clip showing the transition. The [1.0.0 results](VALIDATION.md) describe which cases were observed in game.

## Why these cases

The [Stride discussions](https://www.nexusmods.com/starfield/mods/18791?tab=posts) and [bug reports](https://www.nexusmods.com/starfield/mods/18791?tab=bugs) suggest compatibility cases to test in Starfield. Reproduce each issue with OSF before reporting it as an OSF bug.
