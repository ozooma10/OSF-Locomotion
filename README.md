# OSF Locomotion

A third-person movement overhaul for Starfield, and a framework other mods can build on.

OSF Locomotion uses motion matching to pick the animation that best fits your character's speed, direction and foot placement. Starts, stops, turns and landings blend continuously and keep your feet planted.

## What it adds

- **Motion-matched movement** for walking, jogging, sprinting, pivots and stops.
- **360° movement** in any direction relative to the camera, including with a lowered weapon.
- **Combat footwork** while moving with a drawn weapon.
- **Slides** feet first when holstered, or on your knees with a weapon drawn.
- **Jumps, landings and wall bracing** that carry your momentum.
- **[Movement styles and speeds](#movement-speed-and-style).** Choose Natural, Snappy or Weighted, with matched, vanilla, fast-sprint or custom speeds.
- **[Body tuning](#body-movement)** for turn lean, weight transfer, slope posture, head tracking and spacesuit arm clearance.

You can turn features on and off independently. You can also [install animation packs](#optional-animation-packs) or [make your own](#for-mod-authors).

## Install or update

Requires [SFSE](https://www.nexusmods.com/starfield/mods/106) and [Address Library for SFSE Plugins](https://www.nexusmods.com/starfield/mods/3256).

1. Install the ZIP with a mod manager or copy its `SFSE` folder into `Starfield/Data`.
2. Launch through SFSE, load a save and switch to third person.

[OSF Settings](https://www.nexusmods.com/starfield/mods/18326) adds an optional in-game settings menu.

## Compatibility

- **Stride and other 360° movement mods** — If another mod controls facing, turn off **360 movement** (`DirectionalMovement = false`). Locomotion leaves it enabled until you change it.
- **Slide replacers** — Turn off **Slides** (`SlideAnimations = false`) to use another mod's slides. You can leave **Combat footwork** on.
- **OSF Animation** — Locomotion yields when a scene takes control of your character and resumes when the scene ends.
- **Camera mods** — If zoom, shoulder swap or lean happens twice, check for overlapping controls and assign each action to one mod.

## Settings

Open **Mod Settings → OSF Locomotion** to make changes in game. Menu values take precedence over `Data/SFSE/Plugins/OSF Locomotion.ini`. Without OSF Settings, edit the INI before launch.

### Shortcuts

**Toggle locomotion** and **Cycle movement style** start unbound. Assign them in **Shortcuts** or **Controls** with OSF Settings. Without it, set `LocomotionToggleKey` and `PresetToggleKey` under `[General]` in the INI. Use Windows virtual-key codes or `0` to leave a shortcut unbound.

### Movement speed and style

**Movement speed** sets your pace with 360° movement and motion matching enabled.

| Movement speed | Walk / jog / sprint (m/s) | When to use it |
| --- | --- | --- |
| Matched | 1.69 / 3.83 / 5.98 | Use the natural pace of the animations. |
| FastSprint (default) | 1.69 / 3.83 / 7.75 | Keep the Matched walk and jog with a faster sprint for open terrain. |
| Vanilla | 1.09 / 5.00 / 7.75 | Keep Starfield's original travel speeds. |
| Custom | Set Walk, Jog, and Sprint below | Mix speeds. Switching profiles keeps your custom values for later. |

**Movement style** changes how you reach speed, turn and stop. All three styles share the cruising speeds you choose above.

| Style | How it feels | Walk stop | Jog stop | Sprint stop |
| --- | --- | ---: | ---: | ---: |
| Snappy | Quick starts, tight cuts and a short braking step. | 0.08 m | 0.30 m | 0.59 m |
| Natural (default) | Smooth starts, turns and stops follow the timing of the animations from Unreal's Game Animation Sample (GASP). | 0.32 m | 0.97 m | 2.31 m |
| Weighted | Builds speed gradually, leans into wider turns and carries the most momentum after release. | 0.36 m | 1.22 m | 2.72 m |

The distances come from releasing movement at full **Matched** speed on level ground in a 60 Hz offline test with default tuning. For the closest fit to the source animations, use **Matched + Natural**.

Natural was called Responsive in earlier versions. Your saved selection and existing `Preset = Responsive` INI entry still work.

During a stop, pivot or landing, speed and style changes take effect once the animation ends.

### INI keys and defaults

| OSF Settings | INI key under `[General]` | Default |
| --- | --- | --- |
| Enable OSF Locomotion | `Enabled` | `true` |
| Movement style | `Preset` | `Natural` |
| Movement speed | `SpeedProfile` | `FastSprint` |
| 360 movement | `DirectionalMovement` | `true` |
| 360 with lowered weapon | `LoweredWeapon360` | `true` |
| Motion matching | `MotionMatching` | `true` |
| Combat footwork | `CombatLocomotion` | `true` |
| Slides | `SlideAnimations` | `true` |
| Jumps and landings | `JumpAnimations` | `true` |
| Wall bracing | `WallBracing` | `true` |
| Walk speed override (INI only, 1.00–2.60 m/s or `0` = auto) | `WalkSpeedMps` | `auto` |

- Turn off **360 movement** for camera-facing movement with the new animations.
- Turn off **Motion matching** to keep 360° movement with vanilla animations. This hides **Animations** and **Advanced** but preserves your settings.
- With **Wall bracing** enabled, you raise both hands when you run into a wall with your weapon holstered.

### Custom speeds

Choose **Custom** under **Movement speed** to adjust each speed in steps of 0.01 m/s. Switching profiles keeps your custom values.

| Control | INI key under `[General]` | Range (m/s) | Default |
| --- | --- | --- | --- |
| Walk speed | `CustomWalkMps` | 0.70–1.90 | 1.69 |
| Jog speed | `CustomJogMps` | 3.50–5.40 | 3.83 |
| Sprint speed | `CustomSprintMps` | 5.75–10.00 | 5.98 |

`WalkSpeedMps` overrides walking speed for all profiles except Custom. Set it to `0` or comment it out to use the profile default.

### Advanced tuning

Enable **Advanced → Show advanced tuning** in OSF Settings. Percentages default to 100% and change in steps of 5. Omit the `%` in the INI.

#### Movement

These sliders adjust the selected style during grounded 360° movement with motion matching.

| Control | INI key under `[General]` | Range | Higher values |
| --- | --- | --- | --- |
| Acceleration | `AccelerationPct` | 85–115% | Reach speed sooner |
| Stopping distance | `StopDistancePct` | 95–120% | Travel farther after release |
| Turn responsiveness | `TurnResponsePct` | 85–115% | Change direction sooner when walking and jogging |
| Sprint turning | `SprintTurnPct` | 90–110% | Take tighter sprint curves |

#### Body movement

Lower **Arm spread** to bring the arms closer to the body. Setting a slider to 0% removes the added motion without affecting foot placement or the base animation.

| Control | INI key under `[General]` | Range | What changes |
| --- | --- | --- | --- |
| Arm spread | `ArmCarriageDeg` | −6° to +6° | Arm angle in clothing and suits |
| Spacesuit arm clearance | `SuitClearancePct` | 75–125% | Extra arm room with a visible suit |
| Turn lean | `TurnLeanPct` | 0–125% | Sideways lean into turns |
| Start and stop lean | `AccelLeanPct` | 0–125% | Forward and backward lean when changing speed |
| Weight transfer | `WeightTransferPct` | 0–105% | Hip dip on steps, stops and landings |
| Slope posture | `SlopePosturePct` | 0–125% | Upper-body balance on hills and stairs |
| Head tracking | `CameraLookPct` | 0–100% | Camera-driven head and chest turns. Looking into turns and following other mods’ targets still work. |

At 100%, both lean sliders use the selected style's default. Snappy applies 15% less lean and Weighted applies 10% more than Natural.

Weight transfer and slope posture multiply `PelvisDynamicsScale` and `SlopePostureScale` in `[Tuning]`, up to a limit of 2. A scale of `0` disables that adjustment.

## Optional animation packs

Install each add-on as a separate mod. Put its `.ozzpack` file directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`. Keep the original `Locomotion.ozzpack` one folder above. Restart Starfield after adding, updating or removing packs.

Packs can replace individual animations based on player sex, visible spacesuit, gravity, weapon or a surface supplied by a plugin. The highest-priority [matching pack](docs/ANIMATION_PACKS.md#which-pack-wins) wins for each animation. If two packs share an ID, both are skipped. Check `OSF Locomotion.log` for pack IDs and warnings.

## If movement looks unchanged

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` after loading a save. Look for `Verified Locomotion.ozzpack`, `Gameplay ready` and `Bound player rig`.

- **No log** - Enable the mod and launch through SFSE.
- **Pack verification failed** - Reinstall the DLL and `Locomotion.ozzpack` from the same release.
- **Missing settings** - Check that OSF Settings is installed and your mod manager loads the matching `SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json`.
- **Missing or vanilla slides** - With Gymnastics rank 1, sprint on level ground and press Sneak. If you see the vanilla slide, check **Enable OSF Locomotion**, **Motion matching** and **Slides**.

Hands and helmets can clip through walls in tight spaces. Feet may slide slightly when stopping at very low speeds.

When reporting a problem, include the log, game version, style, speed profile, input device and steps to reproduce. A short clip helps.

## For mod authors

- **[Animation packs](docs/ANIMATION_PACKS.md)** — Drag a folder of GLBs onto the [standalone tool](tools/pack/README.md) or write a manifest to combine conditions and set priorities.
- **[OSF Locomotion API](docs/LOCOMOTION_BUS_SPEC.md)** — Read player state, probe terrain, supply surfaces and look targets, control movement and actions, or [edit the final pose and read world transforms](docs/LOCOMOTION_BUS_SPEC.md#compose-callbacks) from an SFSE plugin.
- **[Advanced API guide](docs/LOCOMOTION_API_ADVANCED.md)** — Learn how plugins share control, when pose changes take effect and how to handle interruptions and world resets.

To build or test Locomotion itself, see the [development guide](docs/internal/DEVELOPMENT.md).
