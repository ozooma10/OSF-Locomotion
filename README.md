# OSF Locomotion

A third-person movement overhaul for Starfield, and a framework other mods can build on.

OSF Locomotion uses motion matching. Each frame, it picks the animation that best fits your character's speed, direction and foot placement. Starts, stops, turns and landings blend continuously and keep your feet planted.

## What it adds

- **Motion-matched movement** for walking, jogging, sprinting, pivots and stops.
- **360° movement** in any direction relative to the camera, including with a lowered weapon.
- **Combat footwork** while moving with a drawn weapon.
- **[Slides](#combat-slides)** feet first when holstered, or on your knees with a weapon drawn.
- **Jumps, landings and wall bracing** that carry your momentum.
- **[Movement styles and speeds](#movement-speed-and-style).** Choose Responsive, Snappy or Weighted, with matched, vanilla, fast-sprint or custom speeds.
- **[Body tuning](#body-movement)** for turn lean, weight transfer, slope posture, head tracking and spacesuit arm clearance.

Each feature can be turned off separately.

## Build on it

- **[Animation packs](#optional-animation-packs)** replace any animation without code. Drag a folder of GLB files onto the pack tool. A pack can apply by player sex, weapon type, drawn or holstered weapon, visible spacesuit, low gravity or a named surface.
- **The [Character Bus](docs/LOCOMOTION_BUS_SPEC.md)** gives SFSE plugins a versioned C++ API. Plugins can read player state, cast rays and spheres, apply surfaces that change speed and animations, take over the body for full-body actions, supply look targets and edit the pose.


## Install or update

Requires **Starfield 1.16.244.0 (Steam)**, [SFSE](https://www.nexusmods.com/starfield/mods/106) and [Address Library for SFSE Plugins](https://www.nexusmods.com/starfield/mods/3256). Other game versions keep vanilla movement.

1. If updating, back up your INI and remove the old version.
2. Install the ZIP with a mod manager or copy its `SFSE` folder into `Starfield/Data`. Reapply any edits to the new INI.
3. Launch through SFSE, load a save and switch to third person.

### Optional mods

- [OSF Settings](https://www.nexusmods.com/starfield/mods/18326) adds an in-game menu and shortcut bindings.
- **OSF Animation** takes control during scenes that move the player. Locomotion resumes afterward.
- If **Stride** or another mod handles facing, turn off **360 movement** in Locomotion.

## Combat slides

Unlock **Gymnastics rank 1**, then press **Sneak** while sprinting on level ground in third person.

With 360° movement on, you slide feet first with a holstered weapon and on your knees with a drawn weapon. Starfield controls slide distance.

Choose **Mod Settings → OSF Locomotion → Animations → Slides**. This requires **Motion matching** and applies to the next slide.

| What you want | Combat footwork | Slides |
| --- | --- | --- |
| OSF footwork and slides | On | On |
| OSF footwork with Starfield's slides | On | Off |
| Starfield's drawn-weapon footwork with OSF slides | Off | On |
| Starfield's drawn-weapon footwork and slides | Off | Off |

If another mod provides slides, turn off **Slides** or set `SlideAnimations = false` under `[General]`.

## Settings

Open **Mod Settings → OSF Locomotion** to make changes in game. Menu values take precedence over `Data/SFSE/Plugins/OSF Locomotion.ini`. Without OSF Settings, edit the INI before launch.

### Movement speed and style

**Movement speed** sets your pace with 360° movement and motion matching enabled. Starfield still limits speed while aiming or crouching.

| Movement speed | Walk / jog / sprint (m/s) | When to use it |
| --- | --- | --- |
| Matched (default) | 1.69 / 3.83 / 5.98 | Use the natural pace of the animations. |
| Fast Sprint | 1.69 / 3.83 / 7.75 | Keep the Matched walk and jog with a faster sprint for open terrain. |
| Vanilla | 1.09 / 5.00 / 7.75 | Keep Starfield's original travel speeds. |
| Custom | Set Walk, Jog, and Sprint below | Mix speeds. Switching profiles keeps your custom values for later. |

In the INI, use `SpeedProfile = FastSprint` for Fast Sprint.

**Movement style** affects acceleration, turns and stops.

- **Responsive** (default) carries momentum through turns. A straight sprint stop takes about 2.3 m on level ground at Matched speed.
- **Snappy** gives you the quickest starts and shortest stops.
- **Weighted** accelerates more slowly and stops sooner than Responsive when jogging.

During a stop, pivot or landing, speed and style changes take effect once the animation ends.

### INI keys and defaults

| OSF Settings | INI key under `[General]` | Default |
| --- | --- | --- |
| Enable OSF Locomotion | `Enabled` | `true` |
| Movement style | `Preset` | `Responsive` |
| Movement speed | `SpeedProfile` | `Matched` |
| 360 movement | `DirectionalMovement` | `true` |
| 360 with lowered weapon (requires 360 movement) | `LoweredWeapon360` | `true` |
| Motion matching | `MotionMatching` | `true` |
| Combat footwork | `CombatLocomotion` | `true` |
| [Slides](#combat-slides) | `SlideAnimations` | `true` |
| Jumps and landings | `JumpAnimations` | `true` |
| Wall bracing | `WallBracing` | `true` |
| Walk speed override (INI only, 1.00–2.60 m/s or `0` = auto) | `WalkSpeedMps` | `auto` |

- Turn off **360 movement** for camera-facing movement with the new animations.
- Turn off **Motion matching** to keep 360° movement with vanilla animations. This hides **Animations** and **Advanced** but preserves your settings.
- Changes to **Jumps and landings** apply to the next jump or fall.
- With **Wall bracing** enabled, you raise both hands when you run into a wall with your weapon holstered.

### Custom speeds

Choose **Custom** under **Movement speed** to show these sliders.

| Control | INI key under `[General]` | Range (m/s) | Default |
| --- | --- | --- | --- |
| Walk speed | `CustomWalkMps` | 1.09–1.69 | 1.69 |
| Jog speed | `CustomJogMps` | 3.83–5.00 | 3.83 |
| Sprint speed | `CustomSprintMps` | 5.98–7.75 | 5.98 |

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

Weight transfer and slope posture multiply `PelvisDynamicsScale` and `SlopePostureScale` in `[Tuning]`, up to a limit of 2. A scale of `0` disables that adjustment.

### Shortcuts

Both shortcuts start unbound. In OSF Settings, bind them under **Shortcuts** or **Controls**.

- **Toggle locomotion** turns the mod on or off.
- **Cycle movement style** switches between Weighted, Responsive and Snappy.

OSF Settings saves your choices between sessions. If upgrading from INI bindings, rebind them in Controls.

Without OSF Settings, shortcuts affect only the current session. To bind F6 and F8, edit these lines under `[General]`. Use `0` to unbind either key.

```ini
LocomotionToggleKey = 0x75
PresetToggleKey = 0x77
```

## Optional animation packs

Install each add-on as a separate mod. Put its `.ozzpack` file directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`. Keep the original `Locomotion.ozzpack` one folder above. Restart Starfield after adding, updating or removing packs.

Packs can replace individual animations based on player sex, visible spacesuit, gravity or weapon. The highest-priority [matching pack](docs/PLAN.md#conditional-animation-packs) wins for each animation. If two packs share an ID, both are skipped. Check `OSF Locomotion.log` for pack IDs and warnings.

To make a pack, use the [standalone tool](tools/pack/README.md) or follow the [authoring guide](docs/PLAN.md#build-an-animation-pack).

## If movement looks unchanged

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` after loading a save. Look for `Verified Locomotion.ozzpack`, `Gameplay ready` and `Bound player rig`.

- **No log** — Enable the mod and launch through SFSE.
- **Pack verification failed** — Reinstall the DLL and `Locomotion.ozzpack` from the same release.
- **Missing settings** — Check that OSF Settings is installed and your mod manager loads the matching `SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json`.
- **Vanilla slides** — Check **Enable OSF Locomotion**, **Motion matching** and **Slides**, then try another slide.

Hands and helmets can clip through walls in tight spaces. Feet may slide slightly when stopping at very low speeds.

When reporting a problem, include the log, game version, style, speed profile, input device and steps to reproduce. A short clip helps.

## Source and license

See the [developer guide](docs/PLAN.md) for builds and testing, and the [Character Bus](docs/LOCOMOTION_BUS_SPEC.md) for plugin integration.

The source code and tools use [GPLv3](LICENSE) with a [modding and linking exception](EXCEPTIONS). The pack includes animations adapted from Epic Games' Game Animation Sample under the Fab Standard License. These assets retain their own terms and are distributed only as part of OSF Locomotion.
