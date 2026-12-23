# OSF Locomotion

A third-person movement overhaul for Starfield, and a framework other mods can build on.

OSF Locomotion uses motion matching to pick the animation that best fits your character's speed, direction and foot placement. Starts, stops, turns and landings blend continuously and keep your feet planted.

## What it adds

- **Motion-matched movement** for walking, jogging, sprinting, pivots and stops.
- **360° movement** in any direction relative to the camera, including with a lowered weapon.
- **Combat footwork** while moving with a drawn weapon.
- **[Female animations](#female-animations)** with their own posture, stance and arm carriage.
- **Jumps, landings and wall bracing** that carry your momentum.
- **[Movement styles and speeds](#movement-speed-and-style).** Choose Natural, Snappy or Weighted, with matched, vanilla, fast-sprint or custom speeds, plus adaptive first-person speed parity.
- **[Body tuning](#body-movement)** for turn lean, weight transfer, slope posture, head tracking and spacesuit arm clearance.

You can turn features on and off independently. You can also [install animation packs](#optional-animation-packs) or [make your own](#for-mod-authors).

## Install or update
Safe to Install/Update/Uninstall mid-save

Requires [SFSE](https://www.nexusmods.com/starfield/mods/106) and [Address Library for SFSE Plugins](https://www.nexusmods.com/starfield/mods/3256).

1. Install the ZIP with a mod manager and choose whether **Motion matching** and **360 movement** start enabled in the FOMOD installer (both are enabled by default; all animation packs are installed so you can change either toggle later without reinstalling). For manual installation, copy `Core/SFSE` and one preset's `SFSE` folder from `Presets/` into `Starfield/Data`.
2. Launch through SFSE

[OSF Settings](https://www.nexusmods.com/starfield/mods/18326) adds an optional in-game settings menu, including a [live preview](#body-movement) for the body sliders.

## Compatibility

- **Stride and other 360 movement mods** - If another mod controls facing, disable **360 movement** in the FOMOD installer or turn it off later (`DirectionalMovement = false`). Locomotion leaves it enabled until you change it.
- **SFHeels** - Use its SFSE version. Its lift and foot adjustments are applied on top of Locomotion's movement. The Creations version raises the vanilla animations, which Locomotion replaces, so heels sink into the ground.
- **OSF Animation** - Locomotion yields when a scene takes control of your character and resumes when the scene ends.

## Settings

Open **Mod Settings -> OSF Locomotion** to make changes in game. Menu values take precedence over `Data/SFSE/Plugins/OSF Locomotion.ini`.

### Movement speed and style

**Movement speed** sets your pace with 360 movement enabled. With **First-person movement** set to **Adaptive** (default), first person shares these walk, jog, sprint and custom targets with crisp first-person acceleration, strafing and braking, and carries speed cleanly across first/third-person switches. Set **First-person movement** to **Vanilla** to leave ordinary first-person movement to Starfield.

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

The distances come from releasing movement at full **Matched** speed on level ground. For the closest fit to the source animations, use **Matched + Natural**.

During a stop, pivot or landing, speed and style changes take effect once the animation ends.

### INI keys and defaults

| OSF Settings | INI key under `[General]` | Default |
| --- | --- | --- |
| Enable OSF Locomotion | `Enabled` | `true` |
| Movement style | `Preset` | `Natural` |
| Movement speed | `SpeedProfile` | `FastSprint` |
| First-person movement | `FirstPersonMovement` | `Adaptive` |
| 360 movement | `DirectionalMovement` | `true` |
| 360 with lowered weapon | `LoweredWeapon360` | `true` |
| Motion matching | `MotionMatching` | `true` |
| Standing idle | `StandingIdle` | `Vanilla` |
| Combat footwork | `CombatLocomotion` | `true` |
| Jumps and landings | `JumpAnimations` | `true` |
| Wall bracing | `WallBracing` | `true` |

- Turn off **360 movement** for camera-facing movement with the new animations.
- Turn off **Motion matching** for vanilla animations. 360° movement keeps your speeds, style and first-person movement. Combat footwork, jumps, wall bracing and body tuning turn off with the animations, and their settings are hidden but preserved. Starfield animates at its own pace, so feet can slide at other speeds. Choose the **Vanilla** movement speed for the closest fit.
- **Standing idle** set to **Vanilla** eases your upper body into Starfield's own stance when you stop with your weapon holstered. Your legs keep the new stance. Choose **OSF** for the new idle and its gestures. Animation sets with their own standing idle, such as the [female animations](#female-animations), keep it either way.
- With **Wall bracing** enabled, you raise both hands when you run into a wall with your weapon holstered.

### Custom speeds

Choose **Custom** under **Movement speed** to adjust each speed in steps of 0.01 m/s. Switching profiles keeps your custom values.

| Control | INI key under `[General]` | Range (m/s) | Default |
| --- | --- | --- | --- |
| Walk speed | `CustomWalkMps` | 0.70–1.90 | 1.69 |
| Jog speed | `CustomJogMps` | 3.50–5.40 | 3.83 |
| Sprint speed | `CustomSprintMps` | 5.75–10.00 | 5.98 |

### Advanced tuning

Enable **Advanced → Show advanced tuning** in OSF Settings. Percentages default to 100% and change in steps of 5. Omit the `%` in the INI.

#### Movement

These sliders adjust the selected style during grounded 360° movement.

| Control | INI key under `[General]` | Range | Higher values |
| --- | --- | --- | --- |
| Acceleration | `AccelerationPct` | 85–115% | Reach speed sooner |
| Stopping distance | `StopDistancePct` | 95–120% | Travel farther after release |
| Turn responsiveness | `TurnResponsePct` | 85–115% | Change direction sooner when walking and jogging |
| Sprint turning | `SprintTurnPct` | 90–110% | Take tighter sprint curves |

#### Body movement

Open **Body and posture** from the OSF Settings **Home** tab or the **Animations** section to adjust these sliders while your own character demonstrates them. Each slider picks a motion that shows its effect, such as turning for **Turn lean**. You can also choose the motion, preview a spacesuit and turn or zoom the view. Changes save as you make them, and **Undo changes** restores the values from when you opened the page.

Lower **Arm spread** to bring the arms closer to the body. Setting a slider to 0% removes the added motion without affecting foot placement or the base animation. Heavy and muscular characters hold their arms farther out automatically.

| Control | INI key under `[General]` | Range | What changes |
| --- | --- | --- | --- |
| Arm spread | `ArmCarriageDeg` | −6° to +6° | Arm angle in clothing and suits |
| Spacesuit arm clearance | `SuitClearancePct` | 75–125% | Extra arm room with a visible suit |
| Shoulder height | `ShoulderHeightDeg` | −8° to +12° | Lower or higher shoulders |
| Shoulder position | `ShoulderForwardDeg` | −10° to +10° | Shoulders pulled back or forward |
| Chest tilt | `ChestTiltDeg` | −10° to +10° | Upper body tilted back or forward, with a level gaze |
| Head tilt | `HeadTiltDeg` | −10° to +10° | Head tilted up or down |
| Turn lean | `TurnLeanPct` | 0–125% | Sideways lean into turns |
| Start and stop lean | `AccelLeanPct` | 0–125% | Forward and backward lean when changing speed |
| Weight transfer | `WeightTransferPct` | 0–105% | Hip dip on steps, stops and landings |
| Slope posture | `SlopePosturePct` | 0–125% | Upper-body balance on hills and stairs |
| Head tracking | `CameraLookPct` | 0–100% | Camera-driven head and chest turns. Looking into turns and following other mods’ targets still work. |

The shoulder, chest and head sliders start at 0°, which keeps the animations' own posture. They apply to every third-person movement animation. While **Standing idle** shows Starfield's stance, these four, **Arm spread** and **Spacesuit arm clearance** fade out, so adjust them while moving. Starfield still poses the upper body while you raise a weapon. The standard animations hold the shoulders lower than Starfield does. For a height close to Starfield's idle, try **Shoulder height** at +9°, or +12° with the female animations.

At 100%, both lean sliders use the selected style's default. Snappy applies 15% less lean and Weighted applies 10% more than Natural.

Weight transfer and slope posture multiply `PelvisDynamicsScale` and `SlopePostureScale` in `[Tuning]`, up to a limit of 2. A scale of `0` disables that adjustment.

## Female animations

Female characters use a restyled version of the full animation set, with a narrower stance, straighter knees, a more upright chest and closer elbows when running. It loads automatically.

To use the standard animations instead, delete or hide `SFSE/Plugins/OSF/Locomotion/Packs/OSF_Locomotion_Female.ozzpack` and restart. Any animation pack you install takes priority over it. Adjust **Arm spread** if the arms sit too close or too wide for your body or outfit.

## Optional animation packs

Install each add-on as a separate mod. Put its `.ozzpack` file directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`. Keep the original `Locomotion.ozzpack` one folder above. Restart Starfield after adding, updating or removing packs.

Packs can replace individual animations based on player sex, visible spacesuit, gravity, weapon or a surface supplied by a plugin. The highest-priority [matching pack](docs/ANIMATION_PACKS.md#which-pack-wins) wins for each animation. If two packs share an ID, both are skipped. Check `OSF Locomotion.log` for pack IDs and warnings.

## If movement looks unchanged

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` after loading a save. Look for `Verified Locomotion.ozzpack`, `Gameplay ready` and `Bound player rig`.

- **No log** - Enable the mod and launch through SFSE.
- **Pack verification failed** - Reinstall the DLL and `Locomotion.ozzpack` from the same release.
- **Missing settings** - Check that OSF Settings is installed and your mod manager loads the matching `SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json`.

Hands and helmets can clip through walls in tight spaces. Feet may slide slightly when stopping at very low speeds.

When reporting a problem, include the log, game version, style, speed profile, input device and steps to reproduce. A short clip helps.

## For mod authors

- **[Animation packs](docs/ANIMATION_PACKS.md)** — Drag a folder of GLBs onto the [standalone tool](tools/pack/README.md) or write a manifest to combine conditions and set priorities.
- **[OSF Locomotion API](docs/LOCOMOTION_BUS_SPEC.md)** — Read player state, probe terrain, supply surfaces and look targets, control movement and actions, or [edit the final pose and read world transforms](docs/LOCOMOTION_BUS_SPEC.md#compose-callbacks) from an SFSE plugin.
- **[Advanced API guide](docs/LOCOMOTION_API_ADVANCED.md)** — Learn how plugins share control, when pose changes take effect and how to handle interruptions and world resets.

To build or test Locomotion itself, see the [development guide](docs/internal/DEVELOPMENT.md).
