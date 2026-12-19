# OSF Locomotion

OSF Locomotion changes how your Starfield character moves in third person. It matches starts, turns and stops to your speed and direction, adjusts your stride on slopes and plants your feet on the ground. First-person and NPC animations stay unchanged.

By default, you face the direction you move while exploring, even with a lowered weapon. When you aim, your legs switch to strafing while Starfield handles the upper body.

When you release movement during a walk or jog, your character brakes in the direction of travel. If you hold S until you're running toward the camera and then let go, you keep facing that way. Releasing during a turn can finish the turn with a planted step. You can look around during the stop or move again to interrupt it.

On level ground, releasing a straight walk with one foot planted ahead lets the other foot step up beside it. The leading foot stays in place as the character settles into idle.

With your weapon holstered and 360° movement on, approaching a wall brings your upper body back and gives your hands more room. Holding forward against a solid obstacle lets your feet settle. Approach at an angle to keep moving along the wall. Starfield still handles collision, stepping up and mantling.

Starfield controls Grav Dash until the dash animation ends, including during Phased Time. Targeted powers turn you toward the crosshair while you strafe. Moon Form keeps you rooted, and Locomotion follows changes in gravity as Earthbound starts and wears off.

## Install or update

1. Use **Starfield 1.16.244.0**, **SFSE** and **Address Library for SFSE Plugins**. Other game versions are unverified.
2. If updating, back up custom INI edits and remove the old version.
3. Install the ZIP with your mod manager or copy its `SFSE` folder into `Starfield/Data`. Keep the DLL and `Locomotion.ozzpack` from the same release together.
4. Launch through SFSE and switch to third person.

**OSF Animation** is optional. Locomotion hands control to scenes that take over the player and resumes when they end.

**Stride and other movement mods** can also control facing. Use one 360° controller at a time. Installing Stride does not automatically disable OSF's controller.

## Optional animation packs

Install compiled animation add-ons as separate mods. Put each add-on directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`, for example `Packs/female_walk.ozzpack`. Keep the original `Locomotion.ozzpack` one directory above. Restart Starfield after adding, removing or updating packs.

Packs can target male players, female players or everyone. The game's player sex selects the applicable packs. A walk replacement leaves the run, starts, stops and turns alone unless the pack replaces those too. With no add-ons, both sexes use the same built-in animations.

[Conditional packs](docs/PLAN.md#conditional-animation-packs) can switch while you play based on the visible spacesuit, local gravity, whether a weapon is drawn, and the equipped primary item or its [weapon type](docs/PLAN.md#weapon-types). A [single pack](docs/PLAN.md#multiple-sets-in-one-pack) can supply different animations for pistols, rifles, shotguns, heavy weapons and melee weapons, including modded items with the corresponding keywords. A hidden suit counts as ordinary clothing. Low gravity means more than 0.02 G and less than 0.8 G. Zero-G movement remains under the game's control.

Plugins can also supply [named surfaces](docs/LOCOMOTION_BUS_SPEC.md#named-surfaces) through Character Bus v1.4 and [cooperative look targets](docs/LOCOMOTION_BUS_SPEC.md#cooperative-look-targets) through Character Bus v1.5. A matching animation pack can change the player's gait while a surface is active. Movement modifiers work independently of installed packs.

Each animation slot uses the highest-priority matching pack. Ties favor a sex-specific pack, then more conditions, then an exact equipment match, then a weapon type, then the alphabetically first pack ID. Within one pack the first listed set wins any remaining tie. If two valid files use the same ID, both are skipped. Check `OSF Locomotion.log` for loaded pack IDs and warnings. Removing an add-on restores the next matching animation or the built-in one after restart.

Modders can turn a folder of GLBs into a pack with the [standalone pack tool](tools/pack/README.md). To work from the source instead, start with a [female walk manifest](tools/pack/examples/simple-female-walk.json) or [combine shortcuts and advanced conditions](tools/pack/examples/simple-movement.json). The [authoring guide](docs/PLAN.md#build-an-animation-pack) lists the shortcuts and compiler commands.

## Settings

Use **OSF Settings → OSF Locomotion** to make live changes, or edit `Data/SFSE/Plugins/OSF Locomotion.ini` before starting the game. OSF Settings is optional. Its saved values take precedence for the options it manages, including arm spread. If a value is invalid or unavailable, Locomotion keeps the previous value. At startup it uses the INI or the built-in default.

Choose a **Movement speed** profile for third person with 360° movement enabled:
- **Matched** (default): `1.69 / 3.83 / 5.98 m/s` — matches the animations' authored speeds so walking, jogging and sprinting play at natural cadence and stride length.
- **Fast Sprint**: `1.69 / 3.83 / 7.75 m/s` — keeps matched walking and jogging while restoring vanilla sprint speed for open terrain.
- **Vanilla**: `1.09 / 5.00 / 7.75 m/s` — restores Starfield's travel speeds across all gaits, splitting extra jogging and sprinting speed between cadence and stride length.
- **Custom** uses the three targets in **Speeds**. Switching to a named profile keeps your custom values for later.

**Responsive** is the default movement style. It eases into the first step, carries momentum through curves and gives the character room to finish a running stop. The heel can rise over a planted forefoot while the other foot settles. Choose **Snappy** for the quickest starts and shortest stops or **Weighted** for slower acceleration and a shorter jog stop than Responsive.

For a named profile, set `WalkSpeedMps` in the INI to override walking speed. Set it to `0` or comment it out to return to automatic. Custom uses its own walking speed.

| OSF Settings | INI key under `[General]` | Default |
| --- | --- | --- |
| Enable OSF Locomotion | `Enabled` | `true` |
| Movement style | `Preset` | `Responsive` |
| Movement speed | `SpeedProfile` | `Matched` |
| 360 movement | `DirectionalMovement` | `true` |
| 360 movement with lowered weapon (requires 360 movement) | `LoweredWeapon360` | `true` |
| Motion matching | `MotionMatching` | `true` |
| Combat footwork | `CombatLocomotion` | `true` |
| Jump and landing animations | `JumpAnimations` | `true` |
| Wall bracing | `WallBracing` | `true` |
| Arm spread (−6° to +6°) | `ArmCarriageDeg` | `0.0` |
| Walk speed override (INI only, 1.00–2.60 m/s or `0` = auto) | `WalkSpeedMps` | `auto` |

Turn off **Enable OSF Locomotion** to hand movement and animation back to Starfield without losing your other choices. Style and speed changes wait for an active stop, pivot or landing to finish or be interrupted.

To keep the new animations with camera-facing movement, set `DirectionalMovement = false`. To keep 360° movement with vanilla animations, set `MotionMatching = false`.

Turn off **Jump and landing animations** to let Starfield handle a jump or a fall through landing. Changes apply at the next takeoff or ledge departure. Turn off **Wall bracing** to remove the visible lean and arm reaction. The character can still stop against walls and slide along them.

### Movement and speeds

The four movement sliders work during grounded 360° movement with motion matching. They start at 100% of the selected style. For a shorter Responsive stop, try **Stopping distance** at **95%**. Actual distance also depends on approach speed, terrain and collisions.

| Control | INI key under `[General]` | Range | Higher values |
| --- | --- | --- | --- |
| Acceleration | `AccelerationPct` | 85–115% | Reach speed sooner |
| Stopping distance | `StopDistancePct` | 95–120% | Travel farther after release |
| Turning responsiveness | `TurnResponsePct` | 85–115% | Change direction sooner when walking and jogging |
| Sprint turning | `SprintTurnPct` | 90–110% | Take tighter sprint curves |

For **Custom**, choose the target speeds in metres per second. Defaults match **Matched**. Native restrictions, including aim and crouch movement, still apply.

| Control | INI key under `[General]` | Range (m/s) | Default |
| --- | --- | --- | --- |
| Walking speed | `CustomWalkMps` | 1.09–1.69 | 1.69 |
| Jogging speed | `CustomJogMps` | 3.83–5.00 | 3.83 |
| Sprinting speed | `CustomSprintMps` | 5.98–7.75 | 5.98 |

### Body movement

Use a negative **Arm spread** for a narrower stance or a positive value for more room. **Spacesuit arm clearance** adjusts the extra space for armor while keeping the minimum clearance.

All six percentages start at **100%** and stay with you when you switch styles. The sliders move in steps of 5. Zero removes the added motion where available. The movement in the animation itself and foot placement on the ground remain active.

| Control | INI key under `[General]` | Range | What changes |
| --- | --- | --- | --- |
| Spacesuit arm clearance | `SuitClearancePct` | 75–125% | Extra arm room with a visible suit |
| Turning lean | `TurnLeanPct` | 0–125% | Sideways lean into turns |
| Acceleration and braking lean | `AccelLeanPct` | 0–125% | Forward and backward lean when changing speed |
| Weight transfer | `WeightTransferPct` | 0–105% | Hip dip on steps, stops and landings |
| Slope posture | `SlopePosturePct` | 0–125% | Upper-body balance on hills and stairs |
| Head follows camera | `CameraLookPct` | 0–100% | Camera-driven head and chest turns. Looking into turns and following other mods’ targets still work. |

Enter numbers without the percent sign in the INI. Weight transfer and slope posture multiply `PelvisDynamicsScale` and `SlopePostureScale` in `[Tuning]`, up to the existing limit of 2. A tuning value of zero keeps that motion off.

### Shortcuts

Both actions start unbound. With OSF Settings, bind **Toggle locomotion** and **Cycle movement style** in Controls. These shortcuts save the same values shown in the menu. Cycling goes from Weighted to Responsive to Snappy and back to Weighted.

**Upgrading with custom INI keys?** Rebind them in Controls. Once Settings registers an action, clearing its binding leaves it unbound.

Without Settings, shortcuts last for the session. Set `LocomotionToggleKey = 0x75` for F6 or `PresetToggleKey = 0x77` for F8. Set either to `0` to unbind it. These keys also provide a fallback if an action fails to register. The INI's `[Tuning]` section lists individual preset overrides.

Changing movement style or speed keeps your INI walk override, tuning and shortcuts. Resetting the menu restores its defaults and keeps INI-only adjustments. In `[Tuning]`, set `SlopePostureScale` or `PelvisDynamicsScale` to `0` to disable that procedural adjustment. Leave a line commented to use the preset.

## If movement looks unchanged

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` after loading a save. Look for `Verified Locomotion.ozzpack`, `Gameplay ready` and `Bound player rig`.

- If the log is missing, check that you launched through SFSE and enabled the mod.
- If pack verification fails, reinstall the matching DLL and pack. The release ignores loose GLBs and development caches.
- If startup checks fail, the plugin leaves vanilla movement in place. Include the log, game version and steps to reproduce when reporting a problem.

## Source and license

See the [developer guide](https://github.com/ozooma10/OSF-Locomotion/blob/main/docs/PLAN.md) for builds, testing and plugin APIs.

The source code and tools use [GPLv3](LICENSE) with a [modding and linking exception](EXCEPTIONS). The pack includes animations adapted from Epic Games' Game Animation Sample under the Fab Standard License. These assets retain their own terms and are distributed only as part of OSF Locomotion.
