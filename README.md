# OSF Locomotion

OSF Locomotion changes how your Starfield character moves in third person. It chooses from 585 animation slots to match your speed, direction and foot placement through starts, turns, stops and slides. First-person and NPC animations stay unchanged.

[Install or update](#install-or-update) · [Combat slides](#combat-slides) · [Settings](#settings) · [Shortcuts](#shortcuts) · [Animation packs](#optional-animation-packs) · [Troubleshooting](#if-movement-looks-unchanged)

By default, you face the direction you move while exploring, even with a lowered weapon. When you aim, your legs switch to strafing while Starfield handles the upper body.

When you release movement during a walk or jog, your character brakes in the direction of travel. If you hold S until you're running toward the camera and then let go, you keep facing that way. Releasing during a turn can finish the turn with a planted step. You can look around during the stop or move again to interrupt it.

On level ground, releasing a straight walk with one foot planted ahead lets the other foot step up beside it. The leading foot stays in place as the character settles into idle.

With your weapon holstered, try changing from a forward-left sprint to forward-right. Your character can cross over to the other foot or lean into a sustained curve. Sideways and backward jumps have their own takeoffs and landings. Changing direction in the air can change how you land.

Run or sprint straight at a tall, flat wall with your weapon holstered and 360° movement on. Your character raises both hands to brace and plants a foot. A shallow approach can also trigger the reach if you come to a stop. Approach at a wider angle to keep moving along the wall. Starfield still handles collision, stepping up and mantling.

Starfield controls Grav Dash until the dash animation ends, including during Phased Time. Targeted powers turn you toward the crosshair while you strafe. Moon Form keeps you rooted, and Locomotion follows changes in gravity as Earthbound starts and wears off.

## Install or update

1. Install [SFSE](https://www.nexusmods.com/starfield/mods/106) and [Address Library for SFSE Plugins](https://www.nexusmods.com/starfield/mods/3256) for **Starfield 1.16.244.0 on Steam**. Other game versions keep vanilla movement because the gameplay hooks depend on this build's internal layouts.
2. If updating, back up custom INI edits and remove the old version. Reapply your edits to the new INI so you keep the new options.
3. Install the ZIP with your mod manager or copy its `SFSE` folder into `Starfield/Data`. Keep the DLL, `Locomotion.ozzpack`, INI and settings schema from the same release together.
4. Launch through SFSE, load a save and switch to third person. Start with **Responsive** and **Matched**. If you want Starfield's original travel speeds with the new animations, set **Movement speed** to **Vanilla**.

No other OSF mod is required. [OSF Settings](https://www.nexusmods.com/starfield/mods/18326) adds an in-game menu and lets you bind shortcuts.

**OSF Animation** is optional. Locomotion hands control to scenes that take over the player and resumes when they end.

**Stride and other movement mods** can also control facing. If you want another mod to handle facing, turn off **360 movement** in OSF Locomotion. Installing Stride leaves OSF's controller enabled.

## Combat slides

Unlock **Gymnastics rank 1** in the Physical skill tree. In third person, start sprinting on level ground, then press your **Sneak** control while still sprinting. Starfield decides when a slide can start and how far you travel. You can use the rest of OSF Locomotion without the perk.

With the default 360° controls, your character slides feet first with a weapon holstered and on their knees with a weapon drawn. Try releasing movement during the slide, then repeat while holding forward to see the different recoveries.

Go to **Mod Settings → OSF Locomotion → Animations → Slides**. The setting defaults to **On** and requires **Motion matching**. Changes apply to the next slide, so the current slide can finish.

| What you want | Combat footwork | Slides |
| --- | --- | --- |
| OSF footwork and slides | On | On |
| OSF footwork with Starfield's slides | On | Off |
| Starfield's drawn-weapon footwork with OSF slides | Off | On |
| Starfield's drawn-weapon footwork and slides | Off | Off |

If another mod supplies slide animations, turn **Slides** off to let Starfield or the other mod handle them. Without OSF Settings, edit the existing line under `[General]` in `Data/SFSE/Plugins/OSF Locomotion.ini` before launch.

```ini
SlideAnimations = false
```

## Settings

With OSF Settings installed, open **Mod Settings → OSF Locomotion** to make live changes. Menu values take precedence over the INI for the options shown there. Without the menu, edit `Data/SFSE/Plugins/OSF Locomotion.ini` before starting the game.

Select a dimmed option to see what turns it on. Choosing **Custom** under **Movement speed** reveals Walk, Jog, and Sprint speed sliders right below it. Turn on **Advanced → Show advanced tuning** to reveal the movement and body fine-tuning sliders. Turning off **Motion matching** hides **Animations** and **Advanced**. Your choices are saved while hidden or unavailable.

**Movement speed** sets your target pace during third-person 360° movement with motion matching. **Movement style** controls how quickly you reach that pace, turn and stop.

| Movement speed | Walk / jog / sprint (m/s) | When to use it |
| --- | --- | --- |
| Matched (default) | 1.69 / 3.83 / 5.98 | Use the natural pace of the animations. |
| Fast Sprint | 1.69 / 3.83 / 7.75 | Keep the Matched walk and jog with a faster sprint for open terrain. |
| Vanilla | 1.09 / 5.00 / 7.75 | Keep Starfield's original travel speeds. |
| Custom | Set Walk, Jog, and Sprint below | Mix speeds. Switching profiles keeps your custom values for later. |

**Responsive** is the default movement style. It eases into the first step and carries momentum through curves. If you reverse direction, the character brakes into a planted step while turning, then pushes off the other way. At a sprint, the lead foot determines whether the body turns during braking or waits for the plant. A straight sprint stop takes about 2.3 metres on level ground at the default speed. Choose **Snappy** for the quickest starts and shortest stops or **Weighted** for slower acceleration and a shorter jog stop than Responsive.

In the INI, use `SpeedProfile = FastSprint` without a space for Fast Sprint. For Matched, Fast Sprint or Vanilla, set `WalkSpeedMps` to override walking speed. Set it to `0` or comment it out to return to the profile's speed. Custom uses its own walking speed.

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

Turn off **Enable OSF Locomotion** to hand movement and animation back to Starfield without losing your other choices. Style and speed changes wait for an active stop, pivot or landing to finish or be interrupted.

To keep the new animations with camera-facing movement, set `DirectionalMovement = false`. To keep 360° movement with vanilla animations, set `MotionMatching = false`.

Turn off **Jumps and landings** to let Starfield handle a jump or a fall through landing. Changes apply at the next takeoff or ledge departure. Turn off **Wall bracing** to remove the visible lean and arm reaction. The character can still stop against walls and slide along them.

For **Custom** movement speed, choose target speeds in metres per second (defaults match **Matched**). Native restrictions, including aim and crouch movement, still apply.

| Control | INI key under `[General]` | Range (m/s) | Default |
| --- | --- | --- | --- |
| Walk speed | `CustomWalkMps` | 1.09–1.69 | 1.69 |
| Jog speed | `CustomJogMps` | 3.83–5.00 | 3.83 |
| Sprint speed | `CustomSprintMps` | 5.98–7.75 | 5.98 |

### Advanced tuning

Turn on **Advanced → Show advanced tuning** in OSF Settings to reveal the **Movement** and **Body** fine-tuning groups (menu-only toggle; defaults to Off).

**Movement** sliders work during grounded 360° movement with motion matching. They start at 100% of the selected style. For a shorter Responsive stop, try **Stopping distance** at **95%**. Actual distance also depends on approach speed, terrain and collisions.

| Control | INI key under `[General]` | Range | Higher values |
| --- | --- | --- | --- |
| Acceleration | `AccelerationPct` | 85–115% | Reach speed sooner |
| Stopping distance | `StopDistancePct` | 95–120% | Travel farther after release |
| Turn responsiveness | `TurnResponsePct` | 85–115% | Change direction sooner when walking and jogging |
| Sprint turning | `SprintTurnPct` | 90–110% | Take tighter sprint curves |

**Body** sliders adjust posture, arm clearance, lean, and head tracking. Use a negative **Arm spread** for a narrower stance or a positive value for more room. **Spacesuit arm clearance** adjusts the extra space for armor while keeping the minimum clearance.

All six percentages start at **100%** and stay with you when you switch styles. The sliders move in steps of 5. Zero removes the added motion where available. The movement in the animation itself and foot placement on the ground remain active.

| Control | INI key under `[General]` | Range | What changes |
| --- | --- | --- | --- |
| Arm spread | `ArmCarriageDeg` | −6° to +6° | Arm angle in clothing and suits |
| Spacesuit arm clearance | `SuitClearancePct` | 75–125% | Extra arm room with a visible suit |
| Turn lean | `TurnLeanPct` | 0–125% | Sideways lean into turns |
| Start and stop lean | `AccelLeanPct` | 0–125% | Forward and backward lean when changing speed |
| Weight transfer | `WeightTransferPct` | 0–105% | Hip dip on steps, stops and landings |
| Slope posture | `SlopePosturePct` | 0–125% | Upper-body balance on hills and stairs |
| Head tracking | `CameraLookPct` | 0–100% | Camera-driven head and chest turns. Looking into turns and following other mods’ targets still work. |

Enter numbers without the percent sign in the INI. Weight transfer and slope posture multiply `PelvisDynamicsScale` and `SlopePostureScale` in `[Tuning]`, up to the existing limit of 2. A tuning value of zero keeps that motion off.

### Shortcuts

Both actions start unbound. With OSF Settings, bind **Toggle locomotion** and **Cycle movement style** under **Shortcuts** or in Controls. These shortcuts save the same values shown in the menu. Cycling goes from Weighted to Responsive to Snappy and back to Weighted.

**Upgrading with custom INI keys?** Rebind them in Controls. Once Settings registers an action, clearing its binding leaves it unbound.

Without Settings, shortcuts last for the session. Set `LocomotionToggleKey = 0x75` for F6 or `PresetToggleKey = 0x77` for F8. Set either to `0` to unbind it. These keys also provide a fallback if an action fails to register. The INI's `[Tuning]` section lists individual preset overrides.

Changing movement style or speed keeps your INI walk override, tuning and shortcuts. Resetting the menu restores its defaults and keeps INI-only adjustments. In `[Tuning]`, set `SlopePostureScale` or `PelvisDynamicsScale` to `0` to disable that procedural adjustment. Leave a line commented to use the preset.

## Optional animation packs

Install compiled animation add-ons as separate mods. Put each add-on directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`, for example `Packs/female_walk.ozzpack`. Keep the original `Locomotion.ozzpack` one directory above. Restart Starfield after adding, removing or updating packs.

Packs can target male players, female players or everyone. The game's player sex selects the applicable packs. A walk replacement leaves the run, starts, stops and turns alone unless the pack replaces those too. With no add-ons, both sexes use the same built-in animations.

[Conditional packs](docs/PLAN.md#conditional-animation-packs) can switch while you play based on the visible spacesuit, local gravity, whether a weapon is drawn, and the equipped primary item or its [weapon type](docs/PLAN.md#weapon-types). A [single pack](docs/PLAN.md#multiple-sets-in-one-pack) can supply different animations for pistols, rifles, shotguns, heavy weapons and melee weapons, including modded items with the corresponding keywords. A hidden suit counts as ordinary clothing. Low gravity means more than 0.02 G and less than 0.8 G. Zero-G movement remains under the game's control.

Plugins can also supply [named surfaces](docs/LOCOMOTION_BUS_SPEC.md#named-surfaces) through Character Bus v1.4 and [cooperative look targets](docs/LOCOMOTION_BUS_SPEC.md#cooperative-look-targets) through Character Bus v1.5. A matching animation pack can change the player's gait while a surface is active. Movement modifiers work independently of installed packs.

Each animation slot uses the highest-priority matching pack. Ties favor a sex-specific pack, then more conditions, then an exact equipment match, then a weapon type, then the alphabetically first pack ID. Within one pack the first listed set wins any remaining tie. If two valid files use the same ID, both are skipped. Check `OSF Locomotion.log` for loaded pack IDs and warnings. Removing an add-on restores the next matching animation or the built-in one after restart.

Modders can turn a folder of GLBs into a pack with the [standalone pack tool](tools/pack/README.md). To work from the source instead, start with a [female walk manifest](tools/pack/examples/simple-female-walk.json) or [combine shortcuts and advanced conditions](tools/pack/examples/simple-movement.json). The [authoring guide](docs/PLAN.md#build-an-animation-pack) lists the shortcuts and compiler commands.

## If movement looks unchanged

- **No slide at all?** Check Gymnastics rank 1 and make sure you're sprinting before pressing Sneak. Try it on level ground with room to move.
- **Still seeing Starfield's slide?** Check **Enable OSF Locomotion**, **Motion matching**, and **Slides**. Try another slide after leaving the menu.
- **Missing the new setting?** Update the whole mod. Check that your mod manager loads the matching `SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json` and that OSF Settings is installed. If your INI edit has no effect, check the menu value.

In tight spaces, hands or helmets can still clip through walls. At very slow walking speeds, some stops can show slight foot sliding. For a movement issue, include your movement style, speed profile, input device and a short clip if possible.

Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` after loading a save. Look for `Verified Locomotion.ozzpack`, `Gameplay ready` and `Bound player rig`.

- If the log is missing, check that you launched through SFSE and enabled the mod.
- If pack verification fails, reinstall the matching DLL and pack. The release ignores loose GLBs and development caches.
- If startup checks fail, the plugin leaves vanilla movement in place. Include the log, game version and steps to reproduce when reporting a problem.

## Source and license

See the [developer guide](docs/PLAN.md) for builds, testing and plugin APIs.

The source code and tools use [GPLv3](LICENSE) with a [modding and linking exception](EXCEPTIONS). The pack includes animations adapted from Epic Games' Game Animation Sample under the Fab Standard License. These assets retain their own terms and are distributed only as part of OSF Locomotion.
