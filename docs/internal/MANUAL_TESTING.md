# Manual testing

Run live checks only when requested, with permission for desktop input. Use a disposable local save and the [desktop watcher](WORKBENCH.md#local-desktop-watcher). See [player compatibility](../../README.md#compatibility) for setup advice.

Use the same save, camera settings, bindings and route for each comparison. Start with the other mod alone, then enable the OSF Locomotion release. Record both versions, the preset and the first action that produces a difference. The [workbench](WORKBENCH.md) covers repeatable input sequences. These checks cover behavior that needs a person, physical hardware or another mod.

## Movement ownership

- Test Stride with **360 movement** disabled. Check for a single facing response and confirm the Stride detection message in the log.
- An **OSF Animation** scene that controls the lower body, pins the root or locks player input takes priority. Compare a full-body scene with an unlocked upper-body overlay. The overlay should leave movement available.
- For **traversal plugins**, use [exclusive actions](../LOCOMOTION_BUS_SPEC.md#exclusive-full-body-actions) for full-body control. Test a higher-priority takeover, a rejected second action, and a normal exit. Check that only the normal exit carries momentum. Use cooperative leases for individual joints.
- Use a single **camera mod** for shoulder swap, field of view and zoom. Check for doubled lean and conflicting keys.

## Manual test cases

| Area | Try | Watch for |
| --- | --- | --- |
| Keyboard and gamepad | Remap movement, swap jump and interact, reconnect the pad, then sweep the stick slowly. | Old bindings still firing, duplicate actions or a missing walk range. |
| Slow stick and crouch | With a gamepad, start from standing and walk with the stick barely pushed for ten seconds, on level ground, uphill and on stairs. Repeat sneaking and with a weapon raised. Then crouch and stand up on the move at a slow walk, a full walk and a jog. | A limp or a new first step about once a second, feet that step the wrong way, or hips that snap down or up. |
| Auto-move | Turn auto-move on from standing in third person, with the weapon holstered, lowered and raised, then in first person. Pan the camera, steer with the sideways keys and the stick, sprint, toggle walking and switch views. End it with the auto-move key, then with forward and with back. Leave it on while opening a menu and talking to someone. | The player standing still, drifting off the camera direction, a hitch on release, or walking off during a scene. |
| Game speed rules | Hold sprint during forced walking. Repeat with a speed modifier, moving forward, backward and sideways. | Sprint bypassing the restriction, unexpected stalls or different speeds by heading. |
| Slide and cover handoff | With Gymnastics rank 1, trigger a combat slide, try hold and toggle sprint, cancel or pause mid-slide, then enter and exit high and low cover from both sides. | A pose sticking, delayed yield to Starfield or a delayed return to the chosen gait. |
| Tactical Cover 1.3.0 | Use its default camera with no other camera mods. Check `TacticalCover.log` for camera hook installation on slot 12. In third person, swap twice with X or LT + A in the open and in low cover. At a tall corner, try X while aiming around it and again after releasing aim. Leave cover and orbit while moving. | Compare with Tactical Cover alone. Corner aim holds the open shoulder. Elsewhere check for one change per press, `COMPATIBILITY MODE` in the log, a stuck camera or failure to resume 360 movement. |
| SHiFT 1.2.0 | Check SHiFT's log for `native movement signature mismatch`, which must not appear. In third person with a weapon drawn, roll in eight directions with the weapon raised, then lowered while running away from and across the camera. Repeat with a heavy weapon, roll off a ledge, roll into cover and get hit during a roll. Enter and leave cover standing and crouched, and move along it. Swap to SHiFT's left shoulder and strafe both ways, stop, jump and land. | A roll that slides without its animation, sets off in the wrong direction or keeps 360 movement off afterwards. Cover that refuses to start or pushes the player sideways. Strafing the wrong way on the left shoulder. |
| Airborne movement | Open Favorites during a jump, change input, then close it. Repeat near a ledge and during a sustained hover. | Extra speed, missed input, redirected mantles or foot planting before landing. |
| Boost pack | With 360 movement on, boost forward, back, left and right, starting with the body facing each way. Tap several short pulses and hold a long one, then land from low and high. Repeat with the weapon lowered and raised, drawing it in flight. | Thrust that ignores the stick direction, the pose flickering between pulses, or a missing or late landing. |
| Zero gravity | In third person, float with the weapon holstered, then lowered and raised, including a temple's ring puzzle. Pan the camera, boost and roll, then return to gravity. | The view or body spinning, an extra lean or bent neck, a camera snap on entry or landing, or 360 movement not resuming. |
| Ladders | Climb a ship ladder both ways, hang still halfway, then get off and run. Repeat in first person, and quickload a save made while getting off. | Mod animations on the ladder, a pop at the top or bottom, or 360 movement not resuming after a few steps. |
| Camera and saves | Enter a seat, cockpit, dialogue, scanner and workbench. Change view, quickload and switch characters. | Stale heading, lost pitch or zoom, unexpected orbit or controls requiring a second keypress. |
| Hand scanner | In third person, open and close the scanner while standing, walking, jogging and sprinting in every direction, including toward the camera. Repeat crouched, jumping, and with a weapon lowered and raised. Scan something behind the body, harvest, zoom, place an outpost beacon, and open the surface map and photo mode. Repeat with **360 movement** and **Motion matching** off, then in first person. | Arms out of step with the legs, a turn or change of speed on opening or closing, legs twisting under the body while standing, a scan target that no longer follows the view, or a raised weapon that does not face the camera. |
| Carried objects | In third person, hold interact to pick up a small item, then a heavy one, then drag a body. Walk, jog and strafe in every direction, turn the camera while standing and moving, and set the object down on a shelf. Throw one. Repeat crouched, with a weapon lowered, across a view switch and a quickload, and with **360 movement** and **Motion matching** off. | The object swinging around the player, a pop when it is grabbed or released, legs twisting under the body, the object dropping by itself, or 360 movement not resuming. |
| Props and aiming | Use a helmet, aid or food animation at rest and while moving. Raise, aim, reload and holster with each camera shoulder. | Hands leaving the prop, a grip that corrects only on the second aim or a lower-body pop. |
| Fists | In third person with no weapon equipped, raise and lower your fists while standing, walking, jogging and sprinting in every direction. Punch, block, throw a grenade and use a power on the move, then stop and set off again. Repeat sneaking, jumping, and while equipping and unequipping a weapon. | Arms that miss the start of a punch or block, a pop as the guard comes up or drops, a guard that never returns or never lets go, or legs that restart on a punch. |
| Lowered weapons | Draw a pistol, a heavy weapon, a one-handed melee weapon, a two-handed melee weapon and a rifle, and wait until each is lowered. Walk, jog, sprint, turn around and stop, then aim, fire, reload, block and throw from standing and on the move. Repeat sneaking and jumping. | Arms swinging faster than the legs, or left and right together with them. Fingers open around the grip, a left hand off a heavy weapon, a weapon through the leg or torso, or a pop when it comes up. |
| Armed bounce | Walk, jog and sprint in every direction with a pistol, rifle and melee weapon, raised and lowered. Repeat on stairs and slopes, then draw, holster and land mid-stride. | Arms bobbing with each step, hips dropping on a draw or stop, deeply bent knees or sliding feet. |
| Armed footwork | With a pistol, rifle, two-handed melee weapon and raised fists, stand and turn the camera, slowly and in one flick. Walk and jog in every direction, reverse, dodge from side to side, circle a target, tap keys, stop and stand up from a crouch. Flick the camera behind you as you let go of a run, as you draw, and just before you run off. Repeat while aiming or blocking, on a slope, on stairs and in a moving elevator. | Boots that slide or spin while they carry weight, a planted leg that twists too far or snaps over, hips that jump round, hurried legs in a backward or sideways run, or hips that drop on standing up. |
| Clothing and terrain | Compare clothing and a spacesuit on stairs, slopes, tight turns and wall approaches. | Arms clipping the torso, foot sliding, extra footsteps and the camera entering the character. |
| Obstacles | With a holstered weapon, sprint at a wall, slide along it diagonally, hold into a corner, back out and pass through a doorway. Try a low railing, a step and a mantle with and without a traversal plugin. | Continued running in place, an arm catching on the edge, a brace on stairs, delayed release or a blocked mantle. Repeat during slow time. |
| Frame time | Repeat a crowded route near clutter with and without the release. Keep CSV recording off. | Repeated spikes or a change in median or p95 frame time. [Profile](PROFILING.md) the affected section separately. |

For a report, include the plugin log and a short clip showing the transition. The [1.0.0 results](archive/VALIDATION.md) describe which cases were observed in game.

## Movement HUD

With comparison packs installed and F7 enabled in the daily build, **Playing** starts automatically. Load a save from the main menu, then reload with the view on. The overlay waits for the game to add the HUD to the active menu stack. Check that it appears once after each load and that F7 still switches sets.

In the daily or packed Debug build, switch to third person and tap **F3**. It cycles through **Playing**, **Movement**, **Matching**, **Offset Root** and **Off**. **F2** freezes the drawing while the game keeps running. Orbit the camera or switch views to inspect the same instant. Press F2 again to resume with a fresh trail. Change `MovementViewKey` and `FreezeViewKey` under `[General]` in the INI to rebind them. Zero disables a shortcut.

| View | What to look for |
| --- | --- |
| Playing | Read which clip moves the body, its gait and the pack it comes from, or why Starfield has the body. The development build also names the set that F7 picked. |
| Movement | Sprint forward, reverse and release. Yellow shows input, green shows horizontal velocity, orange shows acceleration and white shows visual facing. Blue traces the last two seconds. The orange ring estimates the stop along current travel. |
| Matching | Compare the cyan search trajectory with the pink path from the selected clip. Yellow shows capsule facing. White traces the legs and visual facing. Green rings mark horizontal foot locks at ankle height. Look for a gap between the ankle and its pin during a turn. |
| Offset Root | Start running, cut sideways and release. Yellow marks the capsule and cyan marks the root after the controller applies its offset. Compare the arrows during the cut and watch the two rings come back together at rest. |

The **Offset Root** dial keeps capsule forward at the top. The outer cyan arc shows yaw, positive clockwise. The cyan dot magnifies the horizontal shift. **R** and **F** give right and forward displacement in centimetres. **Shift** shows total distance and the current limit, drawn as a blue ring. Freeze during a pivot and orbit the camera. The dial should hold steady while the world markers stay anchored. The values isolate the controller's contribution before additional body sway and foot IK.

The cyan markers show the ground prediction at 0.2, 0.4, 0.6 and 1 second. Small arrows show predicted facing. Both paths use the matcher's distance scale converted to world metres. The clip path shows authored travel before pose warping or blending. Ground forecasts disappear during jumps, wall blocks and handoffs. The HUD projects through scenery and does not test future collisions.

Check that opening a paused menu hides the drawing and loading a save clears the frozen sample. Turn the view off before timing a run. F2 freezes only the visualization. F4 and F11 captures continue independently in the daily build.

## Manual movement checks

Use the [standard development build](DEVELOPMENT.md#generate-the-motion-libraries) with both rebuilt motion libraries. Run `xmake` with Starfield closed. Check the plugin log for 252 holstered and 316 combat clips. The development DLL reads loose banks and ignores any older base `Locomotion.ozzpack` beside them. The release uses the matching packed banks.

F11 saves the previous three seconds of movement and bone poses, including the wall and footstep columns. F4 starts and stops a longer recording. Both shortcuts are development features.

F7 compares two sets of animation packs with each other and with Starfield in the development build. Put the new version in `SFSE/Plugins/OSF/Locomotion/Packs` and the earlier one in `ComparePacks` beside it, then restart. Each press steps from **NEW** to **EARLIER** to **VANILLA** and shows the Playing view, which also opens by itself when `ComparePacks` holds a pack. An empty folder plays the built-in animations. **VANILLA** hands movement and animation to Starfield as F6 does, without changing the saved setting. If F6 is off as well, the other sets stay off and the view says so. Every launch starts on **NEW**. The release ignores `ComparePacks`.

For the first pass use third person, holstered, on flat ground. Try sprinting into a wall on either stride and leaving immediately. Reverse A ↔ D while sprinting, steer into a sustained curve, then jump laterally and change direction before landing. Test short walk and run changes separately with a weapon drawn.

For a diagonal sprint crossover, keep the camera steady and hold W+A until sprinting at full speed. Keep W and sprint active, release A and press D. Hold the new direction for half a second. Repeat from W+D to W+A. Try a direct swap and a short pause on W. The first diagonal needs 80 ms, the W-only gap can last up to 160 ms and the new diagonal needs 45 ms. A steady diagonal runs straight once the body aligns. To test a banked curve, sprint forward and pan smoothly to one side. To test the boot correction, sprint with W+A, release sprint and reverse to S+D, then mirror the sequence.

For held sprint, stay in third person with the camera still. Hold sprint throughout. Reverse W to S and S to W after 1.23 s in the first direction. Try A to D and D to A after 0.92 s and 1.23 s. Include a 48 ms neutral gap on the shorter approach. Keep the second direction down for at least 1.25 s. Check the planted boot while the body turns and the next step as speed returns. A short stop selection during a neutral gap must yield when the opposite direction arrives.

For a recorded comparison, align the videos to the first opposite input in the F4 trace using the capture timestamps. Inspect at quarter speed. Between 250 and 800 ms after input, measure final world-space toe and ankle displacement over 30–50 ms. Require the toe to stay within 25 mm of the floor and the ankle within 125 mm for the whole interval. Report a separate check up to 170 mm at the ankle for heel rise. A missing window gives no score.

For a wall retest, tap F4, run straight into a tall flat wall and keep W down for three seconds after contact. Back away, repeat at about 15° to either side, then glance along the wall at 30–45°. Tap F4 to finish. Record game audio separately if steps continue while both feet are still.

Use `wall_blocked` and `ws_plant` to distinguish contact from planted feet. Check `ws_weight` for the hand brace. Compare consecutive rows of the cumulative player counters. `steps_emitted` counts Locomotion dispatches, `steps_suppressed` counts muted native steps, `steps_forwarded` counts native steps allowed through and `steps_bus` counts grounded steps from OSF Locomotion API clients. Suppression can keep increasing while the player is stationary. F7 does not record the final audio mix.

To replay a grounded turn offline with the installed holstered clips, run `osf-locomotion-matching-test.exe --replay capture.csv --pack Locomotion.ozzpack --pose-csv poses.csv` with the paths to the F7 trace and pack. Omitting `--pack` uses the loose assets. The replay starts from rest. Compare clip, foot and phase with the recorded selection before attributing a result to a specific live turn.

### Movement and pose handoffs

- In adaptive first person, cast while moving and while stopped. Repeat at 30, 60 and 120 Hz and during slow time. Check that movement resumes at cast end and that input polling does not shorten the cast. Open and close a menu while holding movement and check for a surge on return.
- With a first-person body provider, release its pose lease during a pause or duplicate model update. Check that the next replay leaves the body untouched. Reacquire the lease and confirm that a fresh pose appears.
- With a movement provider, compare stops from the same speed at braking scales 1, 2 and 3. Each increase should shorten the stop. Supersede a drive carrying exit velocity, poll telemetry, then release both drives before another movement step. Check for stale momentum.
- Trace a provider's `AdditiveZ` at +3 m/s on a 1/60 s step. Compare the final vertical delta with the native delta before collision handling. Expect 5 cm of added travel through both the ordinary arbiter path and a direct touchdown commit. Record the values at both hooks to confirm how the engine forwards the delta.

## Animation quality and release criteria

### Establish the safe ranges

1. **Sweep each control.** Extend the [offline suites](WORKBENCH.md#offline-tests) using the production resolver, mover, predictor, matcher and pose solver. Exercise each step, bounds, values between steps, out-of-range numbers, NaN and infinity. Run the nine named combinations at neutral and each slider's extremes. For Custom, test the 27 low, midpoint and high gait triples per style, plus exact named triples. Include a replacement walk pack and a conditional combat pack.
2. **Exercise combinations.** Cover every pair of low, neutral and high choices across the remaining sliders. Add explicit worst cases below. Record the generated cases and seed. Run deterministic movement at 30, 60, 120 and 144 Hz, uneven steps, a 50 ms hitch, paused updates and repeated compose passes. Sweep more densely around any clip switch, abrupt change or solver limit.
3. **Set limits before evaluating the candidate.** Keep the existing checks below on their original fixtures. For additional measures, collect five baseline repetitions per fixture, same build configuration and machine. Freeze the observed range with timing tolerance of one simulation tick and position tolerance of the measured capture resolution. Record thresholds and units with the fixture. Require a measurable endpoint effect beyond repeat noise, monotonic intermediate results within tolerance and unrelated measures inside their reference bands. Repeat noisy baselines before judging changes.
4. **Narrow failing ranges.** Save a minimal replay for every failure. Fix the underlying behavior or move the offending boundary inward and rerun neighboring steps and combinations. Publish the common passing range across styles and speeds. If no useful shared range survives, keep that control private pending a fix. Never silently ignore a selectable endpoint or loosen a solver limit to hide sliding.

| Worst case | Failure to look for |
| --- | --- |
| Fastest jog, shortest stop, fastest restart on either foot | Toe scrape, sliding stance, extra step or backward hitch |
| Fastest sprint, tightest turn, maximum bank and abrupt reversal | Foot crossing, hip snap, speed spike or repeated pivot selection |
| Slowest walk, longest stop, tiny stick input and camera orbit | Idle chatter, doubled step, unstable gaze or forced rotation |
| Maximum arm spread and suit clearance at a wall, then draw and aim | Shoulder pop, torso clipping or residual arm pose |
| Walk, jog and sprint stops into a long idle, landings on the spot and rising from a crouch, in clothing and a spacesuit. Repeat with 360 movement off | Leaning on after the body has stopped, shoulders that dip and snap up, a stiff back over bent knees, or hands in the hips or suit |
| Heaviest body of each sex, idle, walk, run and sprint in clothing and a spacesuit | Hands or forearms sinking into the belly or hips, or arms held unnaturally wide |
| Maximum slope, lean and pelvis response on stairs and landing | Knee overextension, penetration, oscillation or duplicate touchdown |
| Rapid changes during a plant, weapon swap, jump, pause or scene takeover | Mixed settings revisions, stale pose, lost input or doubled audio |

### Required checks

| Evidence | Acceptance |
| --- | --- |
| [Motion quality](../../tests/MotionQualityTest.cpp) | Zero non-finite transforms. In the existing rapid zigzag, fully locked drift below 1.5 cm per frame and peak hip or leg joint step at most 55° at 30 Hz, 35° at 60 Hz and 22° at higher tested rates. |
| [Walk and restart](WORKBENCH.md#offline-tests) | Retain the existing under-1 cm support drift and backward ankle travel checks and over-25 cm forward travel for each foot in one second on the reference restart. Additionally measure cumulative world-space stance drift from contact to release using the heel or toe actually supporting the body. Exclude swing and intentional heel lift. Check both feet and the final composed pose. |
| [Travel scoring](../../tools/workbench/feel/travel.py) | On level ground, three runs per gait. Median steady speed within 1% of target and cadence within 2% of the established reference for named profiles. For intermediate speeds, compare cadence at the same speed across styles, inspect cadence and step length against endpoint trends and require a reviewed reference capture before accepting a new speed range. |
| Timing and handoff | No duplicated events, skipped support phases, additional movement during a lock, stale external claims or unexplained missing samples. Preserve the [workbench assertions](WORKBENCH.md#read-a-report) on default settings. With bracing off retain wall position, stop, slide and release checks while separately requiring zero settled visual brace. |
| [Performance](PROFILING.md#read-the-results) | After warm-up, compare equal routes of at least 5,000 advancing samples. Keep mean and p95 player plugin time within 300 µs per frame. Record native compose time separately. No new steady-state allocations or settings API calls per frame. |
| Visual acceptance | Compare synchronized real-time and slow-motion side, rear and front views against neutral. Inspect boot contact, knees, shoulder clearance, head wrap, torso balance and recovery. Listen for missed or repeated steps. A visible regression blocks the affected range even if numerical checks pass. |

### Release sign-off

- Extend [Test-Locomotion.ps1](../../tools/Test-Locomotion.ps1) and the workbench with reproducible settings cases and offline rescoring. Test the scorer against known failures and incomplete captures. Attach the settings revision, requested and effective values, markers, raw traces, screenshots, build and asset hashes, machine-readable result and cleanup status. Use the [existing result codes](WORKBENCH.md#read-a-report). Missing fixtures and failed cleanup block sign-off.
- Exercise edits from the actual menu. Open each group, check labels and units at large text size, drag to both limits, enter a value between steps and switch styles. Verify a reset, close and reopen, then restart. Confirm the displayed values and measured movement agree. Check held input on return to gameplay and confirm one press changes the style exactly once.
- For requested [live tests](WORKBENCH.md#live-tests), use isolated sessions. Verify the exact release package with external observations of movement, menu state, reset, persistence and key dispatch. Separately use a private instrumented build with the same assets to inspect prediction, contact, pose and event timing. Keep instrumentation out of the player package.
- Exercise Settings absent, supported, incompatible and missing schema. Cover keyboard and physical controller, clothing and spacesuit, both player rigs, camera-facing and 360° movement, weapon draw and aim, first-person handback, quickload, Animation scenes, Parkour and [other compatibility cases](#manual-test-cases). Record gaps separately.
- Before shipping, update the README, both INIs, Settings hints, test commands and the release report with the actual accepted ranges and exceptions. Verify the four-file release allowlist and default behavior on a clean install and an upgrade. Keep any unfinished control out of the public schema and retain previous user values.
