# Player settings implementation plan

> Archived evidence from earlier builds. See the [current settings](../../../README.md#settings) and [test procedures](../WORKBENCH.md) for current behavior.

**All five implementation phases are in place.** The [current menu](../../../assets/settings/osf.locomotion.json) has 24 gameplay settings, one menu-only **Show advanced tuning** toggle, and two unbound shortcuts. Responsive and Matched remain the defaults. See the [slide toggle checks](VALIDATION.md#combat-slides), [earlier menu checks](SETTINGS_BASELINE.md#complete-menu) and [player guide](../../../README.md#settings).

The first use case is a player who likes Responsive turns and animation but wants to stop sooner. They should be able to shorten a jog stop without changing steady speed, acceleration, turning or how much their character leans at a given acceleration. The last distinction matters because a harder stop can itself change the pose.

## Menu contract

The tables give the current development ranges. Percentages are relative to the selected style with existing INI tuning applied. A value of 100 preserves that result. Use 5 percentage point increments unless specified. Put units, direction of effect and prerequisites in the label or hint.

Turning off **Enable OSF Locomotion** hides the other settings. While it is on, General keeps both mode switches available. Select a dimmed control to read its `disabledHint`. Lowered-weapon turning and wall bracing require **360 movement**. **Movement style** requires **Motion matching**. **Movement speed** requires both. Choosing **Custom** reveals the Walk, Jog, and Sprint speed sliders inline under **Movement speed** (requiring both switches as well because a disabled speed selector can still hold Custom).

The schema uses `groupVisibleWhen` for conditional sections. Motion matching reveals **Animations** and **Advanced**. Turning on **Advanced → Show advanced tuning** (`showAdvanced`, menu-only, defaults off) reveals **Advanced - Body**, and with **360 movement** on also reveals **Advanced - Movement**. In OSF Settings, `Advanced`, `Advanced - Movement`, and `Advanced - Body` fold under one **Advanced** sidebar entry. These rules affect the menu only. Hidden and disabled settings retain their values.

The keys below omit the existing `locomotion.` prefix. Preserve old IDs, including the `smooth` enum value displayed as Weighted. Use the same semantics in the [release INI](<../../../assets/OSF Locomotion.ini>) and development INI.

### General

| Control | Key | Default and behavior |
| --- | --- | --- |
| Enable OSF Locomotion | `enabled` | On. Suspend OSF player movement and animation together, retaining all other preferences. |
| Movement style | `feelPreset` | Responsive. Snappy starts and stops quickest. Weighted starts more slowly and stops sooner than Responsive from a jog. |
| Movement speed | `speedProfile` | Matched. Keep Fast Sprint and Vanilla. Custom reveals independent gait sliders right below. |
| Walk speed (m/s) | `customWalkMps` | 1.69 (1.09–1.69). Shown inline when Custom is active with both mode switches on. |
| Jog speed (m/s) | `customJogMps` | 3.83 (3.83–5.00). Shown inline when Custom is active with both mode switches on. |
| Sprint speed (m/s) | `customSprintMps` | 5.98 (5.98–7.75). Shown inline when Custom is active with both mode switches on. |
| 360 movement | `directional` | On. Turn off for camera-facing movement or to let another mod such as Stride control facing. |
| 360 with lowered weapon | `loweredWeapon360` | On. Requires 360° movement. Aim, attack and special states still take priority. |
| Motion matching | `motionMatching` | On. Off retains optional 360° facing with native animations and travel. |

Use 0.01 m/s precision for Custom speeds. These intervals span existing profile endpoints and guarantee walk < jog < sprint even during edits. The stop replay includes mixed speed triples and a dense Snappy jog sweep. In named profiles all three speeds are automatic, subject to the existing INI walk override. Selecting Custom activates the last saved triple, initially Matched. Switching back restores the named profile without erasing custom values. Keep the legacy 1.00–2.60 m/s INI walk range for existing profiles.

### Animations

| Control | Key | Default and behavior |
| --- | --- | --- |
| Combat footwork | `combatLocomotion` | On. Requires matching. Off hands ordinary drawn-weapon footwork back to Starfield, including lowered weapons. Facing and slides have separate controls. |
| Slides | `slideAnimations` | On. Requires matching and Gymnastics rank 1. Off leaves both holstered and drawn slides to Starfield. Apply changes on the next slide and preserve the current recovery. |
| Jumps and landings | `jumpAnimations` | On. Off yields the ordinary airborne sequence through landing to Starfield. |
| Wall bracing | `wallBracing` | On. Off removes the upper-body reaction. Keep obstruction detection, foot settling and sliding along walls. |

Camera-facing strafing uses Starfield's target speed. Neither Custom nor a named profile overrides aiming speed. Wall bracing requires eligible holstered 360° travel. Keep both facing and matching switches independently usable.

### Shortcuts

| Action | Action ID | Default | Result |
| --- | --- | --- | --- |
| Toggle locomotion | `toggleLocomotion` | Unbound | Change the same master value shown in General |
| Cycle movement style | `cycleStyle` | Unbound | Weighted → Responsive → Snappy → Weighted, preserving adjustments |

### Advanced

| Control | Key | Default and behavior |
| --- | --- | --- |
| Show advanced tuning | `showAdvanced` | Off. Menu-only toggle revealing `Advanced - Movement` and `Advanced - Body` (not read by runtime or INI). |

### Advanced - Movement

| Control | Key | Default | Range | Positive direction |
| --- | --- | ---: | ---: | --- |
| Acceleration | `accelerationPct` | 100% | 85–115% | Reach the target speed sooner |
| Stopping distance | `stopDistancePct` | 100% | 95–120% | Travel farther after release |
| Turn responsiveness | `turnResponsePct` | 100% | 85–115% | Change direction sooner at walk and jog |
| Sprint turning | `sprintTurnPct` | 100% | 90–110% | Follow a tighter sprint curve |

Start with ordinary upright, grounded 360° movement under OSF animation control, including eligible lowered-weapon travel. Preserve current strafe, crouch, scripted movement, airborne and external control paths. Keep surface effects and native speed restrictions authoritative. Describe percentages as tuning relative to a style. Collision, approach speed and terrain affect actual distance.

### Advanced - Body

| Control | Key | Default | Range | Scope |
| --- | --- | ---: | ---: | --- |
| Arm spread | `armCarriageDeg` | 0° | −6° to +6° by 0.5° | Existing full-body offset in clothing and suits |
| Spacesuit arm clearance | `suitClearancePct` | 100% | 75–125% | Extra separation only with visible suit |
| Turn lean | `turnLeanPct` | 100% | 0–125% | Added sideways bank |
| Start and stop lean | `accelLeanPct` | 100% | 0–125% | Added forward and backward pitch |
| Weight transfer | `weightTransferPct` | 100% | 0–105% | Dynamic pelvis dip during steps, braking and landing |
| Slope posture | `slopePosturePct` | 100% | 0–125% | Added uphill, downhill and cross-slope adjustment |
| Head tracking | `cameraLookPct` | 100% | 0–100% | Camera-driven look only, preserving turn anticipation and external targets |

Zero removes the named procedural contribution. Authored clip motion remains. Upper-body controls yield to weapons and other owners. Keep terrain support, foot locks and outfit clearance floors active at every value.

Keep lateral friction and smoothing, blend duration, raw turn rates, matching costs and IK limits out of the menu. Separate momentum, crouch, standing turn, foot planting and footstep switches are follow-up candidates outside these 25 controls. Each would need its own behavior and recovery tests.

## Implementation order

Deliver each phase with its production tests. Prototype new ranges in private fixtures first. Publish a control in the release schema only after its individual and combined checks pass.

### 1. Capture the baseline and centralize configuration

The [settings baseline](SETTINGS_BASELINE.md) records the original release in game and the before/after engine-free comparison. The resolver reproduced the original results, including 23 failures in the expanded stop replay. The [walk-stop correction](SETTINGS_BASELINE.md#walk-stop-correction) fixed the 20 failing walks and preserved the Responsive traces. Use the [Snappy jog correction](SETTINGS_BASELINE.md#snappy-jog-correction) as the Phase 1 stop reference. All 80 cases pass, including the three former 30 Hz failures. The [30 Hz video review](SETTINGS_BASELINE.md#snappy-jog-video-at-30-hz) shows a quick final swing and a stable plant.

Keep the original 2% cadence gate. Retain the [Weighted launch measurements](SETTINGS_BASELINE.md#weighted-cadence-investigation) and the [Matched Responsive miss and repeats](SETTINGS_BASELINE.md#live-checks-after-the-jog-correction). Use the [longer steady jogs](SETTINGS_BASELINE.md#longer-steady-jogs) to check whether a short-window miss persists after launch.

- Pin the implementation starting commit, runtime, pack and optional plugin versions. Repeat the [travel](../WORKBENCH.md#compare-steady-travel-speeds) and [feel](../WORKBENCH.md#compare-vanilla-movement-and-presets) courses for the nine existing style and speed combinations. Record the settings, motion traces and reference video. Include representative existing INIs with tuning and key overrides. Earlier [results](VALIDATION.md#release-cleanup-regression) inform the checks but do not qualify new controls.
- In [LocomotionConfig.h](../../../src/Config/LocomotionConfig.h), separate saved preferences from the derived `FeelProfile`. Route boot, resets, menu changes and shortcuts through one engine-free resolver. Start from fresh preset values every time. Apply legacy INI tuning, use successfully read Settings values for shared keys, resolve gait speeds, adjust speed-dependent launch and braking, then apply relative percentages once. Preserve the existing live arm spread precedence. Finally call `SyncTrajectoryFromMover` after all mover changes.
- Retain legacy INI aliases, commented defaults and the walk override across preset changes. For existing slope and pelvis settings, 100% uses the INI scale, with the final product bounded by the existing 0–2 limits. Document that zero in the INI disables that contribution. Reset restores schema defaults with legacy tuning still applied. Keep OSF Settings optional.
- Validate finite values, bounds and gait ordering for every input path, including numeric entry between slider steps. Keep the last valid group on an invalid live edit. At startup fall back to valid INI values or defaults and report the rejected group once. Test repeated edits, reversed change order, unknown keys, failed reads and full reset. Schema, defaults, labels and parser tests must agree.

**Exit check.** Neutral settings reproduce the previous effective fields, clip choices, event sequence and movement traces on deterministic fixtures. Repeated style and speed changes cause no drift. No changes to the published Character Bus ABI or pack format.

### 2. Connect the menu, master switch and shortcuts

See the [Phase 2 measurements and remaining checks](SETTINGS_BASELINE.md#phase-2-settings-and-shortcuts).

- [Startup](../../../src/main.cpp) reads the INI and connects to OSF Settings at SFSE `kPostLoad`. [SettingsBridge](../../../src/Config/SettingsBridge.cpp) subscribes before reading, refreshes when the provider is ready and reads the full set on changes and reset. The latest request publishes one immutable revision. The bridge holds no configuration lock across provider calls.
- [Movement](../../../src/Movement/DirectionalController.cpp) carries that revision with the velocity sample through prediction and [pose composition](../../../src/Animation/LocomotionDriver.cpp). Keep the last sample and its settings together even if compose runs before the next filter. Coalesce edits during a pause, brake, pivot or landing. A master change can interrupt an action. World and model resets clear action holds.
- [Input](../../../src/Input/InputObserver.cpp) combines the two routes once per action and preserves private marker priority. A registered action belongs to Settings even when unbound. The INI provides standalone controls and per-action fallback on registration failure. Connected shortcuts serialize writes outside callbacks and read back the saved preference. A failed write leaves the old value in effect. Standalone shortcuts last for the session.
- Saved enablement is separate from database, hook and rig readiness. A shortcut cannot bypass startup failure. Turning off uses the existing facing, movement, pose and footstep handoffs. Preserve external owners and resume from the current motion and pose.

Keep testing both callback orders, paused and duplicate composition, interrupted actions, focus loss, menus, held and rebound keys, failed writes, restart and save reload. Include movement, aiming, air, a scene and a failed pack load. Check foot contact and simulation-time smoothing when introducing continuous controls.

### 3. Qualify body adjustments and animation handoffs

The [body control checks](SETTINGS_BASELINE.md#phase-3-body-controls) cover the first two items. The initial 125% weight transfer proposal exceeded the Snappy settling limit. Keep the same limit for future changes.

- In [PoseWarping.h](../../../src/Animation/PoseWarping.h), scale suit-specific clearance independently of the signed arm offset. Preserve shoulder limits and outfit blending. Scale lateral and longitudinal lean separately on both captured and procedural paths before their safety clamps. Preserve crouch, wall, authored curve and braking masks. Adjust camera yaw and pitch contributions before blending movement intent and cooperative look targets on both aim-offset paths. Respect head and upper-body leases.
- Use the existing [slope posture](../../../src/Animation/BodyDynamics.h) and [pelvis dynamics](../../../src/Animation/FootLockIK.h) inputs. Blend to zero without a vertical snap. Leave terrain correction, leg reach and foot constraints independent. Test each axis alone and combined, including maximum downward pitch with maximum weight transfer on stairs.
- In [LocomotionDriver.cpp](../../../src/Animation/LocomotionDriver.cpp), separate the visual wall weight from [contact and stop logic](../../../src/Animation/WallResponse.h). Fade posture, arm reach and brace-related lean suppression together. Compare identical blocked contacts and slide distances with bracing on and off.
- In [AirborneController.h](../../../src/Animation/AirborneController.h), latch the jump choice at takeoff or ledge departure. While disabled, keep native movement and pose through touchdown, release ground IK and reacquire smoothly once grounded. Keep detecting boost, mantle, low gravity, external glide and other native yields. Test a midair edit, first landing, immediate second jump and a cancelled handoff. Require one touchdown and no duplicate sound.

### 4. Tune movement one outcome at a time

Implement stopping distance first as a complete slice through [SmoothMover](../../../src/Movement/SmoothMover.h), [prediction](../../../src/Matching/TrajectoryPredictor.h), [stop matching](../../../src/Matching/StopDistanceMatcher.h) and final foot placement. Repeat for acceleration, regular turning and sprint steering. Keep each adjustment independent in the resolver.

| Control | Implementation work | Check on the same input |
| --- | --- | --- |
| Stopping distance | Calibrate the [Responsive spring](../../../src/Movement/BrakeSpring.h) and the other styles' drag and deceleration separately. Share the predicted distance and time with clip selection and playback. Preserve the planted step, pivot exit and interruptibility. | Measure travel after release to settled position at fixed approach speed. Check walk, jog, sprint, both lead feet and release during a cut. |
| Acceleration | Coordinate straight launches, acceleration caps and sprint ramp. Changing only `AccelRate` misses preset-specific launches. Leave target speeds and braking intact. | Measure time to 90% speed, first contact and walk-to-jog transition. |
| Turning responsiveness | Coordinate yaw smoothing, turn limits and lateral steering, including Responsive's jog curve. Keep reversal selection, aim snap and final facing stable. | Measure time to change travel by 80°, forward carry and heading overshoot. Compare camera sweeps with keyboard cuts. |
| Sprint turning | Tune sprint steering and lateral grip together. Blend through sprint entry and exit. Retain the planted reversal and existing limits on rapid direction changes. | Measure turn radius at fixed speed and input, speed loss, diagonal cuts, circles and held reversals in both directions. |

**Exit check.** Increasing each slider moves its measured outcome in the advertised direction. Compare against neutral at the same gait and style. A shorter stop must not slow the approach. A tighter sprint turn must not alter jog steering. Check the actual mover against prediction through release and restart, including friction and braking from surface plugins.

### 5. Add Custom speeds and qualify the complete menu

- Resolve the three speeds together. Update [gait selection](../../../src/Movement/DirectionalMath.h), the mover, prediction, matching query and braking from the same values. For Custom, interpolate speed-dependent Snappy stop and Responsive launch tuning between measured endpoints instead of branching solely on the Vanilla enum. Reproduce all three named triples first.
- Audit fixed gait constants individually, including the slow-walk test in stop matching. Preserve authored clip speeds as references for playback. Preserve native walk caps, speed modifiers, analog continuity and crouch speeds. Never multiply actor speed again to compensate for an animation mismatch.
- Keep [per-clip playback and stride limits](../../../src/Matching/MotionMatcher.h) in force. Record actual playback rate, stride scale, time at the limits, contact timing and residual foot motion. Check starts, arcs, slopes and pivots separately from straight loops. If the pose cannot cover the distance, reduce the selectable range or improve the relevant clips and retest.

## Animation quality and release criteria

### Establish the safe ranges

1. **Sweep each control.** Extend the [offline suites](../WORKBENCH.md#offline-tests) using the production resolver, mover, predictor, matcher and pose solver. Exercise each step, bounds, values between steps, out-of-range numbers, NaN and infinity. Run the nine named combinations at neutral and each slider's extremes. For Custom, test the 27 low, midpoint and high gait triples per style, plus exact named triples. Include a replacement walk pack and a conditional combat pack.
2. **Exercise combinations.** Cover every pair of low, neutral and high choices across the remaining sliders. Add explicit worst cases below. Record the generated cases and seed. Run deterministic movement at 30, 60, 120 and 144 Hz, uneven steps, a 50 ms hitch, paused updates and repeated compose passes. Sweep more densely around any clip switch, abrupt change or solver limit.
3. **Set limits before evaluating the candidate.** Keep the existing checks below on their original fixtures. For additional measures, collect five baseline repetitions per fixture, same build configuration and machine. Freeze the observed range with timing tolerance of one simulation tick and position tolerance of the measured capture resolution. Record thresholds and units with the fixture. Require a measurable endpoint effect beyond repeat noise, monotonic intermediate results within tolerance and unrelated measures inside their reference bands. Repeat noisy baselines before judging changes.
4. **Narrow failing ranges.** Save a minimal replay for every failure. Fix the underlying behavior or move the offending boundary inward and rerun neighboring steps and combinations. Publish the common passing range across styles and speeds. If no useful shared range survives, keep that control private pending a fix. Never silently ignore a selectable endpoint or loosen a solver limit to hide sliding.

| Worst case | Failure to look for |
| --- | --- |
| Fastest jog, shortest stop, fastest restart on either foot | Toe scrape, sliding stance, extra step or backward hitch |
| Fastest sprint, tightest turn, maximum bank and abrupt reversal | Foot crossing, hip snap, speed spike or repeated pivot selection |
| Slowest walk, longest stop, tiny stick input and camera orbit | Idle chatter, doubled step, unstable gaze or forced rotation |
| Maximum arm spread and suit clearance at a wall, then draw and aim | Shoulder pop, torso clipping or residual arm pose |
| Maximum slope, lean and pelvis response on stairs and landing | Knee overextension, penetration, oscillation or duplicate touchdown |
| Rapid changes during a plant, weapon swap, jump, pause or scene takeover | Mixed settings revisions, stale pose, lost input or doubled audio |

### Required checks

| Evidence | Acceptance |
| --- | --- |
| [Motion quality](../../../tests/MotionQualityTest.cpp) | Zero non-finite transforms. In the existing rapid zigzag, fully locked drift below 1.5 cm per frame and peak hip or leg joint step at most 55° at 30 Hz, 35° at 60 Hz and 22° at higher tested rates. |
| [Walk and restart](../WORKBENCH.md#offline-tests) | Retain the existing under-1 cm support drift and backward ankle travel checks and over-25 cm forward travel for each foot in one second on the reference restart. Additionally measure cumulative world-space stance drift from contact to release using the heel or toe actually supporting the body. Exclude swing and intentional heel lift. Check both feet and the final composed pose. |
| [Travel scoring](../../../tools/workbench/feel/travel.py) | On level ground, three runs per gait. Median steady speed within 1% of target and cadence within 2% of the established reference for named profiles. For intermediate speeds, compare cadence at the same speed across styles, inspect cadence and step length against endpoint trends and require a reviewed reference capture before accepting a new speed range. |
| Timing and handoff | No duplicated events, skipped support phases, additional movement during a lock, stale external claims or unexplained missing samples. Preserve the [workbench assertions](../WORKBENCH.md#read-a-report) on default settings. With bracing off retain wall position, stop, slide and release checks while separately requiring zero settled visual brace. |
| [Performance](../PROFILING.md#read-the-results) | After warm-up, compare equal routes of at least 5,000 advancing samples. Keep mean and p95 player plugin time within 300 µs per frame. Record native compose time separately. No new steady-state allocations or settings API calls per frame. |
| Visual acceptance | Compare synchronized real-time and slow-motion side, rear and front views against neutral. Inspect boot contact, knees, shoulder clearance, head wrap, torso balance and recovery. Listen for missed or repeated steps. A visible regression blocks the affected range even if numerical checks pass. |

### Release sign-off

- Extend [Test-Locomotion.ps1](../../../tools/Test-Locomotion.ps1) and the workbench with reproducible settings cases and offline rescoring. Test the scorer against known failures and incomplete captures. Attach the settings revision, requested and effective values, markers, raw traces, screenshots, build and asset hashes, machine-readable result and cleanup status. Use the [existing result codes](../WORKBENCH.md#read-a-report). Missing fixtures and failed cleanup block sign-off.
- Exercise edits from the actual menu. Open each group, check labels and units at large text size, drag to both limits, enter a value between steps and switch styles. Verify a reset, close and reopen, then restart. Confirm the displayed values and measured movement agree. Check held input on return to gameplay and confirm one press changes the style exactly once.
- For requested [live tests](../WORKBENCH.md#live-tests), use isolated sessions. Verify the exact release package with external observations of movement, menu state, reset, persistence and key dispatch. Separately use a private instrumented build with the same assets to inspect prediction, contact, pose and event timing. Keep instrumentation out of the player package.
- Exercise Settings absent, supported, incompatible and missing schema. Cover keyboard and physical controller, clothing and spacesuit, both player rigs, camera-facing and 360° movement, weapon draw and aim, first-person handback, quickload, Animation scenes, Parkour and [other compatibility cases](../MANUAL_TESTING.md#manual-test-cases). Record gaps separately.
- Before shipping, update the README, both INIs, Settings hints, test commands and [validation record](VALIDATION.md) with the actual accepted ranges and exceptions. Verify the four-file release allowlist and default behavior on a clean install and an upgrade. Keep any unfinished control out of the public schema and retain previous user values.
