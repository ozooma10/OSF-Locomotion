# Movement workbench

## Manual movement checks

Use the [standard development build](PLAN.md#generate-the-motion-libraries) with both rebuilt motion libraries. Run `xmake dev` with Starfield closed. Check the plugin log for 263 holstered and 322 combat clips. The development DLL reads loose banks and ignores any older base `Locomotion.ozzpack` beside them. The release uses the matching packed banks.

F11 saves the previous three seconds of movement and bone poses, including the wall and footstep columns. F7 starts and stops a longer recording. Both shortcuts are development features.

For the first pass use third person, holstered, on flat ground. Try sprinting into a wall on either stride and leaving immediately. Reverse A ↔ D while sprinting, steer into a sustained curve, then jump laterally and change direction before landing. Test short walk and run changes separately with a weapon drawn. Check the feet-first slide with a holstered weapon and the kneeling slide with a drawn weapon.

For a diagonal sprint crossover, keep the camera steady and hold W+A until sprinting at full speed. Keep W and sprint active, release A and press D. Hold the new direction for half a second. Repeat from W+D to W+A. Try a direct swap and a short pause on W. The first diagonal needs 80 ms, the W-only gap can last up to 160 ms and the new diagonal needs 45 ms. A steady diagonal runs straight once the body aligns. To test a banked curve, sprint forward and pan smoothly to one side. To test the boot correction, sprint with W+A, release sprint and reverse to S+D, then mirror the sequence.

For held sprint, stay in third person with the camera still. Hold sprint throughout. Reverse W to S and S to W after 1.23 s in the first direction. Try A to D and D to A after 0.92 s and 1.23 s. Include a 48 ms neutral gap on the shorter approach. Keep the second direction down for at least 1.25 s. Check the planted boot while the body turns and the next step as speed returns. A short stop selection during a neutral gap must yield when the opposite direction arrives.

For a recorded comparison, align the videos to the first opposite input in the F7 trace using the capture timestamps. Inspect at quarter speed. Between 250 and 800 ms after input, measure final world-space toe and ankle displacement over 30–50 ms. Require the toe to stay within 25 mm of the floor and the ankle within 125 mm for the whole interval. Report a separate check up to 170 mm at the ankle for heel rise. A missing window gives no score.

For a wall retest, tap F7, run straight into a tall flat wall and keep W down for three seconds after contact. Back away, repeat at about 15° to either side, then glance along the wall at 30–45°. Tap F7 to finish. Record game audio separately if steps continue while both feet are still.

Use `wall_blocked` and `ws_plant` to distinguish contact from planted feet. Check `ws_weight` for the hand brace. Compare consecutive rows of the cumulative player counters. `steps_emitted` counts Locomotion dispatches, `steps_suppressed` counts muted native steps, `steps_forwarded` counts native steps allowed through and `steps_bus` counts grounded steps from Character Bus clients. Suppression can keep increasing while the player is stationary. F7 does not record the final audio mix.

To replay a grounded turn offline with the installed holstered clips, run `osf-locomotion-matching-test.exe --replay capture.csv --pack Locomotion.ozzpack --pose-csv poses.csv` with the paths to the F7 trace and pack. Omitting `--pack` uses the loose assets. The replay starts from rest. Compare clip, foot and phase with the recorded selection before attributing a result to a specific live turn.

## Synchronized remote reviews

Use the shared harness guide in `OSF Test Harness/tools/media/README.md`. Its signed `Submit-CloudReview.ps1` uses a prebuilt private packed workbench with `OSFFeelProbe` and an isolated wall fixture. Standard replays the same course without video. Visual requests 60 FPS and Precision requests 120 FPS. Both retain the observed frame timestamps.

The five markers are A to D, D to A, left and right jump starts with a late change of landing direction, and a sprint into the wall. The driver sets a full-body camera, aligns to the lane, and timestamps the input edges. The scorer reads clip names from the verified pack. A directional jump needs the requested lateral takeoff, a nonforward landing, observed rise and grounded recovery. Inspect the named stages separately. A capture requires complete timestamps and overlap, at least 95% of target cadence and a maximum gap of three target intervals. The original exit code remains authoritative for that attempt.

The wall trial requires the sprint hand brace at the stop. The trace reports 3 or 4 for the sprint takes. At least one blocked brace sample must have layer weight above 0.55 and horizontal speed below 0.2 m/s. Primary pose selection alone does not describe this overlay.

After verifying media delivery, use Python 3.11+ with PyAV on the workstation. Pass one or more complete run directories and the exact pack. Keep generated output separate from the raw receipts.

```powershell
python -B tools/workbench/review_video.py --pack $usedPack --out $review $lanRun $remoteRun
```

Open `index.html` to compare runs by event time. Each quarter-speed MP4 retains original encoded frames with WGC time deltas multiplied by four. Every frame has a corresponding CSV row. The nearest controller QPC timestamp continues across airborne movement when the movement filter yields. Zero is the opposite key, the jump key or the first blocked wall brace. The time difference to the nearest sample does not measure rendering latency. Inspect ankle movement alongside the video. Toe contact, GPU presentation and perceptual quality require independent evidence.

The player re-scores markers with the local rules and displays the recorded job outcome separately. To inspect a recovered prefix of a blocked job with telemetry, append its directory after a full run and add `--with-interrupted`. The selector labels these runs partial. Unavailable actions disable that option and show the ID and status of a different run. Never count an unexecuted action. Review telemetry and signed file identities before comparing different fixtures, camera positions or frame rates.

Use the [build guide](PLAN.md) to configure xmake and generate the motion libraries. Run commands from the repository root.

## Offline tests

```powershell
xmake test
& build/windows/x64/releasedbg/osf-locomotion-matching-test.exe --body-stops
& build/windows/x64/releasedbg/osf-locomotion-matching-test.exe --menu-stops
python -m unittest discover -s tools/workbench -v
python -m unittest discover -s tools/workbench/feel -v
python -m unittest discover -s tools -p "test_*.py" -v
python -m unittest discover -s tools/profiling -v
python -m unittest discover -s tools/retarget_gasp -p "test_*.py" -v
```

The C++ tests exercise movement, poses, matching, integration and pack loading. Run `--body-stops` from the repository root for the [full weight transfer sweep](SETTINGS_BASELINE.md#phase-3-body-controls). It applies the normal stop limits at every slider step, with and without a spacesuit. Use `--menu-stops` for the [named and Custom stop sweep](SETTINGS_BASELINE.md#complete-menu). The Python suites test movement analysis, profiling reports and asset generation. The retargeting suite skips its integration cases when the sample or skeleton is missing.

For [animation slots](PLAN.md#animation-slots), the Python tests check historical order against both tracked manifests and bake synthetic motion without external assets. The C++ pack test needs both generated libraries. It compares five sampled poses per clip, checks all 585 base bindings and exercises rejection and recovery with an in-memory replacement set. The two replacement loops have different lengths from their targets and arrive in reverse slot order. The test checks the pose, feature indices, untouched slots and forward run selection.

The pack test also compiles the [example](PLAN.md#build-an-animation-pack) and temporary manifests, loads them through production directory discovery and samples the selected Ozz pose. It checks absent packs, unknown player sex, universal fallback, both sex-specific choices, conflicts, mixed banks, invalid inputs, failed rebuilds and removal. Run `build/windows/x64/releasedbg/osf-locomotion-pack-test.exe` from the repository root to see the pose counts.

For a requested live verification, use isolated male and female saves with the example pack. Verify the pack ID in the log, compare steady third-person forward walking on flat ground with a no-pack capture, then switch saves in both directions. Only the female walk should change. Check the transition to running and back, idle, turns and weapon draw. Restore the no-pack setup and restart. The slot index remains the same across providers, so an index alone cannot verify the visible pose.

The [conditional pack tests](../tests/LocomotionPackTest.cpp) compile version 1 and 2 files together. They check both sides of the gravity cutoff, unknown signals, visible suit and draw combinations, exact and generic equipment rules, all five weapon categories, conflicting keywords, same-category reuse, per-slot fallback from exact to category, plugin index mapping, duplicate and invalid conditions, bank reuse, queued read expiry and stale replies after a world reset.

The surface tests send two unrelated provider keys through the bus and the production OSFA v5 pack selector. They check priority, expiry, fallback, combined suit conditions, invalid keys and retired layouts. Movement tests cover uniform and per-gait scales, analog input, native speed modifiers, trajectory prediction and Responsive braking.

The folder test puts the original travel back on `Root` in five built-in clips, builds them with the [standalone workflow](../tools/pack/README.md) and compares every baked feature with the source database. It covers Z-up and Y-up exports, subfolder conditions, runtime loading and rejected files.

The [simple manifest tests](PLAN.md#build-an-animation-pack) compile both shortcut examples and verify ID normalization, automatic archive versions, advanced conditions, per-slot fallback and rejected edits.

The [versioned multi-set example](../tools/pack/examples/weapon-sets.json) compiles to one v3 file. The offline test checks three distinct walks and a shared run, repeated slot and clip pairs, set priority and sex inheritance, manifest order, missing optional plugins, malformed set tables and duplicate IDs. For a requested live check, switch between pistol, rifle and melee items while in strafe mode and compare forward walking and running. All three walks should differ and the run should stay the same.

For a requested live check, install the [low-gravity example](PLAN.md#conditional-animation-packs) alone. Compare straight holstered walking with a visible suit at low and normal gravity. Hide the suit, draw and holster, and restore the original conditions. Check that the original walk returns when any requirement is lost. With an exact equipment pack, switch between matching and unrelated items while holstered and drawn, then reload a different save. Compare the rendered poses and development transition logs. Confirm that removing the examples and restarting restores the original walk.

For a requested live category check, build the [pistol example](PLAN.md#weapon-types). Compare two different pistols and a rifle in the same drawn strafe mode. Both pistols should select the relaxed forward walk. Changing to the rifle should restore the previous walk. Verify the result visually and compare the type recorded on each development pack transition. Switching between pistols with identical winners should produce no transition.

For individual movement results, run these executables from the repository root after `xmake test`.

| Executable in `build/windows/x64/releasedbg/` | Coverage |
| --- | --- |
| `osf-locomotion-matching-test.exe` | Directional selection, 112 walk releases, 224 interrupted walks, 80 interrupted jogs, 128 full-body turns, 16 camera sweeps, 8 held and 8 interrupted walking cuts, 32 pivot releases and 48 timing trials covering the approach, plant, push-off and held reversal at 30, 60, 120 and 144 Hz |
| `osf-locomotion-directional-test.exe` | Responsive walk and jog timing to 5% speed on release and 50% and 90% on restart, braking distance, prediction agreement, 80 reversal choices across four headings and 8 lateral reversals with or without existing rotation |
| `osf-locomotion-workbench-test.exe` | 24 cases at 30, 60, 120 and 144 Hz, including a simulated wall impact with the holstered database and workbench CSV formatting |
| `osf-locomotion-stress-test.exe` | 36 combinations of preset, update rate and speed scaling, including uneven frame times and 50 ms hitches |

The camera sweeps check the blended COM in both directions at 90°/s walking and 120°/s jogging. Each replay stops panning after two seconds, keeps moving for another 417 ms and checks the brake for a second burst of rotation or recoil. The walking cuts check the first 100 ms of a 90° turn from a loop. Pivot releases cover 165°, ±178° and 180° turns interrupted at 300 ms.

The matching test also covers 40 Responsive sprint turns at 30, 60, 75, 120 and 144 Hz. Sweep the camera 95° or 170° to either side in 160 ms with W held. Repeat with sprint ending during the turn. Both capsule and body must keep turning through the braking step. The replay checks body angular acceleration through push-off and requires the character to face within 5° of the target after one second.

To compare [sprint reversals](VALIDATION.md#sprint-reversal-snaps) across builds, use the same motion bank and test runner source for both. Set `$bones` to the full path of a holstered, flat-ground Responsive sprint recording (`bones_*_recent_*.bin`). Use new output names for each build.

```powershell
$bin = 'build/windows/x64/releasedbg'
& "$bin/osf-locomotion-matching-test.exe" --sprint-trace build/turns.csv
& "$bin/osf-locomotion-bonetrace-test.exe" --replay-pivot "$bones" > build/feet.csv
```

The first command runs both keyboard reversals and both camera directions for all three presets at Matched, Fast Sprint and Vanilla speeds at 30, 52, 60, 120 and 144 Hz. Compare matching rows by style, speed, frequency, route, side and frame. Frame zero starts the direction change. Check heading and turn timing alongside the largest ankle step and toe drop through the turn and the following stride.

For [body rotation](VALIDATION.md#body-rotation-during-sprint-reversals), compare `body` (center of mass), `pelvis` (thigh axis) and `shoulders` (upper arm axis). These are world headings in radians. Wrap differences to ±π. On Responsive keyboard reversals, the hips must turn at least 40° and the shoulders at least 60° by the first 90° body sample. Neither may turn back more than 5° while the body turns from 40° to 155°. This window excludes the approach stride and the arm swing on exit. The default matching test also checks consecutive W → S → W without a neutral frame.

The second command feeds recorded PostWarp leg poses and actor transforms through foot placement. Compare successive ankle positions and toe heights in metres with the `recorded_*` columns. Check that the old build reproduces the event first. This replay assumes a flat floor and uses primary clip contact because the recording omits terrain hits and outgoing contact curves. It cannot measure changes upstream of PostWarp. The default matching test covers the two recorded sprint entry phases separately.

To replay a development F7 capture, set `$csv` to its full path and run the following command from the repository root with the holstered motion database and source clips available.

```powershell
.\build\windows\x64\releasedbg\osf-locomotion-matching-test.exe --replay "$csv" --verbose
```

The replay starts from idle with Responsive steering. For keyboard captures it uses both the sprint key and the game's sprint flag, subject to the native walk cap. Older recordings without gait information default to jogging. During unobstructed movement, committed local distance divided by commanded speed estimates the simulation step. The replay falls back to the recorded wall time at rest or when that estimate is unavailable. Check the clip switches against the recording, especially if it begins mid-stride or includes collisions.

For a walk-only capture, add `--walk` to force walking while input is held and enable walk measurements. `Walk plant` reports world-space ankle drift from the last moving pose, toe drift from forefoot contact and the change in fore-aft distance between the feet. `Walk restart` measures how far each foot and the hips retreat from the last stance during the first second of renewed forward walking. The stance measurement tracks the steadier ankle in the first 0.30 seconds.

For a straight restart, walk forward and release with a foot planted ahead. Repeat after facing the camera with S. Resume once as the trailing foot lands, once during the return step and once from idle. `Walk plant` ends at toe-off. `Walk recovery` separates intentional step-back travel from drift of the newly planted ankle. The full-body test limits support drift and backward ankle travel after restart to less than 1 cm. Both feet must advance over 25 cm in the first second.

For Responsive running stops and Snappy upright stops, `Braking plant` reports horizontal ankle and toe movement from near rest (at most 0.08 m/s) until the braking foot lifts. The swing detour measures how much farther the ankle travels than a straight line to its next plant. Check the sample count and `replanted` flag before interpreting short captures.

To check directional stops, hold each of W, A, S and D until the character faces along travel, then release with a steady camera. Expect `Stop_F` in each case. Repeat S twice. Both stops should preserve facing. A sideways or backward slide relative to the body calls for `Stop_LL`, `Stop_RL` or `Stop_B`. Release during a sharp change of direction to exercise `Reface_Stop`.

To inspect a pivot frame by frame, add `--pose-csv "$output"` to the replay command. Choose a new file in an existing directory. The CSV includes capsule heading (`heading_rad`), heading after the root offset (`visual_rad`), blended COM heading after orientation warp (`body_rad`), pelvis and shoulder headings (`pelvis_rad`, `shoulders_rad`), local hip and world ankle positions in metres, clip, phase and blend weight. For scripted crouch trials, add a `crouching` column set to 1 on each crouched frame. The ordinary `crouch` input column only reports the key state. For angular velocity, wrap each heading change to ±π and divide by `sim_dt`. Test quick releases after W to S or W to D, then repeat with a pause before the new input. Check a fresh input during the pivot too.

The pose CSV also records blended contact curves, IK lock weights and world toe positions. Compare several approach lengths to vary the leading foot. For a quick jog restart, release W for about 167 ms and then hold A or D for one second. Check the first contact after the pivot and the handoff into the running loop. A low ankle can still move during toe roll or swing.

Compare the `SW` lines in replay with the original F7 clip indices. The replay carries blended speed and yaw from the previous pose into the next movement step of a reversal. It passes zero neutral yaw through the stop correction. In the recording, compare the filter target `stop_heading` (radians, −1 when inactive), `commit_heading` and actor `heading` across the turn. A turning clip with a frozen heading is a failure even if the offline replay finishes the turn. Older captures omit `stop_heading`.

### Offline hook check

`xmake test` includes two hook suites that run without Starfield.

- `xmake run osf-locomotion-hooks-test` exercises the [movement installer](../tests/HookInstallTest.cpp) with direct and indirect branches, separate predecessors, an undersized trampoline, rollback and retry. The failure cases print expected installation errors. A failed assertion prints `FAIL` and returns a nonzero exit code.
- `xmake run osf-locomotion-entry-hooks-test` runs the [pinned CommonLib tests](../lib/commonlibsf/lib/commonlib-shared/tests/Hooks.cpp) on synthetic executable functions. They cover clean entries, existing jumps, unsupported instructions, duplicate hooks and failed writes.

Run this from the repository root with Python, `pefile`, a clean Steam 1.16.244.0 executable and its matching Address Library. Adjust the paths for your installation.

```powershell
$exe = 'C:\Program Files (x86)\Steam\steamapps\common\Starfield\Starfield.exe'
$library = Join-Path $env:XSE_SF_MODS_PATH 'Address Library for SFSE Plugins\SFSE\Plugins\versionlib-1-16-244-0.bin'
python tools/workbench/verify_hooks.py $exe $library
```

The [verifier](../tools/workbench/verify_hooks.py) reads the plugin's hook declarations, [entry descriptions](../src/State/EntryPoints.h) and pinned CommonLibSF vtable arrays. It checks 17 direct calls, 11 virtual slots and their receiver offsets, two entry prefixes, two caller filters, the screen-space setting reference and the optional weapon wrapper. A missing binding or mismatched file fails the check. Recheck any changed site against the executable before updating the expectations. The check cannot establish live mod load order or gameplay behavior.

## Live tests

### Cloud runners (preferred when online)

Check for an online cloud worker PC first (`active` status) and offload live runs there so this desktop stays free:

```powershell
pwsh -NoProfile -File "../OSF Test Harness/Submit-CloudTest.ps1" -Runners
pwsh -NoProfile -File "../OSF Test Harness/Submit-CloudTest.ps1" -Mod Locomotion -Case Release
pwsh -NoProfile -File "../OSF Test Harness/Submit-CloudTest.ps1" -Mod Locomotion -Case Workbench -ExtraArgs @('-SpeedProfile','Matched')
```

Supported cases: `Release`, `Workbench`, `Stress`, `SprintCurves`, `Wall`, `Combat`, `Feel` (add `-SkipBuild` when the target build/stage already exists, `-NoWait` to queue asynchronously). The submitter builds locally, uploads content-addressed deduplicated blobs + an ECDSA P-256 signed manifest through Cloudflare Access, runs on the worker PC, and downloads the full logs/screenshots/report to `../OSF Test Harness/artifacts/cloud-runs/<jobId>/`. See `../OSF Test Harness/CLOUD_RUNNER.md`.

For signed project scripts use `-ScriptPath tools/Test-Locomotion.ps1`, a private `-RepoRoot` and an explicit `-Include` list. Send only the runner, workbench scripts, selected binaries, staged release and the fixtures needed for that case. Pass `-Interactive -Packed -SkipBuild` with the route flags in `-ExtraArgs`. The built-in cases have their own argument allowlist.

- Use `-AlignLane` with `-Stress` or the five-trial `-MeasureFeel` course when a save faces a wall. Include `build/bin/OSFFeelProbe.dll`. The runner checks the camera direction and turns toward +Y before the first input. Preserve the original attempt and keep the same alignment for all four presets. The tap scorer still requires 40 rest frames and the reversal gate still requires 114–126 FPS.
- In the pinned cell (2876329), the aligned feel course also requests a companion pause and walks to the travel lane. Repeated timed turns can carry the player into cargo. Before each unscored return the driver uses ordinary movement keys to center near (−9, 12) m. The scorer verifies the actor trace within 1.6 m on each axis and rejects mixed setups. The measured jog, reversal and right turn retain their original key timings. Preserve the exact input driver with the scorer when archiving cloud comparisons.
- Use `-BundledFixtures` only in a disposable integration run. Under `build/integration`, mirror the relative paths of the sibling builds below. Put the required MO2 files under `build/integration/mods/<mod name>/`. The temporary profile enables the selected Address Library and the test mods. It copies the bundled dependencies into the temporary harness.
- For `-WithAnimation`, include the compose probe, the Animation and Settings DLLs and the compiled Animation scripts. For `-MultiActor`, add the smoke script and Locomotion’s pair probe and source. For `-ReviewRoute Gym` include `OSF Parkour/assets/dev/OSFParkourGym.esm`. For `Parkour` also supply its DLL, INI and `SFSE/Plugins/OSF/Parkour` assets. Local runs without `-BundledFixtures` use the installed mods and sibling builds.

A run can pass its assertions while the relay blocks the transfer. Inspect both `job.json` and `result.json`. When a media archive exceeds the transfer limit, the reduced download omits PNGs and binary traces. Use `-TraceOnly` on a fresh review route to measure motion without screenshots and record visual coverage separately.

### Starborn powers

Use the standalone packed release, the pinned third-person test save in cell `2876329`, default keyboard bindings (Z for powers) and explicit permission for foreground input on the selected machine. These tests grant powers and change ranks, position and gravity only in disposable sessions. The incoming tests also move Sarah, increase player health and use a temporary Papyrus script. Never run the course on a personal save.

```powershell
$relay = '../OSF Test Harness/Submit-CloudTest.ps1'
& $relay -Runners
& $relay -Mod LocomotionPowers -Case Movement -Interactive
& $relay -Mod LocomotionPowers -Case Casting -Interactive -SkipBuild
& $relay -Mod LocomotionPowers -Case Stacking -Interactive -SkipBuild
& $relay -Mod LocomotionPowers -Case Impacts -Interactive
```

The repository manifest builds the release with `xmake release --no-zip` and the private observer with `xmake build OSFPowerProbe`. Impacts also runs `pwsh -NoProfile -File tools/workbench/BuildPowerFixture.ps1` against the sibling PapyrusSource tree. Only reuse an unchanged stage with `-SkipBuild`. The equivalent project runner flags are `-Interactive -Packed -Powers Movement` with the suite name substituted. The observer and compiled script go in the temporary harness mod. Neither belongs in the release.

| Suite | What it measures |
| --- | --- |
| Movement | Short, medium and long Grav Dash, airborne starts and landings, Phased Time with dash and a strafing Gravity Wave, Moon Form movement and jump attempts, Earthbound starting at 0.25 G and zero G, Personal Atmosphere, Anti-Gravity Field, Gravity Well and Sunless Space. |
| Casting | The other 15 entries in [the vanilla spell list](../assets/dev/osf_powers.txt). Each must spend power, fire and release while the player moves. Targeted casts also check facing at fire. |
| Stacking | Rank X Phased Time with rank V Grav Dash, movement after the dash, Moon Form and recovery. A second sequence checks the same dash during Earthbound and Personal Atmosphere with simultaneous gravity and oxygen readings. |
| Impacts | NPC Sunless Space, Gravity Wave and Supernova, plus the Create Vacuum hazard spell. The scorer requires a player impact, native stagger handling where applicable and movement after the effect. The atmosphere-dependent AI vacuum cast didn't produce a confirmed slow in the test cell. The fixture applies the vanilla hazard spell directly and checks for an 80% speed scale and a measured speed between 70% and 90% of the recovery trial. |

The observer records actor values, pose decisions and graph events through the Character Bus. Inspect `result.json` for runtime, DLL and pack hashes, numbered scenarios and cleanup. Review `powers.json` for individual results. Replay the raw recording with the same suite and scorer revision. Keep the original result alongside any revised score.

```powershell
$run = "../OSF Test Harness/artifacts/cloud-runs/$jobId"
$result = Get-Content "$run/result.json" -Raw | ConvertFrom-Json
if ((Get-FileHash "$run/powers.bin").Hash -ne $result.powerTraceSha256) { throw 'Trace mismatch' }
python tools/workbench/powers.py "$run/powers.bin" --suite $result.powerSuite --output "$run/rescore.json"
```

Missing markers, discontinuous traces, absent casts or unconfirmed impacts block coverage. Check the full native dash window excluding 40 ms around each graph edge. Require over 7, 13 or 19 m of clear travel by tier, less than 0.12 rad of rotation and phased travel within 15% of the same tier. The slowed simulation must advance at 0.30–0.85 of elapsed time. Aimed casts must face within 0.15 rad of camera yaw at fire. Moon Form allows less than 5 cm of drift. The checks measure player movement and exposed pose state. They do not rate animation appearance, enemy targeting, damage balance or each possible power rank.

### Local desktop watcher (fallback)

Start with Starfield closed when running locally. Use PowerShell 7.2+, a configured MO2 installation and the OSF Test Harness with a validated save, `OSFTestHarness.dll` and `OSFTestInput.exe`. The runner looks for `../OSF Test Harness`. Use `-HarnessRoot` for another location.

**Leave Starfield in the foreground on an unlocked desktop.** The runner closes idle MO2, creates a temporary profile and drives the game with standard key and mouse bindings. Losing focus during a sequence stops input. On exit the harness closes its game, removes temporary mods and restores the previous profile selection.

Use the script-capable desktop watcher on the unlocked desktop. Select its matching submission script. Some harness checkouts support only Papyrus requests. In this workspace the script queue is in the separate `OSF Test Harness - DefeatWatcher` checkout. The game binaries and save still come from the regular harness. With the watcher running and idle, this command tests the existing release stage and leaves the ZIP untouched.

```powershell
$submit = '../OSF Test Harness/Submit-StarfieldTest.ps1'
if (!(Get-Command $submit).Parameters.ContainsKey('ScriptPath')) {
    $submit = '../OSF Test Harness - DefeatWatcher/Submit-StarfieldTest.ps1'
}
& $submit -Action script -ScriptPath 'OSF Locomotion\tools\Test-Locomotion.ps1' -ScriptArgs @('-Interactive','-Packed','-SkipBuild')
```

Omit `-SkipBuild` to build the selected targets and run tests first. In packed mode this also runs `xmake release`. With `-SkipBuild`, the stage and all required test binaries must already exist.

| Flags after `-Interactive` | DLL | What the run checks |
| --- | --- | --- |
| `-Packed` | Release | DLL hash, pack checksum, both libraries, additive poses, rig binding, four movement directions and two reversals |
| `-Packed -WithAnimation` | Release | Adds the shared hook and single-actor playback checks |
| `-Packed -WithAnimation -MultiActor` | Release | Adds two cast orders with a disposable actor |
| `-Packed -Workbench` | Packed workbench | Six movement cases below |
| `-Packed -Stress` | Packed workbench | All 18 markers, about five minutes |
| `-Packed -SprintCurves` | Packed workbench | Three sprint circles on a fresh save, numbered 1–3 |
| `-Packed -Wall` | Packed workbench | Four wall impacts, diagonal movement both ways along the wall and a straight approach to the cargo followed by retreat |
| `-Packed -Combat` | Packed workbench | Holstered movement, raised and lowered strafing, then recovery after sheathing |
| `-Packed -Combat -WithAnimation` | Packed workbench | Adds playback at marker 5 and checks which plugin controls the lower body before, during and after the clip |

The release has no F7 telemetry. Its movement checks use the external harness. Packed workbench runs substitute a private DLL and development INI in the temporary profile while keeping the same pack. For loose assets, drop `-Packed` from `-Workbench`, `-Stress`, `-Wall` or `-SprintCurves` and install the development mod first.

The wall and travel routes need the [independent recorder](#compare-vanilla-movement-and-presets) built in advance. They use fresh camera samples to face the fixture's +Y axis within 0.01 radians after loading. Travel then moves left to the clear lane between the wall and the cargo. In the pinned test cell, travel also requests a pause for Sarah Morgan's AI so she cannot follow the return legs into the last turn. This applies only to that disposable game. Check `companionPauseRequested` under `feel` in the run result and inspect the measured turns. A command receipt alone cannot verify a clear lane. The wall route uses Responsive and Matched for the timed crossover to the cargo. Other speeds can miss the fixture. Review the wall and cargo PNGs when available. The position and clip checks alone cannot establish hand, helmet or camera clearance.

Standalone packed runs keep only the staged test mods and Address Library enabled in the temporary profile. Use `-WithAnimation` for integration checks. Workbench routes use Responsive and the development INI's speed profile. Add `-SpeedProfile Matched`, `-SpeedProfile FastSprint` or `-SpeedProfile Vanilla` to override it in the temporary mod. The runner saves the INI and the startup configuration line before sending the first scenario input.

The default run (`-Interactive` alone) uses the development mod to record seven markers covering camera orbit, movement, reversals and weapon transitions. Look for `LocomotionTelemetry` in the run folder name. The runner saves `telemetry-analysis.log` and records the score under `telemetryScore` in `result.json`. Missing markers block the run. Use `python tools/analyze_locomotion_run.py --secondary-only <csv>` to inspect secondary motion separately.

### Final RC3 pass on a second PC

Use a fresh `OSF Locomotion` checkout beside the local harness. The private test kit supplies the exact release ZIP and stage, packed workbench DLL and symbols, two probes, two offline test programs and the holstered database those tests need. Keep the outer ZIP private and out of MO2. Only `build/release/OSF Locomotion-1.0.0.zip` is the player package. Its SHA-256 matches the [RC3 test archive](VALIDATION.md#rc3-live-retest).

Put the kit in Downloads. From the fresh repository root in PowerShell 7, verify it before running any binaries. With an existing checkout, extract to an empty directory first and preserve any differing local files.

```powershell
$kit = Join-Path $HOME 'Downloads/OSF-Locomotion-RC3-PRIVATE-test-kit.zip'
$expected = 'A6666772F6A22D0FA8C63B2A66B10E2F411D58A0D035C0209FFC0A8F0ED11DC0'
if ((Get-FileHash -LiteralPath $kit -ErrorAction Stop).Hash -ne $expected) { throw 'Wrong test kit' }
Expand-Archive -LiteralPath $kit -DestinationPath . -ErrorAction Stop
$files = Get-Content -Raw -LiteralPath 'build/rc3-handoff/SHA256.json' -ErrorAction Stop | ConvertFrom-Json -AsHashtable
if ($files.Count -ne 13) { throw 'Incomplete test kit' }
foreach ($file in $files.Keys) {
    if ((Get-FileHash -LiteralPath $file -ErrorAction Stop).Hash -ne $files[$file]) { throw "Mismatch in $file" }
}
```

Without the kit, [build from source](PLAN.md#build-from-a-fresh-checkout) in a private checkout. Compare the resulting hashes with RC3. Record a different build separately and keep the original candidate's results separate. Git excludes the build tree and generated motion libraries.

1. Verify Steam Starfield 1.16.244.0, SFSE, Address Library, MO2, Auto Load, Python 3.11+ with NumPy and the [live test prerequisites](#live-tests). Use a validated disposable save with the correct cell and sidecar on this PC. The kit excludes saves, the harness and OSF Animation dependencies. The first PC used `ozooma10/testing-automation` master at `3e0744f` for the harness scripts and the `osf-defeat/desktop-watcher` branch at `27fae70` for the script queue.
2. Run the workbench and stress executables under `build/windows/x64/releasedbg` from the repo root. Expect 24 and 36 passing cases. Run the Python workbench and feel tests. Full native rebuilds require the source assets.
3. With desktop input authorized, submit one watcher request at a time using `-Interactive -Packed -SkipBuild` and the extra flags below. Allow 900 seconds for stress. Check the request ID, report and cleanup before the next launch. A timed-out request can still be running.

| Extra flags in separate launches | Evidence |
| --- | --- |
| None, then `-WithAnimation`, then `-WithAnimation -MultiActor` | Exact release DLL and pack, movement, both reversals, playback ownership and recovery in both cast orders. Check [interop prerequisites](#osf-animation-prerequisites) first. |
| `-Wall`, `-Stress`, `-SprintCurves` | Private instrumented build, all wall and cargo checks, all 18 stress markers and isolated sprint circles. |
| `-Combat`, then `-Combat -WithAnimation` | Draw, strafe, holster, playback handoff and return of control. |

4. Check the [manual cases](COMPATIBILITY.md#manual-test-cases) on the release, especially A ↔ D reversals, quickload and camera recovery, stairs, low barriers, corners, mantling and a physical controller. Use disposable saves only. Keep manual and automated observations separate. The [speed matrix](#compare-steady-travel-speeds) already passed on the original candidate. Repeat it if the payload changes or timing looks suspect.
5. Report pass, fail, blocked or untested per case, including hashes, run directories, timing, cleanup and reproducible defects. Missing hardware or fixtures leave gaps. Give a ship or hold recommendation before making any release changes.

### Release review captures

Run one route per disposable session. Use the same watcher and independent recorder as the travel course. The release must already use Responsive in its staged INI. The review leaves the file unchanged. Set `$runDirectory` to the artifact path printed by the watcher. For a no-plugin control, use `-MeasureFeel Vanilla`. Parkour needs Locomotion.

```powershell
$options = @('-Interactive','-Packed','-SkipBuild','-MeasureFeel','Responsive','-ReviewRoute','Lateral')
& $submit -Action script -ScriptPath 'OSF Locomotion\tools\Test-Locomotion.ps1' -ScriptArgs $options -TimeoutSeconds 480
python tools/workbench/feel/review_capture.py $runDirectory
```

| Route | Capture and review |
| --- | --- |
| Lateral | A to D and D to A, jogging and Shift held, with 0, 24 and 48 ms input gaps. Compare all twelve image sequences with the actor and foot samples. The report uses the travel course's 50 ms low-toe measurement. Check clip selection separately in stress markers 1 and 7. |
| Recovery | F5, observe a new private quicksave, move away, F9, verify position and movement on the first press. The script adds an Eon and 7.77 mm ammunition after loading. Inspect the view changes, draw, aim, single shot, reload, holster and scanner images. |
| Gym | Stage the sibling Parkour project's `assets/dev/OSFParkourGym.esm` alone. Inspect the staircase, ramp, knee-high clutter, rail, balcony corner, low deck and crate stack. Verify the start position, height change, contact and retreat for each. |
| Parkour | Repeat Gym with the installed OSF Parkour DLL, configuration and clips copied into the temporary mod. Inspect the Parkour log for accepted actions and recovery. |
| Neon | Enter Neon Core, settle for 12 seconds, capture the starting view and wait three seconds. Compare four forward and backward pairs against Vanilla. The script shortens the Vanilla forward hold to keep each pass near the same 3.3 m target. Check both paths and the crowd before comparing the game-queue sample intervals. These exclude the screenshots and do not measure GPU or display timing. |
| MenuResume | Add `-TraceOnly`. Open F10 four times for about eight seconds each. Leave the settings alone, toggle Locomotion off and on and switch to Matched, restore Fast Sprint, then repeat the no-edit control. Move after each close. Finish with an idle Starfield Pause menu comparison. |

For MenuResume, stage the private OSF Settings `--test_harness=y` DLL, matching menu SWFs, OSFSettings.pex, schema, themes and English translation under `build/integration/settings` with their game paths. Copy the harness's `scenarios/SettingsSmoke.ps1` to `build/integration/SettingsSmoke.ps1`. Include both in the relay payload with the packed release and OSFFeelProbe. The route uses a private values directory and checks each saved change. Vanilla keeps the Locomotion schema so the same controls work without the Locomotion DLL.

Run `review_capture.py` on the fetched directory. It pairs `menu-resume.csv` with `actor.bin` and compares the first second of game-queue intervals after each pause with the rest of that recovery. The recorder skips paused samples. The report excludes the gap across the menu, so it cannot measure time from the close key to the first sample or displayed frame rate.

Recovery measures the signed displacement along the observed camera direction before each press. F9 can restore a different heading from the aligned lane. With the Steam 1.16.244 private observer, Recovery also records `camera.bin` after enabling the versioned extension. Each 32-byte record shares the corresponding actor sample's tick. The route separates orbit, a single wheel notch each way, a drawn turn and aim. The [review tool](../tools/workbench/feel/review_capture.py) reports raw radians at each stop and the wrapped angular difference between current yaw and camera-root forward. An empty aim measurement means no samples had the aiming flag. Earlier observers support the original recovery route without the camera extension.

The runner reports capture completion and cleanup. The Python report reads the recorded observations. Neither establishes visual acceptance. A single low-toe displacement can include a pivot or toe roll. Quickload and the first-person view intentionally interrupt the third-person trace. Use `events.jsonl` for the save, position and input assertions.

### OSF Animation prerequisites

`-WithAnimation` needs the installed OSF Animation and OSF Settings DLLs plus `../OSF Animation/build/compose-probe/OSFComposeProbe.dll`. The runner checks loaded DLL hashes and verifies stage 200, paired compose callbacks and joint transforms through playback and fade-out.

`-MultiActor` also uses the sibling Animation SDK and `../OSF Animation/build/release-author-validation/Scripts/OSFAnimationSmoke.pex`. Use `-PeerScript` to select another build of that fixture. Run `xmake build OSFPairProbe` before using `-SkipBuild` for this case.

Both actors play the game's cower idle. The first scene leaves input unlocked and stops by handle. The second swaps the cast, locks input and stops through the other actor. The probe checks the roster, lower-body playback on both actors, pause through the peer, resume at 1.5× through the player, and recovery after each stop. It waits for the peer cleanup callback before testing movement. See `logs/OSFPairProbe.log`.

### Compare vanilla movement and presets

The [independent recorder](../tools/workbench/feel/Observer.cpp) samples player position, actor heading and camera heading on the game queue. It has no Locomotion dependency. `-MeasureFeel Vanilla` runs without Locomotion. The other three runs use one release and edit only the disposable INI. To override its default speed, add the same `-SpeedProfile Matched`, `-SpeedProfile FastSprint` or `-SpeedProfile Vanilla` to each **plugin** trial. The last option keeps Locomotion active at Starfield speeds. The runner and offline scorer check the preset, movement switches, speed profile and gait speeds against the startup log. A legacy archive without a selector needs its original banner. This course measures keyboard jogging on the fixture floor.

Use `-SpeedProfile Custom -CustomWalkMps 1.38 -CustomJogMps 4.50 -CustomSprintMps 6.75` on each plugin trial to compare an intermediate triple. Omitted values default to Matched. The scorer checks the recorded targets against the startup banner. The three-style cadence comparison alone cannot establish a new reference for intermediate speeds.

From the project root, build the private probe separately and check the scorer with Python 3.11+ and NumPy.

```powershell
xmake f -P tools/workbench/feel -m releasedbg -y
xmake build -P tools/workbench/feel OSFFeelProbe
python -m unittest discover -s tools/workbench/feel -v
```

Use the desktop watcher with foreground permission. Start with an idle desktop and no running game. Select one release ZIP and keep it unchanged across the four launches.

```powershell
$archive = (Resolve-Path 'build/release/OSF Locomotion-1.0.0.zip').Path
foreach ($mode in 'Vanilla','Responsive','Snappy','Weighted') {
    & $submit -Action script -ScriptPath 'OSF Locomotion\tools\Test-Locomotion.ps1' -ScriptArgs @('-Interactive','-Packed','-SkipBuild','-MeasureFeel',$mode,'-FeelArchive',$archive)
    if ($LASTEXITCODE) { break }
}
```

Each capture uses a common clock for the injected key events in `inputs.csv` and the samples in `actor.bin`. The route includes five repeats of W from rest, W release, W to D and W to S. Extra movements align the start and make room for the next leg. The runner checks the loaded modules, fixture, clock, third-person camera and cleanup. A successful capture still needs scoring.

Pass the four completed run directories to [compare.py](../tools/workbench/feel/compare.py). Keep interrupted runs separate. Use a new output directory for each rescore.

Keep fetched runs in their relay job directories with `job.json`. The relay excludes C# source from evidence archives. For both comparison tools, the local [input driver](../tools/workbench/MovementInput.cs) must match the submitted SHA-256 and the manifest must identify the recorded run. Pin the same worker for each matched set. A different save or harness build blocks a comparison.

```powershell
python tools/workbench/feel/compare.py $vanilla $responsive $snappy $weighted --out build/feel-review
```

On the pinned save, a later vanilla pass can reach scenery as travel accumulates. Use `--first 3` for the same three initial repetitions in every setup. The report states the selected count and keeps the remaining observations and exclusions under `additional_legs`. If the foreground guard stops a later trial, the scorer can use earlier repetitions with all input markers, full traces and verified cleanup. The full capture remains blocked. A full five-pass comparison requires all five clean trials.

The report lists medians and observed ranges. The JSON also retains individual measurements, capture identities and median curves every 20 ms. A gap over 50 ms, a height change over 16 cm, a missing input or a failed stop check invalidates coverage. Exit 2 means the comparison is incomplete. A 5 ms interpolation grid helps align key events across launches. Timing precision still depends on sample cadence, physics ticks and the 80 ms velocity window. Compare travel direction and facing separately because camera-facing strafing can change the path with no actor rotation.

### Compare steady travel speeds

Use the same probe build, fixture, watcher and foreground permission as above. Add `-TravelSpeeds` to each `-MeasureFeel` launch. Omit `-FeelArchive` to use an unchanged `xmake release --no-zip` staging tree. The route assumes the fixture's default walk toggle (Caps Lock), sprint (Shift) and WASD bindings. Let each run finish and clean up before the next.

```powershell
$course = @('-Interactive','-Packed','-SkipBuild','-TravelSpeeds','-FeelArchive',$archive)
$scriptPath = 'OSF Locomotion\tools\Test-Locomotion.ps1'
& $submit -Action script -ScriptPath $scriptPath -ScriptArgs ($course + @('-MeasureFeel','Vanilla')) -TimeoutSeconds 360
if ($LASTEXITCODE) { throw 'Baseline capture failed' }
foreach ($speed in 'Matched','FastSprint','Vanilla') {
    foreach ($mode in 'Responsive','Snappy','Weighted') {
        & $submit -Action script -ScriptPath $scriptPath -ScriptArgs ($course + @('-MeasureFeel',$mode,'-SpeedProfile',$speed)) -TimeoutSeconds 360
        if ($LASTEXITCODE) { throw "Capture failed for $speed $mode" }
    }
}
# Set the paths for one profile. Reuse the baseline and choose a fresh output folder for each comparison.
python tools/workbench/feel/travel.py $vanilla $responsive $snappy $weighted --out build/travel-review
```

Supply the four artifact directories to compare the builds, or one directory to inspect it without a verdict. The scorer checks build identities, cleanup, trace continuity, flat terrain and speed stability. The three presets must use identical INIs apart from the preset selection. The scorer fits horizontal position over 1.6 seconds ending 100 ms before release. Three runs per gait give a median for each setup. All nine speeds must fall within 1% of the configured targets, including any walk override. Legacy captures use the measured vanilla baseline. Cadence must stay within 2% of vanilla for native-speed gaits. At other speeds the 2% limit checks consistency against the three-preset median because the authored stride differs from vanilla. Jog time to 90% increases from Snappy through Responsive to Weighted. Jog time to the final centimetre and travel after release increase from Snappy through Weighted to Responsive. The single right turn and reversal provide additional observations.

Jog recovery measures how far the feet keep moving after the player stops. Starting with the first sample after the player stays within 1 cm of rest, the scorer tracks each ankle in the horizontal plane until one second after release. It reports the larger of the two maximum displacements, then takes the median of three runs. This includes intentional recovery steps. The score is independent of the movement and cadence checks.

Cadence comes from the repeating difference between left and right ankle and toe heights. The scorer fits one full cycle over 1.9 seconds of jogging or sprinting and 2.5 seconds of walking, ending 100 ms before release. It checks that the feet alternate halfway through each cycle and rejects missing or unstable cycles. Each cycle covers two steps. Step length in meters equals speed in m/s times 60 divided by steps per minute.

`feet.bin` holds world XYZ for the left ankle, left toe, right ankle and right toe as twelve little-endian floats per actor sample. The scorer measures horizontal displacement over 50 ms centered on a low toe pass lasting at least 65 ms, within 15 mm of the fifth percentile of toe height. It uses the same window as the speed fit, extended to 2.5 seconds for walking to include complete steps. This is a diagnostic for possible drift. Foot roll and the timing of the sampled pose also affect the result.

## Movement markers

| Marker | Action | What to inspect |
| --- | --- | --- |
| 1 | Twelve jog and sprint reversals with 10, 24 and 48 ms input gaps | Early releases and travel in the new direction at 120 FPS ±5% |
| 2 | Sprint, jump, land, reverse | Airborne interval and grounded control |
| 3 | Two opposing camera sweeps | Continuous movement through turns |
| 4 | Simulated stick sweep while W is held | Partial walk, full jog and return to rest. Physical gamepads need a separate test. |
| 5–6 | Reduce `SpeedMult` by 100 and restore it, then repeat with F6 off | Immediate stop and recovery with input held. F6 off leaves the plugin loaded. |
| 7–8 | Overlap opposite keys, then tap single and diagonal directions | Correct exits and settled releases |
| 9–10 | Roll through eight directions both ways, then toggle sprint | Heading response, turn rate and peak speed |
| 11–12 | Reverse in midair and turn the camera rapidly | Landing and movement after each turn |
| 13–15 | Slalom with F6 on and off, then toggle while moving | Steering, short steps and recovery |
| 16–18 | Sprint straight for 2.2 s, then circle at 100%, 150% and 225% speed | Commanded and measured speeds, then rest and restored speed scaling |

## Read a report

Open the printed directory under `artifacts/game-tests/`. Check `result.json` for the build hashes, outcome and cleanup status. Use `events.jsonl` for interrupted runs. Workbench runs also write `workbench.md`, `workbench.json`, F7 telemetry and profiler output.

Exit code **0** means the assertions passed, **1** means a measured failure and **2** means the run lacked coverage or was blocked. Pending cleanup blocks a pass. If an assertion also failed, the report keeps both reasons and returns **1**. **Review** flags can accompany a passing run. Check the position table even when no assertion failed.

The profiler counts calls that reuse a cached pose. The CSV records fresh updates only. If the counts differ, the scorer requires the Character Bus and original compose counters to match the row count and two telemetry measurements per row. Unexplained gaps block the run.

- **Sprint.** Multiply the verified sprint speed by the speed scale. Matched uses 5.98 m/s. FastSprint and Vanilla use 7.75 m/s. A command more than 0.001 m/s over target fails. Measured controller travel below 50% or above 102% of target calls for review. The scorer requires a turn rate of 1.5 rad/s ±10%.
- **Lock.** Input and requested velocity must be zero from the first locked tick. The actor must reach the stationary controller on the first locked frame, even when that frame has no physics tick. The scorer checks the expected offset, travel inside `Move` and actor and scene-root positions to 1 mm. A shift over 1 cm in either direction gets a separate review flag.
- **Wall.** All four approaches must lose travel at the fixture wall. The test requires at least one native projection to step back over 1 cm. Any such step in the resulting actor or scene-root position fails. From 160 ms after impact until 50 ms before release the scorer requires at least 50 ms of held input, active matching, `wall_blocked` and `wall_brace` of at least 0.25. When lateral travel is below 0.35 m/s, the clip must be a stop or idle loop. Backing away must clear the block. Older captures still report position checks but lack evidence for the animation check.
- **Wall slide.** In marker 2 the actor must travel at least 0.9 m in each direction and stay within 15 cm of the fixture wall. At least 90% of the settled samples must show bracing and a moving clip.
- **Cargo.** In marker 3 the player must cross at least 15 m to the cargo near (-3, 25.66). Every sample from 800 to 50 ms before release must show a braced stop or idle. Backing away must clear the block and cover at least 1 m. Missing markers or an unconfirmed cargo approach block the score.
- **Uneven steps.** Compare each short step with the next frame. At 120 FPS and 60 Hz physics, a frame can have no physics tick. Measure controller travel between consecutive `ctrl_before` samples. The physics result arrives after `Move` returns.

On grounded third-person moves owned by the holstered mover, compare Starfield’s projected XY (`projected_x/y`) with the actor (`log_x/y`) and scene root (`cap_x/y`) when `ctrl_interpolated` is 1. After a landing or a change of control, the actor eases into interpolation over six physics ticks. It then follows the last completed controller step, up to one tick behind native projection (16.7 ms at 60 Hz). This keeps a collision or speed lock from retracting predicted travel. The controller and vertical motion stay native.

Actor travel equals controller travel plus the change in the actor's lead. A negative lead means the actor trails the controller. Check `request_error_mm` for a mismatch in submitted motion, then compare actual and expected travel for signs of contact. An unpaired row lacks enough continuous samples to tell. Use video to judge visibility.

## Rescore a saved run

[analyze.py](../tools/workbench/analyze.py) checks the profiler build ID against the DLL and the frame count against the CSV. It reads clip names from `OSF/Locomotion/Locomotion.ozzpack` or `OSF/Locomotion/gasp_holstered/holstered.mmdb` relative to that DLL.

This example copies a packed stress capture into a new folder so the original report stays intact. Substitute your run directory and use the test DLL and pack from that run. Keep `OSF Locomotion.ini` and `speed-profile.log` with the CSV. Pre-RC3 captures without either file use the historical 5.98 m/s sprint target.

```powershell
$case = Get-Item 'artifacts/game-tests/20261214-204830-959-LocomotionPackedWorkbench'
$review = Join-Path $PWD ('build/recheck-' + [guid]::NewGuid().ToString('N'))
$null = New-Item -ItemType Directory -Path "$review/OSF/Locomotion"
Copy-Item 'build/packed-workbench/bin/OSF Locomotion.dll' $review
Copy-Item 'build/release/dist/SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack' "$review/OSF/Locomotion"
Copy-Item "$case/locomotion_*.csv","$case/perf_*.json" $review
if (Test-Path "$case/speed-profile.log") {
    Copy-Item "$case/OSF Locomotion.ini","$case/speed-profile.log" $review
}
$csv = (Get-Item "$review/locomotion_*.csv").FullName
python tools/workbench/analyze.py $csv --dll "$review/OSF Locomotion.dll" --stress
```

Use `--wall`, `--sprint-curves`, `--combat` or `--combat-animation` for those routes. Omit the mode flag for the six-marker workbench. See the [1.0.0 results](VALIDATION.md) for examples.
