# Female walk transitions with MotionBricks

Private walk experiments on the Starfield female rig. Use the [SOMA environment](../sprint_stops/README.md#environment), including NumPy and SciPy, and build `osf-locomotion-matching-test` from the current checkout. Keep source clips, generated poses, replays, model weights, packs and derived media local.

## In-game comparison

Keep OSF Locomotion enabled. Enable **OSF Locomotion - MotionBricks Female Walk (Prototype)** in MO2 and launch Starfield through MO2. Use a female character with weapons holstered on level ground. Try starting, holding a walk into the loop, turning right 90° and releasing at different points in the stride.

On the development build with `ComparePacksKey = 0x76`, every launch starts on the MotionBricks side. Press **F7** while standing still outside menus. The HUD lists `osf_locomotion_female` alone for the reference, and includes `motionbricks_female_walk` on the experiment side. F7 switches the entire pack set. Other add-ons in `Packs` are absent from the snapshot. Disable the prototype in MO2 and relaunch to return to the usual configuration. Rebuild the snapshot if the base female pack changes.

### Build the private add-on

Use fresh output directories, a current `osf-locomotion-pack` executable and the exact `build/female_pack_carriage` source corresponding to the installed female pack. The `work` folder must contain the manifest, MMDB and authored GLBs. Use `--source` to specify an alternate build folder.

```powershell
$py = 'build/motionbricks/.venv/Scripts/python.exe'
$tools = 'tools/workbench/female_walk'
$out = 'artifacts/motionbricks-female-pack/candidate'
& $py "$tools/build_pack.py" $out
& $py "$tools/check_pack.py" "$out/mod" "$out/checks"
```

Install only the contents of `mod` in a separate MO2 mod. The two files under `SFSE/Plugins/OSF/Locomotion` are `Packs/MotionBricksFemaleWalk.ozzpack` (seven female slots, priority −99) and `ComparePacks/OSF_Locomotion_Female.ozzpack` (original, −100). The extra copy in the build's top-level `Packs` is for offline replay only. Pass the deployed mod folder and another fresh output directory to `check_pack.py` to repeat verification.

The builder conditions SOMA on the authored 30 Hz keys and fits ankle paths at 60 Hz. It removes the original trajectory again before compiling. The matcher retains its choice of entries, blends and exits. Both feet have launch, stop and right-turn clips. A shared left-foot forward shuffle can also play outside a right turn. The steady forward loop is unchanged.

### Offline pack results

With female pack `dc78b7aa` and overlay `7b9a6494`, the resolver selected seven overrides and retained 245 original slots. The male test replay and the female F7 reference matched their respective mod-off bone traces byte for byte. All 83 paired replays had identical capsule paths. The 41 turn and 41 stop timings include the tuning cases. The straight walk selected the left start, so the right start has binding coverage only.

| Section | Median peak knee change, original → mod | Median worst low-foot drift, original → mod |
|---|---:|---:|
| First step | 3.25 → 1.35 cm | 0.67 → 0.67 cm |
| Start into loop | 2.58 → 0.92 cm | 0.68 → 0.28 cm |
| Right turns | 4.56 → 3.24 cm | 13.02 → 8.54 cm |
| Forward stops | 1.38 → 1.49 cm | 5.29 → 2.43 cm |

The stop knee peak rose slightly even though drift decreased in 32 of 41 timings. Check boots, knees, upper-body timing and the shared shuffle on a skinned actor. These measurements use the first 100 frames after a turn or stop cue and separate launch and handoff intervals. The older fixed-window preview below uses different source animations and timing.

## Reproduce the offline preview

Run at the repository root with fresh output directories. The default input is the installed OSF Locomotion folder under `XSE_SF_MODS_PATH`. Use `--bank` with the folder containing `Locomotion.ozzpack` and `Packs/OSF_Locomotion_Female.ozzpack` to use another installation.

```powershell
$py = 'build/motionbricks/.venv/Scripts/python.exe'
$tools = 'tools/workbench/female_walk'
$out = 'artifacts/motionbricks-female-walk/showcase'
$check = 'artifacts/motionbricks-female-walk/phase-check'
& $py "$tools/bridges.py" $out
& $py "$tools/fit.py" $out
& $py "$tools/test_walk.py" $out -v
& $py "$tools/bridges.py" $check --sweep
& $py "$tools/fit.py" $check
& $py "$tools/preview.py" $out --sweep $check
```

Open `comparison.html`. The eight examples include two 90° right-turn exits, the first steps, the start-to-loop handoff, two left-foot stops and two right-foot stops. The optional sweep adds a ninth example where drift increased. The stop entry number is the starting key of the selected stop clip at 30 Hz. The two start samples come from different sections of one left-foot launch. For the turn, jump to the shuffle and step forward a few frames. For the sliding right stop, use the side and legs views and step from frames 30 to 36. Orange marks the left leg throughout.

## What the comparison shows

The baseline comes from the Natural preset with identical 60 Hz scripted inputs, the installed holstered pack, female overrides, blending, arm clearance and foot placement on level ground. The script reads 24 joints after placement and reconstructs their local rotations on the game rig. It estimates the unrecorded upper neck from head position, puts world translation on COM, and leaves untracked fingers and helpers at bind. The displayed figure approximates the body and boots.

For each edited interval we condition the FP32 SOMA model on four poses from either end at 30 Hz. The output spans the same duration. The fitting pass upsamples rotations along the short arc, preserves some low-frequency female upper-body and hip motion, reduces horizontal trajectory error, and applies contact-aware ankle fitting, leg IK, swing and wrist clearance. A short fade retains the exact replay endpoints. Both lanes use the same measured capsule for camera placement. The generated pelvis is free to deviate within the bridge. The start and stop edits begin at input and release respectively. The turn edit covers the exit into the forward loop.

These are individual offline edits to the final replay. They use future poses for conditioning. A runtime implementation would need to choose or author transitions for the matching entry, resolve root motion and contacts, and verify the resulting blend in game. The workbench does not change the active pack, motion matcher or game files.

- `source.json` identifies packs, executable, model, rig, repository revision of MotionBricks and frame selections.
- Per case, `poses.bin` and `poses.csv` are the replay. `soma.npz` contains the inputs, predicted poses and contacts. `pair.npz` contains full-precision joints. The two GLBs are skeleton-only review takes with travel included. They are unsuitable as direct in-place bank replacements.
- `scores.json` reports the span plus two samples on each side. Knee change is the second difference of knee position relative to the thigh root, in cm at 60 Hz. Wrist and head/pelvis changes use world positions. Drift takes the smaller ankle or toe horizontal displacement over any 100 ms when both remain low (ankle ≤14 cm and toe ≤5 cm), then reports the worst window. Mean speed uses qualifying adjacent intervals. Counts vary by lane. These proxies use neither bank contact flags nor generated probabilities, so they differ from the contact-filtered audit. Foot lift, roll and timing affect all drift measurements.

## Initial results on the d5efb53 replay and installed female pack 07f196ce

The 60 Hz sweep covers 41 stop timings and 41 right-turn timings, each separated by 100 ms over a walk cycle. The 20 turns without a shuffle are left alone. All 62 edited baselines matched the original audit positions. Windows were tuned on the showcase examples, which are included in the sweep.

| Movement | Median peak knee change, current → fitted | Median worst drift, current → fitted | Lower drift |
|---|---:|---:|---:|
| Right turn with shuffle | 6.75 → 1.07 cm | 11.27 → 1.44 cm | 21/21 |
| Left-foot stop | 1.63 → 0.98 cm | 5.42 → 4.23 cm | 15/20 |
| Right-foot stop | 1.52 → 1.25 cm | 7.11 → 2.35 cm | 20/21 |

The first step and handoff have lower knee peaks (2.83 → 1.45 cm and 2.84 → 1.12 cm). Their near-floor mean speeds increase from 1.33 to 3.49 cm/s and 0.65 to 4.08 cm/s. The stop wrist peak increases in 25 of 41 cases. Left stop 54 increases worst drift from 3.41 to 4.77 cm. Prioritize turn exits and the affected right stops for further evaluation. Check crossover clearance and boot contact on a skinned actor before deciding whether to use them.
