# Female walk transitions with MotionBricks

Private, offline A/B comparison on the Starfield female rig. Use the [SOMA environment](../sprint_stops/README.md#environment), including NumPy and SciPy, and build `osf-locomotion-matching-test` from the current checkout. Keep source clips, generated poses, replays, model weights, and derived media local.

## Reproduce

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
