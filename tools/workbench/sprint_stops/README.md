# MotionBricks sprint stops

Private offline experiment for the two standard holstered forward sprint stops. The generated add-on is optional. The game needs no NVIDIA runtime. Keep the model, GASP clips, skeleton, generated pack and recordings local.

## Environment

Use Git LFS, uv, an NVIDIA GPU and the [normal GASP 5.8 and rig inputs](../../../docs/internal/DEVELOPMENT.md#generate-the-motion-libraries). These commands run at the repository root. Run the clone step once in an empty destination. The human model, skeleton and first TensorRT build require several GB of local disk space.

```powershell
git clone --no-checkout https://github.com/NVlabs/motionbricks.git build/motionbricks
git -C build/motionbricks -c filter.lfs.smudge= -c filter.lfs.process= -c filter.lfs.required=false switch --detach 54fc563aeaaf819a753d72cc9fdc6713989cdd43
git -C build/motionbricks lfs pull --include="motionbricks/assets/human/**,motionbricks/assets/onnx/soma/**,assets/motions/soma/**"
uv sync --directory build/motionbricks --python 3.12 --frozen
xmake build osf-locomotion-pack
xmake build osf-locomotion-matching-test
```

Use the pinned [upstream runtime](https://github.com/NVlabs/motionbricks/tree/54fc563aeaaf819a753d72cc9fdc6713989cdd43). Code, models and example data have [separate terms](https://github.com/NVlabs/motionbricks/blob/54fc563aeaaf819a753d72cc9fdc6713989cdd43/docs/soma_model.md#license-and-terms-of-use). The NVIDIA sample motions are unnecessary for the generator and used only by the upstream demo. The first generation builds a GPU-specific plan under `build/motionbricks/.trt-cache`.

## Generate and compare

Give each run a fresh destination. The workbench expects the releasedbg pack tool and matching test. It does not start Starfield or change MO2.

```powershell
$py = 'build/motionbricks/.venv/Scripts/python.exe'
$tools = 'tools/workbench/sprint_stops'
$out = 'artifacts/motionbricks-sprint-stops'
& $py "$tools/test_stops.py" -v
& $py "$tools/generate.py" --out $out
& $py "$tools/compare.py" $out
& $py "$tools/preview.py" $out
```

The default generator takes four input poses ending at frame 16 and four beginning at frame 61 of **each existing stop clip**. The prefix is already sprinting. The two windows supply velocity and destination posture without extending the braking distance. `--first` and `--tokens` change these boundaries. The result spans 4 × tokens − 6 frames at 30 Hz, including both endpoints.

The script reads the bank's GLB keys and recovers root travel and entry windows from the matching GASP source. It maps joint rotations through both bind poses, aligns limb axes and uses the midpoint of the thigh sockets to account for different pelvis heights. After generation it fits the slower forward drift to the original trajectory, damps ankle travel during support and solves the legs with the existing two-bone IK. A four-frame ease preserves each end. Fingers, helper tracks and twists are inherited from the original. This is a hybrid authoring experiment for straight stops. It does not infer arbitrary skeletons or guarantee suit clearance.

Each run stores the unmodified SOMA output and input poses in NPZ, Starfield GLBs in `clips/`, the matching database, manifest, hashes in `source.json` and a two-slot `MotionBricksStops.ozzpack`. The GLBs use the internal in-place bank convention. Root travel is in the database. Install only the pack if testing the optional override. Disable it to restore the original set.

## Evidence

`compare.py` replays 36 synthetic forward key releases, frames 144 through 179 at 60 Hz, each with 108 post-release frames. It compares the standard bank against the same bank plus the compiled pack using the Natural preset. Each run saves the input, pose CSV, final world joint trace, log and `replay/result.json`. Use `compare.read_case(prefix, release)` to rescore a recorded pair without inference. A missing stop, incomplete trace or unchanged hips fails the run. Inspect foot choice and phase before pairing per-foot results.

- `low_ankle_cm_s` measures mean horizontal ankle speed when both endpoints have ankle height ≤14 cm and toe height ≤5 cm. `brake_cm_s` limits this to the first 0.75 s. These are motion proxies. Contact duration, rolling over the foot and an earlier idle can all change the scores. Compare the corresponding interval counts.
- `hip_min_cm` and `toe_min_cm` are minimum joint heights. The toe joint does not measure boot mesh penetration. Knee acceleration is the largest 60 Hz second difference of either knee position, scaled by the squared sample rate.
- `stop_frames` counts frames with the stop as primary clip. The outgoing blend can continue into idle. `root_max_cm` is the largest difference between replay capsule paths.

Open `comparison.html` for six paired replays. The display projects the measured world joints onto a schematic mannequin, following the capsule with a half-metre floor grid. Orange marks the leg named by the stop slot. Early and Late use the earliest and latest matched entry phases for each side. Mid uses frame 17 for both. All controls share the same time from key release. The geometry approximates the body and boots. Use the trace for measurements.

### December 22, 2026 · RTX 3080, FP32, standard bank at 6ef67cc

The 12 releases spaced three frames apart served for tuning. The other 24 check adjacent timings in the same scenario. Of 36 pairs, releases 155 and 171 switched foot and three additional pairs changed entry frame. All capsule paths agreed. The table compares the 34 pairs that kept the same foot, grouped by stop slot. Lower ankle speeds can include more time at rest.

| Mean across pairs | Current left (19) | Prototype left | Current right (15) | Prototype right |
| --- | ---: | ---: | ---: | ---: |
| Lowest hip height (cm) | 71.0 | 76.9 | 68.5 | 77.6 |
| Near-floor ankle speed in first 0.75 s (cm/s) | 32.2 | 20.8 | 30.0 | 25.8 |
| Near-floor ankle speed over the full window (cm/s) | 14.9 | 11.5 | 18.3 | 12.6 |

Across all 36 pairs the primary clip became idle at 0.98 s after release on average, down from 1.41 s. First-0.75 s ankle speed fell in 23 pairs, including 16 of the 24 additional timings. Full-window speed fell in 30 pairs. Early left entry 172 got worse over the full window (18.8 to 21.0 cm/s). Both sets had toe joints up to about 5 mm below the floor. Review that entry and the upright recovery before using the prototype. This covers a flat floor, the standard gait and unobstructed braking. Female gait, equipment, slopes, cancellation and live rendering remain separate checks.
