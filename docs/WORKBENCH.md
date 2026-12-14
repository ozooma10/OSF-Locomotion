# Movement workbench

Use the [build guide](PLAN.md) to configure xmake and generate the motion libraries. Run commands from the repository root.

## Offline tests

```powershell
xmake test
python -m unittest discover -s tools/workbench -v
python -m unittest discover -s tools/profiling -v
python -m unittest discover -s tools/retarget_gasp -p "test_*.py" -v
```

The C++ tests exercise movement, poses, matching, integration and pack loading. The Python suites test movement analysis, profiling reports and asset generation. The retargeting suite skips its integration cases when the sample or skeleton is missing. For individual movement results, run these executables from the repository root after `xmake test`.

| Executable in `build/windows/x64/releasedbg/` | Coverage |
| --- | --- |
| `osf-locomotion-workbench-test.exe` | 20 cases at 30, 60, 120 and 144 Hz |
| `osf-locomotion-stress-test.exe` | 36 combinations of preset, update rate and speed scaling, including uneven frame times and 50 ms hitches |

## Live tests

Start with Starfield closed. Use PowerShell 7.2+, a configured MO2 installation and the OSF Test Harness with a validated save, `OSFTestHarness.dll` and `OSFTestInput.exe`. The runner looks for `../OSF Test Harness`. Use `-HarnessRoot` for another location.

**Leave Starfield in the foreground on an unlocked desktop.** The runner closes idle MO2, creates a temporary profile and drives the game with standard key and mouse bindings. Losing focus during a sequence stops input. On exit the harness closes its game, removes temporary mods and restores the previous profile selection.

This command tests the existing release stage and leaves the ZIP untouched.

```powershell
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -SkipBuild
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
| `-Packed -Wall` | Packed workbench | Sprint left into the fixture wall, then back away and run into it three more times |
| `-Packed -Combat` | Packed workbench | Holstered movement, raised and lowered strafing, then recovery after sheathing |
| `-Packed -Combat -WithAnimation` | Packed workbench | Adds playback at marker 5 and checks which plugin controls the lower body before, during and after the clip |

The release has no F7 telemetry. Its movement checks use the external harness. Packed workbench runs substitute a private DLL and development INI in the temporary profile while keeping the same pack. For loose assets, drop `-Packed` from `-Workbench`, `-Stress`, `-Wall` or `-SprintCurves` and install the development mod first.

The default run (`-Interactive` alone) uses the development mod to record seven markers covering camera orbit, movement, reversals and weapon transitions. Look for `LocomotionTelemetry` in the run folder name. The runner saves `telemetry-analysis.log` and records the score under `telemetryScore` in `result.json`. Missing markers block the run. Use `python tools/analyze_locomotion_run.py --secondary-only <csv>` to inspect secondary motion separately.

### OSF Animation prerequisites

`-WithAnimation` needs the installed OSF Animation and OSF Settings DLLs plus `../OSF Animation/build/compose-probe/OSFComposeProbe.dll`. The runner checks loaded DLL hashes and verifies stage 200, paired compose callbacks and joint transforms through playback and fade-out.

`-MultiActor` also uses the sibling Animation SDK and `../OSF Animation/build/release-author-validation/Scripts/OSFAnimationSmoke.pex`. Use `-PeerScript` to select another build of that fixture. Run `xmake build OSFPairProbe` before using `-SkipBuild` for this case.

Both actors play the game's cower idle. The first scene leaves input unlocked and stops by handle. The second swaps the cast, locks input and stops through the other actor. The probe checks the roster, lower-body playback on both actors, pause through the peer, resume at 1.5× through the player, and recovery after each stop. It waits for the peer cleanup callback before testing movement. See `logs/OSFPairProbe.log`.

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

- **Sprint.** The fixture target is 6.35 m/s times the speed scale. A command more than 0.001 m/s over target fails. Measured controller travel below 50% or above 102% of target calls for review. The scorer requires a turn rate of 1.5 rad/s ±10%.
- **Lock.** Input and requested velocity must be zero from the first locked tick. The actor must reach the stationary controller on the first locked frame, even when that frame has no physics tick. The scorer checks the expected offset, travel inside `Move` and actor and scene-root positions to 1 mm. A shift over 1 cm in either direction gets a separate review flag.
- **Wall.** All four approaches must lose travel at the fixture wall. The test requires at least one native projection to step back over 1 cm. Any such step in the resulting actor or scene-root position fails.
- **Uneven steps.** Compare each short step with the next frame. At 120 FPS and 60 Hz physics, a frame can have no physics tick. Measure controller travel between consecutive `ctrl_before` samples. The physics result arrives after `Move` returns.

On grounded third-person moves owned by the holstered mover, compare Starfield’s projected XY (`projected_x/y`) with the actor (`log_x/y`) and scene root (`cap_x/y`) when `ctrl_interpolated` is 1. After a landing or a change of control, the actor eases into interpolation over six physics ticks. It then follows the last completed controller step, up to one tick behind native projection (16.7 ms at 60 Hz). This keeps a collision or speed lock from retracting predicted travel. The controller and vertical motion stay native.

Actor travel equals controller travel plus the change in the actor's lead. A negative lead means the actor trails the controller. Check `request_error_mm` for a mismatch in submitted motion, then compare actual and expected travel for signs of contact. An unpaired row lacks enough continuous samples to tell. Use video to judge visibility.

## Rescore a saved run

[analyze.py](../tools/workbench/analyze.py) checks the profiler build ID against the DLL and the frame count against the CSV. It reads clip names from `OSF/Locomotion/Locomotion.ozzpack` or `OSF/Locomotion/gasp_holstered/holstered.mmdb` relative to that DLL.

This example copies a packed stress capture into a new folder so the original report stays intact. Substitute your run directory and use the test DLL and pack from that run.

```powershell
$case = Get-Item 'artifacts/game-tests/20261214-204830-959-LocomotionPackedWorkbench'
$review = Join-Path $PWD ('build/recheck-' + [guid]::NewGuid().ToString('N'))
$null = New-Item -ItemType Directory -Path "$review/OSF/Locomotion"
Copy-Item 'build/packed-workbench/bin/OSF Locomotion.dll' $review
Copy-Item 'build/release/dist/SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack' "$review/OSF/Locomotion"
Copy-Item "$case/locomotion_*.csv","$case/perf_*.json" $review
$csv = (Get-Item "$review/locomotion_*.csv").FullName
python tools/workbench/analyze.py $csv --dll "$review/OSF Locomotion.dll" --stress
```

Use `--sprint-curves`, `--combat` or `--combat-animation` for those routes. Omit the mode flag for the six-marker workbench. See the [1.0.0 results](VALIDATION.md) for examples.
