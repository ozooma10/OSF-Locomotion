# Movement workbench

Run from the OSF Locomotion checkout in PowerShell 7. The offline suite is suitable for a locked desktop. The live run needs a logged-in, unlocked desktop with Starfield in the foreground while it drives input.

## Offline

```powershell
xmake test
python -m unittest discover -s tools/workbench -v
```

The native workbench exercises the production gait resolver, release guard, mover and airborne controller at 30, 60, 120 and 144 Hz. It feeds timed inputs, simulated native speed, a one-gravity jump arc and camera angles. The holstered motion database must be present. For the individual matrix rows after building, run `build/windows/x64/releasedbg/osf-locomotion-workbench-test.exe` from the project root. The Python tests challenge the live report with missing and deliberately bad samples.

## Live

```powershell
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Workbench
```

Use a releasedbg configuration, the installed OSF Locomotion assets, the sibling OSF Test Harness with its built DLL and input helper, and a validated fixture. The fixture uses standard WASD, Shift, Space and mouse bindings. This mode builds a test-only DLL in `build/workbench/bin`, runs the tests, then copies the assets and private build into a disposable MO2 profile. It does not deploy the test DLL into the development or release mod. `-SkipBuild` reuses the existing test binaries. Without `-Workbench` or `-Packed` the script runs the older screenshot smoke test.

Start with Starfield closed. The runner closes idle MO2 normally to switch profiles. It verifies the owned game process, native handshake, fixture, loaded gameplay, input desktop and foreground window before sending input. Leave the game window alone for the duration. Loss of foreground during a movement sequence stops the sequence and releases the keys it pressed. The harness stops its own game, removes temporary MO2 directories and restores the previous profile selection. It does not restart the MO2 UI. A lock-screen or disconnected session can block live input.

| F8 marker | Input | Evidence required |
| --- | --- | --- |
| 1 | W/S jogs and Shift+A/D sprints in both directions with 10, 24 and 48 ms requested gaps | Twelve moving 180s with no sudden reset or backward step over 1 cm at release, observed travel in the new direction, and at least one early release. Recorded timing may differ from the requested gaps. |
| 2 | Sprint, jump, land and reverse | Height gain, native airborne interval, recorded landing, grounded movement resumption and reverse travel |
| 3 | Hold forward through two opposing mouse sweeps | Camera travel in both directions, continuous movement commands and no sustained stall |
| 4 | Hold W to drive a simulated left stick from zero to full and back | Partial walk, full jog, bounded speed changes and settling at rest |
| 5 | Hold W while the harness subtracts 100 from SpeedMult, then adds it back on the disposable player | Zero commanded and submitted movement on the first locked tick and throughout the lock, then recovery while W remains held |
| 6 | Repeat the speed change after F6 disables locomotion | Compare observed position at rest with the enabled run. No native filter sample is available with F6 off. |

The private DLL supplies the stick sweep at the plugin input boundary only during marker 4 of an F7 recording. Starfield still sees a held keyboard direction. The run exercises analog movement logic in the live plugin without testing XInput hardware or controller drivers. The SpeedMult case exercises a scripted speed restriction. It does not establish behavior for every dialogue, camera or animation lock.

## Release pack verification

```powershell
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -Workbench
```

The first command uses the shipping DLL and INI from `build/release/dist`. The runner verifies the staged DLL hash, the sole motion asset, the checksum from the fresh plugin log, both clip counts, both additive tables, gameplay readiness and the player rig. It measures four displacements and two direction reversals through the independent harness. The shipping DLL has no F7 telemetry.

The second command substitutes a private DLL from `build/packed-workbench/bin` and a development INI in the temporary profile. It runs the six scenarios above against the same pack format. Use `-Packed -Stress` or `-Packed -SprintCurves` to extend or focus that run. The analyzer reads clip names from the packed holstered database. The result JSON records the pack SHA-256, runtime checksum, load time in milliseconds and the DLL hash for the selected mode. `-SkipBuild` requires a previously staged release and the corresponding test binaries.

## Packed combat and Animation compatibility

```powershell
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -Combat
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -Combat -WithAnimation
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -WithAnimation
```

The combat route uses the private packed workbench. It records a holstered approach, a raised strafe in both directions, a relaxed strafe after the posture settles, and motion after sheathing. The scorer checks both the lower-body clip and the upper-body owner. For a direct comparison, use the same fixture and pack for both runs. The `--combat` and `--combat-animation` analyzer options select the corresponding checks.

`-WithAnimation` requires the installed OSF Animation and OSF Settings DLLs and the sibling Animation project's `build/compose-probe/OSFComposeProbe.dll`. The harness enables Animation, copies the probe and Settings host into its private mod, and redirects Settings values to the run directory. It records module paths and hashes in `loaded-modules.json`. The probe checks the hook owner, stage 200, duplicate registration, matching pre/post callbacks and joint transforms before, during and after a short player clip. The combat route captures this as marker 5 and checks that Locomotion yields to playback and resumes full-body movement afterward.

The third command runs the same probe with the shipping DLL, followed by the four movement inputs and two reversals. It verifies composition without the private workbench. The probe exercises single-actor playback and fade-out. It does not cover every scene graph, actor pairing or external lease.

### Two-actor release test

```powershell
xmake build OSFPairProbe
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Packed -WithAnimation -MultiActor -SkipBuild
```

Use an existing release stage and the compose probe above. Building the optional pair probe reads the sibling Animation SDK. The runner stages the Animation test fixture from `../OSF Animation/build/release-author-validation/Scripts/OSFAnimationSmoke.pex` in the private harness mod. Use `-PeerScript` to select another build of that script. Neither test probe nor the fixture belongs in the release.

The fixture places a second actor on the disposable save. Both play the game's cower idle in follow-actor mode. The first scene puts the player first with input unlocked and stops by handle. The second reverses the cast, locks player input and stops through the other actor. The test checks the ordered roster, both lower-body playback flags and both scene handles. It pauses through the other actor, resumes at 1.5× through the player, and checks the shared clip clock. Each case requires 60 distinct yielded player snapshots, 24 paused and 48 resumed snapshots, then 40 consecutive active Locomotion snapshots after both participants release. The runner waits for the peer's disable/delete callback before the movement checks.

See `result.json` and `logs/OSFPairProbe.log`. The test covers two live participants and shared playback through the public APIs. It does not inspect the second rig's individual bone transforms, furniture anchoring or authored multi-stage choreography.

## Extended movement stress test

```powershell
pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -Stress
```

This includes the six standard markers and the following twelve. Allow about five minutes on the 120 FPS fixture. The extended suite uses F6 during movement and temporarily changes SpeedMult on the disposable player. It uses the same process, focus and input release checks as the shorter run.

| Marker | Sequence | What to inspect |
| --- | --- | --- |
| 7 | Opposite keys overlap for 0, 24 or 80 ms in both orders on both axes | All 12 transitions must exit in the new direction. |
| 8 | Release W, S and four diagonal combinations after 45, 110, 240 or 660 ms | Each tap must reach the native controller and settle. A single unexpected lock fails the separate lock check, even when the tap registers. |
| 9 | Roll through all eight directions clockwise and back | Confirm travel along all 17 headings. Compare mean turn rate and its standard deviation in both directions. |
| 10 | Toggle sprint for 190, 600 and 1150 ms while moving each way | Inspect sprint peaks and settling. |
| 11 | Reverse in the air from W, S, A and D | Check height at input change, landing, grounded takeover and exit. |
| 12 | Hold W through eight rapid 90° and 180° camera turns | Confirm recovery after every flick. An isolated zero crossing can occur in a pivot. |
| 13–14 | Alternate A and D while holding one longitudinal direction, then repeat with F6 off | Compare steering and short steps. The routes start at different positions, so check for contact with walls. |
| 15 | Toggle F6 three times while holding S | Observe four ownership intervals and final recovery. |
| 16–18 | Sprint straight for 2.2 seconds, then sweep a circle at 100%, 150% and 225% speed | Compare the straight approach, turn command and controller speed. Confirm rest and restoration of SpeedMult. |

**Rolling diagonals** measures the actor's facing across five consecutive 430 ms holds in each direction, from SD through WA clockwise and SA through WD counterclockwise. It excludes the launch, change of turn direction and stop. Each 45° step requests about 105°/s on average. A lower standard deviation at a similar mean indicates steadier turning. Check the 17 heading responses and the motion itself as well. A low deviation alone cannot establish responsiveness or foot contact.

**Unexpected locks** fails on any locked sample at markers 7–18. **Backward steps** lists actor travel over 1 cm against the preceding moving command. Inspect the input, position and controller fields on either side of each flagged frame. A collision or an intended change of direction can affect the result.

The sprint comparison assumes the fixture's 6.35 m/s base sprint setting. A command above the scaled target by more than 0.001 m/s during the measured straight approach or turn fails the test. The report also measures travel between consecutive controller samples following a single physics step, divided by that step's duration. Controller speeds above 102% or below half the target trigger review because the environment can affect actual travel.

To repeat only the sprint comparison on a fresh fixture, use `pwsh -NoProfile -File tools/Test-Locomotion.ps1 -Interactive -SprintCurves`. It assigns the circles to markers 1–3. For both modes, mouse events follow elapsed time and the scorer requires a measured turn rate of 1.5 rad/s within 10%. Steps below half the sprint target trigger review for interruptions such as wall contact. To rescore a focused capture with the matching DLL and assets, pass `--sprint-curves` to `tools/workbench/analyze.py`.

For the offline stress matrix alone, run `xmake test` and then `build/windows/x64/releasedbg/osf-locomotion-stress-test.exe`. The live stress runner archives these results in `stress.csv`. The 36 rows cover three presets, six nominal update rates and both normal and variable speed settings. The seeded inputs exercise gait changes, keyboard and analog movement, crouching, denied movement, uneven frame times and 50 ms hitches. Each row also includes fixed-rate straight sprints and sustained turns. The test checks finite movement, braking, lock enforcement, recovery and settling. Combined horizontal speed cannot increase beyond the resolved gait target. A slower gait may inherit momentum while coasting down. Any `above_sprint` count fails the row.

## Results

Each attempt prints an artifact directory under `artifacts/game-tests/*-LocomotionWorkbench`. Read `workbench.md` for observations and `workbench.json` for machine-readable checks. `offline.csv` holds the 20 simulation results. The F7 CSV, profiler JSON, runner events, fixture identity, copied scenario sources, logs and cleanup journal support investigation. The analyzer checks the profiler build ID against the staged DLL and the frame count against the CSV.

- **Passed** means the assertions were satisfied. The live 120 FPS check uses the measured reversal interval with a ±5% tolerance. The runner does not change system frame limits.
- **Failed** identifies a measured violation. **Blocked** indicates missing coverage or an environment problem. Check `result.json` and `events.jsonl` if capture never started.
- **Review** is an independent observation. The report calls out a shift over 1 cm at lock onset and short steps followed by catch-up despite steady commands. These can occur even when movement commands pass. Use synchronized video to judge visibility. F6 off is a same-session comparison, with the plugin still loaded.

The live runner returns 0 for passed assertions (including any review observations), 1 for failed assertions and 2 for blocked coverage. Review the cleanup status in `result.json` if a run was interrupted.

## Reading the first locked frame

The private workbench DLL records the player's XY position and the physics controller's XY position immediately before the native Move call. It samples the controller again on return. The existing `log_*` and `cap_*` columns show the actor and scene root at compose time. These measurements also run with F6 off. The normal development and release DLLs omit the probe.

At marker 5, **Controller at lock** checks the ordering of filter, commit and controller timestamps and checks for zero displacement input and zero desired velocity throughout the lock. A nonzero native request fails the check. The report also compares four XY distances against a 1 mm tolerance.

- The difference between the measured actor lead (`actor_before - ctrl_before`) and the predicted lead (`cmd_vel` from the preceding frame multiplied by that frame's `world_remainder_s`).
- Controller displacement inside Move.
- Distance from the final actor position to the controller after Move.
- Distance from the final scene root position to the controller after Move.

A larger discrepancy calls for review. **Lock position, F6 on** independently flags a root step over 1 cm even when the controller check passes. Older CSVs without controller samples only support the position check.

In three instrumented runs on 1.16.244.0 at 120 FPS, physics advanced at 60 Hz. At the scripted stop the actor was 5.33–6.25 cm ahead of the controller. The controller stayed still during Move and the actor returned to its position. All four measurements agreed within 0.06 mm. With F6 off, native desired speed took about 0.46–0.48 seconds to fall from above 5 m/s to sustained rest. The speed restriction therefore compares an abrupt stop with gradual braking. It cannot isolate motion matching alone or establish what happens during a dialogue lock.

## Investigating backward and uneven steps

The position table covers the whole capture, including focused sprint runs. It shows lock onsets, backward steps over 1 cm against the previous command, and short steps followed by catch-up. The existing pass, review and failure checks remain separate. For each observation, `workbench.json` records the frame, marker, XY location and signed distances along the preceding command. Short steps require the following frame. Backward steps include it when available so a large rebound remains visible even if the first step exceeds the short-step threshold. Unpaired samples have insufficient timing, ownership or position continuity to draw a conclusion.

The controller advances during physics after Move returns. Use the next frame's pre-Move sample to measure that travel. The actor step equals controller travel plus the change in the actor's lead over the controller. If the controller stays still and a 4 cm lead disappears, the actor steps back 4 cm even with zero requested motion.

- **Request error** compares the world command converted into actor space over the native input interval, the submitted local displacement, the controller input and the desired velocity multiplied by that interval. A large discrepancy warrants inspecting the movement handoff.
- **Controller / expected** compares actual travel with the command integrated over completed physics steps. An interruption at the same location over multiple passes suggests checking the route for contact. The telemetry does not identify collision geometry.
- **Lead** measures how far the actor is ahead of the controller. The JSON also shows the lead predicted from the current command and unused physics time. At 120 FPS with 60 Hz physics, a frame can have zero controller travel. If the lead falls short and returns on the next physics tick, inspect both frames together before changing the mover.

### December 14, 2026 regression on 1.16.244.0

The Responsive workbench ran both routes with build `f192868ca8353a40a1944d923ee1f1a8-9`. At 225% the focused controller peak fell from 16.73 to 14.28 m/s against a 14.29 m/s target. The count above 102% dropped from 108 of 249 steps to 0 of 250. The extended run also peaked at 14.28 m/s with 0 of 251 steps above 102%. Neither run triggered the short-step check. Three extended checks still warranted review.

- The scripted lock removed a 4.36 cm lead, matching the prediction from 10.28 ms of unused physics time. All 98 locked samples had zero controller input.
- The 100% turn had 17 steps below half speed. At frame 23641 the controller advanced 5.62 cm of the expected 10.58 cm, the lead fell by 8.43 cm and the actor moved back 2.81 cm. Restricted travel is consistent with contact on this route. The focused 100% turn had no such slow steps.
- The other backward step occurred at 225%. At frame 25945 the actor moved back 4.90 cm on a frame without a physics tick, then forward 29.91 cm along the same axis. Controller travel was 0 and 23.80 cm respectively, matching both commands. The resulting single-frame actor speed spike warrants visual review even when the controller stays within the sprint limit.

### December 14, 2026 paired scenes and visual review

The 1.0.0 release DLL and OSF Animation 2.2.0.0 passed both cast orders on Starfield 1.16.244.0. Each scene met the yield, pause, resume and recovery counts above. The disposable actor retired, all four movement keys worked and both opposite-direction checks passed. The separate single-actor compose probe reported 169 matching pre/post samples with zero failures. The seven staged files matched the release ZIP byte for byte.

The movement recordings used the private telemetry DLL with the same release pack. A local game-window recorder retained frame timestamps. These are new reproductions. Earlier telemetry-only runs, including the specific 225% rebound above, have no matching video. The default workbench commands do not record video or run the extra wall approaches.

| Run under `artifacts/game-tests/` | Observations |
|---|---|
| `20261214-212706-458-LocomotionReleaseAnimationPair` | Two visible actors, input unlocked then locked, stop by handle then by peer. The release pack loaded in 26.59 ms. |
| `20261214-212512-680-LocomotionPackedWorkbench` | At frame 6667 a 5.21 cm lead disappeared under the scripted speed lock. All 87 locked ticks submitted zero movement. The abrupt stop and a brief check of the trailing boot were more apparent than any backward body movement. |
| `20261214-212829-793-LocomotionPackedWorkbench` | All three sprint checks passed. At 150%, frame 1864 showed a 7.25 cm backward correction at the west wall. The camera pushed through the suit and obscured the feet. |
| `20261214-213139-575-LocomotionPackedCombatAnimation` | Locomotion yielded on all 88 playback samples. Frame 3199 began a 67 ms cluster of two short steps and two backward corrections 1.375 s after the last active playback sample. Side-on approaches showed four wall corrections of 3.99–5.27 cm at normal speed scaling. |

During the open-floor burst, controller travel agreed with the command over each sample pair within 0.01 mm. The largest correction was 2.69 cm backward followed by 9.16 cm forward. The feet looked slightly uneven frame by frame while the torso turned continuously. The timing does not establish a cause in Animation. Near the wall, the legs continued stepping as the player slid along it and the upper body appeared to clip the surface. The wall pose and camera obstruction remain visible concerns. No production movement change was made on this evidence.

The local review at `build/hardening/visual-review/index.html` includes normal-speed and one-eighth-speed clips. Use the timestamps in each recording's `video-frames.jsonl` to locate the capture window. Frame spacing around the featured playback and side-contact events stayed within 14 ms. Presentation latency prevents assigning an exact rendered frame to every physics event. The ignored recordings and reports are local evidence only.
