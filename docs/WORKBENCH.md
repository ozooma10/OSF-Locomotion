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

Use a releasedbg configuration, the installed OSF Locomotion assets, the sibling OSF Test Harness with its built DLL and input helper, and a validated fixture. The fixture uses standard WASD, Shift, Space and mouse bindings. This mode builds a test-only DLL in `build/workbench/bin`, runs the tests, then copies the assets and private build into a disposable MO2 profile. It does not deploy the test DLL into the development or release mod. `-SkipBuild` reuses the existing test binaries. Without `-Workbench` the script runs the older screenshot smoke test.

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
