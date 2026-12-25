# Profiling

Use the [development build](DEVELOPMENT.md) for a quick recording, the profiling override for per-stage timing, and the offline benchmark for repeatable comparisons. The release DLL has profiling disabled.

See the [v1.0.0 to December 24 performance comparison](PROFILING_2026-12-24.md) for in-game timings, allocation sources, offline controls and optimization priorities.

The [optimization follow-up](OPTIMIZATION_2026-12-24.md) compares the same course and offline cases after changes to pose evaluation, equipment reads, pack selection and loading. It also checks replay equivalence and live movement variability.

The [three-build comparison](DEEP_PROFILE_2026-12-24.md) measures the next changes to turn forecasts, joint unpacking and rotations against both that build and v1.0.0. It breaks down graph queries, sampling, leg solves and slow updates.

The [lean, aim and Ozz study](SAMPLING_2026-12-24.md) compares the next build with both references, isolates forced reversals and checks whether long sampling intervals also consume more thread cycles.

The [graph, foot IK and driver study](DRIVER_2026-12-24.md) compares both baselines, tests pose equivalence, investigates the disagreement between timer and trace runs and isolates native footstep dispatch.

The [live trace and native footstep study](TRACE_2026-12-24.md) separates recorder cost from movement work, compares both trace orders and checks detected footsteps against calls to the player event handler. Stage totals now accumulate per worker. The rolling percentiles still use the last 2,048 samples per stage across all workers.

The [weapon and strafe study](WEAPON_2026-12-24.md) compares six traces and 170 offline cases. The first-draw allocation disappeared. Strafe p99 improved against the previous build, while overall trace mean was 3.06% slower. The optimized stats-only and clean controls were incomplete.

The [gameplay timing study](GAMEPLAY_2026-12-24.md) compares the original release, the recorder build and the optimized pose pipeline. Use original engine compose time and actual travel to check session differences. The paired run measured about 0.49 µs saved across four pose stages. Full timer and trace results varied more across sessions.

## Compare two builds offline

Run the same suites on the same machine before and after a change.

```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -SaveBaseline before
# Apply the change, then rerun.
pwsh tools/profiling/Run-AuditBench.ps1 -Compare before -OpenHtml
```

The script saves results in `build/profiles/<timestamp>/` and named baselines in `build/profiles/baselines/`. Use `-OnlyAllocating` to find allocations or `-FailOnRegression` for a nonzero exit on regressions. For a quick check of matching and the full pose pipeline, run `xmake bench --quick --suite=matching,pipeline_e2e`.

### Compare asset loading

```powershell
xmake release --no-zip
xmake bench --suite=startup --include-startup --no-pin
```

The three `AllAssets` cases load both motion libraries, index the databases and bind the additive poses.

| Case | What the measurement includes |
| --- | --- |
| GLB | Compile from source without writing a cache |
| Cache | Load two compiled caches. Both must be hits. |
| Pack | Map the staged pack and verify its checksum |

These repeated loads use a warm OS file cache. The game's `Verified Locomotion.ozzpack` log entry measures the pack load only. Neither figure measures time from launch to player control.

## Record in Starfield

### Save a snap after it happens

With the development build, press **F11 once** as soon as you notice a snap during gameplay. No start key is needed. Wait for **Recent capture saved** before pressing again or quitting. Each press saves up to the previous three seconds of movement and bone poses. This records animation data, not video.

Keep the matching `locomotion_*_recent_*.csv` and `bones_*_recent_*.bin` together in `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion/`. Note the movement style, weapon state and what you were doing when the snap happened. To inspect the newest bone trace, run `python tools/detect_pose_snaps.py --latest` from the repository root.

The history uses elapsed time and holds at most 1,024 player frames. Loading a save clears it. A snapshot can be shorter just after loading, after a pause or above 341 frames per second. The buffer stays in memory until you press the key. Set `TelemetryRecentKey = 0` under `[General]` in the development INI to disable collection, or change `0x7A` to another Windows virtual-key code. Restart the game after editing.

### Record a longer sequence

With the default development INI, press **F4** to start and stop. **F8** adds a marker while recording and cycles presets otherwise. **F6** toggles locomotion. Look for `locomotion_*.csv`, `bones_*.bin` and `perf_*.json` in the same folder. F11 saves a separate snapshot without interrupting the recording. Performance profiles are only collected for the longer recording.

### Trace a slow section

1. Close Starfield. Set `XSE_SF_MODS_PATH` to the MO2 mods directory and run `pwsh tools/profiling/Build-ProfilingOverride.ps1`.
2. Enable **OSF Locomotion Profiling** so its DLL wins conflicts over the **development mod**. Keep the development assets enabled. The override expects loose clips.
3. Launch through SFSE. Start a trace, reproduce the slow section and dump the recording. The marker command is optional.

```powershell
pwsh tools/profiling/Invoke-Profiler.ps1 -Command start -Mode trace -Label plaza
pwsh tools/profiling/Invoke-Profiler.ps1 -Command mark -Label turn
pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Stop -Show -SaveBaseline plaza-before -OpenHtml
```

Repeat the start and route after your change. Replace `-SaveBaseline plaza-before` with `-Compare plaza-before` on the dump command. Disable the override when finished.

Dumps go in the `profiles` subfolder of the log directory. Open `*.trace.json` in [Perfetto](https://ui.perfetto.dev) for thread timelines. Find saved live baselines under `build/profiles/live-baselines/`. To inspect the newest dump, run `pwsh tools/profiling/Show-ProfileStats.ps1 -OpenHtml`. The script checks `profiles` first, then the F7 directory.

## Read the results

- Compare mean and p95 player cost with the **300 µs per frame** target. Separate plugin time (`plugin_us`) from native composition (`orig_compose_us`).
- Sort by self time to find work outside child stages. Check terrain and airborne rays separately from matching and sampling.
- Investigate recurring allocations in per-frame code. The profiling override enables allocation tracking and can change timings.

For whole-game CPU sampling, run `pwsh tools/profiling/Capture-Cpu.ps1 -Label plaza` in an elevated PowerShell with Windows Performance Recorder installed. Reproduce the issue and press Enter. The script saves an ETL in `build/profiles/etw/` and opens Windows Performance Analyzer unless you pass `-NoOpen`.
