# OSF Locomotion

Standalone SFSE plugin for Starfield **1.16.244.0** delivering native third-person motion-matched locomotion, inertialization, foot-lock IK, and built-in 360° directional movement. Zero hard dependency on `OSF Animation` (optionally queries `OSFSceneAPI` via `GetModuleHandleW` to yield whenever an OSF scene owns the player).

See [docs/PLAN.md](docs/PLAN.md) for the full architecture and phased roadmap.

## Build & Test

- **Configure (one-time):**
  ```powershell
  xmake f -m releasedbg
  ```
- **Debug / Dev build (default — includes CSV telemetry, F6/F7/F8 hotkeys, `[PoseDiag]`/`[Outfit]` diagnostics, and `.pdb`; auto-deploys to `MO2\mods\OSF Locomotion` via `XSE_SF_MODS_PATH`):**
  ```powershell
  xmake          # or: xmake dev
  ```
- **Release / Distribution build (`OSF_LOCOMOTION_DEV_TELEMETRY=0` — strips CSV telemetry, dev hotkeys, and verbose diagnostics; stages `build/release/dist/`, archives `build/release/OSF Locomotion-<ver>.zip` without `.pdb`/`.mmdb.json`, and saves private symbols to `build/release/symbols/`):**
  ```powershell
  xmake release            # build + stage + zip
  xmake release --deploy   # also deploy clean release mod to MO2\mods\OSF Locomotion Release
  xmake release --no-zip   # build + stage only
  ```
- **Engine-free C++ unit tests:**
  ```powershell
  xmake test
  ```
- **Performance profiling stack (offline micro/macro/E2E/ablation + clean in-game override + Perfetto traces + HTML dashboards — see [docs/PROFILING.md](docs/PROFILING.md)):**
  ```powershell
  pwsh tools/profiling/Run-AuditBench.ps1 -SaveBaseline before                 # offline baseline + HTML dashboard
  pwsh tools/profiling/Run-AuditBench.ps1 -Compare before -OpenHtml            # offline A/B diff + interactive HTML
  pwsh tools/profiling/Build-ProfilingOverride.ps1                             # clean release-speed MO2 profiling override
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command start -Mode trace -Label s # live stats + Perfetto trace capture
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Stop -Show -OpenHtml # async dump + live audit/A/B diff
  pwsh tools/profiling/Show-ProfileStats.ps1 -Compare live-before -OpenHtml    # inspect/diff newest live perf_*.json
  pwsh tools/profiling/Capture-Cpu.ps1 -Label scenario                         # elevated WPR/WPA whole-game CPU trace
  xmake bench --quick --suite=matching,pipeline_e2e                            # direct fast CLI iteration
  python tools/analyze_perf_bench.py diff before.json after.json --html=out.html
  ```
- **Offline GASP retargeting & `.mmdb` pipeline tests:**
  ```powershell
  python -m unittest discover -s tools/retarget_gasp -p "test_*.py" -v
  ```

## Current Stage: Phase 4 — Full Gameplay Coverage, Performance & Ship Readiness

The plugin loads the retargeted GASP holstered library (`SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered.mmdb` — 170 `.glb` clips, 20,440 frames, plus `holstered_leans.mmlp` and `holstered_aimoffset.mmao`) and combat library (`gasp_combat/combat.mmdb` — 296 `.glb` clips, 32,902 frames), caching compiled ozz runtime packs in `%LOCALAPPDATA%\OSF Locomotion\cache\`. It runs continuous SSE2-indexed motion matching, SIMD BlendStack crossfades, lazy Dead-Blending inertialization, distance-matched stops, stride/orientation warping, slope posture & aerial body dynamics, contextual NPC gaze, adjustable arm clearance, native material-aware footstep audio sync, and world-space analytical 2-bone Foot-Lock IK inside `BGSModelNode::Update` before compose. Built-in 360° directional movement (`Snappy` / `Responsive` [default] / `Weighted` presets) supports holstered 360° exploration, holstered 8-way strafe (when 360° is off), weapon-lowered free-360° lower-body, and 8-way combat lower-body strafe, plus optional live `OSF Settings` (`osf.locomotion.json`) and the exported **Character Bus C-ABI v1.1** (`include/OSF/LocomotionAPI.h`), yielding cleanly across gameplay boundaries, `OSF Animation` scenes, and external Bus leases.

- **Stride (`DyMC.dll`):** Not special-cased. Built-in 360° movement is a plain on/off setting (`DirectionalMovement` in the INI, **360 movement** in OSF Settings) and no longer yields when `DyMC.dll` is loaded. Stride's presence is only logged at boot and in telemetry.
- **Log file:** `<Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion.log`
- **Runtime clip cache:** `%LOCALAPPDATA%\OSF Locomotion\cache\*.ozzcache` (self-invalidating on source GLB changes)
- **CSV captures (dev build):** `<Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\locomotion_<timestamp>.csv`
- **In-game hotkeys (dev build defaults; unbound by default in release builds, configurable via INI):**
  - **`F6`** (`LocomotionToggleKey`) — Master ON / OFF toggle for motion matching and built-in 360° directional movement together. Works mid-recording for same-session A/B comparison.
  - **`F7`** (`TelemetryRecordKey`, dev only) — Start / stop CSV recording (prints frame count, peak speed, pre-FK vs. post-compose error, and L/R planted-foot drift on stop; summarize secondary-motion columns with `python tools/analyze_locomotion_run.py --secondary-only <csv>`).
  - **`F8`** (`TelemetryMarkerKey` / `PresetToggleKey`) — Increment the `marker` column while recording (dev) / cycle feel presets `Weighted -> Responsive -> Snappy`.

## Conventions

- All raw offsets and AddressLib IDs must be verified on **1.16.244.0**; install hooks via `REL::THook` / `REL::THookVFT` (or JMP5/JMP6-chaining entry detours) without prologue byte checks or `CALL5`/`JMP5` target-equality checks that break multi-plugin chaining.
- Never call CommonLibSF's `Actor::IsJumping()` (`REL::ID{0}` on 1.16.244).
- Never set `kAnimationDriven` on the player.
- Keep pure math / matching / telemetry analysis headers engine-free under `src/` so `xmake test` covers them without launching the game.
- **Always commit as you go:** After completing and verifying any change with tests/builds, immediately stage and commit your changes with a clear commit message without waiting to be asked. Keep commits clean and logically grouped.
