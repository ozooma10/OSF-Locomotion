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
- **Performance profiling bench (offline micro/macro/E2E/ablation on real `.mmdb`/`.glb` assets + before/after diff CLI):**
  ```powershell
  xmake bench --json=build/perf_baseline.json                # full audit across all 10 suites
  xmake bench --quick --suite=matching,pipeline_e2e          # fast targeted iteration
  xmake bench --baseline=build/perf_baseline.json            # inline before/after delta table
  python tools/analyze_perf_bench.py report build/perf_baseline.json
  python tools/analyze_perf_bench.py diff build/perf_before.json build/perf_after.json
  python tools/analyze_perf_bench.py ingame "<Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\perf_<timestamp>.json"
  ```
- **Offline GASP retargeting & `.mmdb` pipeline tests:**
  ```powershell
  python -m unittest discover -s tools/retarget_gasp -p "test_*.py" -v
  ```

## Current Stage: Phase 3 — Motion Matching + Foot-Lock IK + Built-In 360° Directional Movement

The plugin loads the retargeted GASP holstered library (`SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered.mmdb` + 34 `.glb` clips), runs continuous motion matching with overshoot-free spring inertialization, simulation-`dt` smoothing, 45 ms stop-debounce, stride warping, and world-space analytical 2-bone Foot-Lock IK inside `BGSModelNode::Update` before compose, plus built-in 360° directional facing & velocity-coupled reversal braking (`ThirdPersonState` + `PlayerControls::MovementHandler`), yielding cleanly on weapon draw, jump/airborne, crouch, activate, 1st-person camera, menus, or active `OSF Animation` scenes.

- **Stride (`DyMC.dll`):** Not special-cased. Built-in 360° movement is a plain on/off setting (`DirectionalMovement` in the INI, **360 movement** in OSF Settings) and no longer yields when `DyMC.dll` is loaded. Stride's presence is only logged at boot and in telemetry.
- **Log file:** `<Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion.log`
- **CSV captures:** `<Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\locomotion_<timestamp>.csv`
- **In-game hotkeys:**
  - **`F6`** — Toggle the locomotion system (motion matching, foot-lock IK, built-in 360° movement, and reversal braking) ON / OFF together. If motion matching is on, F6 turns both off. If it is off, F6 turns both on (360° movement still follows its own setting). Works mid-recording for same-session A/B comparison.
  - **`F7`** — Start / stop CSV recording (prints frame count, peak speed, pre-FK vs. post-compose error, and L/R planted-foot drift on stop; includes `mm_active,mm_clip,mm_frame,mm_rate`, plus per-frame secondary-motion columns `gravity_g,land_impact_mps,pel_dyn_mm,toe_*_deg,exertion,breath_deg,posture_pitch_deg,slope_roll_deg,clav_lift_deg,tuck_*,mm_micro`; summarize them per marker with `python tools/analyze_locomotion_run.py --secondary-only <csv>`).
  - **`F8`** — Increment the `marker` column to tag corridor maneuvers live during a capture.

## Conventions

- All raw offsets and AddressLib IDs must be verified on **1.16.244.0** and guarded (vtable RTTI check or prologue check) before hooking.
- Never call CommonLibSF's `Actor::IsJumping()` (`REL::ID{0}` on 1.16.244).
- Never set `kAnimationDriven` on the player.
- Keep pure math / matching / telemetry analysis headers engine-free under `src/` so `xmake test` covers them without launching the game.
- **Always commit as you go:** After completing and verifying any change with tests/builds, immediately stage and commit your changes with a clear commit message without waiting to be asked. Keep commits clean and logically grouped.
