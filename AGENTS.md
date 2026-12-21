# OSF Locomotion

Standalone SFSE plugin for Starfield **1.16.244.0**. OSF Animation is optional. With both installed, compatible versions share the third-person player model hook. Locomotion yields when an Animation scene controls the player.

## Build and test

Run commands from the repository root. See the [developer guide](docs/internal/DEVELOPMENT.md) for prerequisites, asset generation and release checks. Git excludes the source GLBs and binary motion databases.

- Configure once with `xmake f -m releasedbg`.
- `xmake` builds with telemetry and deploys to `OSF Locomotion` under `XSE_SF_MODS_PATH` when configured. Development uses loose GLBs and caches compiled clips in `%LOCALAPPDATA%\OSF Locomotion\cache`.
- `xmake release` builds the release DLL and a single `Locomotion.ozzpack`, verifies the pack, stages `build/release/dist` and creates the ZIP. Symbols stay in `build/release/symbols`. Use `--no-zip` to stage only. `--deploy` also replaces the contents of the separate `OSF Locomotion Release` mod, preserving `meta.ini`.
- Run `xmake test` for engine-free C++ tests. The [offline test list](docs/internal/WORKBENCH.md#offline-tests) includes the Python suites. Follow the [live test guide](docs/internal/WORKBENCH.md#live-tests) for the release and instrumented workbench.
- For requested live tests, prefer the Cloud Test Relay when a runner is online (`pwsh -NoProfile -File "../OSF Test Harness/Submit-CloudTest.ps1" -Runners`), e.g. `pwsh -NoProfile -File "../OSF Test Harness/Submit-CloudTest.ps1" -Mod Locomotion -Case Release` (supports `Release`, `Workbench`, `Stress`, `SprintCurves`, `Wall`, `Combat`, `Feel`; builds locally, uploads signed CAS blobs, runs on the worker PC without touching the dev desktop, and fetches evidence to `../OSF Test Harness/artifacts/cloud-runs/<jobId>/`). Fall back to the local desktop watcher in [docs/internal/WORKBENCH.md#live-tests](docs/internal/WORKBENCH.md#live-tests) when no cloud runner is online.
- See [profiling](docs/internal/PROFILING.md) for capture hotkeys, benchmarks and traces. The release DLL omits CSV recording and profiling. Its hotkeys are unbound by default.

See the [README](README.md) for settings and logs, the [Character Bus](docs/LOCOMOTION_BUS_SPEC.md) for movement and pose control, and [compose callbacks](docs/COMPOSE_API.md) for final player transforms.

## Conventions

- All raw offsets and AddressLib IDs must be verified on **1.16.244.0**; install hooks via `REL::THook` / `REL::THookVFT` (or JMP5/JMP6-chaining entry detours) without prologue byte checks or `CALL5`/`JMP5` target-equality checks that break multi-plugin chaining.
- Never call CommonLibSF's `Actor::IsJumping()` (`REL::ID{0}` on 1.16.244).
- Never set `kAnimationDriven` on the player.
- Keep pure math / matching / telemetry analysis headers engine-free under `src/` so `xmake test` covers them without launching the game.
- **Always commit as you go:** After completing and verifying any change with tests/builds, immediately stage and commit your changes with a clear commit message without waiting to be asked. Keep commits clean and logically grouped.
