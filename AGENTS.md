# OSF Locomotion

## Conventions

- install hooks via `REL::THook` / `REL::THookVFT` (or JMP5/JMP6-chaining entry detours) without prologue byte checks or `CALL5`/`JMP5` target-equality checks that break multi-plugin chaining.
- Never set `kAnimationDriven` on the player.
- Keep pure math / matching / telemetry analysis headers engine-free under `src/` so `xmake test` covers them without launching the game.
- **Always commit as you go:** After completing and verifying any change with tests/builds, immediately stage and commit your changes with a clear commit message without waiting to be asked. Keep commits clean and logically grouped.
