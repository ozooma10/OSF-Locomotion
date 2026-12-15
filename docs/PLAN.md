# Developer guide

For player setup, see the [README](../README.md). For plugin integration, see the [Character Bus](LOCOMOTION_BUS_SPEC.md) and [player compose callbacks](COMPOSE_API.md).

## Build from a fresh checkout

Use Windows x64, MSVC with C++23 support, xmake 3.0+, Python 3 and PowerShell 7.2+. Run commands from the repository root.

```powershell
git submodule update --init --recursive
xmake f -m releasedbg
```

### Generate the motion libraries

Git excludes the GLB clips and binary `.mmdb` files. To rebuild them, supply Epic's Game Animation Sample 5.8 and a Starfield human skeleton. The paths below are examples. The mannequin directory must contain `Animations` and `Meshes/SK_UEFN_Mannequin.uasset`.

```powershell
$vault = 'D:/GameAnimationSample/Content/Characters/UEFN_Mannequin'
$rig = 'D:/Rigs/skeleton_female.rig'
python tools/retarget_gasp/build_holstered_set.py --vault $vault --rig $rig
python tools/retarget_gasp/build_combat_set.py --vault $vault --rig $rig
```

The builders and retargeting tests share the [default paths](../tools/retarget_gasp/asset_paths.py). Set `OSF_GASP_VAULT` and `OSF_STARFIELD_RIG` to use other locations for both. Explicit `--vault` and `--rig` arguments take precedence.

The builders check the required sources, generate each library in a temporary directory and publish it to `assets/gasp_holstered` or `assets/gasp_combat` only after generation succeeds. If a source is missing or an additive pose fails, fix the error and rerun the builder. The previous output stays in place. Keep custom clips elsewhere because the combat builder removes stale GLBs.

The release packer checks clip counts, order, names, paths and loop flags against the builders' curated lists before compiling the animations.

| Library | Clips | Frames | Files besides the GLBs and JSON manifests |
| --- | ---: | ---: | --- |
| Holstered | 198 | 23,156 | `holstered.mmdb`, `holstered_leans.mmlp`, `holstered_aimoffset.mmao` |
| Combat | 296 | 32,902 | `combat.mmdb` |

The holstered bank appends 28 directional stops after the original 170 clips so earlier capture indices still resolve. Walk and run each have two foot variants for forward, left, right and backward braking, plus left and right 90° and 180° turns.

[StopFacing](../src/Matching/StopFacing.h) snapshots the approach at release. Travel at least 50° off the body's forward axis selects a side or backward brake. Otherwise the predictor uses the last movement input in world space, including the stick or key direction relative to the camera. A remaining steering angle of at least 55° selects a turn, with a half turn from 135°. A steady S release needs no half turn once the body faces along travel.

The matcher chooses the foot and entry frame within that family. [StopRotation](../src/Matching/StopFacing.h) scales the remaining authored yaw to the release target using the pose cursor. The movement filter and final movement commit use the same bounded absolute heading. If the arbiter has already converted travel to local coordinates, the commit adjusts those coordinates to preserve world travel. [Foot locking](../src/Animation/StopFootLock.h) follows successive ground contacts until the pivot settles. A new movement input interrupts the stop.

For a straight holstered walk on level ground, [FootLockIK](../src/Animation/FootLockIK.h) tracks the low, slow leading ankle in world space before release. The native walk flag can clear on release, so the matcher carries that support through the input debounce. It chooses the matching foot inside the authored Pose Search entry window and starts blending into idle at the first double plant. This skips the later step back to the clip's centered idle stance. The visual weight transfer is bounded to 18 cm forward and leaves capsule braking unchanged. Jog stops, turns and releases without a clear walk plant use their usual contact timing.

When the player resumes walking straight ahead, the first step starts from the last displayed foot positions. Each ankle sheds its horizontal correction as that foot moves forward in world space. The hips follow their own forward travel. This keeps the supporting foot in place while the other foot takes its first step. A turn, jump, change of terrain or cancelled start fades the remaining correction over 0.30 seconds.

### Choose a build

[The build script](../xmake.lua) uses `XSE_SF_MODS_PATH` for deployment. Point it at the MO2 `mods` directory if you want automatic installation.

| Command | Result |
| --- | --- |
| `xmake` or `xmake dev` | Development DLL, symbols, INI and loose assets. Deploys to `OSF Locomotion` when a mod path is configured. |
| `xmake release --no-zip` | Compiles and verifies `Locomotion.ozzpack` and stages the distribution in `build/release/dist`. Leaves any previous ZIP unchanged. |
| `xmake release` | Also creates `build/release/OSF Locomotion-<version>.zip`. Private symbols stay in `build/release/symbols`. |
| `xmake release --deploy` | Also replaces the contents of the `OSF Locomotion Release` mod, preserving `meta.ini`. |

Enable only one build in MO2. Development builds cache compiled clips in `%LOCALAPPDATA%\OSF Locomotion\cache`. The release reads both databases, animations and additive poses from the pack. It has no CSV recorder or profiler.

## How movement reaches the player

Starfield's character controller moves the player and resolves collisions. OSF chooses an animation to match that movement. A discrepancy between the two can look like a foot sliding or a short step.

| Where to look | Responsibility |
| --- | --- |
| [Startup](../src/main.cpp) | Loads the INI, connects optional services and loads the motion data. Checks the runtime layout before enabling gameplay hooks. |
| [Input](../src/Input/InputObserver.cpp) and [movement](../src/Movement/DirectionalController.cpp) | Read live bindings and camera direction. Resolve facing, speed limits, acceleration, braking and external movement requests. |
| [Matching](../src/Matching) | Predict the trajectory and score candidate frames using pose, foot contacts and travel. Match stops and pivots to the current motion. |
| [Pose driver](../src/Animation/LocomotionDriver.cpp) | Sample and blend clips, adapt the stride and posture, and plant feet. With a weapon drawn, leave upper-body aiming to Starfield. |
| [Model update](../src/Telemetry/TelemetryObserver.cpp) | Run the player pose driver before native composition, publish the Character Bus state and dispatch pose layers. This also runs in release builds. |
| [Footsteps](../src/Audio/FootstepAudioBridge.cpp) | Align native footstep sounds with foot contacts and suppress duplicate steps. |
| [Other plugins](../src/State/InterOp.cpp) | Query Animation playback and register reset handlers. Compatible Animation versions own the shared model hook. Locomotion installs its own hook when running alone. |

## Before packaging

1. Run the [offline tests](WORKBENCH.md#offline-tests). Use the [profiling guide](PROFILING.md) for timing changes. The player update target is under 0.30 ms per frame.
2. Run `xmake release`. Check that the ZIP contains the DLL, release INI, Settings schema, one pack, README, LICENSE and EXCEPTIONS.
3. Test the staged release with [the movement workbench](WORKBENCH.md#live-tests). Use `-SkipBuild` to preserve the exact stage you just built. Compare the run's DLL and pack hashes with the files in the ZIP.
4. Check the [manual cases](COMPATIBILITY.md) affected by the change. See the [1.0.0 test results](VALIDATION.md) for measured behavior and remaining limitations.
