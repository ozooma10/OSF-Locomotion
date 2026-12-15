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

[StopFacing](../src/Matching/StopFacing.h) snapshots the approach at release. Outside a committed pivot, travel at least 50° off the body's forward axis selects a side or backward brake. Otherwise the predictor uses the last movement input in world space, including the stick or key direction relative to the camera. A remaining steering angle of at least 55° selects a turn, with a half turn from 135°. A steady S release needs no half turn once the body faces along travel.

During a continuous camera pan, Responsive lets travel follow the camera faster than facing. [SmoothMover](../src/Movement/SmoothMover.h) uses time constants of 0.11 s for travel and 0.30 s for facing. A sharp direction change clears both offsets. A curved stride supplies the bank and footwork while the controller sets the turn rate. A straight start gradually gives [body rotation](../src/Animation/PoseWarping.h) to steering between 0.40 and 0.90 seconds of clip time. A turning start reduces its contribution near the requested facing so the fading clip cannot keep pulling the body around.

For a grounded, full-body camera turn, each clip applies its stride correction to `C_Hips`. This keeps the legs aligned with travel while the spine follows the body. Releasing movement keeps the correction on the hips through braking. If the pan has ended, the body eases toward the last travel heading. Moving the camera again during recovery leaves that target fixed. The [matching replay](../tests/MatchingTest.cpp) measures the blended COM after orientation warping and foot placement.

Responsive recognizes a sustained sharp walk or jog cut after 32 ms. A walking loop holds its heading through that interval so the body can rotate with the planted turn. Releasing a walking quarter turn with less than 65° left lets the planted step finish with a forward brake. A sharp cut out of a brake can enter a turn immediately.

On a fresh reversal near 180°, the controller preserves ongoing rotation or takes the shorter arc. Within 0.005 radians of a tie from straight travel, the dominant camera-relative input decides the side. Backward and left inputs turn left. Forward and right inputs turn right. The matcher uses that direction even below the walking pivot threshold.

In a walking reversal, the controller can turn the capsule independently of the clip. Responsive reduces the clip's contribution if less than 135° of rotation remains at the plant. This keeps an early turn on one foot from finishing before the corresponding step on the other foot.

Jogging reversals start up to 300 ms before the plant and use 98–105% of the configured turn rate. At entry, [TurnPhaseMatcher](../src/Matching/TurnPhaseMatcher.h) samples the rotation left 100 ms after the plant. If more than 90° remains, it increases steering toward the requested heading so that either lead foot can reach roughly halfway by push-off. This leaves the clip's step timing intact.

On release, the last held pose determines the brake. The capsule continues turning for the first movement step while the matcher selects the stop. The body limits its angular acceleration during the handoff. On level ground, walking reversals with up to 5 cm of predicted travel can finish in place. A jog can finish in place with up to 12 cm of travel during the first 100 ms of clip time from the plant. Outside that window the moving brake carries some of the incoming rotation. For the first 150 ms after a pivot, a straight release with a steady camera can finish the last few degrees without adding the turn's momentum a second time.

During a 90° walking cut the body can trail the capsule through the braking step. A jogging cut on flat ground keeps foot support during push-off. If both feet are airborne at the usual handoff to a straight jog, the matcher can wait up to eight clip frames for contact. A new cut or release can still interrupt. In the 2.30–3.60 m/s walk and jog overlap, a reversal with at least 160° left keeps the running brake when the approach was a jog and there is room to brake.

The matcher chooses the foot and entry frame within that family. [StopRotation](../src/Matching/StopFacing.h) scales the remaining authored yaw to the release target using the pose cursor. The movement filter and final movement commit use the same bounded absolute heading. If the arbiter has already converted travel to local coordinates, the commit adjusts those coordinates to preserve world travel. [Foot locking](../src/Animation/StopFootLock.h) follows successive ground contacts until the pivot settles. A new movement input interrupts the stop.

For a straight holstered walk on level ground, [FootLockIK](../src/Animation/FootLockIK.h) tracks the low, slow leading ankle before release. The matcher carries that support through the input debounce and searches the heel strike in the matching stop. If Responsive receives a release during swing, it can also acquire the braking heel as it lands. The trailing foot advances, then the braking foot returns to its relaxed stance. The contact curves set the lift and landing frames. The return eases at both ends to limit peak foot speed on long steps.

Straight walk stops and Responsive jog stops keep the return step and enter relaxed idle at frame 7 with about 0.70 seconds left in the stop. At normal speed, walks play the original timing throughout. Jog braking follows the capsule until the clip reaches zero speed, then returns to the source rate. Snappy retains its shorter upright jog brake.

Renewed forward input can go directly from the stop to frame zero of a start. During a walk recovery the matcher checks which foot will stay down in each start. The outgoing pose carries its momentum into the next clip with a 120 ms velocity half-life. A straight restart during a gathered walk or a Responsive jog recovery uses the last solved stance. Each ankle keeps its world position until lift and gives up its correction as it advances. A turn, jump, change of terrain or cancelled start fades the remaining correction over 0.30 seconds.

Responsive uses the same [braking spring](../src/Movement/BrakeSpring.h) and straight launch settings for capsule movement and trajectory prediction. After release, the target is 5% of the approach speed in about 315 ms for a walk or 505 ms for a jog. Above jogging speed the spring blends back to the sprint brake. The longer first-step acceleration ramp applies to straight walking and jogging. A low-speed walk reversal uses walking acceleration to brake before pushing off. Directional stop and pivot timing uses the [UE5 Mover comparison](VALIDATION.md#directional-stops-after-the-foot-contact-adjustment).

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
