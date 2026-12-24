# Development

Start with the [player guide](../../README.md), [animation pack guide](../ANIMATION_PACKS.md) or [OSF Locomotion API](../LOCOMOTION_BUS_SPEC.md) for public behavior.

For changes to Locomotion itself, [build the plugin](#choose-a-build), run the [offline tests](WORKBENCH.md#offline-tests) and review the [packaging checklist](#before-packaging). The [first-person proposal](FIRST_PERSON_PLAN.md) covers future work.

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

The builders and retargeting tests share the [default paths](../../tools/retarget_gasp/asset_paths.py). Set `OSF_GASP_VAULT` and `OSF_STARFIELD_RIG` to use other locations for both. Explicit `--vault` and `--rig` arguments take precedence. If no extracted skeleton is found, they read it from the installed game. Set `OSF_STARFIELD_DATA` if the game's `Data` folder is outside the default Steam library.

[Motion feature extraction](../../tools/retarget_gasp/motion_features.py) takes sampled tracks independently of the source format. Supply actor-local feet and hips, world root travel and yaw, the rest ankle height, sample rate and loop flag. Use metres, radians, +Z up and +Y forward. Preserve root travel before stripping it from playback. The baker estimates missing foot contacts from ankle height and accepts authored contacts, airborne flags and warp and lean masks. Source importers still handle rig conversion, calibration and entry windows.

The builders check the required sources, generate each library in a temporary directory and publish it to `assets/gasp_holstered` or `assets/gasp_combat` only after generation succeeds. If a source is missing or an additive pose fails, fix the error and rerun the builder. The previous output stays in place. Keep custom clips elsewhere because the combat builder removes stale GLBs.

[Both builders](../../tools/retarget_gasp/stand_tall.py) stand Epic's clips up straighter. His relaxed idle leans the chest about 8° further forward than Starfield's and carries lower shoulders and hands. Every standing and moving clip gets the same lift of the chest, head, collarbones and upper arms, so clips still meet. Stops also lose 60% of the pitch beyond the lean they end in. Without that, a sprint stop bends the chest 60° forward and snaps upright after the body has halted. A walk ahead also gets calmer arms. Epic's actor swings the left hand 48 cm and the right 27 on nearly straight elbows, so both now swing about 30 cm on bent ones, with less than half the wrist wag. Runs, landings and strafes keep his arms. Hips, legs and root motion stay Epic's, so footfalls and matching data do not change. Crouched poses keep his posture, and the clips between the two ease over. The female pack starts from Epic's own posture and sets its own.

[Both builders](../../tools/retarget_gasp/closed_hands.py) also close the hands. Epic's actor walks with flat hands and keeps opening and closing them as he runs. A walk now carries loose fists, and a jog or sprint tight ones that hold still. The fist bends the rig's own finger hinges and lays the thumb across the fingers. Hands stay closed while a turn reverses. A jump keeps the hands of the gait it leaves, and a landing those of the gait it runs into. Standing, sneaking, falling and small steps keep his fingers, and so does the female pack.

[Walking curves and turns](../../tools/retarget_gasp/level_walk.py) lose the lean Epic's actor put into them, in both the standard and female sets. His walking curves tip the chest up to 18° sideways and his turns bend it up to 24° forward, which **Turn lean** cannot take out because it only adds to a clip. The curves now stand as level as the straight walk and get the full slider lean at runtime. Turns keep half of the push-off. The ankles stay within 0.6 cm of Epic's and matching data does not change. Running curves keep their lean, so the slider adds only 40% there.

The release packer checks clip counts, order, names, paths and loop flags against the builders' curated lists before compiling the animations.

[The female builder](../../tools/retarget_gasp/build_female_pack.py) writes the female pack to `build/female_pack`. [The gait transfer](../../tools/retarget_gasp/female_gait.py) compares Epic's idle, walk, run and sprint loops with the game's own female ones, then gives every clip the difference at its own stride phase. Root motion, contacts and timing stay as authored. Knees bend about the rig's own hinge and legs ease into full reach, because her straighter legs would otherwise pop where Epic's bent ones do not. The pack contains poses derived from Starfield's animations, so keep it out of commits. `--styled` builds the [set from 1.1.0](../../tools/retarget_gasp/female_style.py).

Every clip of that pack needs its female version. The two sets hold the body 7 to 12 cm apart in idle, crouch and most moves, so a clip left at the standard pose would jump by that much wherever it meets a female one.

`--carriage` builds the pack that releases ship, from [Epic's own loops with a steadier upper body](../../tools/retarget_gasp/female_carriage.py). The hips keep their sway, drop and turn while the shoulders, head and bounce calm down. The same transfer carries that into the other clips. No Starfield pose goes into it. It covers the 252 holstered slots and leaves crouched poses as they are, since the game's sexes sneak and fight alike. The walk rises over each leg, so the knees straighten nearly as far as the plugin's foot placement allows. Epic's actor swings the left hand much further than the right, so forward walks hold both to about 30 cm. The jog also stands up straighter, with the elbows folded and the arms swinging from the shoulder. The sprint folds them too, and turns the hips and chest further against each other than Epic's. In a jump she comes out of Epic's forward hunch, bends the elbows and brings the hands and knees closer, part of the way to the game's women. That starts at push-off and is gone 0.6 s after touchdown, so jumps still meet the ground clips. Strafes and backpedals take only the arms, because Epic already runs those upright. Its idle rests on the right leg with the left hip dropped, which puts it 11 cm from the combat idle on average, against 7 cm for the standard one. The standing fidgets shift her weight onto the left leg where Epic's actor bends or twists his trunk, with steadier shoulders and calmer hands. They still start and end in that idle.

| Library | Clips | Frames | Files besides the GLBs and JSON manifests |
| --- | ---: | ---: | --- |
| Holstered | 252 | 29,132 | `holstered.mmdb`, `holstered_leans.mmlp`, `holstered_aimoffset.mmao` |
| Combat | 314 | 35,146 | `combat.mmdb` |

The holstered bank appends 28 directional stops after the original 170 clips so earlier capture indices still resolve. Walk and run each have two foot variants for forward, left, right and backward braking, plus left and right 90° and 180° turns.

The holstered bank adds 30 directional jumps and landings at 198–227, two angled sprint loops and four diagonal crossovers at 228–233, then 18 foot transfers at 234–251. The combat bank includes the same transfers at 296–313. This gives 566 slots across the two banks. The dedicated selectors use the destination slot's role when an add-on replaces a clip. Replacements still need compatible timing and motion for the selector to accept them.

Both DLLs embed the four wall reach poses from [wall_reach.json](../../assets/gasp_holstered/wall_reach.json). Each approach has nine samples of 48 arm and hand joints in local XYZW order, scaled by 32767. The [build step](../../tools/retarget_gasp/wall_poses.py) checks the rotations and emits `WallPoses.inc`. The hands adjust to the wall plane at runtime. The support foot correction requires a flat floor. No extra animation pack or separate build target is needed.

### Choose a build

[The build script](../../xmake.lua) uses `XSE_SF_MODS_PATH` for deployment. Point it at the MO2 `mods` directory if you want automatic installation.

The root file defines the development and release DLLs. Edit [plugin settings](../../xmake/plugin.lua) for compiler and install rules shared by all five DLL variants, [assets](../../xmake/assets.lua) for generated headers and loose development files, and [packaging](../../packaging/xmake.lua) for the release file list and ZIP.

| Command | Result |
| --- | --- |
| `xmake` | Development DLL, symbols, INI and loose assets. Deploys to `OSF Locomotion` when a mod path is configured. |
| `xmake build "OSF Locomotion Debug"` | Packed DLL with the [movement HUD](MANUAL_TESTING.md#movement-hud) in `build/debug-diag/bin`. Use with the matching release pack. Recording and profiling require the daily build. |
| `xmake release --no-zip` | Compiles and verifies `Locomotion.ozzpack` and the female pack from the GASP source and stages the distribution in `build/release/dist`. Leaves any previous ZIP unchanged. |
| `xmake release` | Also creates `build/release/OSF Locomotion-<version>.zip`. Private symbols stay in `build/release/symbols`. |
| `xmake release --deploy` | Also replaces the contents of the `OSF Locomotion Release` mod, preserving `meta.ini`. |

Enable only one build in MO2. Development builds cache compiled clips in `%LOCALAPPDATA%\OSF Locomotion\cache`. The release reads both databases, animations and additive poses from the pack. It has no CSV recorder or profiler.

Every build can explain a user's problem from `OSF Locomotion.log`. The camera hook writes `360 movement has been off` once per [cause](../../src/Movement/FacingBlockers.h) and load after 10 seconds of running without 360 movement. It covers holstered third person only, since facing the camera with a raised weapon is normal. **Detailed logging** adds up to 240 [`[Diag]` entries](../../src/Telemetry/DiagLog.h) per load with the camera, movement and pose stages, the animation values and the yield reason.

The daily and packed Debug DLLs draw on the existing HUD. The advancing compose pass copies movement data under the driver lock. Offset Root reads the controller's final clockwise yaw, world XY offset and active translation limit after the pose pass. The input callback reprojects the snapshot with the current world camera after forwarding input. On Steam 1.16.244, Address Library ID 936470 is the scene pointer read at RVA `0x1E8BE14` before loading `SceneGraph::camera`. The pinned `Main::WorldRoot` ID is zero. See the OSF RE modules `camera.gpu_view` and `rendering.doorway_portals`. Run `xmake test "osf-locomotion-movement-view-test/*"` for the offline checks.

When diagnosing a `pairedAnim` yield, check `pairedActive=true` on the graph line. Adaptive first person and third person both read `actorState2` bit 14, which Starfield sets for either participant and clears on a failed start or teardown. Third person keeps the usual 200 ms interaction hold after it clears. The other two readings are diagnostic only. The `bPairedLead` role can persist during ordinary running, and `killMove` covers a narrower set of actions. See the OSF RE module `engine.animation_graphs`.

For a zero-G or swimming yield, compare `iState` (7 or 8), `iSyncGravity`, `fGravityScale` and `iSyncSwimState` on the graph line. Both camera modes recheck active blockers on every sample. Missing or nonfinite values lose their effect immediately. A valid independent signal still hands movement to Starfield. A model change resets both probe caches.

## Animation slots

See [animation packs](../ANIMATION_PACKS.md) for slot names, manifest examples and selection rules. Run `xmake pack-tool` to create `build/OSF Locomotion Pack Tool-<version>.zip`. Staging needs the generated holstered clips for the skeleton.

[Base slots](../../tools/retarget_gasp/base_slots.py) pair a stable key with each source and loop flag. Both builders consume that order. [Catalog generation](../../tools/retarget_gasp/pack_catalog.py) checks uniqueness and emits the same table for the driver and packer. Preserve the keys when renaming sources. Append new clips to preserve indices for telemetry and the OSF Locomotion API. The MMDB and pack formats are unchanged.

[FolderBuilder](../../tools/pack/FolderBuilder.cpp) checks each GLB against the player skeleton, reads travel from `Root` and bakes the same features as [motion_features.py](../../tools/retarget_gasp/motion_features.py) at 30 fps. Keep the two in step. It estimates contacts from ankle height, enables warping while the clip travels and leaves entry windows unset. Subfolders become manifest shortcuts, so the rest of the build uses the manifest compiler.

[ResolvedBank](../../src/Animation/ResolvedBank.h) binds the database and Ozz library once, before configuring the matcher, airborne controller, stance transitions and idle breaks. Each binding records its slot, provider and index within that provider. The base path moves the original arrays and search index intact. Unrecognized legacy clips remain playable. Only unambiguous slots can be targeted.

[AnimPacks](../../src/Animation/AnimPacks.cpp) reads `Packs/*.ozzpack` once after the base banks load. It validates the entire file before accepting any of its slots. The loader checks the header, checksum, record bounds, finite motion features, loop flags, skeleton names and parents, track counts and durations. Add-ons use OSFA v1: an 88-byte header, a set count followed by each 356-byte set header (audience, priority, conditions, optional 64-byte lowercase ASCII surface key, and clip index count) and its indices into the shared slot/clip table, consecutive MMDB v1 frame rows, and one Ozz archive. The checksum covers everything after the checksum field. Install only trusted packages. The checksum detects accidental corruption.

The resolver builds the winning tables at startup. Each equipment key has 36 ordinary states. Each distinct surface named by an installed set adds at most one more such table per equipment key. Identical tables fall back to the ordinary selection. Each distinct set of winning clips gets one search index per bank, shared across all matching states. Conditional tables have a combined budget of one million additional frames. A combination that exceeds the budget logs a warning and uses the unconditional table for that bank and player sex. Banks share unchanged Ozz tracks. A replacement inherits the slot's [movement role](../../src/Matching/MotionDatabase.h) and supplies its own pose, sample rate, features and entry window. Each bank retains the original indices for jumps, idle breaks, stance changes and telemetry. Its frame indices, contact-derived timings and search data are rebuilt together.

The advancing player pass reads `TESNPC::GetSex()` from the current player base only when a sex-specific table exists. Unknown sex uses universal or built-in motion. When the selected bank changes, the driver invalidates sampling cursors, refreshes combat idle references if needed and uses the existing bank transition to blend from the displayed pose. Equipment, suit and gravity changes do not alter the movement mode or take ownership from another animation system. Paused and duplicate passes use the existing replay path. With no packs, the driver keeps the original banks and search indices.

[Equipment sampling](../../src/Animation/PackEquipment.cpp) runs only when a loaded rule needs it. The driver requests a game-thread read at most ten times per second. The form ID and category return to the driver in a single sample. A world reset retires outstanding reads, and an unanswered request expires after 0.5 seconds. On Steam 1.16.244 the optional primary getter uses Address Library ID 116695, verified against the installed image and the OSF RE modules `engine.animation_graphs` and `gameplay.remote_player_puppets`. If the capability is unavailable other conditions still work.

The game-thread equipment read checks keywords only when a type rule is installed. OSFA v1 encodes a category as `type:<name>` in the equipment condition field.

## How movement reaches the player

Starfield's character controller moves the player and resolves collisions. OSF chooses an animation to match that movement. A discrepancy between the two can look like a foot sliding or a short step.

| Where to look | Responsibility |
| --- | --- |
| [Startup](../../src/main.cpp) | Loads the INI, connects optional services and loads the motion data. Checks the runtime layout before enabling gameplay hooks. |
| [Input](../../src/Input/InputObserver.cpp) and [movement](../../src/Movement/DirectionalController.cpp) | Read live bindings and camera direction. Resolve facing, speed limits, acceleration, braking and external movement requests. |
| [Matching](../../src/Matching) | Predict the trajectory and score candidate frames using pose, foot contacts and travel. Match stops and pivots to the current motion. |
| [Pose driver](../../src/Animation/LocomotionDriver.cpp) | Sample and blend clips, adapt the stride and posture, and plant feet. With a weapon drawn, leave upper-body aiming to Starfield. |
| [Model update](../../src/Telemetry/TelemetryObserver.cpp) | Run the player pose driver before native composition, publish the player state through the OSF Locomotion API and dispatch pose layers. This also runs in release builds. |
| [Footsteps](../../src/Audio/FootstepAudioBridge.cpp) | Align native footstep sounds with foot contacts and suppress duplicate steps. |
| [Other plugins](../../src/State/InterOp.cpp) | Query Animation playback and register reset handlers. Compatible Animation versions own the shared model hook. Locomotion installs its own hook when running alone. |

### Auto-move

Starfield's auto-move holds forward without any key or stick input. Locomotion replaces player movement from its own reading of the controls, so [ReadSnapshot](../../src/Input/InputObserver.cpp) has to ask the engine. While auto-move is on, forward is full and sideways input still steers, as in Starfield. Movement, camera steering and clip selection all use that snapshot, so auto-move travels at the chosen speeds in both views. The setting stays on through scenes that take the controls away. `State::IsAutoMoving` therefore also checks that the controls are live, which leaves scripted walks to Starfield. See the OSF RE module `engine.player_controls`.

### Stops and turns

[StopFacing](../../src/Matching/StopFacing.h) snapshots the approach at release. Outside a committed pivot, travel at least 50° off the body's forward axis selects a side or backward brake. Otherwise the predictor uses the last movement input in world space, including the stick or key direction relative to the camera. A remaining steering angle of at least 55° selects a turn, with a half turn from 135°. A steady S release needs no half turn once the body faces along travel.

During a continuous camera pan, Natural lets travel follow the camera faster than facing. [SmoothMover](../../src/Movement/SmoothMover.h) uses time constants of 0.11 s for travel and 0.30 s for facing. A sharp direction change clears both offsets. A curved stride supplies the bank and footwork while the controller sets the turn rate. A straight start gradually gives [body rotation](../../src/Animation/PoseWarping.h) to steering between 0.40 and 0.90 seconds of clip time. A turning start reduces its contribution near the requested facing so the fading clip cannot keep pulling the body around.

For a grounded, full-body camera turn, each clip applies its stride correction to `C_Hips`. This keeps the legs aligned with travel while the spine follows the body. Releasing movement keeps the correction on the hips through braking. If the pan has ended, the body eases toward the last travel heading. Moving the camera again during recovery leaves that target fixed. The [matching replay](../../tests/MatchingTest.cpp) measures the blended COM after orientation warping and foot placement.

Natural matches moving turns using the position of one foot relative to the other and the velocity of each foot. The search index measures the spread of each channel across the eligible turn frames for crouch, walk, jog and sprint separately. Both feet share the same velocity scale. This makes stance and lead leg matter even when both feet are offset from the root. A moving 90 degree cut must also turn toward the requested heading, unless that heading is within 20 degrees of a half-turn. Pose alone let the opposite clip win for a few frames after a fast 130 to 140 degree camera sweep.

The default turn blend uses the quadratic ease-in and ease-out measured in the 60 Hz Mover traces. The upper and lower body blend over 300 ms. A sprint or a faster-than-jog approach to a half turn uses 250 ms so the incoming foot can take weight.

Natural recognizes a sustained sharp walk or jog cut after 32 ms. A walking loop holds its heading through that interval so the body can rotate with the planted turn. During a rapid camera sweep, it looks 75 ms ahead before starting a quarter turn. If the sweep will reach the reversal range, it skips the intermediate cut. Once a pivot starts, the character can keep turning toward the target even after the velocity changes direction. Releasing the keys or steering back can still interrupt it.

Releasing a walking quarter turn with less than 65° left lets the planted step finish with a forward brake. A sharp cut out of a brake can enter a turn immediately.

A turning clip's root swings wide of the path the capsule takes. Natural lets [OffsetRootBone](../../src/Animation/OffsetRootBone.h) carry the body up to 40 cm along the clip's own path, then eases it back with a 0.30 s half-life. `MotionDatabase` recovers that path at load from the root positions already stored in each frame. Sprint reversals stay on the capsule because their path is over a metre wide, and following it part of the way made the motion rougher without reducing foot sliding. Turns made with the camera stay on the capsule as well: the view swings around it, so a body left on its own path slid 15 to 35 cm across the screen. A slot counts as a camera turn once the camera exceeds 1 rad/s while it plays, and keeps that until it is reused. Combat, airborne and blocked movement also stay on the capsule. Weighted and Snappy leave it off: Snappy slid more in walking reversals, and Weighted gained little outside them.

Lean, look and slope posture act on the body's own axes while its yaw is offset from the capsule. [LeanAndLook](../../src/Animation/LeanAndLook.h) and [AerialBodyDynamics](../../src/Animation/AerialBodyDynamics.h) take the offset already on the pose and remove it from COM while they work. Without it a sideways lean in a turn partly tips the body forward or back. With a weapon drawn the airborne lean is measured from the capsule, so it takes no offset.

Starfield owns the pose for a whole boosted flight, from the first boost pulse to touchdown. Its graph blends each pulse into its own directional fall, so taking the pose back between pulses swapped owners on every tap. `JumpHandoff::boosted` in the [airborne controller](../../src/Animation/AirborneController.h) holds that flight across weapon banks. The landing is ours again. Boost, dash and glide get an additive lean. Zero gravity gets none, because Starfield's zero-G graph already follows the controls.

Starfield turns the raw stick by the actor's heading when a boost pulse starts. In 360 movement the body faces its travel, so holding back boosted the player forward. [JetpackThrustHeading](../../src/Movement/HavokTraversalHooks.cpp) supplies the camera's yaw instead. The two zero-G thrust states do the same turn, but 360 movement is off there.

Opening the hand scanner in third person ends 360 movement but not Locomotion. The scanner aims with the view, so the [gate](../../src/Animation/LocomotionGate.h) picks the camera-facing strafe legs used with a drawn weapon and leaves the upper body to Starfield. `FacingHandoff::BlocksStrafe` in [DirectionalMath](../../src/Movement/DirectionalMath.h) keeps the strafe mover running while the scanner still blocks 360 facing. Travel follows Starfield's own speed. With motion matching off, and in first person, movement with the scanner open stays native.

Starfield does not animate the third-person model in first person, so handing it back leaves nothing to show. With `kOSFLease_FirstPersonPose` held, Locomotion therefore keeps the whole pose while the scanner is open, an item or power is in use, or the player staggers. `InteractionYieldGuard` ignores those three in first person. It still stops for anything it has no clip for, and for scenes and other plugins that pose the model. Jumps and boosted flights stay ours for the same reason, whatever the jump animation setting says: `AirborneInput::ownsFlight` keeps the legs in the fall loop from the first pulse to the landing. Changing the view in flight hands it over.

Footstep sounds follow that body too. Starfield's first-person run and sprint clips step every 9 frames, 3.3 times a second, while ours make about 2.3 steps a second at a jog and 4 in a sprint. So the [driver](../../src/Animation/LocomotionDriver.cpp) sounds our foot contacts and mutes Starfield's steps in first person as it does in third. Starfield's weapon sway still runs at its own pace.

Locomotion has no clips for furniture either, but Starfield sits the player down in third person and animates the model there. `EvaluateFurniturePose` in the [gate](../../src/Animation/LocomotionGate.h) records that pose on every third-person update and holds the last one in first person. Starfield returns to first person in the same frame that the player counts as seated, so the way into the seat is recorded too. Switching the view rebuilds the rig with its bones in another order, so `furniturePose` is stored by ozz joint. The driven bones reproduce Starfield's furniture idles to within 5 mm. A pilot seat is left alone, because Starfield keeps animating the model there. `ProbeSeatedBodyShownMainThread` recognises it by the hidden first-person model.

The walking stride setting scales the ground each step covers. [MotionMatcher](../../src/Matching/MotionMatcher.h) raises the playback rate to match, so travel speed stays the same, and foot placement shortens the whole swing with it. Shortening only the planted part would drag the toe back as the boot leaves. The hips rise a little, because feet that land closer together would otherwise bend the knees. A chosen stride above 105% is capped there: the trailing leg cannot reach farther without dragging its toe. [ResolvedBank](../../src/Animation/ResolvedBank.h) starts our own female walk at 90% of its clips' step, since they keep Epic's male footfalls. Other packs start at 100%.

Starfield's armed upper bodies ride on our hips, and its armed runs move the hips about 4 to 6 cm per step where ours move 10. [HipBounce](../../src/Animation/HipBounce.h) follows the recent travel of both hips and lowers the high points of our stride until they match. It never raises the hips, because a walking leg is almost straight at the low point, and it bends both legs so the boots stay where foot IK put them. It is off while sneaking, which already follows Starfield's hip height, and in jumps and landings. The two strides still run at different rates, so a one-handed melee run keeps the wide swing Starfield gave it.

Fists and a lowered one-handed melee weapon have nothing to aim, so the [gate](../../src/Animation/LocomotionGate.h) gives them the full-body clips of the same movement: `movementMode` stays what any drawn weapon gets and only `targetBankMode` changes. [PackEquipment](../../src/Animation/PackEquipment.cpp) reports the empty weapon slot and the one-handed melee keyword on Steam 1.16.244. Elsewhere the slot is unknown and every weapon keeps Starfield's arms. A lowered pistol keeps them too: Starfield holds it ready beside the hip, where our swing let it hang by the leg. Starfield hangs the weapon from the chest and animates the hand to meet it, so `HoldWeapon` keeps its right fingers and carries the weapon bone along with the hand on screen. A rig where the two do not share a parent keeps Starfield's arms. `InteractionYieldGuard` hands the arms back to Starfield while standing, sneaking, attacking, blocking, throwing, casting, and raising or lowering the fists. Punches and shots set `iAttackState0` in Starfield's player graphs, throws set `iAttackState2` and blocks set `bIsBlocking`. The held attack buttons cover the frames before the graph reacts.

Starfield picks its walk, jog or run from the speed that `FilterMovementData` returns. That is 5 m/s where a lowered weapon jogs with us at 3.8, so its arms ran while our legs jogged. A one-handed melee run swings the hand 64 cm, its jog 28. The hook now lowers that speed to the one we travel at, except with a pistol. Its run is the calmer hold: the hands travel 20 and 29 cm there, but 38 and 50 cm in its jog. Our own mover still sets the actual travel.

A forward walk landing with the weapon holstered ends with both feet behind the hips, a pose the walk loop never holds. The airborne controller waits for the next foot to step down before it hands over, and the loop starts where its standing foot meets the locked one. Letting go, reversing or changing gait still hands over at the usual time. Pressing sideways just before touchdown also uses the forward landing, because the body has turned into its travel by the time the feet take weight. The foot lock then lets the hips turn up to 50 cm over a planted boot. `TestWalkLandings` in the [matching replay](../../tests/MatchingTest.cpp) checks that the planted boot stays put.

Natural and Weighted give the [foot lock](../../src/Animation/StopFootLock.h) more room on level turns. A planted foot can trail the clip by 35 cm in a walking turn and 33 cm in a jog or sprint quarter turn, where the default is 25 cm. A sprint quarter turn locks at any speed, but only as the turn takes over most of the blend. Before that the outgoing sprint still reports contact and the lock would catch a foot in mid-swing.

On a fresh reversal near 180°, the controller preserves ongoing rotation or takes the shorter arc. Within 0.005 radians of a tie from straight travel, the dominant camera-relative input decides the side. Backward and left inputs turn left. Forward and right inputs turn right. The matcher uses that direction even below the walking pivot threshold.

Natural ramps up braking on head-on reversals over 160 ms at sprint speed and 120 ms in the other gaits. From steady travel it targets zero forward speed after 417 ms at a sprint, 300 ms at a jog, 267 ms at a walk and 220 ms when crouched. Trajectory prediction shares that clock. When opposite input interrupts a sprint stop, the remaining approach speed shortens the braking stride.

In a walking reversal, the controller can turn the capsule independently of the clip. Natural reduces the clip's contribution if less than 135° of rotation remains at the plant. This keeps an early turn on one foot from finishing before the corresponding step on the other foot.

Jogging reversals start up to 300 ms before the plant and use 98–105% of the configured turn rate. At entry, [TurnPhaseMatcher](../../src/Matching/TurnPhaseMatcher.h) samples the rotation left 100 ms after the plant. If more than 90° remains, it increases steering toward the requested heading so that either lead foot can reach roughly halfway by push-off. This leaves the clip's step timing intact.

For a head-on sprint reversal with a steady camera, the leading foot and the contacts at the plant guide the choice of turn. Some clips still have over 135° left to turn at the plant. In these clips the visible body follows the recorded rotation through push-off while the capsule can already face the other way. The blend keeps that choice through the fade. A camera sweep uses more steering and can substitute the outside foot to prevent crossover. The visible body's angular acceleration is limited to about 60 rad/s² during steering.

When you release a Natural sprint reversal, [BrakeSpring](../../src/Movement/BrakeSpring.h) continues the hard braking of the approach or lets the new stride carry momentum after push-off. The mover and predictor use the same brake. [MotionMatcher](../../src/Matching/MotionMatcher.h) chooses a braking step from the remaining travel and the position of both feet. Near the plant it can finish in place.

[StopFacing](../../src/Matching/StopFacing.h) keeps the turn side and the signed approach speed from key release. During a sprint the body can begin turning well before the plant or wait until after it. The braking foot and the outgoing turn determine how much rotation carries across the blend. At normal speed the new step plays at its recorded rate. The free boot keeps clearance until the brake takes weight.

Natural targets 1.69 m/s in a normal crouch and favors a turn that starts rotating before the plant. The holstered bank lacks a dedicated crouch turn-to-stop. Releasing a crouch reversal lets the planted clip finish at its authored rate. The movement controller brakes independently and keeps the last requested heading while the turn finishes. New input, a change of stance or loss of movement control cancels the heading correction.

On release, the last held pose determines the brake. The capsule continues turning for the first movement step while the matcher selects the stop. The body limits its angular acceleration during the handoff. On level ground, walking reversals with up to 5 cm of predicted travel can finish in place. A jog can finish in place with up to 12 cm of travel during the first 100 ms of clip time from the plant. Outside that window the moving brake carries some of the incoming rotation. For the first 150 ms after a pivot, a straight release with a steady camera can finish the last few degrees without adding the turn's momentum a second time.

During a 90° walking cut the body can trail the capsule through the braking step. A jogging cut on flat ground keeps foot support during push-off. If both feet are airborne at the usual handoff to a straight jog, the matcher can wait up to eight clip frames for contact. A new cut or release can still interrupt. In the 2.30–3.60 m/s walk and jog overlap, a reversal with at least 160° left keeps the running brake when the approach was a jog and there is room to brake.

The matcher chooses the foot and entry frame within that family. [StopRotation](../../src/Matching/StopFacing.h) scales the remaining authored yaw to the release target using the pose cursor. The movement filter and final movement commit use the same bounded absolute heading. If the arbiter has already converted travel to local coordinates, the commit adjusts those coordinates to preserve world travel. [Foot locking](../../src/Animation/StopFootLock.h) follows successive ground contacts until the pivot settles. A new movement input interrupts the stop.

For a straight holstered walk on level ground, [FootLockIK](../../src/Animation/FootLockIK.h) tracks the low, slow leading ankle before release. The matcher carries that support through the input debounce and searches the heel strike in the matching stop. If Natural receives a release during swing, it can also acquire the braking heel as it lands. The trailing foot advances, then the braking foot returns to its relaxed stance. The contact curves set the lift and landing frames. The return eases at both ends to limit peak foot speed on long steps.

Straight walk stops and Natural jog stops keep the return step and enter relaxed idle at frame 7 with about 0.70 seconds left in the stop. At normal speed, walks play the original timing throughout. Jog braking follows the capsule until the clip reaches zero speed, then returns to the source rate. Snappy retains its shorter upright jog brake.

Renewed forward input can go directly from the stop to frame zero of a start. The outgoing pose carries its momentum into the next clip with a 120 ms velocity half-life. A straight restart during a gathered walk or a Natural jog recovery uses the last solved stance. Each ankle keeps its world position until lift and gives up its correction as it advances. A turn, jump, change of terrain or cancelled start fades the remaining correction over 0.30 seconds.

Natural uses the same [braking spring](../../src/Movement/BrakeSpring.h) and straight launch settings for capsule movement and trajectory prediction. In the 60 Hz offline test at Matched speed, Natural reaches 5% of approach speed about 383 ms after a walk release or 483 ms after a jog release. Above jogging speed the spring blends toward a longer sprint brake. A level sprint release from about 6 m/s carries roughly 2.3 m at default settings. A crouched release from 1.69 m/s carries about 0.32 m. The longer first-step acceleration ramp applies to straight walking and jogging. A low-speed walk reversal uses walking acceleration to brake before pushing off. Directional stop and pivot timing uses the [UE5 Mover comparison](archive/VALIDATION.md#directional-stops-after-the-foot-contact-adjustment).

### Walls and low obstacles

Movement and animation run on different threads and exchange one snapshot in each direction. The filter tick publishes velocity, gait and turn state together through the [movement handoff](../../src/Movement/MovementHandoff.h), which also holds the camera state. The frame probe reads it once and the driver uses that copy for the whole pose. Velocity expires after 65 ms while gait and camera state hold. At the end of a pose the driver publishes its permissions, body speed and clip drive through the [animation handoff](../../src/Movement/AnimationHandoff.h). The clip drive expires after 120 ms. Add shared values to these snapshots instead of new flags. The input observer owns the sneak flag.

The [wall response](../../src/Animation/WallResponse.h) runs on the advancing player pose in upright, grounded, holstered 360° movement. It uses the existing terrain ray and controller contact reader. The waist ray follows camera-relative intent and looks 0.95–1.60 m ahead depending on closing speed. It refreshes after 40 ms or a direction change of about 20°. A miss can trigger a second ray at 0.50 m above the feet after 80 ms of stalled travel. Vertical progress suppresses that second ray on steps.

A nearby steep face reduces forward lean. The upper spine bends away from the surface and each shoulder can retract a swinging wrist independently. At sprint speed the spine correction increases briefly to counter the incoming lean. A low barrier gets a smaller brace with no wrist correction.

The matcher removes inward motion only near the capsule after aligned controller contact or at least 50 ms of low inward progress. Contact survives rig buffer changes on the same player model to prevent a fresh running start during a hold. Replacing the model clears contact. A slide keeps its tangent. If travel also stalls along the wall for 100 ms, the feet can settle in a corner. Changing direction can resume the slide immediately.

Only the matching copy of input and velocity changes. A wall stop cannot drive the physical mover. The layer yields during interactions, jumps, landings, traversal and external movement or upper-body control. It leaves the camera alone. Check [wall captures](WORKBENCH.md#live-tests) and the [manual cases](MANUAL_TESTING.md#manual-test-cases) together.

### Runtime bindings and hook order

The 1.16.244.0 build uses CommonLibSF `befd1b3` and commonlib-shared `42aa243`. Recheck the following when either pin or the game changes.

- The [startup handlers](../../src/main.cpp) require the verified 1.16.244.0 gameplay layout and loaded motion data before installing hooks. Input and compose stay in pass-through mode until the movement hooks succeed. A failed movement install disables the enabled sites in reverse order. The OSF Locomotion API waits for gameplay readiness before calling physics and audio.
- Run the [offline hook check](WORKBENCH.md#offline-hook-check) after changing a binding, the runtime or either dependency. It checks the clean image and Address Library. Startup uses the named vtable IDs directly. The camera's untyped state slots still need a live type and state ID check before field access.
- [EngineBindings.h](../../src/State/EngineBindings.h) uses the loaded v5 address table for optional capabilities. The pinned required-ID lookup can terminate on a missing entry. A missing native sneak query falls back to graph flags. The equipped weapon getter requires the verified Steam build, a mapped function and the game queue.
- The 18 direct calls and 11 virtual slots use `REL::THook` and `REL::THookVFT`. Function-local hooks capture their predecessors after runtime and compose-owner selection. Direct and indirect branches retain their own destinations. The [movement installer](../../src/State/HookInstall.h) checks trampoline capacity before enabling the group.
- SFHeels 1.8.1 hooks the same `BGSModelNode::Update` slot. It raises `COM` and `AnimObjectA`–`AnimObjectD`, limits the ankles and sets the toes, then calls the previous hook. SFSE sends it `kPostPostDataLoad` after Locomotion, and Animation hooks earlier still, so both would write their pose after the lift. Once SFHeels owns the slot, the [observer](../../src/Telemetry/TelemetryObserver.cpp) hooks it a second time from the main thread. That hook drives the pose and the [relay](../../src/API/ComposeRelay.h) carries the final stage down to the original owner. The order is Locomotion, SFHeels, the Animation scene, final callbacks and the engine.
- [Graph notifications](../../src/Audio/FootstepAudioBridge.cpp) use the concrete function entry to preserve GravDashMomentumFix's holder vtable check. [Screen-space movement](../../src/Movement/DirectionalController.cpp) intercepts all callers of the actor query. Each optional `REL::TEntryHook` installs independently during startup. If one fails, audio can still use sink events or movement can run without lowered-weapon free rotation.
- `REL::InstallEntryHooks` follows existing direct and indirect jumps first. Otherwise CommonLib compares the instructions with the [verified entry descriptions](../../src/State/EntryPoints.h) before copying them to a gateway. An unknown sequence leaves the entry untouched. The offline check compares both descriptions with the clean executable.
- On Steam 1.16.244, `ThirdPersonState` offsets `+0x22C` and `+0x230` hold target and current yaw in radians. The pin exposes them as `targetYaw` and `currentYaw`. [Movement](../../src/Movement/DirectionalController.cpp) reads the current heading after the engine has applied free rotation. Adding the orbit angle again would double it. The camera-root view can differ slightly. Keep zoom on `+0x224` and `+0x228`. See the `camera.state_machine` module in OSF RE and the [recovery trace](WORKBENCH.md#release-review-captures).

## Before packaging

1. Run the [offline tests](WORKBENCH.md#offline-tests). Use the [profiling guide](PROFILING.md) for timing changes. The player update target is under 0.30 ms per frame.
2. Run `xmake release`. Check that the ZIP contains only the DLL, release INI, Settings schema, `Locomotion.ozzpack` and `Packs/OSF_Locomotion_Female.ozzpack` under `SFSE/`, plus the license notices under `licenses/`. Keep the README separate from the install ZIP.
3. For an authorized live test, check the staged release with [the movement workbench](WORKBENCH.md#live-tests). Use `-SkipBuild` to preserve the exact stage you just built. Compare the run's DLL and pack hashes with the files in the ZIP.
4. Check the [manual cases](MANUAL_TESTING.md) affected by the change. For settings changes, apply the [release criteria](MANUAL_TESTING.md#animation-quality-and-release-criteria).

Record the build, hashes, measured results, coverage gaps and cleanup status in the release report. Keep the raw captures with the run. The [validation history](archive/VALIDATION.md), [settings baseline](archive/SETTINGS_BASELINE.md) and [completed settings plan](archive/SETTINGS_PLAN.md) describe earlier builds.
