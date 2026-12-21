# Developer guide

For player setup, see the [README](../README.md). For plugin integration, see the [Character Bus](LOCOMOTION_BUS_SPEC.md) and [player compose callbacks](COMPOSE_API.md).

The [settings implementation plan](SETTINGS_PLAN.md) covers proposed controls, animation quality checks and release criteria. The README lists the settings available today.

The [first-person movement plan](FIRST_PERSON_PLAN.md) covers Adaptive movement, Character Bus support for both perspectives and the OSF Parkour pilot.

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

[Motion feature extraction](../tools/retarget_gasp/motion_features.py) takes sampled tracks independently of the source format. Supply actor-local feet and hips, world root travel and yaw, the rest ankle height, sample rate and loop flag. Use metres, radians, +Z up and +Y forward. Preserve root travel before stripping it from playback. The baker estimates missing foot contacts from ankle height and accepts authored contacts, airborne flags and warp and lean masks. Source importers still handle rig conversion, calibration and entry windows.

The builders check the required sources, generate each library in a temporary directory and publish it to `assets/gasp_holstered` or `assets/gasp_combat` only after generation succeeds. If a source is missing or an additive pose fails, fix the error and rerun the builder. The previous output stays in place. Keep custom clips elsewhere because the combat builder removes stale GLBs.

The release packer checks clip counts, order, names, paths and loop flags against the builders' curated lists before compiling the animations.

| Library | Clips | Frames | Files besides the GLBs and JSON manifests |
| --- | ---: | ---: | --- |
| Holstered | 263 | 31,209 | `holstered.mmdb`, `holstered_leans.mmlp`, `holstered_aimoffset.mmao` |
| Combat | 322 | 36,497 | `combat.mmdb` |

The holstered bank appends 28 directional stops after the original 170 clips so earlier capture indices still resolve. Walk and run each have two foot variants for forward, left, right and backward braking, plus left and right 90° and 180° turns.

Holstered indices 198–208 remain the feet-first slides (`FootOut`). Combat indices 296–303 remain the kneeling slides (`KneesOut`). Both include entries, a loop and exits to idle or movement.

The holstered bank adds 30 directional jumps and landings at 209–238, two angled sprint loops and four diagonal crossovers at 239–244, then 18 foot transfers at 245–262. The combat bank includes the same transfers at 304–321. This gives 585 slots across the two banks. The dedicated selectors use the destination slot's role when an add-on replaces a clip. Replacements still need compatible timing and motion for the selector to accept them.

Both DLLs embed the four wall reach poses from [wall_reach.json](../assets/gasp_holstered/wall_reach.json). Each approach has nine samples of 48 arm and hand joints in local XYZW order, scaled by 32767. The [build step](../tools/retarget_gasp/wall_poses.py) checks the rotations and emits `WallPoses.inc`. The hands adjust to the wall plane at runtime. The support foot correction requires a flat floor. No extra animation pack or separate build target is needed.

### Animation slots

Both development and release builds load optional compiled animation packs. See [player installation](../README.md#optional-animation-packs) and the [authoring example](#build-an-animation-pack).

[Base slots](../tools/retarget_gasp/base_slots.py) pair a stable key with each source and loop flag. Both builders consume that order. [Catalog generation](../tools/retarget_gasp/pack_catalog.py) checks uniqueness and emits the same table for the driver and packer. Preserve the keys when renaming sources. Append new clips to preserve indices for telemetry and the Character Bus. The MMDB and pack formats are unchanged.

| Slot | Scope |
| --- | --- |
| `walk.forward`, `run.forward` | Holstered bank, straight travel on level ground |
| `walk.uphill`, `run.arc.wide.left` | Specific slope or curve |
| `walk.stop.left.180.right_foot` | One direction, angle and foot variant of a walking stop |
| `combat.walk.forward` | Forward walk in the strafe bank |

[ResolvedBank](../src/Animation/ResolvedBank.h) binds the database and Ozz library once, before configuring the matcher, airborne controller, stance transitions and idle breaks. Each binding records its slot, provider and index within that provider. The base path moves the original arrays and search index intact. Unrecognized legacy clips remain playable. Only unambiguous slots can be targeted.

[AnimPacks](../src/Animation/AnimPacks.cpp) reads `Packs/*.ozzpack` once after the base banks load. It validates the entire file before accepting any of its slots. The loader checks the header, checksum, record bounds, finite motion features, loop flags, skeleton names and parents, track counts and durations. Add-ons use a separate OSFA header, a slot table, MMDB v3 frame rows and one Ozz archive. OSFA v2 inserts a 280-byte condition record after the 96-byte header. OSFA v3 stores a set count followed by each set header and its indices into the shared clip table. OSFA v5 inserts a zero-padded 64-byte lowercase ASCII surface key after each v3 set header, before the indices. An empty key leaves the surface unrestricted. The experimental v4 layout is rejected with a rebuild message. The checksum covers the conditions and indices. OSFA v1 files keep their original layout and remain unconditional. Install only trusted packages. The checksum detects accidental corruption.

The resolver builds the winning tables at startup. Each equipment key has 36 ordinary states. Each distinct surface named by an installed set adds at most one more such table per equipment key. Identical tables fall back to the ordinary selection. Each distinct set of winning clips gets one search index per bank, shared across all matching states. Conditional tables have a combined budget of one million additional frames. A combination that exceeds the budget logs a warning and uses the unconditional table for that bank and player sex. Banks share unchanged Ozz tracks. A replacement inherits the slot's [movement role](../src/Matching/MotionDatabase.h) and supplies its own pose, sample rate, features and entry window. Each bank retains the original indices for jumps, idle breaks, stance changes and telemetry. Its frame indices, contact-derived timings and search data are rebuilt together.

The advancing player pass reads `TESNPC::GetSex()` from the current player base only when a sex-specific table exists. Unknown sex uses universal or built-in motion. When the selected bank changes, the driver invalidates sampling cursors, refreshes combat idle references if needed and uses the existing bank transition to blend from the displayed pose. Equipment, suit and gravity changes do not alter the movement mode or take ownership from another animation system. Paused and duplicate passes use the existing replay path. With no packs, the driver keeps the original banks and search indices.

### Build an animation pack

To replace animations with your own GLBs, use the [standalone pack tool](../tools/pack/README.md). It needs no source checkout, motion database or manifest. `xmake pack-tool` builds it and writes `build/OSF Locomotion Pack Tool-<version>.zip`. Staging needs the generated holstered clips for the skeleton.

[FolderBuilder](../tools/pack/FolderBuilder.cpp) checks each GLB against the player skeleton, reads travel from `Root` and bakes the same features as [motion_features.py](../tools/retarget_gasp/motion_features.py) at 30 fps. Keep the two in step. It estimates contacts from ankle height, enables warping while the clip travels and leaves entry windows unset. Subfolders become manifest shortcuts, so the rest of the build uses the compiler below.

Use a manifest to reuse built-in clips, set priorities or combine conditions. Start with an ID and the slots you want to replace. This [complete manifest](../tools/pack/examples/simple-female-walk.json) uses an existing neutral walk for female players. Male players keep their usual walk. All other movement falls back to the next matching pack or the built-in animations.

```json
{
  "id": "FemaleWalk",
  "female": {
    "walk.forward": "M_Neutral_Walk_Loop_F"
  }
}
```

Run from the repo root after [generating the motion libraries](#generate-the-motion-libraries). The compiler needs a motion database and the matching GLBs.

```powershell
xmake build osf-locomotion-pack
$tool = '.\build\windows\x64\releasedbg\osf-locomotion-pack.exe'
& $tool --slots
& $tool --addon tools/pack/examples/simple-female-walk.json assets/gasp_combat/combat.mmdb build/female_walk.ozzpack
```

For a visible test on either sex, build the [crouch-walk example](../tools/pack/examples/test-crouch-walk.json) and install it as the only add-on. Walk straight ahead on level ground in third person with your weapon holstered. Hold forward for at least eight seconds. The start can last more than three seconds, so a short walk may never reach the replacement. Compare seconds 5.5–8 with a clean run. The character should crouch during the walk loop without entering sneak mode. Jogging should still use the built-in animation.

```powershell
& $tool --addon tools/pack/examples/test-crouch-walk.json assets/gasp_combat/combat.mmdb build/test_crouch_walk.ozzpack
```

| Shortcut | Applies to |
| --- | --- |
| `default` | Everyone, including players whose other sets omit that slot |
| `male`, `female` | Player sex |
| `pistol`, `rifle`, `shotgun`, `heavy`, `melee` | Equipped primary [weapon type](#weapon-types), even when holstered |
| `spacesuit`, `lowGravity` | A visible suit or low gravity, respectively |
| `weaponDrawn`, `holstered` | The driver's drawn or holstered state |
| `unarmed` | A confirmed empty primary slot |

- Give each pack a unique `id` with 1 to 63 ASCII letters, digits, underscores or hyphens. Simple manifests convert IDs to lowercase, so `FemaleWalk` and `femalewalk` refer to the same ID. The ID `base` is reserved.
- Omit `version`. The compiler chooses the archive format. Optional `priority` defaults to 0. A larger signed 32-bit integer wins per slot. See the [tie rules](#conditional-animation-packs).
- Map slot keys to exact source clip names in the MMDB. `--slots` lists the slot key, built-in example and loop requirement. You can mix holstered and combat destinations. Loop flags must match. Use one key per slot.
- Supply GLBs relative to the MMDB using the same Starfield locomotion skeleton as the built-in bank. Each clip needs its own matching motion features. A loose GLB alone lacks the original root travel needed for matching. The manifest compiler consumes baked data and does not infer movement from an in-place GLB.
- Distribute just the verified output file under `SFSE/Plugins/OSF/Locomotion/Packs/`. The settings and selected clips are embedded. Recompile after editing the manifest. The loader limits each file to 256 MiB and the combined accepted input to 512 MiB.

### Conditional animation packs

Use an optional [`sets` array](#multiple-sets-in-one-pack) for combinations, negative conditions or individual equipment records. Every field in a set's `when` object must match. Omitted conditions impose no restriction. In a simple manifest, `when.sex` accepts `male`, `female` or `universal`. You can also put `sex` directly on the set. Specify it only once.

The [low-gravity example](../tools/pack/examples/low-g-suit.json) swaps the forward walk while a suit is visible in low gravity and the player has their weapon holstered. It uses an existing neutral walk so you can build it with the same source database as the female example.

```powershell
& $tool --addon tools/pack/examples/low-g-suit.json assets/gasp_combat/combat.mmdb build/demo_low_g_suit.ozzpack
```

| Field in `when` | Values | Match |
| --- | --- | --- |
| `spacesuit` | Boolean | The existing visible suit probe, including the game's hide-suit setting. The probe checks periodically and when the player model changes. |
| `surface` | `"Provider.State"` | The active [Character Bus surface](LOCOMOTION_BUS_SPEC.md#named-surfaces). ASCII case is ignored. |
| `lowGravity` | Boolean | True above 0.02 G and below 0.8 G. False at 0.8 G or higher. Missing gravity and zero-G match neither value. |
| `weaponDrawn` | Boolean | The driver's existing drawn state, including lowered and draw or holster transitions while the native weapon state is nonzero. |
| `weaponType` | `"pistol"`, `"rifle"`, `"shotgun"`, `"heavy"` or `"melee"` | [Category](#weapon-types) of the equipped primary base record. Use either this field or `equippedWeapon` per set. |
| `equippedWeapon` | `"any"`, `"none"` or `"Plugin.esm:localHex"` | Primary equipped base record, independent of draw state. Unknown equipment matches none of these choices. |

To add a new surface, choose a namespaced key in your plugin and use the same key in `when.surface`. The [example](../tools/pack/examples/named-surface.json) uses an existing slope clip. The compiler chooses v5 automatically. Combine the key with other conditions in the same set.

```powershell
& $tool --addon tools/pack/examples/named-surface.json assets/gasp_holstered/holstered.mmdb build/demo_mud.ozzpack
```

For example, a pack with the following manifest targets a particular primary item while drawn. The example plugin and local ID are illustrative.

```json
{
  "version": 2,
  "id": "example_drawn_walk",
  "priority": 20,
  "when": {
    "equippedWeapon": "Example.esm:001234",
    "weaponDrawn": true
  },
  "overrides": {
    "combat.walk.forward": "M_Neutral_Walk_Loop_F"
  }
}
```

Supply the plugin filename and one to six hexadecimal digits of the local record ID. The loader resolves full, medium and light plugin indices at startup. An absent plugin or out-of-range local ID skips the affected set. The condition compares the primary base record across instances. For a holstered override, select an appropriate holstered slot and set `weaponDrawn` to `false`. Conditions select clips within the active bank. A drawn state alone does not force the strafe bank.

For each slot the largest priority wins. At equal priority, prefer a matching sex-specific pack, then the larger number of conditions, then an exact equipment key, then a weapon type, then the alphabetically first ID. If sets in the same pack still tie, the first advanced set wins. Shortcuts follow advanced sets in the order shown in the shortcut table, regardless of JSON key order. A missing match leaves the next matching pack or the base clip in place. For example, give a universal suit walk a higher priority than a female walk if the suit should override it for both sexes.

[Equipment sampling](../src/Animation/PackEquipment.cpp) runs only when a loaded rule needs it. The driver requests a game-thread read at most ten times per second. The form ID and category return to the driver in a single sample. A world reset retires outstanding reads, and an unanswered request expires after 0.5 seconds. On Steam 1.16.244 the optional primary getter uses Address Library ID 116695, verified against the installed image and the OSF RE modules `engine.animation_graphs` and `gameplay.remote_player_puppets`. If the capability is unavailable other conditions still work.

### Multiple sets in one pack

Combine shortcut blocks with `sets` in one manifest. This [working example](../tools/pack/examples/simple-movement.json) gives female players a distinct walk, shares a run, and changes the strafe walk for three weapon types. The advanced set applies only when a female player has a pistol equipped and a suit visible. The example uses existing slope clips to make changes easy to spot.

```json
{
  "id": "MyMovementPack",
  "default": {
    "walk.forward": "M_Relaxed_Walk_Loop_F",
    "run.forward": "M_Relaxed_Run_Loop_F"
  },
  "female": { "walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" },
  "pistol": { "combat.walk.forward": "M_Relaxed_Walk_Loop_F" },
  "rifle": { "combat.walk.forward": "M_Relaxed_Walk_Slope_up_Loop_F" },
  "melee": { "combat.walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" },
  "spacesuit": { "run.forward": "M_Relaxed_Run_Slope_up_Loop_F" },
  "sets": [
    {
      "when": { "sex": "female", "weaponType": "pistol", "spacesuit": true },
      "overrides": { "combat.walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" }
    }
  ]
}
```

Build all clips from one source database and distribute the single output file.

```powershell
& $tool --addon tools/pack/examples/simple-movement.json assets/gasp_holstered/holstered.mmdb build/my_movement_pack.ozzpack
```

- Use `sets` alone or alongside shortcuts. Each entry needs `overrides` and can include `when` and `priority`. A set priority replaces the pack priority. Omit `when` for a shared set.
- Repeat a slot across sets as needed. Each slot can appear only once per set. Identical slot and clip pairs share one compiled record. One file supports up to 128 sets including shortcuts, 4,096 distinct pairs and a 1 MiB manifest.
- Invalid sets prevent publication. A missing optional plugin at runtime disables only the sets referencing it. Duplicate pack IDs across files disable both files.

#### Existing versioned manifests

A single shortcut compiles to v1 for `default`, `male` or `female`, and v2 for other conditions. Multiple shortcuts or a nonempty `sets` array compile to v3. Older loaders skip unsupported archive versions.

Explicit [v1](../tools/pack/examples/female-walk.json), [v2](../tools/pack/examples/low-g-suit.json) and [v3](../tools/pack/examples/weapon-sets.json) manifests still work. Keep their original lowercase IDs and field layout. In v3, `sex` belongs on the pack or set and each set inherits the pack defaults. To use shortcuts, omit `version` and follow the examples above.

### Weapon types

Use `when.weaponType` to cover a category with a single pack. The [pistol example](../tools/pack/examples/pistol-walk.json) applies the relaxed walk to the forward strafe slot while a pistol is drawn. Build it from the **holstered** source library.

```json
{
  "version": 2,
  "id": "demo_pistol_walk",
  "when": {
    "weaponType": "pistol",
    "weaponDrawn": true
  },
  "overrides": {
    "combat.walk.forward": "M_Relaxed_Walk_Loop_F"
  }
}
```

```powershell
& $tool --addon tools/pack/examples/pistol-walk.json assets/gasp_holstered/holstered.mmdb build/demo_pistol_walk.ozzpack
```

The category follows the primary item even while holstered. Omit `weaponDrawn` to match either state. You can combine the category with `sex`, `spacesuit`, `lowGravity` and `weaponDrawn`. To combine categories, give each its own shortcut block. For an individual exception, put `equippedWeapon` in its own set and give it higher priority. Only its specified slots change. The remaining slots still inherit the applicable category animations.

| Value | Direct Starfield.esm keywords on the base record |
| --- | --- |
| `pistol` | `WeaponTypePistol` |
| `rifle` | `WeaponTypeRifle`, `WeaponTypeAssaultRifle`, `WeaponTypeSniper` |
| `shotgun` | `WeaponTypeShotgun` |
| `heavy` | `WeaponTypeHeavyGun`, `WeaponTypeMinigun` |
| `melee` | `WeaponTypeMelee1H`, `WeaponTypeMelee2H` |

Mod-added records work when they use these same keywords directly. Instance changes, folder-only keywords and display labels do not affect the category. Multiple keywords in one category agree. Missing or conflicting categories leave exact record matches, `"any"` and ordinary fallback rules available. Use `"equippedWeapon": "none"` for an empty primary slot.

The game-thread equipment read checks keywords only when a type rule is installed. OSFA v2 encodes a category as `type:<name>` in the existing equipment field. Older v2 loaders reject that selector and skip the pack. Existing manifests and archives need no changes.

### Stops and turns

[StopFacing](../src/Matching/StopFacing.h) snapshots the approach at release. Outside a committed pivot, travel at least 50° off the body's forward axis selects a side or backward brake. Otherwise the predictor uses the last movement input in world space, including the stick or key direction relative to the camera. A remaining steering angle of at least 55° selects a turn, with a half turn from 135°. A steady S release needs no half turn once the body faces along travel.

During a continuous camera pan, Responsive lets travel follow the camera faster than facing. [SmoothMover](../src/Movement/SmoothMover.h) uses time constants of 0.11 s for travel and 0.30 s for facing. A sharp direction change clears both offsets. A curved stride supplies the bank and footwork while the controller sets the turn rate. A straight start gradually gives [body rotation](../src/Animation/PoseWarping.h) to steering between 0.40 and 0.90 seconds of clip time. A turning start reduces its contribution near the requested facing so the fading clip cannot keep pulling the body around.

For a grounded, full-body camera turn, each clip applies its stride correction to `C_Hips`. This keeps the legs aligned with travel while the spine follows the body. Releasing movement keeps the correction on the hips through braking. If the pan has ended, the body eases toward the last travel heading. Moving the camera again during recovery leaves that target fixed. The [matching replay](../tests/MatchingTest.cpp) measures the blended COM after orientation warping and foot placement.

Responsive matches moving turns using the position of one foot relative to the other and the velocity of each foot. The search index measures the spread of each channel across the eligible turn frames for crouch, walk, jog and sprint separately. Both feet share the same velocity scale. This makes stance and lead leg matter even when both feet are offset from the root.

The default turn blend uses the quadratic ease-in and ease-out measured in the 60 Hz Mover traces. The upper and lower body blend over 300 ms. A sprint or a faster-than-jog approach to a half turn uses 250 ms so the incoming foot can take weight. Jogging starts to steer the root sooner, while the legs finish the full blend.

Responsive recognizes a sustained sharp walk or jog cut after 32 ms. A walking loop holds its heading through that interval so the body can rotate with the planted turn. During a rapid camera sweep, it looks 75 ms ahead before starting a quarter turn. If the sweep will reach the reversal range, it skips the intermediate cut. Once a pivot starts, the character can keep turning toward the target even after the velocity changes direction. Releasing the keys or steering back can still interrupt it.

Releasing a walking quarter turn with less than 65° left lets the planted step finish with a forward brake. A sharp cut out of a brake can enter a turn immediately.

On a fresh reversal near 180°, the controller preserves ongoing rotation or takes the shorter arc. Within 0.005 radians of a tie from straight travel, the dominant camera-relative input decides the side. Backward and left inputs turn left. Forward and right inputs turn right. The matcher uses that direction even below the walking pivot threshold.

Responsive ramps up braking on head-on reversals over 160 ms at sprint speed and 120 ms in the other gaits. From steady travel it targets zero forward speed after 417 ms at a sprint, 300 ms at a jog, 267 ms at a walk and 220 ms when crouched. Trajectory prediction shares that clock. When opposite input interrupts a sprint stop, the remaining approach speed shortens the braking stride.

In a walking reversal, the controller can turn the capsule independently of the clip. Responsive reduces the clip's contribution if less than 135° of rotation remains at the plant. This keeps an early turn on one foot from finishing before the corresponding step on the other foot.

Jogging reversals start up to 300 ms before the plant and use 98–105% of the configured turn rate. At entry, [TurnPhaseMatcher](../src/Matching/TurnPhaseMatcher.h) samples the rotation left 100 ms after the plant. If more than 90° remains, it increases steering toward the requested heading so that either lead foot can reach roughly halfway by push-off. This leaves the clip's step timing intact.

For a head-on sprint reversal with a steady camera, the leading foot and the contacts at the plant guide the choice of turn. Some clips still have over 135° left to turn at the plant. In these clips the visible body follows the recorded rotation through push-off while the capsule can already face the other way. The blend keeps that choice through the fade. A camera sweep uses more steering and can substitute the outside foot to prevent crossover. The visible body's angular acceleration is limited to about 60 rad/s² during steering.

When you release a Responsive sprint reversal, [BrakeSpring](../src/Movement/BrakeSpring.h) continues the hard braking of the approach or lets the new stride carry momentum after push-off. The mover and predictor use the same brake. [MotionMatcher](../src/Matching/MotionMatcher.h) chooses a braking step from the remaining travel and the position of both feet. Near the plant it can finish in place. After push-off it can enter a running brake late enough to avoid repeating the approach, while preserving the turn in the clip.

[StopFacing](../src/Matching/StopFacing.h) keeps the turn side and the signed approach speed from key release. During a sprint the body can begin turning well before the plant or wait until after it. The braking foot and the outgoing turn determine how much rotation carries across the blend. At normal speed the new step plays at its recorded rate. The free boot keeps clearance until the brake takes weight.

Responsive targets 1.69 m/s in a normal crouch and favors a turn that starts rotating before the plant. The holstered bank lacks a dedicated crouch turn-to-stop. Releasing a crouch reversal lets the planted clip finish at its authored rate. The movement controller brakes independently and keeps the last requested heading while the turn finishes. New input, a change of stance or loss of movement control cancels the heading correction.

On release, the last held pose determines the brake. The capsule continues turning for the first movement step while the matcher selects the stop. The body limits its angular acceleration during the handoff. On level ground, walking reversals with up to 5 cm of predicted travel can finish in place. A jog can finish in place with up to 12 cm of travel during the first 100 ms of clip time from the plant. Outside that window the moving brake carries some of the incoming rotation. For the first 150 ms after a pivot, a straight release with a steady camera can finish the last few degrees without adding the turn's momentum a second time.

During a 90° walking cut the body can trail the capsule through the braking step. A jogging cut on flat ground keeps foot support during push-off. If both feet are airborne at the usual handoff to a straight jog, the matcher can wait up to eight clip frames for contact. A new cut or release can still interrupt. In the 2.30–3.60 m/s walk and jog overlap, a reversal with at least 160° left keeps the running brake when the approach was a jog and there is room to brake.

The matcher chooses the foot and entry frame within that family. [StopRotation](../src/Matching/StopFacing.h) scales the remaining authored yaw to the release target using the pose cursor. The movement filter and final movement commit use the same bounded absolute heading. If the arbiter has already converted travel to local coordinates, the commit adjusts those coordinates to preserve world travel. [Foot locking](../src/Animation/StopFootLock.h) follows successive ground contacts until the pivot settles. A new movement input interrupts the stop.

For a straight holstered walk on level ground, [FootLockIK](../src/Animation/FootLockIK.h) tracks the low, slow leading ankle before release. The matcher carries that support through the input debounce and searches the heel strike in the matching stop. If Responsive receives a release during swing, it can also acquire the braking heel as it lands. The trailing foot advances, then the braking foot returns to its relaxed stance. The contact curves set the lift and landing frames. The return eases at both ends to limit peak foot speed on long steps.

Straight walk stops and Responsive jog stops keep the return step and enter relaxed idle at frame 7 with about 0.70 seconds left in the stop. At normal speed, walks play the original timing throughout. Jog braking follows the capsule until the clip reaches zero speed, then returns to the source rate. Snappy retains its shorter upright jog brake.

Renewed forward input can go directly from the stop to frame zero of a start. During a walk recovery the matcher checks which foot will stay down in each start. The outgoing pose carries its momentum into the next clip with a 120 ms velocity half-life. A straight restart during a gathered walk or a Responsive jog recovery uses the last solved stance. Each ankle keeps its world position until lift and gives up its correction as it advances. A turn, jump, change of terrain or cancelled start fades the remaining correction over 0.30 seconds.

Responsive uses the same [braking spring](../src/Movement/BrakeSpring.h) and straight launch settings for capsule movement and trajectory prediction. After release, the target is 5% of the approach speed in about 315 ms for a walk or 505 ms for a jog. Above jogging speed the spring blends toward a longer sprint brake. A level sprint release from about 6 m/s carries roughly 2.3 m at default settings. A crouched release from 1.69 m/s carries about 0.32 m. The longer first-step acceleration ramp applies to straight walking and jogging. A low-speed walk reversal uses walking acceleration to brake before pushing off. Directional stop and pivot timing uses the [UE5 Mover comparison](VALIDATION.md#directional-stops-after-the-foot-contact-adjustment).

### Walls and low obstacles

The [wall response](../src/Animation/WallResponse.h) runs on the advancing player pose in upright, grounded, holstered 360° movement. It uses the existing terrain ray and controller contact reader. The waist ray follows camera-relative intent and looks 0.95–1.60 m ahead depending on closing speed. It refreshes after 40 ms or a direction change of about 20°. A miss can trigger a second ray at 0.50 m above the feet after 80 ms of stalled travel. Vertical progress suppresses that second ray on steps.

A nearby steep face reduces forward lean. The upper spine bends away from the surface and each shoulder can retract a swinging wrist independently. At sprint speed the spine correction increases briefly to counter the incoming lean. A low barrier gets a smaller brace with no wrist correction.

The matcher removes inward motion only near the capsule after aligned controller contact or at least 50 ms of low inward progress. Contact survives rig buffer changes on the same player model to prevent a fresh running start during a hold. Replacing the model clears contact. A slide keeps its tangent. If travel also stalls along the wall for 100 ms, the feet can settle in a corner. Changing direction can resume the slide immediately.

Only the matching copy of input and velocity changes. A wall stop cannot drive the physical mover. The layer yields during interactions, jumps, landings, traversal and external movement or upper-body control. It leaves the camera alone. Check [wall captures](WORKBENCH.md#live-tests) and the [manual cases](COMPATIBILITY.md#manual-test-cases) together.

### Choose a build

[The build script](../xmake.lua) uses `XSE_SF_MODS_PATH` for deployment. Point it at the MO2 `mods` directory if you want automatic installation.

The root file defines the development and release DLLs. Edit [plugin settings](../xmake/plugin.lua) for compiler and install rules shared by all five DLL variants, [assets](../xmake/assets.lua) for generated headers and loose development files, and [packaging](../packaging/xmake.lua) for the release file list and ZIP.

| Command | Result |
| --- | --- |
| `xmake` | Development DLL, symbols, INI and loose assets. Deploys to `OSF Locomotion` when a mod path is configured. |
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

### Runtime bindings and hook order

The 1.16.244.0 build uses CommonLibSF `befd1b3` and commonlib-shared `42aa243`. Recheck the following when either pin or the game changes.

- The [startup handlers](../src/main.cpp) require the verified 1.16.244.0 gameplay layout and loaded motion data before installing hooks. Input and compose stay in pass-through mode until the movement hooks succeed. A failed movement install disables the enabled sites in reverse order. The Character Bus waits for gameplay readiness before calling physics and audio.
- Run the [offline hook check](WORKBENCH.md#offline-hook-check) after changing a binding, the runtime or either dependency. It checks the clean image and Address Library. Startup uses the named vtable IDs directly. The camera's untyped state slots still need a live type and state ID check before field access.
- [EngineBindings.h](../src/State/EngineBindings.h) uses the loaded v5 address table for optional capabilities. The pinned required-ID lookup can terminate on a missing entry. A missing native sneak query falls back to graph flags. The equipped weapon getter requires the verified Steam build, a mapped function and the game queue.
- The 17 direct calls and 11 virtual slots use `REL::THook` and `REL::THookVFT`. Function-local hooks capture their predecessors after runtime and compose-owner selection. Direct and indirect branches retain their own destinations. The [movement installer](../src/State/HookInstall.h) checks trampoline capacity before enabling the group.
- [Graph notifications](../src/Audio/FootstepAudioBridge.cpp) use the concrete function entry to preserve GravDashMomentumFix's holder vtable check. [Screen-space movement](../src/Movement/DirectionalController.cpp) intercepts all callers of the actor query. Each optional `REL::TEntryHook` installs independently during startup. If one fails, audio can still use sink events or movement can run without lowered-weapon free rotation.
- `REL::InstallEntryHooks` follows existing direct and indirect jumps first. Otherwise CommonLib compares the instructions with the [verified entry descriptions](../src/State/EntryPoints.h) before copying them to a gateway. An unknown sequence leaves the entry untouched. The offline check compares both descriptions with the clean executable.
- On Steam 1.16.244, `ThirdPersonState` offsets `+0x22C` and `+0x230` hold target and current yaw in radians. The pin exposes them as `targetYaw` and `currentYaw`. [Movement](../src/Movement/DirectionalController.cpp) reads the current heading after the engine has applied free rotation. Adding the orbit angle again would double it. The camera-root view can differ slightly. Keep zoom on `+0x224` and `+0x228`. See the `camera.state_machine` module in OSF RE and the [recovery trace](WORKBENCH.md#release-review-captures).

## Before packaging

1. Run the [offline tests](WORKBENCH.md#offline-tests). Use the [profiling guide](PROFILING.md) for timing changes. The player update target is under 0.30 ms per frame.
2. Run `xmake release`. Check that the ZIP contains only the DLL, release INI, Settings schema and one animation pack under `SFSE/`. Keep the README and license notices separate from the install ZIP.
3. Test the staged release with [the movement workbench](WORKBENCH.md#live-tests). Use `-SkipBuild` to preserve the exact stage you just built. Compare the run's DLL and pack hashes with the files in the ZIP.
4. Check the [manual cases](COMPATIBILITY.md) affected by the change. See the [1.0.0 test results](VALIDATION.md) for measured behavior and remaining limitations.
