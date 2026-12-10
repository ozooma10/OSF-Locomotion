# Starfield Locomotion Overhaul — Architecture & Implementation Plan

**Goal:** Build a Starfield-native third-person locomotion mod (1.16.244+, SFSE) that delivers grounded, weightful, AAA-grade movement—convincing starts, arcs, leans, 180° pivots, and planted stops—while keeping quick taps, weapon draws, boosts, interactions, and first-person switches immediately responsive.

---

## 1. Core Architectural Shift (Why We Replaced the Old Plan)

The previous prototype tried to splice two isolated third-party stop/pivot clips on top of Starfield's vanilla jog and unchanged vanilla physics via `OSF Animation`'s scene runtime. That approach fails on three structural fronts:

1. **Cross-library seams:** Transitioning out of vanilla jog into a GASP stop introduces mismatched stride width, torso posture, and desynced vanilla footstep audio.
2. **Capsule-vs-clip mismatch:** Stamping a pose-matched clip over an uncoupled vanilla deceleration/turn curve still produces mid-plant foot sliding.
3. **Scene-runtime latency & ownership conflicts:** Routing locomotion through `OSF Animation`'s `SceneRuntime` / `FrameMaintenance` / `PlaybackAdmission` adds 1–2 frames of startup delay, lacks start-frame selection and fast blend-out, and blocks real OSF scenes from playing on the player.

### The New Design Principle

Build a **standalone SFSE locomotion plugin** modeled directly on Epic's Game Animation Sample (GASP) and Skyrim's Motion Matching Locomotion (MML), adapted to Starfield's native engine seams:

- **One coherent mocap database** for all grounded states (idle, starts, walk/jog/run loops, curves, 180° pivots, stops)—no vanilla-to-GASP seam inside grounded movement.
- **Continuous motion matching + inertialization** running synchronously inside `BGSModelNode::Update` (0-frame pipeline lag, arbitrary entry frame, pop-free transitions without slow crossfades).
- **Controller-driven capsule + physics-curve alignment + foot-lock IK**—Starfield's Havok character controller retains all collision, slopes, stairs, and instant responsiveness, while our movement layer shapes acceleration, 360° facing, and reversal braking to match the animation database, and 2-bone leg IK locks planted feet to eliminate residual drift.
- **Zero hard dependency on `OSF Animation`:** Optionally queries [OSFSceneAPI.h](file:///C:/Modding/Starfield/OSF%20Animation/src/API/OSFSceneAPI.h) (`GetModuleHandleW`) to yield immediately whenever an OSF Animation scene takes control of the player.

---

## 2. System Architecture

```mermaid
flowchart LR
    subgraph Offline["Offline Asset Pipeline"]
        SRC["Retargeted Clips (GASP / Custom GLB)"] --> PRE["Preprocessor CLI"]
        PRE --> OZZ["ozz Runtime Clips"]
        PRE --> MMDB["Motion Database (.mmdb: Pose + Trajectory + Foot Contacts)"]
    end

    subgraph Runtime["Standalone SFSE Plugin (1.16.244)"]
        INP["Input & Context Reader (UI::PerformInputProcessing + ControlMap + Camera Yaw)"]
        MOV["Movement Shaper (360 Facing + Accel/Brake Curves + Trajectory Predictor)"]
        GATE["State & Yield Gate (Combat / Boost / Interact / 1P / Zero-G / OSF Yield)"]
        MM["Motion Matcher (Feature Search + Inertializer)"]
        POSE["Pose Driver in BGSModelNode::Update (ozz Sample + Inertialize + Stride Warp + 2-Bone Foot-Lock IK + Bone Mask)"]
        AUD["Footstep & Event Bridge (Contact Marks / Vanilla Step Suppression)"]

        INP --> MOV
        MOV --> MM
        GATE --> POSE
        MMDB --> MM
        OZZ --> POSE
        MM --> POSE
        POSE --> AUD
    end

    ENG["Starfield Engine (Havok Capsule + Native AnimGraph + Rig Buffers)"]
    MOV <--> ENG
    POSE <--> ENG
```

### Subsystem Breakdown & Local Starfield Grounding

| Subsystem | Role | Proven 1.16.244 Seams to Reuse | What Needs New RE / Engineering |
|---|---|---|---|
| **1. Offline Preprocessor** | Converts retargeted Starfield-rig GLBs into `ozz` animations + a compact `.mmdb` feature table (per-frame actor-space L/R foot pos & vel, hip vel, past/future root trajectory, facing delta, and foot-contact lock windows). Strips root translation **and root yaw** into trajectory metadata rather than leaving root yaw on `HumanExportRoot`. | `fastgltf` + `ozz` import pattern from [GLTFImport.cpp](file:///C:/Modding/Starfield/OSF%20Animation/src/Serialization/GLTFImport.cpp) and rig mapping in [Tools/glb2af](file:///C:/Modding/Starfield/Tools/glb2af/README.md). | Offline feature/trajectory/contact extractor (pure C++ or Python, engine-free, unit-tested offline). |
| **2. Input, State & Yield Gate** | Reads raw WASD/left-stick, resolves camera-relative world intent, and decides per frame whether locomotion owns full-body, lower-body only, or yields to vanilla. | `UI::PerformInputProcessing` ([InputService.cpp](file:///C:/Modding/Starfield/OSF%20Animation/src/Input/InputService.cpp#L97-L110)), `ControlMap` live bindings & active contexts (`MainGameplay`, `ZeroG`, `ShipHUD`, `Vehicle`, [platform.control_map.json](file:///C:/Modding/Starfield/OSF%20RE/tools/ghidra/context_repo/modules/platform.control_map.json#L15)), `ThirdPersonState` yaw `+0x230` ([CameraService.cpp](file:///C:/Modding/Starfield/OSF%20Animation/src/Camera/CameraService.cpp#L80)), weapon drawn state `actor+0xFC` ([gameplay.remote_player_puppets.json](file:///C:/Modding/Starfield/OSF%20RE/tools/ghidra/context_repo/modules/gameplay.remote_player_puppets.json#L61)), `ID 101974` actions (`Equip`/`Jump`/`JumpBoost`, [engine.animation_graphs.json](file:///C:/Modding/Starfield/OSF%20RE/tools/ghidra/context_repo/modules/engine.animation_graphs.json#L126)), `OSFSceneAPI::IsPlaying(player)`. | **Focused RE pass (Phase 0):** Confirm interaction/activate state detection, exact grounded/airborne predicate (do **not** use `Actor::IsJumping()`—it is `REL::ID{0}` in [IDs.h](file:///C:/Modding/Starfield/OSF%20RE/lib/commonlibsf/include/RE/IDs.h#L24)), and 1P skeleton teardown edge cases. |
| **3. Movement Shaper & Trajectory Predictor** | Maintains a rolling ring buffer of past capsule positions/headings (`BSFadeNode+0xB0`, [gameplay.actor_animation_driven.json](file:///C:/Modding/Starfield/OSF%20RE/tools/ghidra/context_repo/modules/gameplay.actor_animation_driven.json#L28)) and simulates the future 0.2s / 0.4s / 0.6s trajectory from live input. Optionally shapes 360° facing, acceleration, and sharp-reversal braking so physics matches the mocap curves. | Proven capsule world position (`BSFadeNode+0xB0`), `TESObjectREFR::data.angle.z`, and Stride's proven design reference ([DyMC.ini](file:///C:/Modding/Starfield/MO2/mods/Stride%20-%20Dynamic%20Movement%20and%20Camera/SFSE/Plugins/DyMC.ini#L17-L53)). | **Focused RE pass (Phase 0/3):** Map Starfield's player movement-controls filter (`IMovementPlayerControlsFilter`, currently unmapped in [IMovementPlayerControlsFilter.h](file:///C:/Modding/Starfield/OSF%20RE/lib/commonlibsf/include/RE/I/IMovementPlayerControlsFilter.h)) and heading spring write point. |
| **4. Motion Matcher & Inertializer** | Every frame (or at 10–15 Hz + immediately on large trajectory delta), scores candidate frames in `.mmdb` on pose + trajectory cost, applies a small continuation bias to prevent thrashing, and switches instantaneously via **cubic/damped-spring inertialization** (zero multi-clip blend cost, frame-0 response). | Pure engine-free C++ (100% unit-testable offline with synthetic trajectories). | Build clean inertializer + k-d / flat SIMD search (~20–40 clips = ~3,000–6,000 frames; flat linear SIMD scan takes <0.05 ms/frame—no complex index structure needed). |
| **5. Synchronous Pose Driver & Foot-Lock IK** | Hooks `BGSModelNode::Update` (vtable ID `400534`, slot 2). Reads current engine `rig->local` (preserving `C_Head`/eyes/face/upper-body when masked), evaluates `ozz` at the matched frame, applies inertialization offset, applies **play-rate/stride warping** + **world-space 2-bone foot-lock IK**, and writes `rig->local->data` once before Starfield composes `rig->world`. | Exact `BGSModelNode` layout ([BGSModelNode.h](file:///C:/Modding/Starfield/OSF%20RE/lib/commonlibsf/include/RE/B/BGSModelNode.h)), engine-base capture ([LiveBasePose.h](file:///C:/Modding/Starfield/OSF%20Animation/src/Animation/LiveBasePose.h)), quaternion blending ([PoseMath.h](file:///C:/Modding/Starfield/OSF%20Animation/src/Animation/PoseMath.h)), 2-bone leg IK ([FootPlant.h](file:///C:/Modding/Starfield/OSF%20Animation/src/Animation/FootPlant.h)), and ancestor FK ([GraphContact.cpp](file:///C:/Modding/Starfield/OSF%20Animation/src/Animation/GraphContact.cpp#L94-L116)). | Verify `BGSFootIkImplementation` (`graph+0x2B8`) interaction (whether native terrain IK runs before or after `rig->local` commit) and verify hook ordering with Stride's pose hook if co-installed. |
| **6. Footstep Audio Bridge** | Prevents double/out-of-sync footsteps when the motion-matched clip's step timing differs from Starfield's hidden locomotion graph. | `PlayerCharacter` graph-event sink (`vtable RVA 4CBC3D0`, [engine.animation_graphs.json](file:///C:/Modding/Starfield/OSF%20RE/tools/ghidra/context_repo/modules/engine.animation_graphs.json#L48)). | **Focused RE pass (Phase 2):** Confirm whether filtering `FootLeft`/`FootRight` (or equivalent step events) on the player while locomotion-owned cleanly silences vanilla steps, and trigger material-aware steps on `.mmdb` foot-contact edges. |

---

## 3. Phased Implementation Plan

Every phase has an explicit **playable deliverable**, **automated telemetry metrics**, and a **go/no-go gate** before moving on.

### Phase 0 — Telemetry, Missing RE Seams & Asset Pipeline (Foundation)
**Goal:** Eliminate every engine unknown before writing the matcher.

1. **Read-only Locomotion Telemetry Probe** (minimal SFSE DLL, CSV output per frame):
   - Logs raw WASD/stick, camera yaw, capsule pos/vel (`BSFadeNode+0xB0`), heading (`data.angle.z`), `L_Foot`/`R_Foot` world & actor-space pos/vel (`rig->world` + `rig->local` FK), and Starfield graph variables (`Speed`, `CurrentSpeed`, `Direction`, `DirectionSmoothed`).
   - Captures baseline numbers on **Vanilla** and **Stride** (`[Camera]`/`[Slide]` off): exact walk/jog/sprint speeds (m/s), acceleration/deceleration curves (time & distance), turn rates, and baseline **planted-foot world drift (cm)** on starts, curves, reversals, and stops.
2. **Targeted `OSF RE` Verification** (following `OSF RE/CLAUDE.md` runtime proof rules):
   - Verify exact grounded/airborne check (replacing broken `Actor::IsJumping()`).
   - Verify whether Starfield's `BGSFootIkImplementation` runs *before* `BGSModelNode::Update` (meaning we can read its ground-adjusted foot height offset!) or *after*.
   - Map `IMovementPlayerControlsFilter` (or equivalent player movement request seam) for Phase 3 directional/curve shaping.
3. **Offline Retarget + `.mmdb` Preprocessor:**
   - Retarget a **minimal cohesive holstered GASP subset (~12–18 clips)** to Starfield's human rig:
     - 1 Idle, 2–3 Walk/Jog/Run forward loops, 2–4 Curved jogs (L/R), 2–4 Starts (0°, ±90°, 180°), 2–4 Stops (L/R foot), 2–4 180° Pivots (L/R foot).
   - Verify scale, ground plane (`Z=0`), and basis in-game on a single loop clip in both **clothing** and a **spacesuit** before building the full database.
   - Extract root translation + root yaw into `.mmdb` trajectory samples and auto-tag foot-lock contact windows (foot speed < threshold & height near floor).

**Phase 0 Exit Gate:** Verified baseline telemetry CSV, proven grounded/foot-IK timing on 1.16.244, and 1 retargeted jog loop visibly aligned to Starfield's rig in clothing and spacesuit with zero scale/axis defects.

---

### Phase 1 — Grounded Holstered Continuous Motion Matching (First Playable Vertical Slice)
**Goal:** Prove that continuous motion matching + inertialization feels and looks dramatically better than vanilla for holstered exploration.

- **Scope:** Third-person, player, on foot, normal gravity, weapon holstered.
- **Engine integration:**
  - Direct pre-compose `BGSModelNode::Update` hook (no `SceneRuntime`, no `FrameMaintenance` frame delay).
  - Preloaded `ozz` clips + `.mmdb` loaded once at startup; rig binding cached per `BGSModelNode*` identity.
  - Live trajectory predictor from raw input + camera yaw + measured vanilla accel/decel model.
  - Synchronous pose+trajectory search + **inertialization** (`0.12–0.18s` decay).
  - Preserve `C_Head`, eyes, face, and morph nodes so look-at and facial animations remain alive.
- **Strict Gameplay Handback Rules (built in from Day 1):**
  - Instant fast inertialized release (`0.08–0.12s`) back to live engine pose on **any** of: weapon draw input or `nativeState != 0`, jump/boost action, crouch/sneak (until supported in Phase 4), activate/furniture interaction, 1st-person camera switch, Zero-G/vehicle/ship context, menu/dialogue, or `OSFSceneAPI::IsPlaying(player)`.
  - Save/load teardown via `SaveLoadEvent` / `TESLoadGameEvent`.
- **Verification (Telemetry CSV + Blind Playtest):**
  - Run the corridor + open-plaza circuit (starts, steady jog, gentle S-curves, 180° reversals, stops at hatch, rapid W→S→W taps, draw/boost/1P/activate interrupts).
  - Compare **Vanilla** vs. **Phase 1 Motion Matching** on:
    1. Planted-foot horizontal drift (cm) and peak slip speed (m/s) from `rig->world`,
    2. Entry/transition continuity (joint angular velocity spikes + visual review),
    3. Visual pose response latency (target: **≤1 frame** from input to visible trajectory reaction),
    4. Interrupt visual cleanliness (draw, boost, activate, 1P, save reload).

**Phase 1 Exit Gate:** Continuous motion matching clearly beats vanilla in blind visual review and direct-play feel across starts, curves, and stops with ≤1-frame latency and zero broken interrupts. *(If foot sliding persists purely from capsule-vs-clip speed differences, proceed to Phase 2; if the matching itself feels sluggish or visually jarring despite clean retargeting, stop and diagnose before adding complexity.)*

---

### Phase 2 — Grounding Polish: Foot-Lock IK, Stride/Speed Warping & Footstep Audio
**Goal:** Eliminate residual foot sliding and make uneven ground, slopes, and audio feel truly native.

1. **Speed & Stride Warping:** Scale clip playback speed smoothly within `[0.80, 1.25]` (and adjust hip/stride reach) to match actual capsule horizontal speed (`BSFadeNode+0xB0` delta) against the clip's authored `.mmdb` root speed.
2. **World-Space 2-Bone Foot-Lock IK:**
   - When `.mmdb` marks a foot as planted, pin its target ankle position in world space (captured on contact frame, damped-released on lift-off, clamped by leg reach & max-drift safety radius) and solve thigh/calf/foot using the proven [FootPlant.h](file:///C:/Modding/Starfield/OSF%20Animation/src/Animation/FootPlant.h#L76-L105) two-link solver.
   - Preserve terrain height delta from the engine's evaluated `rig->local` feet (so stairs and ship ramps plant naturally without floating/clipping).
3. **Procedural Lean / Banking:** Add subtle velocity-acceleration torso/pelvis lean on curved runs and stops so movement conveys physical mass.
4. **Footstep Audio Sync:** Suppress vanilla locomotion footstep events while motion matching owns the legs and emit Starfield's native footstep sound/event on `.mmdb` foot-contact edges (preserving surface-material audio).

**Phase 2 Exit Gate:** Median planted-foot drift drops to **<2–3 cm** across stops, starts, and turns on flat floors and ramps, with synchronized single footsteps and no knee snapping.

---

### Phase 3 — Directional Movement & Matched Physics Curves
**Goal:** Align Starfield's character movement physics with modern third-person locomotion so 180° pivots and 360° exploration work seamlessly out of the box.

1. **Built-in 360° Directional Exploration:** Hook Starfield's player movement controls filter (mapped in Phase 0) so holstered exploration faces movement direction smoothly relative to the camera (no forced backpedaling), while reverting smoothly to camera-facing strafe when aiming/combat engages.
2. **Matched Acceleration & Reversal Braking:** Shape capsule acceleration, deceleration, and sharp-reversal braking (>135° at jog/run speed) to match the `.mmdb` pivot/stop trajectories—so 180° pivots plant hard and explode out in the opposite direction without sluggishness or ice-skating.
3. **Coexistence With Stride (`DyMC.dll`):** Detect Stride at startup. If Stride's `[TDM]` is active, either disable our movement-shaper layer (letting Stride own facing/braking while our matcher adapts its trajectory predictor to Stride's actual velocity) or surface a clear `OSF Settings` / HUD compatibility warning.

**Phase 3 Exit Gate:** Full 360° exploration + sharp 180° pivots look and feel cohesive on both keyboard and analog gamepad (including gentle stick walks, fast zig-zags, and tight corridor turns) with zero responsiveness penalty.

---

### Phase 4 — Full Gameplay Coverage & Ship Readiness
**Goal:** Turn the holstered movement engine into a complete, everyday-playable Starfield mod.

1. **Combat / Weapon-Drawn Integration:**
   - Option A (fast, safe): Instant inertialized handback on weapon draw; re-engage motion matching once weapon lowers (`iSyncRelaxedReadyAlert == 0` or holstered).
   - Option B (premium): **Lower-body motion matching** (`lowerBody` bone mask + feathered spine) underneath Starfield's upper-body weapon aim/reload/fire animations for strafing combat locomotion (requires strafe clips in `.mmdb`).
2. **Expanded Locomotion States:** Walk/jog/sprint parity, sneak/crouch locomotion (or clean instant handback), jump takeoff/landing transitions, low-G / high-G gravity scaling, and spacesuit/backpack clearance verification.
3. **Configuration & Diagnostics:** Expose clean user toggles (enable/disable, 360° directional toggle, foot-lock IK strength, inertialization speed, Stride interop mode, CSV diagnostics toggle) via [OSF Settings](file:///C:/Modding/Starfield/OSF%20Settings) + INI fallback.
4. **Stability & Packaging:** Save-load stress tests, cell transitions, ship boarding/piloting, dialogue, photo mode, `OSF Animation` scene handoff/resume, and profiling (`<0.3 ms/frame` total budget on player).

---

## 4. Proposed Repo Layout (`C:\Modding\Starfield\OSF Locomotion\`)

Standalone `xmake` project matching the workspace toolchain (`commonlibsf`, `ozz-animation`, `fastgltf`, `nlohmann_json`, `spdlog`), deploying to `MO2/mods/OSF Locomotion` via `XSE_SF_MODS_PATH`, with zero build-time link dependency on `OSF Animation`:

```text
OSF Locomotion/
├── xmake.lua                   # SFSE plugin target + engine-free native test suites + offline mmdb_build CLI
├── AGENTS.md                   # Repo build/test/RE rules
├── docs/
│   └── PLAN.md                 # Canonical living copy of this architecture & phase log
├── src/
│   ├── main.cpp                # SFSE entry, hook install, SaveLoadEvent teardown, Stride conflict check
│   ├── Input/                  # UI::PerformInputProcessing hook + ControlMap binding reader + camera yaw
│   ├── Movement/               # Built-in 360° directional facing, accel/brake shaper, trajectory ring buffer & predictor
│   ├── Matching/               # Engine-free .mmdb loader, flat-SIMD pose+trajectory search, cubic/spring inertializer
│   ├── Animation/              # Direct BGSModelNode::Update hook, ozz sampler, LiveBasePose, stride warp, 2-bone FootPlant IK
│   ├── State/                  # Gameplay yield gate (weapon/boost/interact/1P/ZeroG/vehicle/menu/OSFSceneAPI yield)
│   ├── Audio/                  # Footstep contact-event bridge (Phase 2)
│   └── Telemetry/              # Per-frame CSV recorder (rig->world foot drift, latency, capsule curves)
├── tools/
│   ├── retarget_gasp/          # Epic GASP -> Starfield human rig retargeting & basis validation scripts
│   └── mmdb_build/             # Offline GLB -> ozz + .mmdb feature/trajectory/foot-contact extractor
├── tests/                      # Engine-free C++ unit tests (inertializer, feature search, trajectory sim, 2-bone IK)
└── dist/
    └── SFSE/Plugins/OSF/Settings/schemas/  # Optional OSF Settings schema (Phase 4)
```

---

## 5. Recommended First Implementation Milestone (Start Here)

Start with **Phase 0 + a lean Phase 1 vertical slice** inside `C:\Modding\Starfield\OSF Locomotion\`:

1. **Step 1 — Scaffold & Phase 0 Telemetry Probe:**
   - Initialize `OSF Locomotion/` (`xmake.lua`, `src/Telemetry/`, `src/Input/`, minimal `BGSModelNode::Update` read-only observer) and deploy to `MO2/mods/OSF Locomotion`.
   - Record Vanilla + Stride (`[Camera]`/`[Slide]` off) CSV baselines on a ship corridor and open plaza (giving exact speed/accel/decel curves and baseline foot-drift cm).
2. **Step 2 — Targeted `OSF RE` Verification:**
   - Verify the three missing 1.16.244 seams in `OSF RE`: grounded/airborne predicate, `BGSFootIk` execution order vs. `BGSModelNode::Update`, and `IMovementPlayerControlsFilter` (for our built-in 360° directional movement & reversal braking).
3. **Step 3 — GASP Clip Retarget + `.mmdb` Preprocessor:**
   - Retarget **~12–18 coherent Epic GASP holstered clips** (idle, walk/jog loops, curves, starts, stops, pivots) to Starfield's human rig, stripping root translation and root yaw into `.mmdb` trajectory metadata.
   - Verify 1 retargeted jog loop in-game in clothing and a spacesuit before building the full database.
4. **Step 4 — Phase 1 Vertical Slice:**
   - Wire the offline `.mmdb` + runtime **flat-SIMD matcher + inertializer + direct `BGSModelNode::Update` pose driver** with instant handback on draw/boost/activate/1P/OSF-scene.
   - Run automated `rig->world` foot-drift comparison + blind playtest against Vanilla (and Stride).

### What You Should Expect to See and Feel In-Game When Milestone 1 Succeeds
- **Cohesive, weightful flow:** Starting from idle, curving around corridor corners, and stopping at a hatch reads as one continuous physical body—no abrupt switches between stiff vanilla walk cycles and canned transitions.
- **Immediate, pop-free reactivity:** Tapping `W`, reversing direction, or canceling a stop mid-plant responds on the **same or next frame (≤17 ms)** with smooth inertialized transitions and zero "stuck in animation" lag.
- **Grounded stops (and clear diagnostic signal):** Boots plant cleanly near the floor seam at any release phase of the stride; if any 3–6 cm residual slip remains, the CSV immediately tells us whether it is a capsule-speed mismatch (solved cleanly in Phase 2 by stride warping + 2-bone foot-lock IK).
- **Invisible gameplay handback:** Drawing a weapon, triggering a boost pack, activating a hatch, switching to first person, or starting an OSF Animation scene takes over immediately without fighting controls, stranding poses, or breaking saves.

---

## 6. Locked Decisions

1. **Repo & dependency boundary:** New standalone repo at `C:\Modding\Starfield\OSF Locomotion\`. Zero hard dependency on `OSF Animation` or `OSF Settings`; optional runtime queries via [OSFSceneAPI.h](file:///C:/Modding/Starfield/OSF%20Animation/src/API/OSFSceneAPI.h) (to yield cleanly during OSF scenes) and `OSFSettings.dll` (`osf.locomotion` schema, INI fallback when absent).
2. **Directional movement & independent subsystem ownership:** `OSF Locomotion` owns its built-in 360° directional facing and `SmoothMover` physics with independent toggles for **Motion Matching**, **360° Directional Movement** (plain `On` / `Off`, no Stride `DyMC.dll` detection — `Off` routes camera-facing holstered play into full-body 8-way `M_Neutral` strafe), **Lowered-Weapon 360°**, **Combat Lower-Body**, **Contextual NPC Gaze**, and signed **Arm Carriage** (`-6°..+6°` with anti-clip floor + automatic spacesuit stacking). Third-person camera follow/framing/FOV manipulation is intentionally out of scope (removed so dedicated camera mods own framing cleanly).
3. **Out-of-the-box feel presets (`Responsive` default):** Ships three curated presets (`Snappy` ~0.29 m jog stops, `Responsive` [default] ~0.59 m jog stops with 45 ms stop debounce and 15 ms start tap debounce, and `Weighted` [`Smooth`] ~0.92 m full UE 5.8 GASP settle) selectable via INI, OSF Settings, or optional `PresetToggleKey`.
4. **Dynamic Starfield speed scaling & C0-continuous analog walk curve:** Holstered `SmoothMover` scales dynamically with Starfield's live `SpeedMult` ActorValue (Amp, perks, debuffs, movement locks, over-encumbrance cap) while normalizing `MotionMatcher` gait buckets to mocap space so buffed jog stays in Run animations. Gamepad left-stick uses a strictly C0-continuous monotonic speed curve (`0.08–0.65` walk ramp `0.35×–1.0×`, `0.65–1.00` walk→jog ramp, hysteresis on gait choice only) and an INI-configurable NPC-match walking pace (`WalkSpeedMps`, `1.70 m/s` default; not exposed in OSF Settings).
5. **Weapon-state policy:** Holstered = 360° full-body exploration (or 8-way camera-facing strafe when `DirectionalMovement = false`); weapon drawn & lowered (`isWeaponLowered == true`, `LoweredWeapon360 = true` and `DirectionalMovement = true`) = free-360° lower-body exploration (`holsteredBank` legs + 4-bone waist bridge under Starfield's relaxed/lowered weapon upper body, enabled via verified `Actor::IsUsingScreenSpaceMovement` ID `100943` hook) with 0-frame snap-out and crosshair catch-up straight into aim-facing 8-way combat strafe (`combatBank` lower-body under native aiming/recoil) the instant the player aims, raises, fires, melees, reloads, throws, or enters cover/slide (with independent toggles `LoweredWeapon360` and `CombatLocomotion`).
6. **Input, boundary handoffs, fail-to-vanilla safety & diagnostics:** Live `ControlMap` `MainGameplay` binding resolution across keyboard, mouse, and gamepad (separating gamepad Jump `Y` vs Activate `A`), configurable/unbindable toggle & telemetry hotkeys (`LocomotionToggleKey`, `TelemetryRecordKey`, `TelemetryMarkerKey`), Hand Scanner (`MonocleMenu` / `kMonocle`) camera-lag suppression, 200 ms hysteresis-guarded handoffs for bleedout, stagger, paired animations (`bPairedLead`), cover entry/exit, furniture exit, combat slide, and `AnimObjActive`, strict core-skeleton rig validation + one-time HUD warning on missing database / incompatible rig / version mismatch, and ownership/yield-reason CSV diagnostic columns.
7. **Animation source:** Use **Epic's Game Animation Sample (GASP)** clips throughout development and validation; asset licensing / redistribution strategy will be resolved separately before public release.
