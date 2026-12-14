# OSF Locomotion

Native third-person motion-matched locomotion, analytical Foot-Lock IK, and built-in 360° directional movement for **Starfield 1.16.244.0** (SFSE).

## Features

- **Continuous Motion Matching + Dead-Blending Inertialization:** Synchronous pre-compose pose driver running inside `BGSModelNode::Update` with zero pipeline lag, SSE2 AoSoA feature search, SIMD BlendStack crossfades, distance-matched stops, and pop-free transitions.
- **Built-In 360° Directional Movement:** Smooth camera-relative exploration with three curated feel presets (`Snappy`, `Responsive` [default], and `Weighted`), dynamic Starfield `SpeedMult` scaling, C0-continuous gamepad analog walk ramp, and live `ControlMap` binding resolution.
- **Holstered, Weapon-Lowered & Combat Coverage:**
  - Full-body 360° holstered exploration (or 8-way camera-facing strafe when 360° movement is turned off).
  - Optional free-360° exploration while carrying a lowered/relaxed weapon, snapping cleanly into 8-way combat lower-body strafe the instant you aim, raise, fire, melee, or reload (preserving vanilla upper-body aiming and recoil via a 4-bone waist bridge).
- **Grounding & Body Language:** World-space 2-bone Foot-Lock IK backed by Starfield's native `CastFootIKRay`, stride/orientation warping, slope posture adaptation, toe articulation, pelvis landing dynamics, additive 2D AimOffset & banking leans, subtle contextual NPC gaze, adjustable arm spread (`ArmCarriageDeg`) with automatic spacesuit clearance, and material-aware native footstep audio sync.
- **Clean Gameplay Handoffs:** Automatically yields to first-person, blocking menus, sitting/furniture exits, paired animations, stagger/bleedout, cover, combat slides, ladders, swimming, Zero-G, boostpack/jetpacks, Starborn power casts, `AnimObjActive` props, `OSF Animation` scenes (via optional `OSFSceneAPI`), and external Character Bus leases. Gameplay hooks stay inactive if the required database, layout checks, or hook installation fail. Incomplete skeletons fall back to vanilla and retry automatically. Builds other than 1.16.244.0 log a warning and rely on Address Library resolution and runtime checks. Compatibility with those builds is unverified.
- **Character Bus C-ABI v1.1:** Single-header zero-dependency interop API ([include/OSF/LocomotionAPI.h](include/OSF/LocomotionAPI.h)) for companion traversal/parkour, aerial, camera, and rig plugins — see [docs/LOCOMOTION_BUS_SPEC.md](docs/LOCOMOTION_BUS_SPEC.md).

## Requirements

- **Starfield 1.16.244.0**
- **SFSE**
- **Address Library for SFSE Plugins**

### Optional
- **OSF Settings** — live in-game configuration menu (`osf.locomotion.json`). Without it, OSF Locomotion reads `SFSE/Plugins/OSF Locomotion.ini` and built-in defaults.
- **OSF Animation** — Locomotion yields when an Animation scene owns the player. Compatible builds share a single model update hook. [Player compose callbacks](docs/COMPOSE_API.md) also work with Locomotion alone.

## Configuration

Edit `SFSE/Plugins/OSF Locomotion.ini` or adjust settings live in **OSF Settings → OSF Locomotion**:

- **Feel preset (`Preset`)** defaults to `Responsive`. It keeps the first turn quick and carries momentum through repeated 45° turns in the same direction while jogging. Choose `Snappy` for the tightest turns or `Weighted` (`Smooth`) for more inertia and longer stops.
- **Independent toggles:** `MotionMatching`, `DirectionalMovement`, `LoweredWeapon360`, `CombatLocomotion`, `ContextualGaze`
- **Customization:** `WalkSpeedMps` (INI), `ArmCarriageDeg` (`-6.0°..+6.0°`, spacesuit clearance stacks automatically), optional `[Tuning]` overrides, and optional Win32 VK hotkeys (`LocomotionToggleKey`, `PresetToggleKey`, both unbound by default in release builds)

## Animation assets

The release loads `SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack` directly. Keep it together with the matching DLL. It contains the compiled animations, motion databases, banking leans and aim offsets. If the pack is missing, corrupt or incompatible, gameplay hooks stay inactive and Starfield uses vanilla movement. Install updates as a clean replacement so old loose files do not accumulate.

Development builds use loose GLBs and automatically refresh compiled caches in `%LOCALAPPDATA%\OSF Locomotion\cache\`. Release builds ignore those files.

## Scope

- Third-person **player** locomotion only (first-person and NPCs are intentionally untouched).

## Building from Source

Requires **XMake 3.0+** and an **MSVC C++23** toolchain.

```powershell
# One-time configure
xmake f -m releasedbg

# Dev build (includes CSV telemetry, F6/F7/F8 dev hotkeys, PDB; auto-deploys via XSE_SF_MODS_PATH)
xmake

# Compile and verify the pack, stage build/release/dist/ and create build/release/OSF Locomotion-<ver>.zip
xmake release
xmake release --deploy   # also deploy to MO2\mods\OSF Locomotion Release

# Engine-free C++ unit tests
xmake test

# Automated movement regression run in a temporary Starfield profile (uses foreground input)
pwsh tools/Test-Locomotion.ps1 -Interactive -Workbench

# Offline performance profiling benchmark
xmake bench --quick

# Offline retargeting & .mmdb pipeline tests
python -m unittest discover -s tools/retarget_gasp -p "test_*.py" -v
```

## Documentation

- [Movement workbench](docs/WORKBENCH.md) — simulated input, live checks and how to interpret the report
- [docs/PLAN.md](docs/PLAN.md) — architecture, phase roadmap, and locked design decisions
- [docs/LOCOMOTION_BUS_SPEC.md](docs/LOCOMOTION_BUS_SPEC.md) — Character Bus C-ABI v1.1 integration guide (`OSF Parkour`, aerial, camera, facial/rig plugins)
- [AGENTS.md](AGENTS.md) — developer build, test, telemetry, and RE conventions

## License

OSF Locomotion's source code and tooling are licensed under the **GNU General Public License v3.0** ([LICENSE](LICENSE)) with a modding/linking exception ([EXCEPTIONS](EXCEPTIONS)). The runtime pack includes animations adapted from Epic Games' Game Animation Sample, acquired under the Fab Standard License. Third-party animation assets retain their own licensing terms and are distributed only as part of OSF Locomotion.
