# Adaptive first-person movement and actions in both views

**Implementation proposal for Steam 1.16.244.0.** The starting points are OSF Locomotion `0d11577` and OSF Parkour `a376c4e`. The [README](../../README.md) and [Character Bus v1.5](../LOCOMOTION_BUS_SPEC.md) describe the shipped behavior.

**Player goal.** Sprint from first person into third person and back. Speed should hold steady, steering should remain responsive, and releasing the controls in first person should bring the player to a predictable stop.

**Framework goal.** Start a vault in one view and land in the other, with one takeoff, one landing and no camera kick. The add-on defines one maneuver. Each view presents the current phase of that maneuver.

First [verify the gameplay update](#establish-a-reliable-gameplay-update). Then [Adaptive movement](#deliver-adaptive-movement-independently) and the [Character Bus extension](#extend-the-character-bus) can proceed independently. Use [Parkour](#migrate-osf-parkour) to test the API before freezing it. Apply the [acceptance checks](#acceptance-and-release) throughout.

## Player controls

Add **First-person movement** under General in OSF Settings and `FirstPersonMovement` under `[General]` in both INIs. Keep this separate from **Movement speed**, **Movement style** and add-on permissions.

| Mode | Ground movement | Rollout |
| --- | --- | --- |
| Vanilla | Leave ordinary first-person movement to Starfield. Preserve existing surface effects and external actions. | Default during development and fallback for missing or invalid values. |
| Adaptive | Share walk, jog and sprint targets. Start promptly, brake sooner and allow immediate camera-relative strafing and reversals. | Proposed default in new installation templates after the tests below pass. |
| Full | Share the third-person horizontal acceleration and braking curves, including longer stops. Keep first-person aiming and strafing. | Later option if playtesting justifies it. Leave it out of the initial menu. |

For example, **Matched** targets 1.69 / 3.83 / 5.98 m/s in either view on flat ground with a holstered weapon. **Vanilla speed** with **Adaptive** keeps Starfield's travel speeds and changes the response. **Vanilla first-person movement** leaves that response entirely with Starfield. Never rewrite existing user values. If Settings cannot distinguish an upgrade from a new install, keep Vanilla as its fallback and document how to opt in.

Start with the same requirements as the current speed profiles (master switch, motion matching and 360° movement enabled). First person never enables free orbit or turns the player toward the movement vector. Preserve native look, aim, camera height, FOV, weapon and arm animations. A player can use Parkour in both views even with Vanilla first-person movement. Parkour owns its own opt-in.

## Establish a reliable gameplay update

Build the recorder first. The current [independent observer](../../tools/workbench/feel/Observer.cpp) drops non-third-person samples. Extend its versioned recording with actual camera state, position, yaw, pitch, cell, pause and validity at a common timestamp. Keep the old reader working. Record first person and transitions even when no feet are available. Only read third-person fields after validating the camera type. Timestamp the switch input and the observed state change separately.

In a private build, trace the order and thread of input, camera, movement filtering, native mantle decisions, movement application, controller steps, model updates and resets. Compare a save loaded directly in first person, standing still, moving, jumping, standing against a wall, switching views, and resuming from pause. Record more than one physics step per rendered frame and frames with no step.

| Today's dependency | Implementation work |
| --- | --- |
| [DirectionalController.cpp](../../src/Movement/DirectionalController.cpp) selects settings in `ThirdPersonUpdate` and normally returns early in `FilterMovementData` outside third person. | Investigate the player filter after the native call and before the early return as the gameplay callback. Prove it runs when idle and airborne, sees usable input, and can issue a drive before the intended controller step. |
| [TelemetryObserver.cpp](../../src/Telemetry/TelemetryObserver.cpp) builds the blackboard during third-person model composition. It takes position from the model root and some velocity and ground data from the pose driver. | Obtain current controller or actor measurements independently of composition. Compare coordinates, units, yaw and timing against the old data at ledges. Check actual collision-limited travel, including Z. Never use a requested velocity as evidence of movement. |
| [LocomotionDriver.cpp](../../src/Animation/LocomotionDriver.cpp) supplies rig readiness, movement overrides and measured velocity. Composition also updates scene blocking and external footstep suppression. | Separate gameplay readiness from third-person rig validity. Keep the rig check for all pose writes. Refresh locks, scene eligibility, movement ownership, step suppression and vertical-drive cleanup even without a model update. |

**Decision before adding a public API.** Prove a unique simulation step identifier and elapsed simulation time, plus safe phases for graph reads, rays, sphere sweeps and sound. A filter invocation, render stamp or wall-clock interval alone cannot establish a step. If the filter misses required states, use a verified player update to prepare commands and the movement hooks to consume them. If queries cannot run there, stage bounded requests in a proven phase and reject stale results by world, tick and request. Measure the extra latency against Jump and mantle timing. Keep the feature disabled where proof is missing.

Use the [offline hook check](WORKBENCH.md#offline-hook-check) for any new or changed binding. Verify the target runtime, actual dependency pins, call edges and layouts in OSF RE. Preserve hook chaining. Keep engine operations out of SFSE task workers. Parkour continues to install zero engine hooks.

## Deliver Adaptive movement independently

1. Extend [LocomotionConfig.h](../../src/Config/LocomotionConfig.h), [SettingsInput.h](../../src/Config/SettingsInput.h), [SettingsBridge.cpp](../../src/Config/SettingsBridge.cpp), the [schema](../../assets/settings/osf.locomotion.json) and release and development INIs. Select one immutable settings revision per step. Preserve the current third-person deferral during stops, pivots and landings. Clear obsolete pose-busy state on handoff so edits made in first person take effect. Master disable releases control immediately.
2. Put the response math in an engine-free `src/Movement/FirstPersonMover.h`. Reuse [GaitSpeedResolver](../../src/Movement/DirectionalMath.h) for profiles, the walk override, Custom values, keyboard, analog thresholds, sprint and SpeedMult. Use the current view yaw and horizontal stick vector. Apply the dead zone and analog magnitude once. Preserve walk restrictions and native movement locks.
3. Move speed toward the target by at most the chosen acceleration or braking rate times the simulation step. Steer using live input. On release, brake along the last measured travel direction to zero without reversing. For opposite input, remove the old forward component promptly and accelerate in the requested direction. Avoid a full-speed instant reversal. Cap integration during a hitch and rebase on collision so pushing into a wall cannot store a burst of speed.
4. Tune against native first-person captures at comparable entry speeds. Start with the Snappy response as a reference. Bound the effect of Responsive, Weighted and advanced settings by the first-person stop and reversal limits below. Leave pivot clips, root motion, stop heading, body lean and sprint turn arcs in third person.
5. Resolve movement ownership once per step. Respect engine locks and blocking scenes. An accepted external drive owns its requested axes. Yield to other movement owners and special native states. Otherwise apply the eligible view's ground command. Preserve engine collision, rotation and vertical movement during ordinary first-person travel. Guard both `ArbiterSetDelta` and the direct `CommitMovementDelta` path against a second application. Apply gait and surface multipliers once. Keep the existing native surface fallback on unowned deltas.

Qualify holstered ground travel first. Then cover drawn weapons, aim, crouch, over-encumbrance, slopes and status effects. Retain native caps and yield when a restricted speed cannot be established. Leave jump, fall, boost, dash, slide, mantle, swimming, zero G, ladder, furniture, scanner and scripted movement native unless an authorized action already owns that move.

### Switching while moving

Keep a short-lived record of the world, tick, measured world velocity, gait, analog latch, input and current owner outside the third-person camera state. On a confirmed view change, release free orbit, turn locks, cached root motion and pose prediction. Seed the receiving controller from that record. Preserve speed when intent is unchanged. Re-evaluate direction against the new view when leaving a free orbit. Never force a camera rotation to preserve travel.

Only bridge a verified first-person ↔ third-person transition. During that interval, allow continuity for the last eligible controller and existing supported action, suppress new starts and keep checking gameplay locks. Bound the interval using observed switch duration. Unknown cameras, dialogue, photo mode, free flight, stale samples, teleport, death or a retired world must never replay an old command. Rebase from fresh observations after a discontinuity. Vanilla mode hands movement back immediately.

## Extend the Character Bus

Propose **v1.6** as the next additive minor of [LocomotionAPI.h](../../include/OSF/LocomotionAPI.h). Confirm the next free minor when implementing. Extend [CharacterBusCore.h](../../src/API/CharacterBusCore.h) and [CharacterBus.cpp](../../src/API/CharacterBus.cpp) together. Keep v1.0–1.5 table prefixes, existing structures, pose stages, legacy drives, leases and `GetPlayerBlackboard` semantics intact. Give the new gameplay snapshot its own type and storage so a late compose cannot overwrite it.

| Proposed addition | Contract |
| --- | --- |
| `GetGameplaySnapshot` | Copy the latest sized, pointer-free record. Return unavailable before a fresh player and cell or after reset. Include world generation, monotonic step ID, simulation dt, view, last stable view, transition status, pause and field validity. |
| `RegisterGameplayListener` / `UnregisterGameplayListener` | Deliver one immutable snapshot per eligible player step, including idle. Specify deterministic order, supported operations and thread context. A paused or reset notification advances no time. Registration survives a world change. |
| `AcquireActionV2` | Accept a sized request with supported views and a switch policy. Reuse the existing action owner, priority, interruption, update, release and timeout rules. A third-person-only action declines first-person starts and cancels on exit. A shared action can continue through a confirmed switch. |
| `OSF_HasGameplayUpdates` | Check ABI major, minimum minor, table size through the last required function and every required pointer. Expose runtime capability separately from per-step data validity. |

Include measured position and velocity, body and view angles, camera-relative input and edges, weapon and movement restrictions, grounded state, wall contact, capsule radius, ground clearance, gravity, active owner and scene state. Distinguish unavailable values from valid zeroes. Never carry stale model-derived state into first person. Clients copy values they need before returning.

**Per-step order**

1. Validate world and controls. Retire blocked or expired ownership. Publish the gameplay inputs for this step.
2. Notify listeners outside host locks. Let each client advance its simulation once and request or refresh an action. Resolve conflicts with the [existing priorities](../LOCOMOTION_BUS_SPEC.md#exclusive-full-body-actions). Recheck the winning token before consuming movement, cues or pose data. A preempted client cannot move the player or emit a queued sound.
3. Commit the winning command once. Each new client publishes a read-only result keyed by world, step and action for its presentation callbacks. Stage 50 can apply the current third-person pose. Repeated or missing compose passes never consume input, advance the clip, run another scan or repeat audio. Preserve existing stage 50 behavior for legacy plugins.
4. On pause, drop the drive and freeze time. Refresh only from a verified pause path. If ownership expires, cancel cleanly and require a fresh trigger. On a blocking scene, reset, load, timeout or cancellation, clear drives, vertical overrides, pending exit velocity, audio suppression and cached results for that token. A normal completion may seed horizontal exit velocity once in the receiving view. A reset blocks acquisition until fresh gameplay resumes.

Define a view-loss interruption reason for new requests only. Apply the existing callback drain and self-unregister rules. Catch exceptions at the ABI boundary. Use owned snapshots between threads, recheck generation on late work and avoid engine calls from interruption handlers. Do not hold a client lock across a call that may synchronously interrupt it.

### Presentation choices for authors

- **Third person only.** Existing clients retain their contracts. An animation pack replaces a third-person slot. It cannot register a gameplay action.
- **Both views, native first-person visuals.** Implement the action once. Share trigger, trajectory, timing, costs, cooldown, collisions and sound. Use a full-body animation in third person and leave hands and camera to Starfield in first person. This is the Parkour pilot.
- **Both views, custom first-person visuals.** A client can use the shared action phase with its own supported presentation. A public first-person rig writer is separate follow-up work. First verify the viewmodel hook, skeleton, weapon ownership, aim and reload blending, model replacement and teardown. Never pass first-person bones into the [third-person compose API](../COMPOSE_API.md) or apply a full-body clip to the arms.

## Migrate OSF Parkour

Make these changes in the sibling **OSF Parkour** repository. Its current `include/OSF/LocomotionAPI.h` is v1.1. In `src/Runtime/ParkourDriver.cpp`, `OnActionOverride` requires a writable rig, advances traversal and submits an independent lease and drive. Stage 100 observes foot phase. `src/Core/TraversalChooser.h` rejects first-person starts, releases mantle takeover and aborts on a view change. Removing those checks alone would leave movement dependent on model updates.

1. **Prove third-person parity first.** Pin the new SDK header and negotiate capabilities at attachment. With a compatible host, register a gameplay listener and one action owner. With an older compatible host keep the current third-person path. With no host or an incompatible major stay dormant. Select exactly one simulation path. Unwind partial registrations before falling back. Check old blackboard sizes through each field used, including the v1.1 wall normal.
2. **Move the simulation.** Run `ParkourStateMachine::Step`, `TraversalScanner`, `TraversalChooser` and `MotionWarper` from gameplay data. Key duplicate rejection to the new step ID. Keep Jump and graph-event deduplication, trigger buffering and throttled airborne catch scans. Test the existing one-frame drive lead against the new dispatch order and remove any duplicated lead. Use current stage 100 foot data only when fresh and from the same model. Otherwise use the chooser's existing no-foot-data path.
3. **Acquire one traversal token.** Use traversal priority with optional step suppression and mantle takeover. Commit the candidate state, drive and launch cue only on success. Replace the persistent mantle lease on the new path with a bounded claim for an accepted maneuver. Verify ordering against `TryStartMantle`, including its 250 ms grace period. If native mantle wins earlier, move the decision to a proven earlier phase. A rejected scan or token must leave the same Jump available to Starfield. Never retry a lost action every frame.
4. **Enable both views one move at a time.** Start with the 0.78 m hurdle, then mantle, drop vault, high climb and airborne catch. Change start, ownership and abort predicates together. Allow only qualified maneuvers in first person. Keep weapon, gravity, clearance and interruption checks. Use the same world-space XY and authored Z drive in both views. Keep traversal heading internal for warping. Omit forced actor heading and yaw-rate commands while they could steer the first-person camera. Recheck the final drive at consumption if the view changes in flight.
5. **Resume at the current phase.** Keep the selected clip, elapsed time, contact windows, obstacle targets, cue cursor and action token across a supported switch. A model swap invalidates bindings, cached pose, feet and hand IK. A world change invalidates the maneuver. On third-person re-entry, rebind, sample the current clip time and blend into the current hand contacts. During first person skip body writes. A missing required third-person rig or failed sample must have a bounded recovery or clean cancellation.
6. **Finish or yield.** Keep jump and boost guards through ledge recovery even after Z control ends. Release Z and restore native falling when appropriate. Use `ReleaseAction(token, 1)` only on normal completion. Cancel stalls and failed samples with completion zero. On interruption clear local state for the retired token only. Confirm the next ordinary move, jump and native mantle work in either view.

## Acceptance and release

Add tests with each milestone. Keep the existing [travel course](WORKBENCH.md#compare-steady-travel-speeds) limits. The other numbers below are **proposed starting thresholds**. Measure repeatability on control runs and freeze the thresholds before scoring candidates. Record any changes and their rationale.

### Offline

- Extend `DirectionalTest.cpp`, `SettingsTest.cpp` and `CharacterBusTest.cpp` with direct first-person startup, live edits without compose, input release versus locks, surface scaling, collision, velocity transfer, stale snapshots, truncated tables, callback removal, action races and reset. Simulate 30/60/120/144 Hz, uneven steps, a 50 ms hitch, repeated and absent pose calls. Require exactly one gameplay advance per valid step and zero advances while paused.
- In Parkour's `ParkourCoreTest.cpp`, replay identical geometry and input with fixed views and switches at takeoff, contact and release. With identical selection inputs, require the same action, time, drive and cue sequence. Exercise unavailable feet, changed models, rejected acquisition, blocked clearance, preemption and timeout. Run `xmake test` in each repository.
- Extend [Test-Locomotion.ps1](../../tools/Test-Locomotion.ps1) and [feel](../../tools/workbench/feel) with perspective and Parkour routes. Add scorer fixtures for a good run, speed spike, duplicate action, missed switch, sample gap and failed cleanup. Run `python -m unittest discover -s tools/workbench/feel -v` in Locomotion. Keep the wider [offline suites](WORKBENCH.md#offline-tests) for release.

### Live checks when requested

Use the desktop watcher, explicit interactive authorization, a disposable save and isolated settings. Compare no plugin, current third-person release, candidate Vanilla and candidate Adaptive on the same machine. Capture the exact staged release DLLs and assets with the independent observer. Repeat with private instrumentation to explain the outcomes. Match approach speed, heading and obstacle. Require three valid repeats per case and view. Score each switch only when the camera actually changes in the intended window.

Use the independent trace to trigger switches at calibrated positions along the approach, above the obstacle and before touchdown. Confirm the window from measured height, progress and synchronized video. Correlate with contact times in the private run. Score the landing against a same-maneuver, no-switch reference. If the engine prevents a switch during a phase, record that gap separately.

| Case | Required evidence |
| --- | --- |
| FP-01 · Travel | Test each speed profile, all three styles, representative Custom endpoints, walk override, keyboard and analog input. On level holstered full input each gait median is within 1% of target and the other view. Retain third-person cadence checks. |
| FP-02 · Handling | At Vanilla speeds compare Adaptive against native first person. Time to 90% speed and reversal time stay within native +50 ms. Stop distance stays within native +10 cm. At Matched/Responsive require a shorter sprint stop than third person. Check corners, doorways, precision aim and ledge stops manually. |
| FP-03 · Switch | Switch both ways at rest, mid-start, steady sprint, braking and strafe. Also exit free orbit into first person. For aligned steady forward travel, compare the last 200 ms before switching with the first 200 ms in the destination view. Speed differs by at most 3%. Inspect the transition itself against a matched no-switch trace for spikes, backward steps, loss of input or added yaw. |
| PK-01 · Traverse | Build the private `OSFParkourGym.esm` with Parkour's `tools/build_gym/build_parkour_gym.py`. Use the center lane hurdle, crate and climb, then left lane drop vault and catch. Require the expected landing surface, recovery of control, one start and one finish. Compare fixed views with switches during ascent, contact and descent. Matched trials land within 15 cm and 100 ms of the control. |
| PK-02 · Recover | Try right lane clutter, narrow poles and the low ceiling. Require zero Parkour starts. Follow with a valid obstacle. Interrupt active moves with a higher-priority action, scene, pause, long pause past timeout and quickload. Check ownership, native jump, mantle, falling, footsteps and the next valid trigger. Require zero stale commands, duplicate cues or leaked claims. |

Include Locomotion alone, old and new Parkour against old and new hosts, OSF Animation absent and present, Settings absent and present, movement leases and named surfaces. Verify direct first-person loads and repeated swaps. Review synchronized video and audio for aim drift, camera clipping, nausea-inducing motion, weapon pops, missing steps and third-person re-entry. A numeric pass cannot establish comfort.

Keep hashes, inputs, actor and camera traces, video, private tick and token traces, `events.jsonl`, `result.json` and cleanup evidence under `artifacts/game-tests/<run-id>/`. Allow offline rescoring into a fresh directory. Missing observations, fixtures or cleanup block a pass. After 5 seconds of warm-up compare mean and p95 over at least 1,000 frames per view against the [300 µs player budget](PROFILING.md). Include gameplay work outside compose and report Parkour scans separately.

**Ship in order.** Qualify Adaptive on its own. Publish the additive SDK and a minimal two-view example after compatibility tests. Release Parkour support per qualified move with a third-person-only fallback. Document actual defaults, limitations and evidence in the README, Character Bus spec, workbench and validation notes. Keep each feature independently reversible.
