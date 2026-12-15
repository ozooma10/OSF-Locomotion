# OSF Locomotion test results

## 1.0.0 RC1

December 14, 2026 · Starfield 1.16.244.0 · OSF Animation 2.2.0.0

The release DLL passed movement and scene playback tests. The packed workbench recorded **zero backward steps over 1 cm** across 28,433 frames. Wall contact and the first frame of a scripted stop still warrant review.

### Tested files

The release candidate uses the tested 1.0.0 build. Renaming the ZIP for RC1 left its contents unchanged. The private workbench used the same 466-clip pack with an instrumented DLL.

| File | SHA-256 prefix |
| --- | --- |
| `OSF-Locomotion-1.0.0-rc.1.zip` | `356fff734e5032cc` |
| Release DLL | `5299f2f0636c74ec` |
| Packed workbench DLL | `5886ab7bb635142d` |
| `Locomotion.ozzpack` | `bd7afd5c62ffaa42` |
| OSF Animation DLL | `9e1a0de93508d2c9` |

### Results

- **Release.** The pack loaded in 26.48 ms. Both banks and the additive poses bound to the rig. The player moved in all four directions and reversed twice. OSF Animation playback returned control to Locomotion. Two-actor scenes passed in both cast orders, including shared timing, recovery and removal of the temporary actor.
- **Stress.** All 18 markers ran over 26,769 frames. The player completed 12 reversals, 24 taps and four midair turns. Sprint commands stayed within the limits at 100%, 150% and 225% speed. No unexpected locks or short steps followed by catch-up were detected.
- **Wall contact.** The 1,664-frame side view captured four approaches. Across this and the stress run, Starfield’s original projection stepped backward over 1 cm nine times, with a maximum of 10.34 cm. Neither the actor nor the visible model crossed that threshold after interpolation.
- **Combat and playback.** Three captures passed offline rescoring. Each had one cached pose call beyond the number of fresh updates. The Character Bus, compose and telemetry counters accounted for every CSV row. Locomotion yielded on all 263 playback samples. A further run stopped at the keyboard guard before the route began.

### Remaining limitations

Grounded movement can trail native prediction by one physics tick, about 16.7 ms at 60 Hz. At the scripted stop, the actor moved forward 6.71 cm to the stationary controller on the first locked frame. The controller received zero movement input for all 98 locked ticks.

The controller slowed against walls at 100% and 225% speed. The legs kept stepping briefly, the helmet and arms entered the surface during the lean, and the camera could move into the suit.

Physical gamepad input, furniture scenes and multi-stage choreography still need [manual checks](COMPATIBILITY.md).

### Vanilla and the three presets in 1.0.0

The [independent recorder](WORKBENCH.md#compare-vanilla-movement-and-presets) sampled the player's position and facing at about 120 Hz on Starfield 1.16.244.0. The vanilla session omitted Locomotion. Each preset used the DLL and pack above from the 1.0.0 Nexus upload ZIP (`12d60e184fe4ed93`). All four sessions used the same private save, third-person camera and keyboard route. No other movement mod was active.

These are medians from the first three repetitions per setup. The approach speed uses the 350 ms ending 50 ms before changing input. The time measurements use an 80 ms centered speed window and include input delay and position smoothing. Thresholds must hold for 60 ms. Differences of a few milliseconds are below the sampling interval.

| Measurement | Vanilla | Snappy | Responsive | Weighted |
| --- | ---: | ---: | ---: | ---: |
| Forward jog before changing input | 5.21 m/s | 4.22 m/s | 4.21 m/s | 4.20 m/s |
| From rest to 3 m/s | 310 ms | 205 ms | 355 ms | 450 ms |
| From rest to 90% of own jog speed | 590 ms | 315 ms | 530 ms | 645 ms |
| Distance after releasing W | 71.9 cm | 31.6 cm | 63.0 cm | 91.1 cm |
| Time to settle within 1 cm of rest | 315 ms | 145 ms | 305 ms | 445 ms |
| W to D, travel changes by 45° | 120 ms | 125 ms | 205 ms | 285 ms |
| W to D, travel changes by 80° | 200 ms | 200 ms | 325 ms | 445 ms |
| W to D, forward travel through the turn | 72.8 cm | 45.8 cm | 80.3 cm | 115.3 cm |
| W to D, actor rotation after 1 s | 0° | 89.4° | 89.5° | 89.9° |
| W to S, time to 0.25 m/s backward | 365 ms | 320 ms | 315 ms | 385 ms |
| W to S, forward travel before reversing | 79.9 cm | 77.8 cm | 60.0 cm | 82.9 cm |

The vanilla actor strafed and backed up while facing forward. All three presets turned the actor to follow the new direction. Snappy matched vanilla's time to change the travel direction by 80°. Responsive reversed sooner than vanilla but took longer to make a right turn. All presets jogged about 19% slower on this save. The stopping distances describe default gameplay at those different speeds. They do not isolate braking at a common starting speed.

The fourth vanilla pass changed elevation during the reversal and could not complete the turn. The Snappy session lost focus after four complete passes, so its full five-pass run remains blocked. The comparison uses `--first 3` across all four sessions. All 36 selected legs passed continuity and movement checks, with no gap over 10 ms. Initial facing differed from the approach by up to 5.1° after alignment. The isolated profiles and temporary mods were removed. These results cover keyboard jogging only.

Local captures under `artifacts/game-tests/` are `20261215-041256-035-LocomotionFeelVanilla`, `20261215-041618-968-LocomotionFeelResponsive`, `20261215-041839-521-LocomotionFeelSnappy` and `20261215-042059-427-LocomotionFeelWeighted`. The report and trial data are under `artifacts/feel-comparison/20261215-041256/`.

### Local evidence for 1.0.0 RC1

See the [workbench guide](WORKBENCH.md) to repeat the tests or rescore a capture. Git excludes the recordings and the run folders under `artifacts/game-tests/`.

| Case | Run folder |
| --- | --- |
| Release and paired scenes | `20261214-234057-534-LocomotionReleaseAnimationPair` |
| Extended stress | `20261214-233414-677-LocomotionPackedWorkbench` |
| Wall contact | `20261214-233844-108-LocomotionPackedWorkbench` |
| Combat and playback | `20261214-233945-631-LocomotionPackedCombatAnimation`, `20261214-234156-443-LocomotionPackedCombatAnimation`, `20261214-234333-660-LocomotionPackedCombatAnimation` |

The local video review is at `build/lead-check/review/index.html`. The original combat reports retain the incomplete-CSV verdict. The rescored copies are under `build/lead-check/rescored/`.
