# OSF Locomotion 1.0.0 RC1 test results

December 14, 2026 · Starfield 1.16.244.0 · OSF Animation 2.2.0.0

The release DLL passed movement and scene playback tests. The packed workbench recorded **zero backward steps over 1 cm** across 28,433 frames. Wall contact and the first frame of a scripted stop still warrant review.

## Tested files

The release candidate uses the tested 1.0.0 build. Renaming the ZIP for RC1 left its contents unchanged. The private workbench used the same 466-clip pack with an instrumented DLL.

| File | SHA-256 prefix |
| --- | --- |
| `OSF-Locomotion-1.0.0-rc.1.zip` | `356fff734e5032cc` |
| Release DLL | `5299f2f0636c74ec` |
| Packed workbench DLL | `5886ab7bb635142d` |
| `Locomotion.ozzpack` | `bd7afd5c62ffaa42` |
| OSF Animation DLL | `9e1a0de93508d2c9` |

## Results

- **Release.** The pack loaded in 26.48 ms. Both banks and the additive poses bound to the rig. The player moved in all four directions and reversed twice. OSF Animation playback returned control to Locomotion. Two-actor scenes passed in both cast orders, including shared timing, recovery and removal of the temporary actor.
- **Stress.** All 18 markers ran over 26,769 frames. The player completed 12 reversals, 24 taps and four midair turns. Sprint commands stayed within the limits at 100%, 150% and 225% speed. No unexpected locks or short steps followed by catch-up were detected.
- **Wall contact.** The 1,664-frame side view captured four approaches. Across this and the stress run, Starfield’s original projection stepped backward over 1 cm nine times, with a maximum of 10.34 cm. Neither the actor nor the visible model crossed that threshold after interpolation.
- **Combat and playback.** Three captures passed offline rescoring. Each had one cached pose call beyond the number of fresh updates. The Character Bus, compose and telemetry counters accounted for every CSV row. Locomotion yielded on all 263 playback samples. A further run stopped at the keyboard guard before the route began.

## Remaining limitations

Grounded movement can trail native prediction by one physics tick, about 16.7 ms at 60 Hz. At the scripted stop, the actor moved forward 6.71 cm to the stationary controller on the first locked frame. The controller received zero movement input for all 98 locked ticks.

The controller slowed against walls at 100% and 225% speed. The legs kept stepping briefly, the helmet and arms entered the surface during the lean, and the camera could move into the suit.

Physical gamepad input, furniture scenes and multi-stage choreography still need [manual checks](COMPATIBILITY.md).

## Local evidence

See the [workbench guide](WORKBENCH.md) to repeat the tests or rescore a capture. Git excludes the recordings and the run folders under `artifacts/game-tests/`.

| Case | Run folder |
| --- | --- |
| Release and paired scenes | `20261214-234057-534-LocomotionReleaseAnimationPair` |
| Extended stress | `20261214-233414-677-LocomotionPackedWorkbench` |
| Wall contact | `20261214-233844-108-LocomotionPackedWorkbench` |
| Combat and playback | `20261214-233945-631-LocomotionPackedCombatAnimation`, `20261214-234156-443-LocomotionPackedCombatAnimation`, `20261214-234333-660-LocomotionPackedCombatAnimation` |

The local video review is at `build/lead-check/review/index.html`. The original combat reports retain the incomplete-CSV verdict. The rescored copies are under `build/lead-check/rescored/`.
