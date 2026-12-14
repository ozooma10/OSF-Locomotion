# OSF Locomotion 1.0.0 test results

December 14, 2026 · Starfield 1.16.244.0 · OSF Animation 2.2.0.0

**The release passed the movement and two-actor checks.** The most visible remaining issue was wall contact. The legs kept stepping while the player slid along the wall, and the camera moved through the suit on a boosted turn.

## Which build ran?

The release DLL handled the four-direction movement test and the paired scenes. The detailed movement runs used the private workbench DLL with the same 466-clip pack. These SHA-256 prefixes identify the tested files.

| File | SHA-256 prefix |
| --- | --- |
| Release DLL | `89382b7a58fd8979` |
| Packed workbench DLL | `5b0cdcab28ccbe92` |
| `Locomotion.ozzpack` | `bd7afd5c62ffaa42` |
| OSF Animation DLL | `9e1a0de93508d2c9` |
| Original release ZIP | `947ca6a6816841b3` |

## What passed

- In the **two-actor test**, both actors played the cower idle in both cast orders. The shared clock paused and resumed. Each stop returned control to Locomotion for 40 consecutive samples. The peer cleanup callback completed. All four movement keys and both reversals worked afterward. The separate compose check recorded 169 paired callbacks with no errors.
- In the **26,763-frame stress test**, all 12 opposite-key transitions, 24 taps and four airborne reversals passed. No sprint command exceeded the allowed tolerance. At 225% speed, 20 controller steps fell below half speed on the extended route. The three focused circles passed on a fresh save.
- In **combat**, both raised and lowered movement kept Starfield in control of the upper body. Locomotion yielded on all 88 single-actor playback samples and resumed full-body movement afterward.

## Position changes worth reviewing

| Case | Measurement | What was visible |
| --- | --- | --- |
| Scripted stop | A 5.21 cm lead disappeared at frame 6667. All 87 locked ticks had zero submitted movement. | Abrupt braking and a small check of the trailing boot. |
| Open floor after playback | Two short steps and two backward corrections over 67 ms, starting 1.375 s after playback ended. The largest was 2.69 cm back followed by 9.16 cm forward. | The feet looked slightly uneven frame by frame. The torso turned continuously. |
| Wall at 150% speed | A 7.25 cm correction at frame 1864. | The camera obscured both feet. Four side-on approaches at normal speed showed 3.99–5.27 cm corrections and continued stepping along the wall. |

During the open-floor burst, controller travel matched the command within 0.01 mm over each sample pair. The actor's lead varied. The timing alone does not establish a cause in Animation. An earlier 225% run recorded a 4.90 cm backward step followed by 29.91 cm forward. That specific event had no video.

## Local evidence

The run folders below are under `artifacts/game-tests/`. Git excludes the run folders and recordings. See the [workbench guide](WORKBENCH.md) to repeat the automated tests. The local report at `build/hardening/visual-review/index.html` includes normal-speed and one-eighth-speed clips. Capture timestamps locate the event window. Display latency prevents an exact match to a single physics update.

| Case | Run folder |
| --- | --- |
| Release and paired scenes | `20261214-212706-458-LocomotionReleaseAnimationPair` |
| Extended run | `20261214-204830-959-LocomotionPackedWorkbench` |
| Reversals and stop | `20261214-212512-680-LocomotionPackedWorkbench` |
| Sprint circles | `20261214-212829-793-LocomotionPackedWorkbench` |
| Combat, playback and side contact | `20261214-213139-575-LocomotionPackedCombatAnimation` |
| Earlier 225% rebound | `20261214-202237-831-LocomotionWorkbench` |

The extra wall approaches and video capture used a local runner. The standard workbench does not record video. Physical controller input, furniture scenes and multi-stage choreography still need [manual checks](COMPATIBILITY.md).
