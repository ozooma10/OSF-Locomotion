# OSF Locomotion test results

> Archived evidence from earlier builds. See the [current settings](../../../README.md#settings) and [test procedures](../WORKBENCH.md) for current behavior.

## Invalid clips and animation pack changes

December 20, 2026 · `a5f8ade`, `9aafffd` · [Offline tests](../WORKBENCH.md#offline-tests)

Both DLLs compiled and all 23 native checks passed. The foot lock tests rejected missing and oversized indices, invalid frame ranges and a fading pose left over from a larger bank. They also checked that the stack accepted a valid clip after reset. Sprint tests covered both entry and continuation after a clip changed length, role or frame offset.

The pack test replaced a 99-frame sprint crossover with a 53-frame take. The initial bank selection excluded that crossover from sprint steering. Switching back to the base bank restored it. The development DLL installed in MO2 had SHA-256 `AA43BDBF63C194523191698844522966A70B6A091EBD1E59850D49CBB7114A22`. Deployment checks covered the DLL, symbols, schema and both motion banks. The in-game transition back to Starfield after a failed sample remains unverified.

## Early sprint reversal releases

December 20, 2026 · [Offline tests](../WORKBENCH.md#offline-tests) · Baseline `0f108de` · Updated `7494c49`

The UE 5.8.4 Game Animation Sample recorded another 72 headless Mover trials at 60 Hz. Each trial began with 124, 130, 136 or 148 ticks of sprint, then W → S or S → W for 100–750 ms before both movement keys were up. All 30,400 frames had continuous numbering and fixed deltas. The recorder found active animations throughout movement despite editor widget errors under NullRHI. These captures informed both tuning and scoring.

The table gives mean absolute differences from Mover. Heading and speed cover the first 1.25 s from key release. Travel measures the change in position along the original approach from the last held frame until rest.

| Across 72 releases | Before | Updated |
| --- | ---: | ---: |
| Visible heading | 15.27° | 3.87° |
| Hip heading | 21.42° | 7.58° |
| Shoulder heading | 20.51° | 8.00° |
| Forward speed | 0.225 m/s | 0.094 m/s |
| Stopping travel | 28.3 cm | 7.0 cm |

The largest mean heading error for one release fell from 54.2° to 12.5°. Mover chose different braking feet for the two directions after a 130-tick approach and 200 ms of opposite input. The updated matcher uses the stance and entry speed in both directions. The largest single-frame visible turn fell from 9.87° to 9.33°. Peak horizontal ankle or toe travel over 50 ms with lock weight at least 0.8 throughout rose from 5.63 to 5.88 cm. Live foot contact and appearance remain unverified.

Using the original five sprint releases and their original window from the direction change, mean heading error fell from 10.90° to 3.67° and forward displacement error from 18.5 to 3.4 cm. The other 59 sprint and crouch pose CSVs matched byte for byte. The 36 walk and jog trials retained their four heading scores. All 14,856 rows for Snappy and Weighted sprint matched the previous run. All 23 native suites passed, including 32 sprint release replays, and both DLLs built. Repeating all 136 pose replays after the pack changes gave identical files.

The local evidence in `artifacts/game-tests/20261220-ue5-sprint-release/` includes `ue/`, probe source, inputs and the plot. Run `python score.py base final`, `python quality.py base final` and `python report.py final` there. In `artifacts/game-tests/20261220-ue5-gaits/`, run `python compare.py verified release-final` for the original routes. Build logs use `build/ue-turns/release-final-*` and `release-integrated-*`.

## Mover sprint and crouch turns

December 20, 2026 · [Offline tests](../WORKBENCH.md#offline-tests) · Baseline `b253b1b`

The UE 5.8.4 Game Animation Sample ran headless at a fixed 60 Hz. The recorder injected movement, sprint and crouch through Enhanced Input on `SandboxCharacter_Mover_C` and sampled the resulting animation after the actor tick. The 64 CSVs contain 30,890 frames with continuous frame numbers, fixed deltas and active animation records throughout movement. The engine logged widget Blueprint errors under NullRHI. The recorder used the pawn and mesh directly.

Each gait has 16 held reversals (W → S and S → W at eight points in the approach), five early releases, three gaps between keys, six quarter turns and two 165° cuts. The table gives mean absolute visible-root heading error over the first 1.25 s after opposite or sideways input. It uses the same routes for tuning and scoring. The turn side matched in all 64 replays.

| Routes per gait | Sprint before | Sprint now | Crouch before | Crouch now |
| --- | ---: | ---: | ---: | ---: |
| Held 180° | 25.35° | 6.28° | 16.11° | 5.06° |
| Released during 180° | 49.77° | 10.90° | 86.19° | 6.11° |
| 100, 250 and 400 ms between keys | 52.02° | 4.61° | 17.70° | 11.77° |
| 90° | 11.51° | 11.51° | 7.09° | 6.66° |
| 165° | 27.09° | 7.96° | 12.01° | 9.69° |
| All 32 | 29.18° | 7.93° | 25.26° | 6.44° |

On held sprint reversals, Mover reached 90° in 20–23 ticks on ten runs and 49 ticks on six. The old replay reached 90° in 22–26 ticks on every run. The new replay reproduced the split at 23 and 46–51 ticks. Mean absolute hip error fell from 43.06° to 11.36°, shoulder error from 43.62° to 14.56°. The delayed turn can still overshoot slightly. At one second, sprint push-off speed averaged 4.04 m/s in OSF and 4.55 m/s in UE.

Median time to nonpositive forward velocity matched Mover at 25 ticks for sprint and 13 for crouch. When released after 105 ticks on the new heading, sprint traveled 2.27 m on average (UE 2.30 m, previously 1.12 m). Crouch traveled 0.32 m (UE 0.30 m, previously 0.17 m). Early sprint releases still have a larger mean forward displacement error, 18.5 cm versus 9.8 cm before. The holstered bank uses the moving crouch turn to finish a release where Mover can also select dedicated crouch stops and idle turns.

All 23 offline suites passed, including the held sprint support foot and leg clearance checks. The earlier walk and jog comparison below retained its four heading scores. All 120 Snappy and Weighted sprint traces matched the previous build across all 14,856 rows. These are offline replays. Live Starfield appearance, foot contact and handling still need confirmation.

Local evidence is in `artifacts/game-tests/20261220-ue5-gaits/`. Use `python compare.py base verified` for route scores, `python stops.py` for travel after release and `python report.py` to plot the held turns. The original UE CSVs are under `ue/`. The matching tests include the measured timing and distance targets. The build and regression logs use `build/ue-turns/gaits-verified-*`.

## Responsive moving turns and reversal braking

December 20, 2026 · [Offline tests](../WORKBENCH.md#offline-tests) · Baseline `4312995`

The 36 saved UE 5.8 Mover routes compare visible root heading for 1.25 s from the direction change at 60 Hz. Mean absolute error across the routes fell from 6.92° to 4.95°. The table separates the 28 routes with no gap between inputs. The other eight include a release before the change.

| Direction change | Before | After |
| --- | ---: | ---: |
| Walk 90° | 4.98° | 3.52° |
| Walk 180° | 8.27° | 7.51° |
| Jog 90° | 7.13° | 4.26° |
| Jog 180° | 8.02° | 3.81° |

In the held W → S trials with 98 approach frames, forward speed after 100 ms of braking changed from 0.77 to 1.25 m/s walking and 2.12 to 2.96 m/s jogging. Mover measured 1.26 and 2.92 m/s. Walking reversals released within 100 ms still vary with the lead foot. The largest horizontal ankle displacement over 50 ms below 14.5 cm fell from 45.01 to 35.76 cm across all routes. The average of the route means rose from 3.27 to 3.63 cm (Mover 3.15 cm). This measure includes low swings and rolling steps.

The two F11 comparisons replay captured input from a fresh controller. They cannot reproduce the exact pose and blend history at the start of the recording.

- At `083128`, the baseline started a 90° turn at frame 66, switched to 180° at 68 and restarted from a refacing start at 77. The new replay enters the half turn at 68 and stays in it until the jog loop at 115. The number of contact slip flags above 1.5 m/s rose from 21 to 27.
- At `083207`, peak left ankle travel per frame between frames 66 and 85 fell from 27.1 to 14.2 cm. Contact slip flags fell from 39 to 32.

The four gaits passed reversal timing and push-off checks at 30, 60, 120 and 144 Hz. This earlier comparison covered walk and jog. The sprint and crouch captures are documented above. Snappy and Weighted matched the baseline in every exported field across their 120 sprint paths. The new game build still needs visual confirmation.

Local evidence uses the `base` and `verified` files in `build/ue-turns/` and the reference runs in `artifacts/game-tests/20261215-ue5-pivots/`.

## Body rotation during sprint reversals

December 20, 2026 · Responsive · [Offline sprint replay](../WORKBENCH.md#offline-tests)

In the earlier `071855` keyboard recording, the center of mass turned about 123° during S → W while the hips turned only 11° from the approach heading (frame 73). The sprint pose turned the hips and chest back against the steering. The driver now removes two thirds of their average opposing rotation before blending each steered sprint pivot. Both move together, preserving the twist between them.

The comparison uses 30 W → S and S → W replays across three speed profiles and five frame rates. Each angle at halfway is measured from the approach heading on the first sample where the center of mass has turned at least 90°.

| Keyboard measurement | Before | After |
| --- | ---: | ---: |
| Median pelvis turn at halfway | 14.2° | 61.2° |
| Median shoulder turn at halfway | 35.1° | 81.9° |
| Largest backward hip rotation during the plant | 18.2° | 0.0° |
| Trials meeting the midpoint and recoil limits | 0/30 | 30/30 |

The continuous W → S → W test with uneven steps and a 50 ms hitch in each braking stride passed. The [recorded entry phases](#sprint-reversal-snaps) stayed below the 25° calf limit at 50 Hz (22.61° and 23.02°). Across all 180 paths the capsule heading, center-of-mass heading and turn frames matched the baseline exactly. Every exported field matched for Snappy and Weighted. Local traces are `build/turn-facing/baseline.csv` and `build/turn-facing/final.csv`.

Matching, foot lock, directional movement, stress, bone trace, combat strafe and pack tests passed. The installed development DLL matches SHA-256 `1A72D959A5B111BC926F3CD3D6B6501ADF11B4CA1EDC45966903B82BD41C9F6D`. The release DLL compiled separately. Visual confirmation in Starfield remains open. Sprint on level ground with the camera steady, reverse with and without a brief gap between keys and watch the planted boot, hips and shoulders through push-off.

## Boost pack crash during pose release

December 20, 2026 · Steam 1.16.244.0

The log ended with a sprint jump, fall loop and boost pack handoff at 08:11:57.864. Trainwreck located the fault at `OSF Locomotion.dll+007B9BA` in the [previous development build](#standard-movement-builds). The release blend still marked the pose active after clearing the current clip to −1. The settings check then tried to read a flag 153 bytes before the clip array (−160 + 7). Both builds shared that lookup.

The driver now uses the clip returned by a successful sample for pose warping, frame timing and settings. All 23 native checks passed, including the boost handoff, freefall re-entry, landing and settings hold checks. The development DLL and symbols were replaced in MO2. The rebuilt four-file release archive retained the previous motion pack.

| Artifact | SHA-256 |
| --- | --- |
| Installed development DLL | `A9659445D096CFFD7D589F3E56F332B4796C53B783BEAA22646533297CC05F56` |
| Release DLL | `23A37B94BFF0EA69CEE26BA8E116539DAE2E5DF1E44A2364405D04E3DA406C1E` |

Live replay remains open. In third person, sprint and jump, let the fall begin, then boost. Check both a return to freefall and a boost immediately before touchdown.

## Standard movement builds

December 20, 2026 · `ce7a3ca` · [Manual movement checks](../MANUAL_TESTING.md#manual-movement-checks)

The development DLL, release DLL and packed workbench compiled. All 23 native checks and 105 Python tests passed. The packed skeleton test moved both wrists on run and sprint approaches with recording disabled. Tests also exercised directional takeoffs and landings, sprint steering, foot transfers in both banks and dedicated animation selection after a walk replacement.

The 513 existing slots retained their frame data and GLBs, including all 19 slides. The 72 appended slots matched the motion study. The release archive contains four files. Its databases match the installed development banks byte for byte (263 holstered clips and 322 combat clips). Both DLLs contain the same four wall poses. Only the development DLL contains F11 recording and wall trace fields.

| Artifact | SHA-256 |
| --- | --- |
| Installed development DLL | `F81D37C18919461DA3F128162774ED0C7C74207B6F436B3E49F3E159689ACA83` |
| Release DLL | `77FC8BA1CA355E8DD1B92AAC5A686EA136F146B4A474C7E998BE5AAAAEFAC324` |
| Release motion pack | `D0343E87C68487C84C1E7C2F552009A6E2FCCAF0D820C7210F8BC117EC514377` |

These are offline and deployment checks. In-game checks of wall contact and release, repeated footstep sounds, jump direction, sprint changes, both slide styles and F11 playback data remain open.

## Sprint reversal snaps

Compared `ae0a7e8` with `e9cd06c` on the local PC using two Responsive / Fast Sprint F11 recordings from December 20. The keyboard recording (`071855`) contains 156 frames and the camera recording (`072115`) contains 155. All new measurements below are offline. A fresh in-game visual check remains open.

| Event | Original recording | Original replay | Fixed replay |
|---|---:|---:|---:|
| S → W and W → S, peak left calf rotation per frame before IK | 31.05° / 29.23° | 31.26° / 29.13° | 22.64° / 23.02° |
| Right toe height change at sprint handoff, frames 16 and 106 | −4.69 / −4.58 cm | −4.69 / −4.58 cm | −0.42 / +0.12 cm |
| Left ankle travel during camera steering, frames 53 and 54 | 18.08 / 15.58 cm | 18.01 / 15.61 cm | 7.35 / 7.08 cm |

The keyboard recording starts mid-stride. The native test samples the sprint loop and pivot at 50 Hz from the two estimated loop phases (26.21 and 25.81) and recorded turn phases (24 and 23). A separate reconstruction using recorded hips, blend weights and frame times put the corrected peaks at 22.74° and 22.59°. The first change slows the fading sprint pose only when the loop is accelerated and the turn enters close to the plant.

The [foot replay](../WORKBENCH.md#offline-tests) starts at the recorded pose after warping, so it isolates toe clearance and foot release from changes to the entry blend. The largest toe drop from six frames before through five frames after each switch was 2.33 / 2.29 cm. The largest ankle step across camera frames 52–58 was 8.99 cm.

All 180 sprint paths matched the previous capsule heading, body heading and turn timing. All exported fields matched for Snappy and Weighted. Across 60 Responsive paths, mean peak toe drop at the turn exit fell from 4.62 to 1.01 cm. Peak ankle travel and toe drop over each complete path never increased. The existing 160 reversal and 40 camera cases passed.

All 21 native targets and four pose detector tests passed. All 8,052 body and 11,928 menu stop cases passed. The 26,518 samples in the [80 reference stops](SETTINGS_BASELINE.md#slow-snappy-walk-stop-correction) matched byte for byte. Local results are under `build/reversals`. The installed development DLL has SHA-256 `450152AE04F46A9C332E996E6784B6333C2D631FF72CAE40C18F3A63E19EAF96`.

## Combat slides

The Animations group now includes **Combat slides**, the 24th setting. All 21 C++ suites passed, including the slide handoff, weapon selection, native slide fallback and menu tests. Both DLLs compiled. The 80 reference walks and jogs reproduced the [previous trace](SETTINGS_BASELINE.md#slow-snappy-walk-stop-correction) byte for byte.

The native Settings row export showed an editable, default-on boolean with no restart required. The offline OSF Settings 1.3.1 store read all 24 defaults, saved both endpoint configurations with slides off, reloaded them in fresh processes and restored the defaults on reset. Local evidence is under `build/slide-settings`.

In-game verification of this control is pending. With Gymnastics rank 1, try all four combinations of **Combat slides** and **Combat footwork**. Sprint and crouch with weapons holstered and drawn. Check forward travel, the return to a crouch or run, a jump cancel and changes made during a slide. Reopen the menu and restart with slides off. The earlier menu captures below predate this control.

## Player settings

December 19, 2026 · Steam 1.16.244.0 · [Settings evidence and gaps](SETTINGS_BASELINE.md#complete-menu)

The original 23-setting menu and both actions reproduced the 80 reference stops and passed 8,052 weight-transfer and 11,928 movement and speed cases. The [combined release](SETTINGS_BASELINE.md#live-checks-with-the-complete-menu) passed 26 live checks for style changes, Custom jogging, jump ownership and reset. The [body-only live comparisons](SETTINGS_BASELINE.md#vanilla-speed-feel-in-starfield) used the earlier isolated build. Release sign-off is pending.

The [local Starfield checks](SETTINGS_BASELINE.md#local-in-game-menu-and-restart) covered the physical controller, keyboard, mouse, binding, reset and two process restarts. All 54 [Custom speed observations](SETTINGS_BASELINE.md#local-animation-review-at-the-limits) were within 0.8% of target. Weighted's early cadence difference settled. [Responsive profiling](SETTINGS_BASELINE.md#local-live-performance) measured 61.73 µs p95 at neutral and 65.30 µs at maximum. [Snappy’s slow walk correction](SETTINGS_BASELINE.md#slow-snappy-walk-stop-correction) reduced minimum-setting toe retreat from 14.21 / 15.93 cm to 0.18 / 0.20 cm in the two local side views. All 176 extra Responsive and Weighted traces matched their baseline, including two existing Responsive toe-drift failures at 30 Hz.

## Starborn powers

December 18, 2026 · Steam 1.16.244.0 · [Starborn workbench](../WORKBENCH.md#starborn-powers)

These tests exercise third-person player locomotion with the standalone packed release. The separate observer reads the Character Bus and live actor values. Each job uses an isolated copy of the test save. Relay evidence is under `../OSF Test Harness/artifacts/cloud-runs/<jobId>/`. The named cases and cleanup status are in `result.json`. The original event and movement samples are in `powers.bin`.

### Release results

Runtime `1eb4131` passed 213 checks across four runs. All 24 powers were cast using the power key. The runs matched the staged release DLL, motion pack and private observer. The harness removed the temporary profiles after all four runs. Replaying the recordings reproduced all four scores, including after the stronger vacuum speed check in `fce269b`. The original scorer was `eb1dde8`. Offline verification covered 19 C++ targets, 48 workbench Python tests and 21 feel tests.

| Suite | Checks | Relay job | Observations |
| --- | ---: | --- | --- |
| Movement | 102/102 | `38ca62499de84e09858308193de6174f` | The short dash took 0.80 s over 9.67 m at normal speed and 1.32 s over 9.76 m during Phased Time. The rank X ground dash covered 24.32 m. The slowed airborne rank X dash covered 22.99 m and landed. While strafing under Phased Time, Gravity Wave fired within 0.47° of camera yaw. |
| Stacking | 46/46 | `316fac96d3ce45c8afccccdaaa0faac9` | Rank V dash traveled 16.79 m normally and 17.24 m during rank X Phased Time. Moon Form held through movement and jump input at 0.60 simulation speed. The dash out of a reversal held its launch heading for 17.01 m while gravity was 1 G and oxygen was twice its baseline. Gravity returned to 0.25 G. |
| Casting | 54/54 | `66cda9b186a14955aec248d5164f5efc` | All 15 remaining powers consumed energy, fired, allowed travel and released the cast. Seven used targeted aiming. |
| Impacts | 11/11 | `05e588c6877846f9a3e1ab65edd5a0ac` | NPC Sunless Space and Gravity Wave staggered the player. Movement resumed after both and after Supernova. The direct Create Vacuum hazard spell reduced SpeedMult to 80 and the controller scale to 0.80. Median speed over the final 150 ms of matched input was 2.95 m/s under the effect and 3.69 m/s after recovery. |

Earthbound allowed jumping and landing from 0.25 G. From zero G it restored normal locomotion, released the cast on graph rebuild and yielded back to native zero G on expiry. The movement and stacking recordings showed no Moon Form drift and no rotation carried through the interior of any dash. The AI Create Vacuum launch and an explosion placed at the player did not confirm the slow in the isolated cell. Impacts instead applied the unmodified one-second hazard spell `Starfield.esm:04329A` repeatedly across the movement attempt.

| File | SHA-256 |
| --- | --- |
| Release DLL | `D7DC45B85F016857288ACDF9E7CECA23055E357D11A78CF60129DAC2836848FB` |
| Locomotion.ozzpack | `44FF5FEC4A73784F98A855B7293F000EC871969CC0E57812A319611208F352FE` |
| Private OSFPowerProbe.dll | `6B749CC423AF426127CC962AE50BA22EA4140207DAD5EA1AAD6EBBF666452772` |
| Private OSFPowerFixture.pex | `F63512976E8E3B9EA8AE26D7ADFE33ED869B541B0287F58F23B0F8F7063D5AAB` |

### Reproduced failures

- In discovery run `851a61a42e154f5bb5e6b6cda9d19243`, the short dash lost native ownership for 12 interior samples at normal speed and 44 during Phased Time. A matched clip resumed before CastEnd in both. The Phased Time cast itself lost eight samples. The counts compare only the common markers of the earlier route.
- In `bf56e3da806d4e81a07202fd794a9e90`, Earthbound from zero G rebuilt the movement graph without CastEnd. Locomotion retained the cast and exposed stale gravity. The handoff now handles InitializeMTGraph and reports zero gravity during the native float.
- After the camera turned during zero G, the long dash in `4c4d20bd24974d89879972451bde398a` reached the side of the lane. The revised test realigns the camera and requires tier-specific travel. In `97191e3cfacc49909aaaad57df3ce150`, strafing Gravity Wave during Phased Time fired 0.386 rad off the camera heading. The aim correction in `c8e0267b2d2a485d8b10d2430412a663` reduced that to about 0.01 rad.
- The medium dash out of a reversal in `0d2c3bb1b91d45a1afea1750da315d94` carried about 3.67 rad/s of prior rotation into the burst and stopped against the wall after 10.10 m. Clearing angular velocity in the movement filter alone reproduced the problem in `4a876487ccbd484ea8418b72ff8b36a7`. The scorer now measures rotation during the burst.

### Scope of incoming hits

The NPC and player spells are distinct. Forcing a companion to cast the **player** Gravity Wave at the player produced KnockDownStart, a 50% speed penalty and GetUp but no normal third-person recovery in `7de46140c39b4a1191e5837eb217e614` and `14c52f85447046b9898764eb5dfbcc8b`. The same airborne state persisted with motion matching and 360 movement disabled in `77b7977da33646799b8a261e485c21e8`. In diagnostic `de0a10d7633b402483bf48a11a355394` the independent third-person recorder stopped producing samples 0.90 s after the command even with the Locomotion DLL absent. It did not resume during subsequent movement and jump inputs. This cannot establish the character's pose or position after tracking stopped.

Those forced hits are outside the NPC Gravity Wave acceptance case. The reversed player Anti-Gravity Field and Gravity Well casts did not confirm an effect on the player. The reversed player Sunless Space produced a stagger without a confirmed freeze. The paralysis guard has native unit coverage. These diagnostics do not qualify player paralysis, every possible rank combination, NPC animation, projectile accuracy or visual quality.

## Release cleanup regression

December 18, 2026 · Steam 1.16.244.0 · runtime `d2f127a` · [Movement workbench](../WORKBENCH.md)

The test stage used the standard 198 holstered and 296 combat clips. No game behavior changed in the investigation. The release and packed workbench have different DLLs. The instrumented results establish movement and timing coverage on the workbench. The release runs establish the shipping path.

| File | SHA-256 |
| --- | --- |
| Release DLL | `01A690DC5127D1BB3DCF18D14573D83411DCECB942CDD07AC4157700CF2D955C` |
| Locomotion.ozzpack | `44FF5FEC4A73784F98A855B7293F000EC871969CC0E57812A319611208F352FE` |
| Packed workbench DLL | `D1B15C8E9CB8E755A65BD1417E70AF19CBAF72B03BD82A5875CC30616CBCB0AF` |

All 19 native test targets and 87 Python tests passed. The local evidence index is `build/live-clean-d2f127a/report.md`. Its `runs.json` ledger preserves original outcomes, cleanup, hashes and paths, including retries. Local run times below use the UTC time in the directory name under `artifacts/game-tests/20261218-*`. Relay evidence lives under `../OSF Test Harness/artifacts/cloud-runs/<jobId>/`.

| Case | Result |
| --- | --- |
| Release | Job `e3acf91b786b49a69db65de4159ec951` verified both banks and the rig in gameplay, all four directions and both reversals. Pack verification took 36.52 ms. |
| Animation | Local `192526-804`, `192646-654` and `192749-799` passed single-actor playback, both cast orders, peer retirement and combat recovery. Repeats on the workers loaded matching modules. Standalone combat also passed. |
| Workbench and stress | Local `193443-993` and `193637-752` passed at 120.00 FPS during reversals. Player-plugin p95 was 121.83 and 91.27 µs. Stress recorded 26,793 frames across all 18 markers. The +4.65 cm lock review matched 4.64 cm of existing actor lag. Zero controller movement and zero submitted motion on 110 locked ticks. |
| Wall and sprint | All eight wall and cargo checks passed in `011d597031af4fcabc908dd5d98a1481`. Media transfer was blocked. Isolated sprint circles passed at 100%, 150% and 225% in `16ea88cdd3e04cb1956c4dab747e7273`. |
| Travel and feel | All 27 speed measurements across Matched, FastSprint and Vanilla passed. Maximum speed and cadence errors were 0.34% and 1.10%. Each matched set used one save, harness and recorder. The aligned feel comparison covered all five repetitions for each setup. One vanilla reversal missed the approach minimum, so the full vanilla run was repeated. |
| Lateral and Neon | The trace-only repeats covered 12 lateral reversals each after incomplete image runs. Neon recorded four out-and-back pairs per mode on the same worker. Game-queue p95 was 17.25 ms vanilla and 17.22 ms Responsive. No GPU or presentation timing was measured. |
| Terrain | Local `192909-645`, `193127-261` and `194117-481` recorded all seven obstacles with vanilla movement, Responsive and Parkour. The first Parkour launch lost focus and stopped before the route. The retry completed a mantle and climb with no post-action drop. The 16.4 cm estimated capsule overlap during the mantle merits visual review. |

The 60 FPS stress pilot `17579aafbe094a0e812c92dbad808b05` exited six of eight flicks. Both misses occurred near X = 8.6 m. Marker 12 had 113 blocked wall frames. The same worker aligned to the lane in `7119348cf8a54b91a0877d4512527991` passed 8/8 with zero blocked wall frames. The local run and both high-rate runs also passed 8/8. At 60 FPS, 23 of 24 tap rests were shorter than the required 40 frames. The final five samples of all 24 met the stop thresholds. The 60 and 162–169 FPS runs remain outside the 114–126 FPS coverage gate. Slow circle reviews in the aligned runs coincided with wall contact. Keep the isolated and 120 FPS passes separate.

### Camera field verification

The [binding notes](../DEVELOPMENT.md#runtime-bindings-and-hook-order) point to the corrected OSF RE camera module. The [recovery probe](../WORKBENCH.md#release-review-captures) recorded the same save on the same worker with no Locomotion (`20acb0d8eafe43b08c7741a39cb9a468`, 6,972 samples) and Responsive (`34e9769d62744523976b669e8275aee9`, 6,836 samples). In screen-space orbit the target and current yaw were −1.235621 and 5.047565 radians, one turn apart. Zoom changed from 1 to 0 to 1 while both headings remained steady. The current heading stayed within 1.19° of the camera-root direction, including the drawn turn and aim. This is an observed range on these fixtures.

The first LAN quickload check incorrectly assumed that forward meant world +Y. The trace showed 3.284 m along the restored view and only 0.642 m of Y displacement. With the same one-metre threshold, `ac4775e4d66d4938ae819e8295458b3e` measured 3.288 m forward after F9 and 3.528 m backward after view and weapon changes. Quickload and first-person gaps are excluded from the third-person observations.

All 61 recorded attempts reported cleanup complete. Visual smoothness, a physical controller and the remaining [manual cases](../MANUAL_TESTING.md#manual-test-cases) still need separate acceptance.

## Private manual build

December 18, 2026 · Steam 1.16.244.0 · [Build and test steps](../MANUAL_TESTING.md#manual-movement-checks)

The manual development DLL from `1300996` has SHA-256 `6447D0E9F57EC5410CE902671656656D7BFD3DD008B3958331D2381D39C2A6DA`. It includes the wall guide and reads the [expanded private pack](#private-sprint-steering-and-foot-transfers). The packed workbench used in the live runs below has a different DLL and includes simulated input support.

All 19 native test targets and 83 Python tests passed. Rebuilding the jump, ground and combat packs reproduced all three hashes. The wall guide also rebuilt byte for byte. The 228- and 252-clip jump replays, sprint curves and foot transfer checks against the expanded banks passed.

### Holding forward against a wall

The manual F7 recording ending at 11:19:58 contains 1,903 frames over 25.42 seconds. At 1.08 s the player ran about 14.5° off the wall normal, stopped and kept holding forward. The left and right wrists reached just 1.08 and 1.14 m. Both reached about 1.35 m on the approaches near 5.9, 9.3 and 11.4 s. The original hand check required an angle under 11.5° even after movement stopped.

Private change `6a589ab` uses the measured movement along a tall wall to recognize a stopped approach up to 18.2° off normal. The movement controller is unchanged. The original F7 trace lacks exact probe hits, final blended foot contacts and sound events. An offline replay used the recorded positions, simulation intervals, input and commands, a flat wall at X = −14.94 m and the primary clip’s contact curves. With wall position varied by ±2 cm and the touch bit simulated both ways, all ten variants qualified the first reach at 1.18–1.20 s and preserved the three previous reach start times. Two possible extra footstep events at 1.22 and 6.05 s disappeared. Three steps across two moving glances remained.

The private manual DLL from `ebce686` has SHA-256 `BA6CE701BF8F866F3F27EB58367C4C1EFE247F5DE1271A0101A57BB3CA20F33C`. It adds [F7 wall and footstep counters](../MANUAL_TESTING.md#manual-movement-checks). Both private targets compiled. All 19 native targets, the manual CSV check and 83 Python tests passed. RC4 and the expanded pack are unchanged. The new pose and the reported repeated sound during a sustained hold still need live verification. Evidence is under `E:\OSF-Private\wall-audio-20261218`.

### Manual sprint reversals and diagonal input

In the 11:23:20 F7 recording, holding a fixed diagonal produced straight sprinting once the body aligned. At 7.56 s the player switched from W+A to W+D while panning the camera. By 7.61 s the requested direction was about 120° from the visible heading and the sprint reversal won. The angled sprint loop played for eight samples at 9.08–9.17 s. No Diamond played. The 11:26:59 recording captured jumps without sprint. The fast spin there occurred above ground.

The 11:23 trace also showed the right toe moving 35.2 cm in 44 ms at 10.35 s, within 2.5 cm of the floor. Sprint had just ended and the jog reversal used clip 58. At 18.67 s the toe travelled 20.7 cm in 49 ms as support faded during a held-sprint turn. The latter is a separate observation. Both recordings predate the manual wall and pivot updates.

Private build `04a7528` handles a fading sprint during a jog reversal. DLL SHA-256 is `89929777BA0C350A3065BA8E2A073777875257DC532E30BC6E35EB1DF204C1CC`. Steering and crossover selection are unchanged. All 19 native targets and 83 Python tests passed, as did the sprint selector test using the expanded holstered database.

Offline tests used the installed 252-clip holstered bank. Replaying the original inputs from rest picked the other lead foot at 10.30 s. For a controlled comparison, 96 diagonal reversals varied direction, approach duration, release gap and frame rate. The score measures horizontal toe displacement over 30–50 ms with toe height at most 25 mm and ankle height at most 125 mm. Peak displacement fell from 53.1 to 15.1 cm, with 54 cases improved and 42 unchanged at millimetre precision. All 17,688 rows matched for position, speed, visual and capsule heading, clip, phase and blend weight.

During the blend, the median longest interval with both toes above 5 cm rose from 50 to 67 ms. Check for a hop, remaining toe sweep and contact timing in game. Live verification remains open. Raw evidence and replay scripts are under `E:\OSF-Private\sprint-rotation-20261218`.

### Held sprint reversals and diagonal crossovers

The 11:45:13 manual recording caught the right toe moving 21.5 cm in 49 ms on W→S. The support ankle released as the body turned ahead of the clip. The correction keeps the world pin within leg reach and redirects the fore-aft stride into the exit. Movement and turn selection still use the original steering.

Using the same private pack, 192 offline replays varied axis, direction, stride, neutral gap and update rate. Peak low-toe displacement during rotation fell from 30.4 to 5.8 cm. All 41,792 frames matched for position, speed, capsule and visual heading, clip, phase and weight. A further 60 interruptions with stops, cuts or another reversal matched on movement, heading and clip timing. The manual input replay from rest chose the other lead foot. Its two peaks fell from 28.9 and 27.4 cm to 4.4 and 3.8 cm.

The local MO2 watcher ran a disposable standalone profile on Steam 1.16.244.0. Each run recorded eight held sprint reversals and four diagonal crossovers. The same 252-clip holstered bank was active throughout. Both direct crossovers worked on the baseline. A pause of about 100 ms on W selected a 90° turn in both directions. With `b2a0f1e` the two delayed swaps also selected the directional crossover.

In the first corrected build (`0a2b85f`), all eight 180° turns selected the turn on the first opposite sample. A brief stop selection during the neutral gap cleared immediately on both builds. Median time to reach 0.25 m/s in the new direction was 437 ms before and 433 ms after. A separate W+D to W+A crossover showed 13.8 cm of toe travel across the first loop plant.

The final private build (`6566b39`) anticipates contact only on a low boot during a sprint crossover or its handoff. All four crossovers entered 41–42 ms after the new diagonal was first sampled, including both 108–109 ms gaps. The direct right-to-left crossover's peak low-toe displacement fell from 10.7 to 2.4 cm. The delayed right-to-left exit still moved 10.7 cm in 42 ms during the first regular sprint stride.

| Held reversal | Baseline peak toe travel | Final peak toe travel | Baseline peak ankle travel | Final peak ankle travel |
|---|---:|---:|---:|---:|
| W→S | 8.8 cm | 5.4 cm | 7.3 cm | 3.0 cm |
| S→W | 18.2 cm | 3.8 cm | 14.6 cm | <0.1 cm |
| A↔D, short approaches | 27.0 cm | 4.4 cm | 23.5 cm | 0.7 cm |

These are independent maxima during rotation using the [low-foot test](../MANUAL_TESTING.md#manual-movement-checks). Neither 1.23 s lateral approach had a 30 ms window with the ankle below 125 mm. With the 170 mm heel-rise check, all eight trials had coverage and peak toe travel fell from 27.0 to 6.2 cm. Quarter-speed review showed the support foot staying in place through the body turn with some toe rotation. Both builds selected the turn on the first opposite sample in all eight cases. No stop followed that input. Median time to reach 0.25 m/s in the exit direction was 454 ms in the final run, 17 ms above baseline. Approach speeds varied between live runs. The identical offline inputs reproduced the original timing.

Separately, releasing all movement keys after the delayed crossover led to a low foot sweep in Sprint_Stop. Peak toe travel reached 29.2 cm in the final recording and 29.6 cm before the contact adjustment. This occurs after input release and remains open. These local tests cover flat ground, a holstered player in a spacesuit and a steady third-person camera. They do not establish behavior on slopes, in combat or with another animation provider.

All 19 native test targets and 83 Python tests passed. The expanded sprint selector fixture passed. Mean / p95 player time was 83 / 109 μs before and 74 / 113 μs after, one capture each. The camera recorded 93–97 frames/s in the baseline and final runs. Three earlier launches stopped during camera setup with a modifier held. They contributed no motion scores. The watcher removed every temporary profile. The RC4 archive, DLL, pack and four archive members verified unchanged.

| Private artifact | SHA-256 |
|---|---|
| Baseline packed workbench | `A69255D10998236AB1A760CC932E9036DAD1381C3D53205DEC9AA33318DF4A48` |
| Final packed workbench tested live | `7CB51ECA0BC7357422DC6CA3C96A30F55ED0FAC2E284A5BA52AF634C5E08CF61` |
| Development DLL installed in MO2 | `5045E806EADD19CA48B31C4E9E7B6EBA9891362777B5C082391D1847439D9E32` |
| Shared pack | `99EB7BE82E2E641F38B2A1F8FCCD11BAF8C3532EB9AE6ACC79D4EB082B24F0E8` |

Raw evidence lives under `E:\OSF-Private\sprint-hold-20261218`. The folders `base`, `updated` and `crosscheck` contain the baseline, first correction and final recordings. Use `live.csv` for the before/after measurements and `axial.mp4`, `lateral.mp4` and `diagonal.mp4` for synchronized 0.25× comparisons. Each video has a CSV mapping output frames to source frames and telemetry. The installed DLL and PDB were checked against the private development build. The live tests used the separate instrumented workbench.

### Sprint reversal leg clearance

December 18, 2026 · Steam 1.16.244.0 · local packed workbench, flat floor, holstered spacesuit. Both live runs used the same private 252-clip bank. The comparison covers eight held reversals and four diagonal crossovers. The watcher removed its temporary profile.

The previous boot-travel check missed crossed thighs. In the baseline recording five reversals brought the thigh centerlines within 1 cm. During S→W at +542 ms the minimum distance between the two hip-to-knee segments fell from about 23 cm before foot locking to 1.84 cm after it. The right knee crossed to the left of the left knee along the hip axis. These measurements describe the skeleton. They do not measure suit thickness.

The first revision paired an outside-foot pose with the matched braking phase and blended 20% of the recorded yaw into the steered turn. The ¼-speed comparison aligns the two runs to the first opposite input sample. At +542 ms S→W clearance reached 23.12 cm. Seven of eight reversals kept the knees ordered from +100 to +920 ms. The first A→D still crossed at +667 ms. All eight selected a turn on the first opposite sample with no subsequent stop. Median time to 0.25 m/s in the new direction was 454 ms before and 462 ms after. Approach speeds varied. Peak toe travel over 30–50 ms during rotation was 5.39 cm before and 4.94 cm after with a 125 mm ankle ceiling. Raising the ceiling to 170 mm exposed a 14.85 cm S→W sweep at +608 to +650 ms. This revision failed visual qualification.

`43b8fb4` also pairs the pose when replacing an interrupted blend and raises the forefoot as the pin releases. All 19 native targets, 83 Python tests and the expanded sprint selector passed. In 192 packed replays (41,792 frames), speed, position and capsule heading matched the baseline. The visual midpoint shifted by −22 to +33 ms. Minimum signed knee separation was 10.4 cm. Peak low-toe travel was 4.3 cm with the lower ankle ceiling and 5.0 cm with the higher one. In 60 interruptions position and speed matched, with some different exit poses and up to 1.6° of stopping heading difference. Replaying 16 recorded inputs individually kept the knees ordered. Replaying all markers as one continuous sequence accumulated position differences across scenarios. Neither replay models every live interruption.

The first revision's M01 A→D recording showed crossed knees from +591 to +767 ms. At +650 ms the thigh centerlines were 23.12 cm apart before foot locking and 1.14 cm afterward. In a subsequent local run of `43b8fb4` they stayed 23.12 cm apart at that point. However, the airborne ankle traveled 26.77 cm in one 7.94 ms sample during the initial foot change. This run also had a 583 ms gap in the M10 video ending 2.42 s before the diagonal input.

`773d1d4` preserves the normal entry blend duration when the replacement pose changes the leading leg during an interruption. The final local run recorded 12 scenarios at 93.8–95.5 fps with a maximum video gap of 20.84 ms. All 19 native targets passed. The workbench removed its temporary profile.

- M01 peak airborne ankle travel fell to 16.08 cm in 7.96 ms. At +650 ms the thigh centerlines stayed 23.12 cm apart through foot locking. During the 392 ms measured plant the support toe moved at most 2.2 cm from its initial position while the body turned 101°.
- Over the first 1.05 s of all eight reversals the minimum thigh centerline separation was 22.55 cm and the minimum signed knee separation along the hip axis was +16.43 cm. All turns started on the first opposite sample. No stop followed it. Median exit time was 450 ms versus 454 ms on the baseline. These are independent runs with different approach speeds.
- With the 170 mm ankle ceiling, peak toe travel over 30–50 ms was 1.34 cm laterally, 4.68 cm W→S and 6.71 cm S→W. The stricter ceiling covered only the axial turns. S→W still had 8.79 cm of ankle travel in the wider check. All four diagonal crossovers triggered. The delayed right-to-left crossover still showed 10.36 cm of low-toe travel during the return to sprint.

The manual build and matching symbols were installed in the development mod and verified by hash. The INIs and motion pack were unchanged. Live measurements used the instrumented packed workbench. RC4 archive, all four members, DLL and pack verified unchanged.

| Private artifact | SHA-256 |
|---|---|
| Live baseline | `7CB51ECA0BC7357422DC6CA3C96A30F55ED0FAC2E284A5BA52AF634C5E08CF61` |
| First live revision | `071B7198FFCC36AAB194D8882DDC0EBBD4ABAD09DA898AD5279DBDB73E2AC79E` |
| Intermediate packed workbench | `140478C7B4BEB2951629739C5FDB9330D7FA75876521D675A46533D6FE417C64` |
| Final packed workbench | `957E88119BC146CF3CA1FEF6C9EFCE4A9D4EE92681F6E128B3C967766A847AB9` |
| Installed manual build | `6DC8AD97613D43038C451442820FB26ADAB8AE695A19E882298AB03BA89E5173` |

Private evidence in `E:\OSF-Private\sprint-knees-20261218` includes the raw runs in `base`, `knee20`, `plant` and `stride`, packed replays in `unload`, and the deployment receipt in `stride`. The comparison videos and frame indexes at the top level compare `knee20` with `stride`. See `A-to-D.mp4` at 3.4 s for M01.

## Remote review and media delivery

December 18, 2026 · Steam 1.16.244.0 · [Recorded workbench](../WORKBENCH.md#review-synchronized-video) · Test Harness `ba047fa`

The remote worker ran a private packed development build. Its workbench DLL starts with SHA-256 `9df06fc8d52e` and the pack with `99eb7be82e2e`. These checks cover the recording workflow. They do not qualify the private movement changes for release. The RC4 ZIP, DLL, pack and all four archive members still matched the baseline below.

During run `7e3762f4a6744cccbc1197bbed1f7e70`, the worker delivered a previous recording while Starfield recorded sprint A → D, D → A, both lateral jump starts with changed landing direction and a sprint wall stop. All four transfer parts and the receipt finished within the gameplay job. All five movement and capture checks passed. The 1080p recordings contained 2,516 frames at 117.27–119.75 FPS. The largest full-clip gap was 20.85 ms. The nearest of 6,298 telemetry samples was within 3.70 ms of each video frame. The harness removed the temporary profile.

Both turns began on the first sampled opposite input, with no stop clips while that input was held. Mean game FPS was 157.79 during transfer and 157.97 in the earlier recording. The respective p95 frame times were 7.362 and 7.385 ms.

After restarting with watcher 1.1.1, run `64c5429a0b7b4d8cbf1fa2cc47d8e8ec` passed all five markers again. The receiver verified 115,550,438 bytes. The player decoded 2,509 frames at 117.49–119.69 FPS with a maximum gap of 21.04 ms. Each frame was within 3.88 ms of a telemetry sample. The harness removed the temporary profile. Playback, seeking and frame stepping passed across both runs and the earlier recording.

The timing comparison used fresh local caches and the same five original video files from `81b0c55907244dcfb7a2da52f284ee50` (108,866,204 bytes). Each duration includes submission, delivery, hash verification and acknowledgment.

| Remote worker | Elapsed | Total wait between parts |
| --- | ---: | ---: |
| Original queue, idle | 74.32 s | 9.48 s |
| Dedicated queue alongside another job | 53.49 s | 0.27 s |
| Dedicated queue during Locomotion recording | 55.56 s | 0.26 s |
| Dedicated queue after watcher restart | 53.38 s | 0.34 s |

These are individual observations. Network conditions and concurrent work varied. The receiver resumed the four original jobs after interruption at 32 MiB. It also repaired a truncated local part and video, and replaced a cancelled part while reusing the other three. The watcher blocked a missing result and an 81 MiB evidence fixture, retained both originals and returned the available logs. The LAN worker was offline by request. Its upgrade and live recovery remain untested.

## Remote Testing with synchronized video

These runs used the original transfer queue before the [dedicated queue upgrade](#remote-review-and-media-delivery).

December 18, 2026 · Steam 1.16.244.0 · Private standalone development workbench · Matched speeds · Responsive

Both workers replayed A → D, D → A, left and right jump starts with a late change of direction, and a sprint wall stop. Standard controls passed five movement checks on each worker. The frozen RC4 ZIP, release DLL, pack and four archive members matched their original identities. Test content came from the separate private study below.

| Worker and mode | Job | Motion | Recording | Recorded FPS | Worst gap |
| --- | --- | --- | --- | --- | --- |
| LAN Visual | `fb45b5bb6fee4d98ae4cefd87cb4b449` | 5/5 | 5/5 | 60.00 | 16.67 ms |
| Remote Visual | `12e7ac524b4140329920f36549ff3e1f` | 5/5 | 5/5 | 58.79–59.36 | 28.22 ms |
| Remote Precision | `81b0c55907244dcfb7a2da52f284ee50` | 5/5 | 5/5 | 118.13–118.75 | 20.86 ms |

The three recorded runs delivered 15 verified clips in 12 independently retrievable parts. All 4,747 frames decoded and mapped to controller samples within 3.68 ms. The LAN transfer resumed after the controller app restarted. An offline recovery drill also reconstructed all five Precision clips from cached parts after truncating disposable copies. Event time is local to each worker. Timing uses the controller QPC column because the movement filter yields during flight. The nearest sample difference does not measure presentation latency.

During the six recorded reversals, the sprint turn began on the first controller sample showing the opposite input. No stop clip played while the opposite key was held. The wall layers reached full weight with sprint take 4 on LAN and 3 on remote. The jumps rose 1.33 m. For the left jump, LAN chose a right landing while remote chose a backward landing. Exit input at touchdown measured 126.81° and 140.42° relative to the visible body on LAN Visual and remote Precision respectively. This agrees with the controller's 135° side/back boundary. The movement code and assets were unchanged.

Mean game FPS and p95 frame duration were 60.00 and 17.023 ms for LAN Standard, then 60.00 and 17.157 ms for LAN Visual. On remote they were 167.58 and 6.557 ms for Standard, 159.67 and 7.220 ms for Visual, and 157.97 and 7.385 ms for Precision. These short traces differ in duration. Use the uncaptured control for performance claims.

Earlier blocked results remain in the evidence. LAN had two long pre-roll gaps on the first complete 60 FPS attempt. A later modifier conflict preserved two reversals, leaving that job incomplete. Another attempt stopped on the storage check. Remote Precision initially delivered about 52 FPS and then about 102 FPS. Removing the default capture interval and preserving sampling phase on the 144 Hz display resolved those timing failures. A file-sharing failure returned two early clips without a usable trace. They have no synchronized score.

Raw jobs, local verification receipts, independent score tables, contact sheets and the offline viewer are under `E:\OSF-Private\remote-media-20261218`. See the audit README there for job IDs and limitations. This evidence qualifies the private review route only. It cannot establish exact toe contact, rendering latency or the release candidate's visual quality.

## Private sprint steering and foot transfers

December 18, 2026 · Steam 1.16.244.0 · Matched speeds · Responsive · Cloud Test Relay

**Development only.** The separately staged workbench adds two angled sprint strides, four diagonal changes, ten shuffles and eight foot switches. The 18 foot transfers also appear in the combat bank. The motion controllers still own direction, speed and cancellation. Sliding remains separate.

| Private component | SHA-256 |
| --- | --- |
| Instrumented DLL | `9DF06FC8D52E9DA48AC92DFEB0F5A0B3F8ED65B1D55EF3298F8BA9CE376CE1BD` |
| Combined pack, 252 holstered and 314 combat | `99EB7BE82E2E641F38B2A1F8FCCD11BAF8C3532EB9AE6ACC79D4EB082B24F0E8` |

RC4 and the [prior private baseline](#private-wall-stops-and-directional-jumps) were preserved. The expanded pack rebuilt byte-identically. All 19 C++ test targets and 76 Python tests passed with the actual rig and motion fixtures. The private MMDB replays exercised all 18 transfer sources in both banks and all 30 directional airborne additions. Asset reachability does not establish in-game selection.

The earlier pilot missed both diagonal changes despite a green job. The revised selector recognized the input before the ordinary turn committed. It requires continuing camera or stick steering for a bend, samples the crossing when the feet are already changing lead and excludes lateral transfers during a lowered-weapon 360 turn.

- **Sprint.** Remote jobs `d8d0d2cd7e944f82b591df39f1e86034` and `2f1a3cd6254d4b418c91f13296e6d9a1` used identical inputs. Final targets 5.98, 8.97 and 13.46 m/s passed. Both diagonal changes selected once, for 578 and 542 ms. Command alignment changed from 334 to 336 ms and 329 to 335 ms. Velocity alignment changed from 334 to 349 ms and 335 to 348 ms. The control briefly braced in the second window. These are individual observations. Player p95 measured 138.50 and 132.66 µs. There was no GPU presentation trace.
- **Foot transfers.** LAN job `bb172c976b374ae6b81aef903e832bcf` passed the six standard combat checks with native weapon ownership in all 1,025 scored samples. Additional markers recorded 296, 302, 310 and 312. No lateral transfer restarted after lowering. Remote job `789f5168b0e24f4bad74c7dd0a59882e` passed the six checks, retained native weapon ownership in 2,979 scored samples and recorded six more shuffles on 297 and 298. All ten observed transfers changed lead once, using six of the 18 variants. Remaining variants include all running switches and both forward walk takes.
- **Stress.** A pilot collided with cargo on marker 10 and hit the old 36,000-row telemetry limit in marker 18. The private recorder now allows 72,000 rows. With a calibrated camera the remote rerun captured 36,929 rows across all markers and the affected sprint reached 5.98 m/s. The 166.91 FPS reversal segment missed the 120 FPS ±5% requirement. The final LAN job `25a175e8edec45d8a1481f47a385052b` recorded 13,357 rows and all 18 markers. Its three sprint circles passed. At 60.00 FPS, frame rate and tap coverage were blocked. All 24 tap requests and settled releases were present, but two holds and 23 rests fell below the scorer’s frame minima. A 4.91 cm backward step at marker 10, frame 7683, remains under review on existing clip 59. No new motion or wall response was active there.
- **Quality limits.** The final remote A-to-D trial selected the existing clip 72 with 720 mm of low ankle movement over 50 ms. The new right-to-left diagonal reached 363 mm against 374 mm on the control. Ankle height alone cannot verify a sliding toe. Recheck with synchronized toe heights and close-up footage. The sparse screenshots included an aiming view that excluded the feet. Unobserved variants, physical controller, other presets, OSF Animation and Parkour combinations remain open on this build.

**Remote Testing.** Use it for development and inspect the returned files. A reported pass lost all raw evidence when a 131,127,940-byte archive exceeded the 80 MiB cap. That attempt remains unverified. Reducing the burst delivered the replacement trace. Require evidence and cleanup, classify review flags separately, pin fixture and frame rate and assert the requested clip families before release decisions. Use elapsed time for tap coverage. All four runs of the final binary returned hashes, cleanup records and raw traces. Across the four jobs, 49,259 rows cover 67 marker windows with 10 of 24 new clips observed. The shared runner was left unchanged.

The private study folder is `E:\OSF-Private\ground-20261218`. See `README.md`, the per-marker viewer in `index.html`, `receipts.csv`, the original job folders in `evidence` and the offline scorer `rescore.ps1`. This is outside RC4 qualification.

## Private wall stops and directional jumps

December 18, 2026 · Steam 1.16.244.0 · Standalone packed workbench · Separate from [RC4](#rc4-private-sprint-reversal-qualification)

| Private component | SHA-256 |
| --- | --- |
| Instrumented DLL | `2D15BCC6DBDF331CB2115D1F60CB7646FB075D46A4EA01CDA24745D011ED2E77` |
| Combined motion pack | `CAA0F17B901CCDD1D0D74410346C1BC2B571CE131160E774A2F6F3B133B46598` |

The private pack appends six directional jump starts and 24 landings. Readback verified the original 198 holstered entries and pose rows, their serialized animation prefix, both additive sections and the 296 combat clips. The production reader loaded 228 holstered and 296 combat clips. A repeat build reproduced the pack hash. The RC4 player ZIP and all four members still match the recorded release stage.

Offline tests passed on all 17 C++ targets and all 76 Python cases. The airborne replay also passed against the actual 228-clip bank, reaching all 30 new selections. The long sprint pivot reproduced a sliding toe with the previous correction limit. The revised test passed for both feet at 30, 60, 120 and 144 Hz.

Live keyboard tests recorded 24 jumps at normal gravity. All 48 takeoff and touchdown choices agreed with body-relative input, retained trajectory or the stationary fallback. The game used 12 nonforward starts and ten nonforward landings. Median time to rise 2 cm was 12.8 ms. No jump replayed a start or engaged the wall overlay. Heavy impacts and directional walk exits have offline coverage only.

In 18 matched sequences against the previous private workbench with the RC4 pack, the median input-to-rise change was +0.23 ms. The largest increase was 7.16 ms. Median distance travelled over the first 350 ms after landing changed by −1.16 mm. Six additional late turns have repeatability coverage on two directional builds only. The expanded control produced no game receipt when the watcher stopped.

All 12 straight wall stops reached idle within 91.7–116.8 ms. All nine exits cleared blocking on the first away-input sample. Time to move 10 cm changed by a median +1.55 ms versus the earlier private build, with a range of −5.04 to +12.85 ms. All three runs maintained forward and backward wall slides. On the mixed route, the largest change to 10 cm versus the archived RC4 player ZIP was +1.12 ms.

During 20–150 ms after reaching the last centimetre of travel, peak low support-toe travel in any 50 ms window was 1.7 mm. Nine contacts had at least 50 ms below the 25 mm height threshold, two had shorter intervals and one had none. Including the initial deceleration, peak travel was 25.3 mm. The repeated long-pivot approach needed only 43 cm of correction. Its exact previous saturation was covered by the offline test. Stride phase differs across live repetitions.

The 13 equipment and traversal scenarios passed movement, release and ownership checks across three outfits, two oblique walls, two corners, four weapon states, a 2.33 m native mantle and a 1 m platform. The lowered Grendel still intersects the wall. Starfield owned the arms for all 271 samples of that approach, with no private hand or step correction. An earlier interrupted camera setup lost foreground focus and is excluded.

Local evidence lives under `E:\OSF-Private\wall-jump-20261218`. See `index.html` for synchronized playback, `README.md` for results, `METHOD.md` for definitions and `rescore.ps1` to repeat the analysis. This study does not qualify a new player release. A physical controller, low gravity, boost, OSF Animation handoffs and OSF Parkour integration were outside this live pass.

## RC4 private sprint reversal qualification

December 17, 2026 · Steam 1.16.244.0 · Fix `6ec3ac8` · [RC3 baseline](#rc3-second-pc-qualification)

### RC4 candidate and scope

RC4 keeps v1.0.0 and the verified RC3 motion pack. The original kit and RC3 player package remain separate. The local loose motion database differs from the kit, so the private stage pairs the new release DLL with the original packed assets. The INI and settings schema include the Weighted wording correction in `f098bb5`. The ZIP contains only the release DLL, pack, INI and schema. The private workbench DLL, probe and symbols stay outside it.

| Artifact | SHA-256 |
| --- | --- |
| Private RC4 ZIP | `C3D15648F23F4F87EBD98C5EBA310AC6A24013DBD1EE6E0F6EACE4FAB94A18D6` |
| Release DLL | `F11D2D93C55CF9941F5FC179E61D56F12970FB325927E9EA922F3660730FBD16` |
| Motion pack | `1F76E585B7237C50707C1D7FDE0410B666B3B3A5A53911C29CA703A20E57F0A0` |
| Packed workbench DLL | `431C523FE50CCD7F3767AC9AB206F5E60561E120755C4858B5ECF690DD039A5E` |

### RC4 sprint reversals

**The P2 floor scrape did not reproduce on RC4.** The outgoing sprint and incoming 180° pose could bring the braking foot to the ground before the plant. RC4 uses the braking apex contact to give just that foot clearance during the blend. The correction fades as the lock engages. Travel, steering, clip selection and input timing are unchanged.

The two accepted RC4 captures (`224438-999`, `225842-773`) contain 2,635 timestamped images and 15,603 external samples. They repeat the 32 RC3 timings on the shipping DLL with Responsive and Matched. Normal speed, 1/8 and 1/16 replays show the boot clearing the floor and settling. The varied approach used a larger capture window on RC4. The replay adjusts the crop for framing and repeats actual frames. Each scored turn had less than 0.001° camera yaw variation.

| Observation | RC3 | RC4 |
| --- | ---: | ---: |
| Sustained low sweeps by the [original test](#sprint-reversal-follow-up) | 12/32 | 0/32 |
| Largest horizontal toe travel over 50 ms with ankle below 12.5 cm and toe below 1.5 cm | 48.61 cm | 6.00 cm |
| Maximum ankle displacement 220–320 ms after switching, same 12 affected pairs | ≤1.3 cm | ≤1.3 cm |
| Median time to reverse travel | 457.5 ms | 450 ms |

The median paired change was 0 ms. Thirty pairs were within 20 ms. D to A reversed 140 ms earlier after a 1,040 ms sprint and 48 ms gap, and 35 ms later after 1,280 ms with no deliberate gap. The test targets selected stride phases and cannot estimate gameplay frequency. Joint heights do not measure sole pressure.

With identical inputs and the same local loose assets, replay programs built from `4775d10` and the fixed source agreed on every recorded X/Y position, speed, heading, body angle, clip, phase and blend weight across 58 comparisons and 13,311 frames. Moving the 1,040 ms switch one 120 Hz tick changed the support foot and shifted peak travel by 158 ms in **both** builds. This shows sensitivity to the incoming step. The exact live clip in the shipping runs is unknown.

Four varied captures were excluded for a camera turn, late recording start, held modifier and window resize. The successful retry started the recorder 180 ms earlier relative to the 800 ms sprint. A separate release session (`233825-104`) covered 12 turns and 360 screenshots. Jog reversals took 265–370 ms, sprint 350–460 ms. The largest heading step was 3.45°. No obvious body snap appeared.

### RC4 regression results

All 16 native targets, 24 workbench cases, 36 stress cases and 76 Python tests passed. The 40 new full-body turn trials cover both directions and four update rates. Disabling the correction reproduced 11 failures. Re-enabling it passed all 40. Separate checks cover ambiguous support, non-sprint turns, slope state and both ends of the blend.

| Route | Run | Observation |
| --- | --- | --- |
| Packed release | `225452-052` | Both banks and rig bound. Four directions and both reversals passed. |
| Animation and multi-actor | `225543-794`, `225636-804` | Shared hook, playback callbacks and recovery passed. Both cast orders released and the peer retired. |
| Workbench | `230201-050` | Six movement cases passed, including simulated stick, camera, jump and lock recovery. |
| Sprint circles | `230515-824` | 100%, 150% and 225% passed at 1.48–1.49 rad/s. No overspeed or steps below half speed. |
| Combat alone and with Animation | `230631-356`, `230739-949` | No unexpected owners in 2,078 and 2,086 lower-body samples. All 88 playback samples yielded. 76 moving samples followed handback. |
| Stress | `230852-689` | All 18 markers completed, 26,738 frames. 12 moving turns, 12 early releases, 12 overlap exits, 24 taps and four airborne turns recovered. No unexpected locks, backward steps over 1 cm or short steps followed by catch-up. |
| Recovery | `234042-087` | Quickload restored movement on the first press. Camera, draw, aim, shot (20/85 to 19/85), reload (20/84), holster and scanner images verified. |
| Gym and Parkour | `234207-456`, `234412-298` | Both covered 2 m stairs, ramp, low box, rail, corner, deck, stack and retreat. The native ledge grab and climb reached 2.33 m. Parkour mantle and climb completed with no skipped frames or post-drop. Mantle reported 19.1 cm capsule overlap at the edge and zero head overlap. |
| Neon and vanilla control | `234619-472`, `234748-631` | Four paired passes each. Game-queue p95 9.60 / 9.54 ms, p99 10.21 / 10.18 ms, maximum 12.87 / 10.73 ms. No interval over 50 ms. |

Stress plugin time averaged 42.03 µs with p95 66.47 and p99 96.42 µs. Reversal telemetry sampled at about 120 Hz. The three sprint stop frames and eleven jog stop frames around switches occurred only during neutral input. Every first opposite command entered a moving turn.

Two stress observations required review. During the movement lock the controller moved 0 cm and submitted zero motion across 110 locked ticks. The 5.54 cm actor step matched the predicted lead correction within 0.02 mm. Five controller steps on the 100% circle fell below half speed during wall bracing (frames 23711–23719). No sprint pivot was active. The isolated circles above were clean.

### RC4 wall contacts

The wall animation check failed in all three RC4 sessions. All 12 impacts blocked travel and maintained the brace, with no blocked frames on exit. Every run passed both slides, cargo and retreat. No actor or scene root stepped back more than 1 cm.

| Packed workbench | Approaches meeting the animation deadline | Late samples by approach |
| --- | ---: | --- |
| RC4 `230349-808` | 3/4 | Fourth approach (jog), 2 frames |
| RC4 `000124-147` | 2/4 | Sprint, 5 frames and final jog, 2 frames |
| RC4 `000248-790` | 3/4 | Second approach, 1 frame |
| RC3 `000420-569` | 3/4 | Fourth approach, 2 frames |
| RC3 `000544-450` | 3/4 | Third approach, 1 frame |

At rest the scorer requires a stop or idle from 160 ms after collision. On the four late RC4 approaches a forward start had been selected 67–100 ms after contact, just before the wall block. Idle took over at 175–208 ms. The observed 100–108 ms between start and idle is consistent with the holstered clip switch cooldown. No pivot was involved. The two fresh RC3 controls used the same pack, capture tools and settings with the original instrumented DLL. The earlier RC3 run `210113-135` passed all four approaches. See `wall-window.csv` for all 24 contacts.

### RC4 travel and input response

The [travel course](../WORKBENCH.md#compare-steady-travel-speeds) covered 81 plugin legs on the shipping DLL. Each row uses three runs per gait per preset. The control without Locomotion was `235840-811`. After a shared harness rebuild, the runner used a private copy of the same observer and harness for scoring. The earlier control `224019-205` had a different harness hash and is excluded.

| Speed profile | Snappy / Responsive / Weighted | Walk (m/s) | Jog (m/s) | Sprint (m/s) | Max speed error | Max cadence difference |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Matched | `231620-682` / `231330-137` / `231924-539` | 1.679–1.681 | 3.805 | 5.940–5.953 | 0.67% | 1.38% |
| FastSprint | `232511-619` / `232228-346` / `232755-115` | 1.679–1.681 | 3.806–3.812 | 7.699–7.708 | 0.67% | 1.10% |
| Vanilla | `233313-978` / `233037-811` / `233549-853` | 1.083–1.084 | 4.969–4.976 | 7.699–7.707 | 0.67% | **2.53%** |

All 27 speed medians met the 1% limit. Jog launch time increased from Snappy through Responsive to Weighted. Stop time and distance increased from Snappy through Weighted to Responsive. **25 of 27 cadence medians met the 2% limit.** At Vanilla speeds, Responsive and Weighted both measured 189.87 steps/min jogging against 185.19 in the control. Independent left and right ankle height crossings also showed a faster jog cycle.

The two preset repeats (`000927-280` and `001203-241`) both measured 188.09 steps/min, 1.57% above control. Combining those repeats with the original Snappy run passed all nine Vanilla speed and cadence checks. Two same-machine controls used the unchanged RC3 ZIP. Responsive (`001447-112`) measured 188.68 and Weighted (`001722-796`) measured 189.87 steps/min. RC3 therefore also exceeded the threshold on Weighted. Neither the threshold nor the release settings changed.

The separate Matched jogging comparison used `235355-574`, `235135-546` and `235615-322`. All five repetitions were valid on every preset. Both no-plugin controls (`234915-458`, `000708-443`) hit a height change and missed the right turn on repetition four. The five-repetition comparison is **incomplete**. Both comparisons using the documented first three repetitions passed. Snappy, Responsive and Weighted reached 90% speed in 300, 485 and 600 ms and settled in 175, 470 and 410 ms respectively. An earlier control (`224303-243`) was blocked by a held modifier.

### RC4 evidence and decision

The private evidence root is `artifacts/rc4-20261217/`. Start with `reversals.md`, `RC3-vs-RC4.mp4`, `pairs-225842.csv`, `paired-replays.csv`, `wall-window.csv` and `cadence-check.csv`. The travel reports are under `speeds-*-final/` and `speeds-Vanilla-repeat/`. `runs.json` maps IDs to raw captures under the sibling `OSF Locomotion RC4 QA/artifacts/game-tests/` directory. IDs starting with 00 are on December 18 UTC. Other IDs are on December 17 UTC. The [RC3 follow-up](#sprint-reversal-follow-up) retains the original comparison data.

All 46 watcher receipts and cleanup records matched, including five blocked attempts and five failed wall sessions across both builds. A successful recording can still fail offline scoring. The temporary MO2 profiles and mods were removed, Default returned and the watcher was idle. The 46 disposable seed copies and one quicksave were archived. The original save fixture, outer kit, 13 RC3 files and 10 RC4 manifest entries retained their hashes. See `final-audit.json` and `evidence-sha256.csv` locally.

**GO for v1.0 on the private RC4 payload.** The P2 reversal scrape is resolved on the tested course. No P0 or P1 issue reproduced. Two P3 findings remain. The recommendation accepts the brief wall clip mismatch because blocking, bracing and escape worked on every approach, and the jog cadence variation because speeds and input response held and the repeat met the original limits. The wall animation check still fails.

- **P3 wall transition.** Check the start clip cooldown on confirmed stationary contact and add a phase sweep before tuning it. Preserve immediate slide and escape.
- **P3 Vanilla jog cadence.** Repeat longer straight runs across frame rates before changing the authored stride or playback limits. Keep both original and repeat results.

All four XInput slots were disconnected. Physical controller input, GPU and displayed frame timing, other outfits or motion packs, and a paired reversal sweep on uneven terrain remain unverified. The other [RC3 coverage gaps](#decision-and-limits) still apply outside the named routes. A longer clear jogging lane and paired presentation traces would improve future coverage.

## RC3 second PC qualification

December 17, 2026 · Starfield 1.16.244.0 (Steam) · SFSE 0.2.21 · MO2 2.5.2 · Handoff `4775d10`

### Identity and environment

The private kit from the GitHub draft matched SHA-256 `A6666772F6A22D0FA8C63B2A66B10E2F411D58A0D035C0209FFC0A8F0ED11DC0`. All 13 manifest hashes and the four files inside the player ZIP matched before use. The [RC3 release, workbench and pack hashes](#rc3-live-retest) apply throughout. Upstream `f098bb5` subsequently corrected the Weighted description in the INIs and Settings hint. RC3 retains the older text. Neither the older local stage nor the separate source build made while locating the kit entered a game. The private rebuild produced DLL `15499E8D` and pack `EA5C7338`.

The second-PC procedure used a clean sibling clone with the pinned submodules and `-Packed -SkipBuild`. Python 3.14.5 and NumPy 2.4.6 ran all 73 original Python tests with no skips. The repeat with the three review tests passed 76/76. PowerShell parsing, C# input driver compilation and five invalid invocation checks passed. All 16 native targets passed against local source assets. The kit's own workbench and stress executables passed 24/24 and 36/36 with the kit database.

The local script watcher used Harness `a8b1b1a` with local changes. The harness validated the seed hash `F16C1465` and cell 2876329. Its local manifest lists a single SFS and no sidecar. The shared harness DLL changed from `8070176F` to `61BA7C0D` between the interrupted stress run and the sprint circles. The input helper remained `B832E4C2`. The integration sessions used Animation 2.2.0.0 (`559549E6`) and Settings 1.3.1.0 (`8F516589`) with the source test profile's other enabled dependencies, including OSF UI and Seamless Transitions.

Find the raw evidence in `../OSF Locomotion RC3 QA/artifacts/game-tests/20261217-*` by UTC time. Watcher receipts, module hashes, offline outputs and review measurements are in `artifacts/rc3-second-pc-20261217/` in the main checkout. These private files are excluded from Git. The final `evidence-sha256.csv` indexes 3,598 files across both locations.

### Shipping DLL

| Case | Run | Pack load | Result |
| --- | --- | ---: | --- |
| Standalone | `205819-088` | 29.62 ms | Passed. Both banks (198 and 296 clips), eight leans, 42 aim poses and rig bound. W/S/D/A moved 3.32/2.84/3.48/2.84 m. Both opposite pairs reversed travel. |
| Animation | `205917-940` | 25.80 ms | Passed. Shared hook, scene and playback flags connected. All 168 pre/post callbacks paired with zero joint error. Movement resumed. |
| Animation pair | `210013-984` | 24.58 ms | Passed. Both cast orders yielded 60 samples, paused 24, resumed 48 and recovered 40 each. Both stops returned control and the disposable peer retired. |

### Instrumented DLL

The private workbench used the same motion pack with Responsive and Matched. Timing is player plugin time in microseconds, excluding native composition. The [budget](../PROFILING.md#read-the-results) is 300 µs for both mean and p95.

| Case | Run | Frames | Mean / p95 | Result |
| --- | --- | ---: | ---: | --- |
| Wall and cargo | `210113-135` | 4,473 | 50.65 / 66.47 | Passed 8 checks. All four stops held. Five native backsteps over 1 cm became zero on the actor and scene root. Both slides braced (124/131 and 132/132). All 90 cargo samples held, followed by 2.40 m retreat. |
| Stress attempt | `210236-312` | — | — | Blocked at marker 14 by the unowned modifier guard. No finished F7 trace. |
| Sprint circles | `210622-991` | 3,535 | 47.66 / 72.70 | Passed. All three turned at 1.49 rad/s. Controller peaks were 5.98, 8.97 and 13.45 m/s without short steps followed by catch-up. |
| Combat | `210739-249` | 2,791 | 38.06 / 56.10 | Passed. Strafing gave 99 moving samples each way. No unexpected upper-body owners in 2,073 samples. 96 moving full-body samples after sheathing. |
| Combat with Animation | `210847-577` | 3,242 | 38.09 / 57.23 | Passed. No unexpected upper-body owners in 2,075 samples. All 88 playback samples yielded. 77 moving samples followed handback. One extra cached call reconciled against 3,241 bus and original compose calls and 6,482 telemetry calls. |
| Stress repeat | `211007-073` | 26,726 | 43.60 / 67.77 | Passed all 18 markers at 120.00 FPS during reversals. All 12 early releases, 12 overlap exits, 24 taps and four airborne turns recovered. No unexpected locks, backward steps over 1 cm or short steps followed by catch-up. |

Stress p99 was 99.36 µs. The two lock-position review flags were +2.95 cm with F6 on and −1.14 cm in the off comparison. The first matches existing actor lag within 0.02 mm. The controller moved 0 cm inside Move and submitted zero motion on all 98 locked ticks. F6 off uses observed rest.

Both combat runs checked raised and relaxed movement in both directions and the return to holstered control. These are ownership checks. See the separate Eon test for visible weapon handling.

All eight wall and eleven cargo images were captured. The player stood still with hands low after impact and turned away from the cargo. The sampled views showed no camera entry into the suit. They cannot establish continuous helmet, hand or palm clearance.

The bone detector found no alternating judder. The stress bone stream reached its 24,000-frame capacity. Four time-step flags in that stream included frames 5569–70 with 14.11 and 2.44 ms capture intervals. Their travel of 3.02 and 3.09 cm matches simulation steps of 8.17 and 8.33 ms at 3.70 m/s. The one combat integration flag preceded a cached call at rest. No repeatable movement timing defect emerged. The [original nine combinations](#travel-profiles) remain the speed evidence. They were not rerun.

### Lateral reversals

Stress markers 1 and 7 covered six sprint reversals with requested gaps of 10, 24 and 48 ms and six jog reversals with overlaps of 0, 24 and 80 ms. Every first opposite input selected a moving 180° turn. Peak adjacent actor heading change was 3.39°. Both 48 ms gaps showed `Sprint_Stop_F` for 2 and 1 frames respectively. Both 80 ms overlaps cancelled the directional command and showed `Run_Stop_F` for 4 and 6 frames. All four stops were confined to neutral input, consistent with the 45 ms Responsive debounce. None carried into the opposite command.

In 50 ms windows with the ankle at most 12.5 cm high, the largest horizontal displacement was 54.2 cm during unlocked swing. With lock weight at least 0.90 throughout, the largest was 2.14 cm. See `stress-turns.json` and `stress-low-ankles.json`.

The shipping DLL was measured separately with the [independent recorder](../WORKBENCH.md#release-review-captures). The first timed set (`211445-267`) was rejected because a requested 48 ms key gap lasted 61.3 ms. The driver now uses the high-resolution clock for the last 16 ms. The repeat (`212356-210`, 9,070 actor samples) met the original 10 ms tolerance for all 12 A ↔ D turns. Travel reversed after 265–375 ms jogging and 350–475 ms sprinting. Facing changed 179.62–180° by 1.2 s. Peak adjacent heading change was 3.44°. The eight 30-image bursts at 0 and 24 ms showed continuous body turns without an obvious snap. Clip names are available only on the private workbench.

**Initial foot placement evidence.** In `212356-210` the largest 50 ms low-toe movement was 39.69 cm, 0.12 s after switching from A to D with Shift and a 48 ms gap. The left ankle travelled 73.28 cm at 9.5 cm height in the 50–170 ms window, then held horizontally in the 220–320 ms window. A D to A jog showed 33.94 cm of low-toe travel in 50 ms. This is a fast floor-level sweep before planting. The screenshots do not rule out a visible skid. There was no sustained locked-foot drift of that magnitude in the instrumented turns.

A second timed set (`213430-464`, 10,909 samples) captured 30 images for each of the 12 turns, including the 48 ms gaps. All 12 reversed with a peak heading step of 3.43°. The images showed a low pivot without an obvious body snap. The 48 ms sprint trials reproduced the sweep in both directions. Left toe travel in 50 ms reached 42.01 cm from A to D and 42.18 cm from D to A. The left ankle then held position horizontally in the 220–320 ms window in both trials. The release measurements cannot establish which clip ran or when the sole was carrying weight.

#### Sprint reversal follow-up

**A brief scrape is visible in both directions before the boot settles.** The side view shows it at game speed. The floor-tracked replay makes it clear at 1/16 speed. In trials 5 and 6 of `214656-373`, the heel moved roughly 202 and 183 source pixels relative to nearby floor texture over 150 ms. The boot appeared to dig into the surface as the player turned. No abrupt body snap or loss of control was apparent.

Two standalone runs on the unchanged shipping DLL used Responsive, Matched and the flat gym floor. Runs `214656-373` and `215030-331` recorded 32 turns, 2,641 frames and 15,499 external probe samples. Each row includes both A to D and D to A. The screen flagged a toe joint below the gym floor reference with its ankle under 12.5 cm for at least 50 consecutive ms in the first 350 ms after the opposite key press.

| Sprint before switch | Requested gap | Flagged | Foot | Peak toe travel in 50 ms |
| --- | --- | ---: | --- | ---: |
| 920 ms | 0 ms | 0/4 | — | — |
| 920 ms | 24 ms | 2/2 | Left | 38.8–42.4 cm |
| 920 ms | 48 ms | 6/6 | Left | 37.0–42.7 cm |
| 1,280 ms | 0 ms | 2/2 | Right | 39.8–41.9 cm |
| 1,280 ms | 48 ms | 2/2 | Right | 46.2–48.6 cm |
| 800, 1,040, 1,160 and 1,400 ms | 0 and 48 ms | 0/16 | — | — |

The 12 flagged sweeps lasted 108–142 ms. Across all samples from 220 to 320 ms, the same ankle moved at most 1.3 cm horizontally in each of these turns. Joint travel alone cannot establish sole contact, load or lock weight. These deliberately selected timings do not estimate gameplay frequency. The change of foot and reproduction at zero requested gap implicate stride timing. The release measurements cannot isolate the responsible clip or blend.

Private evidence in `artifacts/rc3-pivot-20261217/` includes `RC3-sprint-reversals.mp4` (floor view at 9.2 s), `reversals.csv`, raw capture hashes and `final-audit.json`. Two earlier launches were excluded for capture size and harness startup failures. All four temporary profiles were removed, the disposable saves were archived and all 13 handoff hashes still matched.

### Recovery and terrain

The first release recovery run (`211618-300`) restored the private quicksave and moved on the first press. The seed was unarmed. The view and scanner images were usable, but the weapon inputs did not establish armed handling.

The armed repeat (`212556-616`, 4,157 samples) wrote a stable private F5 save, moved 3.29 m and restored (−3.971, 6.907) with F9. The first forward press travelled 3.29 m. After equipping an Eon in that disposable session, the images show a first-person draw, third-person aim, one shot (12/95 to 11/95), reload (12/94), holster and scanner entry and exit. Backward movement resumed immediately on the next press.

The first two gym attempts (`211739-947`, `211904-245`) blocked on rail placement before approach. The repeat aligned the stairs and ramp with +X and allowed one placement correction on landing, keeping the 10 cm position tolerance. Both routes used the private gym ESM (`EDA1D73B`).

Without a traversal plugin (`212721-597`, 8,861 samples), the player climbed the 2 m stairs and descended to 0.60 m. The ramp peaked at 0.95 m. The low box produced 0.36 m rise and no stall. The player stopped at the rail then backed away 2.48 m. The diagonal approach slid around the exterior corner and backed out. The 1 m deck was cleared by a jump. The stack burst shows a native ledge grab, pull-up to 2.33 m and standing recovery. Backing away returned the player to the floor.

With Parkour (`212923-975`, 9,040 samples, DLL `8E092759`), the plugin connected to Character Bus 1.5 and loaded 44 traversal clips. Stairs, ramp, box, rail and corner produced comparable travel without an unexpected traversal. The deck triggered a running mantle (65 active frames) and the stack triggered a climb (196). Both completed without stalls or skipped frames. Neither dropped in the 30 samples after handoff. The actor moved 3.13 and 0.75 cm respectively from the end event to the first post sample. The largest ankle steps within ±83 ms were 5.9 and 1.7 cm. Both retreats worked. The mantle trace reported 16 cm capsule overlap at the edge and zero head overlap. Exact hand contact and continuous rendered pose quality remain open.

### Neon Core pacing

The first comparison used equal key holds. Vanilla (`212028-872`) moved 8.65 m down the street over four pairs while Responsive (`212226-122`) finished just 0.44 m from the start. Those median/p95 intervals of 8.41/9.10 and 8.89/9.84 ms cover different scenery. Exclude that pair from the performance decision.

On the repeat, the Vanilla forward hold was shortened to compensate for slower backward travel. The four outward endpoints in each run were within 0.10 m of the common 3.3 m target. Images show pedestrians and the same Reliant Medical frontage. Pedestrian paths varied. Both sessions used the same harness and external recorder, without F7 recording.

| Mode | Run | Intervals | Median | p95 | p99 | Max |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Responsive | `213136-786` | 1,971 | 8.57 ms | 9.43 ms | 9.87 ms | 11.32 ms |
| No Locomotion | `213304-582` | 2,033 | 8.60 ms | 9.44 ms | 10.37 ms | 12.80 ms |

No interval exceeded 50 ms. This single paired run shows similar game-queue pacing. PresentMon could not open an ETW session with this account. GPU and displayed-frame timings are unverified.

### Cleanup

All 22 watcher receipts matched the run reports. The 14 shipping, six instrumented and two control launches include the blocked and excluded attempts above. Every temporary MO2 profile and mod was removed. The previous Default selection returned and the watcher was idle. The 22 disposable seed copies and two quicksaves were moved to `disposable-saves` in the private evidence directory. The pinned harness seed, six pre-existing local artifacts, outer kit ZIP and 13 kit files still matched their initial hashes.

### Decision and limits

**NO-GO for v1.0 pending a focused sprint reversal fix and retest.** The replay changes the initial GO on visual quality. No P0 or P1 failure reproduced. No runtime, default or motion asset was changed. The workbench changes affect test input, isolation checks and evidence collection only.

- **P2 visible boot scrape.** Check foot clearance and blending before the pivot plants. Recheck both lead feet, both directions and immediate reversals against RC3, preserving the settled plant and response time. Repeat the nine-preset comparison across all three speed profiles if the candidate changes.
- **P3 wording.** The kit still suggests Weighted takes longer to stop. The original jog measurements put it ahead of Responsive when braking. Source text is corrected in `f098bb5`. Any repack has a different identity and needs fresh qualification.

Physical controller testing was unavailable (all four XInput slots disconnected). The stress stick ramp exercises the plugin boundary only. Remapping, forced-walk variants, slide cancellation, cover, slow time, doorway and interior corner holds, hover and midair menus, seats, cockpit, dialogue, workbench, switching characters, shoulder swaps, consumable props, other outfits and third-party movement combinations outside the named runs remain untested here. Repeat the crowd comparison with presentation timing and more paired runs. Keep those checks and a controller pass on the post-release test list.

## RC3 live retest

December 17, 2026 · Starfield 1.16.244.0 · Runtime source `b0afdea`

The private `OSF-Locomotion-1.0.0-rc.3-test.2.zip` supersedes the earlier preview for testing. Its release DLL, default INI, Settings schema and pack match the staged files. The instrumented wall run substitutes a private DLL and development INI. The speed runs use the release DLL from the ZIP and change the preset and profile only in each temporary INI.

| File | SHA-256 |
| --- | --- |
| Test ZIP | `18690C84CE71CE3898D95B97C10E7836A8716E3F16085BC765E357CB211F579D` |
| Release DLL | `9D0A561C2EFCC7D1D44D3E25CEA0CBF7DF787A761379CB81A3A9C84FA47D6C18` |
| Packed workbench DLL | `15416CBB964A0ECCC64155CADF3293740FBCBE88352075CF861A3970AF859513` |
| Locomotion.ozzpack | `1F76E585B7237C50707C1D7FDE0410B666B3B3A5A53911C29CA703A20E57F0A0` |

### Wall and cargo

The harness originally missed the versioned Address Library folder. The first wall run (`191519-921`) then missed the wall four times because the camera loaded about 100° off axis. The [workbench](../WORKBENCH.md#live-tests) now verifies the version file and uses the independent recorder to align the camera. Travel uses a clear lane beside the cargo.

With the camera aligned, the preview passed the first 400 ms of each wall stop. Scoring the rest of the holds in `191748-365` caught two restarts into a moving clip while the player was pinned. The revised build retains contact when the same player model refreshes its rig buffers, starts bracing earlier and counters the incoming sprint lean.

In `192117-569`, all four stops held until release. Native projection produced three backward steps over 1 cm. Neither the actor nor scene root took one. Offline scoring of the two new markers measured 1.67 and 3.30 m of wall travel with bracing in both directions and a stop against the cargo followed by a 2.51 m retreat. Only the first two cargo PNGs finished encoding in time.

The final [wall route](../WORKBENCH.md#read-a-report) in `195919-684` passed all eight checks across 2,602 frames. Player plugin time was 116.03 µs at p95. Four wall stops held, with zero blocked frames while moving away and no actor or scene-root backsteps above 1 cm despite four in native projection. The two diagonal passes covered 1.66 and 3.28 m, with motion and bracing on all 132 settled samples. At the cargo, all 44 settled samples showed a braced stop or idle. The player then moved away 2.45 m. Starting the screenshot burst after the crossover captured all 11 cargo frames. Frames 8 and 11 show the stopped pose and retreat. The pose keeps the hands low. This check does not establish palm contact.

### Travel profiles

The no-plugin baseline (`192333-811`) measured 1.093, 5.012 and 7.733 m/s. The table gives the range of the three preset medians per gait. Each median covers three runs on the same level floor in third person with a holstered weapon and keyboard input. Cadence uses the no-plugin baseline for gaits at native speed and the three-preset median for the other gaits.

| Speed profile | Walk (m/s) | Jog (m/s) | Sprint (m/s) | Largest speed error | Largest cadence difference |
| --- | ---: | ---: | ---: | ---: | ---: |
| Matched | 1.694 | 3.836–3.838 | 5.995–6.001 | 0.34% | 0.35% |
| FastSprint | 1.693–1.695 | 3.839–3.843 | 7.765–7.775 | 0.35% | 0.82% |
| Vanilla | 1.092–1.093 | 5.007–5.017 | 7.765–7.770 | 0.34% | 1.26% |

All 27 medians from 81 plugin legs passed the 1% speed and 2% cadence limits. In each profile, jog time to 90% increased from Snappy through Responsive to Weighted. Time and distance to stop increased from Snappy through Weighted to Responsive. On Weighted, the longer FastSprint recovery steps included 18 cm of vertical ankle movement. The horizontal recovery measurement includes foot swing and cannot establish visible sliding.

Two Vanilla/Responsive recordings were excluded. In `194410-205` travel turned at most 78.7° against the 80° threshold. In `195239-540` a capture showed Sarah Morgan in the turn. The runner now requests a pause for that companion in the disposable travel fixture. Only `195612-425` used the new setup in these comparisons. The same course, observer, fixture files, release DLL and pack produced an unobstructed turn in 360 ms. Both the blocked and clear screenshots are named `turn.png` in their respective run directories. All speed thresholds remained unchanged.

The local reports are `artifacts/rc3-review/{Matched,FastSprint,Vanilla}/travel.md` and `travel.json`. The latter includes the raw capture hashes. Find the original run directories under `artifacts/game-tests/20261217-*` by the UTC time suffixes below. Each selected session completed cleanup.

| Profile | Snappy | Responsive | Weighted |
| --- | --- | --- | --- |
| Matched | `192949-491` | `192657-355` | `193239-536` |
| FastSprint | `193822-728` | `193529-364` | `194117-558` |
| Vanilla | `194702-973` | `195612-425` | `194949-445` |

All 16 native targets and 73 Python tests passed. This retest covers standalone keyboard movement. Low rails, stairs, corners, mantling, continuous helmet and hand clearance, controller input, the full live stress route and OSF Animation integration still need separate checks before release.

### Lateral reversals with Locomotion enabled

The December 17 F7 recording ending in `153758` used the development DLL with build ID `a2fe5ad892d10e43ad4b2eec1287280e-4`, Responsive and Matched. OSF Animation was loaded. Locomotion owned both body layers throughout all 666 frames. At frames 123 and 514, the A to D reversals entered 180° turns directly from sprint and run loops. Neither passed through a stop clip. The player reported no visible snap. Earlier captures ending in `151027`, `151113` and `151143` had the F6 master switch off.

The development capture measured 146.3 µs at p95 with one player update above 300 µs. The pose detector still flagged abrupt foot and toe motion during turns. There were no duplicate replays or timing mismatches over 35%. The recording covers free movement, leaving scene handoff and the shipping DLL for the [final pass](#rc3-second-pc-qualification).

## RC3 preview

December 17, 2026 · Offline checks only · Runtime source `0b8d065` including Character Bus v1.5

The local `OSF-Locomotion-1.0.0-rc.3-preview.zip` contains the release DLL, INI, Settings schema and animation pack. All four files matched the release stage and build inputs byte for byte. The DLL reports version 1.0.0.0. The packed workbench includes the new wall telemetry columns. The release DLL contains neither those columns nor the profiling marker.

| File | SHA-256 |
| --- | --- |
| Preview ZIP | `5079E596E06265767D62D4A9A49E63B1BEF28C1C75AF94A2A61F6248EAA72B4E` |
| Release DLL | `6CEEB9D5AD244F336CBC5ADC3EC54C617C4EB9F1CAF1A6F84EB7343EF7BA4556` |
| Locomotion.ozzpack | `1F76E585B7237C50707C1D7FDE0410B666B3B3A5A53911C29CA703A20E57F0A0` |

All 16 native targets and 70 Python tests passed. The offline movement and stress matrices returned all 24 and 36 cases respectively. At 30, 60, 120 and 144 Hz a simulated wall impact with input held selected a stop or idle from the holstered database. The separate obstacle tests covered projection along a wall, pinning in a corner, stepping upward, low barriers, wrist clearance and moving away. The validator accepted a local Matched startup log. The other profile comparisons used synthetic data.

The [live retest](#rc3-live-retest) above records the problems found in this preview and results for the revised build. See the [manual cases](../MANUAL_TESTING.md#manual-test-cases) for the remaining visual and traversal checks.

## Responsive sprint steering

December 15, 2026 · Offline replay and private release build

The standalone development captures ending in `192709` and `192720` recorded 1,073 and 379 frames. At 9.30 s in the longer capture, heading stopped changing during the straight braking stride of `Sprint_Turn_180_L_Lfoot`. In the shorter capture, one ankle travelled 30.9 cm in world space at frame 174 while the character advanced 8.4 cm.

The [F7 replay](../WORKBENCH.md#offline-tests) at `5c033f7` reproduced the stall and all three quarter-turn entries in the shorter recording. The table compares the same recorded inputs before and after the steering change. Body angular acceleration uses the change in wrapped COM yaw rate per simulation step. The windows cover the held sprint after the native walk cap clears.

| Replay frames | Peak body acceleration before → after | 95th percentile before → after |
| --- | --- | --- |
| `192709` 70–1003 | 265 → 60 rad/s² | 54 → 29 rad/s² |
| `192720` 39–272 | 176 → 32 rad/s² | 51 → 24 rad/s² |

Over frames 685–710 the replayed heading turned 71° left where it previously held still. The largest single-frame ankle movement over frames 170–181 of the shorter replay fell from 24.3 to 20.0 cm. Replay can choose different lead feet and blend phases. Frame pacing and rendered foot placement still need an in-game check.

All 20 held sprint sweeps failed the continuity and acceleration checks before the fix. All 40 sweeps including sprint-to-jog handoffs passed afterward, along with all 15 native test targets. The private test ZIP and separate MO2 test installation match the four staged files. Only the DLL (`FA43FF0E`) differs from RC2. The new build has no live result yet.

## RC2 validation

December 15, 2026 · Release build from `b52c53f` · Starfield 1.16.244.0

The four runtime files in `OSF-Locomotion-1.0.0-rc.2.zip` match the live-tested release payload byte for byte. The install archive contains only the SFSE tree. The archive SHA-256 is `200F0BC91593E76923535FD2B4D3D8EF4A1A2F48F599DFF8BE4888C6DDA8C0A9`.

- All 15 native tests and 53 Python tests passed. The pack test matched 2,470 poses across 198 holstered and 296 combat clips. All seven example packs built and verified separately.
- The quick matching and pipeline benchmarks recorded zero heap allocations across 31 per-frame cases. The worst-case holstered reversal took 19.00 µs at the median and 29.21 µs at p95. Loading the staged pack with checksum verification took 21.08 ms at the median in the offline startup benchmark.

### Live release checks

Both launches used the unmodified release DLL (`387EA90A`) and pack (`44FF5FEC`). Both passed rig binding, four movement directions and both reversals. The standalone pack loaded in 24.15 ms. With OSF Animation it loaded in 23.84 ms. The shared hook, single-actor playback and both cast orders passed. Movement resumed and the disposable actor retired. Local run IDs start with `20261215-221643` and `20261215-221748`.

### Live packed workbench

The [workbench](../WORKBENCH.md) used the same pack with a private instrumented DLL (`9C0F5722`). The seven initial runs removed their five temporary directories each.

| Run on December 15 (UTC) | Observations |
| --- | --- |
| 22:18:47 stress | 26,684 frames, 66.73 µs plugin p95. All 18 markers ran. Twelve reversals, 24 tap releases and eight camera flick exits passed. No backward steps over 1 cm against the prior command. |
| 22:28:53 wall | Four approaches, four native backsteps over 1 cm and zero resulting actor or root backsteps over 1 cm. |
| 22:35:38 combat | No unexpected upper-body owners in 2,079 lower-body samples. Full-body movement resumed after sheathing. |
| 22:42:33 combat with Animation | Locomotion yielded on all 88 playback samples. The recorder observed 75 moving full-body samples after handback. |
| 22:45:42 fresh sprint circles | Normal and 225% speed passed. At 150%, 19 of 250 steps fell below half speed. All three command peaks stayed within target. |

The stress run flagged position shifts with F6 on (+6.84 cm) and off (−4.71 cm). With F6 on, the controller stopped immediately. The actor closed the predicted 6.85 cm gap within 0.03 mm. At 225% sprint speed, 34 of 250 controller steps fell below half speed and one exceeded the target by more than 2%. The 100% and 150% circles had neither issue.

Each slowdown formed one continuous interval near the fixture wall. The controller's X coordinate ranged from −14.63 to −14.53 m during the stress slowdown and stayed at −14.58 m during the fresh run. The separate wall test reached −14.63 m. These measurements are consistent with wall contact. Additional runs varied the approach to separate the effects of speed and position.

At 23:44:41 UTC, the private route began near (2.03, 35.52) m and repositioned to (1.26, 16.67) m before the widest circle. All three circles passed at 1.49 rad/s. Across 752 completed steps, none exceeded 102% of target or fell below half speed. No short steps followed by catch-up were detected. Plugin p95 was 62.40 µs over 4,407 frames.

| Sprint scale | Steps | Minimum controller speed | Peak controller speed |
| --- | ---: | ---: | ---: |
| 100% | 251 | 7.56 m/s | 7.75 m/s |
| 150% | 251 | 7.37 m/s | 11.62 m/s |
| 225% | 250 | 15.80 m/s | 17.43 m/s |

The passing run still slowed near (−1.64, 26.42) m at 150% and X = −14.59 m at 225%. Separate captures reached minimum speeds of 11.34 m/s at 150% (22:18:47) and 17.01 m/s at 225% (22:45:42). A further clearance check at 23:46:41 stopped when Windows locked before the second circle. It is excluded from the results.

### Add-on coverage

The first attempts stopped at the harness handshake or keyboard ownership checks. Cleanup completed. On retry, 3.4-second walks ended too early. The packed workbench trace at 23:21:08 UTC showed a 3.65-second walk start followed by slot 17 (`walk.forward`).

Five fresh launches used the release DLL, Responsive preset and a private observer. The observer measured the third-person COM joint relative to the actor during three 8.5-second walks per launch. The two sex-specific trials independently read a male player base. Each test pack replaced only `walk.forward` with the same crouch loop.

| Start time (UTC) | Pack | Mean height at 5.5–8.3 s |
| --- | --- | ---: |
| 23:23:38 | None | 99.57 cm |
| 23:26:31 | Universal | 80.14 cm |
| 23:29:24 | Male only | 80.20 cm |
| 23:35:27 | Female only | 99.58 cm |
| 23:38:21 | Removed and restarted | 99.59 cm |

All five mean walk speeds were between 1.08 and 1.09 m/s. Mean heights during the start, jog and sprint stayed within 1 mm of the corresponding baseline. All five runs cleaned up. Release screenshots at 23:42:43 and 23:43:41 UTC confirmed an upright start and recovery in both runs, with a crouched walk loop only when the add-on was installed. The [two-save check](../WORKBENCH.md#offline-tests) still needs an isolated female save.

## Live pivot timing and camera stops

December 15, 2026 · Responsive · Starfield 1.16.244.0 · Development build at `269e3b6`

The final run repeated the 32 level-ground movements below with the same local traversal edits. The built, deployed and loaded DLLs matched (`EC80A9CC`). The independent observer recorded 20,809 skeleton samples and telemetry recorded 20,897 rows. The largest gaps were 10.35 and 13.07 ms respectively. The harness removed all five temporary directories. All 15 native tests passed and the release target compiled.

UE5.8 Mover replayed the measured inputs at 60 Hz, then repeated the 16 reversals with the pawn initially aligned to the approach. Camera angles agreed to within 0.001°. The headless run logged editor widget errors and completed all 48 movement traces. Every scored trial had valid clip and pose data. The baseline is `3c425f0`. Each build has its own UE5 replay because recorded input timing and starting angles vary.

| Measurement | Before | Updated | UE5 for updated run |
| --- | ---: | ---: | ---: |
| Median time to 81° in four walking cuts | 875 ms | 792 ms | 766.5 ms |
| Mean peak turn rate after releasing movement following two 120°/s jogging pans | 76.4°/s | 43.1°/s | 44.8°/s |
| Median peak change in rotation per frame in 12 interrupted reversals | 0.91° | 0.88° | 0.92° |
| Median time to 162° in eight walking reversals | 633 ms | 658 ms | 625 ms |
| Median time to 162° in eight jogging reversals | 733 ms | 733.5 ms | 883.5 ms |

The camera measurement covers 290 ms after key-up. None of the eight pans showed recoil. The two fast jogging stops still slowed less sharply just after release, reaching minima of 14–16°/s against 3°/s in UE5.

The median absolute timing error for walking cuts fell from 108 to 25 ms. In jogging reversals the mean absolute timing error fell from 119 to 90 ms, while the median absolute error stayed near 92 ms. Comparing the amount of body rotation at each sample over 1.25 seconds, ignoring turn side, the mean absolute difference fell from 11.46° to 6.85° for jogging reversals and from 4.49° to 3.39° for walking reversals.

All four 300 ms releases reached 162° on the same sampled frame as UE5. The 200 ms jog releases finished 150 and 117 ms early. The largest remaining difference was a held S to W jog. Starfield turned right in 700 ms. UE5 turned left in 917 ms, or 650 ms with the approach aligned.

Turn side matched 14 of 16 recorded starts, up from 7. Agreement in the aligned control fell from 15 to 8. UE5 turned left in every aligned trial. Six recorded backward-to-forward trials started 0.0004° off alignment and went right in UE5. The controller resolves ties from the requested direction. A rounded starting heading cannot establish a universal UE5 tie rule.

Local evidence under `artifacts/game-tests/` includes `20261215-180824-568-LocomotionTurns` and `20261215-turn-pushoff/`. See `timing.csv`, `clips.csv`, `braking.csv` and `aligned/results.csv`. The intermediate runs in `20261215-turn-timing/` and `20261215-turn-balance/` exposed early walking turns and delayed jogging turns on different lead feet. The final build also completed 64 offline jog replays across two approaches, two directions, four release times and four frame rates. Held reversals reached 162° in 633–700 ms.

## Live camera turns and direction changes

December 15, 2026 · Responsive · Starfield 1.16.244.0 · Development build at `3c425f0`

The isolated third-person run covered 8 full camera sweeps, 8 right-angle cuts and 16 reversals on level ground. The loaded DLL hash began with `B7D1F596`. The baseline used `1C218C44` at `9aff630`. Both builds included the same local traversal edits. The final run recorded 20,816 independent skeleton samples and 20,905 telemetry rows. Neither stream had a gap over 10 ms. The harness removed its temporary files and restored the Default profile.

The UE5.8 Game Animation Sample ran headlessly at 60 Hz with a fresh Mover pawn for each trial. The replay used measured camera angles and rounded the observed input durations to the nearest frame. Each game kept its own movement speeds. The comparison measures the Starfield COM and the animated UE5 root. It cannot measure display stutter.

| Measurement | Before | Updated | UE5 |
| --- | ---: | ---: | ---: |
| Mean absolute body heading difference from UE5 during the first 1.25 s of eight pans | 20.00° | 0.11° | Reference |
| Largest turn rate drop during four jogging pan entries, 0.30–0.85 s | 51.9°/s | 0.6°/s | 0.0°/s |
| Median peak change in rotation per frame at the start of four walking cuts | 2.70° | 0.15° | 0.18° |
| Median time to 81° in four walking cuts | 875 ms | 875 ms | 767 ms |
| Median time to 162° in eight jogging reversals | 834 ms | 733 ms | 842 ms |

The measurements use 60 Hz samples. Turn rate uses a centered four-frame window. The cut measurement compares consecutive frame rotations from 50 ms before input through 100 ms after it. In the 120°/s left jogging pan, the body rotated at 64, 89 and 104°/s at 0.4, 0.6 and 0.8 seconds. UE5 measured 63, 89 and 105°/s.

The test held movement for about 417 ms after each pan. An intermediate build at `fd0a4f6` turned back by up to 2.66° during the first 290 ms after release. The updated build had no measurable recoil in any of the eight trials. Peak rotation after release was still faster in the two 120°/s jogging trials, about 76°/s against UE5's 44°/s.

Reversal direction agreed in 7 of 16 trials with recorded starting headings, down from 8 of 16. In a separate control, UE5 started facing the approach and agreed in 15 of 16. In six pairs a 0.0004° difference in the replay's initial heading changed the UE5 turn side. The input log rounds angles to four decimal places in radians. At a fixed heading, all 52 forward-to-backward UE5 trials across different stride phases turned left. This build used the shorter arc and resolved ties to the left. The median peak change in rotation per step across 12 interrupted reversals was 0.91° in Starfield and 0.92° in UE5.

Local evidence under `artifacts/game-tests/` includes the final run `20261215-170920-392-LocomotionTurns`, the baseline in `20261215-live-turns/` and the comparison in `20261215-live-turns-brake/`. See `measurements.csv`, `braking.csv` and `aligned/results.csv`. The release target compiled. Live measurements used the development build.

## Camera steering and reversal continuity

December 15, 2026 · Responsive · Offline full-body replay at `9103b64`

The camera sweep starts after 3.1 seconds of forward movement. At 60 Hz a 120°/s camera pan previously slowed the jogging body from 105 to 23°/s in one frame as the curved run began. It now goes from 105 to 107°/s. On a 90°/s walking pan, the earlier switch from start to loop took the body from 60 to 169°/s. The body now turns at about 87°/s on both sides of that switch.

The sweep covered both directions at 60, 90, 120, 150 and 180°/s, walking and jogging at 30, 60, 120 and 144 Hz. Of the 80 runs, 32 jogs entered a curved clip. All 32 previously lost more than half their turn speed on entry. None did after the change.

For eight 180° turns interrupted after 200, 300 or 417 ms, the median peak change between successive frames' rotation fell from 4.93° to 1.00°. The UE5 Mover reference measured 0.95° at 60 Hz. Across all 36 matched trials, mean heading error over the first 1.25 seconds fell from 5.36° to 5.17°. Some individual walking reversals still differed by over 15° on average. The 240-case sweep finished within 2.7° of the intended facing.

This earlier replay measured the offset root before the final orientation warp. The [matching tests](../WORKBENCH.md#offline-tests) now sample the blended COM and cover the release after camera steering.

## Directional stops after the foot contact adjustment

December 15, 2026 · Offline Responsive comparison · Development DLL `11A1EACB99AA`

Both builds used a corrected replay that carries the blended root velocity into the next movement step and uses the driver's gait-specific turn window. The earlier replay used only the incoming clip and assumed a 54-frame window for every reversal. That changed which brake won on some releases. Both builds now select a running brake in the two 100 ms UE5 jog reversal cases.

| Mean heading difference from UE5 | Previous build | Updated build |
|---|---:|---:|
| Six 90° walking cuts | 9.41° | 3.69° |
| Eight turns during recovery | 5.76° | 5.83° |
| All 36 matched trials | 6.35° | 5.36° |

Across 50 quick jog restarts, mean horizontal ankle travel during likely contact fell from 4.39 to 0.53 cm per 50 ms. The input paused for 167 ms before a one-second left or right turn. Each direction used 25 approach durations. Each 50 ms window required four consecutive 60 Hz samples with contact at least 0.68 and ankle height at most 17.5 cm. Each trial has equal weight. This proxy includes foot roll. Sustained walk reversals still showed substantial ankle movement.

The corrected 240-case release sweep ended within 2.7° of the requested heading. All 15 native suites passed. Live Starfield verification remains open. The desktop watcher stopped before the route ran. See `artifacts/game-tests/20261215-pivot-contact/` for the comparison, test inputs and traces.

## Directional stops and pivots

December 15, 2026 · First comparison with UE 5.8.4 Game Animation Sample, before the replay correction above

The sample's Mover character ran headless with Enhanced Input at 60 Hz. The earlier and updated OSF replays used the same input timing on level ground. The comparison uses the skeletal root in UE and capsule heading plus the visual root offset in OSF. Each trial measures the mean absolute angular difference over the first 1.25 seconds after direction change.

| Input | Trials | Earlier OSF | Updated OSF |
|---|---:|---:|---:|
| Walk 90° | 6 | 17.85° | 9.41° |
| Walk 180° | 8 | 36.92° | 5.35° |
| Jog 90° | 6 | 7.20° | 4.60° |
| Jog 180° | 8 | 20.29° | 9.79° |
| Turn after a braking gap | 8 | 4.43° | 4.31° |
| All | 36 | 17.87° | 6.66° |

A 100 ms reversal from a walk previously went idle after about 31°. It now finishes at 180°. A separate 240-case OSF sweep tested ±90°, ±165° and 180° at 30, 60, 120 and 144 Hz. The largest final error relative to the requested direction was 1.9°.

Five of the 36 heading traces moved farther from UE5. Some walking cuts still rotate earlier, and low ankles travel farther on the sustained walk reversal and quick left jog restart. This measure includes foot roll and swing. Confirm contact visually in Starfield before drawing conclusions about skating. This build has no new live Starfield result. The local traces, scores and chart are under `artifacts/game-tests/20261215-ue5-pivots/`.

## Forward stop and restart

December 15, 2026 · Live Starfield trials and full-body simulation

Two level-ground routes used the same save, settings and input scripts before and after the change. The earlier Responsive runs were `locomotion_20261215_065310.csv` and `locomotion_20261215_065905.csv`. The updated development DLL (SHA-256 prefix `F974A577D9FB`) recorded 29 walk and 24 jog trials in `locomotion_20261215_081548.csv` and `locomotion_20261215_081819.csv`. Both sessions verified the installed DLL and removed their temporary profiles and mods.

| Median movement time | Earlier Responsive | Updated Responsive |
|---|---:|---:|
| Walk release to 5% speed | 210 ms | 315 ms |
| Jog release to 5% speed | 390 ms | 505 ms |
| Walk restart to 50% speed | 145 ms | 235 ms |
| Jog restart to 50% speed | 295 ms | 340 ms |
| Walk stop clip to idle | 1.691 s | 1.683 s |
| Jog stop clip to idle | 2.150 s | 2.275 s |

Speed is measured from capsule movement relative to each gait. Three updated jogs restarted before reaching 5% speed. The restart rows cover straight interruptions during recovery, with 13 walks and 7 jogs per build. All 33 completed stops in the updated runs entered idle at frame 7.

The largest backward movement of the low braking ankle during the first 350 ms of a walk stop fell from 23.98 to 0.16 cm. This measures retreat from the forward peak while the ankle stayed at or below 14.5 cm. In the right-foot W example, the right ankle held its landing position as the left advanced 42 cm. Over the first 300 ms after restarting, maximum backward ankle travel fell from 27.72 to 1.12 cm for jogs and from 0.77 to 0.72 cm for walks. The S jog case that previously slid 27.72 cm moved back 0.71 cm. These measurements use world-space ankle positions along the character's heading. Visible boot contact and slopes remain unverified.

The full-body simulation covered 112 walking releases, 224 interrupted walks and 80 interrupted jogs at 30, 60, 120 and 144 Hz. Maximum low heel retreat during walk braking was 3.06 cm. Interrupted walks measured at most 0.75 cm of ankle retreat and 0.18 cm of stance drift. With 96 ms of Responsive smoothing, a simulated jog from 5 m/s travelled 1.366 m after release and reached its final centimetre in 514–533 ms, including a run with uneven frames.

An earlier input replay of `locomotion_20261215_055332.csv` with `--walk` measured 0.90 cm right ankle retreat and 0.05 cm stance drift on the first forward restart.

## Earlier Responsive spring braking

December 15, 2026 · Offline movement tests, full-body simulation and capture replay

The earlier Responsive build used 80 ms of critically damped smoothing for ordinary grounded braking. Movement and animation prediction shared the same remaining time and distance. From 5 m/s, the simulated jog covered 1.048 m after release at 30, 60, 120 and 144 Hz. It reached the final centimetre in 389–400 ms, or 402 ms with uneven frames including 50 ms hitches. Steady walk, jog and sprint targets are unchanged. The earlier in-game measurements below predate the spring.

Replaying `locomotion_20261215_031240.csv` selected the left-foot running stop at frame 124. The centre of mass, legs and upper body blended in over 240, 300 and 400 ms respectively. During the seven near-rest plant samples, horizontal toe drift rounded to 0.00 cm, the ankle moved 0.40 cm and peak ankle speed was 0.11 m/s. The replay flagged no fast slips during the stop. Five loop samples and one start sample still exceeded the threshold.

The full-body suite passed 85 jog stops at 60 Hz and 48 additional Responsive stops at 30, 120 and 144 Hz. Running plants held the toe within 2 mm until lift. The 40-phase sweep at 60 Hz measured 14.1–33.3 cm of recovery for Responsive and 10.4–23.9 cm for Snappy. At 120 and 144 Hz, discarding a 4 mm correction in one frame caused six right-foot stops to exceed 0.30 m/s during the blend to idle. Finishing grounded releases below 0.5 mm resolved all six cases.

These are offline measurements on level ground. Boot clearance, perceived responsiveness and slopes still need in-game confirmation.

## Braking foot contact before spring braking

December 15, 2026 · Offline replay and full-body tests

In the Responsive capture `locomotion_20261215_031240.csv`, the left ankle slid 15.1 cm forward over frames 143–165 while the clip still marked the foot planted. The low-speed fade released both feet. Upright jog stops now hold the braking foot through contact and remove the correction as the foot steps back. The trailing foot can settle independently.

[Replaying the capture](../WORKBENCH.md#offline-tests) selected the same left-foot stop at frame 124. From 0.08 m/s down to rest and through the plant, horizontal ankle drift rounded to 0.00 cm and toe movement reached 0.61 cm over 29 samples. One earlier frame exceeded the slip threshold during the moving blend at 1.84 m/s. The replay measures joint motion. Visual confirmation of boot contact in Starfield is pending.

All 85 Responsive and Snappy jog stops passed at 60 FPS. The checks require less than 1 cm of planted ankle drift, 2 cm of toe movement and 0.30 m/s of ankle speed, followed by a return step with less than 4 cm of excess travel. The foot lock test also exercises a 15 cm correction and an interrupted recovery at 30, 60, 120 and 144 Hz.

## Forward jog stops

December 15, 2026 · Starfield 1.16.244.0 · Local release build `07e03e09aaae45a2` · Pack `bd7afd5c62ffaa42`

On the [travel course](../WORKBENCH.md#compare-steady-travel-speeds), Responsive took a smaller recovery step after the player stopped. The matcher now favors an upright plant when the remaining braking distance is short enough. It uses the swing foot and time to rest to choose the landing. The movement controller and travel speeds are unchanged.

| Setup | Jog (m/s) | Steps/min | Stop (ms) | Travel after release (cm) | Ankle recovery (cm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Vanilla | 4.976 | 185.8 | 345 | 67.3 | 23.0 |
| Responsive before | 4.971 | 184.6 | 350 | 82.9 | 52.2 |
| Responsive after | 4.973 | 184.6 | 345 | 81.8 | 19.2 |

Each value is the median of three third-person keyboard runs on level ground. The new ankle readings were 19.8, 17.7 and 19.2 cm. Recovery includes intentional steps from the time the player stays within 1 cm of rest until one second after release. It cannot establish whether a shoe slides. Median toe movement over 50 ms at jogging speed was 1.54 cm before and 1.53 cm after.

Only Responsive was rerun in Starfield. The first two launches stopped during camera setup after a focus change and held Alt. All three cleaned up. The completed run and previous captures used the same fixture, recorder and input driver. See `artifacts/feel-comparison/jog-stop-before/` and `jog-stop-after/` locally.

The 60 FPS full-body simulation sampled 40 release timings per preset and tracked ankles through the return to idle. Recovery ranged from 14.8 to 20.0 cm for Responsive and 11.1 to 26.6 cm for Snappy. Both met the existing limits for hip motion, playback rate and foot speed on the transition to idle. The Weighted jog and sprint checks retained their full braking clips.

## Longer strides and cadence

December 15, 2026 · Starfield 1.16.244.0 · Local release build `781577959b256b15` · Pack `bd7afd5c62ffaa42`

All three presets matched vanilla within **1.22% for cadence** and **0.53% for speed**. The [travel course](../WORKBENCH.md#compare-steady-travel-speeds) measured three runs per gait with third-person keyboard input on level ground, weapons holstered. It used the same vanilla recording as the earlier speed test. The three updated presets used identical game files, settings and movement inputs apart from the preset selection.

| Setup | Walk steps/min | Jog steps/min | Sprint steps/min | Jog step length | Sprint step length |
| --- | ---: | ---: | ---: | ---: | ---: |
| Vanilla | 84.7 | 185.8 | 241.0 | 1.61 m | 1.91 m |
| Snappy | 85.2 | 185.2 | 243.9 | 1.61 m | 1.90 m |
| Responsive | 85.3 | 184.6 | 241.0 | 1.62 m | 1.92 m |
| Weighted | 85.2 | 184.6 | 241.0 | 1.62 m | 1.92 m |

| Setup | Walk (m/s) | Jog (m/s) | Sprint (m/s) | To 90% jog (ms) | Jog stop (ms) | Travel after release (cm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Vanilla | 1.083 | 4.976 | 7.682 | 575 | 345 | 67.3 |
| Snappy | 1.083 | 4.968 | 7.708 | 345 | 170 | 41.5 |
| Responsive | 1.084 | 4.971 | 7.723 | 585 | 350 | 82.9 |
| Weighted | 1.084 | 4.971 | 7.706 | 710 | 505 | 115.1 |

The previous build took 213–214 steps per minute jogging and 270–273 sprinting. At the same travel speed, the longer steps allow slower playback of both the arm swing and leg motion. The recorder measures cadence from repeating left and right foot heights. Step length is the distance covered per step.

Median horizontal toe movement over 50 ms during low passes fell from 1.53–1.62 to 1.40–1.54 cm jogging and from 2.24–2.51 to 1.91–2.23 cm sprinting. The new walk readings were 0.43–0.45 cm. The measurement includes foot roll. Visible sliding, slopes and physical gamepad input still need visual or hands-on checks.

Local reports under `artifacts/feel-comparison/` are `cadence-before/` and `cadence-final/`. The first Weighted session lost focus and was repeated in full. All four selected captures passed cleanup. The offline zigzag test covered 549 cases with maximum movement of a locked foot under 1.5 cm per frame at 30, 60 and 120 FPS.

| Setup | Capture under `artifacts/game-tests/` |
| --- | --- |
| Vanilla | `20261215-060519-542-LocomotionFeelVanilla` |
| Snappy | `20261215-072437-893-LocomotionFeelSnappy` |
| Responsive | `20261215-072910-654-LocomotionFeelResponsive` |
| Weighted | `20261215-073144-896-LocomotionFeelWeighted` |

## Steady travel speeds before the cadence adjustment

December 15, 2026 · Starfield 1.16.244.0 · Local release build `481ffce41fa4d79b` · Pack `bd7afd5c62ffaa42`

All nine preset speeds came within **0.4% of vanilla**. At the same jogging pace, Weighted traveled 71.2 cm farther than Snappy after key release.

| Setup | Walk (m/s) | Jog (m/s) | Sprint (m/s) | To 90% jog (ms) | Jog stop (ms) | Travel after release (cm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Vanilla | 1.083 | 4.976 | 7.682 | 575 | 345 | 67.3 |
| Snappy | 1.086 | 4.977 | 7.705 | 340 | 170 | 42.6 |
| Responsive | 1.083 | 4.975 | 7.698 | 580 | 345 | 80.6 |
| Weighted | 1.083 | 4.972 | 7.711 | 710 | 500 | 113.8 |

The [travel course](../WORKBENCH.md#compare-steady-travel-speeds) used third-person keyboard input on level ground with weapons holstered. Vanilla ran without Locomotion. The presets shared the same release DLL, pack and settings apart from the preset. Each value is the median of three runs. Speed comes from a fit to player position over 1.6 seconds ending 100 ms before release. Stop time ends when the player stays within 1 cm of the resting position.

For comparison, the original 1.0.0 Responsive build measured 1.689, 4.225 and 6.317 m/s on this course. Its steady jog was 15.1% slower than vanilla. The earlier 19% figure below used a shorter approach to a change of input.

### Foot movement

The recorder sampled both feet in world space. During low toe passes, median horizontal toe movement over 50 ms was 0.42–0.44 cm walking, 1.53–1.62 cm jogging and 2.24–2.51 cm sprinting across the three presets. Vanilla measured 0.00, 0.67 and 4.12 cm.

On Responsive, changing speed and cadence alone increased the jog and sprint measurements from 1.55 and 2.46 cm to 2.08 and 3.31 cm. Allowing the heel to rise and the ankle to follow the rolling foot brought them back to 1.62 and 2.45 cm. The ankle moved farther during push-off. These samples include natural foot roll and cannot establish whether the boot visibly slips. Slopes and physical controller input still need separate checks.

The local report and per-trial data are under `artifacts/feel-comparison/travel-final/`. The original and intermediate comparisons are in `travel-original-responsive/` and `travel-before-roll/` alongside it. Only complete runs with confirmed cleanup count. The interrupted Snappy run was repeated in full.

| Setup | Capture under `artifacts/game-tests/` |
| --- | --- |
| Vanilla | `20261215-060519-542-LocomotionFeelVanilla` |
| Snappy | `20261215-062634-840-LocomotionFeelSnappy` |
| Responsive | `20261215-062013-634-LocomotionFeelResponsive` |
| Weighted | `20261215-062401-751-LocomotionFeelWeighted` |
| Original Responsive | `20261215-061739-843-LocomotionFeelResponsive` |
| Responsive before foot roll adjustment | `20261215-060959-158-LocomotionFeelResponsive` |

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

Physical gamepad input, furniture scenes and multi-stage choreography still need [manual checks](../MANUAL_TESTING.md).

### Vanilla and the three presets in 1.0.0

The [independent recorder](../WORKBENCH.md#compare-vanilla-movement-and-presets) sampled the player's position and facing at about 120 Hz on Starfield 1.16.244.0. The vanilla session omitted Locomotion. Each preset used the DLL and pack above from the 1.0.0 Nexus upload ZIP (`12d60e184fe4ed93`). All four sessions used the same private save, third-person camera and keyboard route. No other movement mod was active.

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

See the [workbench guide](../WORKBENCH.md) to repeat the tests or rescore a capture. Git excludes the recordings and the run folders under `artifacts/game-tests/`.

| Case | Run folder |
| --- | --- |
| Release and paired scenes | `20261214-234057-534-LocomotionReleaseAnimationPair` |
| Extended stress | `20261214-233414-677-LocomotionPackedWorkbench` |
| Wall contact | `20261214-233844-108-LocomotionPackedWorkbench` |
| Combat and playback | `20261214-233945-631-LocomotionPackedCombatAnimation`, `20261214-234156-443-LocomotionPackedCombatAnimation`, `20261214-234333-660-LocomotionPackedCombatAnimation` |

The local video review is at `build/lead-check/review/index.html`. The original combat reports retain the incomplete-CSV verdict. The rescored copies are under `build/lead-check/rescored/`.
