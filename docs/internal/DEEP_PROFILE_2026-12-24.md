# Where OSF Locomotion still spends time, December 24, 2026

The optimized build (`e34c6fb`) saved **0.85–0.91 µs of forecasting per player update** on the scripted route. Total time fell by 1.52 µs (3.14%) with timers and 0.51 µs (1.08%) with tracing against the [previous build](OPTIMIZATION_2026-12-24.md) (`986b50e`). The remaining gap to [v1.0.0](PROFILING_2026-12-24.md) (`cd6afbf`) was 5.69 µs (13.8%) and 2.12 µs (4.8%) respectively. The deterministic replay matched the previous build. There is no demonstrated improvement in frame rate or hitches.

## In-game results

Times are elapsed µs in the player hook, excluding original engine compose. Each build ran once per mode. Compare within a mode. Each percentile uses the full player frame stream. Allocations are counted only while the hook is active.

| Mode | Build | Updates | Mean | Median | p95 | p99 | Max | ≥300 µs | Allocations |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Timers | v1.0.0 | 9,709 | 41.27 | 37.90 | 68.20 | 104.08 | 371.50 | 5 | 1 |
| Timers | Previous | 9,710 | 48.49 | 45.40 | 81.60 | 123.59 | 469.40 | 5 | 1 |
| Timers | Optimized | 9,772 | 46.97 | 43.60 | 78.84 | 123.73 | 441.90 | 4 | 2 |
| Trace | v1.0.0 | 9,702 | 44.54 | 41.40 | 74.30 | 115.60 | 449.70 | 5 | 1 |
| Trace | Previous | 9,768 | 47.17 | 44.80 | 75.27 | 114.70 | 292.00 | 0 | 2 |
| Trace | Optimized | 9,762 | 46.66 | 43.50 | 78.20 | 119.34 | 560.70 | 3 | 1 |

Forecasts dropped from 3,324 to 1,853 with timers and from 3,339 to 1,811 with tracing. Searches changed from 1,721 to 1,740 and 1,743 to 1,738. In traced reversals, forecasting fell from 2.66 to 1.05 µs per update. The number of forecasts required per second depends on the active turns and inputs. A forecast still costs several µs when a search needs one.

Triples below are **v1.0.0 / previous / optimized**. Each row is self time per player update in µs. This subtracts nested stages and includes zeros when a stage did not run.

| Stage | Timers | Trace |
| --- | ---: | ---: |
| Trajectory forecast | 1.676 / 1.811 / 0.960 | 1.780 / 1.782 / 0.867 |
| Motion search | 0.584 / 0.617 / 0.605 | 0.600 / 0.606 / 0.611 |
| Blend and unpack | 0.654 / 0.855 / 0.834 | 0.746 / 0.778 / 0.751 |
| Foot IK | 3.419 / 3.906 / 3.843 | 3.759 / 3.784 / 3.946 |
| Sampling | 3.951 / 4.013 / 3.889 | 4.161 / 3.857 / 3.862 |
| Graph reads | 3.891 / 4.560 / 4.376 | 4.068 / 4.289 / 4.365 |
| Foot rays | 2.779 / 3.236 / 3.200 | 2.970 / 3.245 / 3.117 |
| Lean and look | 2.069 / 3.074 / 2.884 | 2.317 / 2.941 / 2.576 |
| Driver outside named stages | 11.391 / 13.822 / 13.786 | 12.453 / 13.474 / 13.850 |

Driver work that the standard timers do not break down accounted for the largest remaining difference from v1.0.0, up 2.40 µs with timers and 1.40 µs with tracing. Named costs higher in both captures include lean and look (+0.82 / +0.26 µs), graph reads (+0.49 / +0.30 µs), arm clearance (+0.34 / +0.31 µs) and footstep detection (+0.28 / +0.24 µs). These include changes in how often features ran.

Both newer builds retained a single 2,072-byte allocation around drawing a weapon in the traces. The previous trace also recorded 48 bytes in idle. There was no repeating allocation proportional to frames. The small differences in total player time fall within the variation between some same-day captures of identical builds.

### Long updates

The slowest 1% of traced player updates averaged 161.07 / 142.78 / 159.97 µs. The optimized trace had three updates above 300 µs, all during reversals. Ozz slot sampling accounted for 471.0 of 560.7 µs and 360.1 of 419.6 µs in the two longest. The third included 115.2 µs of graph reads and 164.0 µs outside the player hook's named stages. Across both modes there were ten / five / seven such updates.

Sampling self time over the entire trace barely changed. The median was 3.4 / 3.2 / 3.1 µs and p95 was 9.4 / 8.5 / 8.5 µs. Counts at or above 100 µs were 2 / 2 / 3. Removing the highest 1% of sampling times within reversals gives means of 4.48 / 4.17 / 4.15 µs. This does not show a broad sampling regression. These wall-clock intervals include any thread preemption or engine stalls. A CPU scheduling trace around the largest events would help determine what caused the stalls.

## Remaining costs

Two extra traces recorded 597,000 and 616,201 events. The first had no separate two-bone and combined lean/aim timings because the shared animation target compiled out those scope macros. The second used explicit timers in that private copy. Its empty scope measured 0.024 µs. Use the detailed scopes for attribution only. Their overhead changes the enclosing totals.

| Detail from the expanded trace | Calls | Self µs / player update | Mean µs / call |
| --- | ---: | ---: | ---: |
| Sample cache and Ozz job | 12,457 | 3.179 | 2.476 |
| Native foot raycast | 12,559 | 2.462 | 1.902 |
| First-person, jump, air and ground graph reads | 9,703 | 2.336 | 2.336 |
| Combined lean and aim application | 8,782 | 2.069 | 2.286 |
| Speed, action and interaction checks | 9,703 | 1.199 | 1.199 |
| Submit footstep | 195 | 1.091 | 54.262 |
| Playback rates and root motion | 9,703 | 1.088 | 1.088 |
| Toe articulation, both feet | 9,594 | 0.603 | 0.610 |
| Two-bone leg solve | 13,458 | 0.520 | 0.375 |

The combined lean/aim pass and sample setup are the best remaining places to investigate redundant math or copies. The two-bone solve accounts for only about 13% of the foot IK block. The rest includes contact management, kinematics, toes and posture. In the expanded trace, footstep submission appeared on 16 of the slowest 97 updates and neither of the two updates above 300 µs. Graph action checks included one 473.4 µs outlier. Reducing ground probes or retaining graph state across updates could delay reaction to terrain or input. The current changes preserve those reads, event timing and pose work.

## Movement controls

The first two columns are mean player µs. The last two are horizontal travel in game units. Each triple again reads v1.0.0 / previous / optimized.

| Phase | Timers | Trace | Timers travel | Trace travel |
| --- | ---: | ---: | ---: | ---: |
| idle | 32.66 / 39.61 / 37.83 | 35.29 / 37.34 / 37.95 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 |
| compass | 41.13 / 47.20 / 47.55 | 46.43 / 47.32 / 48.35 | 25.51 / 25.42 / 25.50 | 25.50 / 25.52 / 25.45 |
| reversals | 45.06 / 51.16 / 48.48 | 48.39 / 49.33 / 49.29 | 96.16 / 98.18 / 96.74 | 96.21 / 97.54 / 96.67 |
| jump | 46.16 / 48.33 / 47.30 | 48.02 / 47.88 / 47.38 | 22.29 / 22.32 / 22.32 | 22.35 / 22.29 / 22.33 |
| curves | 44.10 / 49.52 / 49.82 | 46.09 / 47.11 / 48.53 | 25.15 / 25.89 / 25.16 | 25.16 / 25.44 / 25.18 |
| draw | 37.14 / 49.91 / 48.28 | 40.10 / 48.27 / 45.09 | 41.86 / 41.61 / 41.87 | 41.91 / 41.70 / 49.35 |
| strafe | 33.50 / 42.04 / 41.89 | 37.16 / 43.65 / 41.58 | 3.53 / 3.56 / 3.56 | 3.53 / 3.54 / 3.56 |

The optimized trace followed the longer draw route seen in earlier captures. Using only idle through curves, the mean fell from 48.93 to 47.26 µs with timers and rose from 47.34 to 47.67 µs with tracing. This sensitivity check limits confidence in the whole-course gain. It does not affect the measured reduction in forecasting.

The uninstrumented release DLL ran twice. The previous clean controls were captured earlier the same day, also twice with the same DLL. Intervals are between actor observations within phases, in ms. No within-phase interval exceeded 16.67 ms in these controls. This is roughly 120 Hz on all builds and does not measure presentation.

| Clean build | Mean ms | p95 ms | p99 ms | Draw travel | Strafe travel |
| --- | ---: | ---: | ---: | ---: | ---: |
| v1.0.0 | 8.333 | 8.643 | 8.821 | 45.17 | 3.56 |
| Previous, first | 8.333 | 8.648 | 8.801 | 46.48 | 3.56 |
| Previous, repeat | 8.333 | 8.672 | 8.892 | 44.72 | 3.56 |
| Optimized, first | 8.333 | 8.675 | 8.879 | 44.63 | 9.24 |
| Optimized, repeat | 8.333 | 8.683 | 8.916 | 44.99 | 3.53 |

The two optimized clean runs used identical DLLs and packs. They traveled 1.82 and 1.77 units on the first strafe, then 7.42 and 1.76 on the second. Earlier builds also produced both outcomes. The optimized final draw sprint reached 7.63 and 7.64 units/s at p95. The observer cannot establish the weapon state or cause of the intermittent strafe difference. The live route alone cannot prove movement equivalence.

## Controlled comparisons

The same 600-frame holstered script used **191 forecasts instead of 252**, with the same 172 searches, 600 slot-sampling passes and 600 foot IK passes. The 360-frame combat route retained 112 forecasts and 112 searches. These counts held in all six rounds on both asset sets. The original release made 164 searches on the holstered route. Matching the previous build is the behavior constraint.

Values are medians of per-process means in µs. The first three columns use each build's own assets. The final two rerun both newer builds on the original assets. Pairs show how often the optimized build beat the previous one on current assets. The all-features row measures the holstered pipeline with all features enabled in the benchmark. It excludes live graph queries, physics and other native calls.

| Workload | v1.0.0 | Previous | Optimized | Faster pairs | Previous on v1 | Optimized on v1 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| All features | 7.6052 | 7.3300 | 6.9318 | 5/6 | 7.9034 | 7.4048 |
| Unpack one skeleton | 0.0991 | 0.0980 | 0.0618 | 6/6 | 0.1018 | 0.0671 |
| Rotate 66 vectors | 0.1490 | 0.1474 | 0.1186 | 5/6 | 0.1484 | 0.1181 |
| Forecast, holstered | 1.3507 | 1.3839 | 1.0221 | 5/6 | 1.4455 | 1.0905 |
| Blend and unpack, holstered | 0.2330 | 0.2341 | 0.2008 | 5/6 | 0.2386 | 0.2037 |
| Blend and unpack, combat | 0.1494 | 0.1525 | 0.1202 | 5/6 | 0.1533 | 0.1208 |
| Foot IK, holstered | 0.8475 | 0.9152 | 0.8969 | 3/6 | 0.9254 | 0.8985 |
| Foot IK, combat | 0.9455 | 1.0080 | 0.9696 | 4/6 | 1.0055 | 0.9807 |
| Running, no search | 5.3731 | 4.9395 | 4.8476 | 4/6 | 5.4920 | 5.3492 |
| Running, search | 5.8712 | 5.4279 | 5.4391 | 3/6 | 5.9400 | 6.0164 |
| 180° reversal | 12.1572 | 12.2550 | 12.5336 | 3/6 | 12.6419 | 12.7789 |
| Strafe, no search | 3.7433 | 3.4104 | 3.3291 | 5/6 | 4.0733 | 3.8394 |
| Strafe, search | 10.3809 | 10.1730 | 10.2394 | 2/6 | 10.5242 | 10.3467 |

The all-features result improved 5.43% against the previous build and 8.85% against the original. With the original assets held fixed, the improvements were 6.31% and 2.63%. The latter comparison helps separate code from changes to content. The original and current footstep detectors have different responsibilities. The current version follows the final posed boots.

### Slower cases and repeats

The standard suite showed a 2.27% increase on the worst-case reversal. Eight additional alternating pairs of isolated pipeline runs measured 12.05 → 12.45 µs (+3.32%, slower in six pairs). The running case without search also reversed direction in isolation, 4.85 → 5.01 µs. Combat without search improved 3.35 → 3.29 µs. The mixed all-features repeat measured 7.37 → 7.26 µs (−1.51%, faster in four pairs). The magnitude depends on the workload and preceding tests.

Some individual holstered search cases are consistently slower than the previous build. Forced 90° cuts rose from 0.844 to 0.862 µs in isolation, slower in eight pairs. Forced reversals rose from 0.801 to 0.826 µs in seven pairs and stop entries from 1.354 to 1.416 µs in eight. All three remained below the original release's cost in the standard suite. Search self time in game changed by about 0.01 µs per update or less. The larger forecast saving justifies keeping this change. No search cadence, candidate threshold or blend setting was changed to improve these numbers.

The two full runs showed a slower packed base load, 21.98 → 22.75 ms (v1.0.0 was 23.95 ms). Both newer builds allocated 1,953 times per load. Isolated repeats measured 29.00 → 29.10 ms. Combat database loading went from 5.445 to 5.581 ms in the standard suite and from 5.574 to 5.454 ms in isolation. Compare within each test because the preceding work differs. All measured non-startup offline cases retained zero heap allocations.

## Changes and equivalence

* [Turn selection](../../src/Animation/ClipSelection.cpp) computes the full forward forecast when a search or post-apex check can use it. Combat keeps the original forecast type. [Turn rules](../../src/Matching/MotionMatcherRules.cpp) share the original walk, crouch, jog and sprint thresholds. Braking skips steering setup that the integrator would ignore. Prediction keeps the original integration steps.
* [Pose unpacking](../../src/Animation/ClipLoader.h) uses Ozz transposes for four joints and limits writes to the actual tail. [Joint rotation](../../src/Math/LocomotionMath.h) computes three coordinates in parallel with the same operation order, including in-place vectors. The code reads and writes only three vector components. The pack, clip sampling rate, pose layers, foot solver, movement tuning and collision probes are unchanged.
* The replay compared e34c6fb to 986b50e at 30, 60, 90, 120, 144 and 240 Hz, with and without a spacesuit. Each combination ran 600 holstered and 360 combat frames. All 49,164,738 recorded bytes matched across the 11,520 frames, including root velocity tables, clip indices, capsule XY, mover velocity, headings, contacts, footstep decisions and joint translations and rotations. SHA-256 was `B7601B97B34323F0A24D5BA2C72B06A93D7FC2A95A27B3EB05F918E761F20DFC`.
* Tests cover turn cancellation at the boundary, all output lengths from zero to 74 joints and 1,024 scalar reference rotations including a sentinel outside the vector. The matching, clip selection, pack, foot lock, footstep, body dynamics, directional, wall, motion quality, character bus, combat strafe and profiler suites passed. The replay is a sampled equivalence check. It cannot verify every terrain, mod combination or transition visually.

## Reproduction

All fresh runs used MSVC 1951 releasedbg, the same Ryzen 9 7950X, CommonLibSF `befd1b3` and commonlib-shared `42aa243`. The work started at `0524892`, the documentation commit after `986b50e`. The three production commits were `d0a54be`, `bd865f1` and `e34c6fb`. Private profiling overrides use the same extended frame ring and packed assets as the earlier comparisons. The original build has 252 holstered and 314 combat clips. Both newer builds used identical current assets with 252 and 316 clips and the female pack in game.

The local game queue ran Starfield 1.16.244.0 with the isolated third-person save in cell 2876329, Natural and Fast Sprint. Successful timer captures ran original, previous, optimized. Successful traces ran previous, original, optimized. Two optimized attempts stopped on an outside keyboard modifier. The harness removed both temporary setups and excluded them. All included runs passed the fixture, loaded DLL, phase, advancing sample and cleanup checks. Private traces were checked against event counts, nesting and totals. The normal MO2 install is the daily build. No new profiling scopes are in the installed code.

Local evidence is in `build/deep24/`. Open `report.html` to inspect frame windows, stages, trajectories and all 170 offline rows. In `offline.csv`, L is original, P is previous and N is optimized. C and X are the previous and optimized executables on the original assets. Rounds 1–6 alternate build order. Rounds 7–8 contribute only the extra full-suite cases. `recheck/` contains separate alternating pairs. Rescore on the profiling host from the repository root.

```powershell
python build/deep24/score_live.py
python build/deep24/score_trace.py
python build/deep24/score_offline.py
python build/deep24/movement.py
python build/deep24/repeats.py
python -X utf8 build/deep24/make_report.py
```
