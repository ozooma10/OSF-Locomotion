# OSF Locomotion optimization results, December 24, 2026

The clearest gains were **zero recurring player allocations on this route** and **faster final boot contact detection**. Across two fresh in-game comparisons, mean player update time fell by 0.48 µs (0.94%) and 3.20 µs (6.15%). The effect on long frames varied. The results support a small CPU saving with no measured FPS gain. Both builds still cost more per player update than the [original release](PROFILING_2026-12-24.md) did in the earlier captures.

## In game

These are elapsed microseconds in the player hook outside native engine compose. Compare before and after within a mode. The extra scopes in the detail pair add overhead. Allocations count calls through the DLL's allocation hooks during the player update.

| Mode | Build | Updates | Mean | p95 | p99 | Max | ≥300 µs | Allocations |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Timers | Before | 9,695 | 51.07 | 78.23 | 115.22 | 258.5 | 0 | 772 |
| Timers | After | 9,710 | 50.60 | 79.80 | 117.40 | 465.9 | 1 | 1 |
| Trace | Before | 9,708 | 51.98 | 81.36 | 118.57 | 393.8 | 1 | 773 |
| Trace | After | 9,761 | 48.78 | 76.70 | 111.00 | 350.6 | 2 | 1 |
| Detail | Before | 9,703 | 54.10 | 86.70 | 123.79 | 397.9 | 2 | 772 |
| Detail | After | 9,702 | 53.50 | 83.40 | 121.50 | 503.5 | 2 | 1 |

The standard and trace pairs cover 38,874 updates. Means and p95s in both modes are well within the 300 µs target. Mean native compose, timed separately, also fell from 65.11 to 64.06 µs and from 65.72 to 63.95 µs. Run conditions can move even unchanged code by amounts comparable to these gains. The standard pair and trace pair each have one run per build. Frames within a run are correlated.

The slowest 1% of traced player updates averaged 154.58 → 141.67 µs. Across the standard and trace pairs combined, updates at or above 300 µs rose from one to three. The two optimized trace outliers concentrated in trajectory prediction and root orientation warping during reversals. The largest detail spike took 503.5 µs, including 437.4 µs in blending and unpacking during draw. These are elapsed timings and cannot separate CPU work from preemption. There is no reliable improvement in hitch rate.

### What got faster

Each stage is self time in µs per player update. This includes zero for updates where the stage did not run.

| Stage | Timers | Trace |
| --- | ---: | ---: |
| Final boot contact | 0.410 → 0.333 | 0.450 → 0.286 |
| Arm clearance | 1.231 → 1.268 | 1.236 → 1.174 |
| Foot lock IK | 4.205 → 4.340 | 4.519 → 3.990 |
| Ground rays | 3.182 → 3.208 | 3.270 → 3.223 |
| Ozz sampling | 4.255 → 4.128 | 4.189 → 3.984 |
| Graph reads | 4.914 → 4.629 | 4.668 → 4.558 |
| Driver outside named stages | 15.008 → 14.741 | 15.736 → 14.099 |

Boot detection fell by 19% and 36%, saving 0.076 and 0.164 µs per update. Little of the whole-route change can be attributed to that stage alone. The arm and foot lock stages moved in opposite directions between pairs. Graph reads, ray counts and the matcher were deliberately left alone. The driver residual includes unmeasured code and timer bookkeeping.

The detailed capture confirmed **771 submissions and 771 actual weapon reads on each build**. Submission averaged 1.685 → 0.437 µs per post, a 74% reduction. Spread over all player updates this saved 0.099 µs. The 771 allocations of 304 bytes disappeared, removing 234,384 bytes of allocation traffic over about 81 seconds. Each optimized capture retained one 2,072-byte player allocation at draw. A separate camera allocation is outside that count.

The combined player body, surface and pack block measured 0.588 → 0.515 µs per update. This does not isolate the cost of the default selection shortcut. Native footstep dispatch averaged 55.06 → 54.86 µs per event, with 202 → 195 events in the detail runs. Live travel differed. The replay below compares event decisions on identical inputs.

### Movement and release controls

Each cell shows before → after. Distance is cumulative horizontal travel in game units. The phase windows include brief marker waits. The clean controls omit the waits.

| Phase | Timers µs | Trace µs | Timers distance | Trace distance |
| --- | ---: | ---: | ---: | ---: |
| Idle | 42.10 → 43.10 | 46.25 → 38.65 | 0.00 → 0.00 | 0.00 → 0.00 |
| Eight directions | 51.41 → 51.02 | 54.14 → 48.27 | 25.40 → 25.41 | 25.31 → 25.38 |
| Reversals and sprint | 53.39 → 52.46 | 54.91 → 51.88 | 98.08 → 97.86 | 97.57 → 96.21 |
| Jump | 52.81 → 51.95 | 50.20 → 48.51 | 22.26 → 22.38 | 22.28 → 22.38 |
| Curves | 53.95 → 50.37 | 52.09 → 48.96 | 25.20 → 25.84 | 25.09 → 25.11 |
| Draw | 51.10 → 51.40 | 50.20 → 50.95 | 41.51 → 41.65 | 49.55 → 41.81 |
| Combat strafe | 44.10 → 46.23 | 45.78 → 40.09 | 3.54 → 9.31 | 3.57 → 3.55 |

The two fresh runs of the unchanged DLL covered 41.51 and 49.55 units during draw. Similarly, both builds produced short and long strafes across captures. When strafe travel reached about 9.3 units, the extra travel was in the second of two repetitions. The first repetition traveled about 1.8 units. These differences were already present in the original controls. The observer records position, angles and cell, so it cannot tell us the exact weapon posture or prove a cause.

Restricting the comparison to idle through curves removes the variable weapon segments and the pre-marker interval. The mean changed from 51.92 to 50.93 µs with timers and 53.10 to 49.30 µs with tracing. Jump vertical ranges were 1.37 → 1.37 and 1.35 → 1.39 units.

The clean release control measured a mean actor interval of 8.3327 ms before and 8.3329 ms in both optimized runs. The p99 values were 8.834, 8.801 and 8.892 ms respectively. All three averaged about 120 Hz without a within-phase interval over 16.67 ms. These measurements track actor updates. They cannot measure GPU presentation.

The clean runs covered 45.11 units during draw before and 46.48 and 44.72 after. The first optimized run failed to reach the usual speed in the last sprint of that segment. The 95th percentile of horizontal speed over six-sample intervals in that leg was 7.65 units/s before, 4.98 after and 7.65 in a repeat with the identical optimized DLL. All three optimized profiling runs reached 7.62–7.73 units/s. The cause of the single short sprint is unresolved. The repeat and deterministic results give no evidence of a consistent change in movement speed.

## What stayed the same

- [Leg transforms](../../src/Animation/TwoBoneLegIK.cpp) share the center-of-mass and hips calculation only when both legs reference the same joints in the same pose. Combat crouch reuses its unmodified input pose when capping the lift. [Boot contact](../../src/Animation/PoseWarpingPass.cpp) still evaluates the final pose after adjustments. Reusing the earlier terrain snapshot for that calculation would give stale foot positions.
- [Arm clearance](../../src/Animation/ArmClearance.cpp) mirrors one shoulder rotation and omits a tilt calculation when its weight is zero. [Bank selection](../../src/Animation/BankLoader.cpp) still evaluates every applicable condition and logs transitions. [Neutral surface multipliers](../../src/Surface.h) leave the original parameters in place while retaining surface metadata.
- [Equipment reads](../../src/Animation/PackEquipment.cpp) use one reusable delegate slot. Only final disposal releases the slot. A second outstanding request uses separate heap storage. The 100 ms refresh interval, ownership check and stale-ticket protection are unchanged. A private eight-thread check exercised the real delegate and CommonLib release path with 160,000 stale requests, retained references, timeout and reset. This exercises lifetime without calling the game's weapon getter.
- No animation clips, joint counts, interpolation rules, matcher settings, graph or terrain sample rates, weapon speeds or input timing changed.

### Deterministic replay

A private copy of the production-logic benchmark recorded the 600-frame holstered and 360-frame combat scripts with the suit both on and off at six time steps (30, 60, 90, 120, 144 and 240 Hz). The scripts include reversals, slopes, sprint, stops, crouch, jump and landing. The input sequence stays frame-indexed at each time step. This checks equivalence between builds at each rate.

The 11,520 updates produced identical 49,164,738-byte streams. These contain the databases' root velocities, selected clip indices, capsule XY and velocity, heading and visual heading, sampled contacts, joint positions and rotations, and footstep decisions on evaluated frames. SHA-256 was `B7601B97B34323F0A24D5BA2C72B06A93D7FC2A95A27B3EB05F918E761F20DFC` for both. The separate [leg test](../../tests/FootLockIKTest.cpp) compares paired and independent results, including a modified pose, distinct hips and an invalid chain.

This covers the offline pipeline. It cannot establish visual equivalence for every engine pose, third-party bank, camera or terrain. The live route measures actor movement and stage timings. It does not record rendered joint transforms.

## Offline measurements

The same 170 benchmark rows ran in 28 independent processes. Each timing below is a median of six process means on the current 252 holstered and 316 combat clips. A second set of six pairs held the original 252 and 314 clips fixed. Two more pairs ran the full loading cases. No timed non-startup case, pipeline stage or feature ablation recorded an allocation.

| Workload on current assets | Before µs | After µs | Change | Faster pairs |
| --- | ---: | ---: | ---: | ---: |
| Both legs, forward kinematics | 0.0809 | 0.0751 | −7.1% | 6/6 |
| Arm clearance, spacesuit | 0.2992 | 0.2830 | −5.4% | 6/6 |
| Footstep detection, holstered | 0.1618 | 0.1431 | −11.5% | 6/6 |
| Footstep detection, combat | 0.1599 | 0.1414 | −11.6% | 6/6 |
| Foot lock IK, holstered | 0.9309 | 0.8922 | −4.2% | 5/6 |
| Foot lock IK, combat | 0.9988 | 0.9852 | −1.4% | 3/6 |
| Run without search | 4.8758 | 4.9444 | +1.4% | 2/6 |
| Run with search | 5.4221 | 5.4413 | +0.4% | 2/6 |
| 180° reversal | 12.3461 | 11.9911 | −2.9% | 4/6 |
| Strafe without search | 3.3850 | 3.3671 | −0.5% | 3/6 |
| Strafe with search | 10.1278 | 10.1673 | +0.4% | 3/6 |
| All features enabled | 7.3345 | 7.3575 | +0.3% | 3/6 |

On original clips, detection also fell from 0.1529 to 0.1401 µs holstered and 0.1539 to 0.1431 µs in combat. Some isolated foot lock cases rose slightly on current assets, including the slope case at 0.6821 → 0.6926 µs. Across all standard rows, only idle-break setup exceeded the earlier investigation threshold of +5%, +0.05 µs and at least five slower pairs. It rose from 0.4778 to 0.5438 µs in all six pairs. This is a startup cost. The scheduler source and its 12 allocations were unchanged. On the original clips, additive lean loading also rose from 53.24 to 59.73 µs in five of six pairs. The same comparison on current assets was 55.89 → 56.50 µs.

### Loading

[MotionDatabase](../../src/Matching/MotionDatabase.h) reuses one temporary path for a database load, keeps the first sample at the identity and reuses the computed sine and cosine of each sample. Holstered database load fell from 4.783 to 4.673 ms and combat from 5.715 to 5.595 ms. This retains the root velocity table and its original precision.

| Base assets | Before ms | After ms | Allocations before → after |
| --- | ---: | ---: | ---: |
| Packed, full suite | 24.28 | 25.90 | 2,458 → 1,953 |
| Both loose caches | 23.78 | 24.56 | 4,079 → 3,574 |
| Loose GLBs | 184.90 | 183.25 | 2,162 → 1,657 |
| Packed, isolated repeat | 32.11 | 32.08 | 2,458 → 1,953 |

The two full runs each timed seven loads. Both showed a slower packed load, so eight additional pairs alternated order with only `--full --suite=startup --filter=AllAssets(ozzpack)`. Six of eight favored the new build with negligible change in the median. Compare within each row because the preceding workloads differ. The reliable gain across the three paths is **505 fewer allocations and 670,894 fewer cumulative allocated bytes** per base load. This excludes the female pack and says nothing about retained working set.

## Reproduction and evidence

The reference was `74891b2`, with production code identical to the [earlier dev profile](PROFILING_2026-12-24.md) at `3e87477`. The optimized build was `986b50e`. Both used MSVC 1951, releasedbg, the same Ryzen 9 7950X, CommonLibSF `befd1b3`, commonlib-shared `42aa243`, identical INI and identical base and female packs. Starfield 1.16.244.0 used the isolated third-person fixture in cell 2876329, Natural and Fast Sprint. The game queue verified the loaded DLL hashes, player and cell, advancing samples and temporary cleanup. The input guard interrupted one baseline attempt and one optimized detail attempt. The harness removed both temporary setups. Neither attempt enters the results.

The standard timer pair ran optimized first, then baseline. The trace pair ran baseline first, then optimized. The detail and clean control comparisons reuse the verified original baseline captures from the same day. The private timing builds use the same extended ring as the earlier profile. All player percentiles use the full frame series. Trace self time subtracts nested events on the same thread. The clean release pair has no profiler or marker waits. The daily install uses its normal development settings and is outside these timings.

Local evidence is under `build/opt24/`. Open `report.html` for the time series, movement distances, slowest frames and offline filtering. The `offline.csv` columns A and B compare before and after on current assets. C and X repeat the comparison on original assets. Files 1–6 are standard runs. Files 7–8 contribute only the additional full cases. The independent packed-load repeats are in `recheck/`. Private replay code, matching binaries and local scoring files stay outside the shipped payload. Recompute the comparison on the profiling host from the repository root.

```powershell
python build/opt24/score_live.py
python build/opt24/score_trace.py
python build/opt24/score_offline.py
python build/opt24/compare.py
python build/opt24/movement.py
python -X utf8 build/opt24/make_report.py
```
