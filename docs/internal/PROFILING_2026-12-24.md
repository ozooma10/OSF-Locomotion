# OSF Locomotion performance since v1.0.0

On December 24, 2026 the player update cost **3.40–4.79 µs more** on dev than at launch. The two comparisons give increases of 7.3% and 10.5%. Both builds stayed well within the [300 µs mean and p95 target](PROFILING.md#read-the-results). A new equipment poll accounts for all recurring allocations observed inside the player update. Its submission cost was only 0.13 µs per update.

## Live comparison

The first pair ran in release order. The trace pair ran in reverse order. These are elapsed microseconds for the player hook outside the original engine compose. Each percentile uses the entire capture.

| Mode | Build | Updates | Mean | Median | p95 | p99 | Maximum | ≥300 µs |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Timers | v1.0.0 | 9,698 | 45.46 | 43.8 | 73.3 | 113.2 | 362.2 | 3 |
| Timers | dev | 9,704 | 50.25 | 49.0 | 81.2 | 116.0 | 408.3 | 1 |
| Trace | dev | 9,700 | 50.28 | 48.6 | 79.6 | 117.2 | 377.0 | 1 |
| Trace | v1.0.0 | 9,703 | 46.88 | 45.6 | 74.7 | 111.4 | 212.6 | 0 |

The two pairs had 38,805 advancing updates and no reported frame gaps. The mean increase is about 0.04–0.06% of an 8.33 ms frame. Original compose measured separately at 63.87 → 65.41 µs and 65.24 → 65.44 µs. Summing timed non-engine self time across all hooks, including input and camera work, gave 57.03 → 62.56 µs and 58.24 → 62.15 µs per update. Some hooks execute on different threads. These sums omit uninstrumented work and cannot predict FPS.

### Which movements changed?

Each cell shows v1.0.0 → dev mean player time in µs. The two pairs agree most closely on idle, reversals and strafe.

| Phase | Timers | Trace | Interpretation |
| --- | ---: | ---: | --- |
| Idle | 36.14 → 41.34 | 36.98 → 42.19 | +5.2 even at zero travel |
| Eight directions | 46.67 → 49.13 | 47.63 → 52.29 | Similar distances |
| Reversals and sprint | 49.92 → 52.34 | 50.79 → 54.06 | Longest segment, about 32 s |
| Jump | 45.81 → 61.16 | 48.55 → 51.33 | Short segment, magnitude unstable |
| Curves | 47.92 → 52.17 | 52.14 → 50.07 | Direction changed between pairs |
| Weapon draw | 41.63 → 48.19 | 42.93 → 47.08 | Different travel |
| Combat strafe | 36.49 → 44.39 | 37.48 → 43.98 | +6.5–7.9 at nearly identical travel |

The actor recorder measured about 42 → 50 horizontal units in the draw phase. Dev includes the draw pace change in `a2f5598`. Excluding draw and the short pre-marker interval still leaves +4.45 and +3.21 µs across the remaining phases. Markers include brief waits before the next phase.

### Uninstrumented release controls

The original published DLL and a fresh dev release DLL each ran the route once with external actor sampling and no timer commands. Both mean intervals round to 8.33 ms, consistent with the observed 120 Hz cadence. This tests game-queue progress. It cannot resolve a difference of several microseconds, measure GPU presentation or rule out a slowdown at an uncapped frame rate.

| Build | Within-phase intervals | Mean ms | p95 ms | p99 ms | Maximum ms | Base pack log |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| v1.0.0 | 9,323 | 8.3329 | 8.643 | 8.821 | 10.053 | 28.04 ms |
| dev | 9,322 | 8.3327 | 8.634 | 8.834 | 9.766 | 27.63 ms |

The release runs lacked the marker waits. Their draw distance was similar at 45.17 and 45.11, but the second strafe traveled farther on dev (9.27 total across both strafes versus 3.56 at launch). Treat this as a movement difference to reproduce. The matched strafe timing above comes from the instrumented pairs.

## Hotspots

The stage table uses **self time per player update**. A row averages in zero for updates without that stage. The driver residual includes all code outside named child stages and the cost of the timers themselves.

| Stage | Timers, µs | Trace, µs | What to investigate |
| --- | ---: | ---: | --- |
| Driver residual | 12.71 → 14.98 | 13.29 → 15.16 | Largest increase, split further below |
| [Graph reads](../../src/Telemetry/PlayerStateProbe.cpp) | 4.38 → 4.93 | 4.40 → 4.79 | Third-person state probes, particularly armed posture |
| [Foot lock IK](../../src/Animation/PoseWarpingPass.cpp) | 4.04 → 4.30 | 4.00 → 4.24 | Consistent small increase |
| [Ozz slot sampling](../../src/Animation/ClipSelection.cpp) | 4.40 → 4.07 | 4.43 → 4.17 | Large absolute cost, improved in both pairs |
| Terrain foot rays | 2.93 → 3.27 | 3.00 → 3.23 | Higher during motion |
| Additive lean and look | 2.32 → 2.70 | 2.60 → 2.63 | Increase varied |
| Arm clearance | 0.79 → 1.22 | 0.84 → 1.15 | Ran on 7,221 → 9,704 updates in the first pair |
| Motion matcher search | 0.61 → 0.60 | 0.62 → 0.59 | Only 17–18 searches per 100 updates |
| Footstep detection | 0.086 → 0.467 | 0.085 → 0.452 | Both final legs evaluated for boot position and sole height |

In the trace, strafe graph reads rose from 5.01 to 5.53 µs. Arm clearance went from absent in strafe to 1.14 µs. The terrain and IK stages together cost 7.47 µs on dev over the whole trace. The matcher is a low priority given its stable, low average cost.

### Inside the driver

Extra scopes brought the player means to 52.51 µs on v1.0.0 and 54.10 µs on dev. These runs split the residual above, with 9,769 and 9,703 updates respectively. The finer timers perturb the totals. Their deltas help locate work but cannot add up exactly to the main comparison.

| Selected driver work | v1.0.0 µs | Dev µs | Change µs |
| --- | ---: | ---: | ---: |
| [Clip selection](../../src/Animation/ClipSelectionPass.cpp) outside its timed children | 5.94 | 5.51 | −0.43 |
| Pose pass outside its timed children | 2.81 | 3.01 | +0.20 |
| [Footstep event dispatch](../../src/Audio/FootstepAudioBridge.cpp) | 1.06 | 1.15 | +0.09 |
| Player body checks, surface, pack selection and bank transitions | 0.07 | 0.59 | +0.52 |
| Equipment polling including submission | — | 0.33 | +0.33 |
| Initial movement and weapon state checks | 0.38 | 0.58 | +0.20 |
| Root pose and translation warp | 0.48 | 0.64 | +0.16 |
| Hip bounce adjustment | — | 0.14 | +0.14 |

The player and pack block also rose from 0.06 to 0.62 µs at idle. It includes reading the base NPC, sex and morph weights on dev. The measurement combines those reads with [pack selection](../../src/Animation/BankLoader.cpp) and a different installed pack set. Further split those operations before attributing the change to a specific query or pack.

Footstep **dispatch** averaged 55.45 → 55.06 µs per event, with 186 → 202 events. It appeared in 26 of the 98 slowest updates at launch and 26 of 97 on dev. Neither build dispatched a step on a detail frame over 300 µs. This cost includes the native event path. The clear regression is in **detection**, where `54ec1e4` moved from sampled contact flags to checking the final boots.

### Slow updates

The slowest 97 player updates averaged 138.70 → 152.41 µs in the ordinary traces. The following dev costs are means within each group. The middle 10% is the 45th to 55th percentile by player time.

| Self time, µs | Middle 10% | Slowest 1% |
| --- | ---: | ---: |
| Driver residual | 14.41 | 58.85 |
| Ozz slot sampling | 4.03 | 11.89 |
| Foot lock IK | 4.33 | 11.74 |
| Graph reads | 4.96 | 10.82 |
| Terrain foot rays | 3.16 | 8.48 |

The 377 µs draw outlier spent 330.8 µs in the driver residual. In the separate dev detail capture the two updates over 300 µs instead concentrated in Ozz sampling (342.2 µs during draw) and terrain rays (337.9 µs during curves). Neither involved an equipment submission, footstep dispatch or matcher search. These elapsed-time spikes have no proven common cause. Use scheduler-aware CPU sampling to distinguish preemption from actual execution before optimizing a rare maximum.

### Recurring allocations

Each ordinary v1.0.0 run allocated once in the player hook at draw (2,072 bytes). Each dev run added **770 allocations of 304 bytes**, or 234,080 bytes over about 81 s. A separate 72-byte camera allocation occurred once in both builds. These are allocation counts from the DLL's hooks. They do not measure retained memory or all engine heaps.

The detailed dev trace recorded **771 submissions, 771 allocations, 234,384 bytes** in [PackEquipment::Submit](../../src/Animation/PackEquipment.cpp), including 57 submissions during idle. One post averaged 1.69 µs, p95 2.40 µs. The whole poll including posts averaged 0.33 µs per update. The separately measured weapon read averaged another 0.055 µs per update. Do not add submission again to the poll.

Since `7c43b35`, [the driver](../../src/Animation/LocomotionDriver.cpp) asks for weapon state even while holstered. The [cache](../../src/Animation/PackEquipment.h) schedules a read roughly every 100 ms. CommonLibSF's task queue creates a delegate for the captured ticket and type table. The launch build requested equipment only for packs that required it. If zero recurring allocations are a goal, try invalidation on equipment changes with a bounded refresh. Preserve correct first draw, conditional packs, queue ownership and stale-ticket handling. Retest weapon switches and reloads.

## Optimization order

1. **For steady cost**, split player and pack selection as above and count graph lookups by state. Check whether unchanged scalar results can be reused without delaying weapon, equipment, body editor or world transitions. Validate idle and drawn strafe first.
2. **For pose cost**, check whether the final boot transforms and sole heights can be shared with foot IK. A later hip or waist adjustment invalidates earlier transforms. Compare contact timing on stairs, landings, reversals and drawn movement before accepting any reuse.
3. **For allocation churn**, coalesce equipment reads as described above. At about 2.9 kB/s this is a small CPU opportunity. A private A/B should show the allocation removal and preserved weapon behavior.
4. **For hitches**, separate scheduler delay from native footstep dispatch and terrain work. The trace does not justify dropping footsteps, reducing matcher quality or suppressing terrain queries.

## Offline controls

Six separate runs per column used the standard bench and the same host. Values are medians of process means, in µs. The first three columns hold the 252 holstered and 314 combat clips fixed. The last column uses 252 and 316. The v1.2.0 column is a code checkpoint on original clips. The current bench includes the caller updates in `0f454dd` for speed-dependent arm clearance and final world-space boots.

| Workload | 1.0 original | 1.2 original | Dev original | Dev current |
| --- | ---: | ---: | ---: | ---: |
| Holstered run with search | 5.91 | 6.10 | 6.06 | 5.69 |
| Holstered run without search | 5.45 | 5.44 | 5.79 | 4.96 |
| Holstered 180° reversal | 12.16 | 13.01 | 13.06 | 12.55 |
| Combat strafe with search | 10.83 | 11.47 | 10.92 | 10.81 |
| Combat strafe without search | 3.82 | 3.99 | 4.14 | 3.67 |
| All features on | 7.79 | 8.02 | 8.02 | 7.61 |
| Holstered trajectory prediction stage | 1.378 | 1.571 | 1.464 | 1.471 |
| Holstered foot IK stage | 0.865 | 0.973 | 0.980 | 0.937 |
| Holstered footstep stage | 0.029 | 0.030 | 0.167 | 0.157 |
| Combat footstep stage | 0.029 | 0.030 | 0.155 | 0.157 |

With fixed clips, reversal cost rose 7.4% across the six pairs, with all six slower. The increase was already visible by v1.2.0. With current assets the difference was 3.2%, with only three of six slower. Both footstep stages were slower in all six comparisons with either set of assets. Their increase came after v1.2.0. The standalone detector changed inputs, so use the whole stage for comparison. All 108 per-frame benchmarks, the pipeline stages and feature ablations reported zero heap allocations. These tests omit engine graph queries, real terrain queries, asynchronous equipment posts and native audio dispatch.

### Loading and memory

- On the same clips, loose database load increased from 4.27 → 4.78 ms holstered and 5.30 → 5.88 ms combat. Tracked database storage increased by exactly 514,224 bytes (64,278 frames × 8 bytes). [Root velocity precomputation](../../src/Matching/MotionDatabase.h) in `67be9dd` accounts for that storage. It also builds a temporary path per eligible clip. Reusing scratch storage is a startup experiment.
- Two additional full runs per build measured seven warm loads each. Base pack load fell from 25.35 to 22.47 ms even though allocation count rose from 1,938 to 2,458 per load. Both loose caches together took 24.68 → 24.69 ms. Building from GLBs took 206.70 → 188.56 ms. These figures exclude the separate female pack.
- On disk the base pack shrank from 41.16 MB to 36.65 MB. Dev also loaded the 18.38 MB female pack for 55.04 MB total. Its log entry followed the combat bank by 16–17 ms in all four dev runs. That interval includes intervening loader work. Neither the archive sizes nor the allocation totals measure game working set.

## Method and evidence

- **Revisions** were `v1.0.0` (`cd6afbf`), `v1.2.0` (`07bd50e`, offline only) and dev (`3e87477`). The archived 1.0.0 Nexus build at `2a4c969` has the same source and assets as the tag. Its DLL and base pack matched release verification. Dev used a fresh release build, base pack and female pack. CommonLibSF was `befd1b3` and commonlib-shared was `42aa243`. Host CPU was a Ryzen 9 7950X, compiler MSVC 1951.
- **In game** used Starfield 1.16.244.0, the isolated Locomotion testing profile, the same fixture in cell 2876329, aligned full-body third person, Natural with Fast Sprint, and no OSF Animation or Settings. The harness verified module hashes, preset, packed banks and advancing actor samples. Each run started a new game process. The same input script warmed up with the compass, waited two seconds, then ran idle, compass, reversals, jump, curves, weapon draw and two combat strafes.
- **Private profiling** used each revision's optimized profiling target with packed loading, allocation hooks and no development telemetry. The private frame ring held 32,768 entries and exported every frame. The built-in stage percentiles use only the last 2,048 calls. Recompute player percentiles by linear interpolation across the complete frame sequence. Trace scoring grouped completed events by thread and nesting, subtracted direct children, checked containment and reconciled self totals to within 1 µs of the profiler. Traces had no wrapped or torn events. An additional pair split the driver into finer scopes for attribution only. Never compare those totals directly to standard timer runs.
- **Offline** used `osf-locomotion-perf-bench` in releasedbg at the default affinity, one process at a time without a game running. Use `--json=<path>` for the standard suite and `--full` for extra startup cases with a staged base pack. The working directory selects the asset set. The exploratory screen for increases used >5%, >0.05 µs and at least five of six slower observations by repetition index. It tests consistency only. For example, the dev reversal on current clips ranged from 12.05 to 19.17 µs across processes.
- **Limits** include one host, one standalone movement course, one pair per mode and an approximately 120 Hz cadence. Timer overhead, scheduling and actual pose inputs can affect microsecond measurements. Crowds, first person, additional packs, Animation handoffs, different hardware, the normal development install and GPU frame presentation were outside this comparison.

Local evidence is under `build/pf24/` on the profiling PC. Open `report.html` to compare phases, stage costs, the slowest 1% and all 170 offline rows. Each successful run in `live/artifacts/game-tests/` includes the actual DLL and pack identities in `result.json`, plus phase indices and recorded actor samples. The raw timing and trace exports exist only for instrumented captures. The analysis excludes an interrupted baseline detail attempt (`184712-571`) where the input guard detected an outside modifier. Only runs with passing assertions and confirmed temporary cleanup enter the comparison.

In `offline.csv`, A, C, X and B correspond to the four columns of the offline table in that order. Runs 1–6 are standard and 7–8 contribute only the extra full-load cases. Index labels identify the actual code and assets because the private source archives have no Git history. To regenerate the local report from the preserved files, run these commands at the repository root.

```powershell
python build/pf24/score_live.py
python build/pf24/score_trace.py
python build/pf24/score_offline.py
python build/pf24/make_report.py
```

The raw data, private source copies, scoring scripts and local HTML live in the ignored build directory. The tables above retain the comparison in Git.
