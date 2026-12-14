# OSF Locomotion Profiling Guide

OSF Locomotion has a **four-layer, zero-release-overhead profiling stack** designed for systematic optimization spikes with reproducible A/B comparisons:

1. **Offline Real-Asset Bench** (`Run-AuditBench.ps1` / `xmake bench`) — 10 suites on real holstered/combat `.mmdb`/`.glb`/`.mmlp`/`.mmao` assets with QPC + RDTSC, **per-op & per-stage heap allocation tracking**, **runtime memory footprint accounting**, **Feature Toggle Ablation Matrix**, inline A/B diff, and interactive HTML dashboards.
2. **Clean Release-Speed In-Game Profiling Override** (`Build-ProfilingOverride.ps1` + `Invoke-Profiler.ps1`) — compiles with `OSF_LOCOMOTION_DEV_TELEMETRY=0`, `OSF_LOCOMOTION_PROFILING=1`, `OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=1` into its own MO2 override mod (`OSF Locomotion Profiling`). Zero CSV / `[PoseDiag]` noise, exact release hot paths, **inclusive + exclusive (self) time**, **per-stage heap allocations**, **32-bucket full-session histograms + 2048-sample exact rings**, **top-16 spike log**, **per-thread worker breakdown**, and **Perfetto `.trace.json` timelines**.
3. **Day-to-Day Dev Capture (`F7`)** — Dev builds (`xmake dev`) automatically capture `perf_<timestamp>.json` alongside `locomotion_<timestamp>.csv` (and `F8` markers drop timeline annotations too).
4. **Whole-Game CPU Sampling (`Capture-Cpu.ps1`)** — Windows Performance Recorder (WPR/WPA) ETW sampling with local `OSF Locomotion.pdb` resolution to inspect Havok, Starfield worker threads, and cache misses together.

> **Release Safety Guarantee:** `xmake release` compiles with `OSF_LOCOMOTION_DEV_TELEMETRY=0`, `OSF_LOCOMOTION_PROFILING=0`, and `OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS=0` (zero instructions) and **aborts packaging** if the `OSFLocomotionProfilingBuild` marker is ever present in the release DLL.

---

## 1. Offline Benchmarks & A/B Comparison

Always make sure xmake is configured in `releasedbg` (`xmake f -m releasedbg`) before benchmarking.

Save a named baseline before an optimization spike:
```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -SaveBaseline before -OpenHtml
```

Fast targeted loop while iterating on a hot path:
```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -Quick -Suite matching,pipeline_e2e -Compare before
```

Full A/B comparison after your optimization (opens interactive dark-mode diff dashboard):
```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -Compare before -OpenHtml
```

Include the full 466-GLB cold/warm startup load benchmarks or enforce a CI regression gate:
```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -Full -Compare before -FailOnRegression -OpenHtml
```

Filter only allocating paths:
```powershell
pwsh tools/profiling/Run-AuditBench.ps1 -OnlyAllocating
```

Named offline baselines live in `build/profiles/baselines/<name>.json`; timestamped runs + HTML dashboards live in `build/profiles/<timestamp>/`.

---

## 2. Clean Release-Speed In-Game Profiling + Perfetto Timelines

With Starfield closed, build and deploy the dedicated MO2 override mod (**OSF Locomotion Profiling**):
```powershell
pwsh tools/profiling/Build-ProfilingOverride.ps1
```

Enable **OSF Locomotion Profiling** at a higher priority than **OSF Locomotion** in MO2 and launch Starfield.

### Capture a live scenario (with Perfetto timeline trace):
```powershell
pwsh tools/profiling/Invoke-Profiler.ps1 -Command start -Mode trace -Label new-atlantis -Focus
```

Optional: drop a timeline marker mid-scenario (or press `F8` in dev builds):
```powershell
pwsh tools/profiling/Invoke-Profiler.ps1 -Command mark -Label sprint-180-turn
```

Stop, write stats + `.trace.json` asynchronously (zero game hitch), save as a named live baseline, and open the HTML dashboard:
```powershell
pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Label new-atlantis -Stop -Show -OpenHtml -SaveBaseline live-before
```

After your optimization spike, record the same scenario and A/B diff live in-game numbers:
```powershell
pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Label new-atlantis -Stop -Show -Compare live-before -OpenHtml
```

Open any `perf_*_<label>.trace.json` file at **[ui.perfetto.dev](https://ui.perfetto.dev)** to inspect:
- Exact OS worker threads executing `Hook_ModelNode_PlayerTotal` and nested `Driver_*` flamegraphs
- `PlayerFrame_us` counter track (`plugin_us` vs `orig_compose_us`) aligned directly above frame spikes
- Instant timeline markers (`mark` commands, `F8`, and `world-reset:*` load boundaries)

Disable **OSF Locomotion Profiling** in MO2 when you finish profiling.

### Inspecting / Diffing Saved Live Captures Anytime
```powershell
# Inspect newest live capture (searches profiles/ then F7 logs folder)
pwsh tools/profiling/Show-ProfileStats.ps1 -OpenHtml

# Compare two live captures (by named baseline or explicit file path)
pwsh tools/profiling/Show-ProfileStats.ps1 -Compare live-before -OpenHtml
python tools/analyze_perf_bench.py diff before_perf.json after_perf.json --html=build/profiles/live_diff.html
```

---

## 3. Whole-Game CPU Sampling (WPR / WPA)

To see OSF Locomotion alongside Starfield's engine, Havok raycasts, and thread scheduling in an elevated PowerShell window:
```powershell
pwsh tools/profiling/Capture-Cpu.ps1 -Label new-atlantis-crowd
```
This captures a compressed `.etl` under `build/profiles/etw/` and opens Windows Performance Analyzer with `_NT_SYMBOL_PATH` pointing at `build/profiling/bin`, `build/windows/x64/releasedbg`, and `build/release/symbols`.

---

## 4. What to Watch When Optimizing

- **Frame Budget:** Target **< 300 µs/frame** (0.30 ms) mean & p95 for player locomotion.
- **Heap Allocations (`Alloc/op` & `SelfAlloc/fr`):** Every per-frame hot path should be **0.00 allocs/frame** — any non-zero value is automatically flagged as `HOT_ALLOC` in the Findings panel.
- **Exclusive (Self) Time (`Self/Fr`):** Large self-time in `Hook_ModelNode_PlayerTotal` or `Compose_DriverUpdate` reveals uninstrumented overhead between sub-stages (`UNINSTRUMENTED_GAP`).
- **Havok Raycasts (`driver_ray`):** `Driver_TerrainFootRays` + `Driver_AirborneGroundRay` often dominate live time in dense geometry; tracked separately from pure math/animation.
- **Non-Player Reject (`Hook_ModelNode_NonPlayerReject`):** Fired 500–2,000+ times/frame across Starfield worker threads in cities — keep per-call latency in low tens of nanoseconds.
- **Memory & Startup (`Boot Load` / `Memory`)** tracks warm cache load times alongside runtime `ozz` + `AoSoA` bytes and process working set. To benchmark the release pack, run `xmake release --no-zip` and then `xmake bench --suite=startup --include-startup --no-pin`. When the staged pack exists, the three `AllAssets` cases compare both banks, database indexing and additive binding together. GLB compiles from source without a cache write. The cache case requires two hits. The pack case includes mapping and checksum verification. These are repeated offline loads with a warm OS file cache, independent of game startup or frame rate.
