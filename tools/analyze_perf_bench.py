#!/usr/bin/env python3
"""OSF Locomotion Performance Profiling Analyzer — Report, Offline/In-Game A/B Diff,
Automated Findings, Markdown Audit & Self-Contained Interactive HTML Dashboard.

Usage:
  python tools/analyze_perf_bench.py report   <bench_or_perf.json> [--top=20] [--only-allocating] [--html=out.html]
  python tools/analyze_perf_bench.py diff     <before.json> <after.json> [--threshold=5.0] [--only-changed] [--fail-on-regression] [--html=diff.html]
  python tools/analyze_perf_bench.py ingame   <perf.json|dir> [--budget-us=300] [--compare=before.json] [--only-allocating] [--html=out.html]
  python tools/analyze_perf_bench.py markdown <bench_or_perf.json> [--baseline=before.json] [--out=report.md]
  python tools/analyze_perf_bench.py html     <bench_or_perf.json|dir> [--baseline=before.json] [--out=dashboard.html] [--budget-us=300]
"""

from __future__ import annotations

import argparse
import html as html_lib
import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any


NOISE_FLOOR_US = 0.05
NOISE_FLOOR_ALLOCS = 0.05


def resolve_input(path_str: str) -> Path:
    p = Path(path_str)
    if p.is_dir():
        candidates = [
            c for c in p.glob("perf_*.json")
            if not c.name.endswith(".trace.json")
        ]
        if not candidates:
            candidates = [
                c for c in p.glob("*.json")
                if not c.name.endswith(".trace.json")
                and c.name not in ("status.json", "command.json")
            ]
        if not candidates:
            raise FileNotFoundError(f"No profile JSON files found in {p}")
        candidates.sort(key=lambda c: c.stat().st_mtime, reverse=True)
        return candidates[0]
    if not p.is_file():
        raise FileNotFoundError(f"Profile JSON not found: {p}")
    return p


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8-sig") as f:
        return json.load(f)


def detect_kind(data: dict[str, Any]) -> str:
    kind = data.get("kind", "")
    if kind in ("offline_perf_bench", "ingame_runtime_profile"):
        return kind
    if "benchmarks" in data:
        return "offline_perf_bench"
    if "stages" in data and "player_frames" in data:
        return "ingame_runtime_profile"
    raise ValueError("Unrecognized OSF Locomotion profile JSON schema")


def bar(pct: float, width: int = 20) -> str:
    filled = max(0, min(width, int(round((pct / 100.0) * width))))
    return "#" * filled + "." * (width - filled)


def fmt_us(val: float) -> str:
    if abs(val) >= 10000.0:
        return f"{val / 1000.0:8.2f}ms"
    return f"{val:8.3f}us"


def fmt_bytes(b: float) -> str:
    if b >= 1024 * 1024:
        return f"{b / (1024.0 * 1024.0):.2f} MB"
    if b >= 1024:
        return f"{b / 1024.0:.1f} KB"
    return f"{b:.0f} B"


def classify_delta(
    before_us: float,
    after_us: float,
    before_allocs: float,
    after_allocs: float,
    threshold_pct: float,
) -> tuple[float, float, float, float, str]:
    delta_us = after_us - before_us
    pct = ((delta_us / before_us) * 100.0) if before_us > 1e-9 else (0.0 if abs(delta_us) <= 1e-9 else 100.0)
    speedup = (before_us / after_us) if after_us > 1e-9 else 1.0
    delta_allocs = after_allocs - before_allocs
    meaningful = abs(delta_us) >= NOISE_FLOOR_US or abs(delta_allocs) >= NOISE_FLOOR_ALLOCS
    if meaningful and (pct <= -threshold_pct or delta_allocs <= -0.5):
        status = "FASTER"
    elif meaningful and (pct >= threshold_pct or delta_allocs >= 0.5):
        status = "SLOWER"
    else:
        status = "~same"
    return delta_us, pct, speedup, delta_allocs, status


# =============================================================================
# Automated Findings Engine
# =============================================================================

def build_offline_findings(data: dict[str, Any], budget_us: float) -> list[dict[str, str]]:
    findings: list[dict[str, str]] = []
    benches = data.get("benchmarks", [])
    per_frame = [b for b in benches if not b.get("is_startup", False)]

    alloc_hooks = bool(data.get("metadata", {}).get("alloc_hooks", False))
    hot_allocs = [b for b in per_frame if float(b.get("allocs_per_op", 0.0)) > 0.01]
    if hot_allocs:
        hot_allocs.sort(key=lambda x: float(x.get("allocs_per_op", 0.0)), reverse=True)
        for b in hot_allocs[:8]:
            findings.append({
                "severity": "warn",
                "tag": "HOT_ALLOC",
                "target": b["id"],
                "detail": f"{b.get('allocs_per_op', 0.0):.2f} allocs/op ({b.get('alloc_bytes_per_op', 0.0):.0f} B/op) on per-frame path",
            })
    elif alloc_hooks and per_frame:
        findings.append({
            "severity": "ok",
            "tag": "ALLOC_CLEAN",
            "target": "Per-Frame Benchmarks",
            "detail": f"0 heap allocations across all {len(per_frame)} per-frame benchmarks.",
        })

    # E2E budget check
    for b in per_frame:
        if b.get("suite") == "pipeline_e2e":
            p95 = float(b.get("p95_us", 0.0))
            p50 = float(b.get("p50_us", 0.0))
            if p50 > budget_us:
                findings.append({
                    "severity": "critical",
                    "tag": "OVER_BUDGET",
                    "target": b["id"],
                    "detail": f"p50 {p50:.2f} us exceeds {budget_us:.0f} us frame budget ({p50 / budget_us * 100.0:.1f}%)",
                })
            elif p95 > budget_us:
                findings.append({
                    "severity": "warn",
                    "tag": "OVER_BUDGET_P95",
                    "target": b["id"],
                    "detail": f"p95 {p95:.2f} us exceeds {budget_us:.0f} us frame budget (p50={p50:.2f} us)",
                })

    # Tail spikes
    for b in per_frame:
        p50 = float(b.get("p50_us", 0.0))
        p99 = float(b.get("p99_us", 0.0))
        if p50 >= 2.0 and p99 >= 25.0 and (p99 / p50) >= 3.0:
            findings.append({
                "severity": "info",
                "tag": "TAIL_SPIKE",
                "target": b["id"],
                "detail": f"p99/p50 jitter ratio {p99 / p50:.1f}x (p50={p50:.2f} us, p99={p99:.2f} us, max={b.get('max_us', 0.0):.2f} us)",
            })

    # Stage allocations
    for st in data.get("pipeline_stages", []):
        af = float(st.get("allocs_per_frame", 0.0))
        if af > 0.01:
            findings.append({
                "severity": "warn",
                "tag": "STAGE_ALLOC",
                "target": f"{st['workload']}::{st['stage']}",
                "detail": f"{af:.2f} allocs/frame ({st.get('alloc_bytes_per_frame', 0.0):.0f} B/frame)",
            })

    return findings


def build_ingame_findings(data: dict[str, Any], budget_us: float) -> list[dict[str, str]]:
    findings: list[dict[str, str]] = []
    mean_us = float(data.get("player_mean_total_us", 0.0))
    p95_us = float(data.get("player_p95_total_us", 0.0))
    p99_us = float(data.get("player_p99_total_us", 0.0))
    frames = max(1, int(data.get("player_frames", 0)))
    fstats = data.get("frame_stats", {})
    meta = data.get("metadata", {})
    stages = data.get("stages", [])
    trace_meta = data.get("trace_meta", {})

    if mean_us > budget_us:
        findings.append({
            "severity": "critical",
            "tag": "OVER_BUDGET",
            "target": "Hook_ModelNode_PlayerTotal",
            "detail": f"Mean plugin frame time {mean_us:.2f} us exceeds {budget_us:.0f} us budget ({mean_us / budget_us * 100.0:.1f}%)",
        })
    elif p95_us > budget_us:
        findings.append({
            "severity": "warn",
            "tag": "OVER_BUDGET_P95",
            "target": "Hook_ModelNode_PlayerTotal",
            "detail": f"p95 {p95_us:.2f} us exceeds {budget_us:.0f} us budget (mean={mean_us:.2f} us, p99={p99_us:.2f} us)",
        })

    spikes_1ms = int(fstats.get("spikes_over_1000us", 0))
    if spikes_1ms > 0:
        findings.append({
            "severity": "warn",
            "tag": "SPIKE_1MS",
            "target": "Player Frames",
            "detail": f"{spikes_1ms} player frame(s) exceeded 1.0 ms (max={fstats.get('player_max_us', 0.0):.1f} us)",
        })

    if meta.get("alloc_hooks"):
        hot_alloc_stages = [
            st for st in stages
            if st.get("group") not in ("dev_overhead", "engine", "bus_ext")
            and float(st.get("self_allocs_per_frame", 0.0)) > 0.01
        ]
        if hot_alloc_stages:
            hot_alloc_stages.sort(key=lambda x: float(x.get("self_allocs_per_frame", 0.0)), reverse=True)
            for st in hot_alloc_stages[:8]:
                findings.append({
                    "severity": "warn",
                    "tag": "HOT_ALLOC",
                    "target": st["name"],
                    "detail": f"{st.get('self_allocs_per_frame', 0.0):.2f} self allocs/frame ({st.get('self_alloc_bytes_per_frame', 0.0):.0f} B/frame)",
                })
        else:
            findings.append({
                "severity": "ok",
                "tag": "ALLOC_CLEAN",
                "target": "In-Game Player Hot Path",
                "detail": "0 self heap allocations/frame across all instrumented runtime stages.",
            })

    # Uninstrumented gap inside parent scopes
    for parent_name in ("Hook_ModelNode_PlayerTotal", "Compose_DriverUpdate"):
        for st in stages:
            if st["name"] == parent_name and "self_mean_per_frame_us" in st:
                self_us = float(st["self_mean_per_frame_us"])
                self_pct = float(st.get("self_pct_of_player_total", 0.0))
                if self_us >= 15.0 and self_pct >= 15.0:
                    findings.append({
                        "severity": "info",
                        "tag": "UNINSTRUMENTED_GAP",
                        "target": parent_name,
                        "detail": f"Exclusive self time is {self_us:.2f} us/frame ({self_pct:.1f}% of player total) — consider sub-scoping inside {parent_name}",
                    })

    # Havok raycast dominance
    ray_us = sum(float(st.get("mean_per_frame_us", 0.0)) for st in stages if st.get("group") == "driver_ray")
    if mean_us > 1.0 and ray_us / mean_us >= 0.25:
        findings.append({
            "severity": "info",
            "tag": "RAYCAST_DOMINANT",
            "target": "Havok Raycasts",
            "detail": f"Havok terrain + airborne rays account for {ray_us:.2f} us/frame ({ray_us / mean_us * 100.0:.1f}% of player plugin time)",
        })

    # Non-player reject cost
    for st in stages:
        if st["name"] == "Hook_ModelNode_NonPlayerReject":
            cum_us = float(st.get("mean_per_frame_us", 0.0))
            ns_call = float(st.get("mean_per_call_us", 0.0)) * 1000.0
            calls_fr = float(st.get("calls", 0)) / frames
            if cum_us >= 25.0 or ns_call >= 100.0:
                findings.append({
                    "severity": "warn",
                    "tag": "NPC_REJECT_OVERHEAD",
                    "target": "Hook_ModelNode_NonPlayerReject",
                    "detail": f"{calls_fr:.1f} calls/player-frame at {ns_call:.1f} ns/call ({cum_us:.2f} us cumulative/frame)",
                })

    if trace_meta.get("ring_wrapped"):
        findings.append({
            "severity": "info",
            "tag": "TRACE_WRAPPED",
            "target": "Perfetto Trace Ring",
            "detail": f"Trace ring wrapped ({trace_meta.get('total_events', 0)} events > {trace_meta.get('ring_capacity', 0)} capacity); pass -RingEvents or dump sooner.",
        })
    if int(trace_meta.get("torn_events", 0)) > 0:
        findings.append({
            "severity": "info",
            "tag": "TRACE_TORN",
            "target": "Perfetto Trace Ring",
            "detail": f"{trace_meta['torn_events']} trace event(s) skipped due to concurrent wrap during snapshot.",
        })

    return findings


# =============================================================================
# Console Reports
# =============================================================================

def print_findings(findings: list[dict[str, str]]) -> None:
    if not findings:
        return
    print("\n--- Automated Audit Findings ---")
    for f in findings:
        sev = f["severity"].upper()
        print(f"  [{sev:8s}] {f['tag']:18s} | {f['target']}: {f['detail']}")


def cmd_report_offline(data: dict[str, Any], source: Path, args: argparse.Namespace) -> int:
    meta = data.get("metadata", {})
    budget_us = float(getattr(args, "budget_us", 0.0) or data.get("budget_us", 300.0))
    benches = data.get("benchmarks", [])
    stages = data.get("pipeline_stages", [])
    ablation = data.get("ablation", [])
    suite_filter = getattr(args, "suite", "") or ""
    only_alloc = bool(getattr(args, "only_allocating", False))

    if suite_filter:
        wanted = {s.strip().lower() for s in suite_filter.split(",") if s.strip()}
        benches = [b for b in benches if str(b.get("suite", "")).lower() in wanted]
    if only_alloc:
        benches = [b for b in benches if float(b.get("allocs_per_op", 0.0)) > 0.005]

    print("=" * 116)
    print(f"  OSF LOCOMOTION PERFORMANCE AUDIT REPORT  ({source.name})")
    print("=" * 116)
    git_tag = meta.get("git_commit", "")
    if git_tag:
        git_tag += " (dirty)" if meta.get("git_dirty") else ""
    label = meta.get("label", "")
    print(f"  CPU      : {meta.get('cpu_brand', '?')} (QPC {meta.get('qpc_freq_mhz', 0):.2f} MHz)")
    print(
        f"  Build    : {meta.get('build_config', '?')} | {meta.get('compiler', '?')}"
        + (f" | Git {git_tag}" if git_tag else "")
        + (f" | Label: {label}" if label else "")
    )
    print(
        f"  Assets   : Holstered {meta.get('holstered_clips', 0)}c/{meta.get('holstered_frames', 0)}f | "
        f"Combat {meta.get('combat_clips', 0)}c/{meta.get('combat_frames', 0)}f | "
        f"Rig {meta.get('skeleton_joints', 0)} joints ({meta.get('driven_bones', 0)} driven)"
    )
    mem = meta.get("memory", {})
    if mem:
        h_idx = float(mem.get("holstered_mmdb_bytes", 0)) + float(mem.get("holstered_soa_index_bytes", 0))
        c_idx = float(mem.get("combat_mmdb_bytes", 0)) + float(mem.get("combat_soa_index_bytes", 0))
        print(
            f"  Memory   : Holstered {fmt_bytes(h_idx)} mmdb+idx + {fmt_bytes(float(mem.get('holstered_ozz_bytes', 0)))} ozz | "
            f"Combat {fmt_bytes(c_idx)} mmdb+idx + {fmt_bytes(float(mem.get('combat_ozz_bytes', 0)))} ozz | "
            f"RSS {mem.get('working_set_mb', 0.0):.1f} MB"
        )
    print(f"  Budget   : {budget_us:.0f} us/frame ({budget_us / 1000.0:.2f} ms) | AllocHooks={'ON' if meta.get('alloc_hooks') else 'OFF'}")

    per_frame = [b for b in benches if not b.get("is_startup", False)]
    startup = [b for b in benches if b.get("is_startup", False)]

    if startup:
        print("\n--- Startup / Asset Loading ---")
        print(f"  {'Benchmark':44s} {'p50':>10s} {'p95':>10s} {'max':>10s} {'Alloc/op':>10s}  {'Notes'}")
        print("  " + "-" * 108)
        for b in sorted(startup, key=lambda x: x["p50_us"], reverse=True):
            print(
                f"  {b['name']:44s} {fmt_us(b['p50_us'])} {fmt_us(b['p95_us'])} {fmt_us(b['max_us'])} "
                f"{float(b.get('allocs_per_op', 0.0)):10.1f}  {b.get('detail', '')}"
            )

    if per_frame:
        top_n = min(int(getattr(args, "top", 20)), len(per_frame))
        print(f"\n--- Top {top_n} Per-Frame Hotspots (by p50) ---")
        print(f"  {'#':>2s}  {'Suite / Benchmark':44s} {'p50':>10s} {'p95':>10s} {'p99':>10s} {'Alloc/op':>9s} {'Bdg%':>7s}  {'Budget Bar'}")
        print("  " + "-" * 112)
        for idx, b in enumerate(sorted(per_frame, key=lambda x: x["p50_us"], reverse=True)[:top_n], 1):
            pct = (b["p50_us"] / budget_us) * 100.0 if budget_us > 0 else 0.0
            alloc_str = f"{float(b.get('allocs_per_op', 0.0)):9.2f}" if float(b.get("allocs_per_op", 0.0)) > 0.005 else "        0"
            print(
                f"  {idx:2d}  {b['id']:44s} {fmt_us(b['p50_us'])} {fmt_us(b['p95_us'])} {fmt_us(b['p99_us'])} "
                f"{alloc_str} {pct:6.1f}%  [{bar(pct)}]"
            )

    if stages and not only_alloc:
        by_wl: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for s in stages:
            by_wl[s["workload"]].append(s)
        for wl, rows in by_wl.items():
            total_mean = sum(r["mean_per_frame_us"] for r in rows)
            total_allocs = sum(float(r.get("allocs_per_frame", 0.0)) for r in rows)
            pct_budget = (total_mean / budget_us) * 100.0 if budget_us > 0 else 0.0
            print(
                f"\n--- E2E Stage Breakdown: {wl} (total = {total_mean:.2f} us/frame = {pct_budget:.1f}% of budget, "
                f"{total_allocs:.2f} allocs/frame) ---"
            )
            print(f"  {'Stage':28s} {'Calls':>6s} {'Mean/Fr':>10s} {'Mean/Call':>10s} {'p99/Call':>10s} {'Alloc/Fr':>9s} {'Share%':>7s}  {'Bar'}")
            print("  " + "-" * 108)
            for r in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
                print(
                    f"  {r['stage']:28s} {r['calls']:6d} {fmt_us(r['mean_per_frame_us'])} "
                    f"{fmt_us(r['mean_per_call_us'])} {fmt_us(r['p99_call_us'])} {float(r.get('allocs_per_frame', 0.0)):9.2f} "
                    f"{r['pct_of_total']:6.1f}%  [{bar(r['pct_of_total'])}]"
                )

    if ablation and not only_alloc:
        base = ablation[0]
        print(
            f"\n--- Feature Toggle Ablation (BASELINE = {base['mean_frame_us']:.2f} us mean / "
            f"{base['p95_frame_us']:.2f} us p95 / {base['p99_frame_us']:.2f} us p99) ---"
        )
        print(f"  {'Feature':32s} {'Without':>10s} {'Cost (us)':>11s} {'Share%':>8s}  {'Bar'}")
        print("  " + "-" * 92)
        for a in ablation[1:]:
            print(
                f"  {a['feature']:32s} {fmt_us(a['mean_frame_us'])} {a['delta_us']:+10.3f}us "
                f"{a['delta_pct']:+7.1f}%  [{bar(max(0.0, a['delta_pct']))}]"
            )

    findings = build_offline_findings(data, budget_us)
    print_findings(findings)

    html_out = getattr(args, "html", "")
    if html_out:
        write_html_dashboard(data, source, Path(html_out), budget_us=budget_us)
    return 0


def cmd_ingame(args: argparse.Namespace) -> int:
    source = resolve_input(args.json_path)
    data = load_json(source)
    budget_us = float(args.budget_us)

    if getattr(args, "compare", ""):
        base_path = resolve_input(args.compare)
        base_data = load_json(base_path)
        return run_diff_ingame(
            base_data, base_path, data, source,
            threshold=float(getattr(args, "threshold", 5.0)),
            only_changed=bool(getattr(args, "only_changed", False)),
            fail_on_regression=bool(getattr(args, "fail_on_regression", False)),
            budget_us=budget_us,
            html_out=getattr(args, "html", ""),
        )

    frames = int(data.get("player_frames", 0))
    mean_us = float(data.get("player_mean_total_us", 0.0))
    p95_us = float(data.get("player_p95_total_us", 0.0))
    p99_us = float(data.get("player_p99_total_us", 0.0))
    orig_us = float(data.get("orig_compose_mean_us", 0.0))
    boot = data.get("boot_ms", {})
    stages = data.get("stages", [])
    meta = data.get("metadata", {})
    fstats = data.get("frame_stats", {})
    threads = data.get("threads", [])
    worst_frames = data.get("worst_frames", [])
    only_alloc = bool(getattr(args, "only_allocating", False))

    print("=" * 124)
    print(f"  OSF LOCOMOTION IN-GAME RUNTIME PROFILE  ({source.name})")
    print("=" * 124)
    if meta:
        print(
            f"  Meta         : label={meta.get('label', '?')} | mode={meta.get('mode', '?')} | "
            f"devTelemetry={'ON' if meta.get('dev_telemetry') else 'OFF'} | "
            f"allocHooks={'ON' if meta.get('alloc_hooks') else 'OFF'} | "
            f"RSS={meta.get('working_set_mb', 0.0):.1f} MB (Peak {meta.get('peak_working_set_mb', 0.0):.1f} MB)"
        )
    print(
        f"  Session      : {data.get('session_duration_sec', 0):.2f}s | Player Frames: {frames}"
        + (
            f" | Wall FPS: {fstats.get('wall_fps_mean', 0.0):.1f} (p50 {fstats.get('wall_p50_ms', 0.0):.2f}ms, p95 {fstats.get('wall_p95_ms', 0.0):.2f}ms)"
            if fstats.get("wall_frames", 0) > 0 else ""
        )
    )
    print(
        f"  Plugin Total : mean {mean_us:.2f} us ({mean_us / budget_us * 100.0:.1f}% of {budget_us:.0f} us budget) | "
        f"p50 {fstats.get('player_p50_us', 0.0):.2f} us | p95 {p95_us:.2f} us | p99 {p99_us:.2f} us | "
        f"max {fstats.get('player_max_us', 0.0):.2f} us"
    )
    if fstats:
        print(
            f"  Spikes/Alloc : >300us={fstats.get('spikes_over_300us', 0)} | >500us={fstats.get('spikes_over_500us', 0)} | "
            f">1ms={fstats.get('spikes_over_1000us', 0)} | "
            f"Allocs/fr={fstats.get('total_allocs_per_frame', 0.0):.2f} ({fstats.get('total_alloc_bytes_per_frame', 0.0):.0f} B/fr)"
        )
    print(f"  Starfield    : Original BGSModelNode::Update compose mean = {orig_us:.2f} us")
    if boot:
        boot_str = " | ".join(f"{k}={v:.1f}ms" for k, v in boot.items() if v > 0)
        if boot_str:
            print(f"  Boot Load    : {boot_str} (total={sum(float(v) for v in boot.values()):.1f}ms)")

    filtered_stages = stages
    if only_alloc:
        filtered_stages = [st for st in stages if float(st.get("self_allocs_per_frame", st.get("allocs_per_frame", 0.0))) > 0.005]

    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for st in filtered_stages:
        groups[st.get("group", "other")].append(st)

    for grp in ("hook", "compose", "bus_ext", "driver_ray", "driver", "dev_overhead", "engine"):
        rows = groups.get(grp, [])
        if not rows:
            continue
        print(f"\n--- Group: {grp} ---")
        print(
            f"  {'Stage':32s} {'Calls':>8s} {'Inc/Fr':>10s} {'Self/Fr':>10s} {'p50':>10s} {'p95':>10s} {'p99':>10s} {'Max':>10s} {'Alloc/Fr':>8s} {'%Tot':>6s}"
        )
        print("  " + "-" * 120)
        for st in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
            self_fr = float(st.get("self_mean_per_frame_us", st["mean_per_frame_us"]))
            alloc_fr = float(st.get("self_allocs_per_frame", 0.0))
            print(
                f"  {st['name']:32s} {st['calls']:8d} {fmt_us(st['mean_per_frame_us'])} "
                f"{fmt_us(self_fr)} {fmt_us(st['p50_us'])} {fmt_us(st['p95_us'])} "
                f"{fmt_us(st['p99_us'])} {fmt_us(st['max_us'])} {alloc_fr:8.2f} {st['pct_of_player_total']:5.1f}%"
            )

    if threads and not only_alloc:
        print("\n--- Per-Thread Activity ---")
        print(f"  {'OS TID':>8s}  {'Name':26s} {'Calls':>10s} {'PlayerFr':>10s} {'Root/Fr':>10s} {'Root Total':>12s}")
        print("  " + "-" * 82)
        for t in threads[:12]:
            print(
                f"  {t['os_tid']:8d}  {t['name']:26s} {t['calls']:10d} {t['player_frames']:10d} "
                f"{fmt_us(t['mean_per_player_frame_us'])} {t['root_total_us'] / 1000.0:10.2f}ms"
            )

    if worst_frames and not only_alloc:
        print("\n--- Top Worst Player Spike Frames ---")
        print(f"  {'Frame#':>8s} {'Offset':>9s} {'Plugin':>11s} {'OrigCompose':>12s} {'Allocs':>8s} {'Bytes':>10s} {'TID':>8s}")
        print("  " + "-" * 74)
        for wf in worst_frames[:10]:
            print(
                f"  {wf['frame']:8d} {wf['offset_sec']:8.2f}s {fmt_us(wf['plugin_us']):>11s} "
                f"{fmt_us(wf['orig_compose_us']):>12s} {wf.get('allocs', 0):8d} {wf.get('alloc_bytes', 0):10d} {wf.get('os_tid', 0):8d}"
            )

    ray_rows = groups.get("driver_ray", [])
    if ray_rows:
        ray_sum = sum(r["mean_per_frame_us"] for r in ray_rows)
        print(f"\n  [Insight] Total Havok Raycasts (Foot + Airborne): {ray_sum:.2f} us/frame")
    npc_rows = [r for r in stages if r["name"] == "Hook_ModelNode_NonPlayerReject"]
    if npc_rows:
        npc = npc_rows[0]
        calls_per_fr = npc["calls"] / max(1, frames)
        print(
            f"  [Insight] Non-Player NPC Reject: {calls_per_fr:.1f} calls/player-frame "
            f"({npc['mean_per_call_us'] * 1000.0:.1f} ns/call, {npc['mean_per_frame_us']:.2f} us/frame cumulative across worker threads)"
        )

    findings = build_ingame_findings(data, budget_us)
    print_findings(findings)

    html_out = getattr(args, "html", "")
    if html_out:
        write_html_dashboard(data, source, Path(html_out), budget_us=budget_us)
    return 0


def cmd_report(args: argparse.Namespace) -> int:
    source = resolve_input(args.json_path)
    data = load_json(source)
    kind = detect_kind(data)
    if kind == "ingame_runtime_profile":
        args.budget_us = float(getattr(args, "budget_us", 300.0) or 300.0)
        args.compare = ""
        return cmd_ingame(args)
    return cmd_report_offline(data, source, args)


# =============================================================================
# Unified A/B Diff (Offline vs Offline AND In-Game vs In-Game)
# =============================================================================

def run_diff_offline(
    before: dict[str, Any],
    before_path: Path,
    after: dict[str, Any],
    after_path: Path,
    threshold: float,
    only_changed: bool,
    fail_on_regression: bool,
    html_out: str,
) -> int:
    b_map = {x["id"]: x for x in before.get("benchmarks", [])}
    a_map = {x["id"]: x for x in after.get("benchmarks", [])}
    common = [k for k in a_map.keys() if k in b_map]

    print("=" * 124)
    print(f"  OFFLINE PERF BENCH A/B DIFF: {before_path.name}  -->  {after_path.name}  (threshold = +/-{threshold:.1f}%)")
    print("=" * 124)
    print(
        f"  {'Benchmark':44s} {'Before p50':>11s} {'After p50':>11s} {'Delta':>11s} {'Delta%':>8s} {'Speedup':>8s} {'Alloc d':>9s}  {'Status'}"
    )
    print("  " + "-" * 120)

    wins = []
    regs = []
    same = 0
    for k in common:
        b = b_map[k]
        a = a_map[k]
        bp = float(b["p50_us"])
        ap = float(a["p50_us"])
        ba = float(b.get("allocs_per_op", 0.0))
        aa = float(a.get("allocs_per_op", 0.0))
        if bp <= 1e-9 and ap <= 1e-9:
            continue
        delta, pct, speedup, d_alloc, status = classify_delta(bp, ap, ba, aa, threshold)
        if status == "FASTER":
            wins.append((pct, k, bp, ap, delta, speedup, d_alloc))
        elif status == "SLOWER":
            regs.append((pct, k, bp, ap, delta, speedup, d_alloc))
        else:
            same += 1

        if only_changed and status == "~same":
            continue
        alloc_str = f"{d_alloc:+8.2f}" if abs(d_alloc) >= 0.01 else "       0"
        print(
            f"  {k:44s} {fmt_us(bp):>11s} {fmt_us(ap):>11s} {delta:+10.3f}us {pct:+7.1f}% {speedup:7.2f}x {alloc_str}  {status}"
        )

    # E2E Pipeline Stage Diff
    b_stages = before.get("pipeline_stages", [])
    a_stages = after.get("pipeline_stages", [])
    if b_stages and a_stages:
        print("\n--- E2E Pipeline Stage Diff ---")
        bs_map = {(s["workload"], s["stage"]): s for s in b_stages}
        as_map = {(s["workload"], s["stage"]): s for s in a_stages}
        for key, a in as_map.items():
            b = bs_map.get(key)
            if not b:
                continue
            bp = float(b["mean_per_frame_us"])
            ap = float(a["mean_per_frame_us"])
            if bp < 0.05 and ap < 0.05:
                continue
            ba = float(b.get("allocs_per_frame", 0.0))
            aa = float(a.get("allocs_per_frame", 0.0))
            _, pct, _, d_alloc, tag = classify_delta(bp, ap, ba, aa, threshold)
            if only_changed and tag == "~same":
                continue
            label = f"{key[0]}::{key[1]}"
            alloc_note = f"  allocs {d_alloc:+.2f}/fr" if abs(d_alloc) >= 0.01 else ""
            print(f"  {label:50s} {fmt_us(bp):>10s} -> {fmt_us(ap):>10s} ({pct:+6.1f}%) {tag}{alloc_note}")

    # Ablation Diff
    b_abl = {a["feature"]: a for a in before.get("ablation", [])}
    a_abl = after.get("ablation", [])
    if b_abl and a_abl:
        print("\n--- Feature Ablation Diff ---")
        for a in a_abl:
            b = b_abl.get(a["feature"])
            if not b:
                continue
            bm = float(b["mean_frame_us"])
            am = float(a["mean_frame_us"])
            bd = float(b["delta_us"])
            ad = float(a["delta_us"])
            pct = ((am - bm) / max(bm, 1e-6)) * 100.0
            print(
                f"  {a['feature']:34s} frame {fmt_us(bm):>9s} -> {fmt_us(am):>9s} ({pct:+6.1f}%) | "
                f"cost {bd:+8.3f} -> {ad:+8.3f} us"
            )

    # Memory Footprint Diff
    b_mem = before.get("metadata", {}).get("memory", {})
    a_mem = after.get("metadata", {}).get("memory", {})
    if b_mem and a_mem:
        print("\n--- Runtime Memory Footprint Diff ---")
        for key, title in (
            ("holstered_ozz_bytes", "Holstered ozz clips"),
            ("combat_ozz_bytes", "Combat ozz clips"),
            ("holstered_soa_index_bytes", "Holstered AoSoA index"),
            ("combat_soa_index_bytes", "Combat AoSoA index"),
        ):
            bv = float(b_mem.get(key, 0))
            av = float(a_mem.get(key, 0))
            if bv > 0 or av > 0:
                print(f"  {title:28s} {fmt_bytes(bv):>10s} -> {fmt_bytes(av):>10s} ({(av - bv) / 1024.0:+8.1f} KB)")
        print(
            f"  {'Process WorkingSet':28s} {b_mem.get('working_set_mb', 0.0):8.1f} MB -> {a_mem.get('working_set_mb', 0.0):8.1f} MB "
            f"({a_mem.get('working_set_mb', 0.0) - b_mem.get('working_set_mb', 0.0):+6.1f} MB)"
        )

    print("\n--- Summary ---")
    print(f"  Compared: {len(common)} | Faster (>={threshold:.1f}%): {len(wins)} | Slower (>={threshold:.1f}%): {len(regs)} | Unchanged: {same}")
    if wins:
        print("  Top Wins:")
        for pct, k, bp, ap, delta, sp, d_alloc in sorted(wins)[:7]:
            print(f"    - {k}: {bp:.3f} -> {ap:.3f} us ({pct:+.1f}%, {sp:.2f}x)")
    if regs:
        print("  Regressions:")
        for pct, k, bp, ap, delta, sp, d_alloc in sorted(regs, reverse=True)[:7]:
            print(f"    ! {k}: {bp:.3f} -> {ap:.3f} us ({pct:+.1f}%, {sp:.2f}x)")

    if html_out:
        budget_us = float(after.get("budget_us", 300.0))
        write_html_dashboard(after, after_path, Path(html_out), budget_us=budget_us, baseline=before, baseline_source=before_path, threshold=threshold)

    if fail_on_regression and regs:
        return 1
    return 0


def run_diff_ingame(
    before: dict[str, Any],
    before_path: Path,
    after: dict[str, Any],
    after_path: Path,
    threshold: float,
    only_changed: bool,
    fail_on_regression: bool,
    budget_us: float,
    html_out: str,
) -> int:
    print("=" * 124)
    print(f"  IN-GAME RUNTIME PROFILE A/B DIFF: {before_path.name}  -->  {after_path.name}  (threshold = +/-{threshold:.1f}%)")
    print("=" * 124)

    bf = before.get("frame_stats", {})
    af = after.get("frame_stats", {})
    bm = before.get("metadata", {})
    am = after.get("metadata", {})

    kpis = [
        ("Player Plugin Mean (us/fr)", float(before.get("player_mean_total_us", 0.0)), float(after.get("player_mean_total_us", 0.0))),
        ("Player Plugin p50 (us/fr)", float(bf.get("player_p50_us", 0.0)), float(af.get("player_p50_us", 0.0))),
        ("Player Plugin p95 (us/fr)", float(before.get("player_p95_total_us", 0.0)), float(after.get("player_p95_total_us", 0.0))),
        ("Player Plugin p99 (us/fr)", float(before.get("player_p99_total_us", 0.0)), float(after.get("player_p99_total_us", 0.0))),
        ("Player Plugin Max (us)", float(bf.get("player_max_us", 0.0)), float(af.get("player_max_us", 0.0))),
        ("Starfield OrigCompose (us)", float(before.get("orig_compose_mean_us", 0.0)), float(after.get("orig_compose_mean_us", 0.0))),
        ("Allocs / Player Frame", float(bf.get("total_allocs_per_frame", 0.0)), float(af.get("total_allocs_per_frame", 0.0))),
        ("Process WorkingSet (MB)", float(bm.get("working_set_mb", 0.0)), float(am.get("working_set_mb", 0.0))),
    ]
    print(f"  {'Session KPI':32s} {'Before':>12s} {'After':>12s} {'Delta':>12s} {'Delta%':>9s} {'Speedup':>9s}")
    print("  " + "-" * 92)
    for label, bv, av in kpis:
        if bv == 0.0 and av == 0.0:
            continue
        delta = av - bv
        pct = ((delta / bv) * 100.0) if bv > 1e-9 else 0.0
        sp = (bv / av) if av > 1e-9 else 1.0
        print(f"  {label:32s} {bv:12.2f} {av:12.2f} {delta:+12.2f} {pct:+8.1f}% {sp:8.2f}x")

    # Boot stage diff
    b_boot = before.get("boot_ms", {})
    a_boot = after.get("boot_ms", {})
    if b_boot and a_boot:
        print("\n--- Boot Load Time Diff (ms) ---")
        for k in a_boot.keys():
            bv = float(b_boot.get(k, 0.0))
            av = float(a_boot.get(k, 0.0))
            if bv <= 0.0 and av <= 0.0:
                continue
            pct = ((av - bv) / max(bv, 1e-6)) * 100.0
            print(f"  {k:24s} {bv:8.1f} ms -> {av:8.1f} ms ({av - bv:+7.1f} ms, {pct:+6.1f}%)")

    # Per-Stage A/B Diff
    b_st = {s["name"]: s for s in before.get("stages", [])}
    a_st = {s["name"]: s for s in after.get("stages", [])}
    common = [k for k in a_st.keys() if k in b_st]
    common.sort(key=lambda k: max(float(b_st[k]["mean_per_frame_us"]), float(a_st[k]["mean_per_frame_us"])), reverse=True)

    print("\n--- Per-Stage Runtime A/B Diff (mean us / player frame) ---")
    print(
        f"  {'Stage':32s} {'Grp':11s} {'Before':>10s} {'After':>10s} {'Delta':>10s} {'Delta%':>8s} {'Self d':>10s} {'Alloc d':>8s}  {'Status'}"
    )
    print("  " + "-" * 120)

    wins = []
    regs = []
    same = 0
    for k in common:
        b = b_st[k]
        a = a_st[k]
        bv = float(b["mean_per_frame_us"])
        av = float(a["mean_per_frame_us"])
        bs = float(b.get("self_mean_per_frame_us", bv))
        as_ = float(a.get("self_mean_per_frame_us", av))
        ba = float(b.get("self_allocs_per_frame", 0.0))
        aa = float(a.get("self_allocs_per_frame", 0.0))
        delta, pct, speedup, d_alloc, status = classify_delta(bv, av, ba, aa, threshold)
        # Don't count Starfield engine or dev telemetry overhead as plugin regression.
        is_plugin_stage = a.get("group") not in ("engine", "dev_overhead", "bus_ext")
        if is_plugin_stage:
            if status == "FASTER":
                wins.append((pct, k, bv, av, delta, speedup))
            elif status == "SLOWER":
                regs.append((pct, k, bv, av, delta, speedup))
            else:
                same += 1
        if only_changed and status == "~same":
            continue
        print(
            f"  {k:32s} {a.get('group', ''):11s} {fmt_us(bv):>10s} {fmt_us(av):>10s} "
            f"{delta:+9.3f}us {pct:+7.1f}% {as_ - bs:+9.3f}us {d_alloc:+8.2f}  {status}"
        )

    # Havok Raycast rollup diff
    b_ray = sum(float(s["mean_per_frame_us"]) for s in before.get("stages", []) if s.get("group") == "driver_ray")
    a_ray = sum(float(s["mean_per_frame_us"]) for s in after.get("stages", []) if s.get("group") == "driver_ray")
    if b_ray > 0 or a_ray > 0:
        ray_pct = ((a_ray - b_ray) / max(b_ray, 1e-6)) * 100.0
        print(f"\n  [Insight] Total Havok Raycasts: {b_ray:.2f} -> {a_ray:.2f} us/frame ({ray_pct:+.1f}%)")

    print("\n--- Summary ---")
    print(f"  Plugin stages compared: {len(wins) + len(regs) + same} | Faster: {len(wins)} | Slower: {len(regs)} | Unchanged: {same}")
    if wins:
        print("  Top Wins:")
        for pct, k, bv, av, delta, sp in sorted(wins)[:5]:
            print(f"    - {k}: {bv:.2f} -> {av:.2f} us/fr ({pct:+.1f}%, {sp:.2f}x)")
    if regs:
        print("  Regressions:")
        for pct, k, bv, av, delta, sp in sorted(regs, reverse=True)[:5]:
            print(f"    ! {k}: {bv:.2f} -> {av:.2f} us/fr ({pct:+.1f}%, {sp:.2f}x)")

    if html_out:
        write_html_dashboard(after, after_path, Path(html_out), budget_us=budget_us, baseline=before, baseline_source=before_path, threshold=threshold)

    if fail_on_regression and regs:
        return 1
    return 0


def cmd_diff(args: argparse.Namespace) -> int:
    before_path = resolve_input(args.before)
    after_path = resolve_input(args.after)
    before = load_json(before_path)
    after = load_json(after_path)
    kind_b = detect_kind(before)
    kind_a = detect_kind(after)
    if kind_b != kind_a:
        print(f"ERROR: Cannot diff mismatched report kinds ({kind_b} vs {kind_a}).", file=sys.stderr)
        return 2
    if kind_a == "ingame_runtime_profile":
        return run_diff_ingame(
            before, before_path, after, after_path,
            threshold=float(args.threshold),
            only_changed=bool(args.only_changed),
            fail_on_regression=bool(args.fail_on_regression),
            budget_us=float(args.budget_us),
            html_out=args.html,
        )
    return run_diff_offline(
        before, before_path, after, after_path,
        threshold=float(args.threshold),
        only_changed=bool(args.only_changed),
        fail_on_regression=bool(args.fail_on_regression),
        html_out=args.html,
    )


# =============================================================================
# Markdown Audit Export
# =============================================================================

def cmd_markdown(args: argparse.Namespace) -> int:
    source = resolve_input(args.json_path)
    data = load_json(source)
    kind = detect_kind(data)
    base_data = load_json(resolve_input(args.baseline)) if args.baseline else None
    budget_us = float(args.budget_us or data.get("budget_us", 300.0))

    lines: list[str] = []
    if kind == "ingame_runtime_profile":
        meta = data.get("metadata", {})
        fstats = data.get("frame_stats", {})
        base_stages = {s["name"]: s for s in base_data.get("stages", [])} if base_data else {}
        lines += [
            "# OSF Locomotion In-Game Runtime Profile",
            "",
            f"- **Capture:** `{source.name}` (`label={meta.get('label', '?')}`, `mode={meta.get('mode', '?')}`)",
            f"- **Session:** `{data.get('session_duration_sec', 0):.2f} s`, `{data.get('player_frames', 0)}` player frames",
            f"- **Player Plugin Frame:** mean `{data.get('player_mean_total_us', 0.0):.2f} us`, p95 `{data.get('player_p95_total_us', 0.0):.2f} us`, p99 `{data.get('player_p99_total_us', 0.0):.2f} us`, max `{fstats.get('player_max_us', 0.0):.2f} us`",
            f"- **Starfield OrigCompose:** `{data.get('orig_compose_mean_us', 0.0):.2f} us` | **RSS:** `{meta.get('working_set_mb', 0.0):.1f} MB`",
            "",
        ]
        findings = build_ingame_findings(data, budget_us)
        if findings:
            lines.append("## Automated Findings")
            lines.append("")
            for f in findings:
                lines.append(f"- **[{f['severity'].upper()}] `{f['tag']}`** (`{f['target']}`): {f['detail']}")
            lines.append("")

        lines.append("## Stage Breakdown")
        lines.append("")
        if base_stages:
            lines.append("| Stage | Group | Calls | Inc/Fr (us) | Self/Fr (us) | p95 (us) | p99 (us) | SelfAlloc/Fr | vs Baseline |")
            lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|")
        else:
            lines.append("| Stage | Group | Calls | Inc/Fr (us) | Self/Fr (us) | p95 (us) | p99 (us) | SelfAlloc/Fr | % Total |")
            lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|")
        for st in sorted(data.get("stages", []), key=lambda x: x["mean_per_frame_us"], reverse=True):
            self_fr = float(st.get("self_mean_per_frame_us", st["mean_per_frame_us"]))
            alloc_fr = float(st.get("self_allocs_per_frame", 0.0))
            if base_stages:
                prev = base_stages.get(st["name"])
                if prev and float(prev["mean_per_frame_us"]) > 1e-9:
                    dpct = ((st["mean_per_frame_us"] - prev["mean_per_frame_us"]) / prev["mean_per_frame_us"]) * 100.0
                    dstr = f"{dpct:+.1f}%"
                else:
                    dstr = "new"
                lines.append(
                    f"| `{st['name']}` | {st['group']} | {st['calls']} | {st['mean_per_frame_us']:.2f} | "
                    f"{self_fr:.2f} | {st['p95_us']:.2f} | {st['p99_us']:.2f} | {alloc_fr:.2f} | {dstr} |"
                )
            else:
                lines.append(
                    f"| `{st['name']}` | {st['group']} | {st['calls']} | {st['mean_per_frame_us']:.2f} | "
                    f"{self_fr:.2f} | {st['p95_us']:.2f} | {st['p99_us']:.2f} | {alloc_fr:.2f} | {st['pct_of_player_total']:.1f}% |"
                )
        lines.append("")
    else:
        meta = data.get("metadata", {})
        base_map = {b["id"]: b for b in base_data.get("benchmarks", [])} if base_data else {}
        lines += [
            "# OSF Locomotion Performance Profiling Audit",
            "",
            f"- **CPU:** `{meta.get('cpu_brand', '?')}`",
            f"- **Build:** `{meta.get('build_config', '?')}` (`{meta.get('compiler', '?')}`)"
            + (f" | Git `{meta.get('git_commit')}`" if meta.get("git_commit") else ""),
            f"- **Assets:** Holstered `{meta.get('holstered_clips', 0)}` clips / `{meta.get('holstered_frames', 0)}` frames; "
            f"Combat `{meta.get('combat_clips', 0)}` clips / `{meta.get('combat_frames', 0)}` frames",
            f"- **Rig:** `{meta.get('skeleton_joints', 0)}` ozz joints, `{meta.get('driven_bones', 0)}` driven bones",
            f"- **Frame Budget:** `{budget_us:.0f} us` (`{budget_us / 1000.0:.2f} ms`)",
            "",
        ]
        findings = build_offline_findings(data, budget_us)
        if findings:
            lines.append("## Automated Findings")
            lines.append("")
            for f in findings:
                lines.append(f"- **[{f['severity'].upper()}] `{f['tag']}`** (`{f['target']}`): {f['detail']}")
            lines.append("")

        if data.get("pipeline_stages"):
            lines.append("## End-to-End Pipeline Stage Breakdown")
            lines.append("")
            by_wl: dict[str, list[dict[str, Any]]] = defaultdict(list)
            for s in data["pipeline_stages"]:
                by_wl[s["workload"]].append(s)
            for wl, rows in by_wl.items():
                total = sum(r["mean_per_frame_us"] for r in rows)
                lines.append(f"### {wl} (`{total:.2f} us/frame`, `{total / budget_us * 100.0:.1f}%` of budget)")
                lines.append("")
                lines.append("| Stage | Calls | Mean/Frame (us) | Mean/Call (us) | p95/Call (us) | p99/Call (us) | Allocs/Fr | Share |")
                lines.append("|---|---:|---:|---:|---:|---:|---:|---:|")
                for r in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
                    lines.append(
                        f"| `{r['stage']}` | {r['calls']} | {r['mean_per_frame_us']:.3f} | "
                        f"{r['mean_per_call_us']:.3f} | {r['p95_call_us']:.3f} | {r['p99_call_us']:.3f} | "
                        f"{float(r.get('allocs_per_frame', 0.0)):.2f} | {r['pct_of_total']:.1f}% |"
                    )
                lines.append("")

        if data.get("ablation"):
            base = data["ablation"][0]
            lines.append(f"## Feature Toggle Ablation (Baseline: `{base['mean_frame_us']:.2f} us` mean, `{base['p99_frame_us']:.2f} us` p99)")
            lines.append("")
            lines.append("| Feature | Without Feature (us) | Incremental Cost (us) | Share of Frame |")
            lines.append("|---|---:|---:|---:|")
            for a in data["ablation"][1:]:
                lines.append(
                    f"| {a['feature']} | {a['mean_frame_us']:.3f} | {a['delta_us']:+.3f} | {a['delta_pct']:+.1f}% |"
                )
            lines.append("")

        lines.append("## Detailed Benchmark Results")
        lines.append("")
        if base_map:
            lines.append("| Suite / Benchmark | p50 (us) | p95 (us) | p99 (us) | Alloc/op | Budget % | vs Baseline | Notes |")
            lines.append("|---|---:|---:|---:|---:|---:|---:|---|")
        else:
            lines.append("| Suite / Benchmark | p50 (us) | p95 (us) | p99 (us) | Alloc/op | Budget % | Notes |")
            lines.append("|---|---:|---:|---:|---:|---:|---|")
        for b in data.get("benchmarks", []):
            bdg = "startup" if b.get("is_startup") else f"{b.get('budget_pct', 0.0):.2f}%"
            al = f"{float(b.get('allocs_per_op', 0.0)):.2f}"
            if base_map:
                prev = base_map.get(b["id"])
                if prev and prev["p50_us"] > 1e-9:
                    dpct = ((b["p50_us"] - prev["p50_us"]) / prev["p50_us"]) * 100.0
                    diff_str = f"{dpct:+.1f}%"
                else:
                    diff_str = "new"
                lines.append(
                    f"| `{b['id']}` | {b['p50_us']:.3f} | {b['p95_us']:.3f} | {b['p99_us']:.3f} | {al} | {bdg} | {diff_str} | {b.get('detail', '')} |"
                )
            else:
                lines.append(
                    f"| `{b['id']}` | {b['p50_us']:.3f} | {b['p95_us']:.3f} | {b['p99_us']:.3f} | {al} | {bdg} | {b.get('detail', '')} |"
                )

    text = "\n".join(lines) + "\n"
    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(text, encoding="utf-8")
        print(f"Wrote Markdown report -> {out_p}")
    else:
        print(text)
    return 0


# =============================================================================
# Self-Contained Interactive HTML Dashboard
# =============================================================================

def build_dashboard_payload(
    data: dict[str, Any],
    source: Path,
    budget_us: float,
    baseline: dict[str, Any] | None = None,
    baseline_source: Path | None = None,
    threshold: float = 5.0,
) -> dict[str, Any]:
    kind = detect_kind(data)
    meta = data.get("metadata", {})
    rows: list[dict[str, Any]] = []
    kpis: list[dict[str, str]] = []
    charts: list[dict[str, Any]] = []
    extra_tables: list[dict[str, Any]] = []

    if kind == "offline_perf_bench":
        findings = build_offline_findings(data, budget_us)
        b_map = {x["id"]: x for x in baseline.get("benchmarks", [])} if baseline else {}
        faster = slower = same = 0
        allocating_count = 0
        e2e_holstered = None
        e2e_combat = None

        for b in data.get("benchmarks", []):
            p50 = float(b["p50_us"])
            p95 = float(b["p95_us"])
            p99 = float(b["p99_us"])
            allocs = float(b.get("allocs_per_op", 0.0))
            alloc_b = float(b.get("alloc_bytes_per_op", 0.0))
            if not b.get("is_startup") and allocs > 0.005:
                allocating_count += 1
            if b["id"] == "pipeline_e2e/E2E_Holstered_Run_SearchFrame":
                e2e_holstered = p50
            elif b["id"] == "pipeline_e2e/E2E_Combat_Strafe_SearchFrame":
                e2e_combat = p50

            row = {
                "id": b["id"],
                "group": b["suite"],
                "name": b["name"],
                "is_startup": bool(b.get("is_startup", False)),
                "primary_us": p50,
                "secondary_us": float(b.get("mean_us", p50)),
                "p95_us": p95,
                "p99_us": p99,
                "max_us": float(b.get("max_us", p99)),
                "allocs": allocs,
                "alloc_bytes": alloc_b,
                "budget_pct": 0.0 if b.get("is_startup") else (p50 / budget_us * 100.0 if budget_us > 0 else 0.0),
                "detail": b.get("detail", ""),
                "delta_pct": None,
                "delta_us": None,
                "speedup": None,
                "status": "",
            }
            if b_map:
                prev = b_map.get(b["id"])
                if prev:
                    du, dp, sp, _, st = classify_delta(
                        float(prev["p50_us"]), p50,
                        float(prev.get("allocs_per_op", 0.0)), allocs,
                        threshold,
                    )
                    row["delta_us"] = du
                    row["delta_pct"] = dp
                    row["speedup"] = sp
                    row["status"] = st
                    if st == "FASTER":
                        faster += 1
                    elif st == "SLOWER":
                        slower += 1
                    else:
                        same += 1
                else:
                    row["status"] = "NEW"
            rows.append(row)

        mem = meta.get("memory", {})
        if e2e_holstered is not None:
            kpis.append({"label": "Holstered Search Frame (p50)", "value": f"{e2e_holstered:.2f} us", "sub": f"{e2e_holstered / budget_us * 100.0:.1f}% of {budget_us:.0f} us budget"})
        if e2e_combat is not None:
            kpis.append({"label": "Combat Strafe Search (p50)", "value": f"{e2e_combat:.2f} us", "sub": f"{e2e_combat / budget_us * 100.0:.1f}% of {budget_us:.0f} us budget"})
        kpis.append({"label": "Per-Frame Heap Allocs", "value": f"{allocating_count}", "sub": "benchmarks allocating" if allocating_count else "0 allocs across all hot paths"})
        if mem:
            tot_ozz = float(mem.get("holstered_ozz_bytes", 0)) + float(mem.get("combat_ozz_bytes", 0))
            kpis.append({"label": "Ozz + Process Memory", "value": f"{mem.get('working_set_mb', 0.0):.1f} MB", "sub": f"{fmt_bytes(tot_ozz)} runtime ozz clips"})
        if baseline:
            kpis.append({"label": "A/B Comparison", "value": f"{faster} faster / {slower} slower", "sub": f"{same} unchanged (+/-{threshold:.0f}%)"})

        # Charts: E2E stage breakdowns & Ablation
        by_wl: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for s in data.get("pipeline_stages", []):
            by_wl[s["workload"]].append(s)
        for wl, items in by_wl.items():
            items_sorted = sorted(items, key=lambda x: x["mean_per_frame_us"], reverse=True)
            total = sum(x["mean_per_frame_us"] for x in items_sorted)
            charts.append({
                "title": f"E2E Stage Breakdown: {wl} ({total:.2f} us/frame = {total / budget_us * 100.0:.1f}% budget)",
                "items": [
                    {
                        "label": x["stage"],
                        "value": x["mean_per_frame_us"],
                        "value_text": f"{x['mean_per_frame_us']:.2f} us ({x['pct_of_total']:.1f}%)",
                        "pct": x["pct_of_total"],
                    }
                    for x in items_sorted[:14]
                ],
            })

        ablation = data.get("ablation", [])
        if len(ablation) > 1:
            base_abl = ablation[0]
            charts.append({
                "title": f"Feature Toggle Ablation Cost (Baseline = {base_abl['mean_frame_us']:.2f} us/frame)",
                "items": [
                    {
                        "label": a["feature"],
                        "value": max(0.0, float(a["delta_us"])),
                        "value_text": f"{a['delta_us']:+.2f} us ({a['delta_pct']:+.1f}%)",
                        "pct": max(0.0, min(100.0, float(a["delta_pct"]))),
                    }
                    for a in ablation[1:]
                ],
            })
    else:
        findings = build_ingame_findings(data, budget_us)
        fstats = data.get("frame_stats", {})
        b_st = {s["name"]: s for s in baseline.get("stages", [])} if baseline else {}
        faster = slower = same = 0

        mean_us = float(data.get("player_mean_total_us", 0.0))
        p95_us = float(data.get("player_p95_total_us", 0.0))
        p99_us = float(data.get("player_p99_total_us", 0.0))
        orig_us = float(data.get("orig_compose_mean_us", 0.0))

        for st in data.get("stages", []):
            inc = float(st["mean_per_frame_us"])
            slf = float(st.get("self_mean_per_frame_us", inc))
            allocs = float(st.get("self_allocs_per_frame", 0.0))
            alloc_b = float(st.get("self_alloc_bytes_per_frame", 0.0))
            row = {
                "id": st["name"],
                "group": st.get("group", "other"),
                "name": st["name"],
                "is_startup": False,
                "primary_us": inc,
                "secondary_us": slf,
                "p95_us": float(st.get("p95_us", 0.0)),
                "p99_us": float(st.get("p99_us", 0.0)),
                "max_us": float(st.get("max_us", 0.0)),
                "allocs": allocs,
                "alloc_bytes": alloc_b,
                "budget_pct": (inc / budget_us * 100.0) if budget_us > 0 else 0.0,
                "detail": f"{st.get('calls', 0)} calls | {st.get('pct_of_player_total', 0.0):.1f}% of player",
                "delta_pct": None,
                "delta_us": None,
                "speedup": None,
                "status": "",
            }
            if b_st:
                prev = b_st.get(st["name"])
                if prev:
                    du, dp, sp, _, status = classify_delta(
                        float(prev["mean_per_frame_us"]), inc,
                        float(prev.get("self_allocs_per_frame", 0.0)), allocs,
                        threshold,
                    )
                    row["delta_us"] = du
                    row["delta_pct"] = dp
                    row["speedup"] = sp
                    row["status"] = status
                    if st.get("group") not in ("engine", "dev_overhead"):
                        if status == "FASTER":
                            faster += 1
                        elif status == "SLOWER":
                            slower += 1
                        else:
                            same += 1
                else:
                    row["status"] = "NEW"
            rows.append(row)

        kpis.append({"label": "Player Plugin Frame (mean)", "value": f"{mean_us:.2f} us", "sub": f"{mean_us / budget_us * 100.0:.1f}% of {budget_us:.0f} us budget | {data.get('player_frames', 0)} fr"})
        kpis.append({"label": "Tail Latency (p95 / p99)", "value": f"{p95_us:.1f} / {p99_us:.1f} us", "sub": f"max {fstats.get('player_max_us', 0.0):.1f} us | >1ms spikes: {fstats.get('spikes_over_1000us', 0)}"})
        kpis.append({"label": "Starfield OrigCompose", "value": f"{orig_us:.2f} us", "sub": f"Wall FPS: {fstats.get('wall_fps_mean', 0.0):.1f}" if fstats.get("wall_frames", 0) > 0 else f"Session {data.get('session_duration_sec', 0.0):.1f}s"})
        kpis.append({"label": "Allocs / Frame & RSS", "value": f"{fstats.get('total_allocs_per_frame', 0.0):.2f} /fr", "sub": f"RSS {meta.get('working_set_mb', 0.0):.1f} MB | Boot {sum(float(v) for v in data.get('boot_ms', {}).values()):.0f} ms"})
        if baseline:
            kpis.append({"label": "A/B Stage Diff", "value": f"{faster} faster / {slower} slower", "sub": f"{same} unchanged (+/-{threshold:.0f}%)"})

        # Self-time waterfall chart
        plugin_stages = [
            s for s in data.get("stages", [])
            if s.get("group") not in ("engine", "dev_overhead", "bus_ext")
            and s["name"] != "Hook_ModelNode_NonPlayerReject"
        ]
        plugin_stages.sort(key=lambda x: float(x.get("self_mean_per_frame_us", x["mean_per_frame_us"])), reverse=True)
        tot_self = max(1e-6, sum(float(x.get("self_mean_per_frame_us", x["mean_per_frame_us"])) for x in plugin_stages))
        charts.append({
            "title": "In-Game Exclusive (Self) Time Hotspots (us / player frame)",
            "items": [
                {
                    "label": x["name"],
                    "value": float(x.get("self_mean_per_frame_us", x["mean_per_frame_us"])),
                    "value_text": f"{float(x.get('self_mean_per_frame_us', x['mean_per_frame_us'])):.2f} us self ({float(x.get('self_mean_per_frame_us', x['mean_per_frame_us'])) / tot_self * 100.0:.1f}%)",
                    "pct": float(x.get("self_mean_per_frame_us", x["mean_per_frame_us"])) / tot_self * 100.0,
                }
                for x in plugin_stages[:14]
            ],
        })

        # Boot chart if available
        boot = {k: float(v) for k, v in data.get("boot_ms", {}).items() if float(v) > 0}
        if boot:
            tot_boot = sum(boot.values())
            charts.append({
                "title": f"Boot Asset Loading Breakdown (Total = {tot_boot:.1f} ms)",
                "items": [
                    {
                        "label": k,
                        "value": v,
                        "value_text": f"{v:.1f} ms ({v / tot_boot * 100.0:.1f}%)",
                        "pct": v / tot_boot * 100.0,
                    }
                    for k, v in sorted(boot.items(), key=lambda kv: kv[1], reverse=True)
                ],
            })

        if data.get("worst_frames"):
            extra_tables.append({
                "title": "Top Worst Player Spike Frames",
                "headers": ["Frame #", "Offset (s)", "Plugin (us)", "OrigCompose (us)", "Allocs", "Bytes", "OS TID"],
                "rows": [
                    [
                        str(f["frame"]),
                        f"{f['offset_sec']:.2f}",
                        f"{f['plugin_us']:.2f}",
                        f"{f['orig_compose_us']:.2f}",
                        str(f.get("allocs", 0)),
                        str(f.get("alloc_bytes", 0)),
                        str(f.get("os_tid", 0)),
                    ]
                    for f in data["worst_frames"][:16]
                ],
            })
        if data.get("threads"):
            extra_tables.append({
                "title": "Per-Thread OS Activity",
                "headers": ["OS TID", "Thread Name", "Calls", "Player Frames", "Root/PlayerFr (us)", "Root Total (ms)"],
                "rows": [
                    [
                        str(t["os_tid"]),
                        str(t["name"]),
                        str(t["calls"]),
                        str(t["player_frames"]),
                        f"{t['mean_per_player_frame_us']:.2f}",
                        f"{t['root_total_us'] / 1000.0:.2f}",
                    ]
                    for t in data["threads"][:16]
                ],
            })

    return {
        "kind": kind,
        "title": "OSF Locomotion Performance Dashboard",
        "source": source.name,
        "baseline_source": baseline_source.name if baseline_source else "",
        "budget_us": budget_us,
        "has_baseline": baseline is not None,
        "primary_col_label": "p50 (us)" if kind == "offline_perf_bench" else "Inc/Fr (us)",
        "secondary_col_label": "Mean (us)" if kind == "offline_perf_bench" else "Self/Fr (us)",
        "alloc_col_label": "Alloc/op" if kind == "offline_perf_bench" else "SelfAlloc/fr",
        "meta": meta,
        "kpis": kpis,
        "findings": findings,
        "charts": charts,
        "extra_tables": extra_tables,
        "rows": rows,
    }


HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
  :root {
    --bg: #0d1117; --surface: #161b22; --surface2: #1f2630; --border: #2b3441;
    --text: #e6edf3; --muted: #8b949e; --accent: #58a6ff;
    --green: #3fb950; --red: #f85149; --amber: #d29922; --cyan: #39c5cf;
  }
  * { box-sizing: border-box; }
  body { margin: 0; padding: 24px; background: var(--bg); color: var(--text); font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; font-size: 13px; }
  .wrap { max-width: 1480px; margin: 0 auto; }
  header { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: baseline; gap: 12px; border-bottom: 1px solid var(--border); padding-bottom: 14px; margin-bottom: 18px; }
  h1 { margin: 0; font-size: 20px; font-weight: 600; letter-spacing: -0.01em; }
  .subtitle { color: var(--muted); font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-size: 12px; }
  .kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-bottom: 18px; }
  .kpi { background: var(--surface); border: 1px solid var(--border); border-radius: 8px; padding: 12px 14px; }
  .kpi-label { color: var(--muted); font-size: 11px; text-transform: uppercase; letter-spacing: 0.04em; }
  .kpi-value { font-size: 20px; font-weight: 700; margin-top: 4px; font-family: ui-monospace, Consolas, monospace; }
  .kpi-sub { color: var(--muted); font-size: 11px; margin-top: 3px; }
  .section { background: var(--surface); border: 1px solid var(--border); border-radius: 8px; padding: 14px 16px; margin-bottom: 16px; }
  .section h2 { margin: 0 0 12px 0; font-size: 14px; font-weight: 600; color: var(--text); }
  .findings { display: flex; flex-direction: column; gap: 6px; }
  .finding { display: flex; align-items: baseline; gap: 10px; padding: 7px 10px; border-radius: 6px; background: var(--surface2); font-size: 12px; }
  .badge { font-family: ui-monospace, Consolas, monospace; font-size: 10px; font-weight: 700; padding: 2px 6px; border-radius: 4px; text-transform: uppercase; white-space: nowrap; }
  .sev-critical { background: rgba(248,81,73,.2); color: var(--red); border: 1px solid rgba(248,81,73,.4); }
  .sev-warn { background: rgba(210,153,34,.2); color: var(--amber); border: 1px solid rgba(210,153,34,.4); }
  .sev-info { background: rgba(88,166,255,.15); color: var(--accent); border: 1px solid rgba(88,166,255,.35); }
  .sev-ok { background: rgba(63,185,80,.2); color: var(--green); border: 1px solid rgba(63,185,80,.4); }
  .charts { display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; margin-bottom: 16px; }
  .bar-row { display: grid; grid-template-columns: 220px 1fr 135px; align-items: center; gap: 10px; margin-bottom: 6px; font-size: 12px; }
  .bar-lbl { overflow: hidden; text-overflow: ellipsis; white-space: nowrap; font-family: ui-monospace, Consolas, monospace; color: var(--text); }
  .bar-track { height: 12px; background: var(--surface2); border-radius: 3px; overflow: hidden; }
  .bar-fill { height: 100%; background: linear-gradient(90deg, #1f6feb, #39c5cf); border-radius: 3px; }
  .bar-val { text-align: right; font-family: ui-monospace, Consolas, monospace; color: var(--muted); font-size: 11px; }
  .controls { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin-bottom: 12px; }
  input[type="search"] { background: var(--surface2); border: 1px solid var(--border); color: var(--text); padding: 6px 10px; border-radius: 6px; min-width: 240px; font-size: 12px; }
  .btn { background: var(--surface2); border: 1px solid var(--border); color: var(--text); padding: 5px 10px; border-radius: 6px; cursor: pointer; font-size: 12px; }
  .btn.active { background: #1f6feb; border-color: #388bfd; color: #fff; }
  .table-wrap { overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-family: ui-monospace, Consolas, monospace; font-size: 12px; }
  th, td { padding: 6px 8px; border-bottom: 1px solid var(--border); text-align: right; white-space: nowrap; }
  th { position: sticky; top: 0; background: var(--surface2); color: var(--muted); font-weight: 600; cursor: pointer; user-select: none; }
  th:hover { color: var(--text); }
  td.left, th.left { text-align: left; }
  tr:hover td { background: rgba(88,166,255,.06); }
  .st-FASTER { color: var(--green); font-weight: 700; }
  .st-SLOWER { color: var(--red); font-weight: 700; }
  .st-same { color: var(--muted); }
  .st-NEW { color: var(--cyan); font-weight: 600; }
  .hot-alloc { color: var(--amber); font-weight: 700; }
  .muted { color: var(--muted); }
  .extra-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <h1 id="title"></h1>
      <div class="subtitle" id="subtitle"></div>
    </div>
    <div class="subtitle" id="metaLine"></div>
  </header>
  <div class="kpis" id="kpis"></div>
  <div class="section" id="findingsBox" style="display:none">
    <h2>Automated Findings</h2>
    <div class="findings" id="findings"></div>
  </div>
  <div class="charts" id="charts"></div>
  <div class="section">
    <h2>Detailed Breakdown (<span id="rowCount">0</span> rows)</h2>
    <div class="controls">
      <input type="search" id="search" placeholder="Filter by benchmark / stage / suite...">
      <button class="btn" id="btnAlloc">Only Allocating</button>
      <button class="btn" id="btnChanged" style="display:none">Only Changed</button>
      <button class="btn" id="btnReg" style="display:none">Regressions</button>
      <button class="btn" id="btnWins" style="display:none">Wins</button>
      <span id="groupBtns" style="display:flex;flex-wrap:wrap;gap:6px;"></span>
    </div>
    <div class="table-wrap">
      <table>
        <thead><tr id="thead"></tr></thead>
        <tbody id="tbody"></tbody>
      </table>
    </div>
  </div>
  <div class="extra-grid" id="extraTables"></div>
</div>
<script>
const DATA = __PAYLOAD_JSON__;
document.getElementById('title').textContent = DATA.title + (DATA.has_baseline ? ' — A/B Diff' : '');
document.getElementById('subtitle').textContent = DATA.has_baseline
  ? `${DATA.baseline_source}  -->  ${DATA.source}  (${DATA.kind})`
  : `${DATA.source}  (${DATA.kind})`;
const m = DATA.meta || {};
const metaBits = [];
if (m.cpu_brand) metaBits.push(m.cpu_brand);
if (m.git_commit) metaBits.push('git:' + m.git_commit + (m.git_dirty ? '*' : ''));
if (m.build_config) metaBits.push(m.build_config);
if (m.label) metaBits.push('label:' + m.label);
document.getElementById('metaLine').textContent = metaBits.join('  |  ');

const kpiEl = document.getElementById('kpis');
for (const k of DATA.kpis) {
  kpiEl.innerHTML += `<div class="kpi"><div class="kpi-label">${esc(k.label)}</div><div class="kpi-value">${esc(k.value)}</div><div class="kpi-sub">${esc(k.sub)}</div></div>`;
}

if (DATA.findings && DATA.findings.length) {
  document.getElementById('findingsBox').style.display = '';
  const fEl = document.getElementById('findings');
  for (const f of DATA.findings) {
    fEl.innerHTML += `<div class="finding"><span class="badge sev-${esc(f.severity)}">${esc(f.tag)}</span><strong>${esc(f.target)}</strong><span>${esc(f.detail)}</span></div>`;
  }
}

const chartsEl = document.getElementById('charts');
for (const c of DATA.charts) {
  const maxPct = Math.max(1, ...c.items.map(i => i.pct));
  let html = `<div class="section"><h2>${esc(c.title)}</h2>`;
  for (const it of c.items) {
    const w = Math.max(1, Math.min(100, (it.pct / maxPct) * 100));
    html += `<div class="bar-row"><div class="bar-lbl" title="${esc(it.label)}">${esc(it.label)}</div><div class="bar-track"><div class="bar-fill" style="width:${w.toFixed(1)}%"></div></div><div class="bar-val">${esc(it.value_text)}</div></div>`;
  }
  html += '</div>';
  chartsEl.innerHTML += html;
}

const extraEl = document.getElementById('extraTables');
for (const t of DATA.extra_tables) {
  let html = `<div class="section"><h2>${esc(t.title)}</h2><div class="table-wrap"><table><thead><tr>`;
  for (const h of t.headers) html += `<th>${esc(h)}</th>`;
  html += '</tr></thead><tbody>';
  for (const r of t.rows) {
    html += '<tr>' + r.map((v, idx) => `<td class="${idx <= 1 ? 'left' : ''}">${esc(v)}</td>`).join('') + '</tr>';
  }
  html += '</tbody></table></div></div>';
  extraEl.innerHTML += html;
}

const cols = [
  { key: 'group', label: 'Suite/Grp', left: true },
  { key: 'name', label: 'Benchmark / Stage', left: true },
  { key: 'primary_us', label: DATA.primary_col_label },
  { key: 'secondary_us', label: DATA.secondary_col_label },
  { key: 'p95_us', label: 'p95 (us)' },
  { key: 'p99_us', label: 'p99 (us)' },
  { key: 'max_us', label: 'Max (us)' },
  { key: 'allocs', label: DATA.alloc_col_label },
  { key: 'budget_pct', label: 'Budget %' },
];
if (DATA.has_baseline) {
  cols.push({ key: 'delta_pct', label: 'Delta %' });
  cols.push({ key: 'speedup', label: 'Speedup' });
  cols.push({ key: 'status', label: 'Status' });
}
cols.push({ key: 'detail', label: 'Notes', left: true });

let sortKey = 'primary_us', sortDir = -1, filterGroup = 'ALL';
let onlyAlloc = false, onlyMode = 'ALL';

if (DATA.has_baseline) {
  document.getElementById('btnChanged').style.display = '';
  document.getElementById('btnReg').style.display = '';
  document.getElementById('btnWins').style.display = '';
}

const groups = ['ALL', ...Array.from(new Set(DATA.rows.map(r => r.group)))];
const gWrap = document.getElementById('groupBtns');
for (const g of groups) {
  const b = document.createElement('button');
  b.className = 'btn' + (g === 'ALL' ? ' active' : '');
  b.textContent = g;
  b.onclick = () => {
    filterGroup = g;
    for (const ch of gWrap.children) ch.classList.toggle('active', ch.textContent === g);
    renderTable();
  };
  gWrap.appendChild(b);
}

document.getElementById('search').addEventListener('input', renderTable);
document.getElementById('btnAlloc').onclick = function() { onlyAlloc = !onlyAlloc; this.classList.toggle('active', onlyAlloc); renderTable(); };
for (const [id, mode] of [['btnChanged','CHANGED'],['btnReg','SLOWER'],['btnWins','FASTER']]) {
  document.getElementById(id).onclick = function() {
    onlyMode = (onlyMode === mode) ? 'ALL' : mode;
    for (const [oid, om] of [['btnChanged','CHANGED'],['btnReg','SLOWER'],['btnWins','FASTER']]) {
      document.getElementById(oid).classList.toggle('active', onlyMode === om);
    }
    renderTable();
  };
}

function renderHead() {
  const tr = document.getElementById('thead');
  tr.innerHTML = '';
  for (const c of cols) {
    const th = document.createElement('th');
    th.className = c.left ? 'left' : '';
    th.textContent = c.label + (sortKey === c.key ? (sortDir > 0 ? ' ▲' : ' ▼') : '');
    th.onclick = () => {
      if (sortKey === c.key) sortDir = -sortDir;
      else { sortKey = c.key; sortDir = c.left ? 1 : -1; }
      renderHead();
      renderTable();
    };
    tr.appendChild(th);
  }
}

function fmtNum(v, d=3) { return (v === null || v === undefined) ? '—' : Number(v).toFixed(d); }
function esc(s) { return String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c])); }

function renderTable() {
  const q = document.getElementById('search').value.trim().toLowerCase();
  let list = DATA.rows.filter(r => {
    if (filterGroup !== 'ALL' && r.group !== filterGroup) return false;
    if (onlyAlloc && !(r.allocs > 0.005)) return false;
    if (onlyMode === 'CHANGED' && r.status !== 'FASTER' && r.status !== 'SLOWER') return false;
    if (onlyMode === 'SLOWER' && r.status !== 'SLOWER') return false;
    if (onlyMode === 'FASTER' && r.status !== 'FASTER') return false;
    if (q && !(r.id.toLowerCase().includes(q) || r.group.toLowerCase().includes(q) || r.detail.toLowerCase().includes(q))) return false;
    return true;
  });
  list.sort((a, b) => {
    const av = a[sortKey], bv = b[sortKey];
    if (av === bv) return 0;
    if (av === null || av === undefined) return 1;
    if (bv === null || bv === undefined) return -1;
    if (typeof av === 'string') return av.localeCompare(bv) * sortDir;
    return (av - bv) * sortDir;
  });
  document.getElementById('rowCount').textContent = list.length;
  const tb = document.getElementById('tbody');
  tb.innerHTML = list.map(r => {
    const allocCls = r.allocs > 0.005 ? 'hot-alloc' : 'muted';
    const stCls = r.status === '~same' ? 'st-same' : ('st-' + r.status);
    let cells = `
      <td class="left muted">${esc(r.group)}</td>
      <td class="left">${esc(r.name)}</td>
      <td>${fmtNum(r.primary_us, 3)}</td>
      <td>${fmtNum(r.secondary_us, 3)}</td>
      <td>${fmtNum(r.p95_us, 3)}</td>
      <td>${fmtNum(r.p99_us, 3)}</td>
      <td>${fmtNum(r.max_us, 3)}</td>
      <td class="${allocCls}">${r.allocs > 0.005 ? r.allocs.toFixed(2) : '0'}</td>
      <td>${r.is_startup ? 'startup' : r.budget_pct.toFixed(1) + '%'}</td>`;
    if (DATA.has_baseline) {
      cells += `
      <td class="${stCls}">${r.delta_pct !== null ? (r.delta_pct >= 0 ? '+' : '') + r.delta_pct.toFixed(1) + '%' : '—'}</td>
      <td>${r.speedup !== null ? r.speedup.toFixed(2) + 'x' : '—'}</td>
      <td class="${stCls}">${esc(r.status)}</td>`;
    }
    cells += `<td class="left muted">${esc(r.detail)}</td>`;
    return `<tr>${cells}</tr>`;
  }).join('');
}

renderHead();
renderTable();
</script>
</body>
</html>
"""


def write_html_dashboard(
    data: dict[str, Any],
    source: Path,
    out_path: Path,
    budget_us: float = 300.0,
    baseline: dict[str, Any] | None = None,
    baseline_source: Path | None = None,
    threshold: float = 5.0,
) -> None:
    payload = build_dashboard_payload(
        data, source, budget_us=budget_us, baseline=baseline, baseline_source=baseline_source, threshold=threshold
    )
    safe_json = json.dumps(payload, separators=(",", ":")).replace("</", "<\\/")
    page = HTML_TEMPLATE.replace("__TITLE__", html_lib.escape(payload["title"])).replace("__PAYLOAD_JSON__", safe_json)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(page, encoding="utf-8")
    print(f"[Dashboard] Wrote interactive HTML report -> {out_path}")


def cmd_html(args: argparse.Namespace) -> int:
    source = resolve_input(args.json_path)
    data = load_json(source)
    base_data = None
    base_path = None
    if args.baseline:
        base_path = resolve_input(args.baseline)
        base_data = load_json(base_path)
    budget_us = float(args.budget_us or data.get("budget_us", 300.0))
    out_path = Path(args.out) if args.out else source.with_suffix(".html")
    write_html_dashboard(data, source, out_path, budget_us=budget_us, baseline=base_data, baseline_source=base_path, threshold=float(args.threshold))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="OSF Locomotion Performance Profiling Analyzer")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_rep = sub.add_parser("report", help="Print hotspot, E2E/live breakdown & findings from profile JSON")
    p_rep.add_argument("json_path", help="Path to offline bench or in-game perf JSON (or directory)")
    p_rep.add_argument("--top", type=int, default=20, help="Number of top hotspots to show")
    p_rep.add_argument("--suite", default="", help="Comma-separated suite filter (offline bench)")
    p_rep.add_argument("--only-allocating", action="store_true", help="Show only benchmarks/stages allocating on heap")
    p_rep.add_argument("--budget-us", type=float, default=0.0, help="Override frame budget in microseconds")
    p_rep.add_argument("--html", default="", help="Also write self-contained interactive HTML dashboard to path")

    p_diff = sub.add_parser("diff", help="A/B compare two offline bench JSONs OR two in-game perf_*.json captures")
    p_diff.add_argument("before", help="Baseline JSON path (or directory)")
    p_diff.add_argument("after", help="New JSON path (or directory)")
    p_diff.add_argument("--threshold", type=float, default=5.0, help="Significance threshold (%%)")
    p_diff.add_argument("--budget-us", type=float, default=300.0, help="Frame budget in microseconds")
    p_diff.add_argument("--only-changed", action="store_true", help="Only print rows outside +/-threshold")
    p_diff.add_argument("--fail-on-regression", action="store_true", help="Exit 1 if any benchmark/stage regresses >= threshold")
    p_diff.add_argument("--html", default="", help="Write interactive A/B comparison HTML dashboard to path")

    p_in = sub.add_parser("ingame", help="Analyze in-game RuntimeProfiler perf_*.json capture (or newest in dir)")
    p_in.add_argument("json_path", help="Path to in-game perf_*.json or profiles directory")
    p_in.add_argument("--budget-us", type=float, default=300.0, help="Frame budget in microseconds")
    p_in.add_argument("--compare", default="", help="Optional baseline in-game perf_*.json for live A/B comparison")
    p_in.add_argument("--threshold", type=float, default=5.0, help="A/B threshold (%%) when --compare is used")
    p_in.add_argument("--only-allocating", action="store_true", help="Show only stages allocating on heap")
    p_in.add_argument("--only-changed", action="store_true", help="With --compare, show only changed stages")
    p_in.add_argument("--fail-on-regression", action="store_true", help="With --compare, exit 1 on regression")
    p_in.add_argument("--html", default="", help="Also write interactive HTML dashboard to path")

    p_md = sub.add_parser("markdown", help="Generate Markdown audit report from offline or in-game JSON")
    p_md.add_argument("json_path", help="Path to profile JSON")
    p_md.add_argument("--baseline", default="", help="Optional baseline JSON for diff column")
    p_md.add_argument("--budget-us", type=float, default=0.0, help="Override frame budget in microseconds")
    p_md.add_argument("--out", default="", help="Output .md path (prints to stdout if omitted)")

    p_html = sub.add_parser("html", help="Generate self-contained interactive HTML dashboard")
    p_html.add_argument("json_path", help="Path to profile JSON or directory")
    p_html.add_argument("--baseline", default="", help="Optional baseline JSON for A/B diff columns")
    p_html.add_argument("--out", default="", help="Output HTML path (defaults next to input)")
    p_html.add_argument("--budget-us", type=float, default=0.0, help="Override frame budget in microseconds")
    p_html.add_argument("--threshold", type=float, default=5.0, help="A/B significance threshold (%%)")

    args = parser.parse_args()
    if args.cmd == "report":
        return cmd_report(args)
    if args.cmd == "diff":
        return cmd_diff(args)
    if args.cmd == "ingame":
        return cmd_ingame(args)
    if args.cmd == "markdown":
        return cmd_markdown(args)
    if args.cmd == "html":
        return cmd_html(args)
    return 2


if __name__ == "__main__":
    sys.exit(main())
