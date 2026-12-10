#!/usr/bin/env python3
"""OSF Locomotion Performance Profiling Bench — Report, Diff & In-Game Audit CLI.

Usage:
  python tools/analyze_perf_bench.py report   <bench.json> [--top=20]
  python tools/analyze_perf_bench.py diff     <before.json> <after.json> [--threshold=5.0] [--fail-on-regression]
  python tools/analyze_perf_bench.py ingame   <perf_*.json> [--budget-us=300]
  python tools/analyze_perf_bench.py markdown <bench.json> [--baseline=before.json] [--out=report.md]
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def bar(pct: float, width: int = 20) -> str:
    filled = max(0, min(width, int(round((pct / 100.0) * width))))
    return "#" * filled + "." * (width - filled)


def fmt_us(val: float) -> str:
    if val >= 10000.0:
        return f"{val / 1000.0:8.2f}ms"
    return f"{val:8.3f}us"


def cmd_report(args: argparse.Namespace) -> int:
    data = load_json(Path(args.json_path))
    meta = data.get("metadata", {})
    budget_us = float(data.get("budget_us", 300.0))
    benches = data.get("benchmarks", [])
    stages = data.get("pipeline_stages", [])
    ablation = data.get("ablation", [])

    print("=" * 108)
    print(f"  OSF LOCOMOTION PERFORMANCE AUDIT REPORT  ({Path(args.json_path).name})")
    print("=" * 108)
    print(f"  CPU      : {meta.get('cpu_brand', '?')} (QPC {meta.get('qpc_freq_mhz', 0):.2f} MHz)")
    print(f"  Build    : {meta.get('build_config', '?')} | {meta.get('compiler', '?')}")
    print(
        f"  Assets   : Holstered {meta.get('holstered_clips', 0)}c/{meta.get('holstered_frames', 0)}f | "
        f"Combat {meta.get('combat_clips', 0)}c/{meta.get('combat_frames', 0)}f | "
        f"Rig {meta.get('skeleton_joints', 0)} joints ({meta.get('driven_bones', 0)} driven)"
    )
    print(f"  Budget   : {budget_us:.0f} us/frame ({budget_us / 1000.0:.2f} ms)")

    per_frame = [b for b in benches if not b.get("is_startup", False)]
    startup = [b for b in benches if b.get("is_startup", False)]

    if startup:
        print("\n--- Startup / Asset Loading ---")
        print(f"  {'Benchmark':44s} {'p50':>10s} {'p95':>10s} {'max':>10s}  {'Notes'}")
        print("  " + "-" * 100)
        for b in sorted(startup, key=lambda x: x["p50_us"], reverse=True):
            print(
                f"  {b['name']:44s} {fmt_us(b['p50_us'])} {fmt_us(b['p95_us'])} {fmt_us(b['max_us'])}  {b.get('detail', '')}"
            )

    if per_frame:
        top_n = min(args.top, len(per_frame))
        print(f"\n--- Top {top_n} Per-Frame Hotspots (by p50) ---")
        print(f"  {'#':>2s}  {'Suite / Benchmark':46s} {'p50':>10s} {'p95':>10s} {'p99':>10s} {'Bdg%':>7s}  {'Budget Bar'}")
        print("  " + "-" * 104)
        for idx, b in enumerate(sorted(per_frame, key=lambda x: x["p50_us"], reverse=True)[:top_n], 1):
            pct = (b["p50_us"] / budget_us) * 100.0 if budget_us > 0 else 0.0
            print(
                f"  {idx:2d}  {b['id']:46s} {fmt_us(b['p50_us'])} {fmt_us(b['p95_us'])} {fmt_us(b['p99_us'])} "
                f"{pct:6.1f}%  [{bar(pct)}]"
            )

    if stages:
        by_wl: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for s in stages:
            by_wl[s["workload"]].append(s)
        for wl, rows in by_wl.items():
            total_mean = sum(r["mean_per_frame_us"] for r in rows)
            pct_budget = (total_mean / budget_us) * 100.0 if budget_us > 0 else 0.0
            print(f"\n--- E2E Stage Breakdown: {wl} (total = {total_mean:.2f} us/frame = {pct_budget:.1f}% of budget) ---")
            print(f"  {'Stage':28s} {'Calls':>6s} {'Mean/Fr':>10s} {'Mean/Call':>10s} {'p99/Call':>10s} {'Share%':>7s}  {'Bar'}")
            print("  " + "-" * 100)
            for r in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
                print(
                    f"  {r['stage']:28s} {r['calls']:6d} {fmt_us(r['mean_per_frame_us'])} "
                    f"{fmt_us(r['mean_per_call_us'])} {fmt_us(r['p99_call_us'])} {r['pct_of_total']:6.1f}%  "
                    f"[{bar(r['pct_of_total'])}]"
                )

    if ablation:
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
    return 0


def cmd_diff(args: argparse.Namespace) -> int:
    before = load_json(Path(args.before))
    after = load_json(Path(args.after))
    thresh = float(args.threshold)

    b_map = {x["id"]: x for x in before.get("benchmarks", [])}
    a_map = {x["id"]: x for x in after.get("benchmarks", [])}
    common = [k for k in a_map.keys() if k in b_map]

    print("=" * 112)
    print(f"  PERF BENCH DIFF: {Path(args.before).name}  -->  {Path(args.after).name}  (threshold = +/-{thresh:.1f}%)")
    print("=" * 112)
    print(f"  {'Benchmark':46s} {'Before p50':>11s} {'After p50':>11s} {'Delta':>11s} {'Delta%':>9s} {'Speedup':>9s}  {'Status'}")
    print("  " + "-" * 108)

    wins = []
    regs = []
    same = 0
    for k in common:
        b = b_map[k]
        a = a_map[k]
        bp = float(b["p50_us"])
        ap = float(a["p50_us"])
        if bp <= 1e-9:
            continue
        delta = ap - bp
        pct = (delta / bp) * 100.0
        speedup = bp / max(ap, 1e-9)
        if pct <= -thresh:
            status = "FASTER"
            wins.append((pct, k, bp, ap, delta, speedup))
        elif pct >= thresh:
            status = "SLOWER"
            regs.append((pct, k, bp, ap, delta, speedup))
        else:
            status = "~same"
            same += 1

        if args.only_changed and status == "~same":
            continue
        print(
            f"  {k:46s} {fmt_us(bp):>11s} {fmt_us(ap):>11s} {delta:+10.3f}us {pct:+8.1f}% {speedup:8.2f}x  {status}"
        )

    # Compare E2E pipeline totals if present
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
            pct = ((ap - bp) / max(bp, 1e-6)) * 100.0
            tag = "FASTER" if pct <= -thresh else ("SLOWER" if pct >= thresh else "~same")
            label = f"{key[0]}::{key[1]}"
            print(f"  {label:50s} {fmt_us(bp):>10s} -> {fmt_us(ap):>10s} ({pct:+6.1f}%) {tag}")

    print("\n--- Summary ---")
    print(f"  Compared: {len(common)} | Faster (>={thresh:.1f}%): {len(wins)} | Slower (>={thresh:.1f}%): {len(regs)} | Unchanged: {same}")
    if wins:
        print("  Top Wins:")
        for pct, k, bp, ap, delta, sp in sorted(wins)[:5]:
            print(f"    - {k}: {bp:.3f} -> {ap:.3f} us ({pct:+.1f}%, {sp:.2f}x)")
    if regs:
        print("  Regressions:")
        for pct, k, bp, ap, delta, sp in sorted(regs, reverse=True)[:5]:
            print(f"    ! {k}: {bp:.3f} -> {ap:.3f} us ({pct:+.1f}%, {sp:.2f}x)")

    if args.fail_on_regression and regs:
        return 1
    return 0


def cmd_ingame(args: argparse.Namespace) -> int:
    data = load_json(Path(args.json_path))
    budget_us = float(args.budget_us)
    frames = int(data.get("player_frames", 0))
    mean_us = float(data.get("player_mean_total_us", 0.0))
    p95_us = float(data.get("player_p95_total_us", 0.0))
    p99_us = float(data.get("player_p99_total_us", 0.0))
    orig_us = float(data.get("orig_compose_mean_us", 0.0))
    boot = data.get("boot_ms", {})
    stages = data.get("stages", [])

    print("=" * 112)
    print(f"  OSF LOCOMOTION IN-GAME RUNTIME PROFILE  ({Path(args.json_path).name})")
    print("=" * 112)
    print(
        f"  Session      : {data.get('session_duration_sec', 0):.2f}s | Player Frames: {frames}"
    )
    print(
        f"  Plugin Total : mean {mean_us:.2f} us ({mean_us / budget_us * 100.0:.1f}% of {budget_us:.0f} us budget) | "
        f"p95 {p95_us:.2f} us | p99 {p99_us:.2f} us"
    )
    print(f"  Starfield    : Original BGSModelNode::Update compose mean = {orig_us:.2f} us")
    if boot:
        boot_str = " | ".join(f"{k}={v:.1f}ms" for k, v in boot.items() if v > 0)
        if boot_str:
            print(f"  Boot Load    : {boot_str}")

    # Group rollups
    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for st in stages:
        groups[st.get("group", "other")].append(st)

    for grp in ("hook", "compose", "driver_ray", "driver", "dev_overhead", "engine"):
        rows = groups.get(grp, [])
        if not rows:
            continue
        print(f"\n--- Group: {grp} ---")
        print(
            f"  {'Stage':32s} {'Calls':>8s} {'Mean/Fr':>10s} {'Mean/Call':>10s} {'p50':>10s} {'p95':>10s} {'p99':>10s} {'Max':>10s} {'%Tot':>6s}"
        )
        print("  " + "-" * 108)
        for st in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
            print(
                f"  {st['name']:32s} {st['calls']:8d} {fmt_us(st['mean_per_frame_us'])} "
                f"{fmt_us(st['mean_per_call_us'])} {fmt_us(st['p50_us'])} {fmt_us(st['p95_us'])} "
                f"{fmt_us(st['p99_us'])} {fmt_us(st['max_us'])} {st['pct_of_player_total']:5.1f}%"
            )

    # Highlight Havok raycast total & NPC reject overhead
    ray_rows = groups.get("driver_ray", [])
    if ray_rows:
        ray_sum = sum(r["mean_per_frame_us"] for r in ray_rows)
        print(f"\n  [Insight] Total Havok Raycasts (Foot + Corridor + Airborne): {ray_sum:.2f} us/frame")
    npc_rows = [r for r in stages if r["name"] == "Hook_ModelNode_NonPlayerReject"]
    if npc_rows:
        npc = npc_rows[0]
        calls_per_fr = npc["calls"] / max(1, frames)
        print(
            f"  [Insight] Non-Player NPC Reject: {calls_per_fr:.1f} calls/player-frame "
            f"({npc['mean_per_call_us'] * 1000.0:.1f} ns/call, {npc['mean_per_frame_us']:.2f} us/frame cumulative across worker threads)"
        )
    return 0


def cmd_markdown(args: argparse.Namespace) -> int:
    data = load_json(Path(args.json_path))
    base_map: dict[str, dict[str, Any]] = {}
    if args.baseline:
        base_data = load_json(Path(args.baseline))
        base_map = {b["id"]: b for b in base_data.get("benchmarks", [])}

    meta = data.get("metadata", {})
    budget_us = float(data.get("budget_us", 300.0))
    lines = [
        "# OSF Locomotion Performance Profiling Audit",
        "",
        f"- **CPU:** `{meta.get('cpu_brand', '?')}`",
        f"- **Build:** `{meta.get('build_config', '?')}` (`{meta.get('compiler', '?')}`)",
        f"- **Assets:** Holstered `{meta.get('holstered_clips', 0)}` clips / `{meta.get('holstered_frames', 0)}` frames; "
        f"Combat `{meta.get('combat_clips', 0)}` clips / `{meta.get('combat_frames', 0)}` frames",
        f"- **Rig:** `{meta.get('skeleton_joints', 0)}` ozz joints, `{meta.get('driven_bones', 0)}` driven bones",
        f"- **Frame Budget:** `{budget_us:.0f} us` (`{budget_us / 1000.0:.2f} ms`)",
        "",
    ]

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
            lines.append("| Stage | Calls | Mean/Frame (us) | Mean/Call (us) | p95/Call (us) | p99/Call (us) | Share |")
            lines.append("|---|---:|---:|---:|---:|---:|---:|")
            for r in sorted(rows, key=lambda x: x["mean_per_frame_us"], reverse=True):
                lines.append(
                    f"| `{r['stage']}` | {r['calls']} | {r['mean_per_frame_us']:.3f} | "
                    f"{r['mean_per_call_us']:.3f} | {r['p95_call_us']:.3f} | {r['p99_call_us']:.3f} | {r['pct_of_total']:.1f}% |"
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
        lines.append("| Suite / Benchmark | p50 (us) | p95 (us) | p99 (us) | Budget % | vs Baseline | Notes |")
        lines.append("|---|---:|---:|---:|---:|---:|---|")
    else:
        lines.append("| Suite / Benchmark | p50 (us) | p95 (us) | p99 (us) | Budget % | Notes |")
        lines.append("|---|---:|---:|---:|---:|---|")

    for b in data.get("benchmarks", []):
        bdg = "startup" if b.get("is_startup") else f"{b.get('budget_pct', 0.0):.2f}%"
        if base_map:
            prev = base_map.get(b["id"])
            if prev and prev["p50_us"] > 1e-9:
                dpct = ((b["p50_us"] - prev["p50_us"]) / prev["p50_us"]) * 100.0
                diff_str = f"{dpct:+.1f}%"
            else:
                diff_str = "new"
            lines.append(
                f"| `{b['id']}` | {b['p50_us']:.3f} | {b['p95_us']:.3f} | {b['p99_us']:.3f} | {bdg} | {diff_str} | {b.get('detail', '')} |"
            )
        else:
            lines.append(
                f"| `{b['id']}` | {b['p50_us']:.3f} | {b['p95_us']:.3f} | {b['p99_us']:.3f} | {bdg} | {b.get('detail', '')} |"
            )

    text = "\n".join(lines) + "\n"
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
        print(f"Wrote Markdown report -> {args.out}")
    else:
        print(text)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="OSF Locomotion Performance Bench Analyzer")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_rep = sub.add_parser("report", help="Print formatted hotspot & pipeline report from bench JSON")
    p_rep.add_argument("json_path", help="Path to benchmark JSON output")
    p_rep.add_argument("--top", type=int, default=20, help="Number of top hotspots to show")

    p_diff = sub.add_parser("diff", help="Compare two bench JSON files (before vs after)")
    p_diff.add_argument("before", help="Baseline JSON path")
    p_diff.add_argument("after", help="New JSON path")
    p_diff.add_argument("--threshold", type=float, default=5.0, help="Significance threshold (%%)")
    p_diff.add_argument("--only-changed", action="store_true", help="Only print rows outside +/-threshold")
    p_diff.add_argument("--fail-on-regression", action="store_true", help="Exit 1 if any benchmark regresses >= threshold")

    p_in = sub.add_parser("ingame", help="Analyze in-game RuntimeProfiler perf_*.json capture")
    p_in.add_argument("json_path", help="Path to in-game perf_*.json")
    p_in.add_argument("--budget-us", type=float, default=300.0, help="Frame budget in microseconds")

    p_md = sub.add_parser("markdown", help="Generate Markdown audit report from bench JSON")
    p_md.add_argument("json_path", help="Path to benchmark JSON")
    p_md.add_argument("--baseline", default="", help="Optional baseline JSON for diff column")
    p_md.add_argument("--out", default="", help="Output .md path (prints to stdout if omitted)")

    args = parser.parse_args()
    if args.cmd == "report":
        return cmd_report(args)
    if args.cmd == "diff":
        return cmd_diff(args)
    if args.cmd == "ingame":
        return cmd_ingame(args)
    if args.cmd == "markdown":
        return cmd_markdown(args)
    return 2


if __name__ == "__main__":
    sys.exit(main())
