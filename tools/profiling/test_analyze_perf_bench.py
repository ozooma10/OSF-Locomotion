#!/usr/bin/env python3
"""Unit tests for tools/analyze_perf_bench.py (offline/in-game report, A/B diff, findings, HTML, Markdown)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
ANALYZER = REPO_ROOT / "tools" / "analyze_perf_bench.py"


def make_offline_bench(p50_search: float, allocs_search: float = 0.0, e2e_p50: float = 120.0) -> dict:
    return {
        "schema_version": 2,
        "kind": "offline_perf_bench",
        "budget_us": 300.0,
        "metadata": {
            "build_config": "ReleaseDbg",
            "compiler": "MSVC",
            "cpu_brand": "Test CPU",
            "git_commit": "abc1234",
            "git_dirty": False,
            "timestamp_utc": "2026-12-10T20:00:00Z",
            "label": "test",
            "alloc_hooks": True,
            "qpc_freq_mhz": 10.0,
            "holstered_clips": 170,
            "holstered_frames": 20440,
            "combat_clips": 296,
            "combat_frames": 32902,
            "skeleton_joints": 120,
            "driven_bones": 66,
            "memory": {
                "holstered_mmdb_bytes": 4_000_000,
                "holstered_soa_index_bytes": 2_000_000,
                "holstered_ozz_bytes": 12_000_000,
                "combat_mmdb_bytes": 6_000_000,
                "combat_soa_index_bytes": 3_000_000,
                "combat_ozz_bytes": 18_000_000,
                "working_set_mb": 128.5,
                "peak_working_set_mb": 140.0,
                "private_bytes_mb": 110.0,
            },
        },
        "benchmarks": [
            {
                "id": "matching/Search_Run",
                "suite": "matching",
                "name": "Search_Run",
                "is_startup": False,
                "samples": 41,
                "batch_iters": 10,
                "total_iters": 410,
                "work_units": 1.0,
                "unit_label": "query",
                "min_us": p50_search * 0.9,
                "p50_us": p50_search,
                "mean_us": p50_search * 1.02,
                "p90_us": p50_search * 1.1,
                "p95_us": p50_search * 1.15,
                "p99_us": p50_search * 1.25,
                "max_us": p50_search * 1.4,
                "stddev_us": 0.5,
                "cycles_per_op": 50000.0,
                "allocs_per_op": allocs_search,
                "alloc_bytes_per_op": allocs_search * 256.0,
                "total_allocs": int(allocs_search * 410),
                "total_alloc_bytes": int(allocs_search * 410 * 256),
                "ops_per_sec": 1e6 / p50_search,
                "ns_per_unit": p50_search * 1000.0,
                "budget_pct": (p50_search / 300.0) * 100.0,
                "detail": "synthetic",
            },
            {
                "id": "pipeline_e2e/E2E_Holstered_Run_SearchFrame",
                "suite": "pipeline_e2e",
                "name": "E2E_Holstered_Run_SearchFrame",
                "is_startup": False,
                "samples": 240,
                "batch_iters": 1,
                "total_iters": 240,
                "work_units": 1.0,
                "unit_label": "frame",
                "min_us": e2e_p50 * 0.9,
                "p50_us": e2e_p50,
                "mean_us": e2e_p50 * 1.03,
                "p90_us": e2e_p50 * 1.1,
                "p95_us": e2e_p50 * 1.2,
                "p99_us": e2e_p50 * 1.35,
                "max_us": e2e_p50 * 1.5,
                "stddev_us": 2.0,
                "cycles_per_op": 300000.0,
                "allocs_per_op": 0.0,
                "alloc_bytes_per_op": 0.0,
                "total_allocs": 0,
                "total_alloc_bytes": 0,
                "ops_per_sec": 1e6 / e2e_p50,
                "ns_per_unit": e2e_p50 * 1000.0,
                "budget_pct": (e2e_p50 / 300.0) * 100.0,
                "detail": "search-due",
            },
        ],
        "pipeline_stages": [
            {
                "workload": "Holstered_600f_10s",
                "stage": "05_MotionMatcherSearch",
                "calls": 120,
                "total_frames": 600,
                "total_us": p50_search * 120,
                "mean_per_frame_us": p50_search * 0.2,
                "mean_per_call_us": p50_search,
                "p50_call_us": p50_search,
                "p95_call_us": p50_search * 1.15,
                "p99_call_us": p50_search * 1.25,
                "max_call_us": p50_search * 1.4,
                "pct_of_total": 35.0,
                "total_allocs": 0,
                "total_alloc_bytes": 0,
                "allocs_per_frame": 0.0,
                "alloc_bytes_per_frame": 0.0,
            }
        ],
        "ablation": [
            {"feature": "BASELINE (All Features ON)", "mean_frame_us": e2e_p50, "p95_frame_us": e2e_p50 * 1.2, "p99_frame_us": e2e_p50 * 1.35, "delta_us": 0.0, "delta_pct": 0.0, "allocs_per_frame": 0.0, "alloc_bytes_per_frame": 0.0},
            {"feature": "MotionMatcher::Search", "mean_frame_us": e2e_p50 - 20.0, "p95_frame_us": e2e_p50, "p99_frame_us": e2e_p50 * 1.1, "delta_us": 20.0, "delta_pct": (20.0 / e2e_p50) * 100.0, "allocs_per_frame": 0.0, "alloc_bytes_per_frame": 0.0},
        ],
    }


def make_ingame_profile(player_mean: float, ray_mean: float, self_allocs: float = 0.0) -> dict:
    return {
        "schema_version": 2,
        "kind": "ingame_runtime_profile",
        "metadata": {
            "plugin": "OSF Locomotion",
            "mode": "trace",
            "label": "new-atlantis",
            "reason": "ipc-dump",
            "started_at_utc": "2026-12-10T20:00:00Z",
            "build_id": "deadbeef-1",
            "cpu_brand": "Test CPU",
            "qpc_freq_mhz": 10.0,
            "dev_telemetry": False,
            "alloc_hooks": True,
            "working_set_mb": 4200.0,
            "peak_working_set_mb": 4350.0,
            "private_bytes_mb": 4100.0,
        },
        "session_duration_sec": 12.0,
        "player_frames": 720,
        "player_mean_total_us": player_mean,
        "player_p95_total_us": player_mean * 1.4,
        "player_p99_total_us": player_mean * 1.8,
        "orig_compose_mean_us": 45.0,
        "frame_stats": {
            "player_p50_us": player_mean * 0.95,
            "player_max_us": player_mean * 2.5,
            "player_hist_p95_us": player_mean * 1.5,
            "player_hist_p99_us": player_mean * 2.0,
            "spikes_over_300us": 3,
            "spikes_over_500us": 1,
            "spikes_over_1000us": 0,
            "total_allocs_per_frame": self_allocs,
            "total_alloc_bytes_per_frame": self_allocs * 128.0,
            "wall_frames": 720,
            "wall_gap_frames": 0,
            "wall_fps_mean": 60.0,
            "wall_p50_ms": 16.5,
            "wall_p95_ms": 18.2,
            "wall_p99_ms": 20.1,
        },
        "trace_meta": {
            "ring_capacity": 131072,
            "total_events": 12000,
            "exported_events": 12000,
            "ring_wrapped": False,
            "torn_events": 0,
            "marker_count": 1,
        },
        "boot_ms": {
            "HolsteredMmdb": 10.0,
            "HolsteredGlbs": 35.0,
            "AdditiveTables": 2.0,
            "CombatMmdb": 14.0,
            "CombatGlbs": 48.0,
        },
        "stages": [
            {
                "name": "Hook_ModelNode_PlayerTotal",
                "group": "hook",
                "calls": 720,
                "total_us": player_mean * 720,
                "self_total_us": 8.0 * 720,
                "mean_per_frame_us": player_mean,
                "self_mean_per_frame_us": 8.0,
                "mean_per_call_us": player_mean,
                "self_mean_per_call_us": 8.0,
                "min_us": player_mean * 0.7,
                "p50_us": player_mean * 0.95,
                "p95_us": player_mean * 1.4,
                "p99_us": player_mean * 1.8,
                "max_us": player_mean * 2.5,
                "pct_of_player_total": 100.0,
                "self_pct_of_player_total": (8.0 / player_mean) * 100.0,
                "allocs": int(self_allocs * 720),
                "alloc_bytes": int(self_allocs * 720 * 128),
                "self_allocs": 0,
                "self_alloc_bytes": 0,
                "allocs_per_frame": self_allocs,
                "self_allocs_per_frame": 0.0,
                "alloc_bytes_per_frame": self_allocs * 128.0,
                "self_alloc_bytes_per_frame": 0.0,
            },
            {
                "name": "Driver_TerrainFootRays",
                "group": "driver_ray",
                "calls": 720,
                "total_us": ray_mean * 720,
                "self_total_us": ray_mean * 720,
                "mean_per_frame_us": ray_mean,
                "self_mean_per_frame_us": ray_mean,
                "mean_per_call_us": ray_mean,
                "self_mean_per_call_us": ray_mean,
                "min_us": ray_mean * 0.6,
                "p50_us": ray_mean,
                "p95_us": ray_mean * 1.3,
                "p99_us": ray_mean * 1.6,
                "max_us": ray_mean * 2.2,
                "pct_of_player_total": (ray_mean / player_mean) * 100.0,
                "self_pct_of_player_total": (ray_mean / player_mean) * 100.0,
                "allocs": int(self_allocs * 720),
                "alloc_bytes": int(self_allocs * 720 * 128),
                "self_allocs": int(self_allocs * 720),
                "self_alloc_bytes": int(self_allocs * 720 * 128),
                "allocs_per_frame": self_allocs,
                "self_allocs_per_frame": self_allocs,
                "alloc_bytes_per_frame": self_allocs * 128.0,
                "self_alloc_bytes_per_frame": self_allocs * 128.0,
            },
        ],
        "threads": [
            {"os_tid": 1234, "name": "AnimationWorker(Player)", "calls": 1440, "player_frames": 720, "root_total_us": player_mean * 720, "mean_per_player_frame_us": player_mean}
        ],
        "worst_frames": [
            {"frame": 42, "offset_sec": 0.7, "plugin_us": player_mean * 2.5, "orig_compose_us": 50.0, "allocs": 0, "alloc_bytes": 0, "os_tid": 1234}
        ],
        "markers": [{"offset_sec": 5.0, "os_tid": 1234, "label": "sprint-turn"}],
    }


class AnalyzePerfBenchTest(unittest.TestCase):
    def run_cli(self, *args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, str(ANALYZER), *args],
            capture_output=True,
            text=True,
            check=False,
        )

    def test_offline_report_diff_and_html(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            before = d / "before.json"
            after = d / "after.json"
            html_out = d / "diff.html"
            md_out = d / "audit.md"
            before.write_text(json.dumps(make_offline_bench(40.0, allocs_search=2.0, e2e_p50=150.0)), encoding="utf-8")
            after.write_text(json.dumps(make_offline_bench(20.0, allocs_search=0.0, e2e_p50=110.0)), encoding="utf-8")

            r_rep = self.run_cli("report", str(before))
            self.assertEqual(r_rep.returncode, 0, r_rep.stderr)
            self.assertIn("HOT_ALLOC", r_rep.stdout)

            r_diff = self.run_cli("diff", str(before), str(after), "--fail-on-regression", f"--html={html_out}")
            self.assertEqual(r_diff.returncode, 0, r_diff.stderr)
            self.assertIn("FASTER", r_diff.stdout)
            self.assertIn("Feature Ablation Diff", r_diff.stdout)
            self.assertIn("Runtime Memory Footprint Diff", r_diff.stdout)
            self.assertTrue(html_out.is_file())
            html_text = html_out.read_text(encoding="utf-8")
            self.assertIn("OSF Locomotion Performance Dashboard", html_text)
            self.assertIn("Search_Run", html_text)

            r_reg = self.run_cli("diff", str(after), str(before), "--fail-on-regression")
            self.assertEqual(r_reg.returncode, 1)
            self.assertIn("SLOWER", r_reg.stdout)

            r_md = self.run_cli("markdown", str(after), f"--baseline={before}", f"--out={md_out}")
            self.assertEqual(r_md.returncode, 0, r_md.stderr)
            self.assertIn("ALLOC_CLEAN", md_out.read_text(encoding="utf-8"))

    def test_ingame_report_live_diff_and_html(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            before = d / "perf_before.json"
            after = d / "perf_after.json"
            html_out = d / "live_diff.html"
            before.write_text(json.dumps(make_ingame_profile(180.0, 70.0, self_allocs=1.5)), encoding="utf-8")
            after.write_text(json.dumps(make_ingame_profile(120.0, 40.0, self_allocs=0.0)), encoding="utf-8")

            r_in = self.run_cli("ingame", str(before))
            self.assertEqual(r_in.returncode, 0, r_in.stderr)
            self.assertIn("HOT_ALLOC", r_in.stdout)
            self.assertIn("RAYCAST_DOMINANT", r_in.stdout)
            self.assertIn("Top Worst Player Spike Frames", r_in.stdout)

            r_diff = self.run_cli("diff", str(before), str(after), "--fail-on-regression", f"--html={html_out}")
            self.assertEqual(r_diff.returncode, 0, r_diff.stderr)
            self.assertIn("IN-GAME RUNTIME PROFILE A/B DIFF", r_diff.stdout)
            self.assertIn("FASTER", r_diff.stdout)
            self.assertTrue(html_out.is_file())
            self.assertIn("Driver_TerrainFootRays", html_out.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
