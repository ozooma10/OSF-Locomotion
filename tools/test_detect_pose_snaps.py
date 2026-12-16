#!/usr/bin/env python3
"""Unit tests for tools/detect_pose_snaps.py using synthetic OSFB v1 traces."""

from __future__ import annotations

import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import detect_pose_snaps as dps


def make_synthetic_trace(frames_spec: list[dict], out_path: Path) -> Path:
    bone_names = list(dps.TRACKED_PARENTS.keys())
    stage_names = ["PostBlend", "PostWarp", "PostIK", "FinalWorld"]
    header = bytearray(dps.HEADER_SIZE)
    dps.HEADER_PREFIX_STRUCT.pack_into(
        header, 0, dps.MAGIC, dps.VERSION, dps.BONE_COUNT, dps.STAGE_COUNT, len(frames_spec), dps.FRAME_SIZE, 0, 0
    )
    off = 32
    for i, nm in enumerate(bone_names):
        b = nm.encode("ascii")[:23]
        header[off + i * 24 : off + i * 24 + len(b)] = b
    off += dps.BONE_COUNT * 24
    for i, nm in enumerate(stage_names):
        b = nm.encode("ascii")[:15]
        header[off + i * 16 : off + i * 16 + len(b)] = b

    payload = bytearray(header)
    all_mask = (1 << dps.BONE_COUNT) - 1
    base_flags = dps.FLAG_MM_ACTIVE | dps.FLAG_HAS_STAGE0 | dps.FLAG_HAS_STAGE1 | dps.FLAG_HAS_STAGE2 | dps.FLAG_HAS_STAGE3

    for idx, spec in enumerate(frames_spec):
        dt_w = spec.get("wall_dt", 1.0 / 60.0)
        dt_s = spec.get("sim_dt", 1.0 / 60.0)
        root_pos = spec.get("root_pos", (0.0, idx * 0.05, 0.0))
        root_rot = (0.0, 0.0, 0.0, 1.0)
        flags = spec.get("flags", base_flags)
        meta = dps.FRAME_META_STRUCT.pack(
            spec.get("time_s", idx / 60.0),
            idx,
            0,
            flags,
            spec.get("clip", 38),
            dt_w,
            dt_s,
            dt_s,
            float(idx) * 0.5,
            spec.get("play_rate", 1.0),
            3.83,
            3.83,
            3.83,
            3.83,
            0.0,
            0.0,
            0.0,
            0.0,
            spec.get("off_x", 0.0),
            spec.get("off_y", 0.0),
            0.0,
            spec.get("stride", 1.0),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
            root_pos[0], root_pos[1], root_pos[2],
            root_rot[0], root_rot[1], root_rot[2], root_rot[3],
            all_mask, all_mask, all_mask, all_mask,
            1,
            255,
            1,
            2,
            idx + 1,
            spec.get("replays", 0),
        )
        stages = []
        for s in range(dps.STAGE_COUNT):
            for b, bname in enumerate(bone_names):
                pos = list(spec.get(f"s{s}_{bname}_pos", (0.0, 0.0, 0.95 if bname in ("com", "c_hips") else 0.1)))
                rot = list(spec.get(f"s{s}_{bname}_rot", (0.0, 0.0, 0.0, 1.0)))
                if s == dps.STAGE_FINAL_WORLD and f"s{s}_{bname}_pos" not in spec:
                    # Default FinalWorld matches PostIK + actor root cleanly
                    ik_p = spec.get(f"s2_{bname}_pos", (0.0, 0.0, 0.95 if bname in ("com", "c_hips") else 0.1))
                    ik_r = spec.get(f"s2_{bname}_rot", (0.0, 0.0, 0.0, 1.0))
                    wp, wr = dps.transform_actor_to_world(root_pos, root_rot, 1.0, ik_p, ik_r)
                    pos = list(wp)
                    rot = list(wr)
                stages.extend(pos)
                stages.extend(rot)
        payload.extend(meta)
        payload.extend(dps.STAGE_FLOATS_STRUCT.pack(*stages))

    out_path.write_bytes(payload)
    return out_path


class DetectPoseSnapsTests(unittest.TestCase):
    def test_clean_motion_reports_zero_snaps(self):
        with tempfile.TemporaryDirectory() as td:
            specs = [{"time_s": i / 60.0} for i in range(20)]
            path = make_synthetic_trace(specs, Path(td) / "clean.bin")
            trace = dps.read_bone_trace(path)
            rep = dps.analyze_bone_trace(trace, {38: "M_Relaxed_Run_Loop_F"}, {})
            self.assertEqual(rep["event_count"], 0)
            self.assertFalse(rep["pacing"]["alternating_judder"])
            self.assertLess(rep["compose_integrity"]["max_pos_err_cm"], 1e-4)

    def test_attributes_postwarp_hip_snap_and_postik_foot_snap(self):
        with tempfile.TemporaryDirectory() as td:
            specs = [{"time_s": i / 60.0} for i in range(12)]
            # Inject a 6 cm PostWarp hip jump on frame 5 (PostBlend stays smooth)
            specs[5]["s1_c_hips_pos"] = (0.0, 0.06, 0.95)
            specs[5]["s2_c_hips_pos"] = (0.0, 0.06, 0.95)
            # Inject a 25 deg PostIK knee hinge snap on frame 8 (PostWarp stays identity)
            ang = math.radians(25.0)
            q25 = (math.sin(ang / 2.0), 0.0, 0.0, math.cos(ang / 2.0))
            specs[8]["s2_l_calf_rot"] = q25
            path = make_synthetic_trace(specs, Path(td) / "snaps.bin")
            trace = dps.read_bone_trace(path)
            rep = dps.analyze_bone_trace(trace, {38: "M_Relaxed_Run_Loop_F"}, {})

            hip_events = [e for e in rep["events"] if e.frame_idx == 5 and e.bone == "c_hips"]
            self.assertTrue(hip_events, "Expected c_hips snap event at frame 5")
            self.assertTrue(any("PostWarp" in e.blame_stage for e in hip_events))

            knee_events = [e for e in rep["events"] if e.frame_idx == 8 and e.bone == "l_calf" and e.kind == "local_hinge_jump"]
            self.assertTrue(knee_events, "Expected l_calf local hinge snap at frame 8")
            self.assertIn("PostIK", knee_events[0].blame_stage)

    def test_detects_alternating_judder_and_compose_overwrite(self):
        with tempfile.TemporaryDirectory() as td:
            specs = []
            t = 0.0
            for i in range(16):
                wdt = 0.008 if (i % 2 == 0) else 0.019
                t += wdt
                specs.append({"time_s": t, "wall_dt": wdt, "sim_dt": 0.0135, "replays": 1 if i == 4 else 0})
            # Corrupt FinalWorld l_foot by +3 cm on frame 10
            specs[10]["s3_l_foot_pos"] = (0.03, 10 * 0.05, 0.10)
            path = make_synthetic_trace(specs, Path(td) / "judder.bin")
            trace = dps.read_bone_trace(path)
            rep = dps.analyze_bone_trace(trace, {38: "M_Relaxed_Run_Loop_F"}, {})
            self.assertTrue(rep["pacing"]["alternating_judder"])
            self.assertEqual(rep["pacing"]["duplicate_replays"], 1)
            self.assertGreater(rep["pacing"]["dt_mismatch_over_35pct"], 8)
            mismatch = [e for e in rep["events"] if e.kind == "compose_mismatch" and e.bone == "l_foot"]
            self.assertTrue(mismatch)
            self.assertAlmostEqual(mismatch[0].value, 3.0, places=2)

    def test_detects_stage_injected_snaps_and_sim_root_kinks(self):
        with tempfile.TemporaryDirectory() as td:
            specs = [{"time_s": i / 60.0} for i in range(12)]
            # Inject a 5 cm PostIK-only knee kink on frame 6 (PostWarp stays smooth)
            specs[6]["s2_r_calf_pos"] = (0.0, -0.05, 0.40)
            # Inject a 15 deg PostWarp-only head whip on frame 8
            ang = math.radians(15.0)
            q15 = (0.0, 0.0, math.sin(ang / 2.0), math.cos(ang / 2.0))
            specs[8]["s1_c_head_rot"] = q15
            specs[8]["s2_c_head_rot"] = q15
            # Inject a real 4 cm actorRoot sim_dt kink on frame 4
            specs[4]["root_pos"] = (0.0, 4 * 0.05 + 0.04, 0.0)
            path = make_synthetic_trace(specs, Path(td) / "injected.bin")
            trace = dps.read_bone_trace(path)
            rep = dps.analyze_bone_trace(trace, {38: "M_Relaxed_Run_Loop_F"}, {})

            self.assertGreaterEqual(rep["stage_injected"]["ik_added_kinks"], 1)
            self.assertGreaterEqual(rep["stage_injected"]["stage_added_rot_snaps"], 1)
            self.assertGreaterEqual(rep["pacing"]["actor_root_sim_kinks_over_1_5cm"], 1)
            self.assertTrue(any(e.kind == "ik_added_kink" and e.bone == "r_calf" for e in rep["events"]))
            self.assertTrue(any(e.kind == "stage_added_rot" and e.bone == "c_head" for e in rep["events"]))


if __name__ == "__main__":
    unittest.main()
