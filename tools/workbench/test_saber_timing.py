import json
from pathlib import Path
import tempfile
import unittest

from saber_timing import HEADER, ROW, blade_samples, match_frames, recording, rescore, score, trials, wrist_trigger


def pose(time, code):
    return ROW.pack(time, 0, time, code, 0, float(code), int(code > 0), b"", b"")


class SaberTimingTest(unittest.TestCase):
    def test_adjacent_values_and_changed_move(self):
        rows = [pose(i, code) for i, code in enumerate((-1, 11, 0, 18, 11, 11, 12, 2))]
        events, _ = recording(HEADER.pack(1, len(rows), 0, 1) + b"".join(rows), {11: "one", 12: "two"})
        self.assertEqual([(t, v) for t, key, v in events if key == "tailInt"], [(4, "one"), (6, "two")])

    def test_dropped_or_short_capture(self):
        for raw in (HEADER.pack(1, 1, 1, 1) + pose(10, 0), HEADER.pack(1, 1, 0, 1)):
            with self.assertRaises(ValueError):
                recording(raw, {})

    def test_repeated_or_late_triggers_cannot_cross_a_hit(self):
        self.assertEqual(match_frames([10, 20, 30], [30, 40]), [10])
        self.assertEqual(match_frames([10, 21, 51], [20, 50]), [10, 29])
        self.assertEqual(match_frames([10], [1_100_000]), [])
        rows = [dict(kind="light", frames_us=[100], signals={"start": [[10, ""], [20, ""]]}),
                dict(kind="rapid", frames_us=[], signals={"start": [[2, ""]]}),
                dict(kind="gun", frames_us=[], signals={"start": [[5, ""]]}),
                dict(kind="power", frames_us=[111], signals={})]
        result = score(rows)["start"]
        self.assertEqual([result[k] for k in ("matched", "missed", "extra", "controls")], [1, 1, 2, 1])

    def test_wrist_needs_two_observations_and_a_fresh_baseline(self):
        samples = [(i * 10000, (x, 0, 0)) for i, x in enumerate([0, .13, .08, .2, .3])]
        self.assertEqual(wrist_trigger(samples, 5000), 40000)
        with self.assertRaisesRegex(ValueError, "Gap"):
            wrist_trigger([*samples[:2], (80000, (.2, 0, 0))], 5000)

    def test_archive_formats_filter_player_and_keep_retries(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "BladeSweepProbe.csv").write_text(
                "S,240,4,00000014,1,0,1.0,0\nS,220,3,00000014,0\nS,180,2,FF000001,1\nS,150,1,00000014,1\n")
            self.assertEqual(blade_samples(folder)[0], [150, 240])
            (folder / "FightProbe.log").write_text(
                "[Limb] trial light at=100\n[Limb] act actor=00000014 action=0 accepted=true\n"
                "[Limb] trial end at=200\n[Limb] trial light at=210\n[Limb] trial end at=300\n")
            self.assertEqual([row[3] for row in trials(folder)], [["true"], []])

    def test_partial_run_preserves_timing_and_reports_missing_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "clips.json").write_text(json.dumps({"moves": {"light1": {"code": 11}}}))
            (folder / "FightProbe.log").write_text(
                "[Limb] trial light/1 at=10000\n[Limb] act actor=00000014 action=0 accepted=true\n"
                "[Limb] shot\n[Limb] trial end at=310000\n")
            samples = ["P," + str(t) + ",1,00000014," + ",".join(["0"] * 43)
                       for t in range(0, 311000, 10000)]
            (folder / "BladeSweepProbe.csv").write_text("\n".join([*samples, "S,240000,1,00000014,1\n"]))
            rows = [pose(t, 11 if t > 40000 else 0) for t in range(0, 310000, 20000)]
            rows.append(ROW.pack(12000, 1, 0, 0, 0, 0, 0, b"AttackStart", b""))
            rows.append(ROW.pack(45000, 2, 0, 0, 0, 0, 0, b"AssignVariable", b"bTailAttack=11"))
            (folder / "swings.bin").write_bytes(HEADER.pack(1, len(rows), 0, 1) + b"".join(rows))
            result = rescore(folder)
            self.assertTrue(any("gun" in issue for issue in result["issues"]))
            self.assertEqual(result["signals"]["notify/attackstart"]["single_onset_ms"]["median"], 2)
            self.assertEqual(result["signals"]["sink/move"]["lead_ms"]["min"], 195)
            self.assertEqual(result["signals"]["tailInt"]["lead_ms"]["min"], 180)
