import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from compare import ACTIONS, MODES, ROW, check_centers, driver_hash, hash_file, measure, read_inputs, report, sustained


def fixture(action):
    hz = 1_000_000
    times = np.arange(-1.704, 2.17, .008)
    r = np.zeros(len(times), dtype=ROW)
    r["tick"] = np.rint((times + 2) * hz)
    r["y"] = 4 * np.clip(times + 1.4, 0, 1.4)
    hold = 0 if action == "jog" else 1.3
    if action == "jog":
        # 4 m/s slowing linearly over 300 ms.
        t = np.clip(times, 0, .3)
        r["y"] += 4*t - (2/.3)*t**2
    elif action == "right":
        r["x"] = 4 * np.clip(times, 0, hold)
    else:
        r["y"] -= 4 * np.clip(times - .25, 0, hold - .25)
    return r, hz, {"action": action, "trial": 1, "start": 600000, "change": 2000000 if hold else 0,
                   "release": round((2 + hold) * hz)}


class CourseTest(unittest.TestCase):
    def test_centering_uses_last_sample_before_each_return(self):
        rows = np.zeros(3, dtype=ROW)
        rows["tick"] = [100, 200, 300]
        rows["x"], rows["y"] = -9, 12
        legs = [dict(action="return", start=150, trial=1), dict(action="return", start=300, trial=2)]
        check_centers(rows, legs)
        rows["y"][1] = 20
        with self.assertRaisesRegex(ValueError, "trial 2 outside clear lane"):
            check_centers(rows, legs)

    def test_rejects_mixed_lane_alignment(self):
        captures = [dict(mode=mode, game="244", fixture="same", probe="same", harness="same",
                         driver="same", aligned=(mode == "Vanilla")) for mode in MODES]
        with tempfile.TemporaryDirectory() as tmp, self.assertRaisesRegex(ValueError, "mismatched aligned"):
            report(captures, Path(tmp) / "review")
        for capture in captures:
            capture["centered"], capture["aligned"] = capture["aligned"], True
        with tempfile.TemporaryDirectory() as tmp, self.assertRaisesRegex(ValueError, "mismatched centered"):
            report(captures, Path(tmp) / "review")

    def test_relay_requires_matching_run_and_driver(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            sha = hash_file(Path(__file__).resolve().parents[1] / "MovementInput.cs")
            source = dict(path="tools/workbench/MovementInput.cs", rawSha256=sha)
            job = dict(id=folder.name, resultSummary=dict(id="run"), files=[source])
            manifest = folder / "job.json"
            manifest.write_text(json.dumps(job))
            self.assertEqual(driver_hash(folder, "run"), sha)
            with self.assertRaisesRegex(ValueError, "wrong cloud run"):
                driver_hash(folder, "other")
            for files in ([], [source, source], [dict(source, rawSha256="0" * 64)]):
                manifest.write_text(json.dumps(dict(job, files=files)))
                with self.assertRaisesRegex(ValueError, "input driver"):
                    driver_hash(folder, "run")

    def test_known_brake(self):
        result = measure(*fixture("jog"))
        self.assertAlmostEqual(result["stop_cm"], 60, delta=.1)
        self.assertAlmostEqual(result["stop_ms"], 260, delta=6)
        self.assertAlmostEqual(result["approach_mps"], 4, delta=.01)

    def test_strafe_vs_rotation(self):
        r, hz, leg = fixture("right")
        result = measure(r, hz, leg)
        self.assertAlmostEqual(result["facing167_deg"], 0)
        self.assertAlmostEqual(result["travel167_deg"], 90, delta=.01)
        r["yaw"] = (np.clip((r["tick"] - 2e6)/1e5, 0, 1) * math.pi/2 + 6.) % (2 * math.pi) - math.pi
        self.assertAlmostEqual(measure(r, hz, leg)["facing167_deg"], 90, delta=.01)

    def test_reversal_and_spurious_crossing(self):
        self.assertAlmostEqual(measure(*fixture("reverse"))["reverse_ms"], 215, delta=5)
        self.assertEqual(sustained([True] + [False] * 9 + [True] * 25), 50)

    def test_incomplete_right_turn_reports_the_missed_threshold(self):
        r, hz, leg = fixture("right")
        r["y"] += r["x"] / math.tan(math.radians(76))
        with self.assertRaisesRegex(ValueError, r"80 degree right turn .*peak 76\.0.*60 ms"):
            measure(r, hz, leg)

    def test_discontinuity_and_missing_markers(self):
        r, hz, leg = fixture("jog")
        with self.assertRaisesRegex(ValueError, "gap"):
            measure(r[abs(r["tick"] - 2e6) > 50000], hz, leg)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "inputs.csv"
            path.write_text("trial,action,start,change,release\n")
            with self.assertRaisesRegex(ValueError, "missing"):
                read_inputs(path, hz)

    def test_complete_prefix_only(self):
        lines = ["trial,action,start,change,release", "0,lead,1000,0,3400"]
        start = 4400
        for trial in range(1, 4):
            for action, first, second in zip(ACTIONS, [1950, 700, 1400, 1400, 1400, 1250],
                                             [0, 0, 0, 1620, 1250, 1400], strict=True):
                change = start + first if second else 0
                release = start + first + second
                lines.append(f"{trial},{action},{start},{change},{release}")
                start = release + 950
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "inputs.csv"
            path.write_text("\n".join(lines))
            self.assertEqual(len(read_inputs(path, 1000, first=3)), 19)
            with self.assertRaisesRegex(ValueError, "missing"):
                read_inputs(path, 1000)
            path.write_text("\n".join(lines[:-1]))
            with self.assertRaisesRegex(ValueError, "missing"):
                read_inputs(path, 1000, first=3)


if __name__ == "__main__":
    unittest.main()
