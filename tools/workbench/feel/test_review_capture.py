import unittest

import numpy as np

from compare import ROW
from review_capture import check_run, lateral, timing


class ReviewTest(unittest.TestCase):
    def test_build_and_cleanup(self):
        modules = {"OSF Locomotion.dll": "rc3"}
        run = dict(outcome="passed", temporaryCleanup={"status": "removed"}, releaseSha256="rc3",
                   scenario="LocomotionReviewGymResponsive",
                   feel=dict(preset="Responsive", course="Gym", modules=modules))
        self.assertEqual(check_run(run)[0], "gym")
        modules["OSF Locomotion.dll"] = "other"
        with self.assertRaisesRegex(ValueError, "wrong release"):
            check_run(run)
        modules["OSF Locomotion.dll"] = "rc3"
        modules["OSF Parkour.dll"] = "dev"
        with self.assertRaisesRegex(ValueError, "unexpected Parkour"):
            check_run(run)
        run["feel"]["course"] = "Parkour"
        run["scenario"] = "LocomotionReviewParkourResponsive"
        with self.assertRaisesRegex(ValueError, "wrong Parkour build"):
            check_run(run)
        run["parkourSha256"] = "dev"
        self.assertEqual(check_run(run)[0], "parkour")
        run["temporaryCleanup"]["status"] = "pending"
        with self.assertRaisesRegex(ValueError, "cleanup"):
            check_run(run)

    def test_clock(self):
        values = timing(np.array([0, 8, 17, 69, 77]), 1000)
        self.assertEqual(values["over_50ms"], 1)
        self.assertAlmostEqual(values["median_ms"], 8.5)
        with self.assertRaises(ValueError):
            timing(np.array([0, 8, 8]), 1000)

    def test_lateral_coverage(self):
        inputs = []
        samples = []
        for sprint in ("False", "True"):
            for gap in (0, 24, 48):
                for first in "AD":
                    start = 1000 + 4000 * len(inputs)
                    change = start + 920 + gap
                    inputs.append(dict(first=first, sprint=sprint, gap=gap, start=start, up=start+920,
                                       change=change, release=change+1250))
                    ticks = np.arange(start - 352, change + 2120, 8)
                    row = np.zeros(len(ticks), dtype=ROW)
                    row["tick"] = ticks
                    row["x"] = (.004 if first == "D" else -.004) * (
                        np.clip(ticks-start, 0, 920) - np.clip(ticks-change-250, 0, 1000))
                    row["yaw"] = np.pi * np.clip((ticks-change)/500, 0, 1)
                    samples.append(row)
        rows = np.concatenate(samples)
        feet = np.zeros((len(rows), 4, 3))
        feet[:, :, 2] = np.sin(rows["tick"][:, None] / 100) * .1
        turns = lateral(rows, 1000, feet, inputs)
        self.assertEqual(len(turns), 12)
        self.assertAlmostEqual(turns[0]["reverse_facing_deg"], 180, places=3)
        self.assertAlmostEqual(turns[-1]["max_yaw_step_deg"], 2.88, places=3)
        with self.assertRaisesRegex(ValueError, "incomplete turn"):
            lateral(rows, 1000, feet, inputs[:-1])
        feet[:, 0, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "foot samples"):
            lateral(rows, 1000, feet, inputs)
