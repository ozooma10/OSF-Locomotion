import subprocess
import unittest
from pathlib import Path

import numpy as np

from compare import ROW
from review_capture import CAMERA, CAMERA_MARKS, camera_observations, check_run, lateral, timing


class ReviewTest(unittest.TestCase):
    def test_recovery_uses_the_restored_camera_axis(self):
        # The LAN save reloads facing almost due east after the initial lane alignment.
        code = r"""
        $ErrorActionPreference = 'Stop'
        . ./Review.ps1
        function Assert-Test($ok, $name, $result) {
            if ($ok -ne ($name -eq 'accept')) { throw "$name $($result.along)" }
        }
        $saved = @{x=-4.05764; y=3.02016}
        $moved = @{x=-.83666; y=2.37848}
        Assert-ReviewTravel $saved $moved 1.754 accept
        Assert-ReviewTravel $moved $saved 1.754 reject
        Assert-ReviewTravel $moved $saved 1.754 accept -Backward
        Assert-ReviewTravel $saved $saved 1.754 reject
        Assert-ReviewTravel $saved $moved 0 reject
        Assert-ReviewTravel @{x=0;y=0} @{x=0;y=2} 0 accept
        """
        subprocess.run(["pwsh", "-NoProfile", "-Command", code], check=True,
                       cwd=Path(__file__).parent, timeout=15)

    def test_camera_wrap_and_coverage(self):
        rows = np.zeros(500, dtype=ROW)
        rows["tick"] = np.arange(len(rows)) * 10
        rows["camera"] = -.25
        marks = {name: {"tick": (i + 1) * 500} for i, name in enumerate(CAMERA_MARKS)}
        camera = np.zeros(len(rows), dtype=CAMERA)
        self.assertEqual(camera.itemsize, 32)
        camera["state"] = 20
        camera["field230"] = 2 * np.pi - .25
        camera["zoom_current"][175:201] = .5
        result = camera_observations(rows, 1000, marks, camera)
        self.assertLess(result["current_view_error"]["orbit"]["max_deg"], .001)
        self.assertIsNone(result["current_view_error"]["aim"])
        self.assertEqual(result["stops"]["zoom-120"]["zoom_current"], .5)
        with self.assertRaisesRegex(ValueError, "sample count"):
            camera_observations(rows, 1000, marks, camera[:-1])
        camera["state"][110] = 0
        with self.assertRaisesRegex(ValueError, "missing third-person"):
            camera_observations(rows, 1000, marks, camera)
        camera["state"][110] = 20
        camera["field22c"][90] = np.nan
        with self.assertRaisesRegex(ValueError, "nonfinite"):
            camera_observations(rows, 1000, marks, camera)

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
