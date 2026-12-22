import hashlib
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

from compare import ROW
from review_capture import CAMERA, CAMERA_MARKS, camera_observations, check_run, lateral, menu_resume, settings_video, timing


class ReviewTest(unittest.TestCase):
    def test_resume_excludes_pause_and_keeps_hitch_across_one_second(self):
        rows = np.zeros(5 * 410, dtype=ROW)
        trials = []
        for i, name in enumerate(("control", "toggle-matched", "fast-sprint", "repeat-control", "native-pause")):
            start = i * 410 + 10
            close = i * 13000 + 8000
            trials.append(dict(trial=name, closeTick=close, resumeIndex=start, endIndex=start+400))
            rows["tick"][start-10:start] = i * 13000 + np.arange(10) * 10
            rows["tick"][start:start+400] = close + 60 + np.arange(400) * 10
            if name != "native-pause":
                rows["x"][start:start+400] = np.linspace(0, 1, 400)
        rows["tick"][520:820] += 80
        report = menu_resume(rows, 1000, trials)
        self.assertEqual(report["control"]["first_second"]["max_ms"], 10)
        self.assertEqual(report["toggle-matched"]["first_second"]["max_ms"], 90)
        self.assertEqual(report["toggle-matched"]["recovery"]["max_ms"], 10)
        self.assertEqual(report["native-pause"]["travel_m"], 0)
        with self.assertRaisesRegex(ValueError, "sequence"):
            menu_resume(rows, 1000, trials[1:])
        with self.assertRaisesRegex(ValueError, "movement"):
            still = rows.copy()
            still["x"] = 0
            menu_resume(still, 1000, trials)
        trials[1]["resumeIndex"] += 1
        with self.assertRaisesRegex(ValueError, "pause boundary"):
            menu_resume(rows, 1000, trials)

    def test_release_video_requires_complete_recordings_and_actual_turns(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            rows = np.zeros(2200, dtype=ROW)
            rows["tick"] = np.arange(len(rows)) * 5
            np.zeros((len(rows), 4, 3), dtype="<f4").tofile(folder / "feet.bin")
            clips = []
            for i, name in enumerate(("JogStop", "JogAD", "SprintDA"), 1):
                key = f"m{i:02d}"
                start = 400 + (i - 1) * 3500
                frames = [json.dumps(dict(index=j, qpc100ns=start*10000 + round(j*1e7/60))) for j in range(181)]
                (folder / f"{key}-video-frames.jsonl").write_text("\n".join(frames))
                payload = name.encode()
                (folder / f"{key}.mp4").write_bytes(payload)
                clips.append(dict(key=key, name=name, marker=i, frames=len(frames), fps=60,
                                  begin=start+200, trigger=start+1150, end=start+2350,
                                    bytes=len(payload), sha256=hashlib.sha256(payload).hexdigest()))
                travel = np.clip(rows["tick"] - start - 200, 0, 950) * .003
                if i == 1:
                    rows["y"] = travel
                else:
                    travel -= np.clip(rows["tick"] - start - 1150, 0, 1200) * .003
                    rows["x"] += (-1 if i == 2 else 1) * travel
            media = dict(id="fixture", clockHz=1000, mode="Visual", clips=clips)
            (folder / "media.json").write_text(json.dumps(media))
            self.assertEqual(len(settings_video(folder, rows, 1000, "fixture")), 3)
            stationary = rows.copy()
            stationary["x"] = 0
            with self.assertRaisesRegex(ValueError, "travel"):
                settings_video(folder, stationary, 1000, "fixture")
            job = dict(status="passed", case="SettingsVideo", resultSummary=dict(captureId="fixture"),
                       scriptArgs=["Visual", "fixture"], runnerId="worker", id="job")
            (folder / "job.json").write_text(json.dumps(job))
            receipt = dict(acknowledged=True, runner="worker", job="job", clips=3, bytes=sum(c["bytes"] for c in clips),
                           indexHash=hashlib.sha256((folder / "media.json").read_bytes()).hexdigest())
            (folder / "media-receipt.json").write_text(json.dumps(dict(receipt, job="other")))
            with self.assertRaisesRegex(ValueError, "receipt"):
                settings_video(folder, rows, 1000, "fixture")
            (folder / "media-receipt.json").write_text(json.dumps(receipt))
            (folder / "m02.mp4").write_bytes(b"wrong")
            with self.assertRaisesRegex(ValueError, "identity"):
                settings_video(folder, rows, 1000, "fixture")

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
                   scenario="LocomotionReviewGymNatural",
                   feel=dict(preset="Natural", course="Gym", modules=modules))
        self.assertEqual(check_run(run)[0], "gym")
        old = dict(run, scenario="LocomotionReviewGymResponsive", feel=dict(run["feel"], preset="Responsive"))
        with self.assertRaisesRegex(ValueError, "unknown route"):
            check_run(old)
        modules["OSF Locomotion.dll"] = "other"
        with self.assertRaisesRegex(ValueError, "wrong release"):
            check_run(run)
        modules["OSF Locomotion.dll"] = "rc3"
        modules["OSF Parkour.dll"] = "dev"
        with self.assertRaisesRegex(ValueError, "unexpected Parkour"):
            check_run(run)
        run["feel"]["course"] = "Parkour"
        run["scenario"] = "LocomotionReviewParkourNatural"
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
