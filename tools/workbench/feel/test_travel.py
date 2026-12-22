import copy
import unittest

import numpy as np

from compare import MODES, ROW
from travel import GAITS, cadence, check, cruise, drift, recovery_cm, report, walk_retreat
from speed_profile import PROFILES, settings_hash, validate_profile


class TravelTest(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(0, 3.401, .005)
        self.feet = np.zeros((len(self.t), 4, 3))
        self.feet[:, :, 2] = .08 * (1 + np.cos(2 * np.pi * self.t[:, None] / .5))
        self.feet[:, 2:, 2] = .16 - self.feet[:, 2:, 2]

    def test_cadence_from_opposite_feet(self):
        for gait, spm in zip(GAITS, (85, 186, 241)):
            height = .08 * np.sin(2 * np.pi * self.t[:, None] * spm / 120)
            self.feet[:, :2, 2] = .11 + height
            self.feet[:, 2:, 2] = .11 - height
            self.assertAlmostEqual(cadence(self.t, self.feet, gait), spm, delta=1)
        self.feet[:, 2:] = self.feet[:, :2]
        with self.assertRaisesRegex(ValueError, "alternating"):
            cadence(self.t, self.feet, "jog")

    def test_jog_recovery_uses_both_ankles_only_after_rest(self):
        self.feet[:, 0, 0] = 2
        self.feet[:, 1, 1] = self.t
        self.feet[self.t < .35, 0, 0] = 0
        self.feet[self.t >= 1., 2, 1] = 1
        self.feet[90, 2, :2] = (.12, .16)
        self.assertAlmostEqual(recovery_cm(self.t, self.feet, 350), 20.)
        self.feet[140, 0, 0] += .30
        self.assertAlmostEqual(recovery_cm(self.t, self.feet, 350), 30.)
        with self.assertRaisesRegex(ValueError, "recovery"):
            recovery_cm(self.t[:150], self.feet[:150], 350)

    def test_jog_cycle_windows_keep_the_early_stride_in_the_score(self):
        t = np.arange(-3700, 1100, 5)
        rows = np.zeros(len(t), dtype=ROW)
        rows["tick"] = t + 4000
        rows["y"] = .005 * np.clip(t + 3400, 0, 3400)
        feet = np.zeros((len(t), 4, 3))
        # A faster first cycle while the capsule is already at constant speed.
        phase = (t + 1700) / np.where(t < -1700, 540, 640)
        feet[:, :2, 2] = .1 + .08 * np.sin(2 * np.pi * phase[:, None])
        feet[:, 2:, 2] = .2 - feet[:, :2, 2]
        leg = dict(action="jog", trial=1, start=600, change=0, release=4000)
        result = cruise(rows, feet, 1000, leg)
        scored = (t >= -2000) & (t <= -100)
        self.assertEqual(result["spm"], cadence(t[scored] / 1000, feet[scored], "jog"))
        self.assertAlmostEqual(result["speed_window_spm"], 187.5)
        self.assertGreater(result["spm"], result["speed_window_spm"])

    def test_jog_cadence_gate_keeps_the_two_ms_boundary(self):
        data = self.captures()
        for capture in data.values():
            capture["stats"]["jog"]["spm"] = 120000 / 640
        data["Weighted"]["stats"]["jog"]["spm"] = 120000 / 628
        self.assertEqual(check(data), [])
        data["Vanilla"]["stats"]["jog"]["spm"] = 120000 / 642
        self.assertEqual(check(data), ["Weighted jog cadence exceeds 2% difference"])

    def test_sliding_toes_are_counted(self):
        self.feet[:, 1, 1] = self.t
        plants = drift(self.t, self.feet)
        self.assertGreater(len(plants), 6)
        for p in plants:
            self.assertAlmostEqual(p["toe_cm"], 5 if p["side"] == "L" else 0)

    def test_walk_retreat_resets_at_lift_and_uses_approach_axis(self):
        t = self.t - 1.
        rows = np.zeros(len(t), dtype=ROW)
        rows["x"] = -t
        rows["z"] = 3.
        self.feet[:, :, 2] = 3.1
        self.feet[:, 0, 0] = np.clip(t, 0, .12)
        self.feet[:, 2, 0] = t
        self.feet[:, 2, 1] = 5*t
        self.feet[(t > .08) & (t < .3), 2, 2] = 3.2
        retreat = walk_retreat(t, rows, self.feet)["low_ankle_retreat_cm"]
        self.assertAlmostEqual(retreat["left"], 12., places=4)
        self.assertTrue(7 <= retreat["right"] <= 8.1)
        with self.assertRaisesRegex(ValueError, "walk brake"):
            walk_retreat(t[:210], rows[:210], self.feet[:210])

    def test_low_toes_exclude_swing_and_separate_heel_rise(self):
        t = self.t - 1.
        rows = np.zeros(len(t), dtype=ROW)
        rows["y"], rows["z"] = t, 3
        self.feet[:, ::2, 2] = 3.12
        self.feet[:, 1::2, 2] = 3.02
        self.feet[:, 1::2, 1] = -t[:, None]
        self.feet[(t > .10) & (t < .30), 1, 2] = 3.04
        self.feet[t > .02, 2, 2] = 3.16
        stats = walk_retreat(t, rows, self.feet)
        self.assertAlmostEqual(stats["low_toe_retreat_cm"]["left"], 10, delta=.6)
        self.assertIsNone(stats["low_toe_retreat_cm"]["right"])
        self.assertAlmostEqual(stats["heel_rise_toe_retreat_cm"]["right"], 35, delta=.6)
        self.feet[215, 3, 1] = np.nan
        with self.assertRaisesRegex(ValueError, "walk brake"):
            walk_retreat(t, rows, self.feet)

    def test_steady_walk_and_missing_trace(self):
        rows = np.zeros(len(self.t), dtype=ROW)
        rows["tick"] = np.rint(1000000 * self.t)
        rows["x"] = 1.5 * self.t
        self.feet[:, :, 2] = .08 * (1 + np.cos(2 * np.pi * self.t[:, None] / 1.4))
        self.feet[:, 2:, 2] = .16 - self.feet[:, 2:, 2]
        leg = dict(action="walk", trial=1, start=0, change=0, release=3400000)
        rows = np.pad(rows, (0, 80), mode="edge")
        rows["tick"][-80:] += np.arange(1, 81) * 5000
        feet = np.pad(self.feet, ((0, 80), (0, 0), (0, 0)), mode="edge")
        self.assertAlmostEqual(cruise(rows, feet, 1000000, leg)["speed"], 1.5, places=5)
        feet[-130, 1, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "foot"):
            cruise(rows, feet, 1000000, leg)

    def captures(self):
        targets = list(PROFILES["Vanilla"])
        data = {m: dict(game="runtime", fixture="save", probe="observer", harness="h",
                        driver="d", release="a", pack="p",
                        stats={g: dict(mps=targets[j], spm=180.) for j, g in enumerate(GAITS)},
                        speed=dict(profile="Vanilla", targets=targets,
                                   settings=settings_hash(f"Preset = {m}\nSpeedProfile = Vanilla", m)),
                        momentum=dict(start90_ms=i, stop_ms=rest, stop_cm=dist))
                for i, (m, rest, dist) in enumerate(zip(MODES, (0, 200, 520, 650), (0, 38, 137, 171)))}
        return data

    def test_report_shows_missing_cycle_fit_and_companion_control(self):
        data = self.captures()
        for capture in data.values():
            capture["turns"] = [dict(reverse_ms=300), dict(turn80_ms=400)]
            capture["momentum"]["recovery_cm"] = 15
            for stats in capture["stats"].values():
                stats.update(step_m=1., toe_cm=1.)
        self.assertNotIn("companion", report(data, None))
        data["Weighted"]["trials"] = [
            dict(action="jog", spm=120000 / 628, speed_window_spm=120000 / 640),
            dict(action="jog", spm=120000 / 630, speed_window_spm=None),
        ]
        self.assertIn("| Weighted | 628 / 630 | 640 / – |", report(data, None))
        data["Natural"]["companion_pause_requested"] = "Starfield.esm:00005986"
        self.assertIn("keep the turn clear in Natural.", report(data, None))

    def test_rejects_removed_preset_names_and_duplicate_preset_lines(self):
        ini = "[General]\nPreset = Natural\nSpeedProfile = Matched\n"
        banner = "[Config] Loaded -> Preset=Natural Speed=Matched (1.69/3.83/5.98m/s) | MM=ON Directional360=ON"
        self.assertEqual(validate_profile(ini, banner, "Natural")["profile"], "Matched")
        with self.assertRaisesRegex(ValueError, "wrong preset"):
            validate_profile(ini.replace("Natural", "Responsive"), banner, "Natural")
        with self.assertRaisesRegex(ValueError, "preset or speed profile mismatch"):
            validate_profile(ini, banner.replace("Natural", "Responsive"), "Natural")
        with self.assertRaisesRegex(ValueError, "wrong preset"):
            settings_hash(ini + "Preset = Natural\n", "Natural")

    def test_profile_banner_and_overrides(self):
        ini = "[General]\nPreset = Natural\n"
        prefix = "[I] [Config] Loaded 'OSF Locomotion.ini' -> Preset=Natural "
        suffix = "(stopDebounce=45ms) | MM=ON Directional360=ON"
        with self.assertRaisesRegex(ValueError, "preset or speed profile mismatch"):
            validate_profile(ini, prefix + suffix, "Natural")
        custom = ini + "SpeedProfile = Custom\nCustomWalkMps = 1.35\nCustomJogMps = 4.5\n"
        log = prefix + "Speed=Custom (1.35/4.50/5.98m/s) " + suffix
        self.assertEqual(validate_profile(custom, log, "Natural")["targets"], [1.35, 4.50, 5.98])
        for bad in ("nan", "5.4001", "3.4999"):
            with self.assertRaisesRegex(ValueError, "invalid custom Jog speed"):
                validate_profile(custom.replace("4.5", bad), log, "Natural")
        for targets in ([0.70, 3.50, 5.75], [1.90, 5.40, 10.00]):
            text = ini + "SpeedProfile = Custom\n" + "".join(
                f"Custom{gait}Mps = {value}\n" for gait, value in zip(("Walk", "Jog", "Sprint"), targets))
            speeds = "/".join(f"{v:.2f}" for v in targets)
            banner = prefix + f"Speed=Custom ({speeds}m/s) " + suffix
            self.assertEqual(validate_profile(text, banner, "Natural")["targets"], targets)
            with self.assertRaisesRegex(ValueError, "configured speeds differ"):
                validate_profile(text, log, "Natural")
        for profile, targets in PROFILES.items():
            text = ini + f"SpeedProfile = {profile}\n"
            speeds = "/".join(f"{v:.2f}" for v in targets)
            label = "Fast Sprint" if profile == "FastSprint" else profile
            log = prefix + f"Speed={label} ({speeds}m/s) " + suffix
            self.assertEqual(validate_profile(text, log, "Natural")["targets"], list(targets))
            for key in ("Enabled", "MotionMatching", "DirectionalMovement"):
                with self.assertRaisesRegex(ValueError, "disabled"):
                    validate_profile(text + f"{key} = false\n", log, "Natural")
            for bad in (prefix + suffix, log.replace("Natural", "Weighted"), log.replace(speeds, "1.00/2.00/3.00"),
                        log.replace("MM=ON", "MM=OFF"), log + " Enabled=OFF", log + "\n" + log, log.replace(label, "Unknown")):
                with self.assertRaises(ValueError):
                    validate_profile(text, bad, "Natural")

    def test_profile_targets_and_cadence(self):
        for name, targets in PROFILES.items():
            data = self.captures()
            for i, gait in enumerate(GAITS):
                baseline = PROFILES["Vanilla"][i]
                data["Vanilla"]["stats"][gait]["mps"] = baseline
                for mode in MODES[1:]:
                    data[mode]["speed"].update(profile=name, targets=targets)
                    data[mode]["stats"][gait].update(mps=targets[i], spm=180 if baseline == targets[i] else 165)
            self.assertEqual(check(data), [])
            data["Natural"]["stats"]["jog"]["mps"] *= .98
            data["Snappy"]["stats"]["sprint"]["spm"] = 215.
            self.assertEqual(len(check(data)), 2)
            data["Weighted"]["speed"]["profile"] = "different"
            with self.assertRaisesRegex(ValueError, "settings"):
                check(data)

    def test_weighted_must_carry_farther_and_longer_than_natural(self):
        for time, distance in ((480, 110), (520, 137)):
            with self.subTest(time=time, distance=distance):
                data = self.captures()
                data["Weighted"]["momentum"].update(stop_ms=time, stop_cm=distance)
                self.assertEqual(check(data), ["preset ordering changed for stop_ms",
                                               "preset ordering changed for stop_cm"])

    def test_speed_and_momentum_gates(self):
        data = self.captures()
        self.assertEqual(check(copy.deepcopy(data)), [])
        mixed = copy.deepcopy(data)
        mixed["Snappy"]["speed"]["settings"] = settings_hash("Preset = Snappy\nSpeedProfile = Matched", "Snappy")
        with self.assertRaisesRegex(ValueError, "settings"):
            check(mixed)
        data["Weighted"]["stats"]["sprint"]["mps"] = 7.50
        data["Snappy"]["stats"]["jog"]["spm"] = 213.
        data["Natural"]["momentum"]["stop_cm"] = 175
        self.assertEqual(len(check(data)), 3)
        data["Snappy"]["release"] = "different"
        with self.assertRaisesRegex(ValueError, "release"):
            check(data)
