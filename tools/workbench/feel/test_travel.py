import copy
import unittest

import numpy as np

from compare import MODES, ROW
from travel import GAITS, cadence, check, cruise, drift, recovery_cm, settings_hash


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

    def test_sliding_toes_are_counted(self):
        self.feet[:, 1, 1] = self.t
        plants = drift(self.t, self.feet)
        self.assertGreater(len(plants), 6)
        for p in plants:
            self.assertAlmostEqual(p["toe_cm"], 5 if p["side"] == "L" else 0)

    def test_steady_walk_and_missing_trace(self):
        rows = np.zeros(len(self.t), dtype=ROW)
        rows["tick"] = np.rint(1000000 * self.t)
        rows["x"] = 1.5 * self.t
        self.feet[:, :, 2] = .08 * (1 + np.cos(2 * np.pi * self.t[:, None] / 1.4))
        self.feet[:, 2:, 2] = .16 - self.feet[:, 2:, 2]
        leg = dict(action="walk", trial=1, start=0, change=0, release=3400000)
        self.assertAlmostEqual(cruise(rows, self.feet, 1000000, leg)["speed"], 1.5, places=5)
        self.feet[-50, 1, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "foot"):
            cruise(rows, self.feet, 1000000, leg)

    def test_speed_and_momentum_gates(self):
        data = {m: dict(game="runtime", fixture="save", probe="observer", harness="h",
                        driver="d", release="a", pack="p", stats={g: dict(mps=2., spm=180.) for g in GAITS},
                        settings=settings_hash(f"Preset = {m}\nWalkSpeedMps = 1.09", m),
                        momentum=dict(start90_ms=i, stop_ms=rest, stop_cm=dist))
                for i, (m, rest, dist) in enumerate(zip(MODES, (0, 200, 520, 480), (0, 38, 137, 110)))}
        self.assertEqual(check(copy.deepcopy(data)), [])
        mixed = copy.deepcopy(data)
        mixed["Snappy"]["settings"] = settings_hash("Preset = Snappy\nWalkSpeedMps = 1.70", "Snappy")
        with self.assertRaisesRegex(ValueError, "settings"):
            check(mixed)
        data["Weighted"]["stats"]["sprint"]["mps"] = 1.97
        data["Snappy"]["stats"]["jog"]["spm"] = 213.
        data["Responsive"]["momentum"]["stop_cm"] = 105
        self.assertEqual(len(check(data)), 3)
        data["Snappy"]["release"] = "different"
        with self.assertRaisesRegex(ValueError, "release"):
            check(data)
