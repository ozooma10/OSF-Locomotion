import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

from powers import load, score_cast, score_impact


class PowersTest(unittest.TestCase):
    def setUp(self):
        t = np.arange(0, 2.3, 1 / 60)
        native = (t >= .1) & (t < 1.42)
        self.frames = dict(t=t, x=np.minimum(t, 1.42) * 8, y=t * 0, yaw=t * 0,
                           extra2=1024 * native, extra=2 * native, clip=np.where(native, -1, 30),
                           power=np.where(t < .11, 60, 45))
        self.events = [(.1, 1, "GravDashStart_Short"), (.11, 2, "SpellFireLeftHand"), (1.42, 2, "CastEnd")]

    def failures(self):
        failed = []

        def check(name, passed, value=None):
            if not passed:
                failed.append(name)

        score_cast(self.frames, self.events, "GravDashStart_Short", check)
        return failed

    def test_slow_dash(self):
        self.assertEqual(self.failures(), [])
        self.frames["extra"][self.frames["t"] > .65] = 0
        self.assertEqual(self.failures(), ["native through CastEnd"])

    def test_stuck_dash(self):
        self.frames["extra"][:] = 2
        self.assertEqual(self.failures(), ["dash released"])

    def test_turn_carry(self):
        self.frames["yaw"] = np.mod(.04 - 3.67 * self.frames["t"], 2 * np.pi)
        self.assertEqual(self.failures(), ["no carried turn during dash"])

    def test_missing_end(self):
        self.events.pop()
        with self.assertRaisesRegex(ValueError, "CastEnd"):
            self.failures()

    def test_obstructed_long_dash(self):
        self.events[0] = (.1, 1, "GravDashStart_Long")
        failed = []
        score_cast(self.frames, self.events, "GravDashStart_Long",
                   lambda name, ok, value=None: failed.append(name) if not ok else None)
        self.assertEqual(failed, ["dash travel > 19 m"])

    def test_empty_energy(self):
        self.frames["power"][:] = 60
        with self.assertRaisesRegex(ValueError, "consumption"):
            self.failures()

    def test_npc_hit_and_recovery(self):
        t = np.arange(0, 19, 1 / 60)
        zeros = np.zeros_like(t)
        d = dict(t=t, stage=np.where(t < .4, 1, 2), health=zeros, my=np.where(t > 17, -1, 0),
                 active=(t < 1) | (t > 2), x=np.maximum(0, t - 17), y=zeros, air=zeros, paralyzed=zeros)
        failed = []

        def check(name, passed, value=None):
            if not passed:
                failed.append(name)

        with self.assertRaisesRegex(ValueError, "without observed player impact"):
            score_impact(d, [], 3, check)
        events = [(1, 1, "StaggerStart"), (2, 1, "StaggerEnd")]
        score_impact(d, events, 3, check)
        self.assertFalse(failed)
        d["active"][:] = True
        d["air"][-1] = 3
        score_impact(d, events, 3, check)
        self.assertEqual(failed, ["stagger yields to native animation", "movement resumes after impact"])
        with self.assertRaisesRegex(ValueError, "missing Sunless Space effect"):
            score_impact(d, events, 2, check)

    def test_vacuum_requires_real_speed_change(self):
        t = np.arange(0, 19, 1 / 60)
        effect = (t >= .7) & (t < 4)
        stage = np.select([t < .4, t < .7, effect], [1, 2, 3], default=4)
        move = np.select([(t > 2) & (t < 2.9), (t > 17) & (t < 17.9)], [1, -1])
        d = dict(t=t, stage=stage, health=t * 0, my=move, speed=np.where(effect, 80, 100),
                 active=t > 0, x=t, y=t * 0, air=t * 0, paralyzed=t * 0,
                 scale=np.where(effect, .8, 1), measured=np.where(effect, 3, 3.75))
        results = {}

        def check(name, passed, value=None):
            results[name] = passed

        score_impact(d, [], 4, check)
        self.assertTrue(all(results.values()))
        d["measured"][:] = 3.75
        score_impact(d, [], 4, check)
        self.assertFalse(results["vacuum slows movement"])

    def test_bad_count(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "powers.bin"
            path.write_bytes(struct.pack("<iiq", 0, 1, 1000))
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                list(load(path))
