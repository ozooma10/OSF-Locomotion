"""Drive the real preview through its binary interface, including its pose and contact passes."""
import unittest

import numpy as np

from player import Assets, Player, INPUT, DRAWN, LIGHT, POWER, MOVING, RECOIL, STEP, start


class ArenaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.player = Player(Assets())
        cls.addClassCleanup(cls.player.close)
        cls.free, cls.adaptive, cls.assisted, cls.dynamic = cls.player.modes

    def play(self, *stages, dt=STEP):
        data = bytearray()
        for mode, seconds, x, y, buttons in stages:
            data.extend(INPUT.pack(dt, x, y, 0, 0, DRAWN | mode | buttons) * round(seconds / dt))
        frames = self.player.step(data, reset=True)
        rows = np.frombuffer(frames, "<f4").reshape(-1, self.player.size // 4)
        tail = self.player.tail // 4
        self.assertTrue(np.isfinite(rows[:, 16:tail]).all(), "non-finite skeleton")
        return rows, rows.view("<i4")[:, tail:]

    def test_position_and_target(self):
        for mode in self.player.modes:
            frames, arena = self.play((mode, 1.3, 0, 0, 0), (mode, .55, 0, 1, 0), (mode, .65, 0, 0, 0),
                                      (mode, 1., 0, 0, LIGHT))
            start = np.flatnonzero(arena[:, 0] == 0)[0]
            distance = np.linalg.norm(frames[-1, 1:3] - frames[start, 1:3])
            if mode == self.assisted:
                self.assertGreater(distance, .25)
                self.assertTrue(np.any(arena[:, 2] & 1), "no contact on the front dummy")
            else:
                self.assertLess(distance, .001)
                self.assertEqual(arena[start, 6], -1 if mode == self.free else 0)

    def test_reversal(self):
        # A light must leave the free run intact, including when the stick reverses at contact.
        for dt in (1/30, 1/60, STEP, 1/144):
            def reverse(mode, buttons):
                return self.play((mode, 1.3, 0, 0, 0), (mode, .15, 1, 0, 0), (mode, .35, 1, 0, buttons),
                                 (mode, .62, -1, 0, 0), dt=dt)[0]
            control = reverse(self.free, 0)
            free = reverse(self.free, LIGHT)
            adaptive = reverse(self.adaptive, LIGHT)
            for frames in (free, adaptive):
                np.testing.assert_allclose(frames[:, 1:3], control[:, 1:3], atol=.001)
                self.assertLess(frames[-1, 1], frames[:, 1].max() - .5)
            # Final weapon joint. The torso carries the slash as the legs reverse.
            blade = slice(self.player.tail // 4 - 7, self.player.tail // 4)
            self.assertGreater(np.max(abs(free[:, blade] - adaptive[:, blade])), .03)

    def test_dynamic_release(self):
        # Start a short step toward the front dummy, then interrupt it before its distance runs out.
        for dt in (1/30, 1/60, STEP, 1/144):
            for x, y in ((0, -1), (1, 0), (0, 0)):
                with self.subTest(dt=dt, stick=(x, y)):
                    def run(mode):
                        return self.play((mode, 1.3, 0, 0, 0), (mode, .25, 0, 1, 0),
                                         (mode, .125, 0, 1, LIGHT), (mode, .45, x, y, 0), dt=dt)
                    baseline, _ = run(self.free)
                    guided, arena = run(self.dynamic)
                    last = len(guided) - round(.45 / dt) - 1
                    delta = guided[:, 1:3] - baseline[:, 1:3]
                    self.assertGreater(delta[last, 1], .01)
                    self.assertLess(delta[last, 1], .18)
                    np.testing.assert_allclose(delta[last:] - delta[last], 0., atol=.001)
                    if x or y:
                        self.assertTrue(np.all(arena[last + 1:, 6] == -1))

    def test_dynamic_pass(self):
        for angle in (-13, 13):
            x, y = np.sin(np.deg2rad(angle)), np.cos(np.deg2rad(angle))
            for ticks in (16, 42, 60, 78):
                with self.subTest(angle=angle, ticks=ticks):
                    def run(mode):
                        return self.play((mode, 1.3, 0, 0, 0), (mode, ticks * STEP, x, y, 0),
                                         (mode, 1.1, x, y, LIGHT))
                    free, _ = run(self.free)
                    guided, arena = run(self.dynamic)
                    self.assertEqual(np.count_nonzero(arena[:, 2] & 1), int(ticks != 16))
                    drift = np.linalg.norm(guided[:, 1:3] - free[:, 1:3], axis=1)
                    self.assertLessEqual(drift.max(), .181)
                    turn = np.unwrap(guided[-133:, 4])
                    self.assertLess(np.max(abs(turn - turn[0])), np.pi / 2)
                    if ticks == 60:
                        self.assertLess(drift.max(), .001)

    def test_dynamic_head_on(self):
        # The run would cross the dummy's centre without body collision.
        mode = self.dynamic
        frames, arena = self.play((mode, 1.3, 0, 0, 0), (mode, .8, 0, 1, 0), (mode, 1., 0, 1, LIGHT))
        self.assertEqual(np.count_nonzero(arena[:, 2] & 1), 1)
        self.assertLess(np.max(abs(np.unwrap(frames[:, 4]))), np.deg2rad(25))

    def test_combo_switch(self):
        for i, mode in enumerate(self.player.modes):
            other = self.player.modes[(i + 1) % len(self.player.modes)]
            frames, arena = self.play((mode, 1.3, 0, 0, 0), (mode, .08, 0, 0, LIGHT),
                                      (other, .12, 0, 0, 0), *((other, .1, 0, 0, j % 2 * LIGHT) for j in range(16)),
                                      (other, 3., 0, 0, 0))
            active = frames.view("<i4")[:, 15] & sum(self.player.modes)
            self.assertTrue(np.any(arena[:, 0] == 0))
            self.assertTrue(np.any(arena[:, 0] == 1))
            self.assertTrue(np.all(active[arena[:, 0] == 0] == mode))
            self.assertTrue(np.all(active[arena[:, 0] == 1] == other))
            self.assertEqual((active[-1], arena[-1, 0], arena[-1, 6]), (other, -1, -1))

    def test_committed_power(self):
        for speed, flags, offset in ((0, 0, 0), (1, 0, 1), (1, 1, 2)):
            paths = []
            for mode in self.player.modes:
                frames, arena = self.play((mode, 1.3, 0, 0, 0), (mode, .37, 0, speed, flags),
                                          (mode, .04, 0, speed, POWER | flags), (mode, .32, 0, -1, 0),
                                          (mode, 2.5, 0, 0, 0))
                indices = np.flatnonzero(arena[:, 0] == self.player.about["combo"] + offset)
                self.assertGreater(len(indices), 30)
                paths.append(frames[indices[:30], 1:3])
                self.assertGreater(paths[-1][-1, 1], paths[-1][0, 1] + .025)
                self.assertEqual(arena[-1, 0], -1)
            for path in paths[1:]:
                np.testing.assert_allclose(path, paths[0], atol=.002)

    def test_arena_edge_and_return(self):
        frames, _ = self.play((self.free, 1.3, 0, 0, 0), (self.free, 3., 0, -1, 1),
                              (self.free, 1., 0, 1, 0))
        self.assertAlmostEqual(frames[:, 2].min(), -9., places=3)
        self.assertGreater(frames[-1, 2], -7.)

    def test_deterministic_reset(self):
        mode = self.adaptive
        run = [(mode, 1.3, 0, 0, 0), (mode, .6, 0, 1, MOVING), (mode, .8, 0, 0, LIGHT | MOVING | RECOIL)]
        first, _ = self.play(*run)
        second, _ = self.play(*run)
        self.assertEqual(first.tobytes(), second.tobytes())

    def test_close_start(self):
        roots, contacts = [], []
        for mode in self.player.modes:
            data = start(mode, close=True) + INPUT.pack(STEP, 0, 0, 0, 0, DRAWN | mode | LIGHT) * 120
            rows = np.frombuffer(self.player.step(data, reset=True), "<f4").reshape(-1, self.player.size // 4)
            roots.append(rows[-121, 1:3])
            touches = rows.view("<i4")[-120:, self.player.tail // 4 + 2]
            contacts.append(int(np.count_nonzero(touches & 1)))
            if mode != self.assisted:
                np.testing.assert_allclose(rows[-1, 1:3], roots[-1], atol=.001)
        for root in roots[1:]:
            np.testing.assert_allclose(roots[0], root, atol=.001)
        if self.player.about["source"] == "Starfield fallback":
            self.assertEqual(contacts, [0, 1, 1, 0])
        elif self.player.about["source"] == "Genesis":
            self.assertEqual(contacts, [0, 0, 1, 1])


if __name__ == "__main__":
    unittest.main()
