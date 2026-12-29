"""Drive the real preview through its binary interface, including its pose and contact passes."""
import unittest
from copy import copy

import numpy as np

from player import Assets, Player, INPUT, DRAWN, JUMP, LIGHT, POWER, MOVING, RECOIL, STEP, start

GUARD = 64
# As in arena.js: pull, turn, aim, twist, lunge, faces, camera, steers, steps.
GAME = (1.6, 600, 180, 60, .3, 0, 0, 1, 1)
BEFORE = (1.6, 802.14, 180, 180, .6, 0, 0, 1, 0)
OFF = (*GAME[:7], 0, 1)
LIGHT_TOUCH = (.5, 500, 60, 45, 0, 2.8, 0, 1, 1)
CROSSHAIR = (0, 500, 35, 180, 0, 2.8, 1, 1, 1)


class ArenaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.assets = Assets()
        cls.player = Player(cls.assets)
        cls.addClassCleanup(cls.player.close)
        cls.free, cls.adaptive, cls.assisted, cls.dynamic, cls.duelist, cls.in_game = cls.player.modes
        # These share one run and the hips of the arena. The plugin's style has its own speed and leaves both to the mod.
        cls.prototypes = cls.player.modes[:-1]

    def setUp(self):
        self.player.tune(GAME)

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
            start = np.flatnonzero(arena[:, 0] >= 0)[0]
            distance = np.linalg.norm(frames[-1, 1:3] - frames[start, 1:3])
            if mode in (self.assisted, self.in_game):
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

    def hip_turns(self, frames):
        """How far the hips turn in the world from each frame to the next."""
        joints = [joint["name"] for joint in self.player.about["joints"]]
        hips = 16 + 7 * joints.index("C_Hips")
        x, y, z, w = frames[:, hips:hips + 4].astype(float).T
        sin, cos = np.sin(-frames[:, 4] / 2), np.cos(-frames[:, 4] / 2)
        turn = np.stack((cos * x - sin * y, cos * y + sin * x, cos * z + sin * w, cos * w - sin * z), axis=1)
        return 2 * np.arccos(np.clip(abs(np.sum(turn[1:] * turn[:-1], axis=1)), 0, 1))

    def test_start_does_not_throw_hips(self):
        # Every style tells the legs that the view is where the stick points. Hips that still stood would be thrown round after it.
        for mode in self.player.modes:
            for dt in (STEP, 1/144):
                for x, y in ((1, 0), (-1, 0), (0, -1), (.7, -.7), (-.3, -.3)):
                    with self.subTest(mode=mode, dt=dt, stick=(x, y)):
                        frames, _ = self.play((mode, 1.3, 0, 0, 0), (mode, .4, x, y, 0), (mode, .8, 0, 0, 0),
                                              (mode, .4, -x, -y, 0), dt=dt)
                        self.assertLess(self.hip_turns(frames)[round(1.2 / dt):].max(), np.deg2rad(9))

    def test_guard_does_not_throw_hips(self):
        # A run ends with the back to the camera and the guard goes up. The body comes round without a jump.
        for mode in self.prototypes:
            for x, y in ((1, 0), (-1, 0), (0, -1), (.1, -1), (-.7, -.7)):
                for seconds in (.2, .35, .6):
                    with self.subTest(mode=mode, stick=(x, y), run=seconds):
                        frames, _ = self.play((mode, 1.3, 0, 0, 0), (mode, seconds, x, y, 0), (mode, .9, 0, 0, GUARD))
                        self.assertLess(self.hip_turns(frames)[round(1.2 / STEP):].max(), np.deg2rad(9))
                        self.assertLess(self.off_camera(frames)[-round(.3 / STEP):].max(), np.deg2rad(10))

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

    def duel(self, seconds, x, y, spin=0., press=lambda t: False, run=.4):
        """Holds a stick while the camera turns, then attacks."""
        def ticks(length, first, stick, light):
            for i in range(round(length / STEP)):
                angle = (first + spin * i * STEP) % (2 * np.pi)
                yield INPUT.pack(STEP, *stick, angle, 0, DRAWN | self.duelist | (LIGHT if light(i * STEP) else 0))
        data = (INPUT.pack(STEP, 0, 0, 0, 0, DRAWN | self.duelist) * 156 + b"".join(ticks(run, 0., (x, y), lambda _: False))
                + b"".join(ticks(seconds, spin * run, (x, y), press)))
        rows = np.frombuffer(self.player.step(data, reset=True), "<f4").reshape(-1, self.player.size // 4)
        first, tail = 156 + round(run / STEP), self.player.tail // 4
        self.assertTrue(np.isfinite(rows[:, 16:tail]).all(), "non-finite skeleton")
        return rows[first:], rows.view("<i4")[first:, tail:]

    def off_camera(self, frames):
        camera = frames[:, self.player.tail // 4 + 4]
        return abs((frames[:, 4] - camera + np.pi) % (2 * np.pi) - np.pi)

    def test_duelist_faces_camera(self):
        # The run goes any way under a cut. The body looks where the camera does and turns back into the run after it.
        for x, y in ((1, 0), (-1, 0), (0, -1), (.7, -.7)):
            for spin in (0., 2.5):
                with self.subTest(stick=(x, y), spin=spin):
                    frames, arena = self.duel(1.6, x, y, spin, lambda t: t < .05)
                    seconds = arena[:, 1].copy().view("<f4")
                    hits = np.array([strike["hit"] for strike in self.player.about["strikes"]])
                    lands = np.flatnonzero((arena[:, 0] >= 0) & (seconds >= hits[arena[:, 0]]))[0]
                    # Half a turn takes longer than the windup of some of Starfield's slashes.
                    most = 35 if self.player.about["source"] == "Starfield fallback" else 15
                    self.assertLess(self.off_camera(frames)[lands], np.deg2rad(most))
                    self.assertLess(lands * STEP, .5)
                    self.assertGreater(self.off_camera(frames)[-1], np.deg2rad(30))
                    self.assertGreater(frames[:, 6].min(), 3.5)

    def test_duelist_does_not_chase(self):
        # A dummy stands behind the camera's back. The cut goes ahead and the player stays.
        data = start(self.duelist, close=True) + INPUT.pack(STEP, 0, 0, np.pi, 0, DRAWN | self.duelist) * 120
        data += INPUT.pack(STEP, 0, 0, np.pi, 0, DRAWN | self.duelist | LIGHT) * 90
        rows = np.frombuffer(self.player.step(data, reset=True), "<f4").reshape(-1, self.player.size // 4)
        arena = rows.view("<i4")[-90:, self.player.tail // 4:]
        self.assertTrue(np.any(arena[:, 0] >= 0))
        self.assertTrue(np.all(arena[:, 6] == -1))
        self.assertFalse(np.any(arena[:, 2]))
        self.assertLess(self.off_camera(rows[-1:])[0], np.deg2rad(5))
        np.testing.assert_allclose(rows[-1, 1:3], rows[-90, 1:3], atol=.001)

    def test_duelist_pass(self):
        for angle in (-13, 13):
            x, y = np.sin(np.deg2rad(angle)), np.cos(np.deg2rad(angle))
            for ticks in (42, 60, 66):
                with self.subTest(angle=angle, ticks=ticks):
                    def run(mode):
                        return self.play((mode, 1.3, 0, 0, 0), (mode, ticks * STEP, x, y, 0), (mode, 1.1, x, y, LIGHT))
                    free, _ = run(self.free)
                    cut, arena = run(self.duelist)
                    self.assertEqual(np.count_nonzero(arena[:, 2] & 1), 1)
                    self.assertLessEqual(np.linalg.norm(cut[:, 1:3] - free[:, 1:3], axis=1).max(), .181)

    def test_duelist_blade_stays_in_hand(self):
        # Chained cuts begin where the blade is. It never snaps over to the next one.
        if self.player.about["source"] == "Starfield fallback":
            self.skipTest("one of Starfield's slashes spins around faster than that")
        tail = self.player.tail // 4
        for x, y, spin in ((0, 0, 0), (1, 0, -3.), (-1, 0, 3.), (0, -1, 0)):
            with self.subTest(stick=(x, y)):
                frames, arena = self.duel(3., x, y, spin, lambda t: t % .55 < .05)
                turn, hilt = frames[:, tail - 7:tail - 4].astype(float), frames[:, tail - 3:tail].astype(float)
                scale = frames[:, tail - 4:tail - 3].astype(float)
                up = np.broadcast_to((0., 0., self.player.about["blade"]), hilt.shape)
                sideways = 2 * np.cross(turn, up)
                tip = hilt + up + scale * sideways + np.cross(turn, sideways)
                speed = np.linalg.norm(np.diff(tip, axis=0), axis=1) / STEP
                self.assertGreater(len(np.unique(arena[arena[:, 0] >= 0, 0])), 1)
                self.assertLess(speed.max(), 55)

    def test_duelist_switch(self):
        # The camera has turned before the style changes within a chain. The body follows it and the hips do not jump.
        joints = [joint["name"] for joint in self.player.about["joints"]]
        com = 16 + 7 * joints.index("COM")
        for before, after in ((self.free, self.duelist), (self.dynamic, self.duelist), (self.duelist, self.dynamic)):
            with self.subTest(before=before, after=after):
                stages = [(before, 156, 0), *((before, 1, 0) for _ in range(60)), (before, 6, LIGHT), (before, 46, 0),
                          (after, 30, LIGHT), (after, 60, 0)]
                data, tick = bytearray(), 0
                for mode, ticks, buttons in stages:
                    for _ in range(ticks):
                        yaw = 1.5 * np.clip((tick - 156) / 60, 0, 1)
                        data += INPUT.pack(STEP, 0, 0, yaw, 0, DRAWN | mode | buttons)
                        tick += 1
                rows = np.frombuffer(self.player.step(bytes(data), reset=True), "<f4").reshape(-1, self.player.size // 4)
                turn = rows[220:, com:com + 4]
                turned = 2 * np.arccos(np.clip(abs(np.sum(turn[1:] * turn[:-1], axis=1)), 0, 1))
                self.assertLess(turned.max(), np.deg2rad(9))
                if after == self.duelist:
                    self.assertLess(self.off_camera(rows[-30:]).max(), np.deg2rad(20))

    def test_combo_switch(self):
        for i, mode in enumerate(self.player.modes):
            other = self.player.modes[(i + 1) % len(self.player.modes)]
            frames, arena = self.play((mode, 1.3, 0, 0, 0), (mode, .08, 0, 0, LIGHT),
                                      (other, .12, 0, 0, 0), *((other, .1, 0, 0, j % 2 * LIGHT) for j in range(16)),
                                      (other, 3., 0, 0, 0))
            active = frames.view("<i4")[:, 15] & sum(self.player.modes)
            seconds, swings = arena[:, 1].copy().view("<f4"), arena[:, 0] >= 0
            starts = np.flatnonzero(swings[1:] & (~swings[:-1] | (seconds[1:] < seconds[:-1]))) + 1
            self.assertGreaterEqual(len(starts), 2)
            self.assertTrue(np.all(active[starts[0]:starts[1]] == mode))
            self.assertTrue(np.all(active[starts[1]:] == other))
            self.assertEqual((active[-1], arena[-1, 0], arena[-1, 6]), (other, -1, -1))

    def test_committed_power(self):
        for speed, flags, offset in ((0, 0, 0), (1, 0, 1), (1, 1, 2)):
            paths = []
            for mode in self.prototypes:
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

    def cut(self, feel, *stages):
        """How far a light attack takes the body off its own way, and the frames of it."""
        self.player.tune(feel)
        mode = self.in_game
        before = (mode, 1.3, 0, 0, 0), (mode, .45, 0, 1, 0), (mode, .7, 0, 0, 0)
        cut, arena = self.play(*before, *((mode, seconds, x, y, LIGHT) for seconds, x, y in stages))
        own, _ = self.play(*before, *((mode, seconds, x, y, 0) for seconds, x, y in stages))
        return np.linalg.norm(cut[:, 1:3] - own[:, 1:3], axis=1).max(), cut, arena

    def test_feel(self):
        pulls = [self.cut(feel, (1., 0, 0))[0] for feel in (OFF, CROSSHAIR, LIGHT_TOUCH, BEFORE, GAME)]
        self.assertLess(max(pulls[:2]), .001)
        self.assertGreater(pulls[2], .3)
        self.assertLessEqual(pulls[2], .5)
        self.assertGreater(min(pulls[3:]), .8)

    def test_twist_is_limited_on_the_run(self):
        # The dummies pass by on the right. Without the limit the body follows them all the way back.
        def twist(feel):
            self.player.tune(feel)
            x, y, mode = np.sin(np.deg2rad(13)), np.cos(np.deg2rad(13)), self.in_game
            frames, _ = self.play((mode, 1.3, 0, 0, 0), (mode, .35, x, y, 0),
                                  *((mode, .1, x, y, i % 2 * LIGHT) for i in range(20)))
            return np.rad2deg(np.ptp(np.unwrap(frames[-240:, 4])))
        self.assertGreater(twist(BEFORE), 120)
        self.assertLess(twist(GAME), 90)

    def test_untuned_is_the_plugin(self):
        # Nobody tells a new player how the assist feels, so these are the defaults of SaberAssist::Feel.
        stages = (self.in_game, 1.3, 0, 0, 0), (self.in_game, .45, 0, 1, 0), (self.in_game, 1.2, .3, .8, LIGHT)
        tuned, _ = self.play(*stages)
        self.player = Player(self.assets)  # Only for this test.
        self.addCleanup(self.player.close)
        own, _ = self.play(*stages)
        np.testing.assert_allclose(own[:, :7], tuned[:, :7], atol=1e-4)

    def feet(self, frames):
        """Where the balls of both feet are, in the world and above the feet of the actor."""
        joints = [joint["name"].lower() for joint in self.player.about["joints"]]
        c, s = np.cos(frames[:, 4]), np.sin(frames[:, 4])
        for name in ("l_toe", "r_toe"):
            x, y, z = frames[:, 16 + 7 * joints.index(name) + 4:][:, :3].T
            yield np.stack((frames[:, 1] + x * c + y * s, frames[:, 2] - x * s + y * c, z), 1)

    def slid(self, frames, up=.03):
        """How far the foot that carries the body moves. While both are down, that is the steadier one."""
        moves = []
        for foot in self.feet(frames):
            move = np.linalg.norm(np.diff(foot[:, :2], axis=0), axis=1)
            moves.append(np.where(foot[1:, 2] < foot[:, 2].min() + up, move, np.inf))
        least = np.min(moves, axis=0)
        return least[np.isfinite(least)].sum()

    def test_planned_steps_do_not_slide(self):
        before = (self.in_game, 1.3, 0, 0, 0), (self.in_game, .25, 0, 1, 0)
        # Out of a run some of it is the run itself.
        for name, share, cut in (("stands", .1, ((self.in_game, .6, 0, 0, 0), (self.in_game, 1., 0, 0, LIGHT))),
                                 ("runs", .75, ((self.in_game, 1., 0, 1, LIGHT),))):
            with self.subTest(name):
                slides = []
                for feel in (BEFORE, GAME):
                    self.player.tune(feel)
                    slides.append(self.slid(self.play(*before, *cut)[0][-round(1. / STEP):]))
                self.assertLess(slides[1], share * slides[0])

    def test_planned_steps_follow_a_slope(self):
        # The hills go up from y = 4 m to 12 m. A cut there, up, down and across the slope.
        slope, assets = np.tan(np.deg2rad(20)), copy(self.assets)
        assets.command = [*assets.command[:3], "--hills", "20", *assets.command[3:]]
        self.player = Player(assets)  # Only for this test.
        self.addCleanup(self.player.close)
        self.player.tune(GAME)
        way = ((1.0, 0, 0, 0, 0), (1.25, 1, 0, 0, 0), (.3, 0, 0, 0, 0), (1.75, 0, 1, 0, 0), (1.3, 0, 0, 0, 0))
        for yaw in (0, np.pi / 2, np.pi):
            with self.subTest(yaw=yaw):
                data = b"".join(INPUT.pack(STEP, x, y, camera, 0, DRAWN | self.in_game | flags) * round(seconds / STEP)
                                for seconds, x, y, camera, flags in (*way, (.5, 0, 0, yaw, 0), (.9, 0, 0, yaw, LIGHT)))
                rows = np.frombuffer(self.player.step(data, reset=True), "<f4").reshape(-1, self.player.size // 4)
                cut, level = rows[-round(.9 / STEP):], rows[round(.9 / STEP)]
                ball = min(foot[0, 2] for foot in self.feet(level[None]))
                for foot in self.feet(cut):
                    ground = slope * (np.clip(foot[:, 1], 4, 12) - 4)
                    above = (foot[:, 2] + cut[:, 3] - ground) * np.cos(np.deg2rad(20)) - ball
                    still = np.linalg.norm(np.diff(foot[:, :2], axis=0), axis=1) < .0005
                    self.assertGreater(above.min(), -.03)
                    self.assertGreater(np.count_nonzero(still), 30)
                    self.assertLess(np.percentile(above[1:][still], 90), .03)
                self.assertGreater(cut[:, 2].min(), 5)
                self.assertLess(cut[:, 2].max(), 11)

    def test_clips_take_over_without_a_jump(self):
        # A cut that ends, one that is run out of, and one that a jump breaks off. The body turns in an instant, and the feet
        # with it, but the planned ones must not add to that.
        start = (self.in_game, 1.3, 0, 0, 0), (self.in_game, .45, 0, 1, 0), (self.in_game, .7, 0, 0, 0)
        for name, stages in dict(ends=((1.6, 0, 0, LIGHT),), runs=((.6, 0, 0, LIGHT), (1., 0, -1, LIGHT)),
                                 jumps=((.35, 0, 0, LIGHT), (.03, 0, 0, LIGHT | JUMP), (1.2, 0, 0, LIGHT))).items():
            with self.subTest(name):
                jolts = []
                for feel in (BEFORE, GAME):
                    self.player.tune(feel)
                    frames, _ = self.play(*start, *((self.in_game, *stage) for stage in stages))
                    last = frames[-round(sum(stage[0] for stage in stages) / STEP):]
                    jolts.append(max(np.linalg.norm(np.diff(foot, 2, axis=0), axis=1).max() for foot in self.feet(last)))
                self.assertLess(jolts[1], jolts[0])

    def test_feel_waits_for_the_next_cut(self):
        def run(later):
            self.player.tune(GAME)
            self.play((self.in_game, 1.3, 0, 0, 0), (self.in_game, .45, 0, 1, 0), (self.in_game, .7, 0, 0, 0),
                      (self.in_game, .1, 0, 0, LIGHT))
            self.player.tune(later)
            rest = INPUT.pack(STEP, 0, 0, 0, 0, DRAWN | self.in_game) * 24
            return np.frombuffer(self.player.step(rest), "<f4").reshape(-1, self.player.size // 4)[:, :7]
        np.testing.assert_array_equal(run(OFF), run(GAME))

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
        for mode in self.prototypes:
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
            self.assertEqual(contacts, [0, 1, 1, 0, 1])
        elif self.player.about["source"] == "Genesis":
            self.assertEqual(contacts, [0, 0, 1, 1, 1])


if __name__ == "__main__":
    unittest.main()
