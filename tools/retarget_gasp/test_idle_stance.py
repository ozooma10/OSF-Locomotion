"""Tests for the stance of the standard idle and the clips that meet it."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from closed_hands import ClosedHands
from female_gait import LOOPS, Skeleton, q_conj, q_log, q_mul, q_rotate, turn, unit
from idle_stance import FIDGET, STANCE, IdleStance
from retarget_starfield import apply_mesh_space_upper_body_deltas, compute_mesh_space_lean_deltas, load_starfield_rig, retarget_clip
from stand_tall import StandTall
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"
IDLE = "Idle/M_Relaxed_Stand_Idle_Loop"
NEUTRAL_IDLE = "Idle/M_Neutral_Stand_Idle_Loop"
WALK = "Walk/M_Relaxed_Walk_Loop_F"
STARTS = ("Walk/M_Relaxed_Walk_Start_F_Lfoot", "Run/M_Relaxed_Run_Start_F_Rfoot")
STOPS = ("Walk/M_Relaxed_Walk_Stop_F_Rfoot", "Run/M_Relaxed_Run_Stop_F_Lfoot", "Sprint/M_Relaxed_Sprint_Stop_F_Rfoot")
STEPS = ("Avoidance/M_Neutral_avoid_idle_move_0_6m_F_Rfoot", "Avoidance/M_Neutral_avoid_idle_move_0_6m_LL_Lfoot")
LANDINGS = ("Jump/M_Relaxed_Jump_F_Land_Stand_Heavy_Lfoot", "Jump/M_Relaxed_Jump_LR_Land_Stand_Heavy_Rfoot")
BENDS = ("Idle/M_Relaxed_Stand_Idle_Break_v09", "Idle/M_Relaxed_Stand_Idle_Break_v10")
CROUCH_DOWN = "Crouch/M_Relaxed_Transition_Stand_to_Crouch"
WALK_TURN = "Walk/M_Relaxed_Walk_Turn_180_L_Lfoot"
STAND_TURN = "Idle/M_Relaxed_Stand_Turn_180_R"
UNTOUCHED = (WALK, "Run/M_Relaxed_Run_Loop_F", "Crouch/M_Relaxed_Crouch_Loop_F", "Jump/M_Relaxed_Jump_Loop_Fall")


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class IdleStanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        uefn, rig = load_uefn_skeleton(UEFN), load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index = Skeleton(rig), rig.name_to_idx

        def load(source):
            return retarget_clip(load_gasp_clip(DEFAULT_VAULT / "Animations" / f"{source}.uasset", uefn), uefn, rig,
                                 is_loop="_Loop" in source,
                                 apply_gaze_leveling="Stand_Idle_" not in source and "avoid_idle_move_" not in source)

        posture, hands = StandTall(rig, load(IDLE), load(WALK)), ClosedHands(rig)
        to_relaxed = compute_mesh_space_lean_deltas(load(IDLE), load(NEUTRAL_IDLE), rig)

        def upright(source):
            clip = load(source)
            if source == NEUTRAL_IDLE or source in STEPS:
                apply_mesh_space_upper_body_deltas(clip, to_relaxed, rig)
            return posture.apply(clip)

        cls.learned = []

        def learn(source):
            cls.learned.append(source)
            return upright(source.removesuffix(".uasset"))

        cls.stance = IdleStance(rig, posture, hands, learn)
        cls.pairs = {}
        for source in (IDLE, *STARTS, *STOPS, *STEPS, *LANDINGS, *BENDS, CROUCH_DOWN, WALK_TURN, STAND_TURN, *UNTOUCHED):
            clip = upright(source)
            cls.pairs[source] = clip, cls.stance.apply(clip)

    def world(self, clip):
        return self.skeleton.world(np.array(clip.sf_local_pos), np.array(clip.sf_local_rot))

    def turned(self, clip, name):
        """Average turn to the left, tip to the back and rise of the right side of a bone, in degrees."""
        bone = self.index[name]
        held = q_mul(self.world(clip)[1][:, bone], q_conj(self.skeleton.world_bind[bone]))
        ahead, right = (q_rotate(held, np.array(axis)) for axis in ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0]))
        return np.degrees([np.arctan2(-ahead[:, 0], ahead[:, 1]).mean(), np.arcsin(ahead[:, 2]).mean(),
                           np.arcsin(right[:, 2]).mean()])

    def apart(self, a, b):
        """Largest distance between the joints of two poses, in metres."""
        return np.linalg.norm(a - b, axis=-1).max()

    def bend(self, clip):
        """How far the chest leaves the first pose to either side, in degrees."""
        chest = self.world(clip)[1][:, self.index["C_Chest"]]
        return np.degrees(np.abs(q_log(q_mul(chest, q_conj(chest[:1])))[:, 1])).max()

    def test_he_stands_at_ease_with_more_weight_on_the_right_leg(self):
        old, new = self.pairs[IDLE]
        (was, _), (now, turned) = self.world(old), self.world(new)
        com, feet = self.skeleton.com, [leg[2] for leg in self.skeleton.legs]
        self.assertAlmostEqual((now - was)[:, com, 0].mean(), STANCE.weight, delta=0.001)
        nearer = np.abs(now[:, feet, 0] - now[:, com, :1]).mean(0)
        self.assertLess(nearer[1], nearer[0] - 0.05)
        self.assertAlmostEqual(np.ptp(now[:, feet, 0], axis=1).mean(), 0.24, delta=0.005)  # Epic's are 32 cm apart
        for i, out in ((0, 1), (1, -1)):
            heading = np.degrees(self.skeleton.foot_heading(turned[:, feet[i]], i)).mean()
            self.assertAlmostEqual(out * heading, STANCE.toes[i], delta=0.5)
        for i, bone in enumerate(("C_Hips", "C_Chest", "C_Head")):
            wanted = STANCE.turned[i], STANCE.raised[i], STANCE.rolled[i]
            np.testing.assert_allclose(self.turned(new, bone) - self.turned(old, bone), wanted, atol=1.0, err_msg=bone)

    def test_arms_hang_clear_of_the_hips(self):
        world = self.world(self.pairs[IDLE][1])[0]
        for out, arm, (_, biceps, forearm, wrist), (hip, *_) in zip(
                (-1, 1), STANCE.arms, self.skeleton.arms, self.skeleton.legs):
            upper, lower = unit(world[:, forearm] - world[:, biceps]), unit(world[:, wrist] - world[:, forearm])
            self.assertAlmostEqual(np.degrees(np.arccos((upper * lower).sum(1))).mean(), arm.elbow, delta=1.5)
            self.assertGreater((out * (world[:, wrist] - world[:, hip])[:, 0]).min(), 0.12)

    def test_idle_loops_on_feet_that_stay_put(self):
        old, new = self.pairs[IDLE]
        world = self.world(new)[0]
        self.assertLess(self.apart(world[0], world[-1]), 1e-6)
        for _, _, ankle, toe in self.skeleton.legs:
            for bone in (ankle, toe):
                was, now = (np.ptp(self.world(clip)[0][:, bone, :2], axis=0).max() for clip in (old, new))
                self.assertLess(now, was + 0.002)
        was, now = (np.ptp(self.world(clip)[0][:, self.skeleton.com, 0]) for clip in (old, new))
        self.assertAlmostEqual(now, STANCE.sway * was, delta=0.001)

    def test_clips_meet_the_idle(self):
        rest = self.world(self.pairs[IDLE][1])[0]
        ends = [(source, 0) for source in (*STARTS, *STEPS, *BENDS, CROUCH_DOWN)]
        ends += [(source, -1) for source in (*STOPS, *STEPS, *LANDINGS, *BENDS)]
        was = self.world(self.pairs[IDLE][0])[0]
        for source, end in ends:
            old, new = (self.world(clip)[0][end] for clip in self.pairs[source])
            gap, before = (min(self.apart(pose, frame) for frame in loop) for pose, loop in ((new, rest), (old, was)))
            with self.subTest(source=source, end=end):
                self.assertLess(gap, before + 0.02)

    def test_moving_bodies_keep_their_clips(self):
        for source in UNTOUCHED:
            with self.subTest(source):
                self.assertIs(self.pairs[source][1], self.pairs[source][0])
        for source, end in (*((s, -1) for s in STARTS), *((s, 0) for s in STOPS), (CROUCH_DOWN, -1)):
            old, new = (self.world(clip)[0][end] for clip in self.pairs[source])
            with self.subTest(source):
                self.assertLess(self.apart(old, new), 0.001)
        old, new = (self.world(clip)[0] for clip in self.pairs[WALK_TURN])
        self.assertLess(self.apart(old[:, :1], new[:, :1]), 0.001)

    def test_first_step_is_back_on_epics_path_early(self):
        """Matching compares the feet, so a late change would pick another way into a turn."""
        for source in STARTS:
            old, new = self.pairs[source]
            moved = np.linalg.norm((self.world(new)[0] - self.world(old)[0])[..., :2], axis=2)
            contact = np.array([[frame.contact_l, frame.contact_r] for frame in old.features]) >= 0.5
            for i, leg in enumerate(self.skeleton.legs):
                up = int(np.argmin(contact[:, i]))
                down = up + int(np.argmax(contact[up:, i]))
                with self.subTest(source=source, foot=i):
                    self.assertAlmostEqual(moved[0, leg[2]], np.linalg.norm(STANCE.feet[i]), delta=0.01)
                    # The body still settles then, which the leg gives way to by a few millimetres.
                    self.assertLess(moved[up + int(np.ceil(0.5 * (down - up))):, leg[2]].max(), 0.01)

    def test_feet_take_a_whole_step_to_cross_over_in_a_standing_turn(self):
        """The right foot is already leaving the ground in the first frame, and once jerked aside there."""
        old, new = self.pairs[STAND_TURN]
        yaw = np.array(old.root_yaw_world)
        moved = (self.world(new)[0] - self.world(old)[0])[:, [leg[2] for leg in self.skeleton.legs], :2]
        across = np.stack([turn(yaw, moved[:, i]) for i in (0, 1)], 1)
        self.assertLess(np.linalg.norm(np.diff(across, axis=0), axis=-1).max(), 0.025)

    def test_braking_foot_lands_near_epics_footprint(self):
        """The game finds that foot by how far ahead of the hips it is, then holds it in place. A jog brakes so hard that
        the stance is already coming in when it lands."""
        for source, limit in zip(STOPS, (0.012, 0.035, 0.012)):
            old, new = self.pairs[source]
            moved = np.linalg.norm((self.world(new)[0] - self.world(old)[0])[..., :2], axis=2)
            speed = np.array([frame.root_speed_xy for frame in old.features])
            contact = np.array([[frame.contact_l, frame.contact_r] for frame in old.features]) >= 0.5
            for i, (_, _, ankle, _) in enumerate(self.skeleton.legs):
                braking = contact[:, i] & (speed > 0.3)
                with self.subTest(source=source, foot=i):
                    self.assertLess(moved[braking, ankle].max(initial=0), limit)

    def test_landings_keep_the_hands_off_the_thighs(self):
        """The stance waits until he has straightened up, because Epic's arms swing wide while he is folded."""
        for source in LANDINGS:
            world = self.world(self.pairs[source][1])[0]
            for (*_, wrist), (hip, knee, *_) in zip(self.skeleton.arms, self.skeleton.legs):
                thigh, hand = world[:, knee] - world[:, hip], world[:, wrist] - world[:, hip]
                along = np.clip((hand * thigh).sum(1) / (thigh ** 2).sum(1), 0, 1)
                with self.subTest(source):
                    self.assertGreater(np.linalg.norm(hand - along[:, None] * thigh, axis=1).min(), 0.10)

    def test_fidgets_keep_him_upright_over_his_feet(self):
        for source in BENDS:
            old, new = self.pairs[source]
            com = self.world(new)[0][:, self.skeleton.com, 0]
            with self.subTest(source):
                self.assertGreater(self.bend(old), 20)
                self.assertLess(self.bend(new), FIDGET.chest[1] + 5)
                self.assertLess(np.abs(com - com[0]).max(), FIDGET.furthest + 0.005)

    def test_resting_hands_close_a_little(self):
        old, new = self.pairs[IDLE]
        for bone, fist in self.stance.hands.fist.items():
            was, now = (np.linalg.norm(q_log(q_mul(q_conj(np.array(clip.sf_local_rot)[:, bone]), fist)), axis=1)
                        for clip in (old, new))
            np.testing.assert_allclose(now, (1 - STANCE.fist) * was, atol=0.01)

    def test_builder_checks_every_loop_it_learns_from(self):
        self.assertEqual(set(self.learned), set(LOOPS))


if __name__ == "__main__":
    unittest.main()
