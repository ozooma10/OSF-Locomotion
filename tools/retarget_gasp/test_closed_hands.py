"""Tests for the closed hands of walking and running bodies."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from closed_hands import FIST, WALK, ClosedHands
from female_gait import Skeleton, q_conj, q_exp, q_log, q_mul, q_rotate, unit
from retarget_starfield import load_starfield_rig, retarget_clip
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"
WALKS = ("Walk/M_Relaxed_Walk_Loop_F", "Walk/M_Neutral_Walk_Loop_LL")
RUNS = ("Run/M_Relaxed_Run_Loop_F", "Sprint/M_Relaxed_Sprint_Loop_F")
START = "Walk/M_Relaxed_Walk_Start_F_Lfoot"
STOP = "Sprint/M_Relaxed_Sprint_Stop_F_Rfoot"
TURNS = ("Walk/M_Relaxed_Walk_Turn_180_L_Lfoot", "Run/M_Relaxed_Run_Turn_L_180_Lfoot")
RUN_LANDING = "Jump/M_Relaxed_Jump_F_Land_Run_Light_Lfoot"
OPEN = ("Idle/M_Relaxed_Stand_Idle_Loop", "Crouch/M_Relaxed_Crouch_Loop_F", "Jump/M_Relaxed_Jump_Loop_Fall",
        "Jump/M_Relaxed_Jump_F_Land_Stand_Light_Lfoot", "Avoidance/M_Neutral_avoid_idle_move_0_6m_F_Rfoot")
FINGERTIP = 0.022  # m, from the last joint
TOUCHING = 0.015   # m between the middle of the thumb and that of a finger


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class ClosedHandsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        uefn, rig = load_uefn_skeleton(UEFN), load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index, cls.hands = Skeleton(rig), rig.name_to_idx, ClosedHands(rig)
        cls.pairs = {}
        for source in (*WALKS, *RUNS, START, STOP, *TURNS, RUN_LANDING, *OPEN):
            clip = retarget_clip(load_gasp_clip(DEFAULT_VAULT / "Animations" / f"{source}.uasset", uefn), uefn, rig,
                                 is_loop="_Loop" in source)
            cls.pairs[source] = clip, cls.hands.apply(clip)

    def finger(self, rot, side, name):
        """Joints and tip of a finger in the wrist's frame."""
        bones = [self.index[f"{side}_{name}{joint}"] for joint in ("", "1", "2")]
        place, turned, points = np.zeros((len(rot), 3)), np.tile([0.0, 0, 0, 1], (len(rot), 1)), []
        if name == "Pinky":  # hangs from a palm bone that never moves
            cup = self.index[f"{side}_Cup"]
            place, turned = place + self.skeleton.bind_pos[cup], np.tile(self.skeleton.bind_rot[cup], (len(rot), 1))
        for bone in bones:
            place = place + q_rotate(turned, np.tile(self.skeleton.bind_pos[bone], (len(rot), 1)))
            turned = q_mul(turned, rot[:, bone])
            points.append(place)
        return np.stack([*points, place + q_rotate(turned, np.tile([FINGERTIP, 0, 0], (len(rot), 1)))], 1)

    def bend(self, clip):
        """Bend from the knuckle to the tip of each finger but the thumb, summed over its two outer joints, in degrees."""
        rot = np.array(clip.sf_local_rot)
        bends = []
        for side in "LR":
            for name in FIST:
                if name == "Thumb":
                    continue
                bones = unit(np.diff(self.finger(rot, side, name), axis=1))
                bends.append(np.degrees(np.arccos(np.clip((bones[:, 1:] * bones[:, :-1]).sum(-1), -1, 1))).sum(1))
        return np.array(bends)

    def test_only_fingers_change(self):
        others = [i for i in range(len(self.skeleton.parents)) if i not in self.hands.fist]
        for source, (old, new) in self.pairs.items():
            with self.subTest(source):
                self.assertIs(new.features, old.features)
                self.assertIs(new.sf_local_pos, old.sf_local_pos)
                np.testing.assert_array_equal(np.array(new.sf_local_rot)[:, others], np.array(old.sf_local_rot)[:, others])

    def test_walks_carry_loose_fists_and_runs_tight_ones(self):
        for source in WALKS:
            old, new = map(self.bend, self.pairs[source])
            with self.subTest(source):
                self.assertGreater(new.min(), 90)
                self.assertGreater((new - old).mean(), 40)
        for source in RUNS:
            old, new = map(self.bend, self.pairs[source])
            with self.subTest(source):
                self.assertGreater(new.min(), 135)
                self.assertGreater(np.ptp(old, axis=1).max(), 40)  # Epic's fingers flap
                self.assertLess(np.ptp(new, axis=1).max(), 0.1)

    def test_other_poses_keep_epics_hands(self):
        for source in OPEN:
            old, new = self.pairs[source]
            with self.subTest(source):
                self.assertIs(new, old)

    def test_hands_close_as_a_walk_starts_and_open_as_a_sprint_stops(self):
        old, new = map(self.bend, self.pairs[START])
        np.testing.assert_allclose(new[:, 0], old[:, 0], atol=2)
        self.assertGreater(new[:, -1].min(), 90)
        old, new = map(self.bend, self.pairs[STOP])
        self.assertGreater(new[:, 0].min(), 135)
        np.testing.assert_allclose(new[:, -1], old[:, -1], atol=2)

    def test_hands_stay_closed_through_turns_and_running_landings(self):
        for source, least in zip((*TURNS, RUN_LANDING), (80, 135, 135)):
            with self.subTest(source):
                self.assertGreater(self.bend(self.pairs[source][1]).min(), least)

    def test_fingers_never_snap(self):
        for source in (START, STOP, *TURNS):
            rot = np.array(self.pairs[source][1].sf_local_rot)[:, list(self.hands.fist)]
            step = np.degrees(np.linalg.norm(q_log(q_mul(q_conj(rot[:-1]), rot[1:])), axis=-1))
            with self.subTest(source):
                self.assertLess(step.max() * self.pairs[source][1].fps, 450)

    def test_thumb_lies_across_the_fingers(self):
        """From a loose fist to a tight one it touches them without sinking in."""
        along = np.linspace(0, 1, 21)[:, None]

        def middle(points):
            return np.concatenate([a + (b - a) * along for a, b in zip(points, points[1:])])

        relaxed = np.array(self.pairs[WALKS[0]][1].sf_local_rot)[:1]
        for share in np.linspace(0, 1, 6):
            rot = relaxed.copy()
            for bone, fist in self.hands.fist.items():
                rot[:, bone] = q_mul(rot[:, bone], q_exp(share * q_log(q_mul(q_conj(rot[:, bone]), fist))))
            for side in "LR":
                thumb = middle(self.finger(rot, side, "Thumb")[0, 1:])
                for name in ("Index", "Middle", "Ring"):
                    gap = np.linalg.norm(thumb[:, None] - middle(self.finger(rot, side, name)[0]), axis=-1).min()
                    with self.subTest(share=share, side=side, finger=name):
                        self.assertGreater(gap, TOUCHING)
                        if share == 1 and name != "Ring":
                            self.assertLess(gap, TOUCHING + 0.006)


if __name__ == "__main__":
    unittest.main()
