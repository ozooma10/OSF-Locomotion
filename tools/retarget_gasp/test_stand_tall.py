"""Tests for the posture given to every default clip."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from female_gait import Skeleton, q_conj, q_mul, q_rotate
from retarget_starfield import load_starfield_rig, retarget_clip
from stand_tall import CHEST, HEAD, StandTall
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"
IDLE = "Idle/M_Relaxed_Stand_Idle_Loop"
WALK = "Walk/M_Relaxed_Walk_Loop_F"
STOPS = ("Walk/M_Relaxed_Walk_Stop_F_Rfoot", "Run/M_Relaxed_Run_Stop_F_Lfoot", "Sprint/M_Relaxed_Sprint_Stop_F_Rfoot")
CROUCH = "Crouch/M_Relaxed_Crouch_Loop_F"
RISE = "Crouch/M_Relaxed_Transition_Crouch_to_Stand"


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class StandTallTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        uefn, rig = load_uefn_skeleton(UEFN), load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index = Skeleton(rig), rig.name_to_idx
        cls.pairs = {}
        for source in (IDLE, WALK, *STOPS, CROUCH, RISE):
            clip = retarget_clip(load_gasp_clip(DEFAULT_VAULT / "Animations" / f"{source}.uasset", uefn), uefn, rig,
                                 is_loop="_Loop" in source, apply_gaze_leveling=source != IDLE)
            if source == IDLE:
                posture = StandTall(rig, clip)
            before = np.array(clip.sf_local_rot)
            cls.pairs[source] = clip, posture.apply(clip), before

    def world(self, clip):
        return self.skeleton.world(np.array(clip.sf_local_pos), np.array(clip.sf_local_rot))

    def pitch(self, clip, name):
        """Forward tip of a bone from its bind pose in each frame, in degrees."""
        bone = self.index[name]
        held = q_mul(self.world(clip)[1][:, bone], q_conj(self.skeleton.world_bind[bone]))
        up = q_rotate(held, np.array([0.0, 0.0, 1.0]))
        right = q_rotate(held, np.array([1.0, 0.0, 0.0]))
        right /= np.linalg.norm(right[:, :2], axis=1, keepdims=True)
        return np.degrees(np.arctan2(up[:, 1] * right[:, 0] - up[:, 0] * right[:, 1], up[:, 2]))

    def test_steps_and_matching_data_stay_epics(self):
        skeleton = self.skeleton
        lower = [skeleton.com, skeleton.hips, *skeleton.legs[0], *skeleton.legs[1]]
        for source, (old, new, before) in self.pairs.items():
            with self.subTest(source):
                np.testing.assert_array_equal(np.array(old.sf_local_rot), before)
                self.assertIs(new.sf_local_pos, old.sf_local_pos)
                self.assertIs(new.features, old.features)
                for was, now in zip(self.world(old), self.world(new)):
                    np.testing.assert_array_equal(now[:, lower], was[:, lower])

    def test_standing_and_walking_bodies_rise_by_the_same_angle(self):
        for source in (IDLE, WALK):
            old, new, _ = self.pairs[source]
            for bone, raised in (("C_Chest", CHEST), ("C_Head", HEAD)):
                with self.subTest(source=source, bone=bone):
                    np.testing.assert_allclose(self.pitch(old, bone) - self.pitch(new, bone), raised, atol=0.5)
            np.testing.assert_allclose(new.sf_local_rot[0], new.sf_local_rot[-1], atol=0.02)

    def test_shoulders_and_hands_rise_clear_of_the_hips(self):
        for source in (IDLE, WALK):
            old, new = (self.world(clip)[0] for clip in self.pairs[source][:2])
            for out, (_, biceps, _, wrist), (hip, *_) in zip((-1, 1), self.skeleton.arms, self.skeleton.legs):
                with self.subTest(source=source, side=out):
                    self.assertGreater((new[:, biceps] - old[:, biceps])[:, 2].mean(), 0.02)
                    self.assertGreater((new[:, wrist] - old[:, wrist])[:, 2].mean(), 0.02)
                    self.assertGreater(((new[:, wrist] - old[:, wrist])[:, 0] * out).mean(), 0.02)

    def test_stops_brake_upright_and_meet_the_idle(self):
        for source in STOPS:
            old, new, _ = self.pairs[source]
            was, now = self.pitch(old, "C_Chest"), self.pitch(new, "C_Chest")
            entry = old.entry_window[0]
            halted = 1 + max(i for i, frame in enumerate(old.features) if frame.root_speed_xy > 0.1)
            with self.subTest(source):
                self.assertAlmostEqual(was[-1] - now[-1], CHEST, delta=0.5)
                self.assertAlmostEqual(was[entry] - now[entry], CHEST, delta=0.5)
                self.assertLess((now - now[-1])[halted:].max(), 0.45 * (was - was[-1])[halted:].max())
                # Straightening must not add a jerk of its own.
                self.assertLess(np.abs(np.diff(now)).max(), np.abs(np.diff(was)).max() + 0.3)

    def test_crouched_bodies_keep_epics_pose(self):
        old, new, _ = self.pairs[CROUCH]
        self.assertIs(new, old)
        old, new, _ = self.pairs[RISE]
        raised = self.pitch(old, "C_Chest") - self.pitch(new, "C_Chest")
        self.assertAlmostEqual(raised[0], 0, delta=0.1)
        self.assertAlmostEqual(raised[-1], CHEST, delta=0.5)
        self.assertLess(np.abs(np.diff(raised)).max(), 1.5)


if __name__ == "__main__":
    unittest.main()
