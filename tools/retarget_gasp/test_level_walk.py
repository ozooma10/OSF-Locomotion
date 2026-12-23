"""Tests for taking the lean out of walking curves and turns."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from female_gait import Skeleton, q_unit
from level_walk import LevelWalk, tilt
from retarget_starfield import load_starfield_rig, retarget_clip
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"
WALK = "Walk/M_Relaxed_Walk_Loop_F"
CURVES = tuple(f"Walk/M_Neutral_Walk_Arc_F_Small_{side}" for side in "LR")
TURNS = ("Walk/M_Relaxed_Walk_Turn_090_L_Rfoot", "Walk/M_Relaxed_Walk_Turn_180_R_Lfoot")
RUN_CURVE = "Run/M_Neutral_Run_Arc_Small_L"


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class LevelWalkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        uefn, rig = load_uefn_skeleton(UEFN), load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index = Skeleton(rig), rig.name_to_idx
        cls.old = {source: retarget_clip(load_gasp_clip(DEFAULT_VAULT / "Animations" / f"{source}.uasset", uefn), uefn,
                                         rig, is_loop=source not in TURNS)
                   for source in (WALK, *CURVES, *TURNS, RUN_CURVE)}
        level = LevelWalk(rig, cls.old[WALK])
        cls.new = {source: level.apply(clip) for source, clip in cls.old.items()}

    def world(self, clip):
        return self.skeleton.world(np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot)))

    def lean(self, clip):
        """How far the chest tips forward and to its right in each frame, in degrees."""
        return tilt(self.skeleton, self.world(clip)[1], self.index["C_Chest"])[:2]

    def test_curves_are_as_level_as_the_straight_walk(self):
        straight = self.lean(self.old[WALK])[1].mean()
        for source in CURVES:
            with self.subTest(source):
                self.assertGreater(abs(self.lean(self.old[source])[1].mean() - straight), 10)
                self.assertLess(abs(self.lean(self.new[source])[1].mean() - straight), 1.0)

    def test_turns_push_off_with_half_the_bend(self):
        walking = self.lean(self.old[WALK])[0].max()
        for source in TURNS:
            was, now = (self.lean(clip[source])[0] for clip in (self.old, self.new))
            with self.subTest(source):
                self.assertGreater(was.max() - walking, 12)
                self.assertLess(now.max() - walking, 0.6 * (was.max() - walking))
                np.testing.assert_allclose(now[[0, -1]], was[[0, -1]], atol=0.1)
                # Straightening must not add a jerk of its own.
                self.assertLess(np.abs(np.diff(now)).max(), np.abs(np.diff(was)).max() + 0.3)

    def test_steps_and_matching_data_stay_epics(self):
        ankles = [leg[2] for leg in self.skeleton.legs]
        for source, old in self.old.items():
            new = self.new[source]
            (was, was_rot), (now, now_rot) = self.world(old), self.world(new)
            with self.subTest(source):
                self.assertIs(new.features, old.features)
                self.assertIs(new.sf_local_pos, old.sf_local_pos)
                np.testing.assert_allclose(now[:, ankles], was[:, ankles], atol=0.006)
                np.testing.assert_allclose(np.abs((now_rot * was_rot).sum(-1))[:, ankles], 1, atol=1e-6)

    def test_other_clips_stay_as_they_are(self):
        for source in (WALK, RUN_CURVE):
            self.assertIs(self.new[source], self.old[source])


if __name__ == "__main__":
    unittest.main()
