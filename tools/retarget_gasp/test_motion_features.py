"""Exercise the shared baker without a GASP vault, rig or animation file."""
import math
import unittest

from motion_features import extract_motion_features


class MotionFeatureTests(unittest.TestCase):
    def setUp(self):
        self.tracks = dict(
            fps=2.0, is_loop=False, ankle_z=0.1,
            root_pos_world=[(0, 0, 0), (0, 1, 0), (0, 2, 0)],
            root_yaw_world=[0.0] * 3,
            left_foot=[(-0.1, 0, 0.1), (-0.1, 0.5, 0.2), (-0.1, 0, 0.1)],
            right_foot=[(0.1, 0, 0.1)] * 3,
            hips=[(0, 0, 1), (0, 0, 1.1), (0, 0, 1)],
        )

    def test_travel_and_contact_fallback(self):
        result = extract_motion_features(**self.tracks)
        start, middle, end = result.frames
        self.assertEqual(result.peak_root_speed, 2.0)
        self.assertEqual((result.min_foot_z, result.max_foot_z), (0.1, 0.2))
        self.assertEqual(start.traj_pos_xy[0], (0, -0.4))
        self.assertEqual(end.traj_pos_xy[-1], (0, 2))
        self.assertEqual(start.l_foot_vel[1], 1.0)
        self.assertAlmostEqual(end.hips_vel[2], -0.2)
        self.assertEqual((middle.contact_l, middle.contact_r), (0, 1))
        self.assertEqual(start.contact_l, 1)

    def test_curved_loop_continues_in_rotated_frame(self):
        self.tracks.update(is_loop=True, root_yaw_world=[0, math.pi / 4, math.pi / 2])
        start, _, end = extract_motion_features(**self.tracks).frames
        for a, b in zip(start.traj_pos_xy, end.traj_pos_xy):
            self.assertAlmostEqual(a[0], b[0])
            self.assertAlmostEqual(a[1], b[1])
        self.assertAlmostEqual(end.root_yaw_rate, math.pi / 2)
        self.assertAlmostEqual(end.traj_dir_xy[-1][0], -1)
        self.assertAlmostEqual(end.traj_pos_xy[-1][1], 2)

    def test_authored_curves_airborne_and_missing_samples(self):
        motion = extract_motion_features(
            **self.tracks, frame_in_air=[False, True, False],
            contact_l=[0.25, 1], contact_r=[-1, 1], enable_warping=[2],
            disable_additive_leans=[0.5],
        )
        first, air, last = motion.frames
        self.assertEqual((first.contact_l, first.contact_r), (0.25, 0))
        self.assertEqual((first.enable_warping, first.disable_additive_leans), (1, 0.5))
        self.assertEqual((air.contact_l, air.contact_r), (0, 0))
        self.assertEqual((last.contact_l, last.enable_warping), (1, 0))

    def test_invalid_tracks(self):
        for invalid in (dict(fps=0), dict(fps=math.nan), dict(hips=[]),
                        dict(frame_in_air=[False]), dict(root_yaw_world=[0])):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                extract_motion_features(**{**self.tracks, **invalid})
