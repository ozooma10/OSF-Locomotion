"""Focused offline checks for the SOMA bridge and the replay scorer."""
import unittest

import numpy as np

from compare import measure
from generate import (
    DEFAULT_RIG, DEFAULT_VAULT, SOMA_SKELETON_PRIM_PATH, STOPS, Retarget, anchor, bake, compute_fk,
    generate, get_asset_file, load_skeleton_from_usd, load_standard, load_starfield_rig, load_uefn_skeleton, wp,
)


class Contacts(unittest.TestCase):
    def test_support_and_swing(self):
        x = np.linspace(0, .03, 12)
        path = np.column_stack((x, x * 0, x * 0 + .11))
        corrected, contact = anchor(path, np.ones(12), .115, np.zeros_like(path))
        self.assertTrue(np.all(contact == 1))
        self.assertLess(np.ptp(corrected[:, 0]), .01)
        self.assertAlmostEqual(corrected[:, 2].min(), .115)
        path[:, 2] += .3
        free, contact = anchor(path, np.ones(12), .115, np.zeros_like(path))
        np.testing.assert_allclose(free, path, atol=1e-9)
        self.assertTrue(np.all(contact == 0))

    def test_known_travel_and_missing_support(self):
        foot = np.zeros((4, 3))
        points = {s + "_" + part: foot for s in "lr" for part in ("foot", "toe", "calf")}
        points["c_hips"] = foot
        foot[:, 0] = np.arange(4) * .01
        self.assertAlmostEqual(measure(points)["low_ankle_cm_s"], 60.)
        foot[:, 2] = .20
        with self.assertRaises(ValueError):
            measure(points)

    def test_context_bounds(self):
        for first in (2, 58):
            with self.assertRaises(ValueError):
                generate(None, None, np.zeros(100), first, 13)


class RoundTrip(unittest.TestCase):
    def test_standard_stops(self):
        wp.init()
        skeleton = load_skeleton_from_usd(get_asset_file("human", "soma_base_skel_minimal_no_root.usd"),
                                          SOMA_SKELETON_PRIM_PATH)
        rig = load_starfield_rig(DEFAULT_RIG)
        ue = load_uefn_skeleton(DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset")
        rt = Retarget(rig, skeleton)
        self.assertEqual(len(STOPS), 2)
        for spec in STOPS:
            clip = load_standard(spec, rig, ue)
            poses = np.array([rt.encode(clip, i) for i in range(16, 62)])
            # Verify the axis and scale on a forward sprint, then test the inverse on asymmetric poses.
            self.assertGreater(poses[-1, 0, 2] - poses[0, 0, 2], 2.5)
            for i in (16, 29, 46, 61):
                pos, rot = clip.sf_local_pos[i].copy(), clip.sf_local_rot[i].copy()
                p0, r0 = compute_fk(rt.parents, pos, rot)
                rt.decode(poses[i-16], clip.root_pos_world[i], pos, rot)
                p, r = compute_fk(rt.parents, pos, rot)
                np.testing.assert_allclose(p[rt.sf["C_Hips"]], p0[rt.sf["C_Hips"]], atol=1e-5)
                for bone, _ in rt.mapping.values():
                    self.assertAlmostEqual(abs(np.dot(r0[bone], r[bone])), 1, places=5)
            result = bake(rt, clip, 16, poses, np.zeros((len(poses), 4)))
            self.assertEqual(result.entry_window, clip.entry_window)
            self.assertEqual(result.root_pos_world, clip.root_pos_world)
            for i in (*range(17), *range(61, clip.num_frames)):
                self.assertEqual(result.sf_local_pos[i], clip.sf_local_pos[i])
                self.assertEqual(result.sf_local_rot[i], clip.sf_local_rot[i])


if __name__ == "__main__":
    unittest.main()
