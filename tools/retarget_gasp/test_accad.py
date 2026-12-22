"""Tests for the ACCAD Female 1 loop importer."""
import math
import unittest

from accad_bvh import _contacts, _seat, _symmetric, build_loops
from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from bandai_bvh import extract_relaxed_finger_rots
from build_female_pack import REPO_ROOT
from female_style import retarget_gasp_female_clip
from retarget_starfield import compute_fk, load_starfield_rig
from uasset_reader import load_gasp_clip, load_uefn_skeleton

SOURCE = REPO_ROOT / "build/third_party/accad-female1"
SKELETON = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"


class TrackTests(unittest.TestCase):
    def test_swing_passing_low_is_not_a_contact(self):
        # Ten frames planted, then ten swinging forward at the same height.
        y = [-0.1 * f for f in range(11)] + [-1.0 + 0.1 * f for f in range(1, 11)]
        contact = _contacts([(0.0, v, 0.0) for v in y], speed=3.0, fps=30.0)
        self.assertEqual(contact[5], 1.0)
        self.assertEqual(contact[15], 0.0)

    def test_each_planted_phase_is_seated(self):
        z = [0.02] * 5 + [0.2] * 5 + [0.04] * 5 + [0.2] * 5 + [0.02]
        contact = [1.0 if v < 0.1 else 0.0 for v in z]
        seated = [p[2] for p in _seat([(0.0, 0.0, v) for v in z], contact)]
        for f, c in enumerate(contact):
            if c:
                self.assertAlmostEqual(seated[f], 0.0)
            else:
                self.assertGreater(seated[f], 0.15)

    def test_symmetric_steps_mirror_half_a_stride_apart(self):
        tracks = {"LeftFoot": [(float(f % 8),) for f in range(9)], "RightFoot": [(float(f * f % 8),) for f in range(9)]}
        out = _symmetric(tracks, lambda v: v, lambda a, b: (0.5 * (a[0] + b[0]),))
        for f in range(9):
            self.assertEqual(out["LeftFoot"][f], out["RightFoot"][(f + 4) % 8])


@unittest.skipUnless(SOURCE.is_dir() and DEFAULT_RIG.is_file() and SKELETON.is_file(), "ACCAD, GASP or rig source missing")
class LoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = load_starfield_rig(DEFAULT_RIG)
        skeleton = load_uefn_skeleton(SKELETON)
        raw = load_gasp_clip(DEFAULT_VAULT / "Animations/Idle/M_Relaxed_Stand_Idle_Loop.uasset", skeleton)
        cls.idle = retarget_gasp_female_clip(raw, skeleton, cls.rig, is_loop=True, apply_gaze_leveling=False)
        cls.loops = build_loops(SOURCE, cls.rig, cls.idle, extract_relaxed_finger_rots(cls.idle, cls.rig))

    def positions(self, clip):
        parents = [b.parent for b in self.rig.bones]
        return [compute_fk(parents, p, r)[0] for p, r in zip(clip.sf_local_pos, clip.sf_local_rot)]

    def test_loops_close_and_planted_feet_hold(self):
        ix = self.rig.name_to_idx
        for slot, clip in self.loops.items():
            frames = self.positions(clip)
            with self.subTest(slot):
                self.assertLess(max(math.dist(a, b) for a, b in zip(frames[0], frames[-1])), 1e-4)
                for bone, side in (("L_Foot", "contact_l"), ("R_Foot", "contact_r")):
                    planted = [f for f in range(clip.num_frames - 1) if getattr(clip.features[f], side) >= 1.0]
                    self.assertTrue(planted)
                    slips = [math.hypot(b[0] - a[0], b[1] - a[1] + clip.peak_root_speed / clip.fps) * clip.fps
                             for a, b in ((frames[f][ix[bone]], frames[f + 1][ix[bone]]) for f in planted)]
                    self.assertLess(sum(slips) / len(slips), max(0.02, 0.15 * clip.peak_root_speed))

    def test_idle_keeps_the_current_stance_with_hands_down(self):
        ix = self.rig.name_to_idx
        stance = self.positions(self.idle)[0]
        for frame in self.positions(self.loops["idle.standing"]):
            for bone in ("L_Foot", "R_Foot"):
                self.assertLess(math.dist(frame[ix[bone]], stance[ix[bone]]), 0.002)
            self.assertGreater(frame[ix["C_Head"]][2], stance[ix["C_Head"]][2] - 0.08)
            # No gestures: they would repeat with the loop.
            for side in "LR":
                self.assertLess(frame[ix[f"{side}_Wrist"]][2], frame[ix["C_Hips"]][2])

    def test_run_twist_and_idle_sway_stay_calm(self):
        ix = self.rig.name_to_idx
        parents = [b.parent for b in self.rig.bones]

        def across(clip, left, right):
            """Heading and side tilt, in degrees, of the line between two bones in each frame."""
            out = []
            for pos, rot in zip(clip.sf_local_pos, clip.sf_local_rot):
                world = compute_fk(parents, pos, rot)[0]
                x, y, z = (b - a for a, b in zip(world[ix[left]], world[ix[right]]))
                out.append((math.degrees(math.atan2(y, x)), math.degrees(math.atan2(z, math.hypot(x, y)))))
            return out

        run, idle = self.loops["run.forward"], self.loops["idle.standing"]
        twist = [c[0] - h[0] for c, h in zip(across(run, "L_Biceps", "R_Biceps"), across(run, "L_Thigh", "R_Thigh"))]
        tilt = [h[1] for h in across(idle, "L_Thigh", "R_Thigh")]
        self.assertLess(max(twist) - min(twist), 45.0)
        self.assertLess(max(tilt) - min(tilt), 4.5)


if __name__ == "__main__":
    unittest.main()
