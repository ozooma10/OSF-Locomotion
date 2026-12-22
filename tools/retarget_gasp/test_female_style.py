"""Unit and integration tests for female retargeting style and Bandai Namco BVH pipeline."""
from __future__ import annotations

import math
import unittest
from pathlib import Path

from asset_paths import DEFAULT_RIG as SF_RIG, DEFAULT_VAULT as VAULT
from bandai_bvh import (
    extract_relaxed_finger_rots,
    find_best_loop_window,
    load_bvh,
    retarget_bandai_loop,
)
from female_style import retarget_gasp_female_clip
from motion_math import q_rot, q_yaw_z
from retarget_starfield import (
    compute_fk,
    load_starfield_rig,
    retarget_clip,
    v_dot,
    v_len,
    v_norm,
    v_sub,
)
from uasset_reader import load_gasp_clip, load_uefn_skeleton

REPO_ROOT = Path(__file__).resolve().parents[2]
BANDAI_D2 = (
    REPO_ROOT
    / "build"
    / "third_party"
    / "bandai-namco-motion"
    / "dataset"
    / "Bandai-Namco-Research-Motiondataset-2"
    / "data"
)


def _measure_clip_geometry(rc, sf):
    parents = [b.parent for b in sf.bones]
    idx = sf.name_to_idx
    kdx, fdx, edx, wdx, pr, sp, abd = [], [], [], [], [], [], []
    for f in range(rc.num_frames):
        wp, _ = compute_fk(parents, rc.sf_local_pos[f], rc.sf_local_rot[f])
        kdx.append((wp[idx["R_Calf"]][0] - wp[idx["L_Calf"]][0]) * 100.0)
        fdx.append((wp[idx["R_Foot"]][0] - wp[idx["L_Foot"]][0]) * 100.0)
        edx.append((wp[idx["R_Forearm"]][0] - wp[idx["L_Forearm"]][0]) * 100.0)
        wdx.append((wp[idx["R_Wrist"]][0] - wp[idx["L_Wrist"]][0]) * 100.0)
        hl = v_sub(wp[idx["R_Thigh"]], wp[idx["L_Thigh"]])
        pr.append(math.degrees(math.atan2(hl[2], max(1e-4, abs(hl[0])))))
        st = v_sub(wp[idx["C_Chest"]], wp[idx["C_Hips"]])
        sp.append(math.degrees(math.atan2(st[1], max(1e-4, st[2]))))
        for s, sgn in (("L", -1.0), ("R", 1.0)):
            ua = v_sub(wp[idx[f"{s}_Forearm"]], wp[idx[f"{s}_Biceps"]])
            abd.append(math.degrees(math.atan2(sgn * ua[0], max(1e-4, -ua[2]))))
    avg = lambda xs: sum(xs) / len(xs)
    return {
        "knee_cm": avg(kdx),
        "foot_cm": avg(fdx),
        "elbow_cm": avg(edx),
        "wrist_cm": avg(wdx),
        "pel_roll_p2p": max(pr) - min(pr),
        "spine_pitch_deg": avg(sp),
        "arm_abd_deg": avg(abd),
    }


@unittest.skipUnless(VAULT.is_dir() and SF_RIG.is_file(), "GASP VaultCache or Starfield rig not present")
class FemaleRetargetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        cls.sf = load_starfield_rig(SF_RIG)

    def test_idle_narrows_stance_and_keeps_arms_clear_while_preserving_floor_and_gaze(self) -> None:
        raw = load_gasp_clip(VAULT / "Animations" / "Idle" / "M_Relaxed_Stand_Idle_Loop.uasset", self.sk)
        base = retarget_clip(raw, self.sk, self.sf, is_loop=True, apply_gaze_leveling=False)
        fem = retarget_gasp_female_clip(raw, self.sk, self.sf, is_loop=True, apply_gaze_leveling=False)
        mb = _measure_clip_geometry(base, self.sf)
        mf = _measure_clip_geometry(fem, self.sf)

        # Narrows wide 32 cm manspread down into natural ~20-24 cm female idle stance.
        self.assertLess(mf["foot_cm"], mb["foot_cm"] - 8.0)
        self.assertGreater(mf["foot_cm"], 18.0)
        self.assertLess(mf["knee_cm"], mb["knee_cm"] - 6.0)
        # Keeps the hands clear of the hips instead of pressing the arms against the torso.
        self.assertLessEqual(mf["elbow_cm"], mb["elbow_cm"])
        self.assertGreater(mf["elbow_cm"], 44.0)
        self.assertGreater(mf["wrist_cm"], 51.0)
        self.assertAlmostEqual(fem.min_foot_z, 0.1154, places=2)

    def test_walk_fixes_bow_legs_enhances_pelvis_obliquity_and_upright_posture(self) -> None:
        raw = load_gasp_clip(VAULT / "Animations" / "Walk" / "M_Relaxed_Walk_Loop_F.uasset", self.sk)
        base = retarget_clip(raw, self.sk, self.sf, is_loop=True)
        fem = retarget_gasp_female_clip(raw, self.sk, self.sf, is_loop=True)
        mb = _measure_clip_geometry(base, self.sf)
        mf = _measure_clip_geometry(fem, self.sf)

        # Eliminates bow-legged knee_dx (23.4 cm -> ~16-18 cm, narrower than 23.1 cm Starfield hips).
        self.assertLess(mf["knee_cm"], 19.5)
        self.assertGreater(mf["knee_cm"], 14.0)
        self.assertLess(mf["knee_cm"] - mf["foot_cm"], mb["knee_cm"] - mb["foot_cm"] - 2.0)
        # Enhances subtle natural pelvic obliquity instead of flattening it.
        self.assertGreater(mf["pel_roll_p2p"], mb["pel_roll_p2p"] + 1.0)
        self.assertLess(mf["pel_roll_p2p"], 19.0)
        # More upright torso and tucked elbows.
        self.assertLess(mf["spine_pitch_deg"], mb["spine_pitch_deg"] - 0.5)
        self.assertLess(mf["elbow_cm"], mb["elbow_cm"] - 1.0)
        self.assertAlmostEqual(fem.min_foot_z, base.min_foot_z, places=3)

    def test_run_and_sprint_tuck_chicken_wing_elbows_without_pinching_knees(self) -> None:
        for rel in ("Run/M_Relaxed_Run_Loop_F.uasset", "Sprint/M_Relaxed_Sprint_Loop_F.uasset"):
            raw = load_gasp_clip(VAULT / "Animations" / rel, self.sk)
            base = retarget_clip(raw, self.sk, self.sf, is_loop=True)
            fem = retarget_gasp_female_clip(raw, self.sk, self.sf, is_loop=True)
            mb = _measure_clip_geometry(base, self.sf)
            mf = _measure_clip_geometry(fem, self.sf)

            self.assertLess(mf["arm_abd_deg"], mb["arm_abd_deg"] - 4.0, rel)
            self.assertLess(mf["elbow_cm"], mb["elbow_cm"] - 3.5, rel)
            self.assertGreater(mf["knee_cm"], 12.0, f"{rel} must not pinch inner thighs")
            self.assertAlmostEqual(fem.min_foot_z, base.min_foot_z, places=3, msg=rel)

    def test_crouch_narrows_extreme_knees_and_preserves_jump_airborne_contacts(self) -> None:
        c_raw = load_gasp_clip(VAULT / "Animations" / "Idle" / "M_Neutral_Crouch_Idle_Loop.uasset", self.sk)
        c_base = retarget_clip(c_raw, self.sk, self.sf, is_loop=True, apply_gaze_leveling=False)
        c_fem = retarget_gasp_female_clip(c_raw, self.sk, self.sf, is_loop=True, apply_gaze_leveling=False)
        self.assertLess(_measure_clip_geometry(c_fem, self.sf)["knee_cm"], _measure_clip_geometry(c_base, self.sf)["knee_cm"] - 10.0)

        j_raw = load_gasp_clip(VAULT / "Animations" / "Jump" / "M_Relaxed_Jump_Loop_Fall.uasset", self.sk)
        j_fem = retarget_gasp_female_clip(j_raw, self.sk, self.sf, is_loop=True)
        self.assertTrue(all(fr.contact_l == 0.0 and fr.contact_r == 0.0 for fr in j_fem.features))


@unittest.skipUnless(
    (BANDAI_D2 / "dataset-2_walk_feminine_008.bvh").is_file() and SF_RIG.is_file(),
    "Bandai Namco Dataset-2 BVHs or Starfield rig not present",
)
class BandaiBvhTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.sf = load_starfield_rig(SF_RIG)

    def test_bandai_walk_and_run_seamless_loop_and_limb_alignment(self) -> None:
        parents = [b.parent for b in self.sf.bones]
        idx = self.sf.name_to_idx
        for fname, cname, target_spd, min_p, max_p in (
            ("dataset-2_walk_feminine_008.bvh", "Bandai_Walk_F", 1.69, 24, 44),
            ("dataset-2_run_feminine_002.bvh", "Bandai_Run_F", 3.45, 18, 30),
        ):
            bvh = load_bvh(BANDAI_D2 / fname)
            a, b, raw_rms = find_best_loop_window(bvh, min_period=min_p, max_period=max_p)
            self.assertLess(raw_rms, 0.025, fname)

            rc = retarget_bandai_loop(bvh, self.sf, clip_name=cname, frame_range=(a, b), target_speed_mps=target_spd)
            self.assertAlmostEqual(rc.min_foot_z, 0.1154, places=2)
            self.assertGreater(rc.peak_root_speed, target_spd * 0.85)

            # Frame 0 and final frame world poses must close seamlessly (< 0.1 cm).
            wp0, _ = compute_fk(parents, rc.sf_local_pos[0], rc.sf_local_rot[0])
            wpN, _ = compute_fk(parents, rc.sf_local_pos[-1], rc.sf_local_rot[-1])
            seam_m = max(v_len(v_sub(wp0[i], wpN[i])) for i in range(len(self.sf.bones)))
            self.assertLess(seam_m, 0.001, fname)

            # Legs and spine must align tightly with Bandai's world limb directions (no inverted axes).
            bi = bvh.name_to_idx
            h0, h1 = bvh.world_pos_zup_m[a][bi["Hips"]], bvh.world_pos_zup_m[b][bi["Hips"]]
            invh = q_yaw_z(-math.atan2(-(h1[0] - h0[0]), h1[1] - h0[1]))
            for k in (0, rc.num_frames // 2):
                sf_wp, _ = compute_fk(parents, rc.sf_local_pos[k], rc.sf_local_rot[k])
                b_wp = bvh.world_pos_zup_m[a + k]
                for sa, sb, ba, bb in (
                    ("L_Thigh", "L_Calf", "UpperLeg_L", "LowerLeg_L"),
                    ("L_Calf", "L_Foot", "LowerLeg_L", "Foot_L"),
                    ("R_Thigh", "R_Calf", "UpperLeg_R", "LowerLeg_R"),
                    ("R_Calf", "R_Foot", "LowerLeg_R", "Foot_R"),
                    ("C_Spine", "C_Chest", "Spine", "Chest"),
                ):
                    ds = v_norm(v_sub(sf_wp[idx[sb]], sf_wp[idx[sa]]))
                    db = v_norm(q_rot(invh, v_sub(b_wp[bi[bb]], b_wp[bi[ba]])))
                    self.assertGreater(v_dot(ds, db), 0.96, f"{fname} frame {k} {sa}->{sb}")

            # Grounded foot contact curves must contain both planted and airborne phases.
            self.assertGreater(max(fr.contact_l for fr in rc.features), 0.8)
            self.assertLess(min(fr.contact_l for fr in rc.features), 0.2)
            self.assertGreater(max(fr.contact_r for fr in rc.features), 0.8)
            self.assertLess(min(fr.contact_r for fr in rc.features), 0.2)


if __name__ == "__main__":
    unittest.main()
