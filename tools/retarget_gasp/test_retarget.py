"""Unit tests for UE 5.8 uasset reader, Starfield retargeting math, GLB, and .mmdb writer."""
from __future__ import annotations

import json
import math
import struct
import tempfile
import unittest
from pathlib import Path

from asset_paths import DEFAULT_RIG as SF_RIG, DEFAULT_VAULT as VAULT
from retarget_starfield import (
    LEAN_BONE_SPEC,
    LEAN_POSE_SLOTS,
    MMDB_FRAME_STRIDE,
    MMDB_MAGIC,
    MMDB_VERSION,
    MMLP_MAGIC,
    MMLP_VERSION,
    apply_mesh_space_upper_body_deltas,
    compute_fk,
    compute_mesh_space_lean_deltas,
    extract_yaw_z,
    load_starfield_rig,
    q_from_vectors,
    q_yaw_z,
    retarget_clip,
    write_glb,
    write_lean_poses_mmlp,
    write_mmdb,
)
from uasset_reader import (
    load_gasp_clip,
    load_uefn_skeleton,
    q_rot,
    ue_lh_cm_to_sf_rh_m_pos,
    ue_lh_to_sf_rh_quat,
    ue_rotator_deg_to_quat,
)


class RetargetMathTests(unittest.TestCase):
    def test_lh_to_rh_reflection_conjugation(self) -> None:
        q_lh = ue_rotator_deg_to_quat(25.0, -40.0, 70.0)
        q_rh = ue_lh_to_sf_rh_quat(q_lh)
        p_lh = (100.0, 200.0, 50.0)
        p_rot_lh = q_rot(q_lh, p_lh)
        lhs = ue_lh_cm_to_sf_rh_m_pos(p_rot_lh)
        rhs = q_rot(q_rh, ue_lh_cm_to_sf_rh_m_pos(p_lh))
        for a, b in zip(lhs, rhs):
            self.assertAlmostEqual(a, b, places=5)

    def test_yaw_roundtrip(self) -> None:
        for deg in (-170.0, -90.0, -15.0, 0.0, 45.0, 120.0, 175.0):
            rad = math.radians(deg)
            q = q_yaw_z(rad)
            self.assertAlmostEqual(extract_yaw_z(q), rad, places=5)

    def test_q_from_vectors_aligns_arbitrary_limb(self) -> None:
        u = (-0.667, -0.046, -0.743)
        v = (-0.500, 0.120, -0.858)
        q = q_from_vectors(u, v)
        out = q_rot(q, u)
        lu = math.sqrt(sum(x * x for x in u))
        lv = math.sqrt(sum(x * x for x in v))
        for a, b in zip(out, v):
            self.assertAlmostEqual(a / lu, b / lv, places=5)


@unittest.skipUnless(VAULT.is_dir() and SF_RIG.is_file(), "GASP VaultCache or Starfield rig not present")
class GaspIntegrationTests(unittest.TestCase):
    def test_extract_retarget_glb_and_mmdb(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        self.assertEqual(len(sk.bones), 91)
        self.assertEqual(len(sf.bones), 97)

        raw = load_gasp_clip(VAULT / "Animations" / "Run" / "M_Neutral_Run_Loop_F.uasset", sk)
        self.assertGreater(raw.num_frames, 50)
        self.assertIn("contact_l", raw.curves)
        self.assertGreater(max(raw.curves["contact_l"]), 0.9)
        self.assertLess(min(raw.curves["contact_l"]), 0.1)

        ret = retarget_clip(raw, sk, sf, is_loop=True)
        # Ground-seated ankle height should sit right at Starfield's ~0.115 m.
        self.assertAlmostEqual(ret.min_foot_z, 0.1154, places=2)
        self.assertGreater(ret.peak_root_speed, 4.0)
        self.assertLess(ret.peak_root_speed, 6.5)

        with tempfile.TemporaryDirectory() as td:
            glb_path = Path(td) / "test.glb"
            mmdb_path = Path(td) / "test.mmdb"
            json_path = Path(td) / "test.mmdb.json"
            write_glb(ret, sf, glb_path)
            write_mmdb([(ret, "clips/test.glb")], mmdb_path, json_path)

            glb_bytes = glb_path.read_bytes()
            magic, ver, total_len = struct.unpack_from("<4sII", glb_bytes, 0)
            self.assertEqual(magic, b"glTF")
            self.assertEqual(ver, 2)
            self.assertEqual(total_len, len(glb_bytes))
            json_len, json_tag = struct.unpack_from("<I4s", glb_bytes, 12)
            self.assertEqual(json_tag, b"JSON")
            doc = json.loads(glb_bytes[20:20 + json_len].decode("utf-8"))
            self.assertEqual(len(doc["nodes"]), 97)
            self.assertEqual(len(doc["animations"]), 1)

            mmdb_bytes = mmdb_path.read_bytes()
            mm_magic, mm_ver, c_cnt, f_cnt, stride, _ = struct.unpack_from("<4sIIIII", mmdb_bytes, 0)
            self.assertEqual(mm_magic, MMDB_MAGIC)
            self.assertEqual(mm_ver, MMDB_VERSION)
            self.assertEqual(c_cnt, 1)
            self.assertEqual(f_cnt, ret.num_frames)
            self.assertEqual(stride, MMDB_FRAME_STRIDE)
            self.assertEqual(len(mmdb_bytes), 24 + 144 + ret.num_frames * MMDB_FRAME_STRIDE)

        # Verify authored UE 5.8 enable_warping & disable_additiveleans curves bake accurately.
        turn_raw = load_gasp_clip(VAULT / "Animations" / "Run" / "M_Relaxed_Run_Turn_L_090_Lfoot.uasset", sk)
        turn_ret = retarget_clip(turn_raw, sk, sf, is_loop=False)
        self.assertLess(turn_ret.features[10].enable_warping, 0.05)
        self.assertGreater(turn_ret.features[-5].enable_warping, 0.95)
        self.assertGreater(turn_ret.features[10].disable_additive_leans, 0.95)
        self.assertLess(turn_ret.features[-5].disable_additive_leans, 0.05)

        start_raw = load_gasp_clip(VAULT / "Animations" / "Run" / "M_Relaxed_Run_Reface_Start_090_L_Lfoot.uasset", sk)
        start_ret = retarget_clip(start_raw, sk, sf, is_loop=False)
        self.assertLess(start_ret.features[3].enable_warping, 0.05)
        self.assertGreater(start_ret.features[25].enable_warping, 0.95)

        # Verify UE 5.8 PoseSearchExcludeFromDatabase + BlockTransition entry windows & +1.0s horizon.
        self.assertEqual(turn_raw.entry_window, (20, 28))
        self.assertEqual(start_raw.entry_window, (0, 5))
        self.assertEqual(len(turn_ret.features[0].traj_pos_xy), 5)
        self.assertGreater(ret.features[0].traj_pos_xy[4][1], ret.features[0].traj_pos_xy[3][1] + 1.0)

    def test_idle_arm_clearance_and_organic_sway(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        sf_parents = [b.parent for b in sf.bones]

        raw = load_gasp_clip(VAULT / "Animations" / "Idle" / "M_Relaxed_Stand_Idle_Loop.uasset", sk)
        ret = retarget_clip(raw, sk, sf, is_loop=True, apply_gaze_leveling=False)

        # Tightened 85% UEFN stance blend keeps Idle foot width within ~1.5 cm of UE5's scaled 30.9 cm stance.
        f0 = ret.features[0]
        idle_foot_width = f0.r_foot_local[0] - f0.l_foot_local[0]
        self.assertGreater(idle_foot_width, 0.305)
        self.assertLess(idle_foot_width, 0.325)

        l_el_i = sf.name_to_idx["L_Forearm"]
        r_el_i = sf.name_to_idx["R_Forearm"]
        l_wr_i = sf.name_to_idx["L_Wrist"]
        r_wr_i = sf.name_to_idx["R_Wrist"]
        l_sh_i = sf.name_to_idx["L_Biceps"]
        hd_i = sf.name_to_idx["C_Head"]

        el_spans = []
        wr_spans = []
        l_el_xs = []
        head_pitches = []
        for f in range(ret.num_frames):
            wpos, wrot = compute_fk(sf_parents, ret.sf_local_pos[f], ret.sf_local_rot[f])
            el_spans.append(wpos[r_el_i][0] - wpos[l_el_i][0])
            wr_spans.append(wpos[r_wr_i][0] - wpos[l_wr_i][0])
            l_el_xs.append(wpos[l_el_i][0] - wpos[l_sh_i][0])
            hfwd = q_rot(wrot[hd_i], (0.0, 1.0, 0.0))
            head_pitches.append(math.degrees(math.atan2(hfwd[2], math.hypot(hfwd[0], hfwd[1]))))

        # Clothing baseline: elbows (>= 44 cm) and wrists (51..56 cm) clear clothing cleanly
        # without jutting outward; spacesuits receive additional runtime abduction clearance.
        self.assertGreater(min(el_spans), 0.44)
        self.assertGreater(min(wr_spans), 0.50)
        self.assertLess(max(wr_spans), 0.56)
        # Tapered shoulder clearance preserves Idle's organic lateral arm breathing sway (not pinned).
        self.assertGreater(max(l_el_xs) - min(l_el_xs), 0.015)
        # Un-damped standing idle preserves UE5's full ~10.5 deg authored head nod motion.
        self.assertGreater(max(head_pitches) - min(head_pitches), 9.0)

    def test_pose_lean_mesh_space_deltas_and_mmlp(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        poses_dir = VAULT / "Animations" / "Poses"

        deltas = {}
        for gait in ("Walk", "Run"):
            base_sf = retarget_clip(load_gasp_clip(poses_dir / f"M_Relaxed_{gait}_Pose_Lean_Base.uasset", sk), sk, sf)
            for d in ("L", "R", "F", "B"):
                c_sf = retarget_clip(load_gasp_clip(poses_dir / f"M_Relaxed_{gait}_Pose_Lean_{d}.uasset", sk), sk, sf)
                deltas[f"{gait}_{d}"] = compute_mesh_space_lean_deltas(c_sf, base_sf, sf)

        # Verify unit quats with canonical w >= 0 and exact upper-body isolation (no COM/Hips/Legs).
        bone_names = [n for n, _ in LEAN_BONE_SPEC]
        for forbidden in ("COM", "C_Hips", "L_Thigh", "R_Thigh", "L_Foot", "R_Foot"):
            self.assertNotIn(forbidden, bone_names)
        for slot in LEAN_POSE_SLOTS:
            self.assertEqual(len(deltas[slot]), len(LEAN_BONE_SPEC))
            for q in deltas[slot]:
                self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=5)
                self.assertGreaterEqual(q[3], 0.0)

        # Verify Run_L and Run_R C_Chest are mirror-symmetric (equal angle, opposite roll Y & yaw Z signs!).
        chest_i = bone_names.index("C_Chest")
        qL = deltas["Run_L"][chest_i]
        qR = deltas["Run_R"][chest_i]
        self.assertAlmostEqual(qL[3], qR[3], places=3)
        self.assertLess(qL[1], -0.05)   # Left bank (-Y roll)
        self.assertGreater(qR[1], 0.05) # Right bank (+Y roll)

        # Verify Run_F / Run_B pitch opposite around X and leave C_Head level!
        head_i = bone_names.index("C_Head")
        self.assertLess(deltas["Run_F"][chest_i][0], -0.05)
        self.assertGreater(deltas["Run_B"][chest_i][0], 0.05)
        self.assertGreater(deltas["Run_F"][head_i][3], 0.999)
        self.assertGreater(deltas["Run_B"][head_i][3], 0.999)

        # Verify binary MMLP v1 round-trip layout & byte size.
        with tempfile.TemporaryDirectory() as tmp:
            out_path = Path(tmp) / "test_leans.mmlp"
            write_lean_poses_mmlp(deltas, out_path)
            raw = out_path.read_bytes()
            magic, ver, pcnt, bcnt = struct.unpack_from("<4sIII", raw, 0)
            self.assertEqual(magic, MMLP_MAGIC)
            self.assertEqual(ver, MMLP_VERSION)
            self.assertEqual(pcnt, len(LEAN_POSE_SLOTS))
            self.assertEqual(bcnt, len(LEAN_BONE_SPEC))
            self.assertEqual(len(raw), 16 + bcnt * 36 + pcnt * bcnt * 16)

    def test_jump_fall_land_root_z_strip_and_contacts(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        jump_dir = VAULT / "Animations" / "Jump"

        # 1. FallLoop: rootZ stripped cleanly, zero airborne foot contacts across all frames.
        fall_raw = load_gasp_clip(jump_dir / "M_Relaxed_Jump_Loop_Fall.uasset", sk)
        fall_ret = retarget_clip(fall_raw, sk, sf, is_loop=True)
        self.assertTrue(all(fr.contact_l == 0.0 and fr.contact_r == 0.0 for fr in fall_ret.features))
        self.assertGreater(fall_ret.min_foot_z, 0.0)
        self.assertLess(fall_ret.max_foot_z, 0.8)

        # 2. Land_Run_Light: pre-land frames (< 15) have 0 contact, grounded recovery seats at ~0.1154m.
        land_raw = load_gasp_clip(jump_dir / "M_Relaxed_Jump_F_Land_Run_Light_Lfoot.uasset", sk)
        self.assertEqual(land_raw.entry_window, (15, 16))
        land_ret = retarget_clip(land_raw, sk, sf, is_loop=False)
        for f in range(15):
            self.assertEqual(land_ret.features[f].contact_l, 0.0)
            self.assertEqual(land_ret.features[f].contact_r, 0.0)
        self.assertGreater(land_ret.features[16].contact_l, 0.9)
        self.assertAlmostEqual(land_ret.min_foot_z, 0.1154, places=2)

        # 3. Jump_Start_Run: launch frame (ew[0]=10) and all airborne frames have zero foot contact
        #    and leveled airborne COM.z (eliminates UE5's synthetic -35cm rootZ parabola sag at apex
        #    and any takeoff-frame COM dip/bounce kink).
        start_raw = load_gasp_clip(jump_dir / "M_Relaxed_Jump_F_Start_Run_Lfoot.uasset", sk)
        self.assertEqual(start_raw.entry_window, (10, 11))
        start_ret = retarget_clip(start_raw, sk, sf, is_loop=False)
        com_idx = sf.name_to_idx["COM"]
        for f in range(10, start_ret.num_frames):
            self.assertEqual(start_ret.features[f].contact_l, 0.0)
            self.assertEqual(start_ret.features[f].contact_r, 0.0)
        air_com_zs = [start_ret.sf_local_pos[f][com_idx][2] for f in range(10, start_ret.num_frames)]
        self.assertGreater(min(air_com_zs), 0.90)
        self.assertLess(max(air_com_zs), 1.06)

        # 4. Jump_Start_Sprint_Lfoot & Start_Stand_Rfoot: launch frame ew[0] starts cleanly above floor
        #    with smooth leveled COM.z (no -25cm takeoff crouch dip or underground ankle).
        sprint_raw = load_gasp_clip(jump_dir / "M_Relaxed_Jump_F_Start_Sprint_Lfoot.uasset", sk)
        sprint_ret = retarget_clip(sprint_raw, sk, sf, is_loop=False)
        self.assertGreater(sprint_ret.sf_local_pos[10][com_idx][2], 0.90)
        self.assertGreater(sprint_ret.features[10].l_foot_local[2], 0.10)
        stand_r_raw = load_gasp_clip(jump_dir / "M_Relaxed_Jump_F_Start_Stand_Rfoot.uasset", sk)
        stand_r_ret = retarget_clip(stand_r_raw, sk, sf, is_loop=False)
        self.assertGreater(stand_r_ret.sf_local_pos[19][com_idx][2], 0.90)

        # 5. Combat M_Neutral Jump Start & Land clips omit leading PoseSearchExcludeFromDatabase
        #    notifies (leaving raw entry_window starting at 0); retarget_clip must normalize
        #    Land clips to their exact touchdown frame (f=15 Light / f=30 Heavy) and Start clips
        #    to their takeoff boundary so neither hovers mid-air nor bakes launch_f=0.
        n_land_light = retarget_clip(
            load_gasp_clip(jump_dir / "M_Neutral_Jump_F_Land_Stand_Light_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertEqual(n_land_light.entry_window, (15, 16))
        for f in range(15):
            self.assertEqual(n_land_light.features[f].contact_l, 0.0)
            self.assertEqual(n_land_light.features[f].contact_r, 0.0)
        self.assertGreater(n_land_light.features[16].contact_l, 0.7)

        n_land_walk_r = retarget_clip(
            load_gasp_clip(jump_dir / "M_Neutral_Jump_F_Land_Walk_Light_Rfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertEqual(n_land_walk_r.entry_window, (15, 16))

        n_land_heavy = retarget_clip(
            load_gasp_clip(jump_dir / "M_Neutral_Jump_F_Land_Stand_Heavy_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertEqual(n_land_heavy.entry_window, (30, 31))
        for f in range(30):
            self.assertEqual(n_land_heavy.features[f].contact_l, 0.0)
            self.assertEqual(n_land_heavy.features[f].contact_r, 0.0)
        self.assertGreater(n_land_heavy.features[30].contact_l, 0.7)

        n_start_stand = retarget_clip(
            load_gasp_clip(jump_dir / "M_Neutral_Jump_F_Start_Stand_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertEqual(n_start_stand.entry_window, (9, 10))
        self.assertGreater(n_start_stand.sf_local_pos[9][com_idx][2], 0.90)
        self.assertEqual(n_start_stand.features[9].contact_l, 0.0)
        self.assertEqual(n_start_stand.features[9].contact_r, 0.0)

        n_start_walk = retarget_clip(
            load_gasp_clip(jump_dir / "M_Neutral_Jump_F_Start_Walk_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertEqual(n_start_walk.entry_window, (16, 17))
        self.assertGreater(n_start_walk.sf_local_pos[16][com_idx][2], 0.90)

    def test_aim_offset_mmao_binary_format(self) -> None:
        mmao_path = Path(__file__).resolve().parents[2] / "assets" / "gasp_holstered" / "holstered_aimoffset.mmao"
        if not mmao_path.is_file():
            self.skipTest("holstered_aimoffset.mmao not built yet")
        raw = mmao_path.read_bytes()
        magic, ver, sc, yc, pc, bc = struct.unpack_from("<4sIIIII", raw, 0)
        self.assertEqual(magic, b"MMAO")
        self.assertEqual(ver, 1)
        self.assertEqual((sc, yc, pc, bc), (2, 7, 3, 16))
        expected_size = 24 + yc * 4 + pc * 4 + bc * 36 + sc * yc * pc * bc * 16
        self.assertEqual(len(raw), expected_size)
        yaws = struct.unpack_from(f"<{yc}f", raw, 24)
        pitches = struct.unpack_from(f"<{pc}f", raw, 24 + yc * 4)
        self.assertEqual(yaws, (-135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0))
        self.assertEqual(pitches, (-90.0, 0.0, 90.0))
        # Center (X=0 [yi=3], Y=0 [pi=1]) for both Stand and Crouch must be exact identity (0,0,0,1).
        q_off = 24 + yc * 4 + pc * 4 + bc * 36
        for stance in range(sc):
            cell_idx = ((stance * pc + 1) * yc + 3) * bc
            for b in range(bc):
                qx, qy, qz, qw = struct.unpack_from("<4f", raw, q_off + (cell_idx + b) * 16)
                self.assertAlmostEqual(qx, 0.0, places=5)
                self.assertAlmostEqual(qy, 0.0, places=5)
                self.assertAlmostEqual(qz, 0.0, places=5)
                self.assertAlmostEqual(qw, 1.0, places=5)

    def test_avoid_micro_step_relaxed_style_alignment(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        sf_parents = [b.parent for b in sf.bones]

        relaxed_idle = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Idle" / "M_Relaxed_Stand_Idle_Loop.uasset", sk),
            sk, sf, is_loop=True, apply_gaze_leveling=False,
        )
        neutral_idle = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Idle" / "M_Neutral_Stand_Idle_Loop.uasset", sk),
            sk, sf, is_loop=True, apply_gaze_leveling=False,
        )
        avoid_f = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Avoidance" / "M_Neutral_avoid_idle_move_0_6m_F_Rfoot.uasset", sk),
            sk, sf, is_loop=False, apply_gaze_leveling=False,
        )
        pre_hip_rot = list(avoid_f.sf_local_rot[0][sf.name_to_idx["C_Hips"]])
        pre_lfoot_rot = list(avoid_f.sf_local_rot[10][sf.name_to_idx["L_Foot"]])

        deltas = compute_mesh_space_lean_deltas(relaxed_idle, neutral_idle, sf)
        apply_mesh_space_upper_body_deltas(avoid_f, deltas, sf)

        # Lower-body & hips stay 100% untouched.
        self.assertEqual(list(avoid_f.sf_local_rot[0][sf.name_to_idx["C_Hips"]]), pre_hip_rot)
        self.assertEqual(list(avoid_f.sf_local_rot[10][sf.name_to_idx["L_Foot"]]), pre_lfoot_rot)

        # Frame 0 and final frame upper-body world rotations must match M_Relaxed_Stand_Idle_Loop!
        _, rel_w0 = compute_fk(sf_parents, relaxed_idle.sf_local_pos[0], relaxed_idle.sf_local_rot[0])
        for f in (0, avoid_f.num_frames - 1):
            wp, wr = compute_fk(sf_parents, avoid_f.sf_local_pos[f], avoid_f.sf_local_rot[f])
            for bname, _pe in LEAN_BONE_SPEC:
                bi = sf.name_to_idx[bname]
                dot = abs(sum(a * b for a, b in zip(rel_w0[bi], wr[bi])))
                self.assertGreater(dot, 0.9999, f"Bone {bname} frame {f} world rot mismatch vs Relaxed Idle")
            el_span = wp[sf.name_to_idx["R_Forearm"]][0] - wp[sf.name_to_idx["L_Forearm"]][0]
            self.assertGreater(el_span, 0.43)

    def test_slide_footout_retargeting(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        sf_parents = [b.parent for b in sf.bones]
        com_i = sf.name_to_idx["COM"]
        rcalf_i = sf.name_to_idx["R_Calf"]
        lfoot_i = sf.name_to_idx["L_Foot"]

        into = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Relaxed_Slide_FootOut_Into_Sprint_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        loop = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Relaxed_Slide_FootOut_Loop.uasset", sk),
            sk, sf, is_loop=True,
        )
        out_c = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Relaxed_Slide_FootOut_Out_Moving_Crouch.uasset", sk),
            sk, sf, is_loop=False,
        )
        # Kinematic entry windows are baked on Into and Out, unset on Loop.
        self.assertIsNotNone(into.entry_window)
        self.assertGreaterEqual(into.entry_window[0], 14)
        self.assertGreater(into.entry_window[1], into.entry_window[0])
        self.assertIsNone(loop.entry_window)
        self.assertIsNotNone(out_c.entry_window)
        self.assertLess(out_c.entry_window[0], out_c.entry_window[1])

        # Upright entry stays seated near Starfield ankle height (not shifted up by tucked foot).
        wp0, _ = compute_fk(sf_parents, into.sf_local_pos[0], into.sf_local_rot[0])
        self.assertLess(wp0[lfoot_i][2], 0.16)

        # Low-slide frames clear the floor cleanly (R_Calf >= 0.04 m) with zero bogus footstep contacts.
        wp_slide, _ = compute_fk(sf_parents, loop.sf_local_pos[60], loop.sf_local_rot[60])
        self.assertGreater(wp_slide[rcalf_i][2], 0.04)
        self.assertEqual(loop.features[60].contact_l, 0.0)
        self.assertEqual(loop.features[60].contact_r, 0.0)

        # Into end, Loop, and Out start share seamless COM height (within 1 cm).
        self.assertAlmostEqual(into.sf_local_pos[-1][com_i][2], loop.sf_local_pos[0][com_i][2], delta=0.01)
        self.assertAlmostEqual(loop.sf_local_pos[0][com_i][2], out_c.sf_local_pos[0][com_i][2], delta=0.01)

    def test_slide_kneesout_retargeting(self) -> None:
        sk = load_uefn_skeleton(VAULT / "Meshes" / "SK_UEFN_Mannequin.uasset")
        sf = load_starfield_rig(SF_RIG)
        sf_parents = [b.parent for b in sf.bones]
        com_i = sf.name_to_idx["COM"]
        lcalf_i = sf.name_to_idx["L_Calf"]
        rcalf_i = sf.name_to_idx["R_Calf"]
        lfoot_i = sf.name_to_idx["L_Foot"]

        into = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Neutral_Slide_KneesOut_Into_Lfoot.uasset", sk),
            sk, sf, is_loop=False,
        )
        loop = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Neutral_Slide_KneesOut_Loop.uasset", sk),
            sk, sf, is_loop=True,
        )
        out_c = retarget_clip(
            load_gasp_clip(VAULT / "Animations" / "Slide" / "M_Neutral_Slide_KneesOut_Out_Moving_Crouch.uasset", sk),
            sk, sf, is_loop=False,
        )
        self.assertIsNotNone(into.entry_window)
        self.assertGreaterEqual(into.entry_window[0], 14)
        self.assertIsNone(loop.entry_window)
        self.assertIsNotNone(out_c.entry_window)

        # Upright entry stays grounded near Starfield ankle height.
        wp0, _ = compute_fk(sf_parents, into.sf_local_pos[0], into.sf_local_rot[0])
        self.assertLess(wp0[lfoot_i][2], 0.16)

        # KneesOut sliding frames keep both knees clearly above the floor (>= +0.03 m) with zero bogus contacts.
        for f in range(0, loop.num_frames, 10):
            wp, _ = compute_fk(sf_parents, loop.sf_local_pos[f], loop.sf_local_rot[f])
            self.assertGreater(wp[lcalf_i][2], 0.03, f"L_Calf sank at loop frame {f}")
            self.assertGreater(wp[rcalf_i][2], 0.03, f"R_Calf sank at loop frame {f}")
        self.assertEqual(loop.features[30].contact_l, 0.0)
        self.assertEqual(loop.features[30].contact_r, 0.0)

        # Into end, Loop, and Out start share smooth COM height continuity (UE5 authors Out f0 +2.7 cm above Loop).
        self.assertAlmostEqual(into.sf_local_pos[-1][com_i][2], loop.sf_local_pos[0][com_i][2], delta=0.025)
        self.assertAlmostEqual(loop.sf_local_pos[0][com_i][2], out_c.sf_local_pos[0][com_i][2], delta=0.035)


if __name__ == "__main__":
    unittest.main()
