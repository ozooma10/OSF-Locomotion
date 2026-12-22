"""Female retargeting and Bandai-calibrated kinematic style refinement for OSF Locomotion.

Adapts GASP UEFN retargeted clips onto Starfield's female proportions without breaking
GASP's authored foot contacts, entry windows, root trajectories, or finger poses.

Key biomechanical corrections (calibrated from Bandai Namco Research Motion Dataset 2
feminine vs. masculine gait measurements and Starfield's skeleton_female.rig geometry):
  1. Anatomical female Q-angle & knee-pole alignment: fixes the bow-legged O-leg caused by
     pulling ankles inward from Starfield's wider 23.1 cm hips while retaining UEFN's
     outward male knee pole (Walk knee_dx 23.4 cm -> ~16-18 cm; Crouch knee_dx 50.4 cm -> ~35 cm).
  2. Natural feminine stance width: narrows wide standing idle stances (32-36 cm -> ~21-24 cm)
     and brings grounded walk/run foot tracking closer to the centerline (~8-10 cm).
  3. Subtle phase-locked pelvic obliquity (swing-side hip drop on grounded walk/run) with
     upper-spine counter-roll so the head and ribcage remain level.
  4. Upright thoracic posture: reduces GASP's masculine forward chest hunch in walk/run/sprint
     while keeping C_Head world orientation verbatim.
  5. Feminine shoulder & upper-arm carriage across Idle, Walk, Run, Sprint, and Crouch:
     removes baked male arm flare (+2 deg) and tucks flared elbows inward (Run/Sprint
     elbow_dx 50-53 cm -> ~36-40 cm) while preserving raised/overhead arm gestures and
     re-solving axial twist bones cleanly afterward.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from motion_features import extract_motion_features
from motion_math import Quat, Vec3, q_rot, v_add, v_sub
from retarget_starfield import (
    RetargetedClip,
    StarfieldRig,
    _smoothstep,
    compute_fk,
    q_axis_angle,
    q_from_vectors,
    q_nlerp,
    q_signed_twist,
    retarget_clip,
    v_cross,
    v_dot,
    v_len,
    v_norm,
)
from uasset_reader import GaspClip, UefnSkeleton, q_conj, q_mul, q_norm


@dataclass(frozen=True)
class FemaleStyleConfig:
    # Stance width scaling relative to baseline retargeted ankle lateral offset.
    idle_stance_scale: float = 0.68
    idle_min_foot_width_m: float = 0.175
    loco_foot_scale: float = 0.72
    loco_min_foot_width_m: float = 0.080
    crouch_foot_scale: float = 0.84
    crouch_min_foot_width_m: float = 0.160

    # Knee-pole inward alignment (fraction of outward knee offset pulled toward sagittal forward).
    # Brings female femurs into natural anatomical Q-angle (knee_dx < hip_dx on straight strides)
    # while keeping knees >= 13 cm apart so inner thighs stay clear on curvy/modded bodies.
    upright_knee_inward_weight: float = 0.58
    upright_target_knee_half_x_m: float = 0.082
    idle_knee_inward_weight: float = 0.60
    crouch_knee_inward_weight: float = 0.45

    # Subtle coronal pelvic obliquity boost on grounded moving strides (deg, swing hip drops).
    pelvis_obliquity_walk_deg: float = 1.6
    pelvis_obliquity_run_deg: float = 1.0
    spine_counter_roll_ratio: float = 0.72

    # Upright thoracic posture counter-pitch (deg backward around +X, head world rot preserved).
    upright_pitch_idle_deg: float = 1.8
    upright_pitch_walk_deg: float = 2.8
    upright_pitch_run_deg: float = 4.2

    # Feminine clavicle relaxation (deg downward slope) & chest-space upper-arm inward tuck.
    clavicle_relax_deg: float = 2.2
    arm_tuck_knee_deg: float = 7.0
    arm_tuck_ratio_hang: float = 0.62
    arm_tuck_ratio_bent: float = 0.56
    arm_min_safe_abd_deg: float = 6.5
    arm_max_inward_deg: float = 18.0


def _solve_two_bone_leg_ik_with_pole(
    sf_parents: List[int],
    dst_lpos: List[Vec3],
    dst_lrot: List[Quat],
    dst_wrot: List[Quat],
    thigh_idx: int,
    calf_idx: int,
    foot_idx: int,
    target_ankle: Vec3,
    desired_pole: Vec3,
) -> None:
    """Analytic 2-bone leg IK using an explicit knee-bend pole vector while preserving foot world orientation."""
    wpos, wrot = compute_fk(sf_parents, dst_lpos, dst_lrot)
    hip_p = wpos[thigh_idx]
    knee_p = wpos[calf_idx]
    ankle_p = wpos[foot_idx]
    fk_foot_wrot = wrot[foot_idx]
    fk_thigh_wrot = wrot[thigh_idx]
    fk_calf_wrot = wrot[calf_idx]

    v1 = v_sub(knee_p, hip_p)
    v2 = v_sub(ankle_p, knee_p)
    l1 = v_len(v1)
    l2 = v_len(v2)
    if l1 < 1e-4 or l2 < 1e-4:
        return

    to_tgt = v_sub(target_ankle, hip_p)
    dist = v_len(to_tgt)
    min_reach = max(abs(l1 - l2) + 0.02, 0.12)
    max_reach = (l1 + l2) * 0.996
    dist_clamped = max(min_reach, min(max_reach, dist))
    dir_ht = v_norm(to_tgt) if dist > 1e-5 else (0.0, 0.0, -1.0)

    # Orthogonalize desired pole against hip->target axis.
    proj_p = v_dot(desired_pole, dir_ht)
    pole_perp = (
        desired_pole[0] - proj_p * dir_ht[0],
        desired_pole[1] - proj_p * dir_ht[1],
        desired_pole[2] - proj_p * dir_ht[2],
    )
    if v_len(pole_perp) < 1e-5:
        pole_perp = (0.0, 1.0, 0.0)
    pole_u = v_norm(pole_perp)

    cos_a = max(-1.0, min(1.0, (l1 * l1 + dist_clamped * dist_clamped - l2 * l2) / (2.0 * l1 * dist_clamped)))
    sin_a = math.sqrt(max(0.0, 1.0 - cos_a * cos_a))
    new_knee_p = (
        hip_p[0] + dir_ht[0] * (l1 * cos_a) + pole_u[0] * (l1 * sin_a),
        hip_p[1] + dir_ht[1] * (l1 * cos_a) + pole_u[1] * (l1 * sin_a),
        hip_p[2] + dir_ht[2] * (l1 * cos_a) + pole_u[2] * (l1 * sin_a),
    )
    clamped_ankle = (
        hip_p[0] + dir_ht[0] * dist_clamped,
        hip_p[1] + dir_ht[1] * dist_clamped,
        hip_p[2] + dir_ht[2] * dist_clamped,
    )

    # Swing thigh to new knee direction, then align thigh axial roll so the shin bends in the exact knee plane.
    old_t_dir = v_norm(v1)
    new_t_dir = v_norm(v_sub(new_knee_p, hip_p))
    q_t_swing = q_from_vectors(old_t_dir, new_t_dir)
    thigh_w = q_mul(q_t_swing, fk_thigh_wrot)

    # Align calf direction cleanly from the rotated thigh.
    old_c_dir_after_thigh = q_rot(q_t_swing, v_norm(v2))
    new_c_dir = v_norm(v_sub(clamped_ankle, new_knee_p))
    q_c_swing = q_from_vectors(old_c_dir_after_thigh, new_c_dir)

    # Absorb any axial roll needed around new_t_dir into the thigh rather than twisting the knee hinge!
    # Compute knee-hinge axis before/after using cross(thigh_dir, calf_dir).
    old_plane = v_cross(new_t_dir, old_c_dir_after_thigh)
    new_plane = v_cross(new_t_dir, new_c_dir)
    if v_len(old_plane) > 1e-4 and v_len(new_plane) > 1e-4:
        q_roll = q_from_vectors(v_norm(old_plane), v_norm(new_plane))
        # Extract pure axial twist of q_roll around new_t_dir so knee direction stays exact.
        roll_rad = q_signed_twist(q_roll, new_t_dir)
        q_t_roll = q_axis_angle(new_t_dir, roll_rad)
        thigh_w = q_mul(q_t_roll, thigh_w)
        rolled_c_dir = q_rot(q_t_roll, old_c_dir_after_thigh)
        q_c_swing = q_from_vectors(rolled_c_dir, new_c_dir)
        calf_w = q_mul(q_c_swing, q_mul(q_t_roll, q_mul(q_t_swing, fk_calf_wrot)))
    else:
        calf_w = q_mul(q_c_swing, q_mul(q_t_swing, fk_calf_wrot))

    thigh_par = sf_parents[thigh_idx]
    dst_wrot[thigh_idx] = q_norm(thigh_w)
    dst_lrot[thigh_idx] = q_norm(q_mul(q_conj(dst_wrot[thigh_par]), dst_wrot[thigh_idx])) if thigh_par >= 0 else dst_wrot[thigh_idx]

    dst_wrot[calf_idx] = q_norm(calf_w)
    dst_lrot[calf_idx] = q_norm(q_mul(q_conj(dst_wrot[thigh_idx]), dst_wrot[calf_idx]))

    # Keep world foot orientation intact so flat soles & toe-offs never pitch into the floor.
    dst_wrot[foot_idx] = fk_foot_wrot
    dst_lrot[foot_idx] = q_norm(q_mul(q_conj(dst_wrot[calf_idx]), fk_foot_wrot))


def _box_smooth(vals: List[float], radius: int, is_loop: bool) -> List[float]:
    n = len(vals)
    if n <= 1 or radius <= 0:
        return list(vals)
    out = [0.0] * n
    span = 2 * radius + 1
    for i in range(n):
        acc = 0.0
        for d in range(-radius, radius + 1):
            j = (i + d) % (n - 1) if (is_loop and n > 1) else max(0, min(n - 1, i + d))
            acc += vals[j]
        out[i] = acc / span
    return out


def _refresh_chain_wrot(
    sf_parents: List[int],
    lrot: List[Quat],
    wrot: List[Quat],
    indices: List[int],
) -> None:
    for bi in indices:
        par = sf_parents[bi]
        wrot[bi] = q_norm(q_mul(wrot[par], lrot[bi])) if par >= 0 else lrot[bi]


def _recompute_world_rotations(sf_parents: List[int], lrot: List[Quat]) -> List[Quat]:
    n = len(sf_parents)
    wrot: List[Optional[Quat]] = [None] * n

    def resolve(i: int) -> None:
        if wrot[i] is not None:
            return
        p = sf_parents[i]
        if p < 0:
            wrot[i] = lrot[i]
        else:
            resolve(p)
            wrot[i] = q_norm(q_mul(wrot[p], lrot[i]))  # type: ignore[arg-type]

    for i in range(n):
        resolve(i)
    return wrot  # type: ignore[return-value]


def _classify_clip(clip: RetargetedClip) -> Dict[str, bool]:
    name = clip.name.lower()
    is_jump = "_jump_" in name
    is_crouch = "_crouch" in name and "_transition_" not in name
    is_transition_stance = "stand_to_crouch" in name or "crouch_to_stand" in name
    is_idle = ("_idle_" in name or "_turn_" in name or "avoid_idle_move" in name) and clip.peak_root_speed < 0.85
    is_slope = "_slope_" in name
    return {
        "is_jump": is_jump,
        "is_crouch": is_crouch,
        "is_transition_stance": is_transition_stance,
        "is_idle": is_idle,
        "is_slope": is_slope,
    }


def apply_female_style_to_clip(
    clip: RetargetedClip,
    sf_rig: StarfieldRig,
    cfg: FemaleStyleConfig = FemaleStyleConfig(),
) -> RetargetedClip:
    """Applies Bandai-calibrated female posture, knee-pole, stance, and arm-carriage refinements.

    Returns a new RetargetedClip with refreshed MMDB motion features matching the refined poses.
    """
    n_frames = clip.num_frames
    if n_frames == 0:
        return clip

    sf_parents = [b.parent for b in sf_rig.bones]
    idx = sf_rig.name_to_idx
    com_idx = idx["COM"]
    hips_idx = idx["C_Hips"]
    waist_idx = idx.get("C_Waist")
    spine_idx = idx["C_Spine"]
    spine1_idx = idx["C_Spine1"]
    spine2_idx = idx["C_Spine2"]
    chest_idx = idx["C_Chest"]
    neck_idx = idx["C_Neck"]
    neck1_idx = idx["C_Neck1"]
    head_idx = idx["C_Head"]
    l_thigh_idx, l_calf_idx, l_foot_idx = idx["L_Thigh"], idx["L_Calf"], idx["L_Foot"]
    r_thigh_idx, r_calf_idx, r_foot_idx = idx["R_Thigh"], idx["R_Calf"], idx["R_Foot"]

    sf_ankle_z = 0.5 * (sf_rig.world_bind_pos[l_foot_idx][2] + sf_rig.world_bind_pos[r_foot_idx][2])
    kind = _classify_clip(clip)

    # Pre-smooth left/right support bias for subtle pelvic obliquity on grounded forward strides.
    raw_bias = [
        (clip.features[f].contact_l - clip.features[f].contact_r)
        for f in range(n_frames)
    ]
    smooth_bias = _box_smooth(raw_bias, radius=3, is_loop=clip.is_loop)

    # Determine per-frame airborne flag from baked contacts & ankle height.
    frame_in_air = [
        kind["is_jump"] and (
            clip.features[f].contact_l < 0.05
            and clip.features[f].contact_r < 0.05
            and min(clip.features[f].l_foot_local[2], clip.features[f].r_foot_local[2]) > sf_ankle_z + 0.08
        )
        for f in range(n_frames)
    ]

    # Collect limb children so refreshing world rotations stays fast and exact.
    spine_chain = [i for i in (waist_idx, spine_idx, spine1_idx, spine2_idx, chest_idx, neck_idx, neck1_idx, head_idx) if i is not None]
    arm_side_info = []
    for side_s, sign in (("L", -1.0), ("R", +1.0)):
        ci = idx[f"{side_s}_Clavicle"]
        bi = idx[f"{side_s}_Biceps"]
        fi = idx[f"{side_s}_Forearm"]
        wi = idx[f"{side_s}_Wrist"]
        tw_b = [idx[n] for n in (f"{side_s}_Biceps_Twist", f"{side_s}_Biceps_Twist1") if n in idx]
        arm_side_info.append((side_s, sign, ci, bi, fi, wi, tw_b))

    new_lpos: List[List[Vec3]] = []
    new_lrot: List[List[Quat]] = []
    new_wpos: List[List[Vec3]] = []
    prev_rot: Optional[List[Quat]] = None

    for f in range(n_frames):
        dst_lpos = list(clip.sf_local_pos[f])
        dst_lrot = list(clip.sf_local_rot[f])
        wpos, dst_wrot = compute_fk(sf_parents, dst_lpos, dst_lrot)

        fr = clip.features[f]
        speed = fr.root_speed_xy
        in_air = frame_in_air[f]

        # Detect crouch dynamically as well (handles stand<->crouch transition smoothly!).
        com_z = dst_lpos[com_idx][2]
        crouch_alpha = 1.0 - _smoothstep(0.72, 0.92, com_z)
        if kind["is_crouch"]:
            crouch_alpha = max(crouch_alpha, 0.85)
        upright_alpha = (1.0 - crouch_alpha) * (0.0 if in_air else 1.0)

        # Save original ankle targets before any pelvis/torso edits.
        l_ankle = wpos[l_foot_idx]
        r_ankle = wpos[r_foot_idx]
        l_knee = wpos[l_calf_idx]
        r_knee = wpos[r_calf_idx]
        l_hip = wpos[l_thigh_idx]
        r_hip = wpos[r_thigh_idx]
        head_w_orig = dst_wrot[head_idx]

        # 1. Subtle coronal pelvic obliquity on grounded walk/run strides (Bandai D2 +2-3 deg hip drop).
        #    Gate out on idles, stops, crouches, jumps, slopes, and high yaw-rate turns.
        move_gate = _smoothstep(0.55, 1.25, speed) * (1.0 - _smoothstep(5.0, 6.2, speed))
        turn_gate = 1.0 - _smoothstep(1.2, 2.4, abs(fr.root_yaw_rate))
        obliq_gate = upright_alpha * move_gate * turn_gate * (0.0 if (kind["is_slope"] or kind["is_idle"]) else 1.0)
        if obliq_gate > 1e-4:
            run_blend = _smoothstep(2.1, 3.4, speed)
            amp_deg = cfg.pelvis_obliquity_walk_deg + (cfg.pelvis_obliquity_run_deg - cfg.pelvis_obliquity_walk_deg) * run_blend
            # Right-hand rule around +Y: +angle drops +X (right hip) when left foot supports (bias > 0).
            pel_roll_rad = math.radians(+smooth_bias[f] * amp_deg * obliq_gate)
            if abs(pel_roll_rad) > 1e-5:
                q_roll = q_axis_angle((0.0, 1.0, 0.0), pel_roll_rad)
                hips_par = sf_parents[hips_idx]
                dst_wrot[hips_idx] = q_norm(q_mul(q_roll, dst_wrot[hips_idx]))
                dst_lrot[hips_idx] = q_norm(q_mul(q_conj(dst_wrot[hips_par]), dst_wrot[hips_idx])) if hips_par >= 0 else dst_wrot[hips_idx]

                # Counter-roll spine so shoulders & head stay level while pelvis glides organically.
                counter_rad = -pel_roll_rad * cfg.spine_counter_roll_ratio
                for si, frac in ((spine_idx, 0.50), (spine1_idx, 0.30), (spine2_idx, 0.20)):
                    q_cr = q_axis_angle((0.0, 1.0, 0.0), counter_rad * frac)
                    par = sf_parents[si]
                    dst_wrot[si] = q_norm(q_mul(q_cr, dst_wrot[si]))
                    dst_lrot[si] = q_norm(q_mul(q_conj(dst_wrot[par]), dst_wrot[si]))
                _refresh_chain_wrot(sf_parents, dst_lrot, dst_wrot, spine_chain)

        # 2. Upright thoracic posture (reduces masculine forward ribcage hunch while preserving head gaze).
        pitch_gate = upright_alpha * (0.0 if kind["is_slope"] else 1.0)
        if pitch_gate > 1e-4:
            idle_w = 1.0 - _smoothstep(0.25, 0.90, speed)
            run_w = _smoothstep(2.2, 3.6, speed)
            walk_w = max(0.0, 1.0 - idle_w - run_w)
            pitch_deg = (
                idle_w * cfg.upright_pitch_idle_deg
                + walk_w * cfg.upright_pitch_walk_deg
                + run_w * cfg.upright_pitch_run_deg
            ) * pitch_gate
            # Positive RH rotation around +X pitches +Z backward (more upright chest).
            pitch_rad = math.radians(pitch_deg)
            if abs(pitch_rad) > 1e-5:
                for si, frac in ((spine1_idx, 0.35), (spine2_idx, 0.35), (chest_idx, 0.30)):
                    q_up = q_axis_angle((1.0, 0.0, 0.0), pitch_rad * frac)
                    par = sf_parents[si]
                    new_w = q_norm(q_mul(q_up, dst_wrot[si]))
                    dst_wrot[si] = new_w
                    dst_lrot[si] = q_norm(q_mul(q_conj(dst_wrot[par]), new_w))
                    # Propagate into immediate child chain before next iteration.
                    _refresh_chain_wrot(sf_parents, dst_lrot, dst_wrot, spine_chain)
                # Preserve C_Head world orientation cleanly by absorbing pitch back across neck.
                head_delta = q_norm(q_mul(head_w_orig, q_conj(dst_wrot[head_idx])))
                q_n0 = q_nlerp((0.0, 0.0, 0.0, 1.0), head_delta, 0.35)
                q_n1 = q_nlerp((0.0, 0.0, 0.0, 1.0), head_delta, 0.70)
                dst_wrot[neck_idx] = q_norm(q_mul(q_n0, dst_wrot[neck_idx]))
                dst_lrot[neck_idx] = q_norm(q_mul(q_conj(dst_wrot[sf_parents[neck_idx]]), dst_wrot[neck_idx]))
                dst_wrot[neck1_idx] = q_norm(q_mul(q_n1, dst_wrot[neck1_idx]))
                dst_lrot[neck1_idx] = q_norm(q_mul(q_conj(dst_wrot[sf_parents[neck1_idx]]), dst_wrot[neck1_idx]))
                dst_wrot[head_idx] = head_w_orig
                dst_lrot[head_idx] = q_norm(q_mul(q_conj(dst_wrot[neck1_idx]), head_w_orig))

        # 3. Feminine clavicle & chest-space upper-arm carriage (eliminates flared Run/Sprint elbows).
        #    Refresh arm world rotations under updated C_Chest first.
        arm_refresh_nodes = []
        for _, _, ci, bi, fi, wi, tw_b in arm_side_info:
            arm_refresh_nodes.extend([ci, bi, fi, wi])
            arm_refresh_nodes.extend(tw_b)
        _refresh_chain_wrot(sf_parents, dst_lrot, dst_wrot, arm_refresh_nodes)
        arm_wpos, _ = compute_fk(sf_parents, dst_lpos, dst_lrot)

        d_chest = q_norm(q_mul(dst_wrot[chest_idx], q_conj(sf_rig.world_bind_rot[chest_idx])))
        c_right = q_rot(d_chest, (1.0, 0.0, 0.0))
        c_fwd = q_rot(d_chest, (0.0, 1.0, 0.0))
        c_down = q_rot(d_chest, (0.0, 0.0, -1.0))

        clav_gate = upright_alpha * (0.0 if in_air else 1.0)
        for side_s, sign, ci, bi, fi, wi, tw_b in arm_side_info:
            # 3a. Soften masculine upward clavicle flare slightly.
            if clav_gate > 1e-4 and cfg.clavicle_relax_deg > 0.0:
                clav_rad = math.radians(cfg.clavicle_relax_deg * clav_gate)
                # Rotating around c_fwd by +sign * clav_rad drops the shoulder gently inward/downward.
                q_clav = q_axis_angle(c_fwd, sign * clav_rad)
                new_ci_w = q_norm(q_mul(q_clav, dst_wrot[ci]))
                dst_wrot[ci] = new_ci_w
                dst_lrot[ci] = q_norm(q_mul(q_conj(dst_wrot[sf_parents[ci]]), new_ci_w))
                # Preserve upper-arm world orientation before computing abduction tuck cleanly.
                dst_lrot[bi] = q_norm(q_mul(q_conj(new_ci_w), dst_wrot[bi]))

            # 3b. Measure upper-arm abduction & elbow flexion in chest space.
            u_vec = v_sub(arm_wpos[fi], arm_wpos[bi])
            if v_len(u_vec) < 1e-4:
                continue
            u = v_norm(u_vec)
            u_out = sign * v_dot(u, c_right)
            u_dn = v_dot(u, c_down)
            # Gate out cleanly on raised/overhead arms (u_dn <= 0.15) so jump/reach/climb stay intact.
            dn_gate = _smoothstep(0.12, 0.55, u_dn)
            if dn_gate <= 1e-4:
                continue
            abd_deg = math.degrees(math.atan2(u_out, max(1e-4, u_dn)))

            f_vec = v_sub(arm_wpos[wi], arm_wpos[fi])
            elbow_flex_deg = 0.0
            if v_len(f_vec) > 1e-4:
                elbow_flex_deg = math.degrees(math.acos(max(-1.0, min(1.0, v_dot(u, v_norm(f_vec))))))
            bent_w = _smoothstep(45.0, 80.0, elbow_flex_deg)

            # Soft inward compression above arm_tuck_knee_deg, working smoothly for BOTH hanging and bent arms!
            excess = max(0.0, abd_deg - cfg.arm_tuck_knee_deg)
            ratio = cfg.arm_tuck_ratio_hang + (cfg.arm_tuck_ratio_bent - cfg.arm_tuck_ratio_hang) * bent_w
            inward_deg = min(cfg.arm_max_inward_deg, excess * ratio * dn_gate)
            # Respect anti-clipping floor so arms never clip into female ribcage/hips.
            max_allowed = max(0.0, abd_deg - cfg.arm_min_safe_abd_deg)
            inward_deg = min(inward_deg, max_allowed)

            if inward_deg > 1e-3:
                q_in = q_axis_angle(c_fwd, sign * math.radians(inward_deg))
                new_bi_w = q_norm(q_mul(q_in, dst_wrot[bi]))
                dst_wrot[bi] = new_bi_w
                dst_lrot[bi] = q_norm(q_mul(q_conj(dst_wrot[ci]), new_bi_w))
                dst_wrot[fi] = q_norm(q_mul(new_bi_w, dst_lrot[fi]))
                dst_wrot[wi] = q_norm(q_mul(dst_wrot[fi], dst_lrot[wi]))

        # 4. Lower-body stance narrowing & anatomical Q-angle knee-pole IK (fixes bow-legged walk/idle/crouch).
        if not in_air:
            # Determine target lateral ankle X positions without disturbing vertical foot height or stride Y.
            mid_x = 0.5 * (l_ankle[0] + r_ankle[0])
            half_w = 0.5 * (r_ankle[0] - l_ankle[0])
            # Only narrow when right foot is to the right of left foot (never invert crossovers or tight spins!).
            if half_w > 0.01:
                if crouch_alpha > 0.5:
                    scale_w = cfg.crouch_foot_scale
                    min_half = 0.5 * cfg.crouch_min_foot_width_m
                elif kind["is_idle"] or speed < 0.35:
                    scale_w = cfg.idle_stance_scale
                    min_half = 0.5 * cfg.idle_min_foot_width_m
                else:
                    scale_w = cfg.loco_foot_scale
                    min_half = 0.5 * cfg.loco_min_foot_width_m
                # Gently blend toward original stance during high yaw-rate turns/pivots/lateral strafes so
                # wide crossover/braking steps keep natural stability.
                pivot_relax = _smoothstep(1.8, 3.4, abs(fr.root_yaw_rate))
                eff_scale = scale_w + (1.0 - scale_w) * (0.55 * pivot_relax)
                new_half = max(min(half_w, min_half), half_w * eff_scale)
                l_tgt = (mid_x - new_half, l_ankle[1], l_ankle[2])
                r_tgt = (mid_x + new_half, r_ankle[1], r_ankle[2])
            else:
                l_tgt = l_ankle
                r_tgt = r_ankle

            # Compute pelvis forward (+Y) and right (+X) in actor space for knee-pole alignment.
            d_hips = q_norm(q_mul(dst_wrot[hips_idx], q_conj(sf_rig.world_bind_rot[hips_idx])))
            h_fwd = q_rot(d_hips, (0.0, 1.0, 0.0))
            h_fwd_xy = v_norm((h_fwd[0], h_fwd[1], 0.0)) if math.hypot(h_fwd[0], h_fwd[1]) > 1e-4 else (0.0, 1.0, 0.0)
            h_right_xy = (h_fwd_xy[1], -h_fwd_xy[0], 0.0)

            for side_sign, ti, ci, fi, hip_p, knee_p, ankle_p, tgt_p in (
                (-1.0, l_thigh_idx, l_calf_idx, l_foot_idx, l_hip, l_knee, l_ankle, l_tgt),
                (+1.0, r_thigh_idx, r_calf_idx, r_foot_idx, r_hip, r_knee, r_ankle, r_tgt),
            ):
                # Extract original FK knee pole perpendicular to hip->ankle.
                ha = v_sub(ankle_p, hip_p)
                ha_u = v_norm(ha) if v_len(ha) > 1e-5 else (0.0, 0.0, -1.0)
                v1 = v_sub(knee_p, hip_p)
                proj = v_dot(v1, ha_u)
                fk_pole = (v1[0] - proj * ha_u[0], v1[1] - proj * ha_u[1], v1[2] - proj * ha_u[2])
                if v_len(fk_pole) < 1e-4:
                    fk_pole = h_fwd_xy
                fk_pole_u = v_norm(fk_pole)

                # Measure outward lateral component of the knee pole relative to pelvis right axis.
                pole_out = side_sign * v_dot(fk_pole_u, h_right_xy)
                pole_fwd = v_dot(fk_pole_u, h_fwd_xy)
                # Only pull outward-bowing knees inward toward sagittal forward (+slight medial tuck on straight strides).
                if pole_out > 0.0 and pole_fwd > 0.10:
                    if crouch_alpha > 0.5:
                        inw = cfg.crouch_knee_inward_weight
                        medial_bias = 0.0
                    elif kind["is_idle"] or speed < 0.35:
                        inw = cfg.idle_knee_inward_weight
                        medial_bias = 0.02
                    else:
                        inw = cfg.upright_knee_inward_weight
                        # Taper anatomical Q-angle medial bias with speed so Walk knees settle cleanly
                        # (~16 cm, matching Bandai female walk) while Sprint knees stay >= 13 cm apart.
                        sprint_taper = 1.0 - _smoothstep(3.2, 5.4, speed)
                        medial_bias = 0.025 + 0.055 * sprint_taper
                    new_out = pole_out * (1.0 - inw) - medial_bias
                    delta_lat = (new_out - pole_out) * side_sign
                    desired_pole = v_norm((
                        fk_pole_u[0] + delta_lat * h_right_xy[0],
                        fk_pole_u[1] + delta_lat * h_right_xy[1],
                        fk_pole_u[2],
                    ))
                else:
                    desired_pole = fk_pole_u

                _solve_two_bone_leg_ik_with_pole(
                    sf_parents, dst_lpos, dst_lrot, dst_wrot,
                    ti, ci, fi, tgt_p, desired_pole,
                )

        # Hemisphere continuity so GLB linear/slerp interpolation never flips 360 deg.
        if prev_rot is not None:
            for i in range(len(dst_lrot)):
                q = dst_lrot[i]
                pq = prev_rot[i]
                if q[0] * pq[0] + q[1] * pq[1] + q[2] * pq[2] + q[3] * pq[3] < 0.0:
                    dst_lrot[i] = (-q[0], -q[1], -q[2], -q[3])
        prev_rot = dst_lrot

        new_lpos.append(dst_lpos)
        new_lrot.append(dst_lrot)
        fwpos, _ = compute_fk(sf_parents, dst_lpos, dst_lrot)
        new_wpos.append(fwpos)

    # Re-bake motion features so foot local positions & velocities match the female poses exactly.
    motion = extract_motion_features(
        fps=clip.fps,
        is_loop=clip.is_loop,
        root_pos_world=clip.root_pos_world,
        root_yaw_world=clip.root_yaw_world,
        left_foot=[pose[l_foot_idx] for pose in new_wpos],
        right_foot=[pose[r_foot_idx] for pose in new_wpos],
        hips=[pose[hips_idx] for pose in new_wpos],
        ankle_z=sf_ankle_z,
        frame_in_air=frame_in_air,
        contact_l=[fr.contact_l for fr in clip.features],
        contact_r=[fr.contact_r for fr in clip.features],
        enable_warping=[fr.enable_warping for fr in clip.features],
        disable_additive_leans=[fr.disable_additive_leans for fr in clip.features],
    )

    return RetargetedClip(
        name=clip.name,
        fps=clip.fps,
        num_frames=clip.num_frames,
        is_loop=clip.is_loop,
        sf_local_pos=new_lpos,
        sf_local_rot=new_lrot,
        root_pos_world=clip.root_pos_world,
        root_yaw_world=clip.root_yaw_world,
        features=motion.frames,
        min_foot_z=motion.min_foot_z,
        max_foot_z=motion.max_foot_z,
        peak_root_speed=motion.peak_root_speed,
        entry_window=clip.entry_window,
    )


def retarget_gasp_female_clip(
    clip: GaspClip,
    uefn_sk: UefnSkeleton,
    sf_rig: StarfieldRig,
    is_loop: bool = False,
    *,
    apply_gaze_leveling: bool = True,
    cfg: FemaleStyleConfig = FemaleStyleConfig(),
) -> RetargetedClip:
    """Retargets a GASP clip onto Starfield's rig without baked male arm flare, then applies female style."""
    base = retarget_clip(
        clip,
        uefn_sk,
        sf_rig,
        is_loop=is_loop,
        apply_gaze_leveling=apply_gaze_leveling,
        apply_arm_clearance=False,
    )
    return apply_female_style_to_clip(base, sf_rig, cfg=cfg)
