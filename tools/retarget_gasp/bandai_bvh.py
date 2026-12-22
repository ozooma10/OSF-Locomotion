"""Bandai Namco Research Motion Dataset BVH parser, seamless loop extractor, and Starfield retargeter.

License note: Bandai-Namco-Research-Motiondataset-1 & -2 are licensed under CC BY-NC 4.0
(non-commercial use and derivatives permitted with attribution to Bandai Namco Research Inc.).

Skeleton convention (verified directly on Mirai Komachi Dataset-2 BVHs):
  - Input BVH is right-handed Y-up in centimetres with channel order
    [Xposition, Yposition, Zposition, Zrotation, Xrotation, Yrotation].
  - Rotating world space by +90 deg around +X maps (x, y, z)_yup -> (x, -z, y)_zup in metres.
  - Because Mirai Komachi uses mirrored Maya-style local bone axes (+X along left limbs,
    -X along right limbs), every mapped bone defines an explicit canonical anatomical reference
    orientation in Z-up actor space (+X right, +Y forward, +Z up). Retargeting applies the exact
    world-space delta (Q_frame * conj(Q_ref)) onto Starfield's bind rotation, then solves 2-bone
    leg IK onto ground-calibrated Starfield ankles (0.1154 m).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from motion_features import extract_motion_features
from motion_math import Quat, Vec3, q_rot, q_yaw_z, v_add, v_sub, wrap_angle
from retarget_starfield import (
    RetargetedClip,
    StarfieldRig,
    _solve_two_bone_leg_ik,
    compute_fk,
    q_axis_angle,
    q_from_basis_align,
    q_from_vectors,
    q_nlerp,
    q_signed_twist,
    v_cross,
    v_dot,
    v_len,
    v_norm,
)
from uasset_reader import q_conj, q_mul, q_norm


@dataclass(frozen=True)
class BvhBone:
    idx: int
    name: str
    parent: int
    offset_cm: Vec3
    channels: Tuple[str, ...]


@dataclass
class BvhClip:
    name: str
    bones: List[BvhBone]
    name_to_idx: Dict[str, int]
    fps: float
    world_pos_zup_m: List[List[Vec3]]
    world_rot_zup: List[List[Quat]]


# Canonical anatomical reference basis (local X, local Y) in Z-up actor space (+X right, +Y fwd, +Z up)
# for each Mirai Komachi BVH bone in a neutral standing A/T-pose.
# Verified by checking world local axes on standing/walking Dataset-2 takes.
def _quat_from_xy(ex: Vec3, ey: Vec3) -> Quat:
    return q_from_basis_align((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), ex, ey)


BANDAI_REF_WORLD_ROT: Dict[str, Quat] = {
    "Hips":       _quat_from_xy((0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
    "Spine":      _quat_from_xy((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    "Chest":      _quat_from_xy((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    "Neck":       _quat_from_xy((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    "Head":       _quat_from_xy((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    "Shoulder_L": _quat_from_xy((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    "UpperArm_L": _quat_from_xy((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)),
    "LowerArm_L": _quat_from_xy((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)),
    "Hand_L":     _quat_from_xy((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)),
    "Shoulder_R": _quat_from_xy((-1.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
    "UpperArm_R": _quat_from_xy((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "LowerArm_R": _quat_from_xy((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "Hand_R":     _quat_from_xy((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "UpperLeg_L": _quat_from_xy((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)),
    "LowerLeg_L": _quat_from_xy((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)),
    "Foot_L":     _quat_from_xy((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)),
    "Toes_L":     _quat_from_xy((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)),
    "UpperLeg_R": _quat_from_xy((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "LowerLeg_R": _quat_from_xy((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "Foot_R":     _quat_from_xy((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0)),
    "Toes_R":     _quat_from_xy((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0)),
}

# Direction each Bandai bone points in its canonical reference pose above (used to align Starfield's bind A-pose).
BANDAI_REF_LIMB_DIR: Dict[str, Vec3] = {
    "L_Biceps":  (0.0, 0.0, -1.0),
    "L_Forearm": (0.0, 0.0, -1.0),
    "R_Biceps":  (0.0, 0.0, -1.0),
    "R_Forearm": (0.0, 0.0, -1.0),
    "L_Thigh":   (0.0, 0.0, -1.0),
    "L_Calf":    (0.0, 0.0, -1.0),
    "R_Thigh":   (0.0, 0.0, -1.0),
    "R_Calf":    (0.0, 0.0, -1.0),
}

SF_LIMB_CHILD: Dict[str, str] = {
    "L_Biceps":  "L_Forearm",
    "L_Forearm": "L_Wrist",
    "R_Biceps":  "R_Forearm",
    "R_Forearm": "R_Wrist",
    "L_Thigh":   "L_Calf",
    "L_Calf":    "L_Foot",
    "R_Thigh":   "R_Calf",
    "R_Calf":    "R_Foot",
}

BANDAI_TO_STARFIELD: Dict[str, str] = {
    "Hips":       "C_Hips",
    "Spine":      "C_Spine",
    "Chest":      "C_Chest",
    "Neck":       "C_Neck",
    "Head":       "C_Head",
    "UpperArm_L": "L_Biceps",
    "LowerArm_L": "L_Forearm",
    "UpperArm_R": "R_Biceps",
    "LowerArm_R": "R_Forearm",
    "UpperLeg_L": "L_Thigh",
    "LowerLeg_L": "L_Calf",
    "Foot_L":     "L_Foot",
    "Toes_L":     "L_Toe",
    "UpperLeg_R": "R_Thigh",
    "LowerLeg_R": "R_Calf",
    "Foot_R":     "R_Foot",
    "Toes_R":     "R_Toe",
}

STARFIELD_TO_BANDAI: Dict[str, str] = {v: k for k, v in BANDAI_TO_STARFIELD.items()}

BANDAI_SYNTH_BLENDED: Dict[str, Tuple[str, str, float]] = {
    "C_Waist":  ("Hips", "Spine", 0.50),
    "C_Spine1": ("Spine", "Chest", 0.35),
    "C_Spine2": ("Spine", "Chest", 0.70),
    "C_Neck1":  ("Neck", "Head", 0.50),
}

FINGER_BONE_PREFIXES = (
    "L_Thumb", "L_Index", "L_Middle", "L_Ring", "L_Pinky",
    "R_Thumb", "R_Index", "R_Middle", "R_Ring", "R_Pinky",
)


def load_bvh(path: str | Path) -> BvhClip:
    """Loads a Bandai Namco BVH file and evaluates world transforms in RH Z-up metres."""
    p = Path(path)
    lines = p.read_text(encoding="utf-8").splitlines()
    bones: List[BvhBone] = []
    stack: List[int] = []
    offsets: List[Vec3] = []
    channels: List[Tuple[str, ...]] = []
    names: List[str] = []
    parents: List[int] = []

    i = 0
    while i < len(lines):
        s = lines[i].strip()
        if s.startswith("ROOT ") or s.startswith("JOINT "):
            idx = len(names)
            names.append(s.split()[1])
            parents.append(stack[-1] if stack else -1)
            offsets.append((0.0, 0.0, 0.0))
            channels.append(())
            stack.append(idx)
        elif s.startswith("End Site"):
            stack.append(-2)
        elif s.startswith("OFFSET "):
            if stack and stack[-1] >= 0:
                vals = s.split()[1:4]
                offsets[stack[-1]] = (float(vals[0]), float(vals[1]), float(vals[2]))
        elif s.startswith("CHANNELS "):
            if stack and stack[-1] >= 0:
                channels[stack[-1]] = tuple(s.split()[2:])
        elif s == "}":
            stack.pop()
        elif s == "MOTION":
            i += 1
            break
        i += 1

    for idx in range(len(names)):
        bones.append(BvhBone(idx=idx, name=names[idx], parent=parents[idx], offset_cm=offsets[idx], channels=channels[idx]))

    n_frames = int(lines[i].split(":")[1].strip())
    i += 1
    frame_time = float(lines[i].split(":")[1].strip())
    i += 1
    fps = round(1.0 / frame_time, 3)

    q_yz = q_axis_angle((1.0, 0.0, 0.0), math.pi * 0.5)  # Y-up -> Z-up: (x,y,z) -> (x,-z,y)
    world_pos_zup_m: List[List[Vec3]] = []
    world_rot_zup: List[List[Quat]] = []

    for k in range(n_frames):
        if i + k >= len(lines) or not lines[i + k].strip():
            continue
        vals = [float(x) for x in lines[i + k].split()]
        wpos_yup: List[Vec3] = [(0.0, 0.0, 0.0)] * len(bones)
        wrot_yup: List[Quat] = [(0.0, 0.0, 0.0, 1.0)] * len(bones)
        cur = 0
        for b in bones:
            q: Quat = (0.0, 0.0, 0.0, 1.0)
            has_pos = False
            px = py = pz = 0.0
            for ch in b.channels:
                v = vals[cur]
                cur += 1
                if ch == "Xposition":
                    px = v
                    has_pos = True
                elif ch == "Yposition":
                    py = v
                    has_pos = True
                elif ch == "Zposition":
                    pz = v
                    has_pos = True
                elif ch == "Xrotation":
                    q = q_mul(q, q_axis_angle((1.0, 0.0, 0.0), math.radians(v)))
                elif ch == "Yrotation":
                    q = q_mul(q, q_axis_angle((0.0, 1.0, 0.0), math.radians(v)))
                elif ch == "Zrotation":
                    q = q_mul(q, q_axis_angle((0.0, 0.0, 1.0), math.radians(v)))
            q = q_norm(q)
            if has_pos and b.parent >= 0:
                lpos = (px, py, pz)
            elif has_pos:
                lpos = (b.offset_cm[0] + px, b.offset_cm[1] + py, b.offset_cm[2] + pz)
            else:
                lpos = b.offset_cm
            if b.parent < 0:
                wpos_yup[b.idx] = lpos
                wrot_yup[b.idx] = q
            else:
                pr = wrot_yup[b.parent]
                wrot_yup[b.idx] = q_norm(q_mul(pr, q))
                wpos_yup[b.idx] = v_add(wpos_yup[b.parent], q_rot(pr, lpos))

        world_pos_zup_m.append([q_rot(q_yz, (v[0] * 0.01, v[1] * 0.01, v[2] * 0.01)) for v in wpos_yup])
        world_rot_zup.append([q_norm(q_mul(q_yz, q)) for q in wrot_yup])

    return BvhClip(
        name=p.stem,
        bones=bones,
        name_to_idx={b.name: b.idx for b in bones},
        fps=fps,
        world_pos_zup_m=world_pos_zup_m,
        world_rot_zup=world_rot_zup,
    )


def find_best_loop_window(
    clip: BvhClip,
    min_period: int = 20,
    max_period: int = 48,
) -> Tuple[int, int, float]:
    """Finds the [start, end] 2-stride periodic cycle with minimum pose+velocity seam RMS (metres)."""
    n = len(clip.world_pos_zup_m)
    hips_i = clip.name_to_idx["Hips"]
    s0 = max(2, int(n * 0.20))
    s1 = min(n - 2, int(n * 0.80))
    rel = [
        [(p[0] - fr[hips_i][0], p[1] - fr[hips_i][1], p[2]) for p in fr]
        for fr in clip.world_pos_zup_m
    ]
    n_bones = len(clip.bones)
    best = (1e9, s0, min(n - 1, s0 + min_period))
    for a in range(s0, max(s0 + 1, s1 - min_period)):
        for per in range(min_period, min(max_period, s1 - a) + 1):
            b = a + per
            err = 0.0
            for j in range(1, n_bones):
                ra, rb = rel[a][j], rel[b][j]
                d0 = (ra[0] - rb[0]) ** 2 + (ra[1] - rb[1]) ** 2 + (ra[2] - rb[2]) ** 2
                va = (rel[a + 1][j][0] - rel[a - 1][j][0], rel[a + 1][j][1] - rel[a - 1][j][1], rel[a + 1][j][2] - rel[a - 1][j][2])
                vb = (rel[b + 1][j][0] - rel[b - 1][j][0], rel[b + 1][j][1] - rel[b - 1][j][1], rel[b + 1][j][2] - rel[b - 1][j][2])
                dv = (va[0] - vb[0]) ** 2 + (va[1] - vb[1]) ** 2 + (va[2] - vb[2]) ** 2
                err += d0 + 4.0 * dv
            rms = math.sqrt(err / n_bones)
            if rms < best[0]:
                best = (rms, a, b)
    return best[1], best[2], best[0]


def _make_seamless_loop(
    lpos_frames: List[List[Vec3]],
    lrot_frames: List[List[Quat]],
    com_idx: int,
) -> None:
    """Smoothly distributes end-to-start loop residual across the full cycle so frame 0 == frame N-1."""
    n = len(lrot_frames)
    if n < 4:
        return
    # COM translation closure (cubic ease distributes residual uniformly with zero velocity kink).
    p_start = lpos_frames[0][com_idx]
    p_end = lpos_frames[-1][com_idx]
    dp = (p_start[0] - p_end[0], p_start[1] - p_end[1], p_start[2] - p_end[2])
    n_bones = len(lrot_frames[0])

    # Precompute end->start quaternion delta for each bone.
    dq_end: List[Quat] = []
    for bi in range(n_bones):
        q0 = lrot_frames[0][bi]
        qn = lrot_frames[-1][bi]
        if q0[0] * qn[0] + q0[1] * qn[1] + q0[2] * qn[2] + q0[3] * qn[3] < 0.0:
            qn = (-qn[0], -qn[1], -qn[2], -qn[3])
        dq = q_norm(q_mul(q0, q_conj(qn)))
        if dq[3] < 0.0:
            dq = (-dq[0], -dq[1], -dq[2], -dq[3])
        dq_end.append(dq)

    ident: Quat = (0.0, 0.0, 0.0, 1.0)
    for f in range(n):
        u = float(f) / float(n - 1)
        w = u * u * (3.0 - 2.0 * u)  # Smoothstep: zero slope at both ends!
        cp = lpos_frames[f][com_idx]
        lpos_frames[f][com_idx] = (cp[0] + dp[0] * w, cp[1] + dp[1] * w, cp[2] + dp[2] * w)
        for bi in range(n_bones):
            if dq_end[bi][3] < 0.9999999:
                corr = q_nlerp(ident, dq_end[bi], w)
                q = q_norm(q_mul(corr, lrot_frames[f][bi]))
                if f > 0:
                    pq = lrot_frames[f - 1][bi]
                    if q[0] * pq[0] + q[1] * pq[1] + q[2] * pq[2] + q[3] * pq[3] < 0.0:
                        q = (-q[0], -q[1], -q[2], -q[3])
                lrot_frames[f][bi] = q


def retarget_bandai_loop(
    bvh: BvhClip,
    sf_rig: StarfieldRig,
    *,
    clip_name: str,
    frame_range: Optional[Tuple[int, int]] = None,
    min_period: int = 20,
    max_period: int = 48,
    relaxed_finger_rots: Optional[Dict[str, Quat]] = None,
    target_speed_mps: Optional[float] = None,
) -> RetargetedClip:
    """Extracts a seamless cyclic locomotion loop from a Bandai BVH and retargets it onto Starfield's rig."""
    if frame_range is None:
        a, b, _ = find_best_loop_window(bvh, min_period=min_period, max_period=max_period)
    else:
        a, b = frame_range
    # Include endpoint frame b so frame 0 == frame N-1 for Starfield's looping convention.
    frame_indices = list(range(a, b + 1))
    n_frames = len(frame_indices)

    bi = bvh.name_to_idx
    si = sf_rig.name_to_idx
    sf_parents = [bn.parent for bn in sf_rig.bones]

    hips_bi = bi["Hips"]
    lu_bi, ll_bi, lf_bi = bi["UpperLeg_L"], bi["LowerLeg_L"], bi["Foot_L"]
    ru_bi, rl_bi, rf_bi = bi["UpperLeg_R"], bi["LowerLeg_R"], bi["Foot_R"]

    # Measure leg-length scale from Bandai Mirai Komachi rig to Starfield rig.
    p_ref = bvh.world_pos_zup_m[a]
    bvh_leg = v_len(v_sub(p_ref[ll_bi], p_ref[lu_bi])) + v_len(v_sub(p_ref[lf_bi], p_ref[ll_bi]))
    sf_leg = (
        v_len(v_sub(sf_rig.world_bind_pos[si["L_Calf"]], sf_rig.world_bind_pos[si["L_Thigh"]]))
        + v_len(v_sub(sf_rig.world_bind_pos[si["L_Foot"]], sf_rig.world_bind_pos[si["L_Calf"]]))
    )
    leg_scale = sf_leg / max(bvh_leg, 1e-4)

    sf_ankle_z = 0.5 * (sf_rig.world_bind_pos[si["L_Foot"]][2] + sf_rig.world_bind_pos[si["R_Foot"]][2])
    bvh_min_ankle_z = min(
        min(bvh.world_pos_zup_m[f][lf_bi][2], bvh.world_pos_zup_m[f][rf_bi][2])
        for f in frame_indices
    )
    bvh_hip_drop = p_ref[hips_bi][2] - 0.5 * (p_ref[lu_bi][2] + p_ref[ru_bi][2])
    sf_hip_drop = sf_rig.world_bind_pos[si["COM"]][2] - 0.5 * (
        sf_rig.world_bind_pos[si["L_Thigh"]][2] + sf_rig.world_bind_pos[si["R_Thigh"]][2]
    )

    # Compute overall loop travel heading and align it to exact +Y.
    h_start = bvh.world_pos_zup_m[a][hips_bi]
    h_end = bvh.world_pos_zup_m[b][hips_bi]
    travel_dx, travel_dy = h_end[0] - h_start[0], h_end[1] - h_start[1]
    travel_dist = math.hypot(travel_dx, travel_dy)
    # q_yaw_z(theta) rotates +Y -> (-sin(theta), cos(theta)); map travel -> +Y via yaw = atan2(dx, dy).
    heading_yaw = math.atan2(-travel_dx, travel_dy) if travel_dist > 0.05 else 0.0
    inv_heading = q_yaw_z(-heading_yaw)

    # Precompute bind-pose limb alignment from Starfield's A-pose to Bandai's canonical limb down-vector.
    align_q: Dict[str, Quat] = {}
    for sf_name, ref_dir in BANDAI_REF_LIMB_DIR.items():
        ch_name = SF_LIMB_CHILD[sf_name]
        sf_dir = v_sub(sf_rig.world_bind_pos[si[ch_name]], sf_rig.world_bind_pos[si[sf_name]])
        align_q[sf_name] = q_from_vectors(sf_dir, ref_dir)

    # Align Starfield feet & toes yaw-only to +Y so soles stay level with the ground.
    for sf_f, sf_t in (("L_Foot", "L_Toe"), ("R_Foot", "R_Toe")):
        sf_dir = v_sub(sf_rig.world_bind_pos[si[sf_t]], sf_rig.world_bind_pos[si[sf_f]])
        yaw_sf = math.atan2(sf_dir[1], sf_dir[0])
        align_q[sf_f] = q_yaw_z(wrap_angle(math.pi * 0.5 - yaw_sf))
        align_q[sf_t] = align_q[sf_f]

    # Relaxed wrist alignment so Bandai hands align naturally with Starfield's forearm->middle finger axis.
    for sf_w, sf_m, sf_i, sf_p, sign in (
        ("L_Wrist", "L_Middle", "L_Index", "L_Pinky", -1.0),
        ("R_Wrist", "R_Middle", "R_Index", "R_Pinky", +1.0),
    ):
        align_q[sf_w] = q_from_basis_align(
            v_sub(sf_rig.world_bind_pos[si[sf_m]], sf_rig.world_bind_pos[si[sf_w]]),
            v_sub(sf_rig.world_bind_pos[si[sf_i]], sf_rig.world_bind_pos[si[sf_p]]),
            (0.0, 0.0, -1.0),
            (0.0, 1.0, 0.0),
        )

    com_idx = si["COM"]
    hips_idx = si["C_Hips"]
    l_thigh_idx, l_calf_idx, l_foot_idx = si["L_Thigh"], si["L_Calf"], si["L_Foot"]
    r_thigh_idx, r_calf_idx, r_foot_idx = si["R_Thigh"], si["R_Calf"], si["R_Foot"]
    sf_count = len(sf_rig.bones)

    sf_local_pos: List[List[Vec3]] = []
    sf_local_rot: List[List[Quat]] = []
    root_pos_world: List[Vec3] = []
    root_yaw_world: List[float] = []

    # Constant linear forward speed for the seamless loop trajectory (eliminates periodic horizontal drift).
    total_scaled_dist = travel_dist * leg_scale
    native_dur = max(1e-4, (n_frames - 1) / bvh.fps)
    out_fps = bvh.fps
    if target_speed_mps is not None and total_scaled_dist > 0.1:
        native_spd = total_scaled_dist / native_dur
        rate_scale = max(0.85, min(1.22, target_speed_mps / native_spd))
        out_fps = round(bvh.fps * rate_scale, 3)

    h_origin_xy = (h_start[0], h_start[1], 0.0)
    prev_rot: Optional[List[Quat]] = None
    for k, src_f in enumerate(frame_indices):
        wp_raw = bvh.world_pos_zup_m[src_f]
        wr_raw = bvh.world_rot_zup[src_f]

        # Transform BVH frame into heading-aligned actor space (+Y forward), preserving world Z height!
        wp = [q_rot(inv_heading, v_sub(p, h_origin_xy)) for p in wp_raw]
        wr = [q_norm(q_mul(inv_heading, q)) for q in wr_raw]

        # Synthetic straight-line root progression along +Y matching exact travel distance.
        frac = float(k) / float(max(1, n_frames - 1))
        root_y = frac * travel_dist
        root_pos_world.append((0.0, root_y * leg_scale, 0.0))
        root_yaw_world.append(0.0)

        # Actor-local positions relative to constant-velocity root origin (0, root_y, 0).
        pelvis_rel = (wp[hips_bi][0], wp[hips_bi][1] - root_y, wp[hips_bi][2])
        lfoot_rel = (wp[lf_bi][0], wp[lf_bi][1] - root_y, wp[lf_bi][2])
        rfoot_rel = (wp[rf_bi][0], wp[rf_bi][1] - root_y, wp[rf_bi][2])

        dst_lpos = [bn.bind_pos for bn in sf_rig.bones]
        dst_lrot = [bn.bind_rot for bn in sf_rig.bones]
        dst_wrot = [bn.bind_rot for bn in sf_rig.bones]

        com_z = sf_ankle_z + (pelvis_rel[2] - bvh_hip_drop - bvh_min_ankle_z) * leg_scale + sf_hip_drop
        dst_lpos[com_idx] = (pelvis_rel[0] * leg_scale, pelvis_rel[1] * leg_scale, com_z)

        resolved = [False] * sf_count

        def resolve_rot(i_sf: int) -> None:
            if resolved[i_sf]:
                return
            par = sf_parents[i_sf]
            if par >= 0:
                resolve_rot(par)
            bn = sf_rig.bones[i_sf]
            b_name = STARFIELD_TO_BANDAI.get(bn.name)
            if b_name is not None and b_name in bi:
                q_cur = wr[bi[b_name]]
                q_ref = BANDAI_REF_WORLD_ROT[b_name]
                delta_w = q_norm(q_mul(q_cur, q_conj(q_ref)))
                qa = align_q.get(bn.name, (0.0, 0.0, 0.0, 1.0))
                target_w = q_norm(q_mul(delta_w, q_mul(qa, sf_rig.world_bind_rot[i_sf])))
                dst_wrot[i_sf] = target_w
                dst_lrot[i_sf] = q_norm(q_mul(q_conj(dst_wrot[par]), target_w)) if par >= 0 else target_w
            elif bn.name in BANDAI_SYNTH_BLENDED:
                ba, bb, t_blend = BANDAI_SYNTH_BLENDED[bn.name]
                da = q_norm(q_mul(wr[bi[ba]], q_conj(BANDAI_REF_WORLD_ROT[ba])))
                db = q_norm(q_mul(wr[bi[bb]], q_conj(BANDAI_REF_WORLD_ROT[bb])))
                delta_w = q_nlerp(da, db, t_blend)
                target_w = q_norm(q_mul(delta_w, sf_rig.world_bind_rot[i_sf]))
                dst_wrot[i_sf] = target_w
                dst_lrot[i_sf] = q_norm(q_mul(q_conj(dst_wrot[par]), target_w)) if par >= 0 else target_w
            elif bn.name in ("L_Clavicle", "R_Clavicle"):
                # Gently transfer 35% of Bandai Shoulder rotation without collapsing Starfield's clavicle.
                sh_name = "Shoulder_L" if bn.name == "L_Clavicle" else "Shoulder_R"
                d_sh = q_norm(q_mul(wr[bi[sh_name]], q_conj(BANDAI_REF_WORLD_ROT[sh_name])))
                delta_w = q_nlerp((0.0, 0.0, 0.0, 1.0), d_sh, 0.35)
                target_w = q_norm(q_mul(delta_w, sf_rig.world_bind_rot[i_sf]))
                dst_wrot[i_sf] = target_w
                dst_lrot[i_sf] = q_norm(q_mul(q_conj(dst_wrot[par]), target_w)) if par >= 0 else target_w
            elif bn.name in ("L_Wrist", "R_Wrist"):
                h_name = "Hand_L" if bn.name == "L_Wrist" else "Hand_R"
                d_h = q_norm(q_mul(wr[bi[h_name]], q_conj(BANDAI_REF_WORLD_ROT[h_name])))
                target_w = q_norm(q_mul(d_h, q_mul(align_q[bn.name], sf_rig.world_bind_rot[i_sf])))
                dst_wrot[i_sf] = target_w
                dst_lrot[i_sf] = q_norm(q_mul(q_conj(dst_wrot[par]), target_w)) if par >= 0 else target_w
            elif relaxed_finger_rots is not None and bn.name in relaxed_finger_rots:
                dst_lrot[i_sf] = relaxed_finger_rots[bn.name]
                dst_wrot[i_sf] = q_norm(q_mul(dst_wrot[par], dst_lrot[i_sf])) if par >= 0 else dst_lrot[i_sf]
            else:
                dst_lrot[i_sf] = bn.bind_rot
                dst_wrot[i_sf] = q_norm(q_mul(dst_wrot[par], bn.bind_rot)) if par >= 0 else bn.bind_rot
            resolved[i_sf] = True

        for i_sf in range(sf_count):
            resolve_rot(i_sf)

        # Solve 2-bone leg IK onto ground-calibrated Bandai feminine foot targets with minimum 7 cm boot clearance.
        l_x = lfoot_rel[0] * leg_scale
        r_x = rfoot_rel[0] * leg_scale
        min_foot_sep = 0.072
        if r_x - l_x < min_foot_sep:
            mid_fx = 0.5 * (l_x + r_x)
            l_x = mid_fx - 0.5 * min_foot_sep
            r_x = mid_fx + 0.5 * min_foot_sep
        l_tgt = (
            l_x,
            lfoot_rel[1] * leg_scale,
            max(sf_ankle_z, sf_ankle_z + (lfoot_rel[2] - bvh_min_ankle_z) * leg_scale),
        )
        r_tgt = (
            r_x,
            rfoot_rel[1] * leg_scale,
            max(sf_ankle_z, sf_ankle_z + (rfoot_rel[2] - bvh_min_ankle_z) * leg_scale),
        )
        _solve_two_bone_leg_ik(sf_rig, sf_parents, dst_lpos, dst_lrot, dst_wrot, l_thigh_idx, l_calf_idx, l_foot_idx, l_tgt)
        _solve_two_bone_leg_ik(sf_rig, sf_parents, dst_lpos, dst_lrot, dst_wrot, r_thigh_idx, r_calf_idx, r_foot_idx, r_tgt)

        # Softly tuck Bandai's wider anime-style arm flare inward for Starfield's wider 30.7 cm shoulders
        # using shoulder adduction + subtle internal humerus twist (0.0 deg elbow varus!).
        chest_i = si["C_Chest"]
        d_ch = q_norm(q_mul(dst_wrot[chest_i], q_conj(sf_rig.world_bind_rot[chest_i])))
        ch_fwd = q_rot(d_ch, (0.0, 1.0, 0.0))
        arm_wpos, _ = compute_fk(sf_parents, dst_lpos, dst_lrot)
        for side_s, sign in (("L", -1.0), ("R", +1.0)):
            ci = si[f"{side_s}_Clavicle"]
            bi_sf = si[f"{side_s}_Biceps"]
            fi_sf = si[f"{side_s}_Forearm"]
            wi_sf = si[f"{side_s}_Wrist"]
            ua_vec = v_sub(arm_wpos[fi_sf], arm_wpos[bi_sf])
            ua_axis = v_norm(ua_vec) if v_len(ua_vec) > 1e-4 else (0.0, 0.0, -1.0)
            # Internal humerus rotation around downward upper-arm axis brings outward bent hands inward cleanly.
            q_int_rot = q_axis_angle(ua_axis, -sign * math.radians(16.0))
            q_tuck = q_axis_angle(ch_fwd, sign * math.radians(3.0))
            new_bi_w = q_norm(q_mul(q_tuck, q_mul(q_int_rot, dst_wrot[bi_sf])))
            dst_wrot[bi_sf] = new_bi_w
            dst_lrot[bi_sf] = q_norm(q_mul(q_conj(dst_wrot[ci]), new_bi_w))
            dst_wrot[fi_sf] = q_norm(q_mul(new_bi_w, dst_lrot[fi_sf]))
            dst_wrot[wi_sf] = q_norm(q_mul(dst_wrot[fi_sf], dst_lrot[wi_sf]))

        # Hemisphere continuity.
        if prev_rot is not None:
            for i_sf in range(sf_count):
                q = dst_lrot[i_sf]
                pq = prev_rot[i_sf]
                if q[0] * pq[0] + q[1] * pq[1] + q[2] * pq[2] + q[3] * pq[3] < 0.0:
                    dst_lrot[i_sf] = (-q[0], -q[1], -q[2], -q[3])
        prev_rot = dst_lrot

        sf_local_pos.append(dst_lpos)
        sf_local_rot.append(dst_lrot)

    # Close loop seam smoothly so frame 0 == frame N-1 with C1 velocity continuity.
    _make_seamless_loop(sf_local_pos, sf_local_rot, com_idx)

    # Recompute FK and seat ground contact cleanly at sf_ankle_z.
    wpos_frames = [compute_fk(sf_parents, sf_local_pos[f], sf_local_rot[f])[0] for f in range(n_frames)]
    min_z = min(min(p[l_foot_idx][2], p[r_foot_idx][2]) for p in wpos_frames)
    z_shift = sf_ankle_z - min_z
    if abs(z_shift) < 0.12 and abs(z_shift) > 0.001:
        for f in range(n_frames):
            cx, cy, cz = sf_local_pos[f][com_idx]
            sf_local_pos[f][com_idx] = (cx, cy, cz + z_shift)
        wpos_frames = [compute_fk(sf_parents, sf_local_pos[f], sf_local_rot[f])[0] for f in range(n_frames)]

    motion = extract_motion_features(
        fps=out_fps,
        is_loop=True,
        root_pos_world=root_pos_world,
        root_yaw_world=root_yaw_world,
        left_foot=[p[l_foot_idx] for p in wpos_frames],
        right_foot=[p[r_foot_idx] for p in wpos_frames],
        hips=[p[hips_idx] for p in wpos_frames],
        ankle_z=sf_ankle_z,
        frame_in_air=[False] * n_frames,
    )

    return RetargetedClip(
        name=clip_name,
        fps=out_fps,
        num_frames=n_frames,
        is_loop=True,
        sf_local_pos=sf_local_pos,
        sf_local_rot=sf_local_rot,
        root_pos_world=root_pos_world,
        root_yaw_world=root_yaw_world,
        features=motion.frames,
        min_foot_z=motion.min_foot_z,
        max_foot_z=motion.max_foot_z,
        peak_root_speed=motion.peak_root_speed,
        entry_window=None,
    )


def extract_relaxed_finger_rots(idle_clip: RetargetedClip, sf_rig: StarfieldRig) -> Dict[str, Quat]:
    """Extracts relaxed finger local rotations from frame 0 of a retargeted GASP idle clip."""
    out: Dict[str, Quat] = {}
    for bn in sf_rig.bones:
        if any(bn.name.startswith(pref) for pref in FINGER_BONE_PREFIXES):
            out[bn.name] = idle_clip.sf_local_rot[0][bn.idx]
    return out
