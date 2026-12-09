"""Retargets UEFN GASP clips onto Starfield's human rig and emits GLB + .mmdb motion-matching data.

Key guarantees:
  - Exact Starfield human skeleton hierarchy and bind translations from skeleton_female.rig.
  - Automatic per-limb A-pose bind alignment so arms, legs, and feet match source 3D directions.
  - Root horizontal translation and root yaw are stripped into .mmdb trajectory features (never
    baked onto Root, avoiding double-movement / double-rotation in Starfield).
  - Ground-plane height calibration maps planted UEFN ankles to Starfield's exact ankle height.
  - Consecutive quaternion sign continuity prevents 360-degree interpolation flips.
"""
from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from uasset_reader import GaspClip, Quat, UefnSkeleton, Vec3, q_conj, q_mul, q_norm, q_rot

# UEFN bone name -> Starfield human rig bone name
UEFN_TO_STARFIELD: Dict[str, str] = {
    "pelvis": "C_Hips",
    "spine_01": "C_Spine",
    "spine_03": "C_Spine2",
    "neck_01": "C_Neck",
    "neck_02": "C_Neck1",
    "head": "C_Head",
    "thigh_l": "L_Thigh",
    "calf_l": "L_Calf",
    "foot_l": "L_Foot",
    "ball_l": "L_Toe",
    "thigh_r": "R_Thigh",
    "calf_r": "R_Calf",
    "foot_r": "R_Foot",
    "ball_r": "R_Toe",
    "clavicle_l": "L_Clavicle",
    "upperarm_l": "L_Biceps",
    "lowerarm_l": "L_Forearm",
    "hand_l": "L_Wrist",
    "clavicle_r": "R_Clavicle",
    "upperarm_r": "R_Biceps",
    "lowerarm_r": "R_Forearm",
    "hand_r": "R_Wrist",
    "thumb_01_l": "L_Thumb",
    "thumb_02_l": "L_Thumb1",
    "thumb_03_l": "L_Thumb2",
    "index_01_l": "L_Index",
    "index_02_l": "L_Index1",
    "index_03_l": "L_Index2",
    "middle_01_l": "L_Middle",
    "middle_02_l": "L_Middle1",
    "middle_03_l": "L_Middle2",
    "ring_01_l": "L_Ring",
    "ring_02_l": "L_Ring1",
    "ring_03_l": "L_Ring2",
    "pinky_01_l": "L_Pinky",
    "pinky_02_l": "L_Pinky1",
    "pinky_03_l": "L_Pinky2",
    "thumb_01_r": "R_Thumb",
    "thumb_02_r": "R_Thumb1",
    "thumb_03_r": "R_Thumb2",
    "index_01_r": "R_Index",
    "index_02_r": "R_Index1",
    "index_03_r": "R_Index2",
    "middle_01_r": "R_Middle",
    "middle_02_r": "R_Middle1",
    "middle_03_r": "R_Middle2",
    "ring_01_r": "R_Ring",
    "ring_02_r": "R_Ring1",
    "ring_03_r": "R_Ring2",
    "pinky_01_r": "R_Pinky",
    "pinky_02_r": "R_Pinky1",
    "pinky_03_r": "R_Pinky2",
}

STARFIELD_TO_UEFN: Dict[str, str] = {v: k for k, v in UEFN_TO_STARFIELD.items()}

# Primary child pairs used to align A-pose / bind-pose limb & finger directions automatically.
# Note: L_Foot / R_Foot use YAW-ONLY alignment (below) so flat bind soles never pitch toes off the ground!
LIMB_ALIGN_CHILDREN: Dict[str, Tuple[str, str]] = {
    "L_Thigh": ("thigh_l", "calf_l"),
    "L_Calf": ("calf_l", "foot_l"),
    "R_Thigh": ("thigh_r", "calf_r"),
    "R_Calf": ("calf_r", "foot_r"),
    "L_Biceps": ("upperarm_l", "lowerarm_l"),
    "L_Forearm": ("lowerarm_l", "hand_l"),
    "R_Biceps": ("upperarm_r", "lowerarm_r"),
    "R_Forearm": ("lowerarm_r", "hand_r"),
    # Fingers (proximal & middle phalanges align bind curl so Starfield's pre-curled bind hands
    # do not double-curl on top of UEFN's relaxed hand poses).
    "L_Thumb": ("thumb_01_l", "thumb_02_l"),
    "L_Thumb1": ("thumb_02_l", "thumb_03_l"),
    "L_Index": ("index_01_l", "index_02_l"),
    "L_Index1": ("index_02_l", "index_03_l"),
    "L_Middle": ("middle_01_l", "middle_02_l"),
    "L_Middle1": ("middle_02_l", "middle_03_l"),
    "L_Ring": ("ring_01_l", "ring_02_l"),
    "L_Ring1": ("ring_02_l", "ring_03_l"),
    "L_Pinky": ("pinky_01_l", "pinky_02_l"),
    "L_Pinky1": ("pinky_02_l", "pinky_03_l"),
    "R_Thumb": ("thumb_01_r", "thumb_02_r"),
    "R_Thumb1": ("thumb_02_r", "thumb_03_r"),
    "R_Index": ("index_01_r", "index_02_r"),
    "R_Index1": ("index_02_r", "index_03_r"),
    "R_Middle": ("middle_01_r", "middle_02_r"),
    "R_Middle1": ("middle_02_r", "middle_03_r"),
    "R_Ring": ("ring_01_r", "ring_02_r"),
    "R_Ring1": ("ring_02_r", "ring_03_r"),
    "R_Pinky": ("pinky_01_r", "pinky_02_r"),
    "R_Pinky1": ("pinky_02_r", "pinky_03_r"),
}

SF_ALIGN_CHILD: Dict[str, str] = {
    "L_Thigh": "L_Calf",
    "L_Calf": "L_Foot",
    "R_Thigh": "R_Calf",
    "R_Calf": "R_Foot",
    "L_Biceps": "L_Forearm",
    "L_Forearm": "L_Wrist",
    "R_Biceps": "R_Forearm",
    "R_Forearm": "R_Wrist",
    "L_Thumb": "L_Thumb1",
    "L_Thumb1": "L_Thumb2",
    "L_Index": "L_Index1",
    "L_Index1": "L_Index2",
    "L_Middle": "L_Middle1",
    "L_Middle1": "L_Middle2",
    "L_Ring": "L_Ring1",
    "L_Ring1": "L_Ring2",
    "L_Pinky": "L_Pinky1",
    "L_Pinky1": "L_Pinky2",
    "R_Thumb": "R_Thumb1",
    "R_Thumb1": "R_Thumb2",
    "R_Index": "R_Index1",
    "R_Index1": "R_Index2",
    "R_Middle": "R_Middle1",
    "R_Middle1": "R_Middle2",
    "R_Ring": "R_Ring1",
    "R_Ring1": "R_Ring2",
    "R_Pinky": "R_Pinky1",
    "R_Pinky1": "R_Pinky2",
}

# Leaf bones that inherit their parent's bind alignment quaternion so distal tips never kink back.
INHERIT_ALIGN_PARENT: Dict[str, str] = {
    "L_Toe": "L_Foot",
    "R_Toe": "R_Foot",
    "L_Thumb2": "L_Thumb1",
    "L_Index2": "L_Index1",
    "L_Middle2": "L_Middle1",
    "L_Ring2": "L_Ring1",
    "L_Pinky2": "L_Pinky1",
    "R_Thumb2": "R_Thumb1",
    "R_Index2": "R_Index1",
    "R_Middle2": "R_Middle1",
    "R_Ring2": "R_Ring1",
    "R_Pinky2": "R_Pinky1",
}

# Clavicle partial bind alignment (45% toward UEFN gently relaxes Starfield's upward shoulder shrug
# for natural clothing posture; runtime ArmClearanceController adds extra lift for spacesuits).
PARTIAL_ALIGN_CHILDREN: Dict[str, Tuple[str, str, str, float]] = {
    "L_Clavicle": ("clavicle_l", "upperarm_l", "L_Biceps", 0.45),
    "R_Clavicle": ("clavicle_r", "upperarm_r", "R_Biceps", 0.45),
}

# Subtle chest-space upper-arm abduction clearance for clothing/outfits: bridges UEFN Mannequin's
# slim proportions (35.6 cm shoulders / 15.5 cm hips) to Starfield's rig (30.7 cm shoulders /
# 23.1 cm hips) without jutting arms outward in regular outfits. Runtime ArmClearanceController
# smoothly adds extra clearance (+4.5 deg = +6.5 deg total) only when a spacesuit is visibly worn.
# Elbow, forearm, wrist, and finger local rotations remain verbatim (0.0 deg elbow varus).
ARM_CLEARANCE_BOOST_DEG: float = 2.0
ARM_CLEARANCE_TAPER_LO_DEG: float = 16.0
ARM_CLEARANCE_TAPER_HI_DEG: float = 44.0

# Yaw-only bind alignment around +Z for feet: matches forward foot pointing direction without
# pitching Starfield's flat bind sole upward to match UEFN's different ankle/ball pivot heights.
YAW_ONLY_ALIGN_CHILDREN: Dict[str, Tuple[str, str, str]] = {
    "L_Foot": ("foot_l", "ball_l", "L_Toe"),
    "R_Foot": ("foot_r", "ball_r", "R_Toe"),
}

# Full 3D palm-basis alignment for wrists (aligns both hand forward axis and palm normal).
HAND_BASIS_ALIGN: Dict[str, Tuple[str, str, str, str, str, str]] = {
    # sf_wrist: (ue_hand, ue_mid, ue_idx, ue_pinky, sf_mid, sf_idx, sf_pinky) -> store as 6-tuple below
    "L_Wrist": ("hand_l", "middle_01_l", "index_01_l", "pinky_01_l", "L_Middle", "L_Index"),
    "R_Wrist": ("hand_r", "middle_01_r", "index_01_r", "pinky_01_r", "R_Middle", "R_Index"),
}
HAND_BASIS_SF_PINKY: Dict[str, str] = {"L_Wrist": "L_Pinky", "R_Wrist": "R_Pinky"}

# Pure axial twist bones: driven purely around their parent Starfield limb axis (0.00 deg off-axis swing!)
# by interpolating UEFN's axial twist angles to Starfield's exact longitudinal bone positions.
AXIAL_TWIST_BONES = {
    "L_Wrist_Twist", "L_Wrist_Twist1", "L_Wrist_Twist2",
    "R_Wrist_Twist", "R_Wrist_Twist1", "R_Wrist_Twist2",
    "L_Biceps_Twist", "L_Biceps_Twist1",
    "R_Biceps_Twist", "R_Biceps_Twist1",
    "L_Thigh_Twist", "L_Thigh_Twist1",
    "R_Thigh_Twist", "R_Thigh_Twist1",
    "C_Neck_Twist",
}

TRAJ_OFFSETS_SEC: Tuple[float, float, float, float, float] = (-0.2, 0.2, 0.4, 0.6, 1.0)


# ---------------------------------------------------------------------------
# Vector helpers
# ---------------------------------------------------------------------------

def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_len(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def v_norm(v: Vec3) -> Vec3:
    l = v_len(v)
    return (v[0] / l, v[1] / l, v[2] / l) if l > 1e-9 else (0.0, 1.0, 0.0)


def v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def q_nlerp(a: Quat, b: Quat, t: float) -> Quat:
    dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    if dot < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
    return q_norm((
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
    ))


# Synthesized Starfield bones derived by blending two UEFN spine/torso sources:
# - C_Chest starts at z=123.1 cm (25.5 cm ribcage) matching UEFN spine_04 (121.2 cm), while UEFN
#   spine_05 is a short upper-trapezius wedge hunched -14 deg forward in Idle (cancelled by a +21 deg
#   neck_01 kink). Blending spine_04 -> spine_05 at 0.35 preserves upper-chest lean/twist without
#   imposing a hunched ribcage or an exaggerated S-kink on Starfield's 1.52x longer neck!
SYNTH_BLENDED_BONES = {
    "C_Waist": ("pelvis", "spine_01", 0.50),
    "C_Spine1": ("spine_02", "spine_03", 0.35),
    "C_Chest": ("spine_04", "spine_05", 0.35),
}


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def q_axis_angle(axis: Vec3, angle_rad: float) -> Quat:
    ax = v_norm(axis)
    h = angle_rad * 0.5
    s = math.sin(h)
    return q_norm((ax[0] * s, ax[1] * s, ax[2] * s, math.cos(h)))


def q_signed_twist(q: Quat, axis: Vec3) -> float:
    """Signed axial rotation angle (rad) of quaternion q around unit axis."""
    ax = v_norm(axis)
    proj = q[0] * ax[0] + q[1] * ax[1] + q[2] * ax[2]
    ang = 2.0 * math.atan2(proj, q[3])
    return _wrap_angle(ang)


def q_from_basis_align(sf_fwd: Vec3, sf_across: Vec3, ue_fwd: Vec3, ue_across: Vec3) -> Quat:
    """Quaternion rotating orthonormal frame (sf_fwd, sf_across) onto (ue_fwd, ue_across)."""
    def _ortho(f: Vec3, a: Vec3) -> Tuple[Vec3, Vec3, Vec3]:
        e0 = v_norm(f)
        proj = v_dot(a, e0)
        a_perp = (a[0] - proj * e0[0], a[1] - proj * e0[1], a[2] - proj * e0[2])
        e1 = v_norm(a_perp)
        e2 = v_cross(e0, e1)
        return e0, e1, e2

    s0, s1, s2 = _ortho(sf_fwd, sf_across)
    u0, u1, u2 = _ortho(ue_fwd, ue_across)
    # Rotation matrix M = U * S^T maps s_k -> u_k
    m = [[0.0, 0.0, 0.0] for _ in range(3)]
    for r in range(3):
        for c in range(3):
            m[r][c] = u0[r] * s0[c] + u1[r] * s1[c] + u2[r] * s2[c]
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return q_norm(((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s))
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return q_norm((0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s))
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return q_norm(((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s))
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return q_norm(((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s))


def _solve_two_bone_leg_ik(
    sf_parents: List[int],
    dst_lpos: List[Vec3],
    dst_lrot: List[Quat],
    dst_wrot: List[Quat],
    thigh_idx: int,
    calf_idx: int,
    foot_idx: int,
    target_ankle: Vec3,
) -> None:
    """Analytic 2-bone leg IK in actor space preserving the FK knee bend plane and foot world orientation."""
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

    # Extract knee bend pole vector from current FK pose (perpendicular to hip->ankle, toward knee).
    old_ha = v_sub(ankle_p, hip_p)
    old_ha_n = v_norm(old_ha) if v_len(old_ha) > 1e-5 else dir_ht
    proj_k = v_dot(v1, old_ha_n)
    pole = (v1[0] - proj_k * old_ha_n[0], v1[1] - proj_k * old_ha_n[1], v1[2] - proj_k * old_ha_n[2])
    if v_len(pole) < 1e-4:
        # Nearly straight leg: default pole points forward (+Y) perpendicular to target axis.
        pole = (0.0, 1.0, 0.0)
    # Rotate FK pole smoothly into the new hip->target frame so knee stays in exact UEFN bend plane.
    q_ha_shift = q_from_vectors(old_ha_n, dir_ht)
    pole_rot = q_rot(q_ha_shift, pole)
    proj_p = v_dot(pole_rot, dir_ht)
    pole_perp = (
        pole_rot[0] - proj_p * dir_ht[0],
        pole_rot[1] - proj_p * dir_ht[1],
        pole_rot[2] - proj_p * dir_ht[2],
    )
    if v_len(pole_perp) < 1e-5:
        pole_perp = (0.0, 1.0, 0.0)
    pole_u = v_norm(pole_perp)

    # Law of cosines for exact knee position in (dir_ht, pole_u) plane.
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

    # Compute swing rotation for thigh (and keep thigh roll aligned to the knee plane).
    old_t_dir = v_norm(v1)
    new_t_dir = v_norm(v_sub(new_knee_p, hip_p))
    q_t_swing = q_from_vectors(old_t_dir, new_t_dir)
    new_thigh_wrot = q_mul(q_t_swing, fk_thigh_wrot)

    # Compute calf world rotation from the rotated FK calf to the exact new calf direction.
    old_c_dir_after_thigh = q_rot(q_t_swing, v_norm(v2))
    new_c_dir = v_norm(v_sub(clamped_ankle, new_knee_p))
    q_c_swing = q_from_vectors(old_c_dir_after_thigh, new_c_dir)
    new_calf_wrot = q_mul(q_c_swing, q_mul(q_t_swing, fk_calf_wrot))

    thigh_par = sf_parents[thigh_idx]
    dst_wrot[thigh_idx] = new_thigh_wrot
    dst_lrot[thigh_idx] = q_mul(q_conj(dst_wrot[thigh_par]), new_thigh_wrot) if thigh_par >= 0 else new_thigh_wrot

    dst_wrot[calf_idx] = new_calf_wrot
    dst_lrot[calf_idx] = q_mul(q_conj(new_thigh_wrot), new_calf_wrot)

    # Preserve exact FK world foot orientation (flat sole / ankle roll / heading untouched!).
    dst_wrot[foot_idx] = fk_foot_wrot
    dst_lrot[foot_idx] = q_mul(q_conj(new_calf_wrot), fk_foot_wrot)


def q_from_vectors(u: Vec3, v: Vec3) -> Quat:
    u = v_norm(u)
    v = v_norm(v)
    d = max(-1.0, min(1.0, v_dot(u, v)))
    if d > 0.999999:
        return (0.0, 0.0, 0.0, 1.0)
    if d < -0.999999:
        axis = v_cross((1.0, 0.0, 0.0), u)
        if v_len(axis) < 1e-4:
            axis = v_cross((0.0, 1.0, 0.0), u)
        axis = v_norm(axis)
        return (axis[0], axis[1], axis[2], 0.0)
    c = v_cross(u, v)
    return q_norm((c[0], c[1], c[2], 1.0 + d))


def q_yaw_z(angle_rad: float) -> Quat:
    """Right-handed rotation around +Z: rotates +Y toward -X for positive angle,
    matching standard RH Z-up quaternions. Starfield heading = atan2(fwd.x, fwd.y)
    corresponds to Z-angle = -heading."""
    h = angle_rad * 0.5
    return (0.0, 0.0, math.sin(h), math.cos(h))


def extract_yaw_z(q: Quat) -> float:
    """Returns RH Z-rotation angle (rad) that maps +Y to the horizontal projection of q*(0,1,0)."""
    fwd = q_rot(q, (0.0, 1.0, 0.0))
    if math.hypot(fwd[0], fwd[1]) < 1e-6:
        return 0.0
    # Under q_yaw_z(theta), (0, 1, 0) -> (-sin(theta), cos(theta), 0)
    return math.atan2(-fwd[0], fwd[1])


# ---------------------------------------------------------------------------
# Starfield .rig loader
# ---------------------------------------------------------------------------

@dataclass
class SfBone:
    idx: int
    name: str
    parent: int
    bind_rot: Quat   # (x, y, z, w)
    bind_pos: Vec3   # meters, parent-local


@dataclass
class StarfieldRig:
    bones: List[SfBone]
    name_to_idx: Dict[str, int]
    world_bind_pos: List[Vec3]
    world_bind_rot: List[Quat]


def load_starfield_rig(rig_path: str | Path) -> StarfieldRig:
    b = Path(rig_path).read_bytes()
    bone_count = struct.unpack_from("<H", b, 56)[0]
    bones: List[SfBone] = []
    off = 80
    for idx in range(bone_count):
        lrw, lrx, lry, lrz = struct.unpack_from("<4f", b, off)
        px, py, pz = struct.unpack_from("<3f", b, off + 32)
        name_off = struct.unpack_from("<Q", b, off + 48)[0]
        parent = struct.unpack_from("<i", b, off + 56)[0]
        end = b.index(b"\x00", name_off)
        name = b[name_off:end].decode("ascii")
        bones.append(SfBone(idx=idx, name=name, parent=parent, bind_rot=q_norm((lrx, lry, lrz, lrw)), bind_pos=(px, py, pz)))
        off += 96

    wpos, wrot = compute_fk(
        [bn.parent for bn in bones],
        [bn.bind_pos for bn in bones],
        [bn.bind_rot for bn in bones],
    )
    return StarfieldRig(bones=bones, name_to_idx={bn.name: bn.idx for bn in bones}, world_bind_pos=wpos, world_bind_rot=wrot)


def compute_fk(parents: List[int], local_pos: List[Vec3], local_rot: List[Quat]) -> Tuple[List[Vec3], List[Quat]]:
    n = len(parents)
    wpos: List[Optional[Vec3]] = [None] * n
    wrot: List[Optional[Quat]] = [None] * n

    def resolve(i: int) -> None:
        if wpos[i] is not None:
            return
        p = parents[i]
        if p < 0:
            wpos[i] = local_pos[i]
            wrot[i] = local_rot[i]
        else:
            resolve(p)
            pr = wrot[p]
            pp = wpos[p]
            assert pr is not None and pp is not None
            wrot[i] = q_mul(pr, local_rot[i])
            wpos[i] = v_add(pp, q_rot(pr, local_pos[i]))

    for i in range(n):
        resolve(i)
    return wpos, wrot  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# Retargeting & Motion-Matching Feature Extraction
# ---------------------------------------------------------------------------

@dataclass
class MmdbFrame:
    l_foot_local: Vec3
    r_foot_local: Vec3
    l_foot_vel: Vec3
    r_foot_vel: Vec3
    hips_vel: Vec3
    traj_pos_xy: List[Tuple[float, float]]   # len 5: offsets (-0.2, +0.2, +0.4, +0.6, +1.0)s
    traj_dir_xy: List[Tuple[float, float]]   # len 5: unit actor-local forward XY
    root_speed_xy: float
    root_yaw_rate: float
    contact_l: float
    contact_r: float
    enable_warping: float = 0.0
    disable_additive_leans: float = 0.0


@dataclass
class RetargetedClip:
    name: str
    fps: float
    num_frames: int
    is_loop: bool
    # Per-frame Starfield local poses (indices match StarfieldRig.bones)
    sf_local_pos: List[List[Vec3]]
    sf_local_rot: List[List[Quat]]
    # Extracted root trajectory in world RH meters + RH Z-yaw rad
    root_pos_world: List[Vec3]
    root_yaw_world: List[float]
    # Motion-matching per-frame feature table
    features: List[MmdbFrame]
    # Diagnostic verification stats
    min_foot_z: float
    max_foot_z: float
    peak_root_speed: float
    entry_window: Optional[Tuple[int, int]] = None


def retarget_clip(
    clip: GaspClip,
    uefn_sk: UefnSkeleton,
    sf_rig: StarfieldRig,
    is_loop: bool = False,
    *,
    apply_gaze_leveling: bool = True,
    apply_arm_clearance: bool = True,
) -> RetargetedClip:
    # 1. Compute UEFN RH world bind pose & limb-length scale.
    ue_parents = [b.parent for b in uefn_sk.bones]
    ue_bind_wpos, ue_bind_wrot = compute_fk(
        ue_parents,
        [b.bind_pos_rh_m for b in uefn_sk.bones],
        [b.bind_rot_rh for b in uefn_sk.bones],
    )

    def ue_w(name: str) -> Vec3:
        return ue_bind_wpos[uefn_sk.name_to_idx[name]]

    def sf_w(name: str) -> Vec3:
        return sf_rig.world_bind_pos[sf_rig.name_to_idx[name]]

    ue_leg = v_len(v_sub(ue_w("calf_l"), ue_w("thigh_l"))) + v_len(v_sub(ue_w("foot_l"), ue_w("calf_l")))
    sf_leg = v_len(v_sub(sf_w("L_Calf"), sf_w("L_Thigh"))) + v_len(v_sub(sf_w("L_Foot"), sf_w("L_Calf")))
    leg_scale = sf_leg / max(ue_leg, 1e-4)
    ue_ankle_z = 0.5 * (ue_w("foot_l")[2] + ue_w("foot_r")[2])
    sf_ankle_z = 0.5 * (sf_w("L_Foot")[2] + sf_w("R_Foot")[2])
    # Vertical hip-socket drop from COM/pelvis so COM.z maps hip-socket height accurately
    # (Starfield's pelvis->thigh drop is 11.7 cm vs UEFN's 2.6 cm).
    ue_hip_drop = ue_w("pelvis")[2] - 0.5 * (ue_w("thigh_l")[2] + ue_w("thigh_r")[2])
    sf_hip_drop = sf_w("COM")[2] - 0.5 * (sf_w("L_Thigh")[2] + sf_w("R_Thigh")[2])
    # Stance-width blend (85% toward UEFN's narrow athletic stance matches UE 5.8 GASP's foot placement
    # within ~1 cm while retaining 15% of Starfield's wider pelvis clearance for spacesuit boots).
    ue_hip_half_x = 0.5 * abs(ue_w("thigh_r")[0] - ue_w("thigh_l")[0])
    sf_hip_half_x = 0.5 * abs(sf_w("R_Thigh")[0] - sf_w("L_Thigh")[0])
    stance_extra_half_x = max(0.0, sf_hip_half_x - ue_hip_half_x * leg_scale) * (1.0 - 0.85)

    # 2. Compute per-bone bind-pose alignment quaternion Q_{T->S}.
    align_q: Dict[str, Quat] = {}
    for sf_name, (ue_a, ue_b) in LIMB_ALIGN_CHILDREN.items():
        sf_child = SF_ALIGN_CHILD[sf_name]
        dir_src = v_sub(ue_w(ue_b), ue_w(ue_a))
        dir_dst = v_sub(sf_w(sf_child), sf_w(sf_name))
        align_q[sf_name] = q_from_vectors(dir_dst, dir_src)

    for sf_name, (ue_a, ue_b, sf_child, weight) in PARTIAL_ALIGN_CHILDREN.items():
        dir_src = v_sub(ue_w(ue_b), ue_w(ue_a))
        dir_dst = v_sub(sf_w(sf_child), sf_w(sf_name))
        q_full = q_from_vectors(dir_dst, dir_src)
        align_q[sf_name] = q_nlerp((0.0, 0.0, 0.0, 1.0), q_full, weight)

    for sf_name, (ue_a, ue_b, sf_child) in YAW_ONLY_ALIGN_CHILDREN.items():
        dir_src = v_sub(ue_w(ue_b), ue_w(ue_a))
        dir_dst = v_sub(sf_w(sf_child), sf_w(sf_name))
        yaw_src = math.atan2(dir_src[1], dir_src[0])
        yaw_dst = math.atan2(dir_dst[1], dir_dst[0])
        align_q[sf_name] = q_yaw_z(_wrap_angle(yaw_src - yaw_dst))

    for sf_wrist, (ue_h, ue_m, ue_i, ue_p, sf_m, sf_i) in HAND_BASIS_ALIGN.items():
        sf_p = HAND_BASIS_SF_PINKY[sf_wrist]
        align_q[sf_wrist] = q_from_basis_align(
            v_sub(sf_w(sf_m), sf_w(sf_wrist)),
            v_sub(sf_w(sf_i), sf_w(sf_p)),
            v_sub(ue_w(ue_m), ue_w(ue_h)),
            v_sub(ue_w(ue_i), ue_w(ue_p)),
        )

    for leaf_name, par_name in INHERIT_ALIGN_PARENT.items():
        if par_name in align_q:
            align_q[leaf_name] = align_q[par_name]

    # Precompute unit bone axes for pure axial twist extraction & application.
    def _ue_axis(child_name: str) -> Vec3:
        return v_norm(uefn_sk.bones[uefn_sk.name_to_idx[child_name]].bind_pos_rh_m)

    def _sf_axis(child_name: str) -> Vec3:
        return v_norm(sf_rig.bones[sf_rig.name_to_idx[child_name]].bind_pos)

    ue_axes = {
        "lowerarm_l": _ue_axis("hand_l"),
        "lowerarm_r": _ue_axis("hand_r"),
        "upperarm_l": _ue_axis("lowerarm_l"),
        "upperarm_r": _ue_axis("lowerarm_r"),
        "thigh_l": _ue_axis("calf_l"),
        "thigh_r": _ue_axis("calf_r"),
    }
    sf_axes = {
        "L_Forearm": _sf_axis("L_Wrist"),
        "R_Forearm": _sf_axis("R_Wrist"),
        "L_Biceps": _sf_axis("L_Forearm"),
        "R_Biceps": _sf_axis("R_Forearm"),
        "L_Thigh": _sf_axis("L_Calf"),
        "R_Thigh": _sf_axis("R_Calf"),
        "C_Neck": _sf_axis("C_Neck1"),
    }

    # 3. Retarget every frame.
    sf_count = len(sf_rig.bones)
    sf_parents = [b.parent for b in sf_rig.bones]
    com_idx = sf_rig.name_to_idx["COM"]
    hips_idx = sf_rig.name_to_idx["C_Hips"]
    l_thigh_idx = sf_rig.name_to_idx["L_Thigh"]
    l_calf_idx = sf_rig.name_to_idx["L_Calf"]
    l_foot_idx = sf_rig.name_to_idx["L_Foot"]
    r_thigh_idx = sf_rig.name_to_idx["R_Thigh"]
    r_calf_idx = sf_rig.name_to_idx["R_Calf"]
    r_foot_idx = sf_rig.name_to_idx["R_Foot"]
    ue_pelvis_idx = uefn_sk.name_to_idx["pelvis"]
    ue_lfoot_idx = uefn_sk.name_to_idx["foot_l"]
    ue_rfoot_idx = uefn_sk.name_to_idx["foot_r"]
    cl_curve_raw = clip.curves.get("contact_l")
    cr_curve_raw = clip.curves.get("contact_r")

    sf_local_pos: List[List[Vec3]] = []
    sf_local_rot: List[List[Quat]] = []
    root_pos_world: List[Vec3] = []
    root_yaw_world: List[float] = []

    prev_rot: Optional[List[Quat]] = None

    # Detect ramp/slope clips and Jump/Fall/Land clips whose authored root moves vertically.
    root_zs = [fr[0][2] for fr in clip.local_pos_rh_m] if clip.num_frames > 0 else [0.0]
    root_z_span = (max(root_zs) - min(root_zs)) if clip.num_frames > 1 else 0.0
    is_jump_clip = ("_Jump_" in clip.name)
    is_jump_land_clip = is_jump_clip and ("_Land_" in clip.name)
    is_jump_start_clip = is_jump_clip and ("_Start_" in clip.name)
    is_slope_clip = (not is_jump_clip) and (root_z_span > 0.35)
    strip_root_z = is_slope_clip or is_jump_clip

    # Normalize Jump Start/Land entry windows when the source UE5 asset omitted a leading
    # PoseSearchExcludeFromDatabase notify (e.g. M_Neutral_Jump_F_{Start,Land}_* where
    # PoseSearchBranchIn + PoseSearchBlockTransition left frames [0, contact/launch) unexcluded).
    effective_entry_window = clip.entry_window
    if is_jump_land_clip and clip.num_frames > 0:
        td_f_kin = next((i for i, z in enumerate(root_zs) if z <= 0.05), 0)
        if (
            effective_entry_window is None
            or (effective_entry_window[0] == 0 and td_f_kin > 0)
            or root_zs[min(effective_entry_window[0], clip.num_frames - 1)] > 0.50
        ):
            effective_entry_window = (td_f_kin, min(clip.num_frames, td_f_kin + 1))
    elif is_jump_start_clip and clip.num_frames > 0:
        if effective_entry_window is not None and effective_entry_window[0] == 0 and effective_entry_window[1] > 1:
            launch_f_norm = min(clip.num_frames - 1, effective_entry_window[1] - 1)
            effective_entry_window = (launch_f_norm, min(clip.num_frames, launch_f_norm + 1))

    # Per-frame airborne mask for Jump/Fall/Land clips so airborne frames never get floor-clamped
    # or fake Foot-Lock IK contact pins, while grounded Land recovery frames stay cleanly planted.
    frame_in_air: List[bool] = [False] * clip.num_frames
    jump_launch_f = 0
    if is_jump_clip and clip.num_frames > 0:
        if "Loop_Fall" in clip.name:
            frame_in_air = [True] * clip.num_frames
        elif is_jump_land_clip:
            td_f = effective_entry_window[0] if effective_entry_window is not None else next(
                (i for i, z in enumerate(root_zs) if z <= 0.05), 0
            )
            for f in range(clip.num_frames):
                frame_in_air[f] = (f < td_f) or (root_zs[f] > 0.05)
        else:
            launch_f = effective_entry_window[0] if effective_entry_window is not None else next(
                (i for i, z in enumerate(root_zs) if abs(z - root_zs[0]) > 0.03), 0
            )
            jump_launch_f = launch_f
            z0 = root_zs[0]
            for f in range(clip.num_frames):
                frame_in_air[f] = (f >= launch_f) or (abs(root_zs[f] - z0) > 0.03)

    # First pass: retarget poses, apply offline 2-bone leg IK, pure axial twist, and gaze leveling.
    raw_sf_wpos: List[List[Vec3]] = []
    for f in range(clip.num_frames):
        ue_wpos, ue_wrot = compute_fk(ue_parents, clip.local_pos_rh_m[f], clip.local_rot_rh[f])
        # Root world transform & yaw (stripped from skeleton pose, saved to trajectory scaled by leg_scale).
        r_pos = ue_wpos[0]
        r_yaw = extract_yaw_z(ue_wrot[0])
        root_pos_world.append((r_pos[0] * leg_scale, r_pos[1] * leg_scale, r_pos[2] * leg_scale))
        root_yaw_world.append(r_yaw)

        inv_root_yaw = q_yaw_z(-r_yaw)
        # Transform source world rotations into root-yaw-removed actor space.
        # Strip root Z as well as XY on ramp/slope and jump/fall/land clips so poses live in
        # Starfield's Havok capsule space (Havok owns vertical jump parabola & terrain height).
        r_origin = (r_pos[0], r_pos[1], r_pos[2] if strip_root_z else 0.0)
        ue_actor_wrot = [q_mul(inv_root_yaw, q) for q in ue_wrot]
        pelvis_rel = q_rot(inv_root_yaw, v_sub(ue_wpos[ue_pelvis_idx], r_origin))
        lfoot_rel = q_rot(inv_root_yaw, v_sub(ue_wpos[ue_lfoot_idx], r_origin))
        rfoot_rel = q_rot(inv_root_yaw, v_sub(ue_wpos[ue_rfoot_idx], r_origin))

        # UE 5.8 GASP Jump_F_Start_* clips animate rootZ on a synthetic +1.03m parabola that rises
        # higher than the mocap actor's real jump, causing (pelvisZ - rootZ) to sag -35..-40 cm at apex
        # and yo-yo +40 cm upward on descent. Level airborne pelvis Z gently toward the natural airborne
        # reference height (0.84 m, matching Jump_Loop_Fall & Starfield's capsule) while shifting pelvis
        # and both feet together so 100% of GASP's leg tuck & push-off angles stay unchanged!
        # Ramp across the 4 pre-launch frames BEFORE jump_launch_f so by entry frame ew[0] the ramp
        # is already 1.0 (zero -25cm takeoff dip, zero +14cm 4-frame upward bounce, zero underground feet).
        if is_jump_start_clip and (frame_in_air[f] or f >= max(0, jump_launch_f - 4)):
            ue_air_pelvis_ref = 0.84
            ramp_start = max(0, jump_launch_f - 4)
            ramp_span = max(1.0, float(jump_launch_f - ramp_start))
            ramp = 1.0 if frame_in_air[f] else min(1.0, max(0.0, (f - ramp_start) / ramp_span))
            desired_pz = ue_air_pelvis_ref + (pelvis_rel[2] - ue_air_pelvis_ref) * 0.18
            dz_corr = (desired_pz - pelvis_rel[2]) * ramp
            pelvis_rel = (pelvis_rel[0], pelvis_rel[1], pelvis_rel[2] + dz_corr)
            lfoot_rel = (lfoot_rel[0], lfoot_rel[1], lfoot_rel[2] + dz_corr)
            rfoot_rel = (rfoot_rel[0], rfoot_rel[1], rfoot_rel[2] + dz_corr)

        # Compute target world rotations in hierarchy order.
        dst_wrot: List[Quat] = [b.bind_rot for b in sf_rig.bones]
        dst_lrot: List[Quat] = [b.bind_rot for b in sf_rig.bones]
        dst_lpos: List[Vec3] = [b.bind_pos for b in sf_rig.bones]

        # Root stays identity; COM maps scaled hip-socket height + pelvis horizontal offset accurately.
        com_z = sf_ankle_z + (pelvis_rel[2] - ue_hip_drop - ue_ankle_z) * leg_scale + sf_hip_drop
        dst_lpos[com_idx] = (pelvis_rel[0] * leg_scale, pelvis_rel[1] * leg_scale, com_z)

        # Resolve target rotations top-down (Starfield rig is mostly parent-before-child; use memoized walk).
        resolved = [False] * sf_count

        def resolve_rot(i: int) -> None:
            if resolved[i]:
                return
            par = sf_parents[i]
            if par >= 0:
                resolve_rot(par)
            bn = sf_rig.bones[i]
            ue_name = STARFIELD_TO_UEFN.get(bn.name)
            if ue_name is not None and ue_name in uefn_sk.name_to_idx:
                ui = uefn_sk.name_to_idx[ue_name]
                delta_w = q_mul(ue_actor_wrot[ui], q_conj(ue_bind_wrot[ui]))
                qa = align_q.get(bn.name, (0.0, 0.0, 0.0, 1.0))
                target_w = q_mul(delta_w, q_mul(qa, sf_rig.world_bind_rot[i]))
                dst_wrot[i] = target_w
                dst_lrot[i] = q_mul(q_conj(dst_wrot[par]), target_w) if par >= 0 else target_w
            elif bn.name in SYNTH_BLENDED_BONES:
                ua, ub, frac = SYNTH_BLENDED_BONES[bn.name]
                ia = uefn_sk.name_to_idx[ua]
                ib = uefn_sk.name_to_idx[ub]
                da = q_mul(ue_actor_wrot[ia], q_conj(ue_bind_wrot[ia]))
                db = q_mul(ue_actor_wrot[ib], q_conj(ue_bind_wrot[ib]))
                delta_w = q_nlerp(da, db, frac)
                target_w = q_mul(delta_w, sf_rig.world_bind_rot[i])
                dst_wrot[i] = target_w
                dst_lrot[i] = q_mul(q_conj(dst_wrot[par]), target_w) if par >= 0 else target_w
            else:
                dst_lrot[i] = bn.bind_rot
                dst_wrot[i] = q_mul(dst_wrot[par], bn.bind_rot) if par >= 0 else bn.bind_rot
            resolved[i] = True

        for i in range(sf_count):
            resolve_rot(i)

        # Offline 2-bone analytic leg IK (UE5 IK Retargeter equivalent): bridges Starfield's +17% longer
        # thighs / -11.5% shorter calves / +49% wider hips so planted feet land cleanly at ground height
        # and running strides match GASP's athletic trajectory while keeping FK foot & knee orientations.
        l_tgt_z = sf_ankle_z + (lfoot_rel[2] - ue_ankle_z) * leg_scale
        r_tgt_z = sf_ankle_z + (rfoot_rel[2] - ue_ankle_z) * leg_scale
        if not is_slope_clip and not frame_in_air[f]:
            if cl_curve_raw is not None and f < len(cl_curve_raw) and cl_curve_raw[f] >= 0.85:
                l_tgt_z = max(sf_ankle_z, l_tgt_z)
            if cr_curve_raw is not None and f < len(cr_curve_raw) and cr_curve_raw[f] >= 0.85:
                r_tgt_z = max(sf_ankle_z, r_tgt_z)
        l_target = (lfoot_rel[0] * leg_scale - stance_extra_half_x, lfoot_rel[1] * leg_scale, l_tgt_z)
        r_target = (rfoot_rel[0] * leg_scale + stance_extra_half_x, rfoot_rel[1] * leg_scale, r_tgt_z)

        _solve_two_bone_leg_ik(sf_parents, dst_lpos, dst_lrot, dst_wrot, l_thigh_idx, l_calf_idx, l_foot_idx, l_target)
        _solve_two_bone_leg_ik(sf_parents, dst_lpos, dst_lrot, dst_wrot, r_thigh_idx, r_calf_idx, r_foot_idx, r_target)

        # Chest-space tapered shoulder abduction clearance (preserves 100% of Idle sway & elbow/wrist anatomy).
        chest_idx = sf_rig.name_to_idx.get("C_Chest")
        if apply_arm_clearance and chest_idx is not None and ARM_CLEARANCE_BOOST_DEG > 0.0:
            arm_wpos, _ = compute_fk(sf_parents, dst_lpos, dst_lrot)
            d_chest_arm = q_mul(dst_wrot[chest_idx], q_conj(sf_rig.world_bind_rot[chest_idx]))
            c_right = q_rot(d_chest_arm, (1.0, 0.0, 0.0))
            c_fwd = q_rot(d_chest_arm, (0.0, 1.0, 0.0))
            c_down = q_rot(d_chest_arm, (0.0, 0.0, -1.0))
            for side_s, sign in (("L", -1.0), ("R", +1.0)):
                bi = sf_rig.name_to_idx.get(f"{side_s}_Biceps")
                fi = sf_rig.name_to_idx.get(f"{side_s}_Forearm")
                wi = sf_rig.name_to_idx.get(f"{side_s}_Wrist")
                if bi is None or fi is None:
                    continue
                u = v_norm(v_sub(arm_wpos[fi], arm_wpos[bi]))
                u_out = sign * v_dot(u, c_right)
                u_dn = v_dot(u, c_down)
                dn_gate = _smoothstep(0.15, 0.60, u_dn)
                abd_deg = math.degrees(math.atan2(u_out, max(1e-4, u_dn)))
                taper = 1.0 - _smoothstep(ARM_CLEARANCE_TAPER_LO_DEG, ARM_CLEARANCE_TAPER_HI_DEG, abd_deg)
                boost_rad = math.radians(ARM_CLEARANCE_BOOST_DEG * taper * dn_gate)
                if boost_rad > 1e-6:
                    q_abd = q_axis_angle(c_fwd, -sign * boost_rad)
                    bpar = sf_parents[bi]
                    new_bi_w = q_mul(q_abd, dst_wrot[bi])
                    dst_wrot[bi] = new_bi_w
                    dst_lrot[bi] = q_mul(q_conj(dst_wrot[bpar]), new_bi_w) if bpar >= 0 else new_bi_w
                    # Keep forearm/wrist/finger local rotations untouched; refresh dst_wrot for twist pass.
                    dst_wrot[fi] = q_mul(new_bi_w, dst_lrot[fi])
                    if wi is not None:
                        dst_wrot[wi] = q_mul(dst_wrot[fi], dst_lrot[wi])

        # Pure axial twist distribution along Starfield parent limb axes (0.00 deg off-axis swing!).
        # Runs AFTER leg IK and arm clearance so twist bones follow adjusted thighs/arms cleanly.
        def _ue_twist_rad(ue_twist_name: str, ue_parent_key: str) -> float:
            ti = uefn_sk.name_to_idx.get(ue_twist_name)
            if ti is None:
                return 0.0
            qd = q_mul(clip.local_rot_rh[f][ti], q_conj(uefn_sk.bones[ti].bind_rot_rh))
            return q_signed_twist(qd, ue_axes[ue_parent_key])

        def _apply_sf_twist(sf_twist_name: str, sf_parent_key: str, angle_rad: float) -> None:
            ti = sf_rig.name_to_idx.get(sf_twist_name)
            if ti is None:
                return
            par = sf_parents[ti]
            q_tw = q_axis_angle(sf_axes[sf_parent_key], angle_rad)
            dst_lrot[ti] = q_mul(q_tw, sf_rig.bones[ti].bind_rot)
            dst_wrot[ti] = q_mul(dst_wrot[par], dst_lrot[ti]) if par >= 0 else dst_lrot[ti]

        for side_u, side_s in (("l", "L"), ("r", "R")):
            # Forearm: UEFN lowerarm_twist_02 is at 43% (mid), lowerarm_twist_01 is at 80% (wrist).
            # Starfield Wrist_Twist is at 15% (elbow), Twist1 at 54% (mid), Twist2 at 91% (wrist).
            tw_f_mid = _ue_twist_rad(f"lowerarm_twist_02_{side_u}", f"lowerarm_{side_u}")
            tw_f_wri = _ue_twist_rad(f"lowerarm_twist_01_{side_u}", f"lowerarm_{side_u}")
            _apply_sf_twist(f"{side_s}_Wrist_Twist",  f"{side_s}_Forearm", 0.35 * tw_f_mid)
            _apply_sf_twist(f"{side_s}_Wrist_Twist1", f"{side_s}_Forearm", 0.70 * tw_f_mid + 0.30 * tw_f_wri)
            _apply_sf_twist(f"{side_s}_Wrist_Twist2", f"{side_s}_Forearm", 1.10 * tw_f_wri)

            # Biceps: UEFN upperarm_twist_01 is at 0% (shoulder), upperarm_twist_02 is at 52% (mid).
            # Starfield Biceps_Twist is at 7% (shoulder), Biceps_Twist1 is at 64% (lower).
            tw_b_sho = _ue_twist_rad(f"upperarm_twist_01_{side_u}", f"upperarm_{side_u}")
            tw_b_mid = _ue_twist_rad(f"upperarm_twist_02_{side_u}", f"upperarm_{side_u}")
            _apply_sf_twist(f"{side_s}_Biceps_Twist",  f"{side_s}_Biceps", 0.87 * tw_b_sho + 0.13 * tw_b_mid)
            _apply_sf_twist(f"{side_s}_Biceps_Twist1", f"{side_s}_Biceps", 0.75 * tw_b_mid)

            # Thigh: UEFN thigh_twist_01 is at 55% (mid-thigh).
            # Starfield Thigh_Twist is at 6% (near hip), Thigh_Twist1 is at 46% (mid-thigh).
            tw_t_mid = _ue_twist_rad(f"thigh_twist_01_{side_u}", f"thigh_{side_u}")
            _apply_sf_twist(f"{side_s}_Thigh_Twist",  f"{side_s}_Thigh", 1.35 * tw_t_mid)
            _apply_sf_twist(f"{side_s}_Thigh_Twist1", f"{side_s}_Thigh", 0.95 * tw_t_mid)

        # Smooth Starfield's 1.52x longer neck (15.1 cm vs UEFN's 9.9 cm) evenly between C_Chest and C_Head
        # so UEFN's short-neck S-curve (neck_01 +21 deg back / neck_02 -10 deg forward) never kinks Starfield's
        # longer neck column, while preserving 100% of UEFN's exact C_Head world orientation!
        chest_idx = sf_rig.name_to_idx.get("C_Chest")
        neck_idx = sf_rig.name_to_idx.get("C_Neck")
        neck1_idx = sf_rig.name_to_idx.get("C_Neck1")
        head_idx = sf_rig.name_to_idx.get("C_Head")
        if chest_idx is not None and neck_idx is not None and neck1_idx is not None and head_idx is not None:
            d_chest = q_mul(dst_wrot[chest_idx], q_conj(sf_rig.world_bind_rot[chest_idx]))
            d_neck = q_mul(dst_wrot[neck_idx], q_conj(sf_rig.world_bind_rot[neck_idx]))
            d_neck1 = q_mul(dst_wrot[neck1_idx], q_conj(sf_rig.world_bind_rot[neck1_idx]))
            d_head = q_mul(dst_wrot[head_idx], q_conj(sf_rig.world_bind_rot[head_idx]))
            # Blend 60% toward monotonic chest->head geodesic, 40% toward authored UEFN neck nuance.
            smooth_neck = q_nlerp(d_neck, q_nlerp(d_chest, d_head, 0.35), 0.60)
            smooth_neck1 = q_nlerp(d_neck1, q_nlerp(d_chest, d_head, 0.70), 0.60)
            dst_wrot[neck_idx] = q_mul(smooth_neck, sf_rig.world_bind_rot[neck_idx])
            dst_lrot[neck_idx] = q_mul(q_conj(dst_wrot[chest_idx]), dst_wrot[neck_idx])
            dst_wrot[neck1_idx] = q_mul(smooth_neck1, sf_rig.world_bind_rot[neck1_idx])
            dst_lrot[neck1_idx] = q_mul(q_conj(dst_wrot[neck_idx]), dst_wrot[neck1_idx])
            # Re-solve C_Head local rotation so C_Head's world orientation stays 100% unchanged!
            dst_lrot[head_idx] = q_mul(q_conj(dst_wrot[neck1_idx]), dst_wrot[head_idx])

        # Gentle horizon gaze-leveling (emulates UE5 GASP AimOffset): when forward torso lean pitches
        # the head downward > 4 deg, counter-pitch C_Neck / C_Neck1 / C_Head smoothly upward toward
        # the horizon around the head's OWN horizontal right axis (zero sideways head roll on turns!).
        if apply_gaze_leveling and neck_idx is not None and neck1_idx is not None and head_idx is not None:
            head_fwd = q_rot(dst_wrot[head_idx], (0.0, 1.0, 0.0))
            horiz = math.hypot(head_fwd[0], head_fwd[1])
            if horiz > 1e-4:
                head_down_rad = math.atan2(-head_fwd[2], horiz)
                excess = head_down_rad - math.radians(4.0)
                if excess > 0.0:
                    lift = min(excess * 0.72, math.radians(32.0))
                    # Head's horizontal right axis: cross(head_fwd_horiz, +Z) -> +RH angle pitches up!
                    head_fwd_h = (head_fwd[0] / horiz, head_fwd[1] / horiz, 0.0)
                    head_right_h = v_cross(head_fwd_h, (0.0, 0.0, 1.0))
                    for bi, w_frac in ((neck_idx, 0.40), (neck1_idx, 0.30), (head_idx, 0.30)):
                        q_lift = q_axis_angle(head_right_h, lift * w_frac)
                        par = sf_parents[bi]
                        new_w = q_mul(q_lift, dst_wrot[bi])
                        dst_wrot[bi] = new_w
                        dst_lrot[bi] = q_mul(q_conj(dst_wrot[par]), new_w) if par >= 0 else new_w
                        if bi == neck_idx:
                            dst_wrot[neck1_idx] = q_mul(dst_wrot[neck_idx], dst_lrot[neck1_idx])
                            dst_wrot[head_idx] = q_mul(dst_wrot[neck1_idx], dst_lrot[head_idx])
                        elif bi == neck1_idx:
                            dst_wrot[head_idx] = q_mul(dst_wrot[neck1_idx], dst_lrot[head_idx])

            # C_Neck_Twist: distribute 35% of C_Neck1's axial yaw/twist cleanly along the neck axis.
            neck1_delta = q_mul(dst_lrot[neck1_idx], q_conj(sf_rig.bones[neck1_idx].bind_rot))
            neck_tw_rad = q_signed_twist(neck1_delta, sf_axes["C_Neck"])
            _apply_sf_twist("C_Neck_Twist", "C_Neck", 0.35 * neck_tw_rad)

        # Hemisphere continuity so GLTF linear/slerp never flips 360 degrees.
        if prev_rot is not None:
            for i in range(sf_count):
                q = dst_lrot[i]
                pq = prev_rot[i]
                if q[0] * pq[0] + q[1] * pq[1] + q[2] * pq[2] + q[3] * pq[3] < 0.0:
                    dst_lrot[i] = (-q[0], -q[1], -q[2], -q[3])
        prev_rot = dst_lrot

        sf_local_pos.append(dst_lpos)
        sf_local_rot.append(dst_lrot)
        fwpos, _ = compute_fk(sf_parents, dst_lpos, dst_lrot)
        raw_sf_wpos.append(fwpos)

    # 4. Clip-wide subtle ground-plane micro-alignment (flat grounded clips and Jump_Land recovery frames).
    if not is_slope_clip and (not is_jump_clip or is_jump_land_clip):
        contact_zs: List[float] = []
        grounded_frames = [f for f in range(clip.num_frames) if not frame_in_air[f]]
        for f in grounded_frames:
            if cl_curve_raw is not None and f < len(cl_curve_raw) and cl_curve_raw[f] >= 0.85:
                contact_zs.append(raw_sf_wpos[f][l_foot_idx][2])
            if cr_curve_raw is not None and f < len(cr_curve_raw) and cr_curve_raw[f] >= 0.85:
                contact_zs.append(raw_sf_wpos[f][r_foot_idx][2])
        if contact_zs:
            contact_zs.sort()
            ref_ankle_z = contact_zs[max(0, int(len(contact_zs) * 0.10))]
        elif grounded_frames:
            ref_ankle_z = min(min(raw_sf_wpos[f][l_foot_idx][2], raw_sf_wpos[f][r_foot_idx][2]) for f in grounded_frames)
        else:
            ref_ankle_z = sf_ankle_z
        z_shift = sf_ankle_z - ref_ankle_z
        # Only apply small ground-seat correction (keeps jump/crouch variance intact while seating floor).
        if abs(z_shift) < 0.12 and abs(z_shift) > 0.002:
            for f in range(clip.num_frames):
                cx, cy, cz = sf_local_pos[f][com_idx]
                sf_local_pos[f][com_idx] = (cx, cy, cz + z_shift)
                raw_sf_wpos[f], _ = compute_fk(sf_parents, sf_local_pos[f], sf_local_rot[f])

    # 5. Extract per-frame motion-matching features.
    dt = 1.0 / max(clip.fps, 1.0)
    curves_lower = {k.lower(): v for k, v in clip.curves.items()}
    cl_curve = curves_lower.get("contact_l")
    cr_curve = curves_lower.get("contact_r")
    ew_curve = curves_lower.get("enable_warping")
    dl_curve = curves_lower.get("disable_additiveleans")

    # Boundary root velocities (per frame) for non-looping clips so frames near start/end
    # extrapolate cleanly instead of clamping to a fake dead-stop!
    def _boundary_vel(i0: int, i1: int) -> Tuple[Vec3, float]:
        span = max(1, i1 - i0)
        p0, p1 = root_pos_world[i0], root_pos_world[i1]
        v = ((p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span, (p1[2] - p0[2]) / span)
        dy = _wrap_angle(root_yaw_world[i1] - root_yaw_world[i0]) / span
        return v, dy

    start_vel, start_yaw_vel = _boundary_vel(0, min(3, clip.num_frames - 1))
    end_vel, end_yaw_vel = _boundary_vel(max(0, clip.num_frames - 4), clip.num_frames - 1)

    def sample_root_at(frame_f: float) -> Tuple[Vec3, float]:
        n = clip.num_frames
        if n <= 1:
            return root_pos_world[0], root_yaw_world[0]
        if is_loop:
            span = float(n - 1)
            wraps = int(math.floor(frame_f / span))
            rem = frame_f - wraps * span
            i0 = max(0, min(n - 2, int(math.floor(rem))))
            a = rem - i0
            p0, p1 = root_pos_world[i0], root_pos_world[i0 + 1]
            y0, y1 = root_yaw_world[i0], root_yaw_world[i0 + 1]
            px = p0[0] + (p1[0] - p0[0]) * a
            py = p0[1] + (p1[1] - p0[1]) * a
            pz = p0[2] + (p1[2] - p0[2]) * a
            yaw = y0 + _wrap_angle(y1 - y0) * a
            if wraps == 0:
                return (px, py, pz), yaw

            # SE(2) rigid loop chaining so curved Arc loops wrap smoothly along the arc
            # instead of teleporting backward when dyaw_loop != 0.
            p_start = root_pos_world[0]
            p_end = root_pos_world[-1]
            y_start = root_yaw_world[0]
            y_end = root_yaw_world[-1]
            dyaw_loop = _wrap_angle(y_end - y_start)
            step_local = q_rot(q_yaw_z(-y_start), v_sub(p_end, p_start))

            base_p = p_start
            base_y = y_start
            if wraps > 0:
                for _ in range(wraps):
                    delta_w = q_rot(q_yaw_z(base_y), step_local)
                    base_p = v_add(base_p, delta_w)
                    base_y = base_y + dyaw_loop
            else:
                for _ in range(-wraps):
                    base_y = base_y - dyaw_loop
                    delta_w = q_rot(q_yaw_z(base_y), step_local)
                    base_p = v_sub(base_p, delta_w)

            rem_local = q_rot(q_yaw_z(-y_start), v_sub((px, py, pz), p_start))
            out_p = v_add(base_p, q_rot(q_yaw_z(base_y), rem_local))
            out_y = base_y + _wrap_angle(yaw - y_start)
            return out_p, out_y
        if frame_f < 0.0:
            p0 = root_pos_world[0]
            y0 = root_yaw_world[0]
            return (
                p0[0] + start_vel[0] * frame_f,
                p0[1] + start_vel[1] * frame_f,
                p0[2] + start_vel[2] * frame_f,
            ), y0 + start_yaw_vel * frame_f
        if frame_f > float(n - 1):
            extra = frame_f - float(n - 1)
            p1 = root_pos_world[-1]
            y1 = root_yaw_world[-1]
            return (
                p1[0] + end_vel[0] * extra,
                p1[1] + end_vel[1] * extra,
                p1[2] + end_vel[2] * extra,
            ), y1 + end_yaw_vel * extra
        i0 = min(n - 2, int(math.floor(frame_f)))
        a = frame_f - i0
        p0, p1 = root_pos_world[i0], root_pos_world[i0 + 1]
        y0, y1 = root_yaw_world[i0], root_yaw_world[i0 + 1]
        return (
            p0[0] + (p1[0] - p0[0]) * a,
            p0[1] + (p1[1] - p0[1]) * a,
            p0[2] + (p1[2] - p0[2]) * a,
        ), y0 + _wrap_angle(y1 - y0) * a

    features: List[MmdbFrame] = []
    min_foot_z = 1e9
    max_foot_z = -1e9
    peak_root_speed = 0.0

    for f in range(clip.num_frames):
        lf = raw_sf_wpos[f][l_foot_idx]
        rf = raw_sf_wpos[f][r_foot_idx]
        hp = raw_sf_wpos[f][hips_idx]
        min_foot_z = min(min_foot_z, lf[2], rf[2])
        max_foot_z = max(max_foot_z, lf[2], rf[2])

        f_prev = max(0, f - 1)
        f_next = min(clip.num_frames - 1, f + 1)
        span_dt = max((f_next - f_prev) * dt, 1e-4)

        lf_vel = tuple((raw_sf_wpos[f_next][l_foot_idx][k] - raw_sf_wpos[f_prev][l_foot_idx][k]) / span_dt for k in range(3))
        rf_vel = tuple((raw_sf_wpos[f_next][r_foot_idx][k] - raw_sf_wpos[f_prev][r_foot_idx][k]) / span_dt for k in range(3))
        hp_vel = tuple((raw_sf_wpos[f_next][hips_idx][k] - raw_sf_wpos[f_prev][hips_idx][k]) / span_dt for k in range(3))

        rp = root_pos_world[f]
        ry = root_yaw_world[f]
        inv_ry = q_yaw_z(-ry)

        # Root linear speed and yaw rate.
        dp = v_sub(root_pos_world[f_next], root_pos_world[f_prev])
        r_spd = math.hypot(dp[0], dp[1]) / span_dt
        r_yaw_rate = _wrap_angle(root_yaw_world[f_next] - root_yaw_world[f_prev]) / span_dt
        peak_root_speed = max(peak_root_speed, r_spd)

        # Actor-local trajectory samples at (-0.2, +0.2, +0.4, +0.6) seconds.
        traj_pos: List[Tuple[float, float]] = []
        traj_dir: List[Tuple[float, float]] = []
        for off_s in TRAJ_OFFSETS_SEC:
            sp, sy = sample_root_at(float(f) + off_s * clip.fps)
            rel = q_rot(inv_ry, v_sub(sp, rp))
            rel_yaw = _wrap_angle(sy - ry)
            fwd = q_rot(q_yaw_z(rel_yaw), (0.0, 1.0, 0.0))
            traj_pos.append((rel[0], rel[1]))
            traj_dir.append((fwd[0], fwd[1]))

        # Contact flags: force 0.0 while airborne on Jump/Fall/Land clips; otherwise use Epic's
        # authored contact_l/r curve when available, else kinematic fallback.
        if frame_in_air[f]:
            c_l = 0.0
            c_r = 0.0
        else:
            if cl_curve is not None and f < len(cl_curve):
                c_l = max(0.0, min(1.0, cl_curve[f]))
            else:
                c_l = 1.0 if lf[2] <= sf_ankle_z + 0.04 else 0.0
            if cr_curve is not None and f < len(cr_curve):
                c_r = max(0.0, min(1.0, cr_curve[f]))
            else:
                c_r = 1.0 if rf[2] <= sf_ankle_z + 0.04 else 0.0

        # UE 5.8 authored per-frame mask curves (missing curve evaluates to 0.0 in UE AnimInstance).
        ew_val = max(0.0, min(1.0, ew_curve[f])) if (ew_curve is not None and f < len(ew_curve)) else 0.0
        dl_val = max(0.0, min(1.0, dl_curve[f])) if (dl_curve is not None and f < len(dl_curve)) else 0.0

        features.append(MmdbFrame(
            l_foot_local=lf,
            r_foot_local=rf,
            l_foot_vel=lf_vel,  # type: ignore[arg-type]
            r_foot_vel=rf_vel,  # type: ignore[arg-type]
            hips_vel=hp_vel,    # type: ignore[arg-type]
            traj_pos_xy=traj_pos,
            traj_dir_xy=traj_dir,
            root_speed_xy=r_spd,
            root_yaw_rate=r_yaw_rate,
            contact_l=c_l,
            contact_r=c_r,
            enable_warping=ew_val,
            disable_additive_leans=dl_val,
        ))

    return RetargetedClip(
        name=clip.name,
        fps=clip.fps,
        num_frames=clip.num_frames,
        is_loop=is_loop,
        sf_local_pos=sf_local_pos,
        sf_local_rot=sf_local_rot,
        root_pos_world=root_pos_world,
        root_yaw_world=root_yaw_world,
        features=features,
        min_foot_z=min_foot_z,
        max_foot_z=max_foot_z,
        peak_root_speed=peak_root_speed,
        entry_window=effective_entry_window,
    )


def _wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


# ---------------------------------------------------------------------------
# Minimal glTF 2.0 binary (.glb) exporter (Starfield Z-up local transforms)
# ---------------------------------------------------------------------------

def _catmull_vec3_mid(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3) -> Vec3:
    """Exact Catmull-Rom cubic spline midpoint at u=0.5 between p1 and p2."""
    return (
        (-p0[0] + 9.0 * p1[0] + 9.0 * p2[0] - p3[0]) * 0.0625,
        (-p0[1] + 9.0 * p1[1] + 9.0 * p2[1] - p3[1]) * 0.0625,
        (-p0[2] + 9.0 * p1[2] + 9.0 * p2[2] - p3[2]) * 0.0625,
    )


def _align_hemi(q: Quat, ref: Quat) -> Quat:
    if q[0] * ref[0] + q[1] * ref[1] + q[2] * ref[2] + q[3] * ref[3] < 0.0:
        return (-q[0], -q[1], -q[2], -q[3])
    return q


def _catmull_quat_mid(q0: Quat, q1: Quat, q2: Quat, q3: Quat) -> Quat:
    """C1-smooth spherical cubic midpoint on S^3 at u=0.5 between q1 and q2."""
    a0 = _align_hemi(q0, q1)
    a2 = _align_hemi(q2, q1)
    a3 = _align_hemi(q3, a2)
    return q_norm((
        (-a0[0] + 9.0 * q1[0] + 9.0 * a2[0] - a3[0]) * 0.0625,
        (-a0[1] + 9.0 * q1[1] + 9.0 * a2[1] - a3[1]) * 0.0625,
        (-a0[2] + 9.0 * q1[2] + 9.0 * a2[2] - a3[2]) * 0.0625,
        (-a0[3] + 9.0 * q1[3] + 9.0 * a2[3] - a3[3]) * 0.0625,
    ))


def write_glb(retargeted: RetargetedClip, sf_rig: StarfieldRig, out_path: str | Path) -> None:
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    n_bones = len(sf_rig.bones)
    n_frames = retargeted.num_frames
    # Upsample 30 fps source clips to 60 fps via C1 Catmull-Rom cubic midpoints so high-refresh
    # playback (60-144 Hz) has zero 30 Hz piecewise-linear velocity corners while preserving
    # exact clip duration & frame-to-time sync with the 30 fps .mmdb feature table.
    upsample_2x = (n_frames >= 4 and retargeted.fps <= 35.0)
    out_frames = (2 * n_frames - 1) if upsample_2x else n_frames
    out_fps = (retargeted.fps * 2.0) if upsample_2x else retargeted.fps

    def _idx(i: int) -> int:
        if retargeted.is_loop and n_frames > 1:
            return i % (n_frames - 1)
        return max(0, min(n_frames - 1, i))

    children_map: List[List[int]] = [[] for _ in range(n_bones)]
    roots: List[int] = []
    for bn in sf_rig.bones:
        if bn.parent < 0:
            roots.append(bn.idx)
        else:
            children_map[bn.parent].append(bn.idx)

    nodes = []
    for bn in sf_rig.bones:
        node = {
            "name": bn.name,
            "translation": [float(bn.bind_pos[0]), float(bn.bind_pos[1]), float(bn.bind_pos[2])],
            "rotation": [float(bn.bind_rot[0]), float(bn.bind_rot[1]), float(bn.bind_rot[2]), float(bn.bind_rot[3])],
            "scale": [1.0, 1.0, 1.0],
        }
        if children_map[bn.idx]:
            node["children"] = children_map[bn.idx]
        nodes.append(node)

    bin_chunks = bytearray()
    buffer_views = []
    accessors = []

    def add_accessor(raw: bytes, comp_type: int, acc_type: str, count: int,
                     mins: Optional[List[float]] = None, maxs: Optional[List[float]] = None) -> int:
        while len(bin_chunks) % 4 != 0:
            bin_chunks.append(0)
        bv_idx = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": len(bin_chunks), "byteLength": len(raw)})
        bin_chunks.extend(raw)
        acc = {
            "bufferView": bv_idx,
            "componentType": comp_type,
            "count": count,
            "type": acc_type,
        }
        if mins is not None:
            acc["min"] = mins
        if maxs is not None:
            acc["max"] = maxs
        acc_idx = len(accessors)
        accessors.append(acc)
        return acc_idx

    # Shared timestamps accessor (60 Hz cubic when upsampled, exact same total duration).
    times = [float(f) / out_fps for f in range(out_frames)]
    time_bytes = struct.pack(f"<{out_frames}f", *times)
    time_acc = add_accessor(time_bytes, 5126, "SCALAR", out_frames, [times[0]], [times[-1]])

    samplers = []
    channels = []

    com_idx = sf_rig.name_to_idx["COM"]
    # COM translation track (60 Hz Catmull-Rom cubic)
    com_raw = bytearray()
    for f in range(n_frames):
        p1 = retargeted.sf_local_pos[f][com_idx]
        com_raw.extend(struct.pack("<3f", p1[0], p1[1], p1[2]))
        if upsample_2x and f + 1 < n_frames:
            p0 = retargeted.sf_local_pos[_idx(f - 1)][com_idx]
            p2 = retargeted.sf_local_pos[_idx(f + 1)][com_idx]
            p3 = retargeted.sf_local_pos[_idx(f + 2)][com_idx]
            pm = _catmull_vec3_mid(p0, p1, p2, p3)
            com_raw.extend(struct.pack("<3f", pm[0], pm[1], pm[2]))
    com_acc = add_accessor(bytes(com_raw), 5126, "VEC3", out_frames)
    samplers.append({"input": time_acc, "interpolation": "LINEAR", "output": com_acc})
    channels.append({"sampler": len(samplers) - 1, "target": {"node": com_idx, "path": "translation"}})

    # Rotation tracks for all mapped, synthesized, and pure-axial-twist bones (60 Hz spherical cubic).
    animated_indices = [
        bn.idx for bn in sf_rig.bones
        if bn.name in STARFIELD_TO_UEFN or bn.name in SYNTH_BLENDED_BONES or bn.name in AXIAL_TWIST_BONES
    ]
    for b_idx in animated_indices:
        rot_raw = bytearray()
        prev_q: Optional[Quat] = None
        for f in range(n_frames):
            q1 = retargeted.sf_local_rot[f][b_idx]
            if prev_q is not None:
                q1 = _align_hemi(q1, prev_q)
            rot_raw.extend(struct.pack("<4f", q1[0], q1[1], q1[2], q1[3]))
            prev_q = q1
            if upsample_2x and f + 1 < n_frames:
                q0 = retargeted.sf_local_rot[_idx(f - 1)][b_idx]
                q2 = retargeted.sf_local_rot[_idx(f + 1)][b_idx]
                q3 = retargeted.sf_local_rot[_idx(f + 2)][b_idx]
                qm = _align_hemi(_catmull_quat_mid(q0, q1, q2, q3), prev_q)
                rot_raw.extend(struct.pack("<4f", qm[0], qm[1], qm[2], qm[3]))
                prev_q = qm
        rot_acc = add_accessor(bytes(rot_raw), 5126, "VEC4", out_frames)
        samplers.append({"input": time_acc, "interpolation": "LINEAR", "output": rot_acc})
        channels.append({"sampler": len(samplers) - 1, "target": {"node": b_idx, "path": "rotation"}})

    while len(bin_chunks) % 4 != 0:
        bin_chunks.append(0)

    gltf = {
        "asset": {"version": "2.0", "generator": "OSF Locomotion retarget_gasp"},
        "scene": 0,
        "scenes": [{"name": retargeted.name, "nodes": roots}],
        "nodes": nodes,
        "buffers": [{"byteLength": len(bin_chunks)}],
        "bufferViews": buffer_views,
        "accessors": accessors,
        "animations": [{"name": retargeted.name, "channels": channels, "samplers": samplers}],
    }

    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4 != 0:
        json_bytes += b" "

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunks)
    with out_path.open("wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, total_len))
        f.write(struct.pack("<I4s", len(json_bytes), b"JSON"))
        f.write(json_bytes)
        f.write(struct.pack("<I4s", len(bin_chunks), b"BIN\x00"))
        f.write(bin_chunks)


# ---------------------------------------------------------------------------
# Binary .mmdb v3 writer (direct zero-parse runtime load for OSF Locomotion C++)
# ---------------------------------------------------------------------------
# Layout:
#   Header (24 bytes):
#     char[4] magic = "MMDB"
#     u32 version = 3
#     u32 clipCount
#     u32 totalFrameCount
#     u32 frameStrideBytes = 164 (41 float32s)
#     u32 reserved = 0
#   ClipEntry[clipCount] (each 144 bytes):
#     char[64] name (NUL-terminated)
#     char[64] glbRelPath (NUL-terminated)
#     f32      fps
#     u32      frameCount
#     u32      startFrameIndex
#     u32      flags:
#                bit 0      = isLoop
#                bit 1      = hasBakedEntryWindow (UE 5.8 ExcludeFromDatabase + BlockTransition)
#                bits 8..19 = entryStartFrame (0..4095)
#                bits 20..31= entryEndFrame   (0..4095)
#   Frame[totalFrameCount] (each 41 float32s = 164 bytes):
#     lFootLocal[3], rFootLocal[3], lFootVel[3], rFootVel[3], hipsVel[3],
#     trajPos[5][2], trajDir[5][2],
#     rootSpeedXY, rootYawRate, contactL, contactR,
#     enableWarping, disableAdditiveLeans

MMDB_MAGIC = b"MMDB"
MMDB_VERSION = 3
MMDB_FRAME_FLOATS = 41
MMDB_FRAME_STRIDE = MMDB_FRAME_FLOATS * 4


def _fixed_ascii(text: str, size: int) -> bytes:
    raw = text.encode("ascii", "replace")[: size - 1]
    return raw + b"\x00" * (size - len(raw))


def write_mmdb(clips: List[Tuple[RetargetedClip, str]], out_mmdb: str | Path, out_json: Optional[str | Path] = None) -> None:
    out_mmdb = Path(out_mmdb)
    out_mmdb.parent.mkdir(parents=True, exist_ok=True)

    total_frames = sum(c.num_frames for c, _ in clips)
    clip_entries = bytearray()
    frame_blob = bytearray()
    summary_clips = []

    cursor = 0
    for clip, glb_rel in clips:
        flags = 1 if clip.is_loop else 0
        if clip.entry_window is not None:
            es = max(0, min(4095, int(clip.entry_window[0])))
            ee = max(es + 1, min(4095, int(clip.entry_window[1])))
            flags |= 0x02 | (es << 8) | (ee << 20)
        clip_entries.extend(_fixed_ascii(clip.name, 64))
        clip_entries.extend(_fixed_ascii(glb_rel, 64))
        clip_entries.extend(struct.pack("<fIII", clip.fps, clip.num_frames, cursor, flags))

        for fr in clip.features:
            vals = [
                *fr.l_foot_local,
                *fr.r_foot_local,
                *fr.l_foot_vel,
                *fr.r_foot_vel,
                *fr.hips_vel,
                fr.traj_pos_xy[0][0], fr.traj_pos_xy[0][1],
                fr.traj_pos_xy[1][0], fr.traj_pos_xy[1][1],
                fr.traj_pos_xy[2][0], fr.traj_pos_xy[2][1],
                fr.traj_pos_xy[3][0], fr.traj_pos_xy[3][1],
                fr.traj_pos_xy[4][0], fr.traj_pos_xy[4][1],
                fr.traj_dir_xy[0][0], fr.traj_dir_xy[0][1],
                fr.traj_dir_xy[1][0], fr.traj_dir_xy[1][1],
                fr.traj_dir_xy[2][0], fr.traj_dir_xy[2][1],
                fr.traj_dir_xy[3][0], fr.traj_dir_xy[3][1],
                fr.traj_dir_xy[4][0], fr.traj_dir_xy[4][1],
                fr.root_speed_xy,
                fr.root_yaw_rate,
                fr.contact_l,
                fr.contact_r,
                fr.enable_warping,
                fr.disable_additive_leans,
            ]
            assert len(vals) == MMDB_FRAME_FLOATS
            frame_blob.extend(struct.pack(f"<{MMDB_FRAME_FLOATS}f", *vals))

        entry_summary = {
            "name": clip.name,
            "glb": glb_rel,
            "fps": clip.fps,
            "frames": clip.num_frames,
            "durationSec": round((clip.num_frames - 1) / clip.fps, 3),
            "startFrame": cursor,
            "isLoop": clip.is_loop,
            "peakRootSpeedMps": round(clip.peak_root_speed, 3),
            "minFootZ": round(clip.min_foot_z, 4),
            "maxFootZ": round(clip.max_foot_z, 4),
        }
        if clip.entry_window is not None:
            entry_summary["entryWindow"] = [int(clip.entry_window[0]), int(clip.entry_window[1])]
        summary_clips.append(entry_summary)
        cursor += clip.num_frames

    header = struct.pack("<4sIIIII", MMDB_MAGIC, MMDB_VERSION, len(clips), total_frames, MMDB_FRAME_STRIDE, 0)
    with out_mmdb.open("wb") as f:
        f.write(header)
        f.write(clip_entries)
        f.write(frame_blob)

    if out_json is not None:
        Path(out_json).write_text(json.dumps({
            "schema": MMDB_VERSION,
            "trajOffsetsSec": list(TRAJ_OFFSETS_SEC),
            "frameStrideBytes": MMDB_FRAME_STRIDE,
            "totalFrames": total_frames,
            "clips": summary_clips,
        }, indent=2), encoding="utf-8")


# ---------------------------------------------------------------------------
# UE 5.8 AAT_RotationOffsetMeshSpace Additive Lean Pose Table (.mmlp v1)
# ---------------------------------------------------------------------------

MMLP_MAGIC = b"MMLP"
MMLP_VERSION = 1

# Topological parent-first upper-body bone table rooted directly under COM.
# Lower-body bones (COM, C_Hips, L/R legs & feet) are intentionally omitted so
# Foot-Lock IK, Terrain IK, and OrientationWarping stay 100% undisturbed.
# Each entry: (starfield_bone_name, parent_entry_index_or_-1_for_COM).
LEAN_BONE_SPEC: Tuple[Tuple[str, int], ...] = (
    ("C_Waist", -1),
    ("C_Spine", -1),
    ("C_Spine1", 1),
    ("C_Spine2", 2),
    ("C_Chest", 3),
    ("C_Neck", 4),
    ("C_Neck1", 5),
    ("C_Head", 6),
    ("L_Clavicle", 4),
    ("L_Biceps", 8),
    ("L_Forearm", 9),
    ("L_Wrist", 10),
    ("R_Clavicle", 4),
    ("R_Biceps", 12),
    ("R_Forearm", 13),
    ("R_Wrist", 14),
)

LEAN_POSE_SLOTS: Tuple[str, ...] = (
    "Walk_L", "Walk_R", "Walk_F", "Walk_B",
    "Run_L", "Run_R", "Run_F", "Run_B",
)


def _fk_world_rotations(local_rots: List[Quat], sf_rig: StarfieldRig) -> List[Quat]:
    wr: List[Quat] = [(0.0, 0.0, 0.0, 1.0)] * len(sf_rig.bones)
    for i, b in enumerate(sf_rig.bones):
        wr[i] = local_rots[i] if b.parent < 0 else q_mul(wr[b.parent], local_rots[i])
    return wr


def compute_mesh_space_lean_deltas(
    pose_clip: RetargetedClip,
    base_clip: RetargetedClip,
    sf_rig: StarfieldRig,
) -> List[Quat]:
    """Computes UE 5.8 AAT_RotationOffsetMeshSpace additive deltas (pose * inv(base))
    in Starfield RH actor space for every bone in LEAN_BONE_SPEC, canonicalized with w >= 0."""
    pose_wr = _fk_world_rotations(pose_clip.sf_local_rot[0], sf_rig)
    base_wr = _fk_world_rotations(base_clip.sf_local_rot[0], sf_rig)
    deltas: List[Quat] = []
    for bone_name, _parent_entry in LEAN_BONE_SPEC:
        bi = sf_rig.name_to_idx[bone_name]
        dq = q_norm(q_mul(pose_wr[bi], q_conj(base_wr[bi])))
        if dq[3] < 0.0:
            dq = (-dq[0], -dq[1], -dq[2], -dq[3])
        deltas.append(dq)
    return deltas


def apply_mesh_space_upper_body_deltas(
    clip: RetargetedClip,
    deltas: List[Quat],
    sf_rig: StarfieldRig,
) -> None:
    """Applies mesh-space upper-body style deltas (LEAN_BONE_SPEC) in-place across all frames of clip.

    Used to adapt M_Neutral_avoid_idle_move_0_6m_* upper-body idle carriage cleanly onto
    M_Relaxed_Stand_Idle_Loop for holstered micro-steps while keeping COM, C_Hips, legs, feet,
    contacts, and root trajectory 100% untouched.
    """
    if len(deltas) != len(LEAN_BONE_SPEC):
        raise ValueError(f"Expected {len(LEAN_BONE_SPEC)} upper-body deltas, got {len(deltas)}")
    bone_indices = [sf_rig.name_to_idx[name] for name, _pe in LEAN_BONE_SPEC]
    for f in range(clip.num_frames):
        old_wr = _fk_world_rotations(clip.sf_local_rot[f], sf_rig)
        new_wr = list(old_wr)
        for bi, dq in zip(bone_indices, deltas):
            pi = sf_rig.bones[bi].parent
            nw = q_norm(q_mul(dq, old_wr[bi]))
            new_wr[bi] = nw
            lr = nw if pi < 0 else q_norm(q_mul(q_conj(new_wr[pi]), nw))
            if f > 0:
                prev = clip.sf_local_rot[f - 1][bi]
                if prev[0] * lr[0] + prev[1] * lr[1] + prev[2] * lr[2] + prev[3] * lr[3] < 0.0:
                    lr = (-lr[0], -lr[1], -lr[2], -lr[3])
            clip.sf_local_rot[f][bi] = lr


def write_lean_poses_mmlp(
    pose_deltas: Dict[str, List[Quat]],
    out_mmlp: Path,
) -> None:
    """Writes MMLP v1 binary additive lean pose library (8 poses x 16 upper-body bones)."""
    out_mmlp = Path(out_mmlp)
    out_mmlp.parent.mkdir(parents=True, exist_ok=True)
    pose_count = len(LEAN_POSE_SLOTS)
    bone_count = len(LEAN_BONE_SPEC)
    for slot in LEAN_POSE_SLOTS:
        if slot not in pose_deltas or len(pose_deltas[slot]) != bone_count:
            raise ValueError(f"MMLP missing or invalid pose slot '{slot}'")

    buf = bytearray()
    buf.extend(struct.pack("<4sIII", MMLP_MAGIC, MMLP_VERSION, pose_count, bone_count))
    for bone_name, parent_entry in LEAN_BONE_SPEC:
        buf.extend(_fixed_ascii(bone_name, 32))
        buf.extend(struct.pack("<i", parent_entry))
    for slot in LEAN_POSE_SLOTS:
        for dq in pose_deltas[slot]:
            buf.extend(struct.pack("<4f", dq[0], dq[1], dq[2], dq[3]))
    out_mmlp.write_bytes(buf)


# ---------------------------------------------------------------------------
# UE 5.8 AAT_RotationOffsetMeshSpace 2D AimOffset Grid (.mmao v1)
# ---------------------------------------------------------------------------

MMAO_MAGIC = b"MMAO"
MMAO_VERSION = 1

AIM_OFFSET_STANCES: Tuple[str, ...] = ("Stand", "Crouch")
AIM_OFFSET_YAW_DEGS: Tuple[float, ...] = (-135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0)
AIM_OFFSET_PITCH_DEGS: Tuple[float, ...] = (-90.0, 0.0, 90.0)


def aim_offset_pose_filename(stance: str, yaw_deg: float, pitch_deg: float) -> str:
    def _fmt(v: float) -> str:
        iv = int(round(v))
        if iv == 0:
            return "0"
        return f"+{iv}" if iv > 0 else f"{iv}"
    return f"M_Neutral_AO_{stance}_X{_fmt(yaw_deg)}_Y{_fmt(pitch_deg)}.uasset"


def write_aim_offset_mmao(
    grid_deltas: Dict[Tuple[str, float, float], List[Quat]],
    out_mmao: Path,
) -> None:
    """Writes MMAO v1 binary 2D AimOffset grid (2 stances x 3 pitches x 7 yaws x 16 upper-body bones)."""
    out_mmao = Path(out_mmao)
    out_mmao.parent.mkdir(parents=True, exist_ok=True)
    stance_count = len(AIM_OFFSET_STANCES)
    yaw_count = len(AIM_OFFSET_YAW_DEGS)
    pitch_count = len(AIM_OFFSET_PITCH_DEGS)
    bone_count = len(LEAN_BONE_SPEC)

    buf = bytearray()
    buf.extend(
        struct.pack(
            "<4sIIIII",
            MMAO_MAGIC,
            MMAO_VERSION,
            stance_count,
            yaw_count,
            pitch_count,
            bone_count,
        )
    )
    buf.extend(struct.pack(f"<{yaw_count}f", *AIM_OFFSET_YAW_DEGS))
    buf.extend(struct.pack(f"<{pitch_count}f", *AIM_OFFSET_PITCH_DEGS))
    for bone_name, parent_entry in LEAN_BONE_SPEC:
        buf.extend(_fixed_ascii(bone_name, 32))
        buf.extend(struct.pack("<i", parent_entry))

    for stance in AIM_OFFSET_STANCES:
        for pitch_deg in AIM_OFFSET_PITCH_DEGS:
            for yaw_deg in AIM_OFFSET_YAW_DEGS:
                key = (stance, yaw_deg, pitch_deg)
                if key not in grid_deltas or len(grid_deltas[key]) != bone_count:
                    raise ValueError(f"MMAO missing or invalid grid cell {key}")
                for dq in grid_deltas[key]:
                    buf.extend(struct.pack("<4f", dq[0], dq[1], dq[2], dq[3]))
    out_mmao.write_bytes(buf)
