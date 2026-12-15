"""Bake MMDB features from sampled motion, independent of asset format and skeleton."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from motion_math import Vec3, q_rot, q_yaw_z, v_add, v_sub, wrap_angle

TRAJ_OFFSETS_SEC: Tuple[float, float, float, float, float] = (-0.2, 0.2, 0.4, 0.6, 1.0)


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
class MotionFeatures:
    frames: List[MmdbFrame]
    min_foot_z: float
    max_foot_z: float
    peak_root_speed: float


def extract_motion_features(
    *,
    fps: float,
    is_loop: bool,
    root_pos_world: Sequence[Vec3],
    root_yaw_world: Sequence[float],
    left_foot: Sequence[Vec3],
    right_foot: Sequence[Vec3],
    hips: Sequence[Vec3],
    ankle_z: float,
    frame_in_air: Optional[Sequence[bool]] = None,
    contact_l: Optional[Sequence[float]] = None,
    contact_r: Optional[Sequence[float]] = None,
    enable_warping: Optional[Sequence[float]] = None,
    disable_additive_leans: Optional[Sequence[float]] = None,
) -> MotionFeatures:
    """Use metres and radians, Z up and +Y forward. Feet and hips are actor-local.

    Root tracks retain world travel and yaw. Loops include the end sample.
    Curves may be shorter than the pose tracks. Missing values use the same
    defaults as absent curves.
    """
    num_frames = len(root_pos_world)
    tracks = (root_yaw_world, left_foot, right_foot, hips)
    if not num_frames or any(len(track) != num_frames for track in tracks):
        raise ValueError("root, yaw, foot and hip tracks must have equal nonzero lengths")
    if frame_in_air is not None and len(frame_in_air) != num_frames:
        raise ValueError("airborne flags must match the frame count")
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("expected positive finite fps")
    dt = 1.0 / max(fps, 1.0)

    # Boundary root velocities (per frame) for non-looping clips so frames near start/end
    # extrapolate cleanly instead of clamping to a fake dead-stop!
    def _boundary_vel(i0: int, i1: int) -> Tuple[Vec3, float]:
        span = max(1, i1 - i0)
        p0, p1 = root_pos_world[i0], root_pos_world[i1]
        v = ((p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span, (p1[2] - p0[2]) / span)
        dy = wrap_angle(root_yaw_world[i1] - root_yaw_world[i0]) / span
        return v, dy

    start_vel, start_yaw_vel = _boundary_vel(0, min(3, num_frames - 1))
    end_vel, end_yaw_vel = _boundary_vel(max(0, num_frames - 4), num_frames - 1)

    def sample_root_at(frame_f: float) -> Tuple[Vec3, float]:
        n = num_frames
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
            yaw = y0 + wrap_angle(y1 - y0) * a
            if wraps == 0:
                return (px, py, pz), yaw

            # SE(2) rigid loop chaining so curved Arc loops wrap smoothly along the arc
            # instead of teleporting backward when dyaw_loop != 0.
            p_start = root_pos_world[0]
            p_end = root_pos_world[-1]
            y_start = root_yaw_world[0]
            y_end = root_yaw_world[-1]
            dyaw_loop = wrap_angle(y_end - y_start)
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
            out_y = base_y + wrap_angle(yaw - y_start)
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
        ), y0 + wrap_angle(y1 - y0) * a

    features: List[MmdbFrame] = []
    min_foot_z = 1e9
    max_foot_z = -1e9
    peak_root_speed = 0.0

    for f in range(num_frames):
        lf = left_foot[f]
        rf = right_foot[f]
        hp = hips[f]
        min_foot_z = min(min_foot_z, lf[2], rf[2])
        max_foot_z = max(max_foot_z, lf[2], rf[2])

        f_prev = max(0, f - 1)
        f_next = min(num_frames - 1, f + 1)
        span_dt = max((f_next - f_prev) * dt, 1e-4)

        lf_vel = tuple((left_foot[f_next][k] - left_foot[f_prev][k]) / span_dt for k in range(3))
        rf_vel = tuple((right_foot[f_next][k] - right_foot[f_prev][k]) / span_dt for k in range(3))
        hp_vel = tuple((hips[f_next][k] - hips[f_prev][k]) / span_dt for k in range(3))

        rp = root_pos_world[f]
        ry = root_yaw_world[f]
        inv_ry = q_yaw_z(-ry)

        # Root linear speed and yaw rate.
        dp = v_sub(root_pos_world[f_next], root_pos_world[f_prev])
        r_spd = math.hypot(dp[0], dp[1]) / span_dt
        r_yaw_rate = wrap_angle(root_yaw_world[f_next] - root_yaw_world[f_prev]) / span_dt
        peak_root_speed = max(peak_root_speed, r_spd)

        # Actor-local trajectory at each search horizon.
        traj_pos: List[Tuple[float, float]] = []
        traj_dir: List[Tuple[float, float]] = []
        for off_s in TRAJ_OFFSETS_SEC:
            sp, sy = sample_root_at(float(f) + off_s * fps)
            rel = q_rot(inv_ry, v_sub(sp, rp))
            rel_yaw = wrap_angle(sy - ry)
            fwd = q_rot(q_yaw_z(rel_yaw), (0.0, 1.0, 0.0))
            traj_pos.append((rel[0], rel[1]))
            traj_dir.append((fwd[0], fwd[1]))

        # Airborne overrides authored contacts. Estimate missing contacts from ankle height.
        if frame_in_air is not None and frame_in_air[f]:
            c_l = 0.0
            c_r = 0.0
        else:
            if contact_l is not None and f < len(contact_l):
                c_l = max(0.0, min(1.0, contact_l[f]))
            else:
                c_l = 1.0 if lf[2] <= ankle_z + 0.04 else 0.0
            if contact_r is not None and f < len(contact_r):
                c_r = max(0.0, min(1.0, contact_r[f]))
            else:
                c_r = 1.0 if rf[2] <= ankle_z + 0.04 else 0.0

        # Missing mask curves default to zero.
        ew_val = max(0.0, min(1.0, enable_warping[f])) if (enable_warping is not None and f < len(enable_warping)) else 0.0
        dl_val = max(0.0, min(1.0, disable_additive_leans[f])) if (disable_additive_leans is not None and f < len(disable_additive_leans)) else 0.0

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

    return MotionFeatures(features, min_foot_z, max_foot_z, peak_root_speed)
