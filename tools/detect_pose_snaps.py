#!/usr/bin/env python3
"""Offline pose-snap, jitter, and frame-pacing detector for OSF Locomotion captures.

Reads binary per-frame bone traces (`bones_*.bin`, OSFB v1) written alongside F7
dev CSVs, or falls back to analyzing legacy `locomotion_*.csv` captures.

Examples:
    python tools/detect_pose_snaps.py --latest
    python tools/detect_pose_snaps.py path/to/bones_20261215_200500.bin --top 15 --window 3
    python tools/detect_pose_snaps.py path/to/locomotion_20261215_192709.csv
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

MAGIC = b"OSFB"
VERSION = 1
BONE_COUNT = 24
STAGE_COUNT = 4

# Header layout: 4s + 7I + 24*24s + 4*16s = 32 + 576 + 64 = 672 bytes
HEADER_PREFIX_STRUCT = struct.Struct("<4s7I")
HEADER_SIZE = 32 + BONE_COUNT * 24 + STAGE_COUNT * 16

# Frame layout (exact match to BoneTraceFrame in src/Telemetry/BoneTrace.h, 2864 bytes):
#   d (8) + 3I i (16) + 24f (96) + 7f actorRoot (28) + 4I validMask (16) + 4B (4) + 2I (8) = 176 bytes
#   + 4 * 24 * 7f stages = 2688 bytes
FRAME_META_STRUCT = struct.Struct("<d3Ii24f7f4I4B2I")
STAGE_FLOATS_STRUCT = struct.Struct(f"<{STAGE_COUNT * BONE_COUNT * 7}f")
FRAME_SIZE = FRAME_META_STRUCT.size + STAGE_FLOATS_STRUCT.size
assert FRAME_META_STRUCT.size == 176, FRAME_META_STRUCT.size
assert FRAME_SIZE == 2864, FRAME_SIZE

FLAG_MM_ACTIVE = 1 << 0
FLAG_SWITCHED_CLIP = 1 << 1
FLAG_ENTERING = 1 << 2
FLAG_RELEASING = 1 << 3
FLAG_INERTIALIZER = 1 << 4
FLAG_STACK_INERTIALIZER = 1 << 5
FLAG_FOOT_LOCKED_L = 1 << 6
FLAG_FOOT_LOCKED_R = 1 << 7
FLAG_COMBAT_MODE = 1 << 8
FLAG_LOWER_BODY_ONLY = 1 << 9
FLAG_AIRBORNE = 1 << 10
FLAG_LANDING = 1 << 11
FLAG_HAS_STAGE0 = 1 << 12
FLAG_HAS_STAGE1 = 1 << 13
FLAG_HAS_STAGE2 = 1 << 14
FLAG_HAS_STAGE3 = 1 << 15

STAGE_POST_BLEND = 0
STAGE_POST_WARP = 1
STAGE_POST_IK = 2
STAGE_FINAL_WORLD = 3

# Parent index among the 24 tracked bones for local-hinge rotation checks (-1 = actor root).
TRACKED_PARENTS: dict[str, str | None] = {
    "com": None,
    "c_hips": "com",
    "c_spine": "com",
    "c_spine1": "c_spine",
    "c_spine2": "c_spine1",
    "c_chest": "c_spine2",
    "c_neck": "c_chest",
    "c_head": "c_neck",
    "l_thigh": "c_hips",
    "l_calf": "l_thigh",
    "l_foot": "l_calf",
    "l_toe": "l_foot",
    "r_thigh": "c_hips",
    "r_calf": "r_thigh",
    "r_foot": "r_calf",
    "r_toe": "r_foot",
    "l_clavicle": "c_chest",
    "l_biceps": "l_clavicle",
    "l_forearm": "l_biceps",
    "l_wrist": "l_forearm",
    "r_clavicle": "c_chest",
    "r_biceps": "r_clavicle",
    "r_forearm": "r_biceps",
    "r_wrist": "r_forearm",
}


def quat_mul(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_conj(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    return (-q[0], -q[1], -q[2], q[3])


def quat_rot_vec(q: tuple[float, float, float, float], v: tuple[float, float, float]) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def quat_angle_deg(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    dot = abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])
    dot = min(1.0, max(0.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def vec3_dist(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def vec3_norm(v: tuple[float, float, float]) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def transform_actor_to_world(
    root_pos: tuple[float, float, float],
    root_rot: tuple[float, float, float, float],
    root_scale: float,
    local_pos: tuple[float, float, float],
    local_rot: tuple[float, float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    rp = quat_rot_vec(root_rot, local_pos)
    wp = (
        root_pos[0] + rp[0] * root_scale,
        root_pos[1] + rp[1] * root_scale,
        root_pos[2] + rp[2] * root_scale,
    )
    wr = quat_mul(root_rot, local_rot)
    return wp, wr


def decode_cstr(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("ascii", errors="replace")


@dataclass
class BoneFrame:
    time_s: float
    frame_index: int
    marker: int
    flags: int
    clip_index: int
    wall_dt: float
    sim_dt: float
    filter_dt: float
    local_frame: float
    play_rate: float
    clip_root_speed: float
    effective_root_speed: float
    speed_xy: float
    cmd_speed_xy: float
    actor_heading: float
    visual_heading: float
    camera_yaw: float
    offset_root_yaw: float
    offset_root_pos_x: float
    offset_root_pos_y: float
    orient_warp_cw: float
    stride_scale: float
    lock_weight_l: float
    lock_weight_r: float
    terrain_off_l: float
    terrain_off_r: float
    pelvis_drop: float
    pelvis_dyn_z: float
    actor_root_scale: float
    actor_root_pos: tuple[float, float, float]
    actor_root_rot: tuple[float, float, float, float]
    valid_masks: tuple[int, int, int, int]
    active_blend_slots: int
    primary_slot_weight: float
    bank_mode: int
    gait: int
    engine_frame_stamp: int
    replay_count_since_prev: int
    # stages[stage][bone] = (pos3, rot4)
    stages: list[list[tuple[tuple[float, float, float], tuple[float, float, float, float]]]]


@dataclass
class BoneTrace:
    bone_names: list[str]
    stage_names: list[str]
    frames: list[BoneFrame]


def read_bone_trace(path: Path) -> BoneTrace:
    data = path.read_bytes()
    if len(data) < HEADER_SIZE:
        raise ValueError(f"File too small for OSFB header: {len(data)} bytes")
    magic, version, bone_count, stage_count, frame_count, frame_bytes, _flags, _res = (
        HEADER_PREFIX_STRUCT.unpack_from(data, 0)
    )
    if magic != MAGIC:
        raise ValueError(f"Invalid magic {magic!r}; expected {MAGIC!r}")
    if version != VERSION:
        raise ValueError(f"Unsupported OSFB version {version}")
    if bone_count != BONE_COUNT or stage_count != STAGE_COUNT or frame_bytes != FRAME_SIZE:
        raise ValueError(
            f"Layout mismatch: bones={bone_count} stages={stage_count} frameBytes={frame_bytes}"
        )
    expected_size = HEADER_SIZE + frame_count * frame_bytes
    if len(data) < expected_size:
        raise ValueError(f"Truncated OSFB payload: got {len(data)} bytes, expected {expected_size}")

    off = 32
    bone_names = [decode_cstr(data[off + i * 24 : off + (i + 1) * 24]) for i in range(bone_count)]
    off += bone_count * 24
    stage_names = [decode_cstr(data[off + i * 16 : off + (i + 1) * 16]) for i in range(stage_count)]

    frames: list[BoneFrame] = []
    pos = HEADER_SIZE
    for _ in range(frame_count):
        m = FRAME_META_STRUCT.unpack_from(data, pos)
        sf = STAGE_FLOATS_STRUCT.unpack_from(data, pos + FRAME_META_STRUCT.size)
        pos += frame_bytes

        stages: list[list[tuple[tuple[float, float, float], tuple[float, float, float, float]]]] = []
        idx = 0
        for _s in range(stage_count):
            sb: list[tuple[tuple[float, float, float], tuple[float, float, float, float]]] = []
            for _b in range(bone_count):
                sb.append(((sf[idx], sf[idx + 1], sf[idx + 2]), (sf[idx + 3], sf[idx + 4], sf[idx + 5], sf[idx + 6])))
                idx += 7
            stages.append(sb)

        frames.append(
            BoneFrame(
                time_s=m[0],
                frame_index=m[1],
                marker=m[2],
                flags=m[3],
                clip_index=m[4],
                wall_dt=m[5],
                sim_dt=m[6],
                filter_dt=m[7],
                local_frame=m[8],
                play_rate=m[9],
                clip_root_speed=m[10],
                effective_root_speed=m[11],
                speed_xy=m[12],
                cmd_speed_xy=m[13],
                actor_heading=m[14],
                visual_heading=m[15],
                camera_yaw=m[16],
                offset_root_yaw=m[17],
                offset_root_pos_x=m[18],
                offset_root_pos_y=m[19],
                orient_warp_cw=m[20],
                stride_scale=m[21],
                lock_weight_l=m[22],
                lock_weight_r=m[23],
                terrain_off_l=m[24],
                terrain_off_r=m[25],
                pelvis_drop=m[26],
                pelvis_dyn_z=m[27],
                actor_root_scale=m[28],
                actor_root_pos=(m[29], m[30], m[31]),
                actor_root_rot=(m[32], m[33], m[34], m[35]),
                valid_masks=(m[36], m[37], m[38], m[39]),
                active_blend_slots=m[40],
                primary_slot_weight=m[41] / 255.0,
                bank_mode=m[42],
                gait=m[43],
                engine_frame_stamp=m[44],
                replay_count_since_prev=m[45],
                stages=stages,
            )
        )
    return BoneTrace(bone_names=bone_names, stage_names=stage_names, frames=frames)


def load_clip_catalogs(repo_root: Path) -> tuple[dict[int, str], dict[int, str]]:
    def _load(rel: str) -> dict[int, str]:
        p = repo_root / rel
        if not p.is_file():
            return {}
        try:
            doc = json.loads(p.read_text(encoding="utf-8"))
            return {i: c["name"] for i, c in enumerate(doc.get("clips", []))}
        except Exception:
            return {}

    return (
        _load("assets/gasp_holstered/holstered.mmdb.json"),
        _load("assets/gasp_combat/combat.mmdb.json"),
    )


def clip_name(frame: BoneFrame, holstered: dict[int, str], combat: dict[int, str]) -> str:
    if frame.clip_index < 0:
        return "<none>"
    table = combat if frame.bank_mode == 2 else holstered
    return table.get(frame.clip_index, f"clip_{frame.clip_index}")


def lag1_autocorr(xs: list[float]) -> float:
    if len(xs) < 6:
        return 0.0
    mu = statistics.mean(xs)
    num = sum((xs[i] - mu) * (xs[i - 1] - mu) for i in range(1, len(xs)))
    den = sum((x - mu) ** 2 for x in xs)
    return (num / den) if den > 1e-12 else 0.0


def percentile(sorted_xs: list[float], p: float) -> float:
    if not sorted_xs:
        return 0.0
    idx = min(len(sorted_xs) - 1, max(0, int(len(sorted_xs) * p)))
    return sorted_xs[idx]


@dataclass
class SnapEvent:
    kind: str  # pos_kink, pos_jump, rot_jump, local_hinge_jump, compose_mismatch, offset_recoil
    severity: float
    frame_idx: int
    time_s: float
    bone: str
    blame_stage: str
    value: float
    unit: str
    stage_values: dict[str, float] = field(default_factory=dict)
    prev_clip: str = ""
    clip: str = ""
    local_frame: float = 0.0
    switched: bool = False
    wall_dt_ms: float = 0.0
    sim_dt_ms: float = 0.0
    play_rate: float = 1.0
    stride_scale: float = 1.0
    offset_pos_cm: float = 0.0
    detail: str = ""


def blame_stage_for_deltas(stage_vals: dict[str, float], threshold_ratio: float = 0.60) -> str:
    pb = stage_vals.get("PostBlend", 0.0)
    pw = stage_vals.get("PostWarp", 0.0)
    pi = stage_vals.get("PostIK", 0.0)
    fw = stage_vals.get("FinalWorld", 0.0)
    ref = max(pi, fw, 1e-6)
    if pi > 1e-6:
        if pb >= pi * threshold_ratio:
            return "PostBlend(BlendStack/OrientWarp/Inert)"
        if pw >= pi * threshold_ratio:
            return "PostWarp(OffsetRoot/Lean/Dyn)"
        if pi >= fw * 0.50 or fw <= 1e-6:
            return "PostIK(FootLock/Terrain/Waist)"
    if fw > pi * 1.6 and fw > 1e-6:
        return "FinalWorld(Capsule/Pacing/External)"
    return "PostIK(FootLock/Terrain/Waist)"


def analyze_bone_trace(
    trace: BoneTrace,
    holstered: dict[int, str],
    combat: dict[int, str],
    pos_kink_cm: float = 2.5,
    hips_jump_cm: float = 2.8,
    rot_jump_deg: float = 14.0,
    hinge_jump_deg: float = 16.0,
    compose_err_cm: float = 0.5,
) -> dict[str, Any]:
    frames = trace.frames
    bone_names = trace.bone_names
    bone_idx = {name: i for i, name in enumerate(bone_names)}
    parent_idx = [bone_idx[TRACKED_PARENTS[name]] if TRACKED_PARENTS.get(name) in bone_idx else -1 for name in bone_names]

    active_frames = [f for f in frames if (f.flags & FLAG_MM_ACTIVE) != 0]
    wall_dts_ms = [f.wall_dt * 1000.0 for f in active_frames if 0.0005 < f.wall_dt < 0.25]
    sim_dts_ms = [f.sim_dt * 1000.0 for f in active_frames if 0.0005 < f.sim_dt < 0.25]
    dt_ratios = [
        abs(f.wall_dt - f.sim_dt) / f.sim_dt
        for f in active_frames
        if 0.0005 < f.wall_dt < 0.25 and 0.0005 < f.sim_dt < 0.25
    ]

    wall_sorted = sorted(wall_dts_ms)
    sim_sorted = sorted(sim_dts_ms)
    wall_iqr = percentile(wall_sorted, 0.75) - percentile(wall_sorted, 0.25)
    wall_ac1 = lag1_autocorr(wall_dts_ms)
    sim_ac1 = lag1_autocorr(sim_dts_ms)
    total_replays = sum(f.replay_count_since_prev for f in active_frames)

    # Track clip-rate & stride stats
    clip_rates: dict[str, list[float]] = {}
    stride_scales: list[float] = []
    offset_pos_cm_all: list[float] = []
    for f in active_frames:
        cn = clip_name(f, holstered, combat)
        clip_rates.setdefault(cn, []).append(f.play_rate)
        stride_scales.append(f.stride_scale)
        offset_pos_cm_all.append(math.hypot(f.offset_root_pos_x, f.offset_root_pos_y) * 100.0)

    events: list[SnapEvent] = []
    per_bone_max_kink: dict[str, float] = {b: 0.0 for b in bone_names}
    per_bone_max_rot: dict[str, float] = {b: 0.0 for b in bone_names}
    per_bone_max_hinge: dict[str, float] = {b: 0.0 for b in bone_names}
    max_compose_pos_cm = 0.0
    max_compose_rot_deg = 0.0
    actor_root_sim_kinks_over_1_5cm = 0
    actor_root_max_sim_kink_cm = 0.0
    stage_added_ik_kinks = 0
    stage_added_warp_kinks = 0
    stage_added_rot_snaps = 0

    def valid(fr: BoneFrame, stage: int, b: int) -> bool:
        return bool(fr.valid_masks[stage] & (1 << b))

    # 1. Stage 2 (PostIK) vs Stage 3 (FinalWorld) integrity check (full-body active frames)
    for f in active_frames:
        if (f.flags & (FLAG_HAS_STAGE2 | FLAG_HAS_STAGE3)) != (FLAG_HAS_STAGE2 | FLAG_HAS_STAGE3):
            continue
        if f.flags & (FLAG_LOWER_BODY_ONLY | FLAG_RELEASING):
            continue
        for b, bname in enumerate(bone_names):
            if not (valid(f, STAGE_POST_IK, b) and valid(f, STAGE_FINAL_WORLD, b)):
                continue
            lp, lr = f.stages[STAGE_POST_IK][b]
            wp_expected, wr_expected = transform_actor_to_world(
                f.actor_root_pos, f.actor_root_rot, f.actor_root_scale, lp, lr
            )
            wp_actual, wr_actual = f.stages[STAGE_FINAL_WORLD][b]
            pos_err = vec3_dist(wp_expected, wp_actual) * 100.0
            rot_err = quat_angle_deg(wr_expected, wr_actual)
            if pos_err > max_compose_pos_cm:
                max_compose_pos_cm = pos_err
            if rot_err > max_compose_rot_deg:
                max_compose_rot_deg = rot_err
            if pos_err >= compose_err_cm:
                events.append(
                    SnapEvent(
                        kind="compose_mismatch",
                        severity=pos_err / max(compose_err_cm, 0.1),
                        frame_idx=f.frame_index,
                        time_s=f.time_s,
                        bone=bname,
                        blame_stage="FinalWorld(PostComposeOverwrite)",
                        value=pos_err,
                        unit="cm",
                        stage_values={"PostIK_vs_FinalWorld_cm": pos_err, "rot_err_deg": rot_err},
                        clip=clip_name(f, holstered, combat),
                        local_frame=f.local_frame,
                        switched=bool(f.flags & FLAG_SWITCHED_CLIP),
                        wall_dt_ms=f.wall_dt * 1000.0,
                        sim_dt_ms=f.sim_dt * 1000.0,
                        play_rate=f.play_rate,
                        stride_scale=f.stride_scale,
                        offset_pos_cm=math.hypot(f.offset_root_pos_x, f.offset_root_pos_y) * 100.0,
                        detail=f"rot_err={rot_err:.2f}deg",
                    )
                )

    # 2. Frame-to-frame & 2nd-derivative bone snap/kink detection across stages
    for i in range(1, len(frames)):
        prev_f = frames[i - 1]
        cur_f = frames[i]
        if not ((prev_f.flags & FLAG_MM_ACTIVE) and (cur_f.flags & FLAG_MM_ACTIVE)):
            continue
        if (cur_f.flags & FLAG_ENTERING) != 0:
            continue
        if cur_f.wall_dt <= 1e-4 or cur_f.wall_dt > 0.12:
            continue
        # Skip teleports (> 1.5 m actor root jump in one frame)
        if vec3_dist(cur_f.actor_root_pos, prev_f.actor_root_pos) > 1.5:
            continue

        has_prev2 = (
            i >= 2
            and bool(frames[i - 2].flags & FLAG_MM_ACTIVE)
            and 1e-4 < prev_f.wall_dt <= 0.12
            and vec3_dist(prev_f.actor_root_pos, frames[i - 2].actor_root_pos) <= 1.5
        )
        prev2_f = frames[i - 2] if has_prev2 else None

        if prev2_f is not None:
            r_dt1 = cur_f.sim_dt if cur_f.sim_dt > 1e-4 else cur_f.wall_dt
            r_dt0 = prev_f.sim_dt if prev_f.sim_dt > 1e-4 else prev_f.wall_dt
            rv1 = tuple((cur_f.actor_root_pos[k] - prev_f.actor_root_pos[k]) / r_dt1 for k in range(3))
            rv0 = tuple((prev_f.actor_root_pos[k] - prev2_f.actor_root_pos[k]) / r_dt0 for k in range(3))
            rkink_cm = vec3_norm((rv1[0] - rv0[0], rv1[1] - rv0[1], rv1[2] - rv0[2])) * r_dt1 * 100.0
            if rkink_cm > actor_root_max_sim_kink_cm:
                actor_root_max_sim_kink_cm = rkink_cm
            if rkink_cm >= 1.5:
                actor_root_sim_kinks_over_1_5cm += 1

        cname = clip_name(cur_f, holstered, combat)
        prev_cname = clip_name(prev_f, holstered, combat)
        switched = bool(cur_f.flags & FLAG_SWITCHED_CLIP) or (cur_f.clip_index != prev_f.clip_index)
        off_cm = math.hypot(cur_f.offset_root_pos_x, cur_f.offset_root_pos_y) * 100.0

        # OffsetRootBone XY recoil check
        d_off_cm = math.hypot(
            cur_f.offset_root_pos_x - prev_f.offset_root_pos_x,
            cur_f.offset_root_pos_y - prev_f.offset_root_pos_y,
        ) * 100.0
        if d_off_cm >= hips_jump_cm:
            events.append(
                SnapEvent(
                    kind="offset_recoil",
                    severity=d_off_cm / hips_jump_cm,
                    frame_idx=cur_f.frame_index,
                    time_s=cur_f.time_s,
                    bone="com",
                    blame_stage="PostWarp(OffsetRootBoneXY)",
                    value=d_off_cm,
                    unit="cm",
                    stage_values={"dOffsetRootXY_cm": d_off_cm, "offsetRootMag_cm": off_cm},
                    prev_clip=prev_cname,
                    clip=cname,
                    local_frame=cur_f.local_frame,
                    switched=switched,
                    wall_dt_ms=cur_f.wall_dt * 1000.0,
                    sim_dt_ms=cur_f.sim_dt * 1000.0,
                    play_rate=cur_f.play_rate,
                    stride_scale=cur_f.stride_scale,
                    offset_pos_cm=off_cm,
                )
            )

        for b, bname in enumerate(bone_names):
            # In lower-body-only mode, ignore upper body bones above c_chest
            if (cur_f.flags & FLAG_LOWER_BODY_ONLY) and bname not in (
                "com", "c_hips", "c_spine", "c_spine1",
                "l_thigh", "l_calf", "l_foot", "l_toe",
                "r_thigh", "r_calf", "r_foot", "r_toe",
            ):
                continue

            # Compute per-stage step & 2nd-difference kink (dt-normalized acceleration kink * sim_dt)
            step_cm: dict[str, float] = {}
            kink_cm: dict[str, float] = {}
            rot_deg: dict[str, float] = {}
            hinge_deg: dict[str, float] = {}

            dt1 = cur_f.sim_dt if cur_f.sim_dt > 1e-4 else cur_f.wall_dt
            dt0 = (prev_f.sim_dt if prev_f.sim_dt > 1e-4 else prev_f.wall_dt) if prev2_f else dt1
            p_b = parent_idx[b]

            for s_idx, s_name in enumerate(trace.stage_names):
                if not (valid(prev_f, s_idx, b) and valid(cur_f, s_idx, b)):
                    continue
                p_prev, q_prev = prev_f.stages[s_idx][b]
                p_cur, q_cur = cur_f.stages[s_idx][b]

                # For FinalWorld, compute actor-relative step too so capsule speed doesn't mask bone snaps,
                # while keeping world-space kink directly in world space.
                step_cm[s_name] = vec3_dist(p_cur, p_prev) * 100.0
                rot_deg[s_name] = quat_angle_deg(q_cur, q_prev)

                if p_b >= 0 and valid(prev_f, s_idx, p_b) and valid(cur_f, s_idx, p_b):
                    _, pq_prev = prev_f.stages[s_idx][p_b]
                    _, pq_cur = cur_f.stages[s_idx][p_b]
                    hq_prev = quat_mul(quat_conj(pq_prev), q_prev)
                    hq_cur = quat_mul(quat_conj(pq_cur), q_cur)
                    hinge_deg[s_name] = quat_angle_deg(hq_cur, hq_prev)

                if prev2_f is not None and valid(prev2_f, s_idx, b):
                    p_prev2, _ = prev2_f.stages[s_idx][b]
                    # Velocity-change kink scaled to one frame: |(p_t - p_{t-1})/dt1 - (p_{t-1} - p_{t-2})/dt0| * dt1
                    v1 = ((p_cur[0] - p_prev[0]) / dt1, (p_cur[1] - p_prev[1]) / dt1, (p_cur[2] - p_prev[2]) / dt1)
                    v0 = ((p_prev[0] - p_prev2[0]) / dt0, (p_prev[1] - p_prev2[1]) / dt0, (p_prev[2] - p_prev2[2]) / dt0)
                    dv = (v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2])
                    kink_cm[s_name] = vec3_norm(dv) * dt1 * 100.0

            ik_kink = kink_cm.get("PostIK", 0.0)
            fw_kink = kink_cm.get("FinalWorld", 0.0)
            best_kink = max(ik_kink, fw_kink)
            if best_kink > per_bone_max_kink[bname]:
                per_bone_max_kink[bname] = best_kink

            # Scale threshold slightly higher for distal extremities (feet/toes/wrists swing faster in sprint)
            is_core = bname in ("com", "c_hips", "c_spine", "c_spine1", "c_spine2", "c_chest", "c_neck", "c_head")
            kink_thresh = pos_kink_cm if is_core else pos_kink_cm * 1.8
            if best_kink >= kink_thresh:
                blame = blame_stage_for_deltas(kink_cm)
                events.append(
                    SnapEvent(
                        kind="pos_kink",
                        severity=best_kink / kink_thresh,
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage=blame,
                        value=best_kink,
                        unit="cm",
                        stage_values=kink_cm,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )

            if is_core:
                ik_step = step_cm.get("PostIK", 0.0)
                if ik_step >= hips_jump_cm:
                    blame = blame_stage_for_deltas({k: v for k, v in step_cm.items() if k != "FinalWorld"})
                    events.append(
                        SnapEvent(
                            kind="pos_jump",
                            severity=ik_step / hips_jump_cm,
                            frame_idx=cur_f.frame_index,
                            time_s=cur_f.time_s,
                            bone=bname,
                            blame_stage=blame,
                            value=ik_step,
                            unit="cm",
                            stage_values=step_cm,
                            prev_clip=prev_cname,
                            clip=cname,
                            local_frame=cur_f.local_frame,
                            switched=switched,
                            wall_dt_ms=cur_f.wall_dt * 1000.0,
                            sim_dt_ms=cur_f.sim_dt * 1000.0,
                            play_rate=cur_f.play_rate,
                            stride_scale=cur_f.stride_scale,
                            offset_pos_cm=off_cm,
                        )
                    )

            ik_rot = rot_deg.get("PostIK", 0.0)
            if ik_rot > per_bone_max_rot[bname]:
                per_bone_max_rot[bname] = ik_rot
            rot_thresh = rot_jump_deg if is_core else rot_jump_deg * 1.4
            if ik_rot >= rot_thresh:
                blame = blame_stage_for_deltas(rot_deg)
                events.append(
                    SnapEvent(
                        kind="rot_jump",
                        severity=ik_rot / rot_thresh,
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage=blame,
                        value=ik_rot,
                        unit="deg",
                        stage_values=rot_deg,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )

            # Detect pipeline-injected stage kinks/rotations (separates genuine IK/Warp snaps from fast raw mocap swings).
            ik_add_kink = kink_cm.get("PostIK", 0.0) - kink_cm.get("PostWarp", 0.0)
            warp_add_kink = kink_cm.get("PostWarp", 0.0) - kink_cm.get("PostBlend", 0.0)
            ik_add_rot = rot_deg.get("PostIK", 0.0) - rot_deg.get("PostWarp", 0.0)
            warp_add_rot = rot_deg.get("PostWarp", 0.0) - rot_deg.get("PostBlend", 0.0)
            if ik_add_kink >= pos_kink_cm:
                stage_added_ik_kinks += 1
                events.append(
                    SnapEvent(
                        kind="ik_added_kink",
                        severity=1.5 * (ik_add_kink / pos_kink_cm),
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage="PostIK(FootLock/Terrain/Waist)",
                        value=ik_add_kink,
                        unit="cm",
                        stage_values=kink_cm,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )
            if warp_add_kink >= (pos_kink_cm if is_core else pos_kink_cm * 1.4):
                stage_added_warp_kinks += 1
                events.append(
                    SnapEvent(
                        kind="warp_added_kink",
                        severity=1.4 * (warp_add_kink / pos_kink_cm),
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage="PostWarp(OffsetRoot/Lean/Dyn)",
                        value=warp_add_kink,
                        unit="cm",
                        stage_values=kink_cm,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )
            if max(ik_add_rot, warp_add_rot) >= 10.0:
                stage_added_rot_snaps += 1
                add_val = max(ik_add_rot, warp_add_rot)
                add_blame = "PostIK(FootLock/Terrain/Waist)" if ik_add_rot >= warp_add_rot else "PostWarp(OffsetRoot/Lean/Dyn)"
                events.append(
                    SnapEvent(
                        kind="stage_added_rot",
                        severity=1.4 * (add_val / 10.0),
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage=add_blame,
                        value=add_val,
                        unit="deg",
                        stage_values=rot_deg,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )

            ik_hinge = hinge_deg.get("PostIK", 0.0)
            if ik_hinge > per_bone_max_hinge[bname]:
                per_bone_max_hinge[bname] = ik_hinge
            if ik_hinge >= hinge_jump_deg:
                blame = blame_stage_for_deltas(hinge_deg)
                events.append(
                    SnapEvent(
                        kind="local_hinge_jump",
                        severity=ik_hinge / hinge_jump_deg,
                        frame_idx=cur_f.frame_index,
                        time_s=cur_f.time_s,
                        bone=bname,
                        blame_stage=blame,
                        value=ik_hinge,
                        unit="deg",
                        stage_values=hinge_deg,
                        prev_clip=prev_cname,
                        clip=cname,
                        local_frame=cur_f.local_frame,
                        switched=switched,
                        wall_dt_ms=cur_f.wall_dt * 1000.0,
                        sim_dt_ms=cur_f.sim_dt * 1000.0,
                        play_rate=cur_f.play_rate,
                        stride_scale=cur_f.stride_scale,
                        offset_pos_cm=off_cm,
                    )
                )

    events.sort(key=lambda e: (-e.severity, e.frame_idx))

    blame_counts: dict[str, int] = {}
    kind_counts: dict[str, int] = {}
    for ev in events:
        blame_counts[ev.blame_stage] = blame_counts.get(ev.blame_stage, 0) + 1
        kind_counts[ev.kind] = kind_counts.get(ev.kind, 0) + 1

    return {
        "frame_count": len(frames),
        "active_frames": len(active_frames),
        "duration_s": frames[-1].time_s if frames else 0.0,
        "pacing": {
            "wall_dt_p50_ms": percentile(wall_sorted, 0.50),
            "wall_dt_p95_ms": percentile(wall_sorted, 0.95),
            "wall_dt_max_ms": wall_sorted[-1] if wall_sorted else 0.0,
            "wall_dt_iqr_ms": wall_iqr,
            "wall_dt_ac1": wall_ac1,
            "alternating_judder": (wall_ac1 < -0.50 and wall_iqr > 2.0),
            "sim_dt_p50_ms": percentile(sim_sorted, 0.50),
            "sim_dt_p95_ms": percentile(sim_sorted, 0.95),
            "sim_dt_ac1": sim_ac1,
            "dt_mismatch_over_35pct": sum(1 for r in dt_ratios if r > 0.35),
            "duplicate_replays": total_replays,
            "actor_root_sim_kinks_over_1_5cm": actor_root_sim_kinks_over_1_5cm,
            "actor_root_max_sim_kink_cm": round(actor_root_max_sim_kink_cm, 3),
        },
        "stage_injected": {
            "ik_added_kinks": stage_added_ik_kinks,
            "warp_added_kinks": stage_added_warp_kinks,
            "stage_added_rot_snaps": stage_added_rot_snaps,
        },
        "compose_integrity": {
            "max_pos_err_cm": max_compose_pos_cm,
            "max_rot_err_deg": max_compose_rot_deg,
        },
        "warp_summary": {
            "stride_min": min(stride_scales) if stride_scales else 1.0,
            "stride_p50": statistics.median(stride_scales) if stride_scales else 1.0,
            "stride_max": max(stride_scales) if stride_scales else 1.0,
            "offset_pos_p50_cm": statistics.median(offset_pos_cm_all) if offset_pos_cm_all else 0.0,
            "offset_pos_max_cm": max(offset_pos_cm_all) if offset_pos_cm_all else 0.0,
            "clip_rates": {
                k: {
                    "frames": len(v),
                    "p50": round(statistics.median(v), 3),
                    "max": round(max(v), 3),
                }
                for k, v in sorted(clip_rates.items(), key=lambda kv: -len(kv[1]))[:12]
            },
        },
        "per_bone_peaks": {
            b: {
                "max_kink_cm": round(per_bone_max_kink[b], 3),
                "max_rot_deg": round(per_bone_max_rot[b], 2),
                "max_hinge_deg": round(per_bone_max_hinge[b], 2),
            }
            for b in bone_names
        },
        "event_count": len(events),
        "kind_counts": kind_counts,
        "blame_counts": blame_counts,
        "events": events,
    }


def analyze_legacy_csv(
    path: Path,
    holstered: dict[int, str],
    hips_jump_cm: float = 2.8,
    foot_kink_cm: float = 4.5,
) -> dict[str, Any]:
    with path.open("r", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    active = [r for r in rows if r.get("mm_active") == "1"]
    dts = [float(r["dt"]) * 1000.0 for r in active if 0.0005 < float(r["dt"]) < 0.25]
    dts_s = sorted(dts)
    iqr = percentile(dts_s, 0.75) - percentile(dts_s, 0.25)
    ac1 = lag1_autocorr(dts)

    events: list[SnapEvent] = []
    for i in range(1, len(rows)):
        a, b = rows[i - 1], rows[i]
        if a.get("mm_active") != "1" or b.get("mm_active") != "1":
            continue
        dt = float(b["dt"])
        if dt <= 1e-4 or dt > 0.12:
            continue
        dh = math.sqrt(sum((float(b[f"hips_l{k}"]) - float(a[f"hips_l{k}"])) ** 2 for k in "xyz")) * 100.0
        cid = int(b["mm_clip"])
        pcid = int(a["mm_clip"])
        cn = holstered.get(cid, f"clip_{cid}")
        pcn = holstered.get(pcid, f"clip_{pcid}")
        if dh >= hips_jump_cm:
            events.append(
                SnapEvent(
                    kind="pos_jump",
                    severity=dh / hips_jump_cm,
                    frame_idx=int(b["frame"]),
                    time_s=float(b["time_s"]),
                    bone="c_hips",
                    blame_stage="CSV(no-stage-split)",
                    value=dh,
                    unit="cm",
                    prev_clip=pcn,
                    clip=cn,
                    local_frame=float(b["mm_frame"]),
                    switched=(cid != pcid),
                    wall_dt_ms=dt * 1000.0,
                    play_rate=float(b["mm_rate"]),
                )
            )
        if i >= 2 and rows[i - 2].get("mm_active") == "1":
            p = rows[i - 2]
            for side, prefix in (("l_foot", "lf_l"), ("r_foot", "rf_l")):
                dd = math.sqrt(
                    sum((float(b[f"{prefix}{k}"]) - 2.0 * float(a[f"{prefix}{k}"]) + float(p[f"{prefix}{k}"])) ** 2 for k in "xyz")
                ) * 100.0
                if dd >= foot_kink_cm:
                    events.append(
                        SnapEvent(
                            kind="pos_kink",
                            severity=dd / foot_kink_cm,
                            frame_idx=int(b["frame"]),
                            time_s=float(b["time_s"]),
                            bone=side,
                            blame_stage="CSV(no-stage-split)",
                            value=dd,
                            unit="cm",
                            prev_clip=pcn,
                            clip=cn,
                            local_frame=float(b["mm_frame"]),
                            switched=(cid != pcid),
                            wall_dt_ms=dt * 1000.0,
                            play_rate=float(b["mm_rate"]),
                        )
                    )
    events.sort(key=lambda e: (-e.severity, e.frame_idx))
    return {
        "mode": "legacy_csv",
        "frame_count": len(rows),
        "active_frames": len(active),
        "duration_s": float(rows[-1]["time_s"]) if rows else 0.0,
        "pacing": {
            "wall_dt_p50_ms": percentile(dts_s, 0.50),
            "wall_dt_p95_ms": percentile(dts_s, 0.95),
            "wall_dt_max_ms": dts_s[-1] if dts_s else 0.0,
            "wall_dt_iqr_ms": iqr,
            "wall_dt_ac1": ac1,
            "alternating_judder": (ac1 < -0.50 and iqr > 2.0),
        },
        "event_count": len(events),
        "events": events,
    }


def resolve_latest_capture(prefer_bin: bool = True) -> Path | None:
    docs = Path(os.path.expanduser("~")) / "Documents"
    # On Windows, OneDrive can redirect Documents; consult SHGetKnownFolderPath via ctypes.
    if os.name == "nt":
        try:
            import ctypes
            from ctypes import wintypes

            buf = ctypes.create_unicode_buffer(wintypes.MAX_PATH)
            if ctypes.windll.shell32.SHGetFolderPathW(None, 5, None, 0, buf) == 0:
                docs = Path(buf.value)
        except Exception:
            pass
    cap_dir = docs / "My Games" / "Starfield" / "SFSE" / "Logs" / "OSF Locomotion"
    if not cap_dir.is_dir():
        return None
    patterns = ("bones_*.bin", "locomotion_*.csv") if prefer_bin else ("locomotion_*.csv", "bones_*.bin")
    for pat in patterns:
        matches = sorted(cap_dir.glob(pat), key=lambda p: p.stat().st_mtime, reverse=True)
        if matches:
            return matches[0]
    return None


def print_report(report: dict[str, Any], trace: BoneTrace | None, holstered: dict[int, str], combat: dict[int, str], top_n: int, window: int) -> None:
    print(f"Frames: {report['frame_count']} total, {report['active_frames']} MM-active ({report['duration_s']:.2f} s)")
    p = report["pacing"]
    judder = " [ALTERNATING JUDDER]" if p.get("alternating_judder") else ""
    print(
        f"Pacing: wall_dt p50={p['wall_dt_p50_ms']:.2f} ms, p95={p['wall_dt_p95_ms']:.2f} ms, "
        f"IQR={p['wall_dt_iqr_ms']:.2f} ms, ac1={p['wall_dt_ac1']:+.2f}{judder}"
    )
    if "sim_dt_p50_ms" in p:
        print(
            f"        sim_dt  p50={p['sim_dt_p50_ms']:.2f} ms, p95={p['sim_dt_p95_ms']:.2f} ms, "
            f"wall/sim >35% mismatch={p['dt_mismatch_over_35pct']} frames, duplicate replays={p['duplicate_replays']}"
        )
        if "actor_root_sim_kinks_over_1_5cm" in p:
            print(
                f"        actorRoot (sim_dt): kinks>=1.5cm={p['actor_root_sim_kinks_over_1_5cm']}, "
                f"max={p['actor_root_max_sim_kink_cm']:.2f} cm"
            )
    if "stage_injected" in report:
        si = report["stage_injected"]
        print(
            f"Stage-injected snaps: IK-added kinks={si['ik_added_kinks']}, "
            f"Warp-added kinks={si['warp_added_kinks']}, stage-added rot(>=10d)={si['stage_added_rot_snaps']}"
        )
    if "compose_integrity" in report:
        ci = report["compose_integrity"]
        print(f"Compose integrity (PostIK vs FinalWorld): maxPosErr={ci['max_pos_err_cm']:.3f} cm, maxRotErr={ci['max_rot_err_deg']:.2f} deg")
    if "warp_summary" in report:
        ws = report["warp_summary"]
        print(
            f"Warping: strideScale [{ws['stride_min']:.3f}, p50={ws['stride_p50']:.3f}, {ws['stride_max']:.3f}] | "
            f"offsetRootXY p50={ws['offset_pos_p50_cm']:.1f} cm, max={ws['offset_pos_max_cm']:.1f} cm"
        )
        print("Top clips (frames, playRate p50 / max):")
        for cn, st in list(ws["clip_rates"].items())[:8]:
            print(f"  {cn:40s} n={st['frames']:4d}  rate={st['p50']:.3f} (max {st['max']:.3f})")

    if report.get("blame_counts"):
        print("\nDetected snap/kink blame summary:")
        for stage, cnt in sorted(report["blame_counts"].items(), key=lambda kv: -kv[1]):
            print(f"  {cnt:4d}  {stage}")

    events: list[SnapEvent] = report["events"]
    print(f"\nTop {min(top_n, len(events))} of {len(events)} snap/kink events:")
    for ev in events[:top_n]:
        sw = " [SWITCH]" if ev.switched else ""
        clip_desc = f"{ev.prev_clip} -> {ev.clip}" if ev.switched and ev.prev_clip else ev.clip
        stages_str = " ".join(f"{k}={v:.2f}" for k, v in ev.stage_values.items())
        print(
            f"  f={ev.frame_idx:5d} t={ev.time_s:6.3f}s  {ev.kind:16s} {ev.bone:10s} "
            f"{ev.value:6.2f}{ev.unit:<3s}  blame={ev.blame_stage}  "
            f"dt={ev.wall_dt_ms:4.1f}/{ev.sim_dt_ms:4.1f}ms rate={ev.play_rate:.2f} stride={ev.stride_scale:.2f} "
            f"off={ev.offset_pos_cm:4.1f}cm  {clip_desc}@{ev.local_frame:.1f}{sw}"
        )
        if stages_str:
            print(f"          stages: {stages_str}")

    if trace is not None and window > 0 and events:
        print(f"\nContext windows (+/-{window} frames around top 3 unique frames):")
        seen_frames: set[int] = set()
        shown = 0
        frame_by_idx = {f.frame_index: i for i, f in enumerate(trace.frames)}
        for ev in events:
            if ev.frame_idx in seen_frames:
                continue
            seen_frames.add(ev.frame_idx)
            center = frame_by_idx.get(ev.frame_idx)
            if center is None:
                continue
            b_idx = trace.bone_names.index(ev.bone) if ev.bone in trace.bone_names else 0
            print(f"\n  --- Event: frame {ev.frame_idx} ({ev.kind} on {ev.bone}, {ev.blame_stage}) ---")
            lo = max(0, center - window)
            hi = min(len(trace.frames) - 1, center + window)
            for k in range(lo, hi + 1):
                fr = trace.frames[k]
                mark = ">>>" if k == center else "   "
                p_ik = fr.stages[STAGE_POST_IK][b_idx][0]
                off_cm = math.hypot(fr.offset_root_pos_x, fr.offset_root_pos_y) * 100.0
                print(
                    f"  {mark} f={fr.frame_index:5d} t={fr.time_s:6.3f}s dt={fr.wall_dt*1000:5.1f}/{fr.sim_dt*1000:5.1f}ms "
                    f"clip={clip_name(fr, holstered, combat):34s}@{fr.local_frame:5.1f} rate={fr.play_rate:.2f} "
                    f"slots={fr.active_blend_slots} w0={fr.primary_slot_weight:.2f} off={off_cm:4.1f}cm "
                    f"{ev.bone}_IK=({p_ik[0]:+.3f},{p_ik[1]:+.3f},{p_ik[2]:+.3f})"
                )
            shown += 1
            if shown >= 3:
                break


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Detect pose snaps, jitter, and frame-pacing anomalies in OSF Locomotion captures.")
    ap.add_argument("capture", nargs="?", type=Path, help="Path to bones_*.bin or locomotion_*.csv")
    ap.add_argument("--latest", action="store_true", help="Analyze the most recent capture under My Games/Starfield/SFSE/Logs/OSF Locomotion")
    ap.add_argument("--top", type=int, default=15, help="Number of worst snap events to print (default: 15)")
    ap.add_argument("--window", type=int, default=3, help="Frames of +/- context to print around top events (default: 3, 0 disables)")
    ap.add_argument("--pos-kink-cm", type=float, default=2.5, help="Core bone 2nd-derivative kink threshold in cm (default: 2.5)")
    ap.add_argument("--hips-jump-cm", type=float, default=2.8, help="Core bone single-frame step threshold in cm (default: 2.8)")
    ap.add_argument("--rot-jump-deg", type=float, default=14.0, help="Core bone rotation step threshold in deg (default: 14.0)")
    ap.add_argument("--hinge-jump-deg", type=float, default=16.0, help="Joint-local hinge step threshold in deg (default: 16.0)")
    ap.add_argument("--json", dest="json_out", type=Path, help="Optional JSON report output path")
    args = ap.parse_args(argv)

    target = args.capture
    if args.latest or target is None:
        target = resolve_latest_capture(prefer_bin=True)
        if target is None:
            print("No bones_*.bin or locomotion_*.csv captures found.", file=sys.stderr)
            return 2
        print(f"Using latest capture: {target}")

    if not target.is_file():
        print(f"Capture not found: {target}", file=sys.stderr)
        return 2

    repo_root = Path(__file__).resolve().parents[1]
    holstered, combat = load_clip_catalogs(repo_root)

    trace: BoneTrace | None = None
    if target.suffix.lower() == ".csv":
        report = analyze_legacy_csv(target, holstered, hips_jump_cm=args.hips_jump_cm)
    else:
        trace = read_bone_trace(target)
        report = analyze_bone_trace(
            trace,
            holstered,
            combat,
            pos_kink_cm=args.pos_kink_cm,
            hips_jump_cm=args.hips_jump_cm,
            rot_jump_deg=args.rot_jump_deg,
            hinge_jump_deg=args.hinge_jump_deg,
        )

    print_report(report, trace, holstered, combat, top_n=args.top, window=args.window)

    if args.json_out:
        serializable = dict(report)
        serializable["events"] = [ev.__dict__ for ev in report["events"][:200]]
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(serializable, indent=2), encoding="utf-8")
        print(f"\nWrote JSON report -> {args.json_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
