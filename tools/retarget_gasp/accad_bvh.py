"""Retarget idle, walk and run loops from the ACCAD Open Motion Project's Female 1 takes.

Open Motion Project by ACCAD/The Ohio State University, CC BY 3.0.
https://accad.osu.edu/research/motion-lab/mocap-system-and-data

The BVH rest pose is a T-pose facing +Z with identity joint rotations. Bone rotations are measured
from that pose, turned to face +Y, then applied to Starfield's bind pose like the Bandai importer.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from bandai_bvh import SF_LIMB_CHILD, load_bvh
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
    v_len,
)
from uasset_reader import q_conj, q_mul, q_norm

IDENTITY: Quat = (0.0, 0.0, 0.0, 1.0)
SIDES = (("L", "Left", -1.0), ("R", "Right", 1.0))

# Starfield bone -> (source bone, source bone, blend)
SOURCE: Dict[str, Tuple[str, str, float]] = {
    "C_Hips": ("Hips", "Hips", 0.0),
    "C_Waist": ("Hips", "Spine", 0.5),
    "C_Spine": ("Spine", "Spine", 0.0),
    "C_Spine1": ("Spine", "Spine1", 0.35),
    "C_Spine2": ("Spine", "Spine1", 0.70),
    "C_Chest": ("Spine1", "Spine1", 0.0),
    "C_Neck": ("Neck", "Neck", 0.0),
    "C_Neck1": ("Neck", "Head", 0.5),
    "C_Head": ("Head", "Head", 0.0),
}
for _s, _side, _ in SIDES:
    for _sf, _src in (("Biceps", "Arm"), ("Forearm", "ForeArm"), ("Wrist", "Hand"), ("Thigh", "UpLeg"),
                      ("Calf", "Leg"), ("Foot", "Foot"), ("Toe", "ToeBase")):
        SOURCE[f"{_s}_{_sf}"] = (_side + _src, _side + _src, 0.0)


@dataclass
class Take:
    """Source motion in metres, Z up, travelling along +Y. Rotations are deltas from the rest pose."""
    fps: float
    pos: List[Dict[str, Vec3]]
    rot: List[Dict[str, Quat]]


def _align(a: Quat, b: Quat) -> Quat:
    return a if sum(x * y for x, y in zip(a, b)) >= 0.0 else (-a[0], -a[1], -a[2], -a[3])


def _forward_yaw(q: Quat) -> float:
    f = q_rot(q, (0.0, 1.0, 0.0))
    return math.atan2(-f[0], f[1])


def load_take(path: Path) -> Take:
    clip = load_bvh(path)
    root = clip.bones[0].offset_cm
    # These files store absolute root positions, so the loader's added root offset has to come out.
    offset = (root[0] * 0.01, -root[2] * 0.01, root[1] * 0.01)
    rest_inv = q_conj(q_axis_angle((1.0, 0.0, 0.0), math.pi * 0.5))
    face = q_yaw_z(math.pi)
    names = [b.name for b in clip.bones]
    return Take(
        clip.fps,
        [{n: v_sub(p, offset) for n, p in zip(names, frame)} for frame in clip.world_pos_zup_m],
        [{n: q_norm(q_mul(q_mul(q, rest_inv), face)) for n, q in zip(names, frame)} for frame in clip.world_rot_zup],
    )


def neutral_offsets(stand: Take, frame: int = 40) -> Dict[str, Quat]:
    """Corrections for uneven marker placement, measured while standing still.

    Feet become flat. The spine and head lose their sideways tilt and keep their pitch.
    """
    out = {}
    for bone in ("LeftFoot", "RightFoot", "LeftToeBase", "RightToeBase", "Spine", "Spine1", "Neck", "Head"):
        q = stand.rot[frame][bone]
        level = q_yaw_z(_forward_yaw(q))
        if not bone.startswith(("Left", "Right")):
            level = q_mul(level, q_axis_angle((1.0, 0.0, 0.0), math.asin(q_rot(q, (0.0, 1.0, 0.0))[2])))
        out[bone] = q_norm(q_mul(q_conj(q), level))
    return out


def _floor(take: Take, a: int, b: int) -> Tuple[float, float]:
    """Least-squares floor height (intercept, slope per frame) from each foot's lowest frames."""
    pts = []
    for side in ("LeftFoot", "RightFoot"):
        z = [take.pos[f][side][2] for f in range(len(take.pos))]
        for f in range(max(1, a), min(len(z) - 1, b + 1)):
            if z[f] == min(z[max(0, f - 6):f + 7]):
                pts.append((f, z[f]))
    if len(pts) < 2:
        return min(z for _, z in pts), 0.0
    mf, mz = (sum(p[i] for p in pts) / len(pts) for i in (0, 1))
    var = sum((f - mf) ** 2 for f, _ in pts)
    slope = sum((f - mf) * (z - mz) for f, z in pts) / var if var else 0.0
    return mz - slope * mf, slope


def find_loop(take: Take, first: int, last: int, periods: range) -> Tuple[int, int, float]:
    """Window whose endpoints match best in hip-relative pose and velocity. Error is RMS metres."""
    rel = [[v_sub(p, fr["Hips"]) for p in fr.values()] for fr in take.pos]
    yaw = [q_yaw_z(-_forward_yaw(fr["Hips"])) for fr in take.rot]
    rel = [[q_rot(y, p) for p in fr] for y, fr in zip(yaw, rel)]
    best = (0, 0, 1e9)
    for a in range(max(1, first), last):
        for b in (a + p for p in periods):
            if b > last or b + 1 >= len(rel):
                break
            err = 0.0
            for j in range(len(rel[a])):
                for x in range(3):
                    dv = (rel[a + 1][j][x] - rel[a - 1][j][x]) - (rel[b + 1][j][x] - rel[b - 1][j][x])
                    err += (rel[a][j][x] - rel[b][j][x]) ** 2 + 4.0 * dv * dv
            rms = math.sqrt(err / len(rel[a]))
            if rms < best[2]:
                best = (a, b, rms)
    return best


def _close(track: List, blend) -> List:
    """Spread the end-to-start difference over the loop with no slope at either end."""
    n = len(track) - 1
    return [blend(v, track[0], track[-1], (u := f / n) * u * (3.0 - 2.0 * u)) for f, v in enumerate(track)]


def _close_vec(v, start, end, w):
    return tuple(x + (s - e) * w for x, s, e in zip(v, start, end))


def _close_quat(q, start, end, w):
    return q_norm(q_mul(q_nlerp(IDENTITY, _align(q_norm(q_mul(start, q_conj(end))), IDENTITY), w), q))


def _mirror_name(name: str) -> str:
    return name.replace("Left", "Right") if "Left" in name else name.replace("Right", "Left")


def _symmetric(tracks: Dict[str, List], mirror, blend) -> Dict[str, List]:
    """Average each step with the mirrored opposite step. The loop must hold one even-length stride."""
    n = len(next(iter(tracks.values()))) - 1
    return {name: [blend(v, mirror(tracks[_mirror_name(name)][(f + n // 2) % n])) for f, v in enumerate(track)]
            for name, track in tracks.items()}


def _smooth(track: List, sigma: float) -> List:
    """Cyclic Gaussian filter. Quaternions must already share a hemisphere."""
    n, reach = len(track) - 1, math.ceil(3 * sigma)
    kernel = [(o, math.exp(-0.5 * (o / sigma) ** 2)) for o in range(-reach, reach + 1)]
    total = sum(w for _, w in kernel)
    out = [tuple(sum(w * track[(f + o) % n][i] for o, w in kernel) / total for i in range(len(track[0]))) for f in range(n)]
    out = [q_norm(v) for v in out] if len(track[0]) == 4 else out
    return out + out[:1]


def _damp(track: List, scale: float) -> List:
    """Scale motion about the mean pose. Quaternions must already share a hemisphere."""
    n, size = len(track) - 1, len(track[0])
    mean = tuple(sum(v[i] for v in track[:n]) / n for i in range(size))
    if size == 4:
        mean = q_norm(mean)
        return [q_nlerp(mean, _align(q, mean), scale) for q in track]
    return [tuple(m + (x - m) * scale for x, m in zip(v, mean)) for v in track]


def _contacts(foot: List[Vec3], speed: float, fps: float) -> List[float]:
    """A foot is planted while it is low and moving with the ground."""
    n = len(foot) - 1
    low = min(p[2] for p in foot)
    out = []
    for f in range(n + 1):
        p, q = foot[(f - 1) % n], foot[(f + 1) % n]
        slip = math.hypot(q[0] - p[0], q[1] - p[1] + 2.0 * speed / fps) * fps * 0.5
        out.append(max(0.0, min(1.0, 2.0 - slip / 0.6)) if foot[f][2] - low < 0.06 else 0.0)
    return out


def _seat(foot: List[Vec3], contact: List[float]) -> List[Vec3]:
    """Put each planted phase on the floor and spread the change across the swings."""
    n = len(foot) - 1
    planted = [c >= 0.5 for c in contact[:n]]
    if all(planted) or not any(planted):
        return foot
    first = next(f for f in range(n) if planted[f] and not planted[f - 1])
    keys = []  # (frame counted from `first`, floor height)
    run: List[float] = []
    for k in range(n + 1):
        f = (first + k) % n
        if planted[f] and k < n:
            run.append(foot[f][2])
        elif run:
            keys += [(k - len(run), min(run)), (k - 1, min(run))]
            run = []
    keys.append((keys[0][0] + n, keys[0][1]))
    out = []
    for f in range(n + 1):
        k = (f - first) % n
        (k0, z0), (k1, z1) = next(pair for pair in zip(keys, keys[1:]) if pair[0][0] <= k <= pair[1][0])
        x, y, z = foot[f]
        out.append((x, y, max(0.0, z - (z0 + (z1 - z0) * (k - k0) / max(1, k1 - k0)))))
    return out


def retarget_loop(
    take: Take,
    rig: StarfieldRig,
    window: Tuple[int, int],
    *,
    name: str,
    neutral: Dict[str, Quat],
    fingers: Dict[str, Quat],
    speed: float = 0.0,
    cadence: float = 1.0,
    arms_out: float = 0.0,
    arm_swing: float = 1.0,
    symmetric: bool = False,
    stance_out: float = 0.0,
    smooth: float = 0.0,
    sway: float = 1.0,
    torso: float = 1.0,
    planted: Optional[RetargetedClip] = None,
) -> RetargetedClip:
    """Build a seamless loop. `speed` (m/s) is reached with `cadence` first, then stride length.

    `arms_out` (degrees) clears Starfield's wider hips. `arm_swing` scales motion about the mean arm pose.
    `stance_out` (metres) widens each foot for Starfield's hips. `smooth` is a filter width in frames.
    `sway` scales all motion about the mean pose, for calmer idles.
    `torso` scales hip and chest rotation about their mean pose. The arms follow the chest and the head stays put.
    `planted` supplies stationary feet, so an idle shares its stance with the clips around it.
    """
    a, b = window
    frames = range(a, b + 1)
    last = b - a
    ix = rig.name_to_idx
    parents = [bone.parent for bone in rig.bones]
    bind = rig.world_bind_pos
    leg = sum(v_len(v_sub(bind[ix[c]], bind[ix[p]])) for p, c in (("L_Thigh", "L_Calf"), ("L_Calf", "L_Foot")))
    p0 = take.pos[a]
    scale = leg / sum(v_len(v_sub(p0[c], p0[p])) for p, c in (("LeftUpLeg", "LeftLeg"), ("LeftLeg", "LeftFoot")))
    ankle = 0.5 * (bind[ix["L_Foot"]][2] + bind[ix["R_Foot"]][2])
    com_drop = bind[ix["COM"]][2] - 0.5 * (bind[ix["L_Thigh"]][2] + bind[ix["R_Thigh"]][2])

    # Face the direction of travel, or the hips' average facing when standing.
    start, end = take.pos[a]["Hips"], take.pos[b]["Hips"]
    travel = math.hypot(end[0] - start[0], end[1] - start[1]) if speed else 0.0
    if speed:
        yaw = math.atan2(-(end[0] - start[0]), end[1] - start[1])
    else:
        ref = _forward_yaw(take.rot[a]["Hips"])
        yaw = ref + sum(wrap_angle(_forward_yaw(take.rot[f]["Hips"]) - ref) for f in frames) / len(frames)
    turn = q_yaw_z(-yaw)
    fps = take.fps * cadence
    native = travel * scale * fps / last
    stride = speed / native if speed else 1.0

    # Heading-aligned, root-relative tracks. The root moves at constant speed along +Y.
    floor, slope = _floor(take, a, b) if speed else (min(take.pos[f][s][2] for f in frames for s in ("LeftFoot", "RightFoot")), 0.0)
    if speed:
        origin = start
    else:
        mids = [0.5 * (take.pos[f]["LeftFoot"][i] + take.pos[f]["RightFoot"][i]) for i in (0, 1) for f in frames]
        origin = (sum(mids[:last + 1]) / (last + 1), sum(mids[last + 1:]) / (last + 1), 0.0)

    def place(point: Vec3, f: int) -> Vec3:
        p = q_rot(turn, (point[0] - origin[0], point[1] - origin[1], point[2] - floor - slope * f))
        return (p[0] * scale, (p[1] - travel * (f - a) / last) * scale * stride, p[2] * scale)

    points = {n: _close([place(take.pos[f][n], f) for f in frames], _close_vec)
              for n in ("LeftUpLeg", "RightUpLeg", "LeftFoot", "RightFoot")}
    needed = {n for x, y, _ in SOURCE.values() for n in (x, y)} | {"LeftShoulder", "RightShoulder"}
    deltas = {}
    for n in needed:
        track = [q_norm(q_mul(turn, take.rot[f][n])) for f in frames]
        if n in neutral:
            track = [q_norm(q_mul(q, neutral[n])) for q in track]
        for f in range(1, len(track)):
            track[f] = _align(track[f], track[f - 1])
        deltas[n] = _close(track, _close_quat)

    if symmetric:
        points = _symmetric(points, lambda p: (-p[0], p[1], p[2]),
                            lambda p, q: tuple(0.5 * (x + y) for x, y in zip(p, q)))
        deltas = _symmetric(deltas, lambda q: (q[0], -q[1], -q[2], q[3]),
                            lambda p, q: q_nlerp(p, _align(q, p), 0.5))
    if smooth:
        points = {n: _smooth(track, smooth) for n, track in points.items()}
        deltas = {n: _smooth(track, smooth) for n, track in deltas.items()}
    if sway != 1.0:
        points = {n: _damp(track, sway) for n, track in points.items()}
        deltas = {n: _damp(track, sway) for n, track in deltas.items()}
    contacts = {n: [1.0] * (last + 1) for n in ("LeftFoot", "RightFoot")}
    if speed:
        for n, sign in (("LeftFoot", -1.0), ("RightFoot", 1.0)):
            contacts[n] = _contacts(points[n], speed, fps)
            points[n] = [(p[0] + sign * stance_out, p[1], p[2]) for p in _seat(points[n], contacts[n])]
    if torso != 1.0:
        wide = deltas["Spine1"]
        deltas.update({n: _damp(deltas[n], torso) for n in ("Hips", "Spine", "Spine1")})
        carry = [q_mul(c, q_conj(w)) for c, w in zip(deltas["Spine1"], wide)]
        for _, side, _ in SIDES:
            for n in (f"{side}Shoulder", f"{side}Arm", f"{side}ForeArm", f"{side}Hand"):
                deltas[n] = [q_norm(q_mul(c, q)) for c, q in zip(carry, deltas[n])]
    chest = deltas["Spine1"]
    for _, side, sign in SIDES:
        out = q_axis_angle((0.0, 1.0, 0.0), -sign * math.radians(arms_out))
        for n in (f"{side}Arm", f"{side}ForeArm", f"{side}Hand"):
            rel = [q_norm(q_mul(q_conj(c), q)) for c, q in zip(chest, deltas[n])]
            rel = _damp([_align(q, rel[0]) for q in rel], arm_swing)
            deltas[n] = [q_norm(q_mul(c, q_mul(out, q))) for c, q in zip(chest, rel)]

    # Centre the feet on the root so she tracks straight.
    centre = sum(points[s][f][0] for s in ("LeftFoot", "RightFoot") for f in range(last + 1)) / (2 * (last + 1))

    # Starfield binds in an A-pose. Match its limbs to the source T-pose before applying deltas.
    align: Dict[str, Quat] = {}
    for s, _, sign in SIDES:
        for bone in ("Biceps", "Forearm", "Thigh", "Calf"):
            bone = f"{s}_{bone}"
            ref = (0.0, 0.0, -1.0)
            align[bone] = q_from_vectors(v_sub(bind[ix[SF_LIMB_CHILD[bone]]], bind[ix[bone]]), ref)
        d = v_sub(bind[ix[f"{s}_Toe"]], bind[ix[f"{s}_Foot"]])
        align[f"{s}_Foot"] = align[f"{s}_Toe"] = q_yaw_z(wrap_angle(math.pi * 0.5 - math.atan2(d[1], d[0])))
        align[f"{s}_Wrist"] = q_from_basis_align(
            v_sub(bind[ix[f"{s}_Middle"]], bind[ix[f"{s}_Wrist"]]),
            v_sub(bind[ix[f"{s}_Index"]], bind[ix[f"{s}_Pinky"]]),
            (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
        raise_arm = q_axis_angle((0.0, 1.0, 0.0), -sign * math.pi * 0.5)
        for bone in ("Biceps", "Forearm", "Wrist"):
            align[f"{s}_{bone}"] = q_norm(q_mul(raise_arm, align[f"{s}_{bone}"]))

    if planted is not None:
        stance_pos, stance_rot = compute_fk(parents, planted.sf_local_pos[0], planted.sf_local_rot[0])
        shift = [0.5 * (stance_pos[ix["L_Foot"]][i] + stance_pos[ix["R_Foot"]][i]) for i in (0, 1)]

    local_pos, local_rot, world = [], [], []
    drop = 0.0
    for k in range(last + 1):
        lpos = [bone.bind_pos for bone in rig.bones]
        lrot = [bone.bind_rot for bone in rig.bones]
        wrot: List[Quat] = [IDENTITY] * len(parents)
        done = [False] * len(parents)

        def resolve(i: int) -> None:
            if done[i]:
                return
            parent = parents[i]
            if parent >= 0:
                resolve(parent)
            bone = rig.bones[i].name
            target = None
            if bone in SOURCE:
                x, y, t = SOURCE[bone]
                delta = q_nlerp(deltas[x][k], _align(deltas[y][k], deltas[x][k]), t)
                target = q_mul(delta, q_mul(align.get(bone, IDENTITY), rig.world_bind_rot[i]))
            elif bone in ("L_Clavicle", "R_Clavicle"):
                # Carry the shoulder swing. The marker solve's constant droop is a property of its rig.
                n = "LeftShoulder" if bone[0] == "L" else "RightShoulder"
                chest = deltas["Spine1"]
                rel = [q_norm(q_mul(q_conj(chest[f]), deltas[n][f])) for f in (0, k)]
                swing = _align(q_norm(q_mul(rel[1], q_conj(rel[0]))), IDENTITY)
                target = q_mul(q_mul(chest[k], q_nlerp(IDENTITY, swing, 0.6)), rig.world_bind_rot[i])
            if planted is not None and bone in ("L_Foot", "R_Foot", "L_Toe", "R_Toe"):
                target = stance_rot[i]
            if target is not None:
                wrot[i] = q_norm(target)
                lrot[i] = q_norm(q_mul(q_conj(wrot[parent]), wrot[i])) if parent >= 0 else wrot[i]
            else:
                lrot[i] = fingers.get(bone, lrot[i])
                wrot[i] = q_norm(q_mul(wrot[parent], lrot[i])) if parent >= 0 else lrot[i]
            done[i] = True

        for i in range(len(parents)):
            resolve(i)

        hips = [0.5 * (points["LeftUpLeg"][k][i] + points["RightUpLeg"][k][i]) for i in range(3)]
        if planted is None:
            com = (hips[0] - centre, hips[1], ankle + hips[2] + com_drop)
            targets = [(points[n][k][0] - centre, points[n][k][1], ankle + max(0.0, points[n][k][2]))
                       for n in ("LeftFoot", "RightFoot")]
        else:
            com = (hips[0] + shift[0], hips[1] + shift[1], ankle + hips[2] + com_drop)
            targets = [stance_pos[ix[n]] for n in ("L_Foot", "R_Foot")]
        lpos[ix["COM"]] = com
        fk, _ = compute_fk(parents, lpos, lrot)
        # Centre the thighs over the captured hip joints, whatever the pelvis tilt.
        err = [0.5 * (fk[ix["L_Thigh"]][i] + fk[ix["R_Thigh"]][i]) - (com[i] - (com_drop if i == 2 else 0.0)) for i in range(3)]
        lpos[ix["COM"]] = tuple(c - e for c, e in zip(com, err))
        fk, _ = compute_fk(parents, lpos, lrot)
        for s, t in zip("LR", targets):
            hip = fk[ix[f"{s}_Thigh"]]
            reach = math.sqrt(max(0.0, (leg * 0.995) ** 2 - (hip[0] - t[0]) ** 2 - (hip[1] - t[1]) ** 2))
            drop = max(drop, hip[2] - t[2] - reach)
        local_pos.append(lpos)
        local_rot.append(lrot)
        world.append((wrot, targets))

    drop = min(drop, 0.03)
    fk_frames = []
    for k, (wrot, targets) in enumerate(world):
        c = local_pos[k][ix["COM"]]
        local_pos[k][ix["COM"]] = (c[0], c[1], c[2] - drop)
        for s, t in zip("LR", targets):
            _solve_two_bone_leg_ik(rig, parents, local_pos[k], local_rot[k], wrot,
                                   ix[f"{s}_Thigh"], ix[f"{s}_Calf"], ix[f"{s}_Foot"], t)
        if k:
            local_rot[k] = [_align(q, p) for q, p in zip(local_rot[k], local_rot[k - 1])]
        fk_frames.append(compute_fk(parents, local_pos[k], local_rot[k])[0])

    root = [(0.0, speed * k / fps, 0.0) for k in range(last + 1)]
    motion = extract_motion_features(
        fps=fps, is_loop=True, root_pos_world=root, root_yaw_world=[0.0] * (last + 1),
        left_foot=[p[ix["L_Foot"]] for p in fk_frames], right_foot=[p[ix["R_Foot"]] for p in fk_frames],
        hips=[p[ix["C_Hips"]] for p in fk_frames], ankle_z=ankle, frame_in_air=[False] * (last + 1),
        contact_l=contacts["LeftFoot"], contact_r=contacts["RightFoot"])
    print(f"  {name}: {last}f @ {fps:.1f}fps, {native:.2f} m/s native -> {speed:.2f} (stride x{stride:.2f}), "
          f"scale {scale:.3f}, pelvis lowered {drop * 100:.1f} cm")
    return RetargetedClip(
        name=name, fps=fps, num_frames=last + 1, is_loop=True, sf_local_pos=local_pos, sf_local_rot=local_rot,
        root_pos_world=root, root_yaw_world=[0.0] * (last + 1), features=motion.frames,
        min_foot_z=motion.min_foot_z, max_foot_z=motion.max_foot_z, peak_root_speed=motion.peak_root_speed,
        entry_window=None if speed else (0, 15))


def build_loops(source: Path, rig: StarfieldRig, idle: RetargetedClip, fingers: Dict[str, Quat]) -> Dict[str, RetargetedClip]:
    """Female 1 loops by animation slot. `idle` is the current female standing idle."""
    neutral = neutral_offsets(load_take(source / "Female1_A01_Stand.bvh"))

    def loop(take: str, window: Tuple[int, int], name: str, **options) -> RetargetedClip:
        return retarget_loop(load_take(source / f"Female1_{take}.bvh"), rig, window, name=name,
                             neutral=neutral, fingers=fingers, **options)

    return {
        # Slow weight shifts, toned down from a deliberate sway. The longer waiting takes include gestures.
        "idle.standing": loop("A02_Sway", (9, 312), "ACCAD_F1_Idle", planted=idle, smooth=3.0, sway=0.15, arms_out=5.0),
        # Four strides. She walks at 1.1 m/s, so raise the cadence to a brisk 126 steps a minute.
        "walk.forward": loop("B03_Walk1", (25, 175), "ACCAD_F1_Walk", speed=1.69, cadence=1.30, arms_out=3.0),
        # The only steady run is one stride near sprint pace. Calm the torso twist and arms to suit a jog.
        "run.forward": loop("C03_Run", (11, 33), "ACCAD_F1_Run", speed=3.83, cadence=0.95, symmetric=True,
                            stance_out=0.025, arms_out=-14.0, arm_swing=0.65, torso=0.45),
    }
