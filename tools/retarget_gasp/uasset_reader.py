"""Pure-Python reader for uncooked UE 5.8 (VaultCache) USkeleton and UAnimSequence .uasset files.

Extracts:
  - FReferenceSkeleton bone names, parent indices, and FTransform3d bind poses.
  - MovieSceneControlRigParameterSection FKControlRig bone tracks
    (TransformParameterNamesAndCurves) and authored scalar curves
    (contact_l_CURVE_CONTROL, contact_r_CURVE_CONTROL, enable_warping_CURVE_CONTROL).
  - Exact conversion from Unreal left-handed Z-up centimeters (+X left, +Y forward, +Z up)
    to Starfield right-handed Z-up meters (+X right, +Y forward, +Z up).
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (x, y, z, w)


# ---------------------------------------------------------------------------
# Quaternion & vector math (right-handed Hamilton convention)
# ---------------------------------------------------------------------------

def q_norm(q: Quat) -> Quat:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    inv = 1.0 / n
    return (x * inv, y * inv, z * inv, w * inv)


def q_conj(q: Quat) -> Quat:
    return (-q[0], -q[1], -q[2], q[3])


def q_mul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return q_norm((
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ))


def q_rot(q: Quat, v: Vec3) -> Vec3:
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


def ue_rotator_deg_to_quat(roll_x: float, pitch_y: float, yaw_z: float) -> Quat:
    """Exact UE FRotator::Quaternion() formula (Roll=X, Pitch=Y, Yaw=Z in degrees)."""
    rx = math.radians(roll_x) * 0.5
    ry = math.radians(pitch_y) * 0.5
    rz = math.radians(yaw_z) * 0.5
    cr, sr = math.cos(rx), math.sin(rx)
    cp, sp = math.cos(ry), math.sin(ry)
    cy, sy = math.cos(rz), math.sin(rz)
    return q_norm((
        cr * sp * sy - sr * cp * cy,
        -cr * sp * cy - sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def ue_lh_cm_to_sf_rh_m_pos(p: Vec3) -> Vec3:
    """Unreal LH cm (+X left, +Y fwd, +Z up) -> Starfield RH m (+X right, +Y fwd, +Z up)."""
    return (-p[0] * 0.01, p[1] * 0.01, p[2] * 0.01)


def ue_lh_to_sf_rh_quat(q: Quat) -> Quat:
    """Conjugation by reflection M = diag(-1, 1, 1): M * R(q) * M = R(qx, -qy, -qz, qw)."""
    return q_norm((q[0], -q[1], -q[2], q[3]))


# ---------------------------------------------------------------------------
# UE 5.8 uncooked .uasset package parser
# ---------------------------------------------------------------------------

def _read_fstring(buf: bytes, pos: int) -> Tuple[str, int]:
    n = struct.unpack_from("<i", buf, pos)[0]
    pos += 4
    if n == 0:
        return "", pos
    if n < 0:
        byte_len = (-n) * 2
        return buf[pos:pos + byte_len].decode("utf-16le", "replace").rstrip("\x00"), pos + byte_len
    return buf[pos:pos + n].decode("utf-8", "replace").rstrip("\x00"), pos + n


def _skip_type_params(buf: bytes, pos: int) -> int:
    count = struct.unpack_from("<i", buf, pos)[0]
    pos += 4
    for _ in range(count):
        pos += 8  # FName (idx, num)
        pos = _skip_type_params(buf, pos)
    return pos


@dataclass
class UAssetPackage:
    path: Path
    data: bytes
    package_name: str
    names: List[str]
    name_to_idx: Dict[str, int]
    exports: List[Tuple[str, int, int]]  # (object_name, serial_offset, serial_size)


def load_uasset(path: str | Path) -> UAssetPackage:
    path = Path(path)
    d = path.read_bytes()
    tag, legacy, _ue3, _ue4, ue5, _lic = struct.unpack_from("<Iiiiii", d, 0)
    if tag != 0x9E2A83C1:
        raise ValueError(f"{path.name}: invalid UE package tag {tag:#x}")
    if legacy == -9:
        pos = 24 + 20 + 4  # skip header + SavedHash(20) + TotalHeaderSize(4)
        cv_count = struct.unpack_from("<I", d, pos)[0]
        pos += 4 + cv_count * 20
    elif legacy == -8:
        pos = 24
        cv_count = struct.unpack_from("<I", d, pos)[0]
        pos += 4 + cv_count * 20 + 4  # CustomVersions + TotalHeaderSize(4)
    else:
        raise ValueError(f"{path.name}: expected UE 5.x legacy=-8/-9, got {legacy} (ue5={ue5})")
    pkg_name, pos = _read_fstring(d, pos)
    pos += 4  # PackageFlags
    name_cnt, name_off = struct.unpack_from("<II", d, pos); pos += 8
    _soft_cnt, _soft_off = struct.unpack_from("<II", d, pos); pos += 8
    _loc_id, pos = _read_fstring(d, pos)
    _gath_cnt, _gath_off = struct.unpack_from("<II", d, pos); pos += 8
    exp_cnt, exp_off = struct.unpack_from("<II", d, pos); pos += 8
    _imp_cnt, _imp_off = struct.unpack_from("<II", d, pos); pos += 8

    names: List[str] = []
    p = name_off
    for _ in range(name_cnt):
        s, p = _read_fstring(d, p)
        p += 4  # NonCasePreservingHash + CasePreservingHash
        names.append(s)
    name_to_idx = {n: i for i, n in enumerate(names)}

    # Detect FObjectExport stride (112 bytes on UE 5.8).
    stride = 112
    if exp_cnt >= 2:
        _, _, _, _, _, _, _, s0, o0 = struct.unpack_from("<iiiiIIIqq", d, exp_off)
        for cand in (112, 108, 104, 116, 120):
            _, _, _, _, on1, _, _, _s1, o1 = struct.unpack_from("<iiiiIIIqq", d, exp_off + cand)
            if o1 == o0 + s0 and on1 < name_cnt:
                stride = cand
                break

    exports: List[Tuple[str, int, int]] = []
    for i in range(exp_cnt):
        off = exp_off + i * stride
        _c, _s, _t, _o, on_i, _on_n, _fl, ser_size, ser_off = struct.unpack_from("<iiiiIIIqq", d, off)
        exports.append((names[on_i], ser_off, ser_size))

    return UAssetPackage(path=path, data=d, package_name=pkg_name, names=names, name_to_idx=name_to_idx, exports=exports)


# ---------------------------------------------------------------------------
# Skeleton & Animation dataclasses
# ---------------------------------------------------------------------------

@dataclass
class UefnBone:
    name: str
    parent: int
    bind_rot_lh: Quat
    bind_pos_lh_cm: Vec3
    bind_rot_rh: Quat
    bind_pos_rh_m: Vec3


@dataclass
class UefnSkeleton:
    bones: List[UefnBone]
    name_to_idx: Dict[str, int]


def load_uefn_skeleton(path: str | Path) -> UefnSkeleton:
    pkg = load_uasset(path)
    if "root" not in pkg.name_to_idx:
        raise ValueError(f"{pkg.path.name}: missing 'root' in NameMap")
    root_pat = struct.pack("<IIi", pkg.name_to_idx["root"], 0, -1)

    for _name, ser_off, ser_size in reversed(pkg.exports):
        blob = pkg.data[ser_off:ser_off + ser_size]
        idx = blob.find(root_pat)
        if idx < 4:
            continue
        bone_cnt = struct.unpack_from("<I", blob, idx - 4)[0]
        if not (10 <= bone_cnt <= 512):
            continue
        p = idx
        infos: List[Tuple[str, int]] = []
        for _ in range(bone_cnt):
            ni, _nn, parent = struct.unpack_from("<IIi", blob, p)
            p += 12
            _export_name, p = _read_fstring(blob, p)
            infos.append((pkg.names[ni], parent))
        pose_cnt = struct.unpack_from("<I", blob, p)[0]
        p += 4
        if pose_cnt != bone_cnt:
            raise ValueError(f"{pkg.path.name}: RefBonePose count {pose_cnt} != bone count {bone_cnt}")
        bones: List[UefnBone] = []
        for i, (bname, parent) in enumerate(infos):
            qx, qy, qz, qw, tx, ty, tz, _sx, _sy, _sz = struct.unpack_from("<10d", blob, p + i * 80)
            rot_lh = q_norm((qx, qy, qz, qw))
            pos_lh = (tx, ty, tz)
            bones.append(UefnBone(
                name=bname,
                parent=parent,
                bind_rot_lh=rot_lh,
                bind_pos_lh_cm=pos_lh,
                bind_rot_rh=ue_lh_to_sf_rh_quat(rot_lh),
                bind_pos_rh_m=ue_lh_cm_to_sf_rh_m_pos(pos_lh),
            ))
        return UefnSkeleton(bones=bones, name_to_idx={b.name: i for i, b in enumerate(bones)})
    raise ValueError(f"{pkg.path.name}: FReferenceSkeleton not found")


@dataclass
class FloatChannel:
    times: Tuple[int, ...]
    values: List[float]
    default_value: float
    has_default: bool
    fps_num: int
    fps_den: int

    def sample_tick(self, tick: float, fallback: float = 0.0) -> float:
        n = len(self.times)
        if n == 0:
            return self.default_value if self.has_default else fallback
        if tick <= self.times[0]:
            return self.values[0]
        if tick >= self.times[-1]:
            return self.values[-1]
        # Fast path for exact integer uniform 0..N-1 tracks.
        it = int(tick)
        if tick == float(it) and 0 <= it < n and self.times[it] == it:
            return self.values[it]
        lo, hi = 0, n - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if self.times[mid] <= tick:
                lo = mid
            else:
                hi = mid
        t0, t1 = self.times[lo], self.times[hi]
        if t1 == t0:
            return self.values[lo]
        a = (tick - t0) / (t1 - t0)
        return self.values[lo] + (self.values[hi] - self.values[lo]) * a

    def sample_time(self, time_sec: float, fallback: float = 0.0) -> float:
        rate = (float(self.fps_num) / float(self.fps_den)) if (self.fps_num > 0 and self.fps_den > 0) else 30.0
        return self.sample_tick(time_sec * rate, fallback)


def _parse_float_channel(buf: bytes) -> FloatChannel:
    _pre, _post, t_sz, t_cnt = struct.unpack_from("<BBii", buf, 0)
    if t_sz != 4:
        raise ValueError(f"Unexpected FMovieSceneFloatChannel time elem size {t_sz}")
    times = struct.unpack_from(f"<{t_cnt}i", buf, 10)
    vp = 10 + t_cnt * 4
    v_sz, v_cnt = struct.unpack_from("<ii", buf, vp)
    vp += 8
    values = [struct.unpack_from("<f", buf, vp + i * v_sz)[0] for i in range(v_cnt)]
    tail = vp + v_cnt * v_sz
    def_val, has_def, num, den = struct.unpack_from("<fiii", buf, tail)
    return FloatChannel(times=times, values=values, default_value=def_val, has_default=bool(has_def), fps_num=num, fps_den=den)


def _parse_tagged_array_structs(
    blob: bytes, names: List[str], n2i: Dict[str, int], array_prop_name: str
) -> List[Tuple[str, Dict[str, Dict[int, FloatChannel]]]]:
    if array_prop_name not in n2i or "ArrayProperty" not in n2i:
        return []
    pat = struct.pack("<IIII", n2i[array_prop_name], 0, n2i["ArrayProperty"], 0)
    arr_pos = blob.find(pat)
    if arr_pos < 0:
        return []

    # Parse UE 5.8 ArrayProperty header cleanly.
    cur = arr_pos + 16  # past array property name (8) + "ArrayProperty" type FName (8)
    cur = _skip_type_params(blob, cur)
    arr_size = struct.unpack_from("<i", blob, cur)[0]; cur += 4
    flags = blob[cur]; cur += 1
    if flags & 0x01:
        cur += 4
    if flags & 0x02:
        cur += 16
    arr_end = cur + arr_size
    arr_cnt = struct.unpack_from("<I", blob, cur)[0]; cur += 4

    results: List[Tuple[str, Dict[str, Dict[int, FloatChannel]]]] = []
    for _ in range(arr_cnt):
        if cur >= arr_end:
            break
        param_name = ""
        chans: Dict[str, Dict[int, FloatChannel]] = {}
        while cur < arr_end:
            ni, _nn = struct.unpack_from("<II", blob, cur); cur += 8
            pname = names[ni]
            if pname == "None":
                break
            pti, _ptn = struct.unpack_from("<II", blob, cur); cur += 8
            ptname = names[pti]
            cur = _skip_type_params(blob, cur)
            psz = struct.unpack_from("<i", blob, cur)[0]; cur += 4
            pflags = blob[cur]; cur += 1
            arr_idx = 0
            if pflags & 0x01:
                arr_idx = struct.unpack_from("<i", blob, cur)[0]; cur += 4
            if pflags & 0x02:
                cur += 16
            if ptname == "NameProperty" and pname == "ParameterName":
                vi, _vn = struct.unpack_from("<II", blob, cur)
                param_name = names[vi]
            elif ptname == "StructProperty" and pname in ("Translation", "Rotation", "Scale", "ParameterCurve"):
                chans.setdefault(pname, {})[arr_idx] = _parse_float_channel(blob[cur:cur + psz])
            cur += psz
        if param_name:
            results.append((param_name, chans))
    return results


@dataclass
class GaspClip:
    name: str
    source_path: Path
    fps: float
    num_frames: int
    # Per-frame local transforms in Starfield RH meters for every bone in UefnSkeleton order:
    # local_pos_rh_m[frame][bone_idx], local_rot_rh[frame][bone_idx]
    local_pos_rh_m: List[List[Vec3]]
    local_rot_rh: List[List[Quat]]
    # Authored scalar curves (e.g. 'contact_l', 'contact_r', 'enable_warping') sampled per frame
    curves: Dict[str, List[float]] = field(default_factory=dict)
    # Authored UE 5.8 PoseSearch valid entry window [start, end) from ExcludeFromDatabase & BlockTransition notifies
    entry_window: Optional[Tuple[int, int]] = None


def _extract_pose_search_entry_window(
    pkg: UAssetPackage, stem: str, fps: float, num_frames: int
) -> Optional[Tuple[int, int]]:
    """Extracts the contiguous valid entry frame range [start, end) from UE 5.8
    AnimNotifyState_PoseSearchExcludeFromDatabase and PoseSearchBlockTransition notifies."""
    if num_frames <= 1 or fps <= 0.0:
        return None
    seq_exports = [e for e in pkg.exports if e[0] == stem]
    if not seq_exports:
        return None
    _, off, sz = seq_exports[0]
    blob = pkg.data[off:off + sz]
    n2i, names = pkg.name_to_idx, pkg.names
    if "Notifies" not in n2i:
        return None
    pos = blob.find(struct.pack("<II", n2i["Notifies"], 0))
    if pos < 0:
        return None
    cur = pos + 8
    ti, _ = struct.unpack_from("<II", blob, cur); cur += 8
    if ti >= len(names) or names[ti] != "ArrayProperty":
        return None
    cur = _skip_type_params(blob, cur)
    arr_sz = struct.unpack_from("<i", blob, cur)[0]; cur += 4
    fl = blob[cur]; cur += 1
    if fl & 0x01:
        cur += 4
    if fl & 0x02:
        cur += 16
    arr_end = cur + arr_sz
    cnt = struct.unpack_from("<I", blob, cur)[0]; cur += 4

    intervals: List[Tuple[float, float]] = []
    for _ in range(cnt):
        if cur >= arr_end:
            break
        nname = ""
        ncls = ""
        start_t: Optional[float] = None
        dur = 0.0
        while cur < arr_end:
            ni, _ = struct.unpack_from("<II", blob, cur); cur += 8
            pn = names[ni]
            if pn == "None":
                break
            pti, _ = struct.unpack_from("<II", blob, cur); cur += 8
            ptn = names[pti]
            cur = _skip_type_params(blob, cur)
            psz = struct.unpack_from("<i", blob, cur)[0]; cur += 4
            pf = blob[cur]; cur += 1
            if pf & 0x01:
                cur += 4
            if pf & 0x02:
                cur += 16
            if ptn == "NameProperty" and pn == "NotifyName":
                vi, _ = struct.unpack_from("<II", blob, cur)
                if vi < len(names):
                    nname = names[vi]
            elif ptn == "FloatProperty" and pn == "LinkValue" and psz == 4:
                start_t = struct.unpack_from("<f", blob, cur)[0]
            elif ptn == "FloatProperty" and pn == "Duration" and psz == 4:
                dur = struct.unpack_from("<f", blob, cur)[0]
            elif ptn == "ObjectProperty" and pn == "NotifyStateClass" and psz == 4:
                oi = struct.unpack_from("<i", blob, cur)[0]
                if oi > 0 and oi - 1 < len(pkg.exports):
                    ncls = pkg.exports[oi - 1][0]
            cur += psz
        if any(k in ncls or k in nname for k in ("PoseSearchExcludeFromDatabase", "PoseSearchBlockTransition")):
            t0 = start_t if start_t is not None else 0.0
            intervals.append((t0, t0 + max(0.0, dur)))

    if not intervals:
        return None

    dur_sec = float(num_frames - 1) / fps
    allowed = [True] * num_frames
    for t0, t1 in intervals:
        f0 = max(0, int(round(t0 * fps)))
        f1 = num_frames if t1 >= dur_sec - 0.5 / fps else min(num_frames, int(round(t1 * fps)))
        for f in range(f0, f1):
            allowed[f] = False

    # Pick the primary valid entry run (ignoring any 1-4 frame trailing rounding sliver at clip end).
    for i in range(num_frames):
        if allowed[i]:
            j = i
            while j < num_frames and allowed[j]:
                j += 1
            return (i, j)
    return None


def load_gasp_clip(path: str | Path, skeleton: UefnSkeleton) -> GaspClip:
    pkg = load_uasset(path)
    sec_exports = [e for e in pkg.exports if e[0] == "MovieSceneControlRigParameterSection"]
    if not sec_exports:
        raise ValueError(f"{pkg.path.name}: no MovieSceneControlRigParameterSection export found")
    _, sec_off, sec_size = sec_exports[0]
    blob = pkg.data[sec_off:sec_off + sec_size]

    transform_entries = _parse_tagged_array_structs(blob, pkg.names, pkg.name_to_idx, "TransformParameterNamesAndCurves")
    scalar_entries = _parse_tagged_array_structs(blob, pkg.names, pkg.name_to_idx, "ScalarParameterNamesAndCurves")
    if not transform_entries:
        raise ValueError(f"{pkg.path.name}: no TransformParameterNamesAndCurves found")

    # Map bone_name -> channels and determine clip duration & base fps.
    by_bone: Dict[str, Dict[str, Dict[int, FloatChannel]]] = {}
    duration_sec = 0.0
    fps = 30.0
    for param_name, chans in transform_entries:
        bone_name = param_name[:-8] if param_name.endswith("_CONTROL") else param_name
        by_bone[bone_name] = chans
        for ch_map in chans.values():
            for ch in ch_map.values():
                rate = (float(ch.fps_num) / float(ch.fps_den)) if (ch.fps_num > 0 and ch.fps_den > 0) else 30.0
                if rate <= 120.0:
                    fps = rate
                if ch.times:
                    duration_sec = max(duration_sec, float(ch.times[-1]) / rate)

    num_frames = max(1, int(round(duration_sec * fps)) + 1)

    local_pos_rh_m: List[List[Vec3]] = []
    local_rot_rh: List[List[Quat]] = []
    for f in range(num_frames):
        t_sec = float(f) / fps
        frame_pos: List[Vec3] = []
        frame_rot: List[Quat] = []
        for b in skeleton.bones:
            ch = by_bone.get(b.name)
            if ch is not None:
                tr_map = ch.get("Translation", {})
                ro_map = ch.get("Rotation", {})
                tx = tr_map[0].sample_time(t_sec, b.bind_pos_lh_cm[0]) if 0 in tr_map else b.bind_pos_lh_cm[0]
                ty = tr_map[1].sample_time(t_sec, b.bind_pos_lh_cm[1]) if 1 in tr_map else b.bind_pos_lh_cm[1]
                tz = tr_map[2].sample_time(t_sec, b.bind_pos_lh_cm[2]) if 2 in tr_map else b.bind_pos_lh_cm[2]
                rx = ro_map[0].sample_time(t_sec, 0.0) if 0 in ro_map else 0.0
                ry = ro_map[1].sample_time(t_sec, 0.0) if 1 in ro_map else 0.0
                rz = ro_map[2].sample_time(t_sec, 0.0) if 2 in ro_map else 0.0
                q_lh = ue_rotator_deg_to_quat(rx, ry, rz)
                frame_pos.append(ue_lh_cm_to_sf_rh_m_pos((tx, ty, tz)))
                frame_rot.append(ue_lh_to_sf_rh_quat(q_lh))
            else:
                frame_pos.append(b.bind_pos_rh_m)
                frame_rot.append(b.bind_rot_rh)
        local_pos_rh_m.append(frame_pos)
        local_rot_rh.append(frame_rot)

    curves: Dict[str, List[float]] = {}
    for param_name, chans in scalar_entries:
        cname = param_name
        if cname.endswith("_CURVE_CONTROL"):
            cname = cname[:-14]
        elif cname.endswith("_CONTROL"):
            cname = cname[:-8]
        pc = chans.get("ParameterCurve", {}).get(0)
        if pc is not None:
            curves[cname] = [pc.sample_time(float(f) / fps, 0.0) for f in range(num_frames)]

    entry_window = _extract_pose_search_entry_window(pkg, pkg.path.stem, fps, num_frames)

    return GaspClip(
        name=pkg.path.stem,
        source_path=pkg.path,
        fps=fps,
        num_frames=num_frames,
        local_pos_rh_m=local_pos_rh_m,
        local_rot_rh=local_rot_rh,
        curves=curves,
        entry_window=entry_window,
    )
