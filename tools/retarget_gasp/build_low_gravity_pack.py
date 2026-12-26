"""Build the low-gravity walk and jog as a separate add-on pack (.ozzpack).

Reads the finished clips of the standard library and of a female pack, so both sexes keep their own posture. Without
a female library the pack gives everyone the same clips. Build those two first: build_holstered_set.py writes the
standard one and build_female_pack.py --carriage leaves the female one in its work folder.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

import toolkit  # noqa: F401
from base_slots import HOLSTERED
from build_female_pack import REPO_ROOT, _build_pack_with_exe, _find_pack_exe
from osf_anim.core import RetargetedClip, Skeleton, StarfieldRig, load_starfield_rig
from osf_anim.io import write_glb, write_mmdb
from osf_anim.modifiers.low_gravity import JOG, JOG_CURVE, WALK, Clip, Course, LowGravityGait
from osf_anim.paths import DEFAULT_RIG

PACK_ID = "osf_locomotion_low_gravity"
PACK_FILE = "OSF_Locomotion_Low_Gravity.ozzpack"
DEFAULT_BANK = REPO_ROOT / "assets" / "gasp_holstered" / "holstered.mmdb"
DEFAULT_FEMALE = REPO_ROOT / "build" / "female_pack" / "work" / "female_gasp.mmdb"
DEFAULT_OUT = REPO_ROOT / "build" / "low_gravity_pack"

GAITS = {"walk": WALK, "run": JOG}
COURSES = ("forward", "uphill", "downhill",
           *(f"arc.{size}.{side}" for size in ("wide", "tight", "small") for side in ("left", "right")))
STARTS = ("start.forward.left_foot", "start.forward.right_foot")
SOURCES = {clip.slot: Path(clip.source).stem for clip in HOLSTERED}


def read_clip(database: Path, name: str, skeleton: Skeleton, index: Dict[str, int]) -> Clip:
    """Read a clip from a generated library: poses from its GLB, the rest from the database."""
    data = database.read_bytes()
    _, _, clips, frames, stride, _ = struct.unpack_from("<4s5I", data)
    table = np.frombuffer(data, "<f4", frames * stride // 4, 24 + 144 * clips).reshape(frames, -1)
    for entry in range(24, 24 + 144 * clips, 144):
        found, path = (data[entry + at:entry + at + 64].split(b"\0")[0].decode() for at in (0, 64))
        if found == name:
            break
    else:
        raise ValueError(f"{database} has no clip {name}")
    fps, count, start, flags = struct.unpack_from("<f3I", data, entry + 128)
    if fps != 30:
        raise ValueError(f"{name} runs at {fps} fps instead of 30")
    is_loop = bool(flags & 1)
    kept = count - is_loop
    rows = table[start:start + kept].astype(float)

    glb = (database.parent / path).read_bytes()
    size = struct.unpack_from("<I", glb, 12)[0]
    doc, blob = json.loads(glb[20:20 + size]), glb[28 + size:]

    def track(accessor):
        spec = doc["accessors"][accessor]
        width = {"SCALAR": 1, "VEC3": 3, "VEC4": 4}[spec["type"]]
        offset = doc["bufferViews"][spec["bufferView"]]["byteOffset"]
        return np.frombuffer(blob, "<f4", spec["count"] * width, offset).reshape(-1, width).astype(float)

    pos, rot = (np.repeat(bind[None], kept, 0) for bind in (skeleton.bind_pos, skeleton.bind_rot))
    animation = doc["animations"][0]
    for channel in animation["channels"]:
        keys = track(animation["samplers"][channel["sampler"]]["output"])
        if len(keys) != 2 * count - 1:
            raise ValueError(f"{path} does not hold 60 fps keys for its {count} frames")
        target = channel["target"]
        into = pos if target["path"] == "translation" else rot
        into[:, index[doc["nodes"][target["node"]]["name"]]] = keys[::2][:kept]
    yaw_rate = rows[:, 36].mean()
    return Clip(pos, rot, contact=rows[:, 37:39].T, speed=rows[:, 35], yaw_rate=yaw_rate if abs(yaw_rate) > 1e-3 else 0.0,
                warping=rows[:, 39], entry=(flags >> 8 & 0xFFF, flags >> 20) if flags & 2 else None, is_loop=is_loop)


def make_clips(rig: StarfieldRig, database: Path, prefix: str) -> Dict[str, RetargetedClip]:
    """The 18 forward loops and 4 straight starts by slot."""
    skeleton, index = Skeleton(rig), rig.name_to_idx

    def source(slot):
        return read_clip(database, SOURCES[slot], skeleton, index)

    straight = {pace: source(f"{pace}.forward") for pace in GAITS}
    maker = LowGravityGait(rig, straight["walk"], straight["run"])
    built = {}
    for pace, gait in GAITS.items():
        for name in COURSES:
            slot = f"{pace}.{name}"
            course = (Course(straight[pace].speed.mean()) if name == "forward" else
                      maker.course(source(slot), straight[pace]))
            shape = JOG_CURVE if pace == "run" and course.yaw_rate else gait
            built[slot] = maker.loop(f"{prefix}{SOURCES[slot]}", shape, course)
        for name in STARTS:
            slot = f"{pace}.{name}"
            built[slot] = maker.start(f"{prefix}{SOURCES[slot]}", gait, source(slot))
    return built


def write_pack(sets: List[Tuple[dict, Dict[str, RetargetedClip]]], rig: StarfieldRig, out: Path, pack_exe: Path) -> Path:
    """`sets` pairs the conditions of each set with its clips by slot."""
    clips = [(clip, f"clips/{clip.name}.glb") for _, built in sets for clip in built.values()]
    for clip, path in clips:
        write_glb(clip, rig, out / path)
    write_mmdb(clips, out / "low_gravity.mmdb", out / "low_gravity.mmdb.json")
    entries = [{"when": when, "overrides": {slot: clip.name for slot, clip in built.items()}} for when, built in sets]
    manifest = out / "low_gravity.json"
    manifest.write_text(json.dumps({"id": PACK_ID, "sets": entries}, indent=2), encoding="utf-8")
    pack = out / PACK_FILE
    _build_pack_with_exe(pack_exe, manifest, out / "low_gravity.mmdb", pack)
    return pack


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--bank", type=Path, default=DEFAULT_BANK, help="holstered.mmdb of the standard library")
    ap.add_argument("--female", type=Path, help="female_gasp.mmdb in the work folder of the female pack")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--pack-exe", type=Path)
    args = ap.parse_args()

    female = args.female or (DEFAULT_FEMALE if DEFAULT_FEMALE.is_file() else None)
    pack_exe = args.pack_exe or _find_pack_exe()
    missing = [path for path in (args.rig, args.bank, female) if path and not path.is_file()]
    if missing or pack_exe is None or not pack_exe.is_file():
        print(f"ERROR: missing {', '.join(map(str, missing)) or 'osf-locomotion-pack.exe'}", file=sys.stderr)
        return 1

    rig = load_starfield_rig(args.rig)
    sets = [({"lowGravity": True}, make_clips(rig, args.bank, "Luna_"))]
    if female:
        sets.append(({"sex": "female", "lowGravity": True}, make_clips(rig, female, "Luna_Female_")))
    else:
        print("No female library. Everyone gets the standard posture.")
    for clip in (clip for _, built in sets for clip in built.values()):
        print(f"  {clip.name:44s} {clip.num_frames:3d}f | {clip.peak_root_speed:4.2f} m/s")
    pack = write_pack(sets, rig, args.out, pack_exe)
    print(f"Built {pack} ({pack.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
