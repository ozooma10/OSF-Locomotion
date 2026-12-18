"""Append private motion-lab clips to a verified baseline in a separate output folder."""
import argparse
import csv
import hashlib
import json
import struct
import subprocess
import tempfile
from pathlib import Path

BASE_SHA = "1f76e585b7237c50707c1d7fde0410b666b3b3a5a53911c29ca703a20e57f0a0"
JUMP_SHA = "caa0f17b901ccdd1d0d74410346c1bc2b571ce131160e774a2f6f3b133b46598"
GROUND_SHA = "97f9c6e1df0d72e762b21c2371347dabe121f22c8703d818f3915fc3454032ba"
BASELINES = {"jumps": BASE_SHA, "ground": JUMP_SHA, "combat": GROUND_SHA}
LIBRARY_SHA = "1782821cdbb3d48f82c2b04d5a89d5ae02d27605ae2b2a47d4b4baa22dee14b0"
CATALOG_SHA = "a37bd160e1f943e7bab02ba5f9a860ff4f7271e5c7f14fa8fbce0a303cb8dac6"
PACK = struct.Struct("<Q4sI6I")
DB = struct.Struct("<4s5I")
ENTRY = struct.Struct("<64s64sfIII")
STRIDE = 164


def sha(data):
    return hashlib.sha256(data).hexdigest()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def sections(data):
    _, magic, version, *sizes = PACK.unpack_from(data)
    require((magic, version) == (b"OSFL", 1) and PACK.size + sum(sizes) == len(data), "pack layout")
    offset = PACK.size
    result = []
    for size in sizes:
        result.append(data[offset:offset + size])
        offset += size
    return result


def split(data):
    magic, version, count, frames, stride, reserved = DB.unpack_from(data)
    require((magic, version, stride, reserved) == (b"MMDB", 3, STRIDE, 0), "database layout")
    offset = DB.size + count * ENTRY.size
    require(offset + frames * stride == len(data), "database length")
    return data[DB.size:offset], data[offset:]


def jump_names():
    names = set()
    for direction in ("B", "LL", "RL"):
        prefix = "M_Relaxed_Jump_" + direction
        stand = "M_Relaxed_Jump_" + ("LR" if direction == "LL" else direction)
        for foot in ("Lfoot", "Rfoot"):
            names.add(f"{prefix}_Start_{foot}")
            for impact in ("Heavy", "Light"):
                names.add(f"{stand}_Land_Stand_{impact}_{foot}")
        for gait in ("Walk", "Run"):
            for impact in ("Heavy", "Light"):
                names.add(f"{prefix}_Land_{gait}_{impact}")
    return sorted(names)


def ground_names(*, combat=False):
    names = {"M_Neutral_Sprint_Loop_F_L_20", "M_Neutral_Sprint_Loop_F_R_20"}
    for foot in ("Lfoot", "Rfoot"):
        names.add(f"M_Neutral_Walk_Shuffle_F_RFF_to_LFF_{foot}")
        for turn in ("FL_FR", "FR_FL"):
            names.add(f"M_Neutral_Sprint_Diamond_{turn}_{foot}")
        for gait in ("Run", "Walk"):
            for before, after in (("LR", "LL"), ("RR", "RL")):
                names.add(f"M_Neutral_{gait}_Shuffle_{before}_to_{after}_{foot}")
                names.add(f"M_Relaxed_{gait}_Switch_{before}_{after}_{foot}")
    return sorted(n for n in names if not combat or "_Sprint_" not in n)


def merge(original, library, names):
    data = (library / "library.mmdb").read_bytes()
    catalog = library / "catalog.csv"
    require(sha(data) == LIBRARY_SHA and sha(catalog.read_bytes()) == CATALOG_SHA, "expected the verified motion lab bake")
    source, frames = split(data)
    lookup = {r[0].rstrip(b"\0").decode(): r for r in ENTRY.iter_unpack(source)}
    with catalog.open(encoding="utf-8-sig") as file:
        hashes = {r["name"]: r["glbSHA256"] for r in csv.DictReader(file)}
    entries, poses = map(bytearray, split(original))
    manifest = []
    for name in names:
        raw, path, fps, count, offset, flags = lookup[name]
        glb = f"clips/{name}.glb"
        require(path.rstrip(b"\0").decode() == glb and sha((library / glb).read_bytes()) == hashes[name], f"GLB mismatch: {name}")
        start, end = (flags >> 8) & 4095, flags >> 20
        is_loop = "_Loop_" in name
        window = [start, end] if flags & 2 else None
        require(fps == 30 and bool(flags & 1) == is_loop, f"invalid rate or loop: {name}")
        require((0 <= start < end <= count) if window else (not start and not end and "_Jump_" not in name),
                f"invalid entry window: {name}")
        index = len(entries) // ENTRY.size
        base = len(poses) // STRIDE
        manifest.append(dict(index=index, name=name, glb=glb, fps=fps, frames=count, startFrame=base,
                             entryWindow=window, glbSHA256=hashes[name]))
        if "_Jump_" not in name:
            manifest[-1]["isLoop"] = is_loop
        entries.extend(ENTRY.pack(raw, path, fps, count, base, flags))
        poses.extend(frames[offset * STRIDE:(offset + count) * STRIDE])
    header = DB.pack(b"MMDB", 3, len(entries) // ENTRY.size, len(poses) // STRIDE, STRIDE, 0)
    return header + entries + poses, manifest


def run(base, library, tool, output, append='jumps'):
    source = base.read_bytes()
    require(sha(source) == BASELINES[append], f"wrong baseline for {append}")
    original = sections(source)
    combat = append == "combat"
    section = 2 if combat else 0
    names = jump_names() if append == "jumps" else ground_names(combat=combat)
    db, additions = merge(original[section], library, names)
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        stage = Path(tmp)
        table = stage / ("combat.mmdb" if combat else "holstered.mmdb")
        table.write_bytes(db)
        pack = stage / "Locomotion.ozzpack"
        proc = subprocess.run([tool, base, library, table, pack], stdin=subprocess.DEVNULL,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        (output / "loader.log").write_text(proc.stdout, encoding="utf8")
        print(proc.stdout, end="")
        proc.check_returncode()
        result = pack.read_bytes()
        parts = sections(result)
        require(parts[:section] == original[:section] and parts[section+2:] == original[section+2:],
                "untouched pack sections changed")
        require(parts[section] == db and parts[section+1].startswith(original[section+1]), "bank data changed")
        require(all(a.startswith(b) for a, b in zip(split(db), split(original[section]))), "original MMDB records changed")
        require(sha(base.read_bytes()) == BASELINES[append], "baseline changed during build")
        report = dict(rc4=BASE_SHA, library=LIBRARY_SHA, outputSHA256=sha(result), mmdbSHA256=sha(db),
                      holsteredCount=DB.unpack_from(parts[0])[2], combatCount=DB.unpack_from(parts[2])[2],
                      originalBanksPreserved=True, holsteredFrames=DB.unpack_from(parts[0])[3], loaderVerified=True)
        report[append] = additions
        if append != "jumps":
            report["previousSHA256"] = BASELINES[append]
        files = [table]
        if combat:
            report["combatFrames"] = DB.unpack_from(db)[3]
            report["holsteredSHA256"] = sha(parts[0])
            holstered = stage / "holstered.mmdb"
            holstered.write_bytes(parts[0])
            files.append(holstered)
        manifest = stage / "pack.json"
        manifest.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
        for file in (*files, manifest, pack):
            dest = output / file.name
            if dest.exists():
                require(dest.read_bytes() == file.read_bytes(), f"refusing to overwrite {dest}")
        for file in (*files, manifest, pack):
            dest = output / file.name
            if not dest.exists():
                file.rename(dest)
        print("Verified", output / pack.name, sha(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("base", "library", "tool", "output"):
        parser.add_argument("--" + option, type=Path, required=True)
    parser.add_argument("--append", choices=BASELINES, default="jumps")
    run(**vars(parser.parse_args()))
