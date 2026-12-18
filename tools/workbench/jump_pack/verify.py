"""Offline binary readback, deterministic rebuild and rejection checks for one private pack."""
import argparse
import csv
import json
import math
import struct
import subprocess
import tempfile
from pathlib import Path

import build


def records(blob):
    entries, frames = build.split(blob)
    cursor = 0
    clips = {}
    for name, path, fps, count, offset, flags in build.ENTRY.iter_unpack(entries):
        name = name.rstrip(b"\0").decode()
        build.require(name not in clips and cursor == offset, f"duplicate or discontinuous entry: {name}")
        cursor += count
        features = frames[offset * build.STRIDE:cursor * build.STRIDE]
        build.require(all(math.isfinite(x) for x, in struct.iter_unpack("<f", features)), f"nonfinite feature: {name}")
        clips[name] = (path, fps, count, flags, build.sha(features))
    build.require(cursor * build.STRIDE == len(frames), "frame count mismatch")
    return clips


def verify(base, library, tool, output, append):
    pack = output / "Locomotion.ozzpack"
    report = json.loads((output / "pack.json").read_text())
    baseline = base.read_bytes()
    build.require(build.sha(baseline) == build.BASELINES[append], "unexpected base")
    source = records((library / "library.mmdb").read_bytes())
    with (library / "catalog.csv").open(encoding="utf-8-sig") as f:
        catalog = list(csv.DictReader(f))
    expected = []
    for row in catalog:
        name = row["name"]
        if append == "jumps":
            selected = row["family"] == "Jumps and landings"
        else:
            selected = "_Switch_" in name or "_Shuffle_" in name or (append == "ground" and row["family"] == "Sprinting")
        if selected:
            expected.append(name)
    expected.sort()
    build.require(len(expected) == {"jumps": 30, "ground": 24, "combat": 18}[append], "selection coverage")

    old = build.sections(baseline)
    result = pack.read_bytes()
    build.require(build.sha(result) == report["outputSHA256"], "manifest hash mismatch")
    sections = build.sections(result)
    build.require(sections[4:] == old[4:], "additive tables changed")
    for section, bank in [(0, "holstered"), (2, "combat")]:
        original = records(old[section])
        actual = records(sections[section])
        build.require(list(actual)[:len(original)] == list(original) and
                      all(actual[name] == entry for name, entry in original.items()), f"existing {bank} motion changed")
        build.require(sections[section + 1].startswith(old[section + 1]), f"changed {bank} Ozz archive prefix")
        if (append == "combat") == (bank == "combat"):
            build.require(list(actual)[len(original):] == expected, "new clip names or order differ")
            build.require([r["name"] for r in report[append]] == expected, "manifest names differ")
            build.require(all(actual[n] == source[n] for n in expected), "new motion features or timing differ")
            build.require((output / (bank + ".mmdb")).read_bytes() == sections[section], "loose fixture differs")
        else:
            build.require(sections[section:section + 2] == old[section:section + 2], f"untouched {bank} bank changed")
        print(f"PASS {bank}: {len(original)} existing clips preserved, {len(actual)} total, all rows finite")

    with tempfile.TemporaryDirectory(dir=output) as temp:
        scratch = Path(temp)
        repeat = scratch / "repeat"
        build.run(base, library, tool, repeat, append)
        for file in repeat.iterdir():
            if file.suffix != ".log":
                build.require(file.read_bytes() == (output / file.name).read_bytes(), f"repeat differs: {file.name}")
        print("PASS byte-identical rebuild")
        damaged = scratch / "bad.ozzpack"
        damaged.write_bytes(baseline[:-1] + bytes([baseline[-1] ^ 1]))
        invalid = scratch / "invalid.ozzpack"
        table = output / ("combat.mmdb" if append == "combat" else "holstered.mmdb")
        proc = subprocess.run([tool, damaged, library, table, invalid], capture_output=True, text=True)
        build.require(proc.returncode == 1 and "checksum mismatch" in proc.stderr and not invalid.exists(),
                      "loader did not reject bad checksum")
        print("PASS production reader rejected damaged baseline")
        (scratch / "library.mmdb").write_bytes(b"invalid")
        for input_pack, inputs, reason in [(pack, library, "wrong baseline"), (base, scratch, "expected the verified")]:
            try:
                build.run(input_pack, inputs, tool, scratch / "rejected", append)
            except ValueError as exc:
                build.require(reason in str(exc) and not (scratch / "rejected").exists(), "unexpected rejection path")
                print("PASS rejected", exc)
            else:
                raise ValueError("invalid input unexpectedly accepted")
    build.require(build.sha(base.read_bytes()) == build.BASELINES[append], "changed baseline")
    print("PASS", append, report["outputSHA256"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("base", "library", "tool", "output"):
        parser.add_argument("--" + option, type=Path, required=True)
    parser.add_argument("--append", choices=build.BASELINES, default="jumps")
    verify(**vars(parser.parse_args()))
