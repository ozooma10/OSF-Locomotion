"""Check loose banks before installation. Repair only generated, untracked files."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import sys

from bank_output import build_bank
from base_slots import COMBAT, HOLSTERED

PIPELINE = Path(__file__).resolve().parent
ASSETS = PIPELINE.parents[1] / "assets"
BANKS = {"holstered": HOLSTERED, "combat": COMBAT}
HEADER = struct.Struct("<4sIIIII")
ENTRY = struct.Struct("<64s64sfIII")


def check_bank(folder, bank, slots, manifest):
    """Check the actual MMDB and files. A current JSON manifest alone proves nothing."""
    path = folder / f"{bank}.mmdb"
    with path.open("rb") as stream:
        magic, version, count, frames, stride, _ = HEADER.unpack(stream.read(HEADER.size))
        if (magic, version, count, frames, stride) != (
                b"MMDB", 1, len(slots), manifest["totalFrames"], manifest["frameStrideBytes"]):
            raise ValueError(f"{path} expected {len(slots)} clips and {manifest['totalFrames']} frames, found {count} and {frames}")
        if path.stat().st_size != HEADER.size + count * ENTRY.size + frames * stride:
            raise ValueError(f"wrong length for {path}")
        for index, (slot, clip) in enumerate(zip(slots, manifest["clips"], strict=True)):
            name, glb, _, length, start, flags = ENTRY.unpack(stream.read(ENTRY.size))
            stem = Path(slot.source).stem
            rel = f"clips/{stem}.glb"
            expected = (stem, rel, slot.loop)
            actual = (name.rstrip(b"\0").decode("ascii"), glb.rstrip(b"\0").decode("ascii"), bool(flags & 1))
            if actual != expected or (clip["name"], clip["glb"], clip["isLoop"]) != expected or (
                    length, start) != (clip["frames"], clip["startFrame"]):
                raise ValueError(f"{path} clip {index} does not match {slot.slot}")
            if not (folder / rel).is_file() or not (folder / rel).stat().st_size:
                raise ValueError(f"missing or empty {folder / rel}")


def ensure_bank(folder, bank, slots, options, *, repair=False, force=False, newer_than=0):
    manifest = json.loads((folder / f"{bank}.mmdb.json").read_text(encoding="utf-8"))
    if not force:
        try:
            check_bank(folder, bank, slots, manifest)
            if (folder / f"{bank}.mmdb").stat().st_mtime_ns >= newer_than:
                return
            print(f"{bank} predates the retarget pipeline")
        except (OSError, ValueError, struct.error) as error:
            if not repair:
                raise
            print(error)

    def generate(stage):
        builder = PIPELINE / f"build_{bank}_set.py"
        result = subprocess.run([sys.executable, "-B", builder, "--out", stage, *options], check=False)
        if result.returncode:
            return result.returncode
        check_bank(stage, bank, slots, manifest)
        return 0

    files = [f"{bank}.mmdb", *(f"clips/{Path(slot.source).stem}.glb" for slot in slots)]
    if build_bank(folder, [], files, generate):
        raise ValueError(f"could not rebuild {bank}")


def builder_sources():
    """Everything that shapes the clips. Without the toolkit only the recipes here count, and nothing can be rebuilt."""
    yield from (path for path in PIPELINE.glob("*.py")
                if not path.name.startswith("test_") and path.name != "dev_banks.py")
    try:
        from toolkit import PACKAGE
    except ImportError:
        return
    for part in ("core", "io", "retarget", "modifiers"):
        yield from (PACKAGE / part).glob("*.py")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repair", action="store_true", help="rebuild missing, stale or incomplete banks")
    parser.add_argument("--force", action="store_true", help="regenerate both banks")
    parser.add_argument("--vault")
    parser.add_argument("--rig")
    args = parser.parse_args()
    options = []
    if args.vault:
        options.extend(["--vault", args.vault])
    if args.rig:
        options.extend(["--rig", args.rig])
    newest = max(path.stat().st_mtime_ns for path in builder_sources()) if args.repair else 0
    try:
        for bank, slots in BANKS.items():
            ensure_bank(ASSETS / f"gasp_{bank}", bank, slots, options, repair=args.repair,
                        force=args.force, newer_than=newest)
    except (OSError, ValueError, KeyError, struct.error) as error:
        print(f"Loose motion banks failed validation. {error}", file=sys.stderr)
        print("Run python tools/retarget_gasp/dev_banks.py --repair", file=sys.stderr)
        return 1
    print("Verified both loose locomotion banks")
    return 0


if __name__ == "__main__":
    sys.exit(main())
