"""Compare the finished animation files with assets/animations.json.

OSF Animation Tools makes these files and writes the record. Nothing in this repository can generate them.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

from base_slots import COMBAT, HOLSTERED

ASSETS = Path(__file__).resolve().parents[2] / "assets"
RECORD = "animations.json"
PACKS = ("Locomotion.ozzpack", "OSF_Locomotion_Female.ozzpack")


def _clips(slots):
    return [f"clips/{Path(slot.source).stem}.glb" for slot in slots]


BANKS = {
    "gasp_holstered": ["holstered.mmdb", "holstered_leans.mmlp", "holstered_aimoffset.mmao", *_clips(HOLSTERED)],
    "gasp_combat": ["combat.mmdb", *_clips(COMBAT)],
}


def _digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def digests(assets, what):
    """One digest per pack or loose library. A library's covers the order, names and bytes of its files."""
    if what == "packs":
        return {f"packs/{name}": _digest(assets / "packs" / name) for name in PACKS}
    return {bank: hashlib.sha256("".join(f"{name} {_digest(assets / bank / name)}\n" for name in files).encode()).hexdigest()
            for bank, files in BANKS.items()}


def record(assets):
    data = digests(assets, "clips") | digests(assets, "packs")
    (assets / RECORD).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8", newline="\n")


def check(assets, what):
    approved = json.loads((assets / RECORD).read_text(encoding="utf-8"))
    changed = [name for name, digest in digests(assets, what).items() if approved.get(name) != digest]
    if changed:
        raise ValueError(f"{', '.join(changed)} in {assets} differs from {RECORD}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=("clips", "packs"), help="loose clips of the daily build or the release packs")
    args = parser.parse_args()
    try:
        check(ASSETS, args.what)
    except (OSError, ValueError) as error:
        print(f"The finished animations cannot be used. {error}", file=sys.stderr)
        print("Run recipes/locomotion/build.py in OSF Animation Tools, or copy assets/packs and assets/gasp_* from a PC "
              "that has them.", file=sys.stderr)
        return 1
    print(f"Verified the finished {args.what}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
