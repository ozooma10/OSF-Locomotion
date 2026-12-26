"""Build eight-way combat strafe clips, the v1 motion database and its JSON manifest.

The runtime applies these clips to the lower body while Starfield controls aiming.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Tuple

import toolkit  # noqa: F401
from bank_output import build_bank
from base_slots import COMBAT
from osf_anim.core import RetargetedClip, load_starfield_rig
from osf_anim.io import load_gasp_clip, load_uefn_skeleton, write_glb, write_mmdb
from osf_anim.modifiers import ClosedHands, StandTall
from osf_anim.paths import DEFAULT_RIG, DEFAULT_VAULT
from osf_anim.retarget import retarget_clip

DEFAULT_OUT = Path(__file__).resolve().parents[2] / "assets" / "gasp_combat"

COMBAT_CLIPS = [(c.source, c.loop) for c in COMBAT]


def main() -> int:
    ap = argparse.ArgumentParser(description="Build Starfield Combat 8-Way Strafe GLB + combat.mmdb from Epic GASP.")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--mmdb-only", action="store_true", help="Rebuild only the motion database and JSON manifest")
    args = ap.parse_args()

    sk_path = args.vault / "Meshes" / "SK_UEFN_Mannequin.uasset"
    required = [sk_path, args.rig]
    required.extend(args.vault / "Animations" / rel for rel, _ in COMBAT_CLIPS)
    outputs = ["combat.mmdb", "combat.mmdb.json"]
    if not args.mmdb_only:
        outputs.extend(f"clips/{Path(rel).stem}.glb" for rel, _ in COMBAT_CLIPS)
    return build_bank(args.out, required, outputs, lambda out: generate(args, sk_path, out), prune=not args.mmdb_only)


def generate(args: argparse.Namespace, sk_path: Path, out: Path) -> int:
    uefn_sk = load_uefn_skeleton(sk_path)
    sf_rig = load_starfield_rig(args.rig)
    print(f"Loaded UEFN skeleton ({len(uefn_sk.bones)} bones) and Starfield rig ({len(sf_rig.bones)} bones)")

    (out / "clips").mkdir()

    idle, walk = (
        retarget_clip(load_gasp_clip(args.vault / f"Animations/{rel}.uasset", uefn_sk), uefn_sk, sf_rig, is_loop=True)
        for rel in ("Idle/M_Neutral_Stand_Idle_Loop", "Walk/M_Neutral_Walk_Loop_F"))
    posture, hands = StandTall(sf_rig, idle, walk), ClosedHands(sf_rig)
    built: List[Tuple[RetargetedClip, str]] = []
    for rel_path, is_loop in COMBAT_CLIPS:
        src = args.vault / "Animations" / rel_path
        raw = load_gasp_clip(src, uefn_sk)
        ret = hands.apply(posture.apply(retarget_clip(raw, uefn_sk, sf_rig, is_loop=is_loop)))
        glb_rel = f"clips/{ret.name}.glb"
        if len(ret.name.encode("utf-8")) >= 64 or len(glb_rel.encode("utf-8")) >= 64:
            print(f"ERROR: clip name/path exceeds 63 bytes: {ret.name} / {glb_rel}", file=sys.stderr)
            return 1
        if not args.mmdb_only:
            write_glb(ret, sf_rig, out / glb_rel)
        built.append((ret, glb_rel))

    mmdb_path = out / "combat.mmdb"
    json_path = out / "combat.mmdb.json"
    write_mmdb(built, mmdb_path, json_path)
    total_frames = sum(c.num_frames for c, _ in built)
    min_fz = min(c.min_foot_z for c, _ in built)
    max_fz = max(c.max_foot_z for c, _ in built)
    print(
        f"Built {len(built)} combat clips ({total_frames} total frames) -> {mmdb_path} "
        f"({mmdb_path.stat().st_size / 1024.0:.1f} KB, footZ=[{min_fz:.3f}, {max_fz:.3f}]m)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
