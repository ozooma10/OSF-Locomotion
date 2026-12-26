"""Build an add-on with ACCAD Female 1 idle, walk and run loops for comparison with the female pack.

Extract Female1_bvh.zip from https://accad.osu.edu/research/motion-lab/mocap-system-and-data into
build/third_party/accad-female1. The motion is CC BY 3.0 and needs credit wherever the pack ships.

Every other slot falls through to OSF_Locomotion_Female.ozzpack, so install both together.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import toolkit  # noqa: F401
from build_female_pack import PACK_PRIORITY, REPO_ROOT, _build_pack_with_exe, _find_pack_exe
from osf_anim.core import load_starfield_rig
from osf_anim.io import load_gasp_clip, load_uefn_skeleton, write_glb, write_mmdb
from osf_anim.modifiers import retarget_gasp_female_clip
from osf_anim.paths import DEFAULT_RIG, DEFAULT_VAULT
from osf_anim.retarget import build_accad_loops, extract_relaxed_finger_rots


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=REPO_ROOT / "build/third_party/accad-female1")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=REPO_ROOT / "build/accad_pack")
    args = ap.parse_args()
    pack_exe = _find_pack_exe()
    if pack_exe is None:
        ap.error("run `xmake build osf-locomotion-pack` first")

    rig = load_starfield_rig(args.rig)
    skeleton = load_uefn_skeleton(args.vault / "Meshes/SK_UEFN_Mannequin.uasset")
    raw = load_gasp_clip(args.vault / "Animations/Idle/M_Relaxed_Stand_Idle_Loop.uasset", skeleton)
    idle = retarget_gasp_female_clip(raw, skeleton, rig, is_loop=True, apply_gaze_leveling=False)
    loops = build_accad_loops(args.source, rig, idle, extract_relaxed_finger_rots(idle, rig))

    (args.out / "clips").mkdir(parents=True, exist_ok=True)
    for clip in loops.values():
        write_glb(clip, rig, args.out / "clips" / f"{clip.name}.glb")
    database = args.out / "accad.mmdb"
    write_mmdb([(clip, f"clips/{clip.name}.glb") for clip in loops.values()], database, args.out / "accad.mmdb.json")
    manifest = args.out / "accad.manifest.json"
    manifest.write_text(json.dumps({
        "id": "osf_locomotion_female_accad", "priority": PACK_PRIORITY + 10,
        "female": {slot: clip.name for slot, clip in loops.items()},
    }, indent=2), encoding="utf-8")
    _build_pack_with_exe(pack_exe, manifest, database, args.out / "OSF_Locomotion_Female_ACCAD.ozzpack")


if __name__ == "__main__":
    main()
