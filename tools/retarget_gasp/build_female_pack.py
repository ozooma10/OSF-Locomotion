"""Build female animation add-on packs (.ozzpack) for OSF Locomotion.

Builds two local comparison packs from Epic's GASP 5.8 vault + optional Bandai Namco Research
Motion Dataset 2 (CC BY-NC 4.0) BVH overrides:

  1. OSF_Locomotion_Female.ozzpack
     Full 566-slot (Holstered + Combat) female-retargeted GASP set with Bandai-calibrated
     Q-angle knee-pole alignment, narrower idle/walk stance, subtle pelvic obliquity,
     upright thoracic posture, and natural feminine arm carriage.

  2. OSF_Locomotion_Female_BandaiLoops.ozzpack (when --bandai-dir is present)
     Same 566-slot female-retargeted base with direct Bandai Namco Dataset-2 `feminine` BVH
     mocap overriding `walk.forward` and `run.forward` for side-by-side in-game A/B testing.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from bandai_bvh import extract_relaxed_finger_rots, load_bvh, retarget_bandai_loop
from base_slots import COMBAT, HOLSTERED
from female_style import FemaleStyleConfig, apply_female_style_to_clip, retarget_gasp_female_clip
from retarget_starfield import (
    RetargetedClip,
    apply_mesh_space_upper_body_deltas,
    compute_mesh_space_lean_deltas,
    load_starfield_rig,
    retarget_clip,
    write_glb,
    write_mmdb,
)
from uasset_reader import load_gasp_clip, load_uefn_skeleton

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO_ROOT / "build" / "female_pack"
DEFAULT_BANDAI = (
    REPO_ROOT
    / "build"
    / "third_party"
    / "bandai-namco-motion"
    / "dataset"
    / "Bandai-Namco-Research-Motiondataset-2"
    / "data"
)


def _find_pack_exe() -> Optional[Path]:
    candidates = [
        REPO_ROOT / "build" / "windows" / "x64" / "releasedbg" / "osf-locomotion-pack.exe",
        REPO_ROOT / "build" / "windows" / "x64" / "release" / "osf-locomotion-pack.exe",
        REPO_ROOT / "build" / "windows" / "x64" / "debug" / "osf-locomotion-pack.exe",
    ]
    return next((p for p in candidates if p.is_file()), None)


def _build_pack_with_exe(
    pack_exe: Path,
    manifest_path: Path,
    mmdb_path: Path,
    out_pack: Path,
) -> None:
    res = subprocess.run(
        [str(pack_exe), "--addon", str(manifest_path), str(mmdb_path), str(out_pack)],
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        raise RuntimeError(f"osf-locomotion-pack failed ({res.returncode}):\n{res.stdout}\n{res.stderr}")
    print(res.stdout.strip())


def main() -> int:
    ap = argparse.ArgumentParser(description="Build local female test .ozzpack add-ons for OSF Locomotion.")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--bandai-dir", type=Path, default=DEFAULT_BANDAI)
    ap.add_argument("--holstered-only", action="store_true", help="Only include the 252 holstered slots")
    ap.add_argument("--skip-bandai", action="store_true", help="Skip building the Bandai-loop hybrid variant")
    ap.add_argument("--pack-exe", type=Path, default=None, help="Path to osf-locomotion-pack.exe")
    args = ap.parse_args()

    sk_path = args.vault / "Meshes" / "SK_UEFN_Mannequin.uasset"
    if not sk_path.is_file():
        print(f"ERROR: missing UEFN skeleton {sk_path}", file=sys.stderr)
        return 1
    if not args.rig.is_file():
        print(f"ERROR: missing Starfield rig {args.rig}", file=sys.stderr)
        return 1

    pack_exe = args.pack_exe or _find_pack_exe()
    if pack_exe is None or not pack_exe.is_file():
        print("ERROR: osf-locomotion-pack.exe not found; run `xmake build osf-locomotion-pack` first.", file=sys.stderr)
        return 1

    uefn_sk = load_uefn_skeleton(sk_path)
    sf_rig = load_starfield_rig(args.rig)
    cfg = FemaleStyleConfig()
    print(f"Loaded UEFN skeleton ({len(uefn_sk.bones)} bones) and Starfield rig ({len(sf_rig.bones)} bones)")

    work_dir = args.out / "work"
    clips_dir = work_dir / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)

    # Compute Neutral -> Relaxed idle upper-body style delta for holstered micro-steps.
    def _idle_base(style: str) -> RetargetedClip:
        src = args.vault / f"Animations/Idle/M_{style}_Stand_Idle_Loop.uasset"
        return retarget_clip(
            load_gasp_clip(src, uefn_sk),
            uefn_sk,
            sf_rig,
            is_loop=True,
            apply_gaze_leveling=False,
            apply_arm_clearance=False,
        )

    neutral_to_relaxed = compute_mesh_space_lean_deltas(_idle_base("Relaxed"), _idle_base("Neutral"), sf_rig)

    slot_specs = list(HOLSTERED) if args.holstered_only else (list(HOLSTERED) + list(COMBAT))
    # Holstered micro-steps apply upper-body delta to match Relaxed Idle while combat micro-steps keep Neutral.
    # Key built clips by (source, loop, is_holstered_micro) so shared clips are built once and stay unique.
    built_by_key: Dict[Tuple[str, bool, bool], RetargetedClip] = {}
    built_list: List[Tuple[RetargetedClip, str]] = []
    overrides: Dict[str, str] = {}

    for spec in slot_specs:
        is_holstered_micro = (not spec.slot.startswith("combat.")) and ("avoid_idle_move_" in spec.source)
        key = (spec.source, spec.loop, is_holstered_micro)
        if key not in built_by_key:
            src = args.vault / "Animations" / spec.source
            raw = load_gasp_clip(src, uefn_sk)
            # OSFA add-on validation requires >= 2 frames per clip (e.g. skip GASP's 1-frame stub).
            if raw.num_frames < 2:
                continue
            is_stand_idle = ("Stand_Idle_" in spec.source)
            is_avoid_micro = ("avoid_idle_move_" in spec.source)
            base = retarget_clip(
                raw,
                uefn_sk,
                sf_rig,
                is_loop=spec.loop,
                apply_gaze_leveling=not (is_stand_idle or is_avoid_micro),
                apply_arm_clearance=False,
            )
            if is_holstered_micro:
                apply_mesh_space_upper_body_deltas(base, neutral_to_relaxed, sf_rig)
            fem = apply_female_style_to_clip(base, sf_rig, cfg=cfg)
            if is_holstered_micro:
                fem.name = f"{fem.name}_holstered"
            glb_rel = f"clips/{fem.name}.glb"
            write_glb(fem, sf_rig, work_dir / glb_rel)
            built_by_key[key] = fem
            built_list.append((fem, glb_rel))
        overrides[spec.slot] = built_by_key[key].name

    print(f"Retargeted {len(built_list)} unique female GASP clips covering {len(overrides)} slots")

    # 1. Write female GASP pack (.mmdb + manifest + .ozzpack)
    mmdb_gasp = work_dir / "female_gasp.mmdb"
    write_mmdb(built_list, mmdb_gasp, work_dir / "female_gasp.mmdb.json")

    manifest_gasp = work_dir / "female_gasp.manifest.json"
    manifest_gasp.write_text(
        json.dumps({"id": "osf_locomotion_female", "female": overrides}, indent=2),
        encoding="utf-8",
    )
    out_gasp_pack = args.out / "OSF_Locomotion_Female.ozzpack"
    _build_pack_with_exe(pack_exe, manifest_gasp, mmdb_gasp, out_gasp_pack)

    # 2. Optional Bandai Namco D2 feminine BVH loop hybrid variant (CC BY-NC 4.0)
    walk_bvh = args.bandai_dir / "dataset-2_walk_feminine_008.bvh"
    run_bvh = args.bandai_dir / "dataset-2_run_feminine_002.bvh"
    if not args.skip_bandai and walk_bvh.is_file() and run_bvh.is_file():
        idle_key = ("Idle/M_Relaxed_Stand_Idle_Loop.uasset", True, False)
        fingers = extract_relaxed_finger_rots(built_by_key[idle_key], sf_rig)

        bandai_walk = retarget_bandai_loop(
            load_bvh(walk_bvh),
            sf_rig,
            clip_name="Bandai_D2_Walk_Feminine_008",
            frame_range=(132, 164),
            relaxed_finger_rots=fingers,
            target_speed_mps=1.69,
        )
        bandai_run = retarget_bandai_loop(
            load_bvh(run_bvh),
            sf_rig,
            clip_name="Bandai_D2_Run_Feminine_002",
            frame_range=(33, 56),
            relaxed_finger_rots=fingers,
            target_speed_mps=3.45,
        )
        hybrid_list = list(built_list)
        for rc in (bandai_walk, bandai_run):
            glb_rel = f"clips/{rc.name}.glb"
            write_glb(rc, sf_rig, work_dir / glb_rel)
            hybrid_list.append((rc, glb_rel))
            print(
                f"  Bandai override: {rc.name:30s} {rc.num_frames:2d}f @ {rc.fps:5.2f}fps "
                f"| peakSpd={rc.peak_root_speed:4.2f} m/s | minFootZ={rc.min_foot_z:.4f}m"
            )

        mmdb_hybrid = work_dir / "female_bandai_hybrid.mmdb"
        write_mmdb(hybrid_list, mmdb_hybrid, work_dir / "female_bandai_hybrid.mmdb.json")

        hybrid_overrides = dict(overrides)
        hybrid_overrides["walk.forward"] = bandai_walk.name
        hybrid_overrides["run.forward"] = bandai_run.name
        manifest_hybrid = work_dir / "female_bandai_hybrid.manifest.json"
        # Use same pack ID so the user can swap either file into Packs/ cleanly without ID conflicts.
        manifest_hybrid.write_text(
            json.dumps({"id": "osf_locomotion_female", "female": hybrid_overrides}, indent=2),
            encoding="utf-8",
        )
        out_hybrid_pack = args.out / "OSF_Locomotion_Female_BandaiLoops.ozzpack"
        _build_pack_with_exe(pack_exe, manifest_hybrid, mmdb_hybrid, out_hybrid_pack)
    else:
        print("Skipping Bandai Namco hybrid variant (BVH files not present or --skip-bandai set).")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
