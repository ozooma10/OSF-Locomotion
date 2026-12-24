"""Build female animation add-on packs (.ozzpack) for OSF Locomotion.

Builds OSF_Locomotion_Female.ozzpack from Epic's GASP 5.8 vault. It covers all 568 holstered and combat slots.
Every clip takes its gait from the installed game's own female animations (female_gait.py).

Pass --carriage to steady Epic's own walk, run and idle instead (female_carriage.py). It uses no Starfield
animations and covers the holstered slots. Drawn weapons keep the standard clips, as the game's sexes share those.

Pass --styled to build the earlier female_style.py pack under the same name. It uses no Starfield animations:
Q-angle knee-pole alignment, narrower idle/walk stance, subtle pelvic obliquity, upright thoracic posture
and natural feminine arm carriage.

Add --bandai to also build OSF_Locomotion_Female_BandaiLoops.ozzpack, an experimental version of the styled pack.
Bandai Namco Research Motion Dataset 2 (CC BY-NC 4.0) `feminine` BVH mocap replaces `walk.forward` and `run.forward`.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT, GAME_ANIMATIONS
from ba2_reader import Ba2Archive
from bandai_bvh import extract_relaxed_finger_rots, load_bvh, retarget_bandai_loop
from base_slots import COMBAT, HOLSTERED, BaseClip
from female_carriage import CarriageReference
from female_gait import FemaleGait, GameReference, Skeleton
from female_style import apply_female_style_to_clip
from level_walk import LevelWalk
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


# Lose to any installed add-on, including universal packs that a sex-specific set would otherwise beat.
PACK_PRIORITY = -100


def _clip_key(spec: BaseClip, gait: bool) -> Tuple[str, bool, bool]:
    """Both sets share some clips. The last item marks those that the holstered set plays in a version of its own."""
    differs = "avoid_idle_move_" in spec.source or (gait and "_Neutral_Crouch_Idle_" in spec.source)
    return spec.source, spec.loop, differs and not spec.slot.startswith("combat.")


def _levels_gaze(source: str) -> bool:
    return "Stand_Idle_" not in source and "avoid_idle_move_" not in source


def _init_worker(vault: Path, rig: Path, work_dir: Path, micro_deltas, level: LevelWalk,
                 gait: Optional[FemaleGait]) -> None:
    global _worker
    skeleton = load_uefn_skeleton(vault / "Meshes" / "SK_UEFN_Mannequin.uasset")
    _worker = (vault, skeleton, load_starfield_rig(rig), work_dir, micro_deltas, level, gait)


def _build_clip(spec: BaseClip) -> Optional[RetargetedClip]:
    vault, uefn_sk, sf_rig, work_dir, micro_deltas, level, gait = _worker
    raw = load_gasp_clip(vault / "Animations" / spec.source, uefn_sk)
    # OSFA add-on validation requires >= 2 frames per clip (e.g. skip GASP's 1-frame stub).
    if raw.num_frames < 2:
        return None
    holstered_version = _clip_key(spec, gait is not None)[2]
    base = retarget_clip(raw, uefn_sk, sf_rig, is_loop=spec.loop, apply_gaze_leveling=_levels_gaze(spec.source))
    base = level.apply(base)
    if gait is not None:
        # The crouch idle has to meet the crouch starts and stops of its set.
        fem = gait.apply(base, "Relaxed" if holstered_version and "_Crouch_" in base.name else None)
    else:
        if holstered_version:
            apply_mesh_space_upper_body_deltas(base, micro_deltas, sf_rig)
        fem = apply_female_style_to_clip(base, sf_rig)
    if holstered_version:
        fem.name = f"{fem.name}_holstered"
    write_glb(fem, sf_rig, work_dir / "clips" / f"{fem.name}.glb")
    return fem


def main() -> int:
    ap = argparse.ArgumentParser(description="Build local female test .ozzpack add-ons for OSF Locomotion.")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--bandai-dir", type=Path, default=DEFAULT_BANDAI)
    ap.add_argument("--holstered-only", action="store_true", help="Only include the 252 holstered slots")
    look = ap.add_mutually_exclusive_group()
    look.add_argument("--carriage", action="store_true", help="Build from Epic's own loops with a steadier upper body")
    look.add_argument("--styled", action="store_true", help="Build the earlier styled pack, without the game's animations")
    ap.add_argument("--bandai", action="store_true", help="Also build the experimental Bandai-loop variant of --styled")
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1), help="Parallel retargeting processes")
    ap.add_argument("--pack-exe", type=Path, default=None, help="Path to osf-locomotion-pack.exe")
    args = ap.parse_args()

    sk_path = args.vault / "Meshes" / "SK_UEFN_Mannequin.uasset"
    if not sk_path.is_file():
        print(f"ERROR: missing UEFN skeleton {sk_path}", file=sys.stderr)
        return 1
    if not args.rig.is_file():
        print(f"ERROR: missing Starfield rig {args.rig}", file=sys.stderr)
        return 1
    if args.bandai and not args.styled:
        ap.error("--bandai needs --styled")
    if not (args.styled or args.carriage) and not GAME_ANIMATIONS.is_file():
        print(f"ERROR: missing {GAME_ANIMATIONS}; set OSF_STARFIELD_DATA to the game's Data folder", file=sys.stderr)
        return 1

    pack_exe = args.pack_exe or _find_pack_exe()
    if pack_exe is None or not pack_exe.is_file():
        print("ERROR: osf-locomotion-pack.exe not found; run `xmake build osf-locomotion-pack` first.", file=sys.stderr)
        return 1

    uefn_sk = load_uefn_skeleton(sk_path)
    sf_rig = load_starfield_rig(args.rig)
    print(f"Loaded UEFN skeleton ({len(uefn_sk.bones)} bones) and Starfield rig ({len(sf_rig.bones)} bones)")

    work_dir = args.out / "work"
    clips_dir = work_dir / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)

    def _base_loop(source: str) -> RetargetedClip:
        raw = load_gasp_clip(args.vault / "Animations" / source, uefn_sk)
        return retarget_clip(raw, uefn_sk, sf_rig, is_loop=True, apply_gaze_leveling=_levels_gaze(source))

    # Compute Neutral -> Relaxed idle upper-body style delta for holstered micro-steps.
    neutral_to_relaxed = compute_mesh_space_lean_deltas(
        *(_base_loop(f"Idle/M_{style}_Stand_Idle_Loop.uasset") for style in ("Relaxed", "Neutral")), sf_rig)
    level = LevelWalk(sf_rig, _base_loop("Walk/M_Relaxed_Walk_Loop_F.uasset"))
    gait = None
    if args.carriage:
        gait = FemaleGait(sf_rig, CarriageReference(sf_rig), _base_loop)
    elif not args.styled:
        with Ba2Archive(GAME_ANIMATIONS) as archive:
            gait = FemaleGait(sf_rig, GameReference(archive, Skeleton(sf_rig)), _base_loop)

    slot_specs = list(HOLSTERED) if args.holstered_only or args.carriage else (list(HOLSTERED) + list(COMBAT))
    # Holstered micro-steps apply upper-body delta to match Relaxed Idle while combat micro-steps keep Neutral.
    # Key built clips by _clip_key so shared clips are built once and stay unique.
    built_by_key: Dict[Tuple[str, bool, bool], RetargetedClip] = {}
    built_list: List[Tuple[RetargetedClip, str]] = []
    overrides: Dict[str, str] = {}

    unique: Dict[Tuple[str, bool, bool], BaseClip] = {}
    for spec in slot_specs:
        unique.setdefault(_clip_key(spec, gait is not None), spec)
    with ProcessPoolExecutor(args.jobs, initializer=_init_worker,
                             initargs=(args.vault, args.rig, work_dir, neutral_to_relaxed, level, gait)) as pool:
        for key, fem in zip(unique, pool.map(_build_clip, unique.values(), chunksize=4)):
            if fem is not None:
                built_by_key[key] = fem
                built_list.append((fem, f"clips/{fem.name}.glb"))
    for spec in slot_specs:
        if (fem := built_by_key.get(_clip_key(spec, gait is not None))) is not None:
            overrides[spec.slot] = fem.name

    print(f"Retargeted {len(built_list)} unique female GASP clips covering {len(overrides)} slots")

    # 1. Write female GASP pack (.mmdb + manifest + .ozzpack)
    mmdb_gasp = work_dir / "female_gasp.mmdb"
    write_mmdb(built_list, mmdb_gasp, work_dir / "female_gasp.mmdb.json")

    manifest_gasp = work_dir / "female_gasp.manifest.json"
    manifest_gasp.write_text(
        json.dumps({"id": "osf_locomotion_female", "priority": PACK_PRIORITY, "female": overrides}, indent=2),
        encoding="utf-8",
    )
    out_gasp_pack = args.out / "OSF_Locomotion_Female.ozzpack"
    _build_pack_with_exe(pack_exe, manifest_gasp, mmdb_gasp, out_gasp_pack)

    if not args.bandai:
        return 0

    # 2. Experimental Bandai Namco D2 feminine BVH loop variant (CC BY-NC 4.0)
    walk_bvh = args.bandai_dir / "dataset-2_walk_feminine_008.bvh"
    run_bvh = args.bandai_dir / "dataset-2_run_feminine_002.bvh"
    if walk_bvh.is_file() and run_bvh.is_file():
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
        # A distinct ID names the active version when comparing Packs with ComparePacks.
        manifest_hybrid.write_text(
            json.dumps({"id": "osf_locomotion_female_bandai", "priority": PACK_PRIORITY, "female": hybrid_overrides}, indent=2),
            encoding="utf-8",
        )
        out_hybrid_pack = args.out / "OSF_Locomotion_Female_BandaiLoops.ozzpack"
        _build_pack_with_exe(pack_exe, manifest_hybrid, mmdb_hybrid, out_hybrid_pack)
    else:
        print(f"ERROR: Bandai BVH files not found in {args.bandai_dir}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
