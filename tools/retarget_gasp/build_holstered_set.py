"""Build holstered movement clips, the v1 motion database and its JSON manifest.

A full build also writes holstered_leans.mmlp and holstered_aimoffset.mmao.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Tuple

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from bank_output import build_bank
from base_slots import HOLSTERED
from closed_hands import ClosedHands
from female_gait import LOOPS
from idle_stance import IdleStance
from level_walk import LevelWalk
from retarget_starfield import (
    AIM_OFFSET_PITCH_DEGS,
    AIM_OFFSET_STANCES,
    AIM_OFFSET_YAW_DEGS,
    LEAN_POSE_SLOTS,
    RetargetedClip,
    aim_offset_pose_filename,
    apply_mesh_space_upper_body_deltas,
    compute_mesh_space_lean_deltas,
    load_starfield_rig,
    retarget_clip,
    write_aim_offset_mmao,
    write_glb,
    write_lean_poses_mmlp,
    write_mmdb,
)
from stand_tall import StandTall
from uasset_reader import load_gasp_clip, load_uefn_skeleton

DEFAULT_OUT = Path(__file__).resolve().parents[2] / "assets" / "gasp_holstered"

HOLSTERED_CLIPS = [(c.source, c.loop) for c in HOLSTERED]
WALK = "Walk/M_Relaxed_Walk_Loop_F"


# UE 5.8 GASP AAT_RotationOffsetMeshSpace additive lean pose sets (BS_Relaxed_{Walk,Run}_Leans).
HOLSTERED_LEAN_SETS = (
    (
        "Walk",
        "Poses/M_Relaxed_Walk_Pose_Lean_Base.uasset",
        {
            "Walk_L": "Poses/M_Relaxed_Walk_Pose_Lean_L.uasset",
            "Walk_R": "Poses/M_Relaxed_Walk_Pose_Lean_R.uasset",
            "Walk_F": "Poses/M_Relaxed_Walk_Pose_Lean_F.uasset",
            "Walk_B": "Poses/M_Relaxed_Walk_Pose_Lean_B.uasset",
        },
    ),
    (
        "Run",
        "Poses/M_Relaxed_Run_Pose_Lean_Base.uasset",
        {
            "Run_L": "Poses/M_Relaxed_Run_Pose_Lean_L.uasset",
            "Run_R": "Poses/M_Relaxed_Run_Pose_Lean_R.uasset",
            "Run_F": "Poses/M_Relaxed_Run_Pose_Lean_F.uasset",
            "Run_B": "Poses/M_Relaxed_Run_Pose_Lean_B.uasset",
        },
    ),
)


def build_lean_library(vault: Path, uefn_sk, sf_rig, out_mmlp: Path) -> bool:
    pose_deltas = {}
    for gait, base_rel, dirs in HOLSTERED_LEAN_SETS:
        base_path = vault / "Animations" / base_rel
        if not base_path.is_file():
            print(f"ERROR: missing lean base {base_path}", file=sys.stderr)
            return False
        base_sf = retarget_clip(load_gasp_clip(base_path, uefn_sk), uefn_sk, sf_rig, is_loop=False)
        for slot_name, pose_rel in dirs.items():
            pose_path = vault / "Animations" / pose_rel
            if not pose_path.is_file():
                print(f"ERROR: missing lean pose {pose_path}", file=sys.stderr)
                return False
            pose_sf = retarget_clip(load_gasp_clip(pose_path, uefn_sk), uefn_sk, sf_rig, is_loop=False)
            pose_deltas[slot_name] = compute_mesh_space_lean_deltas(pose_sf, base_sf, sf_rig)
    write_lean_poses_mmlp(pose_deltas, out_mmlp)
    print(
        f"Built {len(LEAN_POSE_SLOTS)} additive lean poses -> {out_mmlp} "
        f"({out_mmlp.stat().st_size} bytes)"
    )
    return True


def build_aim_offset_library(vault: Path, uefn_sk, sf_rig, out_mmao: Path) -> bool:
    ao_dir = vault / "Animations" / "AimOffset"
    grid_deltas = {}
    for stance in AIM_OFFSET_STANCES:
        center_path = ao_dir / aim_offset_pose_filename(stance, 0.0, 0.0)
        if not center_path.is_file():
            print(f"ERROR: missing AimOffset center {center_path}", file=sys.stderr)
            return False
        center_sf = retarget_clip(
            load_gasp_clip(center_path, uefn_sk),
            uefn_sk,
            sf_rig,
            is_loop=False,
            apply_gaze_leveling=False,
            apply_arm_clearance=False,
        )
        for pitch_deg in AIM_OFFSET_PITCH_DEGS:
            for yaw_deg in AIM_OFFSET_YAW_DEGS:
                if yaw_deg == 0.0 and pitch_deg == 0.0:
                    pose_sf = center_sf
                else:
                    pose_path = ao_dir / aim_offset_pose_filename(stance, yaw_deg, pitch_deg)
                    if not pose_path.is_file():
                        print(f"ERROR: missing AimOffset pose {pose_path}", file=sys.stderr)
                        return False
                    pose_sf = retarget_clip(
                        load_gasp_clip(pose_path, uefn_sk),
                        uefn_sk,
                        sf_rig,
                        is_loop=False,
                        apply_gaze_leveling=False,
                        apply_arm_clearance=False,
                    )
                grid_deltas[(stance, yaw_deg, pitch_deg)] = compute_mesh_space_lean_deltas(
                    pose_sf, center_sf, sf_rig
                )
    write_aim_offset_mmao(grid_deltas, out_mmao)
    print(
        f"Built {len(grid_deltas)} 2D AimOffset poses ({len(AIM_OFFSET_STANCES)}x"
        f"{len(AIM_OFFSET_YAW_DEGS)}x{len(AIM_OFFSET_PITCH_DEGS)}) -> {out_mmao} "
        f"({out_mmao.stat().st_size} bytes)"
    )
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description="Build Starfield GLB + .mmdb + .mmlp + .mmao from Epic GASP VaultCache.")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--leans-only", action="store_true", help="Only build holstered_leans.mmlp (skip .glb/.mmdb)")
    mode.add_argument("--aimoffset-only", action="store_true", help="Only build holstered_aimoffset.mmao (skip .glb/.mmdb)")
    mode.add_argument("--mmdb-only", action="store_true", help="Rebuild only the motion database and JSON manifest")
    args = ap.parse_args()

    sk_path = args.vault / "Meshes" / "SK_UEFN_Mannequin.uasset"
    animations = args.vault / "Animations"
    required = [sk_path, args.rig]
    outputs = []
    if not (args.leans_only or args.aimoffset_only):
        required.extend(animations / rel for rel, _ in HOLSTERED_CLIPS)
        required.extend(animations / rel for rel in LOOPS)
        outputs.extend(["holstered.mmdb", "holstered.mmdb.json"])
        if not args.mmdb_only:
            outputs.extend(f"clips/{Path(rel).stem}.glb" for rel, _ in HOLSTERED_CLIPS)
    if not (args.mmdb_only or args.aimoffset_only):
        for _, base, poses in HOLSTERED_LEAN_SETS:
            required.append(animations / base)
            required.extend(animations / rel for rel in poses.values())
        outputs.append("holstered_leans.mmlp")
    if not (args.mmdb_only or args.leans_only):
        required.extend(
            animations / "AimOffset" / aim_offset_pose_filename(stance, yaw, pitch)
            for stance in AIM_OFFSET_STANCES for pitch in AIM_OFFSET_PITCH_DEGS for yaw in AIM_OFFSET_YAW_DEGS
        )
        outputs.append("holstered_aimoffset.mmao")
    return build_bank(args.out, required, outputs, lambda out: generate(args, sk_path, out))


def generate(args: argparse.Namespace, sk_path: Path, out: Path) -> int:
    uefn_sk = load_uefn_skeleton(sk_path)
    sf_rig = load_starfield_rig(args.rig)
    print(f"Loaded UEFN skeleton ({len(uefn_sk.bones)} bones) and Starfield rig ({len(sf_rig.bones)} bones)")

    if args.leans_only:
        return 0 if build_lean_library(args.vault, uefn_sk, sf_rig, out / "holstered_leans.mmlp") else 1
    if args.aimoffset_only:
        return 0 if build_aim_offset_library(args.vault, uefn_sk, sf_rig, out / "holstered_aimoffset.mmao") else 1

    (out / "clips").mkdir()

    # Match the upper body of Neutral micro-steps to the Relaxed idle.
    def idle(style):
        src = args.vault / f"Animations/Idle/M_{style}_Stand_Idle_Loop.uasset"
        return retarget_clip(load_gasp_clip(src, uefn_sk), uefn_sk, sf_rig, is_loop=True, apply_gaze_leveling=False)

    relaxed_idle = idle("Relaxed")
    neutral_to_relaxed_deltas = compute_mesh_space_lean_deltas(relaxed_idle, idle("Neutral"), sf_rig)
    walk = retarget_clip(load_gasp_clip(args.vault / f"Animations/{WALK}.uasset", uefn_sk), uefn_sk, sf_rig, is_loop=True)
    level, posture, hands = LevelWalk(sf_rig, walk), StandTall(sf_rig, relaxed_idle, walk), ClosedHands(sf_rig)

    def upright(rel_path: str, is_loop: bool = True) -> RetargetedClip:
        raw = load_gasp_clip(args.vault / "Animations" / rel_path, uefn_sk)
        # Gaze leveling would erase the nods and downward glances in standing idles.
        is_stand_idle = ("Stand_Idle_" in rel_path)
        is_avoid_micro = ("avoid_idle_move_" in rel_path)
        ret = retarget_clip(
            raw, uefn_sk, sf_rig, is_loop=is_loop, apply_gaze_leveling=not (is_stand_idle or is_avoid_micro)
        )
        if is_avoid_micro or "_Neutral_Stand_Idle_" in rel_path:
            apply_mesh_space_upper_body_deltas(ret, neutral_to_relaxed_deltas, sf_rig)
        return posture.apply(level.apply(ret))

    stance = IdleStance(sf_rig, posture, hands, upright)

    built: List[Tuple[RetargetedClip, str]] = []
    for rel_path, is_loop in HOLSTERED_CLIPS:
        ret = hands.apply(stance.apply(upright(rel_path, is_loop)))
        glb_rel = f"clips/{ret.name}.glb"
        if not args.mmdb_only:
            write_glb(ret, sf_rig, out / glb_rel)
        built.append((ret, glb_rel))
        cL_frames = sum(1 for fr in ret.features if fr.contact_l >= 0.5)
        cR_frames = sum(1 for fr in ret.features if fr.contact_r >= 0.5)
        print(
            f"  {ret.name:36s} {ret.num_frames:3d}f @ {ret.fps:2.0f}fps "
            f"| peakSpd={ret.peak_root_speed:4.2f} m/s "
            f"| footZ=[{ret.min_foot_z:.3f}, {ret.max_foot_z:.3f}]m "
            f"| contact L={cL_frames:3d} R={cR_frames:3d}"
        )

    mmdb_path = out / "holstered.mmdb"
    json_path = out / "holstered.mmdb.json"
    write_mmdb(built, mmdb_path, json_path)
    total_frames = sum(c.num_frames for c, _ in built)
    print(
        f"\nBuilt {len(built)} clips ({total_frames} total frames) -> {mmdb_path} "
        f"({mmdb_path.stat().st_size / 1024.0:.1f} KB)"
    )
    if not args.mmdb_only:
        if not build_lean_library(args.vault, uefn_sk, sf_rig, out / "holstered_leans.mmlp"):
            return 1
        if not build_aim_offset_library(args.vault, uefn_sk, sf_rig, out / "holstered_aimoffset.mmao"):
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
