"""Batch-extracts and retargets the curated Phase 1 holstered GASP locomotion set to Starfield.

Outputs to <repo>/assets/gasp_holstered/:
  - clips/<ClipName>.glb       (Starfield 97-bone Z-up glTF 2.0 binary, root motion stripped)
  - holstered.mmdb             (binary v1 motion-matching feature database)
  - holstered.mmdb.json        (human-readable manifest & verification summary)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Tuple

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
from uasset_reader import load_gasp_clip, load_uefn_skeleton

VAULT_CANDIDATES = (
    Path(r"C:\ProgramData\Epic\EpicGamesLauncher\VaultCache\GameAnimationSample_5.8\data\Content\Characters\UEFN_Mannequin"),
    Path.home() / "Documents" / "Unreal Projects" / "GameAnimationSample" / "Content" / "Characters" / "UEFN_Mannequin",
)
DEFAULT_VAULT = next((p for p in VAULT_CANDIDATES if p.is_dir()), VAULT_CANDIDATES[0])
RIG_CANDIDATES = (
    Path(r"C:\Modding\Starfield\Tools\Rigs\skeleton_female.rig"),
    Path(r"C:\Modding\Starfield\OSF RE\tmp\animcrack\ba2_full\meshes\actors\human\characterassets\female\skeleton.rig"),
)
DEFAULT_RIG = next((p for p in RIG_CANDIDATES if p.is_file()), RIG_CANDIDATES[0])
DEFAULT_OUT = Path(__file__).resolve().parents[2] / "assets" / "gasp_holstered"

# (relative uasset path under UEFN_Mannequin/Animations, is_loop)
# 100% pure UE 5.8 GASP Relaxed Mover style across Idle, Walk, Run (Loop/Starts/RefaceStarts/Stops/Turns),
# and Sprint so posture, torso lean, and arm cadence stay seamlessly consistent across all transitions.
# Runtime Stride Warping + moderate PlayRate bridge M_Relaxed's 3.75 m/s run to Starfield's 5.15 m/s jog.
HOLSTERED_CLIPS: List[Tuple[str, bool]] = [
    # Idle, idle breaks (spacesuit-safe v01..v12), & turn-in-place
    ("Idle/M_Relaxed_Stand_Idle_Loop.uasset", True),
    ("Idle/M_Relaxed_Stand_Idle_Break_v01.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v02.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v03.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v04.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v05.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v06.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v07.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v08.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v09.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v10.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v11.uasset", False),
    ("Idle/M_Relaxed_Stand_Idle_Break_v12.uasset", False),
    ("Idle/M_Relaxed_Stand_Turn_090_L.uasset", False),
    ("Idle/M_Relaxed_Stand_Turn_090_R.uasset", False),
    ("Idle/M_Relaxed_Stand_Turn_180_L.uasset", False),
    ("Idle/M_Relaxed_Stand_Turn_180_R.uasset", False),

    # Walk (Loop + Forward/Reface Starts + Stops + 90/180 Turns)
    ("Walk/M_Relaxed_Walk_Loop_F.uasset", True),
    ("Walk/M_Relaxed_Walk_Start_F_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Start_F_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_090_L_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_090_L_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_090_R_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_090_R_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_180_L_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_180_L_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_180_R_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Reface_Start_180_R_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Stop_F_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Stop_F_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_090_L_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_090_L_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_090_R_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_090_R_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_180_L_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_180_L_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_180_R_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Walk_Turn_180_R_Rfoot.uasset", False),

    # Run (Loop + Forward/Reface Starts + Stops + 90/180 Turns)
    ("Run/M_Relaxed_Run_Loop_F.uasset", True),
    ("Run/M_Relaxed_Run_Start_F_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Start_F_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_090_L_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_090_L_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_090_R_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_090_R_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_180_L_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_180_L_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_180_R_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Reface_Start_180_R_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Stop_F_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Stop_F_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_L_090_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_L_090_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_R_090_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_R_090_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_L_180_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_L_180_Rfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_R_180_Lfoot.uasset", False),
    ("Run/M_Relaxed_Run_Turn_R_180_Rfoot.uasset", False),

    # Sprint (Loop + Forward/Reface Starts + Stops + 90/180 Turns)
    ("Sprint/M_Relaxed_Sprint_Loop_F.uasset", True),
    ("Sprint/M_Relaxed_Sprint_Start_F_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Start_F_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Reface_Start_090_L.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Reface_Start_090_R.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Reface_Start_180_L.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Reface_Start_180_R.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Stop_F_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Stop_F_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_090_L_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_090_L_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_090_R_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_090_R_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_180_L_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_180_L_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_180_R_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Sprint_Turn_180_R_Rfoot.uasset", False),

    # Gait Transitions (Walk <-> Run <-> Sprint, both foot phases)
    ("Walk/M_Relaxed_Transition_Run_to_Walk_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Transition_Run_to_Walk_Rfoot.uasset", False),
    ("Walk/M_Relaxed_Transition_Sprint_to_Walk_Lfoot.uasset", False),
    ("Walk/M_Relaxed_Transition_Sprint_to_Walk_Rfoot.uasset", False),
    ("Run/M_Relaxed_Transition_Walk_to_Run_Lfoot.uasset", False),
    ("Run/M_Relaxed_Transition_Walk_to_Run_Rfoot.uasset", False),
    ("Run/M_Relaxed_Transition_Sprint_to_Run_Lfoot.uasset", False),
    ("Run/M_Relaxed_Transition_Sprint_to_Run_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Transition_Run_to_Sprint_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Transition_Run_to_Sprint_Rfoot.uasset", False),
    ("Sprint/M_Relaxed_Transition_Walk_to_Sprint_Lfoot.uasset", False),
    ("Sprint/M_Relaxed_Transition_Walk_to_Sprint_Rfoot.uasset", False),

    # Slope Loops (uphill/downhill gait loops gated by native Starfield terrain normal grade)
    ("Walk/M_Relaxed_Walk_Slope_up_Loop_F.uasset", True),
    ("Walk/M_Relaxed_Walk_Slope_down_Loop_F.uasset", True),
    ("Run/M_Relaxed_Run_Slope_up_Loop_F.uasset", True),
    ("Run/M_Relaxed_Run_Slope_down_Loop_F.uasset", True),

    # Crouch / Sneak Locomotion (Idle + 5 Crouch Idle Breaks + Stand<->Crouch Transitions + Forward Loop/Starts/Stops/Turns)
    ("Idle/M_Neutral_Crouch_Idle_Loop.uasset", True),
    ("Idle/M_Neutral_Crouch_Idle_Break_v01.uasset", False),
    ("Idle/M_Neutral_Crouch_Idle_Break_v02.uasset", False),
    ("Idle/M_Neutral_Crouch_Idle_Break_v03.uasset", False),
    ("Idle/M_Neutral_Crouch_Idle_Break_v04.uasset", False),
    ("Idle/M_Neutral_Crouch_Idle_Break_v05.uasset", False),
    ("Crouch/M_Relaxed_Transition_Stand_to_Crouch.uasset", False),
    ("Crouch/M_Relaxed_Transition_Crouch_to_Stand.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Loop_F.uasset", True),
    ("Crouch/M_Relaxed_Crouch_Start_F_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Start_F_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_090_L_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_090_L_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_090_R_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_090_R_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_180_L_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_180_L_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_180_R_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Reface_Start_180_R_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Stop_F_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Stop_F_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_090_L_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_090_L_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_090_R_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_090_R_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_180_L_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_180_L_Rfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_180_R_Lfoot.uasset", False),
    ("Crouch/M_Relaxed_Crouch_Turn_180_R_Rfoot.uasset", False),

    # Jump / Ledge Step-Off / In-Air Fall Loop / Light & Heavy Landings (29 clips, pure M_Relaxed)
    ("Jump/M_Relaxed_Jump_F_Start_Stand_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Stand_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Walk_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Walk_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Run_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Run_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Sprint_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Start_Sprint_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Off_Walk_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Off_Walk_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Off_Run_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Off_Run_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_Loop_Fall.uasset", True),
    ("Jump/M_Relaxed_Jump_F_Land_Stand_Light_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Stand_Light_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Stand_Heavy_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Stand_Heavy_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Walk_Light_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Walk_Light_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Walk_Heavy_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Walk_Heavy_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Run_Light_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Run_Light_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Run_Heavy_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Run_Heavy_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Sprint_Light_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Sprint_Light_Rfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Sprint_Heavy_Lfoot.uasset", False),
    ("Jump/M_Relaxed_Jump_F_Land_Sprint_Heavy_Rfoot.uasset", False),

    # Curved-Arc Locomotion Loops (12 clips — continuous banked turning loops for Walk, Run, & Sprint curves!)
    ("Walk/M_Neutral_Walk_Arc_F_Wide_L.uasset", True),
    ("Walk/M_Neutral_Walk_Arc_F_Wide_R.uasset", True),
    ("Walk/M_Neutral_Walk_Arc_F_Tight_L.uasset", True),
    ("Walk/M_Neutral_Walk_Arc_F_Tight_R.uasset", True),
    ("Walk/M_Neutral_Walk_Arc_F_Small_L.uasset", True),
    ("Walk/M_Neutral_Walk_Arc_F_Small_R.uasset", True),
    ("Run/M_Neutral_Run_Arc_Wide_L.uasset", True),
    ("Run/M_Neutral_Run_Arc_Wide_R.uasset", True),
    ("Run/M_Neutral_Run_Arc_Tight_L.uasset", True),
    ("Run/M_Neutral_Run_Arc_Tight_R.uasset", True),
    ("Run/M_Neutral_Run_Arc_Small_L.uasset", True),
    ("Run/M_Neutral_Run_Arc_Small_R.uasset", True),

    # Holstered 0.6m Precision Micro-Steps (8 clips — style-aligned upper-body from Neutral -> Relaxed Idle
    # so brief standstill WASD/stick nudges near terminals/loot take one crisp weighted step and settle cleanly!)
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_F_Rfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_FL_Lfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_FR_Rfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_LL_Lfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_RR_Rfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_B_Lfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_BL_Lfoot.uasset", False),
    ("Avoidance/M_Neutral_avoid_idle_move_0_6m_BR_Rfoot.uasset", False),
]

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
            print(f"WARN: missing lean base {base_path}, skipping MMLP", file=sys.stderr)
            return False
        base_sf = retarget_clip(load_gasp_clip(base_path, uefn_sk), uefn_sk, sf_rig, is_loop=False)
        for slot_name, pose_rel in dirs.items():
            pose_path = vault / "Animations" / pose_rel
            if not pose_path.is_file():
                print(f"WARN: missing lean pose {pose_path}, skipping MMLP", file=sys.stderr)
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
            print(f"WARN: missing AimOffset center {center_path}, skipping MMAO", file=sys.stderr)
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
                        print(f"WARN: missing AimOffset pose {pose_path}, skipping MMAO", file=sys.stderr)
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
    ap.add_argument("--leans-only", action="store_true", help="Only build holstered_leans.mmlp (skip .glb/.mmdb)")
    ap.add_argument("--aimoffset-only", action="store_true", help="Only build holstered_aimoffset.mmao (skip .glb/.mmdb)")
    ap.add_argument("--mmdb-only", action="store_true", help="Rebuild holstered.mmdb (+ json) without rewriting .glb/.mmlp")
    args = ap.parse_args()

    sk_path = args.vault / "Meshes" / "SK_UEFN_Mannequin.uasset"
    if not sk_path.is_file():
        print(f"ERROR: UEFN skeleton not found at {sk_path}", file=sys.stderr)
        return 1
    if not args.rig.is_file():
        print(f"ERROR: Starfield rig not found at {args.rig}", file=sys.stderr)
        return 1

    uefn_sk = load_uefn_skeleton(sk_path)
    sf_rig = load_starfield_rig(args.rig)
    print(f"Loaded UEFN skeleton ({len(uefn_sk.bones)} bones) and Starfield rig ({len(sf_rig.bones)} bones)")

    if args.leans_only:
        return 0 if build_lean_library(args.vault, uefn_sk, sf_rig, args.out / "holstered_leans.mmlp") else 1
    if args.aimoffset_only:
        return 0 if build_aim_offset_library(args.vault, uefn_sk, sf_rig, args.out / "holstered_aimoffset.mmao") else 1

    clips_dir = args.out / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)

    # Precompute upper-body mesh-space style deltas (M_Neutral_Stand_Idle -> M_Relaxed_Stand_Idle)
    # so holstered Avoidance 0.6m micro-steps start and settle in exact Relaxed arm/torso carriage.
    neutral_to_relaxed_deltas = None
    relaxed_idle_src = args.vault / "Animations" / "Idle" / "M_Relaxed_Stand_Idle_Loop.uasset"
    neutral_idle_src = args.vault / "Animations" / "Idle" / "M_Neutral_Stand_Idle_Loop.uasset"
    if relaxed_idle_src.is_file() and neutral_idle_src.is_file():
        relaxed_idle_sf = retarget_clip(
            load_gasp_clip(relaxed_idle_src, uefn_sk), uefn_sk, sf_rig, is_loop=True, apply_gaze_leveling=False
        )
        neutral_idle_sf = retarget_clip(
            load_gasp_clip(neutral_idle_src, uefn_sk), uefn_sk, sf_rig, is_loop=True, apply_gaze_leveling=False
        )
        neutral_to_relaxed_deltas = compute_mesh_space_lean_deltas(relaxed_idle_sf, neutral_idle_sf, sf_rig)

    built: List[Tuple[RetargetedClip, str]] = []
    for rel_path, is_loop in HOLSTERED_CLIPS:
        src = args.vault / "Animations" / rel_path
        if not src.is_file():
            print(f"WARN: missing {src}, skipping", file=sys.stderr)
            continue
        raw = load_gasp_clip(src, uefn_sk)
        # Preserve 100% of UE 5.8 GASP's authored upright standing idle head nods & look-down break gestures
        # (horizon gaze-leveling is only needed to counter forward torso lean on moving/crouch clips).
        is_stand_idle = ("Stand_Idle_" in rel_path)
        is_avoid_micro = ("avoid_idle_move_" in rel_path)
        ret = retarget_clip(
            raw, uefn_sk, sf_rig, is_loop=is_loop, apply_gaze_leveling=not (is_stand_idle or is_avoid_micro)
        )
        if is_avoid_micro and neutral_to_relaxed_deltas is not None:
            apply_mesh_space_upper_body_deltas(ret, neutral_to_relaxed_deltas, sf_rig)
        glb_rel = f"clips/{ret.name}.glb"
        if not args.mmdb_only:
            write_glb(ret, sf_rig, args.out / glb_rel)
        built.append((ret, glb_rel))
        cL_frames = sum(1 for fr in ret.features if fr.contact_l >= 0.5)
        cR_frames = sum(1 for fr in ret.features if fr.contact_r >= 0.5)
        print(
            f"  {ret.name:36s} {ret.num_frames:3d}f @ {ret.fps:2.0f}fps "
            f"| peakSpd={ret.peak_root_speed:4.2f} m/s "
            f"| footZ=[{ret.min_foot_z:.3f}, {ret.max_foot_z:.3f}]m "
            f"| contact L={cL_frames:3d} R={cR_frames:3d}"
        )

    mmdb_path = args.out / "holstered.mmdb"
    json_path = args.out / "holstered.mmdb.json"
    write_mmdb(built, mmdb_path, json_path)
    total_frames = sum(c.num_frames for c, _ in built)
    print(
        f"\nBuilt {len(built)} clips ({total_frames} total frames) -> {mmdb_path} "
        f"({mmdb_path.stat().st_size / 1024.0:.1f} KB)"
    )
    if not args.mmdb_only:
        build_lean_library(args.vault, uefn_sk, sf_rig, args.out / "holstered_leans.mmlp")
        build_aim_offset_library(args.vault, uefn_sk, sf_rig, args.out / "holstered_aimoffset.mmao")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
