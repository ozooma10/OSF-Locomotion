"""Batch-extracts and retargets the UE 5.8 GASP M_Neutral 8-way combat strafe set to Starfield.

Used by OSF Locomotion when a weapon is drawn (weaponState != 0) to drive the lower body
(COM + Hips + Legs/Feet/Toes) with exact C_Spine/C_Spine1 upper-body aim preservation
underneath Starfield's live native weapon aiming, ADS, firing, reload, and melee animations.

Outputs to <repo>/assets/gasp_combat/:
  - clips/<ClipName>.glb       (Starfield 97-bone Z-up glTF 2.0 binary, root motion stripped)
  - combat.mmdb                (binary v3 motion-matching feature database)
  - combat.mmdb.json           (human-readable manifest & verification summary)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Tuple

from build_holstered_set import DEFAULT_RIG, DEFAULT_VAULT
from retarget_starfield import (
    RetargetedClip,
    load_starfield_rig,
    retarget_clip,
    write_glb,
    write_mmdb,
)
from uasset_reader import load_gasp_clip, load_uefn_skeleton

DEFAULT_OUT = Path(__file__).resolve().parents[2] / "assets" / "gasp_combat"

# Forward-facing-hip 8-way loops matching UE 5.8 PSD_Sparse_Stand_{Walk,Run}_Loops.
# Deliberately excludes LR/RR (backward-twisted hips +37..+65 deg) so sideways strafing stays
# aligned with weapon aim and all Start/Stop/Pivot/Box clips without 60-85 deg hip flips.
_STRAFE_8_DIRS = ("F", "FL", "FR", "LL", "RL", "B", "BL", "BR")
_STRAFE_8_PIVOTS = ("F_B", "B_F", "LL_RL", "RL_LL", "FL_BR", "BR_FL", "FR_BL", "BL_FR")
_STRAFE_8_BOXES = ("F_LL", "F_RL", "LL_F", "RL_F", "B_LL", "B_RL", "LL_B", "RL_B")
_FEET = ("Lfoot", "Rfoot")


def _build_combat_clip_list() -> List[Tuple[str, bool]]:
    clips: List[Tuple[str, bool]] = []

    # 1. Stand & Crouch Idles, Stance Transitions, & Full 4-Angle Turn-In-Place
    clips.extend([
        ("Idle/M_Neutral_Stand_Idle_Loop.uasset", True),
        ("Idle/M_Neutral_Crouch_Idle_Loop.uasset", True),
        ("Crouch/M_Neutral_Transition_Stand_to_Crouch.uasset", False),
        ("Crouch/M_Neutral_Transition_Crouch_to_Stand.uasset", False),
    ])
    for deg in ("045", "090", "135", "180"):
        for side in ("L", "R"):
            clips.append((f"Idle/M_Neutral_Stand_Turn_{deg}_{side}.uasset", False))
            clips.append((f"Crouch/M_Neutral_Crouch_Idle_Turn_{deg}_{side}.uasset", False))

    # 1b. Avoidance 0.6m Sub-Step Micro-Moves from Standstill Idle (8 exact 8-way directions)
    clips.extend([
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_F_Rfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_FL_Lfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_FR_Rfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_LL_Lfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_RR_Rfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_B_Lfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_BL_Lfoot.uasset", False),
        ("Avoidance/M_Neutral_avoid_idle_move_0_6m_BR_Rfoot.uasset", False),
    ])

    # 2. Walk / ADS 8-Way Strafe (Loops, Starts, Stops, 180 Pivots, 90 Box Cuts, Run->Walk Trans)
    for d in _STRAFE_8_DIRS:
        clips.append((f"Walk/M_Neutral_Walk_Loop_{d}.uasset", True))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            clips.append((f"Walk/M_Neutral_Walk_Start_{d}_{foot}.uasset", False))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            clips.append((f"Walk/M_Neutral_Walk_Stop_{d}_{foot}.uasset", False))
    for p in _STRAFE_8_PIVOTS:
        for foot in _FEET:
            clips.append((f"Walk/M_Neutral_Walk_Pivot_{p}_{foot}.uasset", False))
    for b in _STRAFE_8_BOXES:
        for foot in _FEET:
            clips.append((f"Walk/M_Neutral_Walk_Box_{b}_{foot}.uasset", False))
    for foot in _FEET:
        clips.append((f"Walk/M_Neutral_Transition_Run_to_Walk_{foot}.uasset", False))

    # 3. Run / Hipfire 8-Way Strafe (Loops, Starts, Stops, 180 Pivots, 90 Box Cuts, Walk->Run Trans)
    for d in _STRAFE_8_DIRS:
        clips.append((f"Run/M_Neutral_Run_Loop_{d}.uasset", True))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            clips.append((f"Run/M_Neutral_Run_Start_{d}_{foot}.uasset", False))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            clips.append((f"Run/M_Neutral_Run_Stop_{d}_{foot}.uasset", False))
    for p in _STRAFE_8_PIVOTS:
        for foot in _FEET:
            clips.append((f"Run/M_Neutral_Run_Pivot_{p}_{foot}.uasset", False))
    for b in _STRAFE_8_BOXES:
        for foot in _FEET:
            clips.append((f"Run/M_Neutral_Run_Box_{b}_{foot}.uasset", False))
    for foot in _FEET:
        clips.append((f"Run/M_Neutral_Transition_Walk_to_Run_{foot}.uasset", False))

    # 4. Weapon-Drawn Tactical Sprint (F/FL/FR Loops, Starts, Stops, Run<->Sprint Transitions)
    for d in ("F", "FL", "FR"):
        clips.append((f"Sprint/M_Neutral_Sprint_Loop_{d}.uasset", True))
    for d in ("F", "FL", "FR"):
        for foot in _FEET:
            clips.append((f"Sprint/M_Neutral_Sprint_Start_{d}_{foot}.uasset", False))
    for d in ("F", "FL", "FR"):
        for foot in _FEET:
            clips.append((f"Sprint/M_Neutral_Sprint_Stop_{d}_{foot}.uasset", False))
    for foot in _FEET:
        clips.append((f"Sprint/M_Neutral_Transition_Run_to_Sprint_{foot}.uasset", False))
        clips.append((f"Run/M_Neutral_Transition_Sprint_to_Run_{foot}.uasset", False))

    # 5. Crouch / Sneak 8-Way Strafe (Loops, Starts, Stops, 180 Pivots, 90 Box Cuts)
    for d in _STRAFE_8_DIRS:
        clips.append((f"Crouch/M_Neutral_Crouch_Loop_{d}.uasset", True))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            clips.append((f"Crouch/M_Neutral_Crouch_Start_{d}_{foot}.uasset", False))
    for d in _STRAFE_8_DIRS:
        for foot in _FEET:
            # Epic Games UE 5.8 GASP has an authored filename typo: FR_Rtfoot (instead of FR_Rfoot).
            fname = (
                "Crouch/M_Neutral_Crouch_Stop_FR_Rtfoot.uasset"
                if (d == "FR" and foot == "Rfoot")
                else f"Crouch/M_Neutral_Crouch_Stop_{d}_{foot}.uasset"
            )
            clips.append((fname, False))
    for p in _STRAFE_8_PIVOTS:
        for foot in _FEET:
            clips.append((f"Crouch/M_Neutral_Crouch_Pivot_{p}_{foot}.uasset", False))
    for b in _STRAFE_8_BOXES:
        for foot in _FEET:
            clips.append((f"Crouch/M_Neutral_Crouch_Box_{b}_{foot}.uasset", False))

    # 6. Weapon-Drawn Jump / Ledge Step-Off / Fall Loop / Light & Heavy Landings (29 clips)
    clips.extend([
        ("Jump/M_Neutral_Jump_F_Start_Stand_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Stand_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Walk_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Walk_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Run_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Run_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Sprint_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Start_Sprint_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Off_Walk_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Off_Walk_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Off_Run_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Off_Run_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_Loop_Fall.uasset", True),
        ("Jump/M_Neutral_Jump_F_Land_Stand_Light_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Stand_Light_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Stand_Heavy_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Stand_Heavy_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Walk_Light_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Walk_Light_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Walk_Heavy_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Walk_Heavy_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Run_Light_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Run_Light_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Run_Heavy_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Run_Heavy_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Sprint_Light_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Sprint_Light_Rfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Sprint_Heavy_Lfoot.uasset", False),
        ("Jump/M_Neutral_Jump_F_Land_Sprint_Heavy_Rfoot.uasset", False),
    ])

    return clips


COMBAT_CLIPS: List[Tuple[str, bool]] = _build_combat_clip_list()


def main() -> int:
    ap = argparse.ArgumentParser(description="Build Starfield Combat 8-Way Strafe GLB + combat.mmdb from Epic GASP.")
    ap.add_argument("--vault", type=Path, default=DEFAULT_VAULT)
    ap.add_argument("--rig", type=Path, default=DEFAULT_RIG)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--mmdb-only", action="store_true", help="Rebuild combat.mmdb (+ json) without rewriting .glb")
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

    clips_dir = args.out / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)

    built: List[Tuple[RetargetedClip, str]] = []
    missing: List[str] = []
    for rel_path, is_loop in COMBAT_CLIPS:
        src = args.vault / "Animations" / rel_path
        if not src.is_file():
            missing.append(rel_path)
            print(f"ERROR: missing {src}", file=sys.stderr)
            continue
        raw = load_gasp_clip(src, uefn_sk)
        ret = retarget_clip(raw, uefn_sk, sf_rig, is_loop=is_loop)
        glb_rel = f"clips/{ret.name}.glb"
        if len(ret.name.encode("utf-8")) >= 64 or len(glb_rel.encode("utf-8")) >= 64:
            print(f"ERROR: clip name/path exceeds 63 bytes: {ret.name} / {glb_rel}", file=sys.stderr)
            return 1
        if not args.mmdb_only:
            write_glb(ret, sf_rig, args.out / glb_rel)
        built.append((ret, glb_rel))

    if missing:
        print(f"ERROR: {len(missing)} combat clips were missing!", file=sys.stderr)
        return 1

    # Prune any stale GLB files left behind when clips are removed from the curated set.
    if not args.mmdb_only:
        expected_glbs = {Path(rel).name for _, rel in built}
        for existing in clips_dir.glob("*.glb"):
            if existing.name not in expected_glbs:
                existing.unlink()

    mmdb_path = args.out / "combat.mmdb"
    json_path = args.out / "combat.mmdb.json"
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
