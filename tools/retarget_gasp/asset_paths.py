"""Input paths shared by the GASP builders and retargeting tests."""
import os
from pathlib import Path

_starfield = Path(__file__).resolve().parents[3]
_program_data = Path(os.environ.get("ProgramData", r"C:\ProgramData"))
_vaults = (
    _program_data / "Epic/EpicGamesLauncher/VaultCache/GameAnimationSample_5.8/data/Content/Characters/UEFN_Mannequin",
    Path.home() / "Documents/Unreal Projects/GameAnimationSample 5.8/Content/Characters/UEFN_Mannequin",
    Path.home() / "Documents/Unreal Projects/GameAnimationSample/Content/Characters/UEFN_Mannequin",
)
_rigs = (
    _starfield / "Tools/Rigs/skeleton_female.rig",
    _starfield / "OSF RE/tmp/animcrack/ba2_full/meshes/actors/human/characterassets/female/skeleton.rig",
)

DEFAULT_VAULT = Path(os.environ.get("OSF_GASP_VAULT") or next((p for p in _vaults if p.is_dir()), _vaults[0]))
DEFAULT_RIG = Path(os.environ.get("OSF_STARFIELD_RIG") or next((p for p in _rigs if p.is_file()), _rigs[0]))
