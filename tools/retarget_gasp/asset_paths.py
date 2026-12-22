"""Input paths shared by the GASP builders and retargeting tests."""
import os
from pathlib import Path

from ba2_reader import Ba2Archive

_starfield = Path(__file__).resolve().parents[3]
_program_data = Path(os.environ.get("ProgramData", r"C:\ProgramData"))
_vaults = (
    _program_data / "Epic/EpicGamesLauncher/VaultCache/GameAnimationSample_5.8/data/Content/Characters/UEFN_Mannequin",
    Path.home() / "Documents/Unreal Projects/GameAnimationSample 5.8/Content/Characters/UEFN_Mannequin",
    Path.home() / "Documents/Unreal Projects/GameAnimationSample/Content/Characters/UEFN_Mannequin",
)
_extracted_rig = Path(__file__).resolve().parents[2] / "build/skeleton_female.rig"
_rigs = (
    _starfield / "Tools/Rigs/skeleton_female.rig",
    _starfield / "OSF RE/tmp/animcrack/ba2_full/meshes/actors/human/characterassets/female/skeleton.rig",
    _extracted_rig,
)

DEFAULT_VAULT = Path(os.environ.get("OSF_GASP_VAULT") or next((p for p in _vaults if p.is_dir()), _vaults[0]))
GAME_ANIMATIONS = Path(os.environ.get("OSF_STARFIELD_DATA") or r"C:\Program Files (x86)\Steam\steamapps\common\Starfield\Data",
                       "Starfield - Animations.ba2")


def _find_rig() -> Path:
    """An extracted female skeleton, taken from the installed game when no copy exists yet."""
    if found := next((p for p in _rigs if p.is_file()), None):
        return found
    if not GAME_ANIMATIONS.is_file():
        return _rigs[0]
    with Ba2Archive(GAME_ANIMATIONS) as archive:
        rig = archive.read("meshes/actors/human/characterassets/female/skeleton.rig")
    _extracted_rig.parent.mkdir(exist_ok=True)
    _extracted_rig.write_bytes(rig)
    return _extracted_rig


DEFAULT_RIG = Path(os.environ.get("OSF_STARFIELD_RIG") or _find_rig())
