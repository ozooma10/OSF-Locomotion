"""Import this before osf_anim. It finds the package in an installed copy or in the OSF Animation Tools checkout next door."""
import importlib.util
import os
from pathlib import Path
import sys

_CHECKOUT = Path(os.environ.get("OSF_ANIMATION_TOOLS") or Path(__file__).resolve().parents[3] / "OSF Animation Tools")

if os.environ.get("OSF_ANIMATION_TOOLS") or importlib.util.find_spec("osf_anim") is None:
    if not (_CHECKOUT / "src/osf_anim").is_dir():
        raise ImportError(f"Animation clips are built with OSF Animation Tools, which is not in {_CHECKOUT}. "
                          "Clone it there or set OSF_ANIMATION_TOOLS to its folder.")
    sys.path.insert(0, str(_CHECKOUT / "src"))

PACKAGE = Path(importlib.util.find_spec("osf_anim").origin).parent
