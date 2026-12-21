"""Validate the captured INI against the runtime banner, both live and on replay."""
import argparse
import configparser
import hashlib
import math
import re
import sys
from pathlib import Path


PROFILES = {
    "Matched": (1.69, 3.83, 5.98),
    "FastSprint": (1.69, 3.83, 7.75),
    "Vanilla": (1.09, 5.00, 7.75),
}
CUSTOM_RANGES = {"Walk": (0.70, 1.90), "Jog": (3.50, 5.40), "Sprint": (5.75, 10.00)}


def style_name(mode):
    """Use the current display name when replaying captures from older builds."""
    return "Natural" if mode == "Responsive" else mode


def settings_hash(text, mode):
    # Ignore only the one setting changed between preset trials.
    lines = text.splitlines()
    presets = [line for line in lines if line.startswith("Preset = ")]
    if len(presets) != 1 or style_name(presets[0].removeprefix("Preset = ")) != style_name(mode):
        raise ValueError("wrong preset in captured INI")
    lines.remove(presets[0])
    return hashlib.sha256("\n".join(lines).encode()).hexdigest()


def validate_profile(text, log, mode):
    config = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";", "#"))
    config.read_string(text)
    general = config["General"]
    settings = settings_hash(text, mode)
    if not all(general.getboolean(key, fallback=True) for key in ("Enabled", "MotionMatching", "DirectionalMovement")):
        raise ValueError("movement disabled in captured INI")
    banners = [line for line in log.splitlines() if "[Config]" in line and "-> Preset=" in line]
    if len(banners) != 1 or "MM=ON Directional360=ON" not in banners[0] or "Enabled=OFF" in banners[0]:
        raise ValueError("missing, ambiguous or disabled movement configuration")
    banner = banners[0]
    match = re.search(r"-> Preset=(\w+) Speed=(Matched|Fast Sprint|Vanilla|Custom) "
                      r"\((\d+\.\d+)/(\d+\.\d+)/(\d+\.\d+)m/s\)", banner)
    profile = general.get("SpeedProfile")
    legacy = re.search(r"-> Preset=(\w+) \(", banner)
    if profile is None and legacy and style_name(legacy[1]) == style_name(mode):
        # RC2 and older archives have no speed selector. Use the measured baseline.
        return dict(profile="Legacy", targets=None, settings=settings)
    if ((profile not in PROFILES and profile != "Custom") or not match or
            style_name(match[1]) != style_name(mode) or match[2].replace(" ", "") != profile):
        raise ValueError("preset or speed profile mismatch")
    if profile == "Custom":
        targets = []
        for index, (gait, (low, high)) in enumerate(CUSTOM_RANGES.items()):
            value = general.getfloat(f"Custom{gait}Mps", fallback=PROFILES["Matched"][index])
            if not low <= value <= high:
                raise ValueError(f"invalid custom {gait} speed")
            targets.append(value)
    else:
        targets = list(PROFILES[profile])
        walk = config.get("Tuning", "WalkSpeedMps", fallback=general.get("WalkSpeedMps", "auto"))
        if walk.lower() not in ("auto", "default"):
            override = float(walk)
            if not math.isfinite(override):
                raise ValueError("invalid walk override")
            if override > 0:
                targets[0] = min(2.60, max(1., override))
    if any(abs(float(actual) - expected) > .00501 for actual, expected in zip(match.groups()[2:], targets)):
        raise ValueError("configured speeds differ from runtime")
    return dict(profile=profile, targets=targets, settings=settings)


def read_profile(ini, log, mode):
    try:
        return validate_profile(ini.read_text(encoding="utf-8-sig"), log.read_text(encoding="utf-8-sig"), mode)
    except configparser.Error as exc:
        raise ValueError(f"invalid captured INI: {exc}") from exc


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ini", type=Path)
    parser.add_argument("log", type=Path)
    parser.add_argument("preset")
    args = parser.parse_args()
    try:
        print(read_profile(args.ini, args.log, args.preset)["profile"])
    except (OSError, KeyError, ValueError) as exc:
        sys.exit(f"Blocked. {exc}")
