"""Stage and verify the OSF Locomotion FOMOD release tree and archive.

Generates the four feature-default presets (INI + OSF Settings schema) from the
canonical release files in `build/release/dist`, copies `Core/`, `fomod/` and `licenses/`,
stamps the project version into `fomod/info.xml`, and verifies all four FOMOD
install combinations (plus the finished ZIP archive when supplied).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
import sys
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

DLL_REL = "SFSE/Plugins/OSF Locomotion.dll"
INI_REL = "SFSE/Plugins/OSF Locomotion.ini"
SCHEMA_REL = "SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json"
PACK_REL = "SFSE/Plugins/OSF/Locomotion/Locomotion.ozzpack"
FEMALE_PACK_REL = "SFSE/Plugins/OSF/Locomotion/Packs/OSF_Locomotion_Female.ozzpack"
MENU_RELS: Tuple[str, ...] = ("Interface/OSFLocomotionBodyMenu.swf", "Interface/OSFLocomotionBodyMenu_LRG.swf")

CORE_FILES: Tuple[str, ...] = (DLL_REL, PACK_REL, FEMALE_PACK_REL) + MENU_RELS
PRESET_FILES: Tuple[str, ...] = (INI_REL, SCHEMA_REL)
INSTALLED_FILES: Tuple[str, ...] = CORE_FILES + PRESET_FILES
FOMOD_FILES: Tuple[str, ...] = (
    "fomod/info.xml",
    "fomod/ModuleConfig.xml",
    "fomod/images/header.jpg",
)

# Notices for everything linked into the DLL. The installer leaves them in the archive.
REPO_ROOT = Path(__file__).resolve().parents[1]
LICENSES: Dict[str, Path] = {
    "licenses/LICENSE.txt": REPO_ROOT / "LICENSE",
    "licenses/EXCEPTIONS.txt": REPO_ROOT / "EXCEPTIONS",
    **{f"licenses/{name}.txt": REPO_ROOT / "packaging/licenses" / f"{name}.txt" for name in (
        "CommonLibSF-EXCEPTIONS", "CommonLibSSE", "CommonLibShared-EXCEPTIONS", "fastgltf", "fmt",
        "ozz-animation", "simdjson-Apache", "simdjson-MIT", "spdlog")},
}


@dataclass(frozen=True)
class Preset:
    name: str
    motion_matching: bool
    directional: bool

    @property
    def folder(self) -> str:
        return f"Presets/{self.name}"


PRESETS: Tuple[Preset, ...] = (
    Preset("Full", motion_matching=True, directional=True),
    Preset("MotionMatchingOnly", motion_matching=True, directional=False),
    Preset("Directional360Only", motion_matching=False, directional=True),
    Preset("FrameworkOnly", motion_matching=False, directional=False),
)


def _bool_ini(value: bool) -> str:
    return "true" if value else "false"


def _replace_ini_key(text: str, key: str, value: bool) -> str:
    pattern = re.compile(
        rf"^([ \t]*{re.escape(key)}[ \t]*=[ \t]*)(true|false)([ \t]*(?:[;#][^\r\n]*)?)(\r?)$",
        re.MULTILINE,
    )
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ValueError(f"Expected exactly 1 INI line for '{key}', found {len(matches)}")
    replacement = rf"\g<1>{_bool_ini(value)}\g<3>\g<4>"
    return pattern.sub(replacement, text, count=1)


def render_ini(base_ini_text: str, *, motion_matching: bool, directional: bool) -> str:
    """Return an INI variant with only MotionMatching and DirectionalMovement updated."""
    out = _replace_ini_key(base_ini_text, "MotionMatching", motion_matching)
    out = _replace_ini_key(out, "DirectionalMovement", directional)
    return out


def _replace_schema_default(text: str, key: str, value: bool) -> str:
    pattern = re.compile(
        rf'("key"\s*:\s*"{re.escape(key)}"[^{{}}]*?"default"\s*:\s*)(true|false)\b',
        re.DOTALL,
    )
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ValueError(f"Expected exactly 1 schema default for '{key}', found {len(matches)}")
    return pattern.sub(rf"\g<1>{_bool_ini(value)}", text, count=1)


def render_schema(base_schema_text: str, *, motion_matching: bool, directional: bool) -> str:
    """Return an OSF Settings schema variant preserving exact key order and formatting."""
    base_data = json.loads(base_schema_text)
    out = _replace_schema_default(base_schema_text, "locomotion.motionMatching", motion_matching)
    out = _replace_schema_default(out, "locomotion.directional", directional)
    parsed = json.loads(out)

    # Confirm the rendered JSON matches the base schema identically except for the two defaults.
    expected = json.loads(base_schema_text)
    updated: Set[str] = set()
    for group_entries in expected.get("groups", {}).values():
        for entry in group_entries:
            k = entry.get("key")
            if k == "locomotion.motionMatching":
                entry["default"] = motion_matching
                updated.add(k)
            elif k == "locomotion.directional":
                entry["default"] = directional
                updated.add(k)
    if updated != {"locomotion.motionMatching", "locomotion.directional"}:
        raise ValueError(f"Canonical schema is missing expected keys: {updated}")
    if parsed != expected:
        raise ValueError("Rendered schema differed from expected JSON structure")
    if list(parsed.get("groups", {}).keys()) != list(base_data.get("groups", {}).keys()):
        raise ValueError("Rendered schema changed group ordering")
    return out


def stamp_info_xml(info_xml_text: str, version: str) -> str:
    """Stamp <Version MachineVersion="...">version</Version> into fomod/info.xml."""
    match = re.match(r"^([0-9]+(?:\.[0-9]+)*)", version)
    if not match:
        raise ValueError(f"Invalid version string: {version!r}")
    machine_version = match.group(1)
    pattern = re.compile(r"<Version\b[^>]*>.*?</Version>", re.DOTALL)
    matches = list(pattern.finditer(info_xml_text))
    if len(matches) != 1:
        raise ValueError(f"Expected exactly 1 <Version> element in info.xml, found {len(matches)}")
    return pattern.sub(f'<Version MachineVersion="{machine_version}">{version}</Version>', info_xml_text, count=1)


def _read_text_exact(path: Path) -> str:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return handle.read()


def _write_text_exact(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        handle.write(text)


def _copy_required(src: Path, dst: Path) -> None:
    if not src.is_file() or src.stat().st_size == 0:
        raise FileNotFoundError(f"Missing or empty file: {src}")
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _parse_ini_values(text: str) -> Dict[str, Dict[str, str]]:
    sections: Dict[str, Dict[str, str]] = {}
    current = "general"
    for raw_line in text.splitlines():
        line = re.split(r"[;#]", raw_line, maxsplit=1)[0].strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            current = line[1:-1].strip().lower()
            continue
        if "=" not in line:
            continue
        key, val = line.split("=", 1)
        sections.setdefault(current, {})[key.strip().lower()] = val.strip().lower()
    return sections


def _schema_defaults(text: str) -> Dict[str, object]:
    data = json.loads(text)
    defaults: Dict[str, object] = {}
    for group_entries in data.get("groups", {}).values():
        for entry in group_entries:
            if entry.get("type") != "action":  # Buttons store no value.
                defaults[entry["key"]] = entry["default"]
    return defaults


def _norm_fomod_rel(raw: str) -> str:
    return raw.replace("\\", "/").strip("/")


def _collect_folder_files(stage_dir: Path, source: str, destination: str) -> List[Tuple[Path, str]]:
    src_rel = _norm_fomod_rel(source)
    src_dir = stage_dir / src_rel
    if not src_dir.is_dir():
        raise ValueError(f"ModuleConfig.xml references missing folder: {source}")
    dst_prefix = _norm_fomod_rel(destination)
    entries: List[Tuple[Path, str]] = []
    for file_path in sorted(p for p in src_dir.rglob("*") if p.is_file()):
        rel = file_path.relative_to(src_dir).as_posix()
        dest = f"{dst_prefix}/{rel}" if dst_prefix else rel
        entries.append((file_path, dest))
    if not entries:
        raise ValueError(f"ModuleConfig.xml folder contains no files: {source}")
    return entries


def _dependencies_match(deps_elem: ET.Element, flags: Dict[str, str]) -> bool:
    operator = deps_elem.attrib.get("operator", "And")
    results: List[bool] = []
    for child in deps_elem:
        if child.tag == "flagDependency":
            flag_name = child.attrib["flag"]
            expected = child.attrib["value"]
            results.append(flags.get(flag_name, "") == expected)
        elif child.tag == "dependencies":
            results.append(_dependencies_match(child, flags))
        else:
            raise ValueError(f"Unsupported FOMOD dependency element: <{child.tag}>")
    if not results:
        raise ValueError("Empty <dependencies> element in ModuleConfig.xml")
    if operator == "And":
        return all(results)
    if operator == "Or":
        return any(results)
    raise ValueError(f"Unsupported FOMOD dependency operator: {operator!r}")


def stage_fomod(dist_dir: Path, fomod_src_dir: Path, stage_dir: Path, version: str) -> List[str]:
    """Stage Core/, Presets/*, fomod/ and licenses/ into stage_dir and verify the result."""
    if stage_dir.exists():
        shutil.rmtree(stage_dir)
    stage_dir.mkdir(parents=True, exist_ok=True)

    for rel in CORE_FILES:
        _copy_required(dist_dir / rel, stage_dir / "Core" / rel)

    base_ini = _read_text_exact(dist_dir / INI_REL)
    base_schema = _read_text_exact(dist_dir / SCHEMA_REL)
    for preset in PRESETS:
        preset_root = stage_dir / preset.folder
        _write_text_exact(
            preset_root / INI_REL,
            render_ini(base_ini, motion_matching=preset.motion_matching, directional=preset.directional),
        )
        _write_text_exact(
            preset_root / SCHEMA_REL,
            render_schema(base_schema, motion_matching=preset.motion_matching, directional=preset.directional),
        )

    for rel in FOMOD_FILES:
        inner = Path(rel).relative_to("fomod")
        src = fomod_src_dir / inner
        dst = stage_dir / rel
        if inner.as_posix() == "info.xml":
            stamped = stamp_info_xml(_read_text_exact(src), version)
            _write_text_exact(dst, stamped)
        else:
            _copy_required(src, dst)

    for rel, src in LICENSES.items():
        _copy_required(src, stage_dir / rel)

    verify_stage(stage_dir, dist_dir=dist_dir, version=version)
    return sorted(p.relative_to(stage_dir).as_posix() for p in stage_dir.rglob("*") if p.is_file())


def verify_stage(
    stage_dir: Path,
    *,
    dist_dir: Optional[Path] = None,
    version: Optional[str] = None,
    zip_path: Optional[Path] = None,
) -> None:
    """Validate FOMOD XML, all four install presets, allowlist, and optional ZIP archive."""
    expected_stage_files: Set[str] = {*FOMOD_FILES, *LICENSES}
    expected_stage_files.update(f"Core/{rel}" for rel in CORE_FILES)
    for preset in PRESETS:
        expected_stage_files.update(f"{preset.folder}/{rel}" for rel in PRESET_FILES)

    actual_stage_files = {
        p.relative_to(stage_dir).as_posix()
        for p in stage_dir.rglob("*")
        if p.is_file()
    }
    missing = sorted(expected_stage_files - actual_stage_files)
    extra = sorted(actual_stage_files - expected_stage_files)
    if missing:
        raise ValueError(f"Staged FOMOD is missing files: {missing}")
    if extra:
        raise ValueError(f"Staged FOMOD contains unexpected files: {extra}")
    for rel in sorted(actual_stage_files):
        if (stage_dir / rel).stat().st_size == 0:
            raise ValueError(f"Empty staged file: {rel}")

    # Validate info.xml
    info_root = ET.parse(stage_dir / "fomod/info.xml").getroot()
    if info_root.tag != "fomod":
        raise ValueError(f"Expected <fomod> root in info.xml, got <{info_root.tag}>")
    name_elem = info_root.find("Name")
    if name_elem is None or (name_elem.text or "").strip() != "OSF Locomotion":
        raise ValueError("info.xml <Name> must be 'OSF Locomotion'")
    ver_elem = info_root.find("Version")
    if ver_elem is None or not (ver_elem.text or "").strip():
        raise ValueError("info.xml is missing <Version>")
    if version is not None:
        if ver_elem.text.strip() != version:
            raise ValueError(f"info.xml <Version> ({ver_elem.text!r}) != {version!r}")
        machine = ver_elem.attrib.get("MachineVersion", "")
        if not version.startswith(machine) or not machine:
            raise ValueError(f"info.xml MachineVersion ({machine!r}) does not match {version!r}")

    # Validate ModuleConfig.xml
    mc_root = ET.parse(stage_dir / "fomod/ModuleConfig.xml").getroot()
    if mc_root.tag != "config":
        raise ValueError(f"Expected <config> root in ModuleConfig.xml, got <{mc_root.tag}>")
    mod_name = mc_root.find("moduleName")
    if mod_name is None or (mod_name.text or "").strip() != "OSF Locomotion":
        raise ValueError("ModuleConfig.xml <moduleName> must be 'OSF Locomotion'")
    mod_img = mc_root.find("moduleImage")
    if mod_img is None or not mod_img.attrib.get("path"):
        raise ValueError("ModuleConfig.xml is missing <moduleImage>")
    img_path = stage_dir / _norm_fomod_rel(mod_img.attrib["path"])
    if not img_path.is_file() or img_path.stat().st_size == 0:
        raise ValueError(f"ModuleConfig.xml moduleImage not found: {mod_img.attrib['path']}")

    # Inspect installSteps groups & option flags
    groups = mc_root.findall("./installSteps/installStep/optionalFileGroups/group")
    if len(groups) != 2:
        raise ValueError(f"Expected 2 FOMOD feature groups, found {len(groups)}")
    group_choices: List[List[Dict[str, str]]] = []
    for group in groups:
        if group.attrib.get("type") != "SelectExactlyOne":
            raise ValueError(f"Group {group.attrib.get('name')!r} must use SelectExactlyOne")
        plugins = group.findall("./plugins/plugin")
        if len(plugins) != 2:
            raise ValueError(f"Group {group.attrib.get('name')!r} must define 2 options")
        recommended = 0
        choices: List[Dict[str, str]] = []
        for plugin in plugins:
            desc = plugin.find("description")
            if desc is None or not (desc.text or "").strip():
                raise ValueError(f"Plugin {plugin.attrib.get('name')!r} is missing <description>")
            td = plugin.find("./typeDescriptor/type")
            if td is None:
                raise ValueError(f"Plugin {plugin.attrib.get('name')!r} is missing <typeDescriptor>")
            if td.attrib.get("name") == "Recommended":
                recommended += 1
            flag_map = {f.attrib["name"]: (f.text or "") for f in plugin.findall("./conditionFlags/flag")}
            if not flag_map:
                raise ValueError(f"Plugin {plugin.attrib.get('name')!r} sets no conditionFlags")
            choices.append(flag_map)
        if recommended != 1:
            raise ValueError(f"Group {group.attrib.get('name')!r} must have exactly 1 Recommended default")
        group_choices.append(choices)

    required_folders = mc_root.findall("./requiredInstallFiles/folder")
    patterns = mc_root.findall("./conditionalFileInstalls/patterns/pattern")
    if len(patterns) != len(PRESETS):
        raise ValueError(f"Expected {len(PRESETS)} conditionalFileInstalls patterns, found {len(patterns)}")

    base_ini_parsed = _parse_ini_values(_read_text_exact(dist_dir / INI_REL)) if dist_dir else None
    base_schema_defaults = _schema_defaults(_read_text_exact(dist_dir / SCHEMA_REL)) if dist_dir else None

    # Simulate all 2x2 combinations selected by a user
    seen_combos: Set[Tuple[str, str]] = set()
    for choice_a in group_choices[0]:
        for choice_b in group_choices[1]:
            flags = {**choice_a, **choice_b}
            combo = (flags.get("MotionMatching", ""), flags.get("DirectionalMovement", ""))
            if combo[0] not in ("On", "Off") or combo[1] not in ("On", "Off"):
                raise ValueError(f"Unexpected flag combination: {flags}")
            seen_combos.add(combo)
            want_mm = combo[0] == "On"
            want_dir = combo[1] == "On"

            installed: Dict[str, Path] = {}
            for folder in required_folders:
                for src_path, dest in _collect_folder_files(
                    stage_dir, folder.attrib["source"], folder.attrib.get("destination", "")
                ):
                    key = dest.lower()
                    if key in installed:
                        raise ValueError(f"Destination collision in requiredInstallFiles: {dest}")
                    installed[key] = src_path

            matched_patterns = 0
            for pat in patterns:
                deps = pat.find("dependencies")
                if deps is None:
                    raise ValueError("Pattern missing <dependencies>")
                if not _dependencies_match(deps, flags):
                    continue
                matched_patterns += 1
                for folder in pat.findall("./files/folder"):
                    for src_path, dest in _collect_folder_files(
                        stage_dir, folder.attrib["source"], folder.attrib.get("destination", "")
                    ):
                        key = dest.lower()
                        if key in installed:
                            raise ValueError(f"Destination collision for {flags}: {dest}")
                        installed[key] = src_path
            if matched_patterns != 1:
                raise ValueError(f"Expected exactly 1 conditional pattern for {flags}, matched {matched_patterns}")

            expected_installed = {p.lower() for p in INSTALLED_FILES}
            if set(installed.keys()) != expected_installed:
                raise ValueError(
                    f"Resolved file set mismatch for {flags}: "
                    f"missing={expected_installed - set(installed.keys())}, "
                    f"extra={set(installed.keys()) - expected_installed}"
                )

            ini_text = _read_text_exact(installed[INI_REL.lower()])
            ini_vals = _parse_ini_values(ini_text)
            general = ini_vals.get("general", {})
            if general.get("motionmatching") != _bool_ini(want_mm):
                raise ValueError(f"INI MotionMatching mismatch for {flags}: got {general.get('motionmatching')!r}")
            if general.get("directionalmovement") != _bool_ini(want_dir):
                raise ValueError(
                    f"INI DirectionalMovement mismatch for {flags}: got {general.get('directionalmovement')!r}"
                )
            if base_ini_parsed is not None:
                expected_ini = {sec: dict(kv) for sec, kv in base_ini_parsed.items()}
                expected_ini["general"]["motionmatching"] = _bool_ini(want_mm)
                expected_ini["general"]["directionalmovement"] = _bool_ini(want_dir)
                if ini_vals != expected_ini:
                    raise ValueError(f"INI drifted from canonical keys for {flags}")

            schema_text = _read_text_exact(installed[SCHEMA_REL.lower()])
            schema_vals = _schema_defaults(schema_text)
            if schema_vals.get("locomotion.motionMatching") is not want_mm:
                raise ValueError(f"Schema locomotion.motionMatching default mismatch for {flags}")
            if schema_vals.get("locomotion.directional") is not want_dir:
                raise ValueError(f"Schema locomotion.directional default mismatch for {flags}")
            if base_schema_defaults is not None:
                expected_schema = dict(base_schema_defaults)
                expected_schema["locomotion.motionMatching"] = want_mm
                expected_schema["locomotion.directional"] = want_dir
                if schema_vals != expected_schema:
                    raise ValueError(f"Schema defaults drifted from canonical schema for {flags}")

            if dist_dir is not None and want_mm and want_dir:
                for rel in INSTALLED_FILES:
                    staged_src = installed[rel.lower()]
                    dist_file = dist_dir / rel
                    if _sha256_file(staged_src) != _sha256_file(dist_file):
                        raise ValueError(f"Full preset file differs from dist: {rel}")

    if seen_combos != {("On", "On"), ("On", "Off"), ("Off", "On"), ("Off", "Off")}:
        raise ValueError(f"FOMOD options do not span all 4 combinations: {seen_combos}")

    if zip_path is not None:
        if not zip_path.is_file() or zip_path.stat().st_size == 0:
            raise FileNotFoundError(f"Missing or empty release ZIP: {zip_path}")
        with zipfile.ZipFile(zip_path, "r") as zf:
            file_infos = [info for info in zf.infolist() if not info.is_dir()]
            names = [info.filename for info in file_infos]
            if len(names) != len(set(names)):
                raise ValueError("ZIP archive contains duplicate entries")
            for name in names:
                if "\\" in name or name.startswith("/") or ".." in Path(name).parts:
                    raise ValueError(f"Invalid ZIP entry path: {name!r}")
            if set(names) != actual_stage_files:
                raise ValueError(
                    f"ZIP inventory mismatch: missing={sorted(actual_stage_files - set(names))}, "
                    f"extra={sorted(set(names) - actual_stage_files)}"
                )
            for info in file_infos:
                zip_hash = _sha256_bytes(zf.read(info.filename))
                stage_hash = _sha256_file(stage_dir / info.filename)
                if zip_hash != stage_hash:
                    raise ValueError(f"ZIP entry hash mismatch: {info.filename}")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    stage_cmd = sub.add_parser("stage", help="Stage and verify the FOMOD tree.")
    stage_cmd.add_argument("--dist", type=Path, required=True)
    stage_cmd.add_argument("--fomod-src", type=Path, required=True)
    stage_cmd.add_argument("--out", type=Path, required=True)
    stage_cmd.add_argument("--version", required=True)

    verify_cmd = sub.add_parser("verify", help="Verify a staged FOMOD tree and optional ZIP.")
    verify_cmd.add_argument("--stage", type=Path, required=True)
    verify_cmd.add_argument("--dist", type=Path)
    verify_cmd.add_argument("--version")
    verify_cmd.add_argument("--zip", type=Path)

    args = parser.parse_args(argv)
    if args.command == "stage":
        stage_fomod(args.dist, args.fomod_src, args.out, args.version)
    elif args.command == "verify":
        verify_stage(args.stage, dist_dir=args.dist, version=args.version, zip_path=args.zip)
    return 0


if __name__ == "__main__":
    sys.exit(main())
