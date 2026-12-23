"""Offline unit tests for OSF Locomotion FOMOD staging and verification."""
from __future__ import annotations

import json
import tempfile
import unittest
import zipfile
from pathlib import Path

import stage_fomod as sf

REPO_ROOT = Path(__file__).resolve().parents[1]
ASSETS_INI = REPO_ROOT / "assets" / "OSF Locomotion.ini"
ASSETS_SCHEMA = REPO_ROOT / "assets" / "settings" / "osf.locomotion.json"
FOMOD_SRC = REPO_ROOT / "packaging" / "fomod"


def _make_fake_dist(root: Path) -> Path:
    dist = root / "dist"
    (dist / sf.DLL_REL).parent.mkdir(parents=True, exist_ok=True)
    (dist / sf.DLL_REL).write_bytes(b"MZ-fake-release-dll")
    (dist / sf.PACK_REL).parent.mkdir(parents=True, exist_ok=True)
    (dist / sf.PACK_REL).write_bytes(b"fake-locomotion-ozzpack")
    (dist / sf.FEMALE_PACK_REL).parent.mkdir(parents=True, exist_ok=True)
    (dist / sf.FEMALE_PACK_REL).write_bytes(b"fake-female-ozzpack")
    for menu_rel in sf.MENU_RELS:
        (dist / menu_rel).parent.mkdir(parents=True, exist_ok=True)
        (dist / menu_rel).write_bytes(b"FWS-fake-menu")
    (dist / sf.INI_REL).parent.mkdir(parents=True, exist_ok=True)
    (dist / sf.INI_REL).write_bytes(ASSETS_INI.read_bytes())
    (dist / sf.SCHEMA_REL).parent.mkdir(parents=True, exist_ok=True)
    (dist / sf.SCHEMA_REL).write_bytes(ASSETS_SCHEMA.read_bytes())
    return dist


def _zip_dir(src: Path, out_zip: Path) -> None:
    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for file_path in sorted(p for p in src.rglob("*") if p.is_file()):
            zf.write(file_path, arcname=file_path.relative_to(src).as_posix())


class TestStageFomod(unittest.TestCase):
    def test_render_ini_variants_and_roundtrip(self) -> None:
        base = ASSETS_INI.read_text(encoding="utf-8", newline="")
        self.assertEqual(sf.render_ini(base, motion_matching=True, directional=True), base)

        mm_only = sf.render_ini(base, motion_matching=True, directional=False)
        self.assertIn("MotionMatching = true", mm_only)
        self.assertIn("DirectionalMovement = false", mm_only)
        self.assertEqual(mm_only.count("\r\n"), base.count("\r\n"))

        dir_only = sf.render_ini(base, motion_matching=False, directional=True)
        self.assertIn("MotionMatching = false", dir_only)
        self.assertIn("DirectionalMovement = true", dir_only)

        framework_only = sf.render_ini(base, motion_matching=False, directional=False)
        self.assertIn("MotionMatching = false", framework_only)
        self.assertIn("DirectionalMovement = false", framework_only)

    def test_render_schema_preserves_formatting_and_order(self) -> None:
        base = ASSETS_SCHEMA.read_text(encoding="utf-8", newline="")
        self.assertEqual(sf.render_schema(base, motion_matching=True, directional=True), base)

        base_json = json.loads(base)
        for preset in sf.PRESETS:
            rendered = sf.render_schema(
                base,
                motion_matching=preset.motion_matching,
                directional=preset.directional,
            )
            parsed = json.loads(rendered)
            self.assertEqual(list(parsed["groups"].keys()), list(base_json["groups"].keys()))
            defaults = sf._schema_defaults(rendered)
            self.assertIs(defaults["locomotion.motionMatching"], preset.motion_matching)
            self.assertIs(defaults["locomotion.directional"], preset.directional)
            self.assertIs(defaults["locomotion.enabled"], True)
            # Verify float literals like 0.70 / 10.00 were preserved verbatim.
            self.assertIn('"min": 0.70', rendered)
            self.assertIn('"max": 10.00', rendered)

    def test_stamp_info_xml_handles_semver_and_prerelease(self) -> None:
        base = (FOMOD_SRC / "info.xml").read_text(encoding="utf-8", newline="")
        stamped = sf.stamp_info_xml(base, "1.2.3-rc1")
        self.assertIn('<Version MachineVersion="1.2.3">1.2.3-rc1</Version>', stamped)

    def test_stage_and_verify_with_zip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dist = _make_fake_dist(root)
            stage = root / "fomod"
            files = sf.stage_fomod(dist, FOMOD_SRC, stage, "1.1.0")
            # 5 Core + 4*2 Presets + 3 fomod + 11 licenses = 27 files
            self.assertEqual(len(files), 27)

            archive = root / "OSF Locomotion-1.1.0.zip"
            _zip_dir(stage, archive)
            sf.verify_stage(stage, dist_dir=dist, version="1.1.0", zip_path=archive)

    def test_verify_rejects_stray_file_and_corrupted_preset(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dist = _make_fake_dist(root)
            stage = root / "fomod"
            sf.stage_fomod(dist, FOMOD_SRC, stage, "1.1.0")

            # Stray PDB in Core must fail verification.
            stray = stage / "Core" / "SFSE" / "Plugins" / "OSF Locomotion.pdb"
            stray.write_bytes(b"pdb")
            with self.assertRaisesRegex(ValueError, "unexpected files"):
                sf.verify_stage(stage, dist_dir=dist, version="1.1.0")
            stray.unlink()

            # Swapping MotionMatching in FrameworkOnly must fail verification.
            bad_ini = stage / "Presets" / "FrameworkOnly" / sf.INI_REL
            original = bad_ini.read_text(encoding="utf-8", newline="")
            bad_ini.write_text(original.replace("MotionMatching = false", "MotionMatching = true"), encoding="utf-8", newline="")
            with self.assertRaisesRegex(ValueError, "MotionMatching mismatch"):
                sf.verify_stage(stage, dist_dir=dist, version="1.1.0")
            bad_ini.write_text(original, encoding="utf-8", newline="")

            # Corrupting a ZIP entry must fail verification.
            archive = root / "bad.zip"
            _zip_dir(stage, archive)
            with zipfile.ZipFile(archive, "a") as zf:
                zf.writestr("Core/extra.txt", b"stray")
            with self.assertRaisesRegex(ValueError, "ZIP inventory mismatch"):
                sf.verify_stage(stage, dist_dir=dist, version="1.1.0", zip_path=archive)


if __name__ == "__main__":
    unittest.main()
