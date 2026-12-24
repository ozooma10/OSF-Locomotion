"""Loose development banks must match the installed slot catalog before deployment."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from base_slots import BaseClip
import dev_banks as banks


class LooseBankTests(unittest.TestCase):
    slots = [BaseClip("combat.slide", "Slide.uasset", False)]
    manifest = {"totalFrames": 1, "frameStrideBytes": 164, "clips": [
        {"name": "Slide", "glb": "clips/Slide.glb", "isLoop": False, "frames": 1, "startFrame": 0}
    ]}

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name) / "gasp_combat"
        self.write_bank(self.folder)
        self.db = self.folder / "combat.mmdb"

    def write_bank(self, folder, *, count=1, loop=False):
        (folder / "clips").mkdir(parents=True, exist_ok=True)
        (folder / "clips/Slide.glb").write_bytes(b"fixture")
        (folder / "combat.mmdb.json").write_text(json.dumps(self.manifest), encoding="utf-8")
        (folder / "combat.mmdb").write_bytes(
            banks.HEADER.pack(b"MMDB", 1, count, 1, 164, 0)
            + banks.ENTRY.pack(b"Slide", b"clips/Slide.glb", 30, 1, 0, loop)
            + bytes(164))

    def check(self, **options):
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            banks.ensure_bank(self.folder, "combat", self.slots, [], **options)

    def test_current_manifest_cannot_hide_stale_binary(self):
        self.check()
        self.write_bank(self.folder, count=0)
        with self.assertRaisesRegex(ValueError, "expected 1 clips"):
            self.check()
        self.write_bank(self.folder, loop=True)
        with self.assertRaisesRegex(ValueError, "combat.slide"):
            self.check()
        self.write_bank(self.folder)
        self.db.write_bytes(self.db.read_bytes()[:-1])
        with self.assertRaisesRegex(ValueError, "length"):
            self.check()

    def test_repair_validates_before_publishing_and_preserves_tracked_files(self):
        manifest = self.folder / "combat.mmdb.json"
        self.write_bank(self.folder, count=0)
        manifest.write_text(json.dumps(self.manifest, indent=4), encoding="utf-8")
        original = manifest.read_bytes()
        stale = self.db.read_bytes()

        def generate(command, **kwargs):
            self.assertEqual(command[2].name, "build_combat_set.py")
            self.write_bank(command[command.index("--out") + 1], loop=bad)
            return subprocess.CompletedProcess(command, 0)

        with patch.object(banks.subprocess, "run", side_effect=generate) as builder:
            bad = True
            with self.assertRaises(ValueError):
                self.check(repair=True)
            self.assertEqual(self.db.read_bytes(), stale)
            bad = False
            self.check(repair=True)
            self.check(repair=True)
            self.assertEqual(builder.call_count, 2)
            self.check(repair=True, newer_than=self.db.stat().st_mtime_ns + 1)
            self.assertEqual(builder.call_count, 3)
        self.check()
        self.assertEqual(manifest.read_bytes(), original)

    def test_missing_clip_and_zero_length_clip(self):
        clip = self.folder / "clips/Slide.glb"
        clip.unlink()
        with self.assertRaisesRegex(ValueError, "Slide.glb"):
            self.check()
        clip.touch()
        with self.assertRaisesRegex(ValueError, "Slide.glb"):
            self.check()
