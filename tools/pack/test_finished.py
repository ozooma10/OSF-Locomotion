"""A build may only use animation files that match the record."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import finished


class FinishedTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.assets = Path(temp.name)
        few = patch.dict(finished.BANKS, {bank: files[:6] for bank, files in finished.BANKS.items()})
        few.start()
        self.addCleanup(few.stop)
        for folder, files in {**finished.BANKS, "packs": finished.PACKS}.items():
            for name in files:
                path = self.assets / folder / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(name.encode())
        finished.record(self.assets)

    def test_recorded_files_pass(self):
        finished.check(self.assets, "clips")
        finished.check(self.assets, "packs")

    def test_changed_clip_names_its_library(self):
        clip = self.assets / "gasp_combat" / finished.BANKS["gasp_combat"][1]
        clip.write_bytes(clip.read_bytes()[::-1])
        with self.assertRaisesRegex(ValueError, "gasp_combat in"):
            finished.check(self.assets, "clips")
        finished.check(self.assets, "packs")

    def test_changed_pack_does_not_block_the_loose_clips(self):
        (self.assets / "packs" / finished.PACKS[1]).write_bytes(b"other")
        with self.assertRaisesRegex(ValueError, "Female"):
            finished.check(self.assets, "packs")
        finished.check(self.assets, "clips")

    def test_missing_file_or_record(self):
        (self.assets / "gasp_holstered/holstered_leans.mmlp").unlink()
        with self.assertRaisesRegex(OSError, "holstered_leans"):
            finished.check(self.assets, "clips")
        (self.assets / finished.RECORD).unlink()
        with self.assertRaises(OSError):
            finished.check(self.assets, "packs")


if __name__ == "__main__":
    unittest.main()
