"""Build failures must leave the last published bank usable."""
from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest import SkipTest, TestCase, mock

try:
    import toolkit  # noqa: F401
except ImportError as error:
    raise SkipTest(str(error)) from None
import bank_output
import build_combat_set as combat
import build_holstered_set as holstered


class BankOutputTests(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        # Match build_bank's resolved path even when Windows TMP uses an 8.3 alias.
        self.root = Path(temp.name).resolve()
        self.out = self.root / "published"
        self.vault = self.root / "vault"

    def run_builder(self, builder, missing=None, flags=()):
        # Only fake source discovery. Output validation and publication use real files.
        original = Path.is_file

        def available(path):
            if self.vault in path.parents:
                return path.name != missing
            return original(path)

        argv = ["build", "--vault", str(self.vault), "--rig", str(self.vault / "skeleton.rig"),
                "--out", str(self.out), *flags]
        with mock.patch.object(sys, "argv", argv), mock.patch.object(Path, "is_file", available), \
                redirect_stderr(io.StringIO()) as errors, redirect_stdout(io.StringIO()):
            result = builder.main()
        if missing and result:
            self.assertIn(missing, errors.getvalue())
        return result

    def test_missing_source_stops_before_generation(self):
        cases = [
            (holstered, Path(holstered.HOLSTERED_CLIPS[1][0]).name),
            (holstered, "M_Neutral_Stand_Idle_Loop.uasset"),
            (holstered, "M_Relaxed_Walk_Pose_Lean_Base.uasset"),
            (holstered, holstered.aim_offset_pose_filename("Stand", 45, 0)),
            (combat, Path(combat.COMBAT_CLIPS[-1][0]).name),
        ]
        for existing in (False, True):
            if existing:
                self.out.mkdir()
                (self.out / "holstered_leans.mmlp").write_bytes(b"prior lean")
            for builder, missing in cases:
                with self.subTest(missing=missing, existing=existing), mock.patch.object(builder, "generate") as generate:
                    self.assertEqual(self.run_builder(builder, missing), 1)
                    generate.assert_not_called()
                    if existing:
                        self.assertEqual((self.out / "holstered_leans.mmlp").read_bytes(), b"prior lean")
                    else:
                        self.assertFalse(self.out.exists())

    def test_full_build_propagates_additive_failure(self):
        self.out.mkdir()
        db = self.out / "holstered.mmdb"
        db.write_bytes(b"prior db")
        with mock.patch.object(holstered, "HOLSTERED_CLIPS", []), \
                mock.patch.object(holstered, "load_uefn_skeleton"), mock.patch.object(holstered, "load_starfield_rig"), \
                mock.patch.object(holstered, "load_gasp_clip"), mock.patch.object(holstered, "retarget_clip"), \
                mock.patch.object(holstered, "compute_mesh_space_lean_deltas"), \
                mock.patch.object(holstered, "LevelWalk"), mock.patch.object(holstered, "StandTall"), \
                mock.patch.object(holstered, "ClosedHands"), mock.patch.object(holstered, "IdleStance"), \
                mock.patch.object(holstered, "build_lean_library") as lean, \
                mock.patch.object(holstered, "build_aim_offset_library", return_value=False) as aim:
            for ok in (False, True):
                lean.return_value = ok
                self.assertEqual(self.run_builder(holstered), 1)
                self.assertEqual(aim.call_count, int(ok))
                self.assertEqual(db.read_bytes(), b"prior db")

    def test_locked_destination_rolls_back_then_retry_publishes(self):
        self.out.mkdir()
        db = self.out / "holstered.mmdb"
        table = self.out / "lean.mmlp"
        for p in (db, table):
            p.write_bytes(b"old")

        def generate(stage):
            (stage / table.name).write_bytes(b"new")
            (stage / db.name).write_bytes(b"new")
            return 0

        replace = bank_output._replace

        def locked(src, dst):
            if dst == db:
                raise PermissionError("busy")
            replace(src, dst)

        args = (self.out, [], [db.name, table.name], generate)
        with mock.patch.object(bank_output, "_replace", locked), redirect_stderr(io.StringIO()):
            self.assertEqual(bank_output.build_bank(*args), 1)
        self.assertEqual((db.read_bytes(), table.read_bytes()), (b"old", b"old"))
        with redirect_stdout(io.StringIO()):
            self.assertEqual(bank_output.build_bank(*args), 0)
        self.assertEqual((db.read_bytes(), table.read_bytes()), (b"new", b"new"))

    def test_second_lock_preserves_backup_for_recovery(self):
        self.out.mkdir()
        (self.out / "lean.mmlp").write_bytes(b"prior")
        files = ["lean.mmlp", "data.mmdb"]

        def generate(stage):
            for name in files:
                (stage / name).write_bytes(b"new")
            return 0

        replace = bank_output._replace

        def locked(src, dst):
            if dst.name == "data.mmdb" or src.parent.name.startswith(".published-backup-"):
                raise PermissionError("busy")
            replace(src, dst)

        with mock.patch.object(bank_output, "_replace", locked), redirect_stderr(io.StringIO()) as errors:
            self.assertEqual(bank_output.build_bank(self.out, [], files, generate), 1)
        backup, = self.root.glob(".published-backup-*")
        self.assertIn(str(backup), errors.getvalue())
        self.assertEqual((backup / "lean.mmlp").read_bytes(), b"prior")

    def test_targeted_rebuild_does_not_require_unrelated_sources(self):
        def generate(args, sk, out):
            (out / "holstered_leans.mmlp").write_bytes(b"lean")
            return 0

        with mock.patch.object(holstered, "generate", generate):
            self.assertEqual(self.run_builder(holstered, "M_Relaxed_Stand_Idle_Break_v01.uasset", ["--leans-only"]), 0)
        self.assertEqual((self.out / "holstered_leans.mmlp").read_bytes(), b"lean")
