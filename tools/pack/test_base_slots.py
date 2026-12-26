"""Pin the catalog to historical bank indices even on machines without source assets."""
import json
import struct
from dataclasses import replace
from pathlib import Path
from unittest import TestCase, mock

import pack_catalog
import wall_poses
from base_slots import COMBAT, HOLSTERED


class BaseSlotTests(TestCase):
    def test_historical_clip_order(self):
        assets = Path(__file__).resolve().parents[2] / "assets"
        for bank, clips in (("holstered", HOLSTERED), ("combat", COMBAT)):
            manifest = assets / f"gasp_{bank}" / f"{bank}.mmdb.json"
            expected = json.loads(manifest.read_text(encoding="utf-8"))["clips"]
            self.assertEqual([(Path(c.source).stem, c.loop) for c in clips],
                             [(c["name"], c["isLoop"]) for c in expected])

    def test_slot_identity(self):
        slots = {c.slot: Path(c.source).stem for c in HOLSTERED + COMBAT}
        self.assertEqual(len(slots), 568)
        self.assertEqual(HOLSTERED[198].slot, "jump.start.back.left_foot")
        self.assertEqual(slots["jump.start.back.left_foot"], "M_Relaxed_Jump_B_Start_Lfoot")
        self.assertEqual(slots["jump.land.left.stand.light.right_foot"], "M_Relaxed_Jump_LR_Land_Stand_Light_Rfoot")
        self.assertEqual(slots["sprint.angle.right.20"], "M_Neutral_Sprint_Loop_F_R_20")
        self.assertEqual(slots["sprint.crossover.forward_left.forward_right.left_foot"],
                         "M_Neutral_Sprint_Diamond_FL_FR_Lfoot")
        self.assertEqual(HOLSTERED[-18:], tuple(replace(c, slot=c.slot.removeprefix("combat.")) for c in COMBAT[-20:-2]))
        self.assertEqual([c.slot for c in COMBAT[-2:]], ["combat.slide.left_foot", "combat.slide.right_foot"])
        self.assertEqual(slots["walk.forward"], "M_Relaxed_Walk_Loop_F")
        self.assertEqual(slots["run.forward"], "M_Relaxed_Run_Loop_F")
        self.assertEqual(slots["run.turn.left.90.right_foot"], "M_Relaxed_Run_Turn_L_090_Rfoot")
        self.assertEqual(slots["combat.walk.forward"], "M_Neutral_Walk_Loop_F")
        self.assertEqual(slots["combat.crouch.stop.forward_right.right_foot"], "M_Neutral_Crouch_Stop_FR_Rtfoot")
        self.assertEqual(slots["step.left"], slots["combat.step.left"])

    def test_wall_pose_data(self):
        path = Path(__file__).resolve().parents[2] / "assets/gasp_holstered/wall_reach.json"
        poses = json.loads(path.read_text(encoding="utf-8"))
        self.assertIn("kKeys[4][9][48][4]", wall_poses.generate(poses))
        poses["Sprint_R"]["l_wrist"][3] = [0, 0, 0, 0]
        with self.assertRaisesRegex(ValueError, "rotation"):
            wall_poses.generate(poses)
        del poses["Run_L"]["r_forearm"]
        with self.assertRaisesRegex(ValueError, "48 joints"):
            wall_poses.generate(poses)

    def test_aim_table(self):
        mmao_path = Path(__file__).resolve().parents[2] / "assets/gasp_holstered/holstered_aimoffset.mmao"
        if not mmao_path.is_file():
            self.skipTest("holstered_aimoffset.mmao not built yet")
        raw = mmao_path.read_bytes()
        magic, ver, sc, yc, pc, bc = struct.unpack_from("<4sIIIII", raw, 0)
        self.assertEqual(magic, b"MMAO")
        self.assertEqual(ver, 1)
        self.assertEqual((sc, yc, pc, bc), (2, 7, 3, 16))
        expected_size = 24 + yc * 4 + pc * 4 + bc * 36 + sc * yc * pc * bc * 16
        self.assertEqual(len(raw), expected_size)
        yaws = struct.unpack_from(f"<{yc}f", raw, 24)
        pitches = struct.unpack_from(f"<{pc}f", raw, 24 + yc * 4)
        self.assertEqual(yaws, (-135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0))
        self.assertEqual(pitches, (-90.0, 0.0, 90.0))
        # Center (X=0 [yi=3], Y=0 [pi=1]) for both Stand and Crouch must be exact identity (0,0,0,1).
        q_off = 24 + yc * 4 + pc * 4 + bc * 36
        for stance in range(sc):
            cell_idx = ((stance * pc + 1) * yc + 3) * bc
            for b in range(bc):
                qx, qy, qz, qw = struct.unpack_from("<4f", raw, q_off + (cell_idx + b) * 16)
                self.assertAlmostEqual(qx, 0.0, places=5)
                self.assertAlmostEqual(qy, 0.0, places=5)
                self.assertAlmostEqual(qz, 0.0, places=5)
                self.assertAlmostEqual(qw, 1.0, places=5)

    def test_reject_duplicate_or_malformed_slot(self):
        for slot in ("walk.forward", "invalid..key", ""):
            broken = (replace(COMBAT[0], slot=slot), *COMBAT[1:])
            with self.subTest(slot=slot), mock.patch.object(pack_catalog, "COMBAT", broken):
                with self.assertRaisesRegex(ValueError, "animation slot"):
                    pack_catalog.generate()
