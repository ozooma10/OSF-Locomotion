"""Pin the catalog to historical bank indices even on machines without source assets."""
import json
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
        self.assertEqual(len(slots), 585)
        self.assertEqual(HOLSTERED[198].slot, "slide.into.sprint.left_foot")
        self.assertEqual(COMBAT[296].slot, "combat.slide.into.run.left_foot")
        self.assertEqual(slots["jump.start.back.left_foot"], "M_Relaxed_Jump_B_Start_Lfoot")
        self.assertEqual(slots["jump.land.left.stand.light.right_foot"], "M_Relaxed_Jump_LR_Land_Stand_Light_Rfoot")
        self.assertEqual(slots["sprint.angle.right.20"], "M_Neutral_Sprint_Loop_F_R_20")
        self.assertEqual(slots["sprint.crossover.forward_left.forward_right.left_foot"],
                         "M_Neutral_Sprint_Diamond_FL_FR_Lfoot")
        self.assertEqual(HOLSTERED[-18:], tuple(replace(c, slot=c.slot.removeprefix("combat.")) for c in COMBAT[-18:]))
        self.assertEqual(slots["walk.forward"], "M_Relaxed_Walk_Loop_F")
        self.assertEqual(slots["run.forward"], "M_Relaxed_Run_Loop_F")
        self.assertEqual(slots["run.turn.left.90.right_foot"], "M_Relaxed_Run_Turn_L_090_Rfoot")
        self.assertEqual(slots["slide.into.sprint.left_foot"], "M_Relaxed_Slide_FootOut_Into_Sprint_Lfoot")
        self.assertEqual(slots["slide.loop"], "M_Relaxed_Slide_FootOut_Loop")
        self.assertEqual(slots["slide.out.crouch"], "M_Relaxed_Slide_FootOut_Out_Moving_Crouch")
        self.assertEqual(slots["combat.walk.forward"], "M_Neutral_Walk_Loop_F")
        self.assertEqual(slots["combat.crouch.stop.forward_right.right_foot"], "M_Neutral_Crouch_Stop_FR_Rtfoot")
        self.assertEqual(slots["combat.slide.into.run.left_foot"], "M_Neutral_Slide_KneesOut_Into_Lfoot")
        self.assertEqual(slots["combat.slide.loop"], "M_Neutral_Slide_KneesOut_Loop")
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

    def test_reject_duplicate_or_malformed_slot(self):
        for slot in ("walk.forward", "invalid..key", ""):
            broken = (replace(COMBAT[0], slot=slot), *COMBAT[1:])
            with self.subTest(slot=slot), mock.patch.object(pack_catalog, "COMBAT", broken):
                with self.assertRaisesRegex(ValueError, "animation slot"):
                    pack_catalog.generate()
