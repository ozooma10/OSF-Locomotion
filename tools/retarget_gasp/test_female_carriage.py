"""Tests for the female loops made from Epic's own and for the clips that take after them."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT
from build_female_pack import _levels_gaze
from female_carriage import IDLE, JOG, REST, SIDE_JOG, SPRINT, WALK, CarriageReference, carry, rest_on_right
from female_gait import FemaleGait, Skeleton, q_conj, q_exp, q_log, q_mul, unit
from retarget_starfield import load_starfield_rig, retarget_clip
from test_female_gait import TransferChecks
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"
CLIPS = {"idle": ("Idle/M_Relaxed_Stand_Idle_Loop.uasset", IDLE), "walk": ("Walk/M_Relaxed_Walk_Loop_F.uasset", WALK),
         "jog": ("Run/M_Relaxed_Run_Loop_F.uasset", JOG), "sprint": ("Sprint/M_Relaxed_Sprint_Loop_F.uasset", SPRINT)}


def bend(world_pos, root, joint, end):
    """How far a limb is from straight, in degrees."""
    upper, lower = world_pos[:, joint] - world_pos[:, root], world_pos[:, end] - world_pos[:, joint]
    return np.degrees(np.arccos((unit(upper) * unit(lower)).sum(1)))


def elbows(skeleton, world_pos):
    return np.array([bend(world_pos, *arm[1:]) for arm in skeleton.arms])


def knees(skeleton, world_pos):
    return np.array([bend(world_pos, *leg[:3]) for leg in skeleton.legs])


def lean(skeleton, index, world_pos):
    """Average forward lean from the hip joints to the neck, in degrees."""
    trunk = world_pos[:, index["C_Neck"]] - world_pos[:, [leg[0] for leg in skeleton.legs]].mean(1)
    return np.degrees(np.arctan2(trunk[:, 1], trunk[:, 2])).mean()


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class CarriageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        uefn, rig = load_uefn_skeleton(UEFN), load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index, cls.pairs = Skeleton(rig), rig.name_to_idx, {}
        for name, (source, carriage) in CLIPS.items():
            clip = retarget_clip(load_gasp_clip(DEFAULT_VAULT / "Animations" / source, uefn), uefn, rig, is_loop=True,
                                 apply_gaze_leveling=_levels_gaze(source))
            motion = FemaleGait._motion(clip)
            before = motion.pos.copy(), motion.rot.copy()
            cls.pairs[name] = motion, carry(motion, cls.skeleton, cls.index, carriage), carriage, before

    def world(self, motion):
        return self.skeleton.world(motion.pos, motion.rot)

    def turned(self, motion, bone):
        """World rotation of a bone from its bind pose: tip, roll and turn in degrees."""
        i = self.index[bone]
        return np.degrees(q_log(q_mul(self.world(motion)[1][:, i], q_conj(self.skeleton.world_bind[i]))))

    def test_source_is_untouched_and_loops_close(self):
        for name, (source, new, _, before) in self.pairs.items():
            with self.subTest(name):
                np.testing.assert_array_equal(source.pos, before[0])
                np.testing.assert_array_equal(source.rot, before[1])
                np.testing.assert_array_equal(new.pos[0], new.pos[-1])
                np.testing.assert_array_equal(new.rot[0], new.rot[-1])

    def test_feet_land_where_epic_put_them(self):
        for name, (source, new, carriage, _) in self.pairs.items():
            old, now = (self.world(motion)[0] for motion in (source, new))
            ankles = [leg[2] for leg in self.skeleton.legs]
            centre = old[:, ankles, 0].mean()
            wanted = old[:, ankles].copy()
            wanted[..., 0] = centre + (wanted[..., 0] - centre) * carriage.stance
            down = source.contact.T >= 0.5
            with self.subTest(name):
                self.assertLess(np.linalg.norm(now[:, ankles] - wanted, axis=-1)[down].max(), 0.004)

    def test_hips_and_chest_turn_as_far_as_they_should(self):
        def further(angles, share):
            """What scaling a turn around its average adds. The last frame of a loop repeats the first."""
            return (share - 1) * (angles[:, 2] - angles[:-1, 2].mean())

        for name in ("walk", "jog", "sprint"):
            source, new, carriage, _ = self.pairs[name]
            hips, chest = self.turned(source, "C_Hips"), self.turned(source, "C_Chest")
            tilt = np.zeros_like(hips) + [carriage.pelvis, 0.0, 0.0]
            tilt[:, 2] = further(hips, carriage.hip_turn)
            hips = np.degrees(q_log(q_mul(q_exp(np.radians(tilt)), q_exp(np.radians(hips)))))
            chest = chest[:, 2] + further(chest, carriage.chest_turn)
            with self.subTest(name):
                # The last frame of a loop becomes a copy of the first.
                np.testing.assert_allclose(self.turned(new, "C_Hips")[:-1], hips[:-1], atol=1e-4)
                self.assertLess(np.abs(self.turned(new, "C_Chest")[:, 2] - chest).max(), 1.0)

    def sway(self, motion, *bones):
        return np.ptp(self.world(motion)[0][:, [self.index[bone] for bone in bones], 0].mean(1))

    def test_walking_hips_sway_without_the_shoulders(self):
        source, new, _, _ = self.pairs["walk"]
        self.assertGreater(self.sway(new, "COM"), 0.75 * self.sway(source, "COM"))
        self.assertLess(self.sway(new, "C_Head"), 0.55 * self.sway(source, "C_Head"))
        self.assertLess(self.sway(new, "L_Biceps", "R_Biceps"), 0.6 * self.sway(source, "L_Biceps", "R_Biceps"))
        tip = [np.ptp(self.turned(motion, "C_Chest")[:, 1]) for motion in (source, new)]
        self.assertLess(tip[1], 0.6 * tip[0])

    def test_no_joint_moves_more_abruptly(self):
        """Across the seam too. Allowance is in metres per second squared."""
        for name, (source, new, _, _) in self.pairs.items():
            def jolt(motion, bone):
                path = self.world(motion)[0][:-1, self.index[bone]]
                path = np.concatenate([path, path[:2]])
                return np.linalg.norm(np.diff(path, 2, axis=0), axis=1).max() * motion.fps ** 2

            for bone in ("C_Head", "L_Calf", "R_Calf", "L_Wrist", "R_Wrist"):
                with self.subTest(f"{name} {bone}"):
                    self.assertLess(jolt(new, bone), 1.1 * jolt(source, bone) + 1.0)

    def test_hands_stay_clear_of_the_hips(self):
        for name, (source, new, _, _) in self.pairs.items():
            for side in "LR":
                wrist, hip = self.index[f"{side}_Wrist"], self.index[f"{side}_Thigh"]
                epic, hers = (np.linalg.norm(pos[:, wrist] - pos[:, hip], axis=1).min()
                              for pos in (self.world(motion)[0] for motion in (source, new)))
                with self.subTest(f"{name} {side}"):
                    self.assertGreater(hers, min(0.125, epic - 0.005))

    def test_the_jog_is_upright_with_folded_arms(self):
        source, new, _, _ = self.pairs["jog"]
        old, now = (self.world(motion)[0] for motion in (source, new))
        self.assertLess(lean(self.skeleton, self.index, now), lean(self.skeleton, self.index, old) - 5)
        self.assertGreater(lean(self.skeleton, self.index, now), 5)
        folded = elbows(self.skeleton, now)
        np.testing.assert_allclose(folded.mean(1), JOG.arms.elbow, atol=0.5)
        self.assertLess(np.ptp(folded, axis=1).max(), 0.5 * np.ptp(elbows(self.skeleton, old), axis=1).min())
        for _, biceps, _, wrist in self.skeleton.arms:
            drop = [(pos[:, biceps] - pos[:, wrist])[:, 2].mean() for pos in (old, now)]
            self.assertLess(drop[1], drop[0] - 0.03)
        # Raising the pelvis must not carry the legs along.
        thighs = [leg[0] for leg in self.skeleton.legs]
        moved = (now[:, thighs] - old[:, thighs]).mean((0, 1))
        self.assertLess(np.abs(moved[1:]).max(), 0.01)

    def test_the_idle_rests_on_the_right_leg(self):
        upright = self.pairs["idle"][1]
        new = rest_on_right(upright, self.skeleton, self.index, REST)
        np.testing.assert_array_equal(new.pos[0], new.pos[-1])
        np.testing.assert_array_equal(new.rot[0], new.rot[-1])
        world = self.world(new)[0]
        left, right = (world[:, leg[:3]] for leg in self.skeleton.legs)
        before = self.world(upright)[0]
        for leg in self.skeleton.legs:
            self.assertLess(np.ptp(world[:, leg[2]] - before[:, leg[2]], axis=0).max(), 0.004)
        across = (world[:, self.skeleton.com, 0] - left[:, 2, 0]) / (right[:, 2, 0] - left[:, 2, 0])
        self.assertGreater(across.min(), 0.7)
        self.assertLess(across.max(), 0.95)
        self.assertGreater((right[:, 0, 2] - left[:, 0, 2]).min(), 0.01)
        left_knee, right_knee = knees(self.skeleton, world).mean(1)
        self.assertGreater(left_knee, right_knee + 8)
        self.assertLess(right_knee, 18)
        self.assertLess(abs(self.turned(new, "C_Head")[:, 1].mean()), 2)


@unittest.skipUnless(UEFN.is_file() and DEFAULT_RIG.is_file(), "needs the GASP vault and a Starfield rig")
class CarriageTransferTests(TransferChecks, unittest.TestCase):
    @classmethod
    def learn(cls, load):
        cls.load = staticmethod(load)
        return FemaleGait(cls.rig, CarriageReference(cls.rig), load)

    def test_the_walk_in_the_pack_keeps_its_hips_under_steady_shoulders(self):
        def sway(clip, *bones):
            return np.ptp(self.world(clip)[0][:, [self.rig.name_to_idx[bone] for bone in bones], 0].mean(1))

        epic, hers = (clips["M_Relaxed_Walk_Loop_F"] for clips in (self.epic, self.hers))
        self.assertGreater(sway(hers, "COM"), 0.8 * sway(epic, "COM"))
        self.assertLess(sway(hers, "C_Head"), 0.55 * sway(epic, "C_Head"))
        self.assertLess(sway(hers, "L_Biceps", "R_Biceps"), 0.65 * sway(epic, "L_Biceps", "R_Biceps"))

    def test_walking_knees_straighten(self):
        """A calmer bounce and soft leg limits once kept them near 25 degrees, which looked crouched."""
        clip = self.hers["M_Relaxed_Walk_Loop_F"]
        contact = self.gait._motion(clip).contact[:, :-1] >= 0.5
        landing, loaded = [], []
        for knee, down in zip(knees(self.gait.skeleton, self.world(clip)[0])[:, :-1], contact):
            for start in np.flatnonzero(down & ~np.roll(down, 1)):
                stance = np.roll(knee, -start)[:np.argmin(np.roll(down, -start))]
                landing.append(stance[0])
                loaded.extend(stance[int(0.35 * len(stance)):int(0.7 * len(stance))])
        self.assertLess(np.mean(landing), 22)
        self.assertLess(np.mean(loaded), 20)

    def test_the_sprint_twists_under_level_shoulders_with_even_arms(self):
        skeleton, chest = self.gait.skeleton, self.rig.name_to_idx["C_Chest"]

        def range_of(clip, bone, axis):
            """How far a bone tips to the side (1) or turns (2), in degrees."""
            turned = q_log(q_mul(self.world(clip)[1][:, bone], q_conj(skeleton.world_bind[bone])))
            return np.degrees(np.ptp(turned[:, axis]))

        for style in ("Relaxed", "Neutral"):
            epic = self.load(f"Sprint/M_{style}_Sprint_Loop_F.uasset")
            hers = self.gait.apply(epic)
            with self.subTest(style):
                self.assertGreater(range_of(hers, skeleton.hips, 2), 1.3 * range_of(epic, skeleton.hips, 2))
                self.assertGreater(range_of(hers, chest, 2), 1.25 * range_of(epic, chest, 2))
                self.assertLess(range_of(hers, chest, 1), 0.7 * range_of(epic, chest, 1))
                world = self.world(hers)[0]
                np.testing.assert_allclose(elbows(skeleton, world).mean(1), 95, atol=2)
                left, right = (np.ptp(np.arctan2(upper[:, 1], -upper[:, 2])) for upper in (
                    world[:, forearm] - world[:, biceps] for _, biceps, forearm, _ in skeleton.arms))
                self.assertLess(abs(left / right - 1), 0.1)

    def test_a_jump_is_upright_with_folded_arms_and_calm_joints(self):
        skeleton, index = self.gait.skeleton, self.rig.name_to_idx
        for name, seen in (("F_Start_Stand_Lfoot", slice(20, 48)), ("F_Start_Run_Rfoot", slice(12, 44)),
                           ("LL_Start_Lfoot", slice(12, 60)), ("Loop_Fall", slice(None))):
            epic = self.load(f"Jump/M_Relaxed_Jump_{name}.uasset", loop=name == "Loop_Fall")
            source, hers = self.world(epic)[0], self.world(self.gait.apply(epic))[0]
            with self.subTest(name):
                self.assertLess(lean(skeleton, index, hers[seen]), lean(skeleton, index, source[seen]) - 7)
                self.assertGreater(elbows(skeleton, hers[seen]).mean(), elbows(skeleton, source[seen]).mean() + 12)
                left, right = (hers[:, leg[1], 0] for leg in skeleton.legs)
                self.assertGreater((right - left)[seen].min(), 0.08)
                for _, biceps, forearm, _ in skeleton.arms:
                    def snap(world):
                        return np.linalg.norm(np.diff(unit(world[:, forearm] - world[:, biceps]), 2, axis=0), axis=1)

                    self.assertLess((snap(hers) - snap(source)).max(), 0.05)

    def test_a_landing_ends_in_the_gait_it_lands_in(self):
        for name in ("F_Land_Stand_Light_Rfoot", "F_Land_Run_Light_Lfoot"):
            epic = self.load(f"Jump/M_Relaxed_Jump_{name}.uasset", loop=False)
            hers, flight = self.gait.apply(epic), self.gait.flight
            self.gait.flight = None
            try:
                grounded = self.gait.apply(epic)
            finally:
                self.gait.flight = flight
            down = next(i for i, frame in enumerate(epic.features) if max(frame.contact_l, frame.contact_r) >= 0.5)
            with self.subTest(name):
                away = np.linalg.norm(self.world(hers)[0] - self.world(grounded)[0], axis=2).max(1)
                self.assertGreater(away[down], 0.05)
                self.assertLess(away[down + 27:].max(), 0.005)

    def swings(self, clip):
        """How far each hand travels ahead and back of the shoulders, in metres."""
        world, arms = self.world(clip)[0], np.array(self.gait.skeleton.arms)
        return np.ptp(world[:, arms[:, 3], 1] - world[:, arms[:, 1], 1].mean(1, keepdims=True), axis=0)

    def test_hands_swing_evenly_in_every_forward_walk(self):
        """Epic's left hand swings up to twice as far as the right. One that swings little keeps what it has."""
        limit = 0.30
        for name in ("Relaxed_Walk_Loop_F", "Relaxed_Walk_Slope_up_Loop_F", "Relaxed_Walk_Slope_down_Loop_F",
                     "Neutral_Walk_Arc_F_Wide_L", "Neutral_Walk_Arc_F_Small_R"):
            clip = self.load(f"Walk/M_{name}.uasset")
            epic, hers = self.swings(clip), self.swings(self.gait.apply(clip))
            with self.subTest(name):
                self.assertLess(hers.max(), limit + 0.04)  # a chest that turns more adds to it
                self.assertGreater((hers / np.minimum(epic, limit)).min(), 0.9)

    def test_strafes_keep_their_arms(self):
        """Calming those as well makes the hands of a short sidestep move more, not less."""
        clip = self.load("Walk/M_Relaxed_Walk_Loop_B.uasset")
        np.testing.assert_allclose(self.swings(self.gait.apply(clip)), self.swings(clip), atol=0.02)

    def test_starts_and_stops_meet_the_calmer_arms(self):
        epic, hers = (self.world(clips["M_Relaxed_Walk_Loop_F"])[0] for clips in (self.epic, self.hers))
        wrists = [arm[3] for arm in self.gait.skeleton.arms]
        for name, end in (("Start_F_Lfoot", -1), ("Start_F_Rfoot", -1), ("Stop_F_Lfoot", 0), ("Stop_F_Rfoot", 0)):
            clip = self.load(f"Walk/M_Relaxed_Walk_{name}.uasset", False)
            gaps = np.linalg.norm(epic - self.world(clip)[0][end], axis=2).max(1)
            with self.subTest(name):
                self.assertLess(gaps.min(), 0.01)
                new = self.world(self.gait.apply(clip))[0][end]
                self.assertLess(np.linalg.norm((hers[gaps.argmin()] - new)[wrists], axis=1).max(), 0.025)

    def test_the_body_stays_over_the_feet_while_she_stands(self):
        """The largest fidget sways as far as a foot. A left turn lifts the leg she rests on. Limits are in metres."""
        ankles = [leg[2] for leg in self.gait.skeleton.legs]
        for name, limit in (("Idle_Break_v12", 0.02), ("Turn_090_L", 0.055), ("Turn_180_L", 0.07)):
            clip = self.load(f"Idle/M_Relaxed_Stand_{name}.uasset", False)
            world = self.world(self.gait.apply(clip))[0]
            feet, body = world[:, ankles, 0], world[:, self.gait.skeleton.com, 0]
            with self.subTest(name):
                self.assertLess(np.maximum(feet.min(1) - body, body - feet.max(1)).max(), limit)

    def test_fidgets_shift_the_weight_under_a_steady_trunk(self):
        """Epic's actor bends to the side in one, turns in the next and does both in the last."""
        skeleton, index = self.gait.skeleton, self.rig.name_to_idx
        ankles, toes = ([leg[k] for leg in skeleton.legs] for k in (2, 3))
        for name in ("v10", "v08", "v12"):
            clip = self.load(f"Idle/M_Relaxed_Stand_Idle_Break_{name}.uasset", False)
            fidget = self.gait.apply(clip)
            (epic, epic_rot), (hers, rot) = self.world(clip), self.world(fidget)
            chest = index["C_Chest"]
            tilt, epic_tilt = (np.degrees(q_log(q_mul(r[:, chest], q_conj(r[:1, chest])))) for r in (rot, epic_rot))
            weight = hers[:, skeleton.com, 0] - hers[:, ankles, 0].mean(1)
            with self.subTest(name):
                self.assertLess(np.abs(tilt).max(0)[1], 12)
                self.assertLess(np.abs(tilt).max(0)[2], 25)
                self.assertGreater(np.abs(epic_tilt).max(0)[1:].max(), 22)
                self.assertGreater(weight[0], 0.05)
                self.assertLess(weight.min(), 0.02)
                np.testing.assert_allclose(hers[:, toes, 2], epic[:, toes, 2], atol=0.02)
                idle = self.world(self.hers["M_Relaxed_Stand_Idle_Loop"])[0]
                for end in (0, -1):
                    self.assertLess(np.linalg.norm(idle - hers[end], axis=2).max(1).min(), 0.02)

    def test_fidgeting_hands_stay_calm_and_clear_of_the_legs(self):
        """He slaps his thigh in the first and leans over his right hand in the second."""
        skeleton = self.gait.skeleton
        for name in ("v05", "v10"):
            clip = self.load(f"Idle/M_Relaxed_Stand_Idle_Break_{name}.uasset", False)
            epic, hers = (self.world(version)[0] for version in (clip, self.gait.apply(clip)))
            for side, (leg, arm) in enumerate(zip(skeleton.legs, skeleton.arms)):
                hip, thigh, hand = hers[:, leg[0]], hers[:, leg[1]] - hers[:, leg[0]], hers[:, arm[3]]
                along = (((hand - hip) * thigh).sum(1) / (thigh ** 2).sum(1)).clip(0, 1)[:, None]
                jolt, epic_jolt = (np.linalg.norm(np.diff(p[:, arm[3]], 2, axis=0), axis=1).max() for p in (hers, epic))
                with self.subTest(name, side=side):
                    self.assertGreater(np.linalg.norm(hand - hip - along * thigh, axis=1).min(), 0.11)
                    self.assertLess(jolt, max(epic_jolt * 1.1, 0.006))

    def test_strafes_fold_the_arms_without_tipping_back(self):
        """Epic's own strafes are upright, so her jog's lift stays out of them."""
        skeleton, index = self.gait.skeleton, self.rig.name_to_idx
        for direction in ("LL", "BL", "B", "BR", "RL"):
            clip = self.load(f"Run/M_Relaxed_Run_Loop_{direction}.uasset")
            old, new = (self.world(version)[0] for version in (clip, self.gait.apply(clip)))
            with self.subTest(direction):
                self.assertGreater(lean(skeleton, index, new), lean(skeleton, index, old) - 3)
                np.testing.assert_allclose(elbows(skeleton, new).mean(1), SIDE_JOG.arms.elbow, atol=2)

    def test_clips_meet_the_idle(self):
        """Also those that lift the leg she rests on at once."""
        epic, hers = (self.world(clips["M_Relaxed_Stand_Idle_Loop"])[0] for clips in (self.epic, self.hers))
        for name, end in (("Walk/M_Relaxed_Walk_Start_F_Rfoot", 0), ("Walk/M_Relaxed_Walk_Start_F_Lfoot", 0),
                          ("Idle/M_Relaxed_Stand_Turn_090_R", 0), ("Walk/M_Relaxed_Walk_Stop_F_Rfoot", -1)):
            clip = self.load(f"{name}.uasset", False)
            gaps = np.linalg.norm(epic - self.world(clip)[0][end], axis=2).max(1)
            with self.subTest(name):
                self.assertLess(gaps.min(), 0.01)
                new = self.world(self.gait.apply(clip))[0][end]
                self.assertLess(np.linalg.norm(hers[gaps.argmin()] - new, axis=1).max(), 0.02)

    def test_sneaking_stays_as_it_is(self):
        for name in ("M_Neutral_Crouch_Idle_Loop", "M_Neutral_Crouch_Loop_LL"):
            moved = self.world(self.hers[name])[0] - self.world(self.epic[name])[0]
            with self.subTest(name):
                self.assertLess(np.linalg.norm(moved, axis=2).max(), 0.02)


if __name__ == "__main__":
    unittest.main()
