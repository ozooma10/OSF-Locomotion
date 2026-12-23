"""Tests for carrying a female gait into any clip, with the game's own animations as the reference."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG, DEFAULT_VAULT, GAME_ANIMATIONS
from ba2_reader import Ba2Archive
from build_female_pack import _levels_gaze
from female_gait import (
    ARM, IDLE, LEG, SPINE, TWIST_SHARES, WALK, FemaleGait, GameReference, Motion, Skeleton, _average_stride, _foot_phase, _lookup,
    _loop_phase, _solve_leg, _travel, _without_flickers, q_conj, q_exp, q_log, q_mul, q_unit, read_game_clip, smooth,
    turn, unit, wrap)
from retarget_starfield import SfBone, StarfieldRig, compute_fk, load_starfield_rig, retarget_clip
from uasset_reader import load_gasp_clip, load_uefn_skeleton

UEFN = DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset"


def _rig():
    """A small upright body with every bone the module names."""
    parents = {"Root": None, "COM": "Root", "C_Hips": "COM"}
    offsets = {"COM": (0, 0, 1)}
    for parent, bone in zip(("COM", *SPINE[1:]), SPINE[1:]):
        parents[bone], offsets[bone] = parent, (0, 0, 0.08)
    for side, x in (("L", -0.1), ("R", 0.1)):
        for chain, root, step in ((ARM, "C_Chest", (x, 0, 0)), (LEG, "C_Hips", (0, 0.01, -0.4))):
            for parent, bone in zip((None, *chain), chain):
                parents[f"{side}_{bone}"] = f"{side}_{parent}" if parent else root
                offsets[f"{side}_{bone}"] = step
        offsets[f"{side}_Thigh"], offsets[f"{side}_Toe"] = (x, 0, 0), (0, 0.15, -0.08)
        offsets[f"{side}_Foot"] = (0, -0.02, -0.4)
    for bone, helpers in TWIST_SHARES.items():
        parents.update({helper: bone for helper in helpers})
    names = list(parents)
    bones = [SfBone(i, name, names.index(parents[name]) if parents[name] else -1, (0.0, 0.0, 0.0, 1.0),
                    tuple(map(float, offsets.get(name, (0, 0, 0))))) for i, name in enumerate(names)]
    world = compute_fk([b.parent for b in bones], [b.bind_pos for b in bones], [b.bind_rot for b in bones])
    return StarfieldRig(bones, {b.name: b.idx for b in bones}, *world)


class StepTests(unittest.TestCase):
    def test_brief_contact_changes_are_not_steps(self):
        contact = np.array([0.0] * 10 + [1.0] * 2 + [0.0] * 8 + [1.0] * 12 + [0.0] * 1 + [1.0] * 12 + [0.0] * 10)
        clean = _without_flickers(contact, np.full(len(contact), 1.5), 30.0)
        self.assertEqual(list(np.flatnonzero(np.diff(clean))), [19, 44])

    def test_a_sprint_step_may_last_one_frame(self):
        contact = np.array([0.0] * 6 + [1.0] + [0.0] * 14 + [1.0] * 3 + [0.0] * 6)
        np.testing.assert_array_equal(_without_flickers(contact, np.full(len(contact), 7.2), 30.0), contact)

    def test_a_missing_step_does_not_hold_the_phase_back(self):
        contact = np.tile([1.0] * 6 + [0.0] * 9, 5)
        contact[30:36] = 0.0
        frames = np.arange(len(contact))
        down, up = np.full(len(contact), 0.0), np.full(len(contact), 0.4)
        phase = _foot_phase(contact, down, up, frames / 15, (False, False))
        self.assertLess(np.abs(phase - phase[0] - frames / 15).max(), 0.08)

    def test_phase_gains_one_stride_per_landing(self):
        # Uneven steps, as in a start or a turn.
        steps = (1.0, 9), (0.0, 14), (1.0, 22), (0.0, 11), (1.0, 13), (0.0, 12)
        contact = np.concatenate([np.tile(on, n) for on, n in steps])
        frames = np.arange(len(contact))
        down, up = np.full(len(contact), 0.98), np.full(len(contact), 0.55)
        phase = _foot_phase(contact, down, up, frames / 30, (False, False))
        self.assertTrue((np.diff(phase) > 0).all())
        self.assertLess(np.diff(phase).max(), 0.06)
        landings = np.flatnonzero(np.diff(contact) > 0) + 0.5
        self.assertAlmostEqual(np.diff(np.interp(landings, frames, phase))[0], 1.0, places=2)
        # A body at rest does not walk on.
        halted = _foot_phase(contact, down, up, frames / 10, (True, True))
        self.assertAlmostEqual(halted[0], halted[1])
        self.assertAlmostEqual(halted[-1], halted[-2])

    def test_easing_can_keep_the_first_and_last_value(self):
        values = np.random.default_rng(1).normal(0, 1, (12, 2)).cumsum(0)
        eased = smooth(values, 3.0, keep_ends=True)
        np.testing.assert_allclose(eased[[0, -1]], values[[0, -1]], atol=1e-12)
        self.assertLess(np.abs(np.diff(eased, 2, axis=0)).max(), np.abs(np.diff(values, 2, axis=0)).max())

    def test_speed_ignores_the_dip_as_a_turn_reverses(self):
        velocity = np.concatenate([np.full(20, 3.8), np.linspace(3.8, -3.8, 8), np.full(20, -3.8)])
        root = np.stack([np.zeros(len(velocity)), np.cumsum(velocity) / 30], 1)
        speed, _ = _travel(Motion(np.zeros((48, 1, 3)), np.zeros((48, 1, 4)), root, np.zeros(48), 30.0))
        self.assertGreater(speed.min(), 3.0)


class PoseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = _rig()
        cls.skeleton = Skeleton(cls.rig)
        random = np.random.default_rng(4)
        cls.pos = np.repeat(cls.skeleton.bind_pos[None], 6, 0)
        cls.rot = q_exp(random.normal(0, 0.15, (6, len(cls.rig.bones), 3)))
        cls.rot[:, 0] = (0, 0, 0, 1)

    def test_leg_reaches_the_floor_without_stretching(self):
        skeleton, rot = self.skeleton, self.rot.copy()
        world_pos, world_rot = skeleton.world(self.pos, rot)
        thigh, calf, foot, _ = skeleton.legs[0]
        target = world_pos[:, thigh] + [0.05, 0.12, -0.7]
        knee = np.broadcast_to([0.0, 1.0, 0.0], target.shape)
        flat = np.broadcast_to([0.0, 0.0, 0.0, 1.0], (6, 4))
        _solve_leg(skeleton, world_pos, world_rot, rot, 0, target, flat, knee)
        solved_pos, solved_rot = skeleton.world(self.pos, rot)
        np.testing.assert_allclose(solved_pos[:, foot], target, atol=1e-6)
        np.testing.assert_allclose(np.abs((solved_rot[:, foot] * flat).sum(1)), 1, atol=1e-9)
        self.assertGreater(skeleton.knee(solved_pos, solved_rot, 0)[:, 1].min(), 0.95)

    def test_a_straight_leg_cannot_swing_the_knee_sideways(self):
        """Epic's nearly straight legs sometimes bend across the hinge for a frame, while the thigh stays put."""
        skeleton = self.skeleton
        thigh, calf, foot, _ = skeleton.legs[0]
        rot = np.repeat(skeleton.bind_rot[None], 3, 0)
        for frame, bend in enumerate(([-0.15, 0, 0], [0.075, 0.15, 0], [-0.15, 0, 0])):
            rot[frame, calf] = q_exp(np.array(bend, float))
        pos = self.pos[:3]
        world_pos, world_rot = skeleton.world(pos, rot)
        sideways = unit(np.cross(world_pos[:, calf] - world_pos[:, thigh], world_pos[:, foot] - world_pos[:, calf]))
        self.assertLess(abs(sideways[1] @ sideways[0]), 0.3)
        knee = skeleton.knee(world_pos, world_rot, 0)
        self.assertGreater(knee[:, 1].min(), 0.95)
        # Bending the leg further must neither move the knee aside nor twist the thigh.
        target = world_pos[:, thigh] + [0.0, 0.0, -0.7]
        _solve_leg(skeleton, world_pos, world_rot, rot, 0, target, world_rot[:, foot], knee)
        solved = skeleton.world(pos, rot)[0]
        self.assertLess(np.ptp(solved[:, calf], axis=0).max(), 0.03)
        turned = q_log(q_mul(q_conj(rot[:1, thigh]), rot[:, thigh]))
        self.assertLess(np.degrees(np.abs(turned)).max(), 12)

    def test_mirroring_twice_restores_the_pose(self):
        motion = Motion(self.pos, self.rot, np.zeros((6, 2)), np.zeros(6), 30.0)
        once = self.skeleton.mirrored(motion)
        twice = self.skeleton.mirrored(once)
        there = self.skeleton.world(once.pos, once.rot)[0]
        here = self.skeleton.world(self.pos, self.rot)[0]
        np.testing.assert_allclose(there[:, self.skeleton.twin] * [-1, 1, 1], here, atol=1e-9)
        np.testing.assert_allclose(self.skeleton.world(twice.pos, twice.rot)[0], here, atol=1e-9)


class TransferChecks:
    """What every reference has to leave intact. `learn` builds the gait from a clip loader."""
    CLIPS = {"Idle/M_Relaxed_Stand_Idle_Loop": True, "Idle/M_Neutral_Crouch_Idle_Loop": True,
             "Crouch/M_Relaxed_Crouch_Start_F_Lfoot": False, "Walk/M_Relaxed_Walk_Slope_down_Loop_F": True,
             "Walk/M_Relaxed_Walk_Loop_F": True, "Run/M_Relaxed_Run_Loop_F": True, "Walk/M_Neutral_Walk_Arc_F_Wide_L": True,
             "Walk/M_Relaxed_Walk_Start_F_Lfoot": False, "Walk/M_Relaxed_Walk_Stop_F_Lfoot": False,
             "Run/M_Relaxed_Run_Stop_F_Lfoot": False,
             "Run/M_Relaxed_Run_Turn_L_180_Lfoot": False, "Run/M_Neutral_Run_Pivot_F_B_Lfoot": False,
             "Sprint/M_Neutral_Sprint_Loop_F": True, "Run/M_Neutral_Run_Box_F_RL_Lfoot": False,
             "Walk/M_Neutral_Walk_Pivot_B_F_Rfoot": False, "Jump/M_Relaxed_Jump_F_Start_Run_Lfoot": False,
             "Crouch/M_Neutral_Crouch_Loop_LL": True}

    @classmethod
    def setUpClass(cls):
        cls.rig = load_starfield_rig(DEFAULT_RIG)
        uefn = load_uefn_skeleton(UEFN)

        def load(source, loop=True):
            raw = load_gasp_clip(DEFAULT_VAULT / "Animations" / source, uefn)
            return retarget_clip(raw, uefn, cls.rig, is_loop=loop, apply_gaze_leveling=_levels_gaze(source))

        cls.gait = cls.learn(load)
        cls.epic = {name.split("/")[1]: load(f"{name}.uasset", loop) for name, loop in cls.CLIPS.items()}
        # The holstered set plays this one among Relaxed clips.
        cls.hers = {name: cls.gait.apply(clip, "Relaxed" if name == "M_Neutral_Crouch_Idle_Loop" else None)
                    for name, clip in cls.epic.items()}

    def world(self, clip):
        return self.gait.skeleton.world(np.array(clip.sf_local_pos), np.array(clip.sf_local_rot))

    def test_authored_data_is_untouched(self):
        for name, clip in self.epic.items():
            with self.subTest(name):
                new = self.hers[name]
                self.assertEqual((clip.root_pos_world, clip.root_yaw_world, clip.entry_window, clip.fps, clip.is_loop),
                                 (new.root_pos_world, new.root_yaw_world, new.entry_window, new.fps, new.is_loop))
                for field in ("contact_l", "contact_r", "enable_warping", "disable_additive_leans", "traj_pos_xy",
                              "root_speed_xy"):
                    self.assertEqual([getattr(f, field) for f in clip.features], [getattr(f, field) for f in new.features])
                foot = self.rig.name_to_idx["L_Foot"]
                np.testing.assert_allclose([f.l_foot_local for f in new.features], self.world(new)[0][:, foot], atol=1e-9)

    def test_feet_hold_and_bodies_stay_as_smooth_as_the_source(self):
        ix = self.rig.name_to_idx
        for name, clip in self.epic.items():
            slides, jerks, knees = [], [], []
            for version in (clip, self.hers[name]):
                world = self.world(version)[0]
                root, yaw = np.array(clip.root_pos_world)[:, :2], np.array(clip.root_yaw_world)
                slide = []
                for foot, contact in (("L", "contact_l"), ("R", "contact_r")):
                    on = np.array([getattr(f, contact) for f in clip.features]) > 0.99
                    steps = [np.linalg.norm(np.diff(root + turn(yaw, world[:, ix[f"{foot}_{part}"], :2]), axis=0), axis=1)
                             for part in ("Foot", "Toe")]
                    slide.append(np.minimum(*steps)[on[1:] & on[:-1]])
                slides.append(np.concatenate(slide).mean() * clip.fps if np.concatenate(slide).size else 0.0)
                jerk = np.linalg.norm(np.diff(world[:, [ix["C_Head"], ix["C_Hips"]]], 3, axis=0), axis=2) * clip.fps ** 3
                jerks.append(np.percentile(jerk, 95))
                knees.append(np.linalg.norm(np.diff(world[:, [ix["L_Calf"], ix["R_Calf"]]], 2, axis=0), axis=2) * clip.fps ** 2)
            with self.subTest(name):
                self.assertLess(slides[1], slides[0] + 0.02)
                self.assertLess(jerks[1], max(2.0, 1.35 * jerks[0]))  # an idle hardly moves
                # No knee may pop where the source moves evenly.
                self.assertFalse(((knees[1] > 60) & (knees[1] > 2 * knees[0])).any())
                if clip.is_loop:
                    self.assertEqual(self.hers[name].sf_local_rot[0], self.hers[name].sf_local_rot[-1])

    def test_knees_never_snap(self):
        """Epic straightens legs that she keeps slightly bent, which shows any error in where the knee points."""
        skeleton = self.gait.skeleton
        for name, clip in self.epic.items():
            before, after = self.world(clip)[0], self.world(self.hers[name])[0]
            for thigh, knee, ankle, _ in skeleton.legs:
                with self.subTest(name):
                    kicks = [np.linalg.norm(np.diff(world[:, knee] - world[:, thigh], 2, axis=0), axis=1).max()
                             for world in (before, after)]
                    self.assertLess(kicks[1], max(0.09, 1.35 * kicks[0]))
                    reach = np.linalg.norm(after[:, ankle] - after[:, thigh], axis=1)
                    self.assertLess(reach.max(), 0.992 * skeleton.leg_length[0] + 1e-6)

    def test_every_stride_of_a_loop_gets_the_same_upper_body(self):
        chest = [self.rig.name_to_idx[bone] for bone in ("C_Chest", "L_Biceps", "R_Biceps")]
        for name in ("M_Neutral_Sprint_Loop_F", "M_Relaxed_Run_Loop_F", "M_Relaxed_Walk_Loop_F"):
            clip = self.epic[name]
            phase = _loop_phase(np.array([[f.contact_l, f.contact_r] for f in clip.features]).T)
            uneven = []
            for version in (clip, self.hers[name]):
                rot = q_unit(np.array(version.sf_local_rot))[:, chest]
                average = _lookup(_average_stride(phase, rot, True), phase, True)
                uneven.append(np.degrees(np.linalg.norm(q_log(q_mul(q_conj(average), rot)), axis=2)).mean(0))
            with self.subTest(name):
                self.assertTrue((uneven[1] < uneven[0] + 0.5).all(), uneven)

    def test_clips_that_meet_in_the_source_still_meet(self):
        """Motion matching hands over at poses that Epic's clips share with an idle or a loop."""
        body = [*self.gait.skeleton.spine, *(leg[2] for leg in self.gait.skeleton.legs)]
        epic, hers = ({name: self.world(clip)[0] for name, clip in clips.items()} for clips in (self.epic, self.hers))
        seams = 0
        for name, clip in self.epic.items():
            for end in () if clip.is_loop else (0, -1):
                for loop in (loop for loop in self.epic if self.epic[loop].is_loop):
                    apart = np.linalg.norm(epic[loop] - epic[name][end], axis=2)[:, body].max(1)
                    frame = apart.argmin()
                    if apart[frame] > 0.005:
                        continue
                    seams += 1
                    with self.subTest(clip=name, end=end, loop=loop, frame=int(frame)):
                        # Strides of a loop are evened out, so a clip that leaves one mid-stride can only come close.
                        gap = np.linalg.norm(hers[loop][frame] - hers[name][end], axis=1)[body].max()
                        self.assertLess(gap, 0.005 if "_Idle_" in loop else 0.025)
        self.assertGreaterEqual(seams, 5)

    def test_hands_stay_clear_of_the_hips(self):
        skeleton = self.gait.skeleton
        for name in ("M_Relaxed_Walk_Loop_F", "M_Relaxed_Walk_Slope_down_Loop_F", "M_Neutral_Walk_Arc_F_Wide_L"):
            world = self.world(self.hers[name])[0]
            for arm, leg in zip(skeleton.arms, skeleton.legs):
                with self.subTest(name):
                    self.assertGreater(np.linalg.norm(world[:, arm[3]] - world[:, leg[0]], axis=1).min(), 0.115)

    def test_helper_bones_follow_the_roll_of_their_limb(self):
        ix, skeleton = self.rig.name_to_idx, self.gait.skeleton
        # The last frame of a loop is a copy of the first.
        old, new = (q_unit(np.array(clips["M_Relaxed_Run_Loop_F"].sf_local_rot[:-1])) for clips in (self.epic, self.hers))
        for bone, helpers in TWIST_SHARES.items():
            roll = wrap(skeleton.roll(new, ix[bone]) - skeleton.roll(old, ix[bone]))
            for helper, share in helpers.items():
                change = q_log(q_mul(old[:, ix[helper]] * [-1, -1, -1, 1], new[:, ix[helper]]))
                np.testing.assert_allclose(change[:, 0], share * roll, atol=1e-6)


@unittest.skipUnless(DEFAULT_RIG.is_file() and UEFN.is_file() and GAME_ANIMATIONS.is_file(), "GASP or Starfield is missing")
class GameTransferTests(TransferChecks, unittest.TestCase):
    @classmethod
    def learn(cls, load):
        skeleton = Skeleton(cls.rig)
        with Ba2Archive(GAME_ANIMATIONS) as archive:
            cls.game = {name: read_game_clip(archive, name, skeleton) for name in (IDLE, WALK)}
            return FemaleGait(cls.rig, GameReference(archive, skeleton), load)

    def test_game_clips_decode_to_a_walking_body(self):
        skeleton = self.gait.skeleton
        for name, motion in self.game.items():
            with self.subTest(name):
                world = skeleton.world(motion.pos, motion.rot)[0]
                self.assertGreater(world[:, self.rig.name_to_idx["C_Head"], 2].min(), 1.4)
                self.assertGreater(min(world[:, leg[3], 2].min() for leg in skeleton.legs), -0.02)
                np.testing.assert_allclose(world[0], world[-1], atol=0.01)
        self.assertGreater(self.game[WALK].step[1], 1.0)

    def test_walk_is_quieter_than_the_source_and_close_to_the_game(self):
        def sway(world):
            return np.ptp(world[:, self.rig.name_to_idx["C_Hips"], 0])

        epic, hers = (sway(self.world(clips["M_Relaxed_Walk_Loop_F"])[0]) for clips in (self.epic, self.hers))
        game = sway(self.gait.skeleton.world(self.game[WALK].pos, self.game[WALK].rot)[0])
        self.assertLess(hers, 0.6 * epic)
        self.assertLess(hers, game + 0.03)


if __name__ == "__main__":
    unittest.main()
