"""Tests for the lunar walk and jog."""
import unittest

import numpy as np

from asset_paths import DEFAULT_RIG
from build_low_gravity_pack import COURSES, DEFAULT_BANK, GAITS, SOURCES, STARTS, read_clip
from female_gait import Skeleton, q_unit, spans, turn
from level_walk import tilt
from low_gravity_gait import (FPS, GRAVITY, JOG, JOG_CURVE, LEAD, PLANTED_REACH, START_TAIL, WALK, Course,
                              LowGravityGait, bounce, monotone)
from retarget_starfield import load_starfield_rig


class BounceTests(unittest.TestCase):
    def test_hips_fall_with_the_moons_gravity_and_are_never_pulled_down(self):
        for gait in (WALK, JOG, JOG_CURVE):
            with self.subTest(gait):
                time = np.linspace(0, 2 * gait.step, 4001)
                step = time[1]
                pull = np.diff(bounce(gait, time), 2) / step ** 2
                middle = np.mod(time[1:-1], gait.step)
                air = (middle > gait.contact + 2 * step) & (middle < gait.step - 2 * step)
                np.testing.assert_allclose(pull[air], -GRAVITY, atol=1e-3)
                self.assertGreater(pull.min(), -GRAVITY - 1e-3)
                # A jump in height or speed between the ground and the air would show as a far stronger push.
                self.assertLess(pull.max(), GRAVITY * (gait.step * np.pi / gait.contact / 2 - 1) + 1e-3)

    def test_clock_meets_every_step_and_never_runs_back(self):
        x, y = np.array([0, 0.2, 0.65, 0.85, 1.3]), np.array([0, 5.5, 10.9, 16.2, 21.8])
        np.testing.assert_allclose(monotone(x, y, x), y, atol=1e-9)
        self.assertGreater(np.diff(monotone(x, y, np.linspace(0, 1.3, 500))).min(), 0)


@unittest.skipUnless(DEFAULT_BANK.is_file() and DEFAULT_RIG.is_file(), "needs the generated holstered library")
class LowGravityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rig = load_starfield_rig(DEFAULT_RIG)
        cls.skeleton, cls.index = Skeleton(rig), rig.name_to_idx
        slots = ["walk.forward", "run.forward", "walk.uphill", "run.downhill", "walk.arc.small.left", "run.arc.tight.right"]
        slots += [f"{pace}.{name}" for pace in GAITS for name in STARTS]
        cls.old = {slot: read_clip(DEFAULT_BANK, SOURCES[slot], cls.skeleton, cls.index) for slot in slots}
        maker = LowGravityGait(rig, cls.old["walk.forward"], cls.old["run.forward"])
        cls.new, cls.gait = {}, {}
        for slot, old in cls.old.items():
            pace = slot.split(".")[0]
            straight = cls.old[f"{pace}.forward"]
            gait = cls.gait[slot] = JOG_CURVE if ".arc." in slot and pace == "run" else GAITS[pace]
            if not old.is_loop:
                cls.new[slot] = maker.start(slot, gait, old)
            else:
                course = Course(straight.speed.mean()) if old is straight else maker.course(old, straight)
                cls.new[slot] = maker.loop(slot, gait, course)
        cls.world = {slot: cls.skeleton.world(np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot)))
                     for slot, clip in cls.new.items()}

    def contacts(self, slot):
        return np.array([[frame.contact_l, frame.contact_r] for frame in self.new[slot].features]).T

    def test_every_slot_has_a_source(self):
        for pace in GAITS:
            for name in (*COURSES, *STARTS):
                self.assertIn(f"{pace}.{name}", SOURCES)

    def test_loops_keep_the_standard_speed_and_close(self):
        for slot, clip in self.new.items():
            if not clip.is_loop:
                continue
            with self.subTest(slot):
                pace = slot.split(".")[0]
                standard = self.old[f"{pace}.forward" if ".arc." in slot else slot].speed.mean()
                self.assertAlmostEqual(np.mean([frame.root_speed_xy for frame in clip.features]), standard, delta=0.01)
                np.testing.assert_allclose(clip.sf_local_pos[-1], clip.sf_local_pos[0], atol=1e-9)
                self.assertGreater(np.abs((q_unit(np.array(clip.sf_local_rot))[[0, -1]].prod(0)).sum(-1)).min(), 1 - 1e-9)

    def test_feet_alternate_with_flight_between_steps(self):
        for slot, gait in self.gait.items():
            with self.subTest(slot):
                contact = self.contacts(slot)
                if not self.new[slot].is_loop:
                    contact = contact[:, contact[0].size - START_TAIL:]
                self.assertFalse(((contact >= 0.5).all(0)).any())
                if self.new[slot].is_loop:
                    aloft = (contact[:, :-1] < 0.5).all(0).mean()
                    self.assertAlmostEqual(aloft, gait.flight / gait.step, delta=0.06)

    def test_planted_feet_hold_still_and_stay_in_reach(self):
        for slot, clip in self.new.items():
            world_pos, contact = self.world[slot][0], self.contacts(slot)
            root, yaw = np.array(clip.root_pos_world)[:, :2], np.array(clip.root_yaw_world)
            for foot, leg in enumerate(self.skeleton.legs):
                toe = root + turn(yaw, world_pos[:, leg[3], :2])
                reach = np.linalg.norm(world_pos[:, leg[2]] - world_pos[:, leg[0]], axis=1) / self.skeleton.leg_length[foot]
                for start, end in spans(contact[foot] >= 0.68):
                    if start == 0 and not clip.is_loop:
                        continue  # Epic's own stance out of the idle
                    with self.subTest(slot, foot=foot, frame=int(start)):
                        self.assertLess(np.ptp(toe[start:end], 0).max(), 0.004)
                        self.assertLess(reach[start:end].max(), PLANTED_REACH + 0.003)

    def test_nothing_moves_more_sharply_than_in_the_standard_clip(self):
        bones = [self.skeleton.hips, self.index["C_Head"], *(leg[2] for leg in self.skeleton.legs)]

        def jolt(world_pos):
            return np.linalg.norm(np.diff(world_pos[:, bones], 2, axis=0), axis=-1).max(0) * FPS ** 2

        for slot, old in self.old.items():
            with self.subTest(slot):
                new, standard = jolt(self.world[slot][0]), jolt(self.skeleton.world(old.pos, old.rot)[0])
                self.assertTrue((new < standard + 5).all(), f"{new.round()} against {standard.round()}")

    def test_legs_stay_apart(self):
        for slot, (world_pos, _) in self.world.items():
            left, right = (world_pos[:, leg[2]] for leg in self.skeleton.legs)
            self.assertGreater(np.linalg.norm(left - right, axis=1).min(), 0.10, slot)

    def test_curves_keep_the_bank_they_replace(self):
        chest = self.index["C_Chest"]
        for slot in ("walk.arc.small.left", "run.arc.tight.right"):
            straight = f"{slot.split('.')[0]}.forward"

            def bank(world_rot):
                return tilt(self.skeleton, world_rot, chest)[1].mean()

            old = [bank(self.skeleton.world(self.old[each].pos, self.old[each].rot)[1]) for each in (slot, straight)]
            new = [bank(self.world[each][1]) for each in (slot, straight)]
            self.assertAlmostEqual(new[0] - new[1], old[0] - old[1], delta=2.5, msg=slot)

    def pitch(self, slot, bone, end):
        """How far forward a hanging limb points in each frame, in degrees."""
        world_pos = self.world[slot][0]
        along = world_pos[:, end] - world_pos[:, bone]
        return np.degrees(np.arctan2(along[:, 1], -along[:, 2]))

    def test_the_jog_is_a_lope(self):
        """The shape NASA measured in simulated lunar gravity (TN D-3363, figures 6, 8 and 10), with half the lean."""
        slot, gait, skeleton = "run.forward", JOG, self.skeleton
        self.assertAlmostEqual(1 / gait.step, 1.1, delta=0.1)
        lean = 180 - np.abs(self.pitch(slot, skeleton.hips, self.index["C_Neck"]))
        self.assertTrue(18 < lean.mean() < 27, lean.mean())
        for _, biceps, forearm, wrist in skeleton.arms:  # held bent in front
            self.assertLess(np.ptp(self.pitch(slot, biceps, forearm)), 35)
            self.assertGreater(self.pitch(slot, forearm, wrist).min(), 50)
        # One leg waits behind and the other ahead through the middle of every flight.
        time = np.mod((np.arange(self.new[slot].num_frames - 1) - LEAD) / FPS, 2 * gait.step)
        for foot, (thigh, calf, ankle, _) in enumerate(skeleton.legs):
            upper, lower = (self.pitch(slot, *ends)[:-1] for ends in ((thigh, calf), (calf, ankle)))
            since = np.mod(time - foot * gait.step, 2 * gait.step) - gait.contact
            behind = (since > 0.3 * gait.flight) & (since < 0.8 * gait.flight)
            ahead = (since > gait.step + 0.3 * gait.flight) & (since < gait.step + 0.8 * gait.flight)
            self.assertTrue((upper[behind] < -20).all() and (upper[ahead] > 20).all(), foot)
            self.assertGreater((upper - lower)[behind].min(), 30)
            for held in (behind, ahead):
                self.assertLess(np.ptp(upper[held]), 20)

    def test_curves_ride_as_high_as_the_straight(self):
        com = self.skeleton.com
        for pace in GAITS:
            straight, *curves = [np.array(clip.sf_local_pos)[:, com, 2].mean() for slot, clip in self.new.items()
                                 if slot == f"{pace}.forward" or slot.startswith(f"{pace}.arc")]
            for curve in curves:
                self.assertAlmostEqual(curve, straight, delta=0.04)

    def test_slopes_follow_the_ground(self):
        for slot, rises in (("walk.uphill", True), ("run.downhill", False)):
            world_pos, contact = self.world[slot][0], self.contacts(slot)
            for foot, leg in enumerate(self.skeleton.legs):
                toe = world_pos[contact[foot] >= 0.95, leg[3]]
                slope = np.polyfit(toe[:, 1], toe[:, 2], 1)[0]
                self.assertGreater(slope if rises else -slope, 0.4, slot)

    def test_starts_leave_the_idle_like_epics_and_end_in_the_loop(self):
        for pace, gait in GAITS.items():
            loop = q_unit(np.array(self.new[f"{pace}.forward"].sf_local_rot))
            for foot, name in enumerate(STARTS):
                slot = f"{pace}.{name}"
                with self.subTest(slot):
                    old, new = self.old[slot], self.new[slot]
                    travel = np.array(new.root_pos_world)[:, 1]
                    both = min(len(travel), len(old.distance))
                    np.testing.assert_allclose(travel[:both], old.distance[:both], atol=0.01)
                    np.testing.assert_allclose(self.world[slot][0][0], self.skeleton.world(old.pos, old.rot)[0][0], atol=0.002)
                    # The matcher leaves here, so the pose has to exist in the loop.
                    leaving = q_unit(np.array(new.sf_local_rot[len(travel) - START_TAIL]))
                    alike = np.abs((loop * leaving).sum(-1))[:, [self.index["C_Chest"], self.skeleton.hips]].min(1)
                    stride = round(2 * gait.step * FPS) + LEAD + 1
                    self.assertGreater(alike[:stride].max(), np.cos(np.radians(2) / 2))


if __name__ == "__main__":
    unittest.main()
