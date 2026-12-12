import unittest

from analyze import (Missing, controller_lock, curves, jump, lock, lock_position,
                     lock_segment, reversals, score, stick, uneven_steps)


def sample(i, y=1.0, speed=4.0):
    return dict(time_s=i / 120, dt=1 / 120, move_x=0, move_y=y,
                filter_move_x=0, filter_move_y=y, filter_qpc=i + 1, commit_qpc=i + 2, native_speed=5,
                speed_xy=speed, cap_x=0, cap_y=i / 30, cap_z=0, heading=0,
                commit_local_x=0, commit_local_y=speed/120, cmd_vel_x=0, cmd_vel_y=speed,
                movement_locked=0, early_release=0, mm_clip=0, sprint=0, jump=0,
                vel_x=0, vel_y=speed, land_impact_mps=0, cam_yaw=0)


class WorkbenchTest(unittest.TestCase):
    def test_missing_markers_never_pass(self):
        self.assertTrue(all(status == 'blocked' for status, _ in score([], []).values()))

    def test_snap_before_neutral_fails(self):
        rows = [sample(i, 1 if i < 5 else 0 if i == 5 else -1) for i in range(10)]
        rows[4]['cap_y'] = rows[3]['cap_y'] - .03
        rows[5]['speed_xy'] = 0
        with self.assertRaisesRegex(ValueError, 'Abrupt'):
            reversals(rows, ['Sprint_Turn_180'])

    def test_standing_restart_fails(self):
        rows = [sample(i, 1 if i < 5 else 0 if i == 5 else -1) for i in range(30)]
        with self.assertRaisesRegex(ValueError, 'moving 180'):
            reversals(rows, ['Sprint_Reface_Start_180'])

    def test_lock_first_tick_and_recovery(self):
        rows = [sample(i, speed=0 if 10 <= i < 50 else 4) for i in range(70)]
        for r in rows[10:50]:
            r['movement_locked'] = 1
        lock(rows)
        rows[10]['commit_local_y'] = .012
        with self.assertRaisesRegex(ValueError, 'leaked'):
            lock(rows)
        with self.assertRaises(Missing):
            lock(rows[:10])

    def test_jump_requires_landing_and_reverse(self):
        rows = [sample(i, speed=5) for i in range(60)]
        rows[1]['sprint'] = rows[5]['jump'] = 1
        rows[20]['cap_z'] = 1.2
        with self.assertRaisesRegex(ValueError, 'landing'):
            jump(rows)

    def test_zero_command_does_not_hide_a_position_correction(self):
        rows = [sample(i, speed=0 if 10 <= i < 50 else 4) for i in range(70)]
        for r in rows[10:50]:
            r.update(movement_locked=1, cap_y=rows[9]['cap_y']-.03)
        lock(rows)
        self.assertEqual(lock_position(rows, True)[0], 'review')
        for r in rows:
            r.update(mm_active=0, filter_qpc=0)
        self.assertEqual(lock_position(rows, False)[0], 'review')

    def test_controller_gap_and_zero_input_are_independent(self):
        prev, first = sample(0), sample(1, speed=0)
        prev.update(cmd_vel_x=2.4, cmd_vel_y=3.2, ctrl_qpc=3, world_step_dt=1/60,
                    world_remainder_s=.01, log_x=.024, log_y=.032)
        first.update(frame=1, movement_locked=1, filter_qpc=4, commit_qpc=5, ctrl_qpc=6,
                     ctrl_input_x=0, ctrl_input_y=0, ctrl_desired_x=0, ctrl_desired_y=0,
                     actor_before_x=.024, actor_before_y=.032, ctrl_before_x=0, ctrl_before_y=0,
                     ctrl_after_x=0, ctrl_after_y=0, log_x=0, log_y=0, cap_y=0)
        rows = [prev, first]
        state, detail = controller_lock(rows)
        self.assertEqual(state, 'passed')
        self.assertIn('predicted 4.00 cm', detail)
        # Equal lengths with the wrong direction must still get flagged.
        prev['cmd_vel_x'] *= -1
        self.assertEqual(controller_lock(rows)[0], 'review')
        prev['cmd_vel_x'] *= -1
        first['ctrl_after_y'] = .003
        self.assertEqual(controller_lock(rows)[0], 'review')
        first['ctrl_desired_y'] = .1
        with self.assertRaisesRegex(ValueError, 'Nonzero'):
            controller_lock(rows)
        first['ctrl_qpc'] = prev['ctrl_qpc']
        with self.assertRaisesRegex(Missing, 'unpaired'):
            controller_lock(rows)

    def test_two_frame_position_catchup(self):
        rows = [sample(i) for i in range(5)]
        self.assertEqual(uneven_steps(rows)[0], 'passed')
        rows[2]['cap_y'] = rows[1]['cap_y']
        self.assertEqual(uneven_steps(rows)[0], 'review')

    def test_f6_only_trims_stationary_tail(self):
        rows = [sample(0), sample(1), sample(2, y=0, speed=0), sample(3, y=0, speed=0)]
        for r in rows[1:]:
            r['mm_yield_reason'] = 'disabled(F6)'
        self.assertEqual(lock_segment(rows), rows[:2])
        rows[3]['speed_xy'] = 2
        self.assertEqual(lock_segment(rows), rows)

    def test_stick_requires_analog_coverage(self):
        with self.assertRaises(Missing):
            stick([sample(i) for i in range(200)])

    def test_both_camera_sweeps_required(self):
        rows = [sample(i) for i in range(400)]
        for i, r in enumerate(rows):
            r['cam_yaw'] = (i * .032) % 6.283185
        with self.assertRaises(Missing):
            curves(rows)
        for i, r in enumerate(rows[200:]):
            r['cam_yaw'] = rows[199-i]['cam_yaw']
        curves(rows)
        rows[260]['cmd_vel_y'] = 0
        with self.assertRaisesRegex(ValueError, 'pivot'):
            curves(rows)
