import math
import unittest

from stress import compass_rates, curve_checks, sprint_circle, stress_checks


def row(i, marker, keys='W'):
    x = int('D' in keys) - int('A' in keys)
    y = int('W' in keys) - int('S' in keys)
    return dict(frame=i, time_s=i/120, marker=marker, move_x=x, move_y=y,
                mm_active=1, ctrl_qpc=i+1, filter_qpc=i+1, movement_locked=0,
                ctrl_input_x=x/30, ctrl_input_y=y/30, cmd_vel_x=4*x, cmd_vel_y=4*y,
                vel_x=4*x, vel_y=4*y, cam_yaw=0, speed_xy=4 if keys else 0, log_x=0, log_y=0)


class StressTest(unittest.TestCase):
    def test_compass_rates_unwrap_both_turns_and_ignore_turnaround(self):
        presses = []
        for index, key in enumerate('W WD D SD S SA A WA W WA A SA S SD D WD W'.split()):
            hold = [row(52*index + j, 9, key) for j in range(52)]
            for r in hold:
                sign = 1 if index < 8 else -1
                r['heading'] = (sign * math.radians(105 * r['time_s']) + 3.0) % math.tau
            presses.append((key, hold))
        for avg, sd in compass_rates(presses):
            self.assertAlmostEqual(avg, 105)
            self.assertAlmostEqual(sd, 0)
        presses[4][1][12]['heading'] += .03
        cw, ccw = compass_rates(presses)
        self.assertGreater(cw[1], 10)
        self.assertAlmostEqual(ccw[1], 0)
        presses[4][1].pop(12)
        self.assertIsNone(compass_rates(presses))

    def test_missing_stress_data_is_blocked(self):
        results = stress_checks([])
        self.assertEqual(len(results), 12)
        self.assertTrue(all(state == 'blocked' for state, detail in results.values()))

    def test_diagonal_lock_fails_even_if_all_taps_reached_the_game(self):
        rows = [row(0, 8, '')]
        for keys in ['W', 'S', 'WA', 'SD', 'WD', 'SA'] * 4:
            for _ in range(5):
                rows.append(row(len(rows), 8, keys))
            if len(keys) == 2:
                rows[-1].update(movement_locked=1, cmd_vel_x=0, cmd_vel_y=0, log_y=-.04)
            for _ in range(65):
                rows.append(row(len(rows), 8, ''))
        results = stress_checks(rows)
        self.assertEqual(results['Tap and release'][0], 'passed')
        self.assertEqual(results['Unexpected locks'][0], 'failed')
        self.assertIn('16 locked frames', results['Unexpected locks'][1])
        self.assertEqual(results['Backward steps'][0], 'review')
        for r in rows[:6]:
            r.update(ctrl_input_x=0, ctrl_input_y=0)
        self.assertEqual(stress_checks(rows)['Tap and release'][0], 'failed')

    def test_camera_flick_requires_recovery_after_every_turn(self):
        rows = [row(i, 12) for i in range(1100)]
        angle = 0
        for i, r in enumerate(rows):
            if i % 130 == 80:
                angle += [1.55, -1.55, 3.11, -3.11][(i // 130) % 4]
                r.update(cmd_vel_y=0)
            r.update(cam_yaw=angle, vel_x=4*math.sin(angle), vel_y=4*math.cos(angle))
        rows.append(row(len(rows), 12, ''))
        rows.extend(row(len(rows), 12, '') for _ in range(5))
        self.assertEqual(stress_checks(rows)['Camera flicks'][0], 'passed')
        for r in rows[145:190]:
            r.update(vel_x=0, vel_y=0)
        self.assertEqual(stress_checks(rows)['Camera flicks'][0], 'failed')

    def test_sprint_circle_measures_physics_travel_and_checks_restoration(self):
        rows = [row(i, 18) for i in range(780)]
        target = 2.25 * 5.98
        for i, r in enumerate(rows):
            r.update(sprint=1, speed_scale=2.25, world_steps=i%2, world_step_dt=1/60,
                     ctrl_before_x=0, ctrl_before_y=(i//2)*target/60,
                     cmd_vel_y=target, cam_yaw=max(0, i-264)/80)
        for _ in range(8):
            rows.append(dict(row(len(rows), 18, ''), speed_scale=1, sprint=0))
        self.assertEqual(sprint_circle(rows, 2.25)[0], 'passed')
        self.assertEqual(sprint_circle(rows, 1)[0], 'blocked')
        for r in rows:
            r['marker'] = 3
            r['cam_yaw'] *= -1
        self.assertEqual(curve_checks(rows, 1)['Sprint circle 225%'][0], 'passed')
        fast = [dict(r, cmd_vel_y=r['cmd_vel_y'] * 7.75 / 5.98,
                     ctrl_before_y=r.get('ctrl_before_y', 0) * 7.75 / 5.98) for r in rows]
        self.assertEqual(curve_checks(fast, 1, 7.75)['Sprint circle 225%'][0], 'passed')
        self.assertEqual(curve_checks(fast, 1, 5.98)['Sprint circle 225%'][0], 'failed')
        self.assertEqual(curve_checks(rows, 16)['Sprint circle 225%'][0], 'blocked')
        # A full turn taking too long cannot validate the requested angular speed.
        slow = [dict(r, time_s=r['time_s'] * 1.4) for r in rows]
        self.assertEqual(sprint_circle(slow, 2.25)[0], 'blocked')
        for index in (235, 500):
            rows[index]['cmd_vel_x'] = 1
            self.assertEqual(sprint_circle(rows, 2.25)[0], 'failed')
            rows[index]['cmd_vel_x'] = 0
        rows[500]['ctrl_before_y'] += .04
        self.assertEqual(sprint_circle(rows, 2.25)[0], 'review')
        rows[-1]['speed_scale'] = 2.25
        self.assertEqual(sprint_circle(rows, 2.25)[0], 'failed')
