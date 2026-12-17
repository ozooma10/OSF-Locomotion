import unittest

from analyze import (Missing, clip_names, controller_lock, curves, jump, lock, lock_position, position_review,
                     lock_segment, reversals, score, stick, uneven_steps, validate_capture_count, wall_checks,
                     workbench_profile, obstacle_checks)


def sample(i, y=1.0, speed=4.0):
    return dict(time_s=i / 120, dt=1 / 120, move_x=0, move_y=y,
                filter_move_x=0, filter_move_y=y, filter_qpc=i + 1, commit_qpc=i + 2, native_speed=5,
                speed_xy=speed, cap_x=0, cap_y=i / 30, cap_z=0, heading=0,
                commit_local_x=0, commit_local_y=speed/120, cmd_vel_x=0, cmd_vel_y=speed,
                movement_locked=0, early_release=0, mm_clip=0, sprint=0, jump=0,
                vel_x=0, vel_y=speed, land_impact_mps=0, cam_yaw=0)


class WorkbenchTest(unittest.TestCase):
    def test_workbench_speed_requires_matching_capture_evidence(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            self.assertEqual(workbench_profile(folder, False), ('Legacy', 5.98))
            with self.assertRaises(Missing):
                workbench_profile(folder, True)
            ini = folder / 'OSF Locomotion.ini'
            ini.write_text('[General]\nPreset = Responsive\nSpeedProfile = FastSprint\n')
            with self.assertRaises(Missing):
                workbench_profile(folder, False)
            (folder / 'speed-profile.log').write_text(
                '[Config] Loaded -> Preset=Responsive Speed=Fast Sprint (1.69/3.83/7.75m/s) | MM=ON Directional360=ON')
            self.assertEqual(workbench_profile(folder, True), ('FastSprint', 7.75))
            ini.write_text('[General]\nPreset = Responsive\nSpeedProfile = Matched\n')
            with self.assertRaises(ValueError):
                workbench_profile(folder, True)

    def test_pack_clip_names_are_bounded_to_the_first_section(self):
        import struct
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'Locomotion.ozzpack'
            db = struct.pack('<4sII12x64s80x', b'MMDB', 3, 1, b'Idle')
            header = struct.pack('<Q4sI6I', 0, b'OSFL', 1, len(db), 1, 1, 1, 1, 1)
            path.write_bytes(header + db + bytes(5))
            self.assertEqual(clip_names(path), ['Idle'])
            path.write_bytes(header + db)
            with self.assertRaises(Missing):
                clip_names(path)
            path.write_bytes(header + db[:8] + struct.pack('<I', 2) + db[12:] + bytes(5))
            with self.assertRaises(Missing):
                clip_names(path)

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

    def test_interpolated_lock_with_and_without_a_completed_tick(self):
        prev, first = sample(0), sample(1, speed=0)
        prev.update(ctrl_interpolated=1, ctrl_qpc=3, world_step_dt=.02, world_remainder_s=.005,
                    log_x=0, log_y=-.06)
        first.update(frame=1, movement_locked=1, filter_qpc=4, commit_qpc=5, ctrl_qpc=6,
                     ctrl_interpolated=1, world_steps=0, world_step_dt=.02, world_remainder_s=.015,
                     ctrl_input_x=0, ctrl_input_y=0, ctrl_desired_x=0, ctrl_desired_y=0,
                     actor_before_x=0, actor_before_y=-.06, ctrl_before_x=0, ctrl_before_y=0,
                     ctrl_after_x=0, ctrl_after_y=0, log_x=0, log_y=-.02, cap_y=-.02)
        rows = [prev, first]
        self.assertEqual(controller_lock(rows)[0], 'review')
        first.update(log_y=0, cap_y=0)
        self.assertEqual(controller_lock(rows)[0], 'passed')
        first['world_steps'] = 1
        self.assertEqual(controller_lock(rows)[0], 'passed')
        first['ctrl_interpolated'] = 0
        with self.assertRaisesRegex(Missing, 'interpolation'):
            controller_lock(rows)

    def test_wall_requires_contact_and_checks_both_position_streams(self):
        names = ['M_Relaxed_Stand_Idle_Loop', 'M_Relaxed_Run_Loop_F', 'M_Relaxed_Run_Stop_F_Lfoot']
        rows = []
        for i in range(4 * 60):
            r = sample(i, y=0, speed=0)
            held = i % 60 < 54
            r.update(marker=1, frame=i, ctrl_qpc=i+1, ctrl_interpolated=1,
                     world_steps=1, world_step_dt=1/60, ctrl_before_x=-14.58,
                     move_x=-1 if held else 1, cmd_vel_x=-4 if held else 0,
                     wall_brace=.6, wall_blocked=int(held), mm_active=1,
                     projected_x=-14.63 if not i%60 else -14.58, projected_y=0,
                     log_x=-14.58, log_y=0, cap_x=-14.58, cap_y=0)
            rows.append(r)
        self.assertEqual(wall_checks(rows[:-60], names)['Wall contacts'][0], 'blocked')
        self.assertEqual(wall_checks(rows[:-40], names)['Wall animation'][0], 'blocked')
        self.assertTrue(all(status == 'passed' for status, _ in wall_checks(rows, names).values()))
        for key, value in [('wall_brace', .1), ('wall_blocked', 0), ('mm_active', 0), ('mm_clip', 1)]:
            saved = rows[36][key]
            rows[36][key] = value
            self.assertEqual(wall_checks(rows, names)['Wall animation'][0], 'failed')
            rows[36][key] = saved
        rows[36]['mm_clip'] = 2
        self.assertEqual(wall_checks(rows, names)['Wall animation'][0], 'passed')
        # A run restart late in a long hold must fail even if the first 400 ms passed.
        late = [dict(r, time_s=r['time_s'] * 2) for r in rows]
        late[43]['mm_clip'] = 1
        self.assertEqual(wall_checks(late, names)['Wall animation'][0], 'failed')
        rows[55]['wall_blocked'] = 1
        self.assertEqual(wall_checks(rows, names)['Wall animation'][0], 'failed')
        rows[55]['wall_blocked'] = 0
        del rows[0]['wall_brace']
        self.assertEqual(wall_checks(rows, names)['Wall animation'][0], 'blocked')
        for name in ('log_x', 'cap_x'):
            rows[1][name] += .03
            self.assertEqual(wall_checks(rows, names)['Wall response'][0], 'failed')
            rows[1][name] -= .03
        for r in rows:
            r['ctrl_interpolated'] = 0
        self.assertEqual(wall_checks(rows, names)['Native projection'][0], 'blocked')

    def test_obstacle_checks_require_motion_contact_and_release(self):
        names = ['M_Relaxed_Stand_Idle_Loop', 'M_Relaxed_Run_Loop_F']
        rows = []
        for sign in (1, -1):
            for i in range(95):
                rows.append(dict(marker=2, time_s=len(rows)/60, move_x=-.71, move_y=.71*sign,
                                 ctrl_before_x=-14.58, cap_y=sign*i/60, mm_clip=1, mm_active=1,
                                 wall_blocked=1, wall_brace=.5))
        self.assertEqual(obstacle_checks(rows, names)['Cargo'][0], 'blocked')
        for i in range(160):
            rows.append(dict(marker=3, time_s=len(rows)/60, move_y=1, cap_y=min(i/4, 25.66),
                             ctrl_before_x=-3, ctrl_before_y=min(i/4, 25.66), mm_clip=0, mm_active=1,
                             wall_blocked=int(i >= 103), wall_brace=.65))
        rows.append(dict(marker=3, move_y=-1, cap_y=23, wall_blocked=0, wall_brace=.1))
        self.assertTrue(all(status == 'passed' for status, _ in obstacle_checks(rows, names).values()))
        for r in rows[:95]:
            r['mm_clip'] = 0
        self.assertEqual(obstacle_checks(rows, names)['Wall slide forward'][0], 'failed')
        rows[-1]['wall_blocked'] = 1
        self.assertEqual(obstacle_checks(rows, names)['Cargo'][0], 'failed')
        rows[-10]['ctrl_before_y'] = 30
        self.assertEqual(obstacle_checks(rows, names)['Cargo'][0], 'blocked')

    def test_replay_counts_require_independent_evidence_of_every_fresh_frame(self):
        counts = {'Hook_ModelNode_PlayerTotal': 3249, 'Compose_CharacterBus': 3248,
                  'Hook_ModelNode_OrigCompose': 3248, 'Compose_TelemetryCapture': 6496}
        perf = {'player_frames': 3249, 'stages': [dict(name=k, calls=v) for k, v in counts.items()]}
        self.assertEqual(validate_capture_count(perf, 3248), 1)
        with self.assertRaises(Missing):
            validate_capture_count(perf, 3247)
        for stage in perf['stages']:
            stage['calls'] += 1
            with self.assertRaises(Missing):
                validate_capture_count(perf, 3248)
            stage['calls'] -= 1
        with self.assertRaises(Missing):
            validate_capture_count({'player_frames': 3249}, 3248)
        self.assertEqual(validate_capture_count({'player_frames': 3248}, 3248), 0)

    def test_two_frame_position_catchup(self):
        rows = [sample(i) for i in range(5)]
        self.assertEqual(uneven_steps(rows)[0], 'passed')
        rows[2]['cap_y'] = rows[1]['cap_y']
        self.assertEqual(uneven_steps(rows)[0], 'review')

    def test_position_review_distinguishes_controller_travel_and_lead(self):
        # Eastward motion, local forward. The first frame has an actor lead,
        # then the controller advances only 1 cm and the actor loses its lead.
        import math
        rows = []
        for i, (actor, controller, steps) in enumerate([
                (.04, 0, 0), (.01, 0, 1), (.05, .01, 0), (.09, .01, 1)]):
            r = sample(i)
            r.update(frame=i, marker=18, filter_qpc=3*i+1, commit_qpc=3*i+2, ctrl_qpc=3*i+3,
                     mm_lower_owner='gasp_360', world_steps=steps, world_step_dt=.02, world_remainder_s=.01,
                     cmd_vel_x=4, cmd_vel_y=0, commit_heading=math.pi/2, commit_local_y=.04,
                     ctrl_input_dt=.01, ctrl_input_x=0, ctrl_input_y=.04, ctrl_desired_x=0, ctrl_desired_y=4,
                     log_x=actor, log_y=0, cap_x=actor, cap_y=0, ctrl_before_x=controller, ctrl_before_y=0,
                     actor_before_x=rows[-1]['log_x'] if rows else 0, actor_before_y=0)
            rows.append(r)
        event, = position_review(rows)
        self.assertEqual(event['kind'], 'backward')
        self.assertAlmostEqual(event['prior_lead_cm'], 4)
        s, following = event['steps']
        self.assertAlmostEqual(s['actor_cm'], -3)
        self.assertAlmostEqual(s['controller_cm'], 1)
        self.assertAlmostEqual(s['lead_cm'], 0)
        self.assertAlmostEqual(s['request_error_mm'], 0)
        self.assertAlmostEqual(s['travel_error_mm'], 70)
        # A backward correction can rebound even when it is too large to
        # match the short-step detector. Preserve it at a capture boundary.
        self.assertAlmostEqual(following['actor_cm'], 4)
        self.assertAlmostEqual(following['controller_cm'], 0)
        self.assertEqual(next(position_review(rows[:-1]))['steps'], [s])
        rows[-1]['marker'] = 19
        self.assertEqual(next(position_review(rows))['steps'], [s])
        rows[-1]['marker'] = 18
        rows[1]['ctrl_input_y'] = -.04
        self.assertAlmostEqual(next(position_review(rows))['steps'][0]['request_error_mm'], 80)
        rows[2]['ctrl_qpc'] = rows[1]['ctrl_qpc']
        self.assertEqual(next(position_review(rows))['status'], 'unpaired')

        # No physics step on the short frame, full travel on the next.
        for i, (actor, controller) in enumerate([(.04, 0), (.04, 0), (.12, 0), (.16, .08)]):
            rows[i].update(ctrl_qpc=3*i+3, ctrl_input_y=.04, world_steps=int(i == 2),
                           log_x=actor, cap_x=actor, ctrl_before_x=controller,
                           actor_before_x=rows[i-1]['log_x'] if i else 0)
        pair, = position_review(rows)
        self.assertEqual(pair['kind'], 'short/catch-up')
        self.assertEqual([s['controller_cm'] for s in pair['steps']], [0, 8])
        self.assertEqual(next(position_review(rows[:-1]))['status'], 'unpaired')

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
