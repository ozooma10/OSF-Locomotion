import unittest

from combat import ARMED_DRAWS, GUN_ROUTES, GUNS, IDLE_ROUTES, armed_checks, combat_checks, gun_checks, idle_checks, walk_checks


def sample(marker, owner='gasp_360', x=0, y=0, playing=False):
    drawn = owner in ('gasp_combat', 'gasp_360_lowered')
    return dict(marker=marker, mm_lower_owner=owner, mm_active=not playing, osf_active=playing,
                mm_upper_owner='weapon_vanilla' if drawn else owner, weapon_state=3 if drawn else 0,
                move_x=x, move_y=y, speed_xy=3 if x or y else 0, mm_clip=1,
                mm_yield_reason='osfScene' if playing else 'none')


def route():
    rows = [sample(1, y=1) for _ in range(25)]
    for m, owner in ((2, 'gasp_combat'), (3, 'gasp_360_lowered')):
        rows.extend(sample(m, owner, sign) for sign in (1, -1) for _ in range(20))
    rows.extend(sample(4, y=-1) for _ in range(25))
    rows.extend(sample(5) for _ in range(20))
    rows.extend(sample(5, 'vanilla', playing=True) for _ in range(20))
    rows.extend(sample(5, y=1) for _ in range(20))
    return rows


class ArmedChecks(unittest.TestCase):
    def test_requires_the_right_arms_and_speed(self):
        def rows(marker=7, **wrong):
            return [dict(marker=m, weapon_state=3, speed_xy=3.8, mm_lower_owner='gasp_360' if ours else 'gasp_360_lowered',
                         mm_upper_owner='gasp_360' if ours else 'weapon_vanilla', gv_speed=3.8 if matched else 5) | (wrong if m == marker else {})
                    for m, (_, ours, matched) in ARMED_DRAWS.items() for _ in range(80)]
        self.assertTrue(all(v[0] == 'passed' for v in armed_checks(rows()).values()))
        for wrong in (dict(mm_upper_owner='weapon_vanilla'), dict(gv_speed=5)):
            checks = armed_checks(rows(**wrong))
            self.assertEqual(checks['Knife arms'][0], 'failed')
            self.assertEqual(checks['Pistol arms'][0], 'passed')
        self.assertEqual(armed_checks(rows(speed_xy=0))['Knife arms'][0], 'blocked')
        for wrong in (dict(mm_upper_owner='weapon_vanilla'), dict(gv_speed=3.8)):
            self.assertEqual(armed_checks(rows(3, **wrong))['Pistol arms'][0], 'failed')


class GunChecks(unittest.TestCase):
    def test_requires_what_each_route_films(self):
        def rows(name='', **wrong):
            result = []
            order = [(gun, route) for gun in GUNS for route in GUN_ROUTES]
            for m, (gun, route) in enumerate(order, 1):
                lowered = route == 'Lowered'
                row = dict(marker=m, weapon_state=3, speed_xy=0 if route == 'Wall' else 3, move_x=0, move_y=1, cam_state=2,
                           mm_lower_owner='gasp_360' if lowered else 'gasp_combat',
                           mm_upper_owner='gasp_360' if lowered and GUNS[gun] else 'weapon_vanilla')
                views = [dict(cam_state=v) for v in (0, 2)] if route == 'View' else [dict(weapon_state=w) for w in (0, 3)] if route == 'Holster' else [{}]
                result += [row | view | (wrong if name == f'{gun} {route}' else {}) for view in views for _ in range(80)]
            return result
        self.assertTrue(all(v[0] == 'passed' for v in gun_checks(rows()).values()))
        for name, outcome, wrong in (('Pistol Lowered', 'failed', dict(mm_upper_owner='weapon_vanilla')),
                                     ('Heavy Lowered', 'failed', dict(gv_gun_pose=1)),
                                     ('Rifle Lowered', 'failed', dict(mm_upper_owner='gasp_360')),
                                     ('Rifle Raised', 'blocked', dict(mm_lower_owner='gasp_360_lowered')),
                                     ('Heavy Reload', 'blocked', dict(speed_xy=0)), ('Heavy Wall', 'blocked', dict(speed_xy=3)),
                                     ('Pistol View', 'blocked', dict(cam_state=2)), ('Rifle View', 'blocked', dict(cam_state=0)),
                                     ('Heavy Holster', 'blocked', dict(weapon_state=3))):
            checks = gun_checks(rows(name, **wrong))
            bad = {key: value[0] for key, value in checks.items() if value[0] != 'passed'}
            self.assertEqual(bad, {name.capitalize(): outcome})


class WalkChecks(unittest.TestCase):
    def test_requires_our_clips_at_each_pace(self):
        def rows(**wrong):
            return [sample(m) | dict(speed_xy=speed) | (wrong if m == 2 else {})
                    for m, speed in enumerate((1.7, 1.7, 1.7, 3.8), 1) for _ in range(150)]
        self.assertTrue(all(v[0] == 'passed' for v in walk_checks(rows()).values()))
        for wrong, outcome in ((dict(speed_xy=3.8), 'failed'), (dict(mm_upper_owner='vanilla'), 'failed'), (dict(speed_xy=0), 'blocked')):
            self.assertEqual(walk_checks(rows(**wrong))['Curves'][0], outcome)
        slow = [r | dict(speed_xy=1.7) for r in rows()]
        self.assertEqual(walk_checks(slow)['Run'][0], 'failed')


class IdleChecks(unittest.TestCase):
    def test_requires_our_idle_and_then_starfields(self):
        names = ['M_Relaxed_Stand_Idle_Loop', 'M_Relaxed_Stand_Idle_Break_v01']
        def rows(marker=0, **wrong):
            return [dict(marker=m, speed_xy=0, mm_active=name != 'Starfield', mm_clip=i % 2, mm_lower_owner='gasp_360',
                         mm_upper_owner='gasp_360') | (wrong if m == marker else {})
                    for m, name in enumerate(IDLE_ROUTES, 1) for i in range(300)]
        checks = idle_checks(rows(), names)
        self.assertTrue(all(v[0] == 'passed' for v in checks.values()))
        self.assertIn('v01', checks['Suit, front'][1])
        self.assertEqual(idle_checks(rows(5, mm_upper_owner='vanilla'), names)['Suit, front'][0], 'failed')
        self.assertEqual(idle_checks(rows(5, speed_xy=2), names)['Suit, front'][0], 'blocked')
        self.assertEqual(idle_checks(rows(7, mm_active=True), names)['Starfield'][0], 'failed')


class CombatChecks(unittest.TestCase):
    def test_requires_both_strafes_and_native_upper_body(self):
        rows = route()
        self.assertTrue(all(v[0] == 'passed' for v in combat_checks(rows, True).values()))
        rows[25]['mm_upper_owner'] = 'gasp_360'
        self.assertEqual(combat_checks(rows)['Upper body'][0], 'failed')
        for r in rows:
            if r['marker'] == 2:
                r['move_x'] = 1
        self.assertEqual(combat_checks(rows)['Combat strafe'][0], 'failed')

    def test_requires_yield_and_recovery(self):
        rows = route()
        self.assertEqual(combat_checks(rows[:-40], True)['Animation playback'][0], 'blocked')
        rows[-30]['mm_lower_owner'] = 'gasp_360'
        self.assertEqual(combat_checks(rows, True)['Animation playback'][0], 'failed')
        self.assertEqual(combat_checks(rows[:-20], True)['Animation handback'][0], 'failed')
