import unittest

from combat import combat_checks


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
