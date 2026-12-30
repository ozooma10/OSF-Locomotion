"""Packed movement transitions, filmed weapons and optional OSF Animation playback handback."""

import math
from statistics import median

# Marker of each filmed draw, and whether our clips pose its arms on the move.
# Weapon, whether our arms swing, and whether Starfield animates at our speed. Our pistol hold comes from its calmer run.
ARMED_DRAWS = {1: ('Fists', True, True), 3: ('Pistol', True, False), 5: ('Rifle', False, True), 7: ('Knife', True, True)}

# Marker order of the filmed guns, and whether a lowered one moves with our arms.
GUNS = {'Pistol': True, 'Heavy': True, 'Rifle': False}
GUN_ROUTES = 'Lowered', 'Raised', 'Reload', 'Wall', 'View', 'Holster'

# Marker order of the filmed idle.
IDLE_ROUTES = 'Clothes, front', 'Clothes, angle', 'Clothes, side', 'Clothes, stops', 'Suit, front', 'Suit, angle', 'Starfield'


def armed_checks(rows):
    checks = {}
    for marker, (name, ours, matched) in ARMED_DRAWS.items():
        jog = [r for r in rows if r['marker'] == marker and r['weapon_state'] == 3 and r['speed_xy'] > 3 and
               r['mm_lower_owner'] in ('gasp_360', 'gasp_360_lowered')]
        if len(jog) < 60:
            checks[f'{name} arms'] = ['blocked', f'{len(jog)} lowered jogging samples']
            continue
        share = sum(r['mm_upper_owner'].startswith('gasp') for r in jog) / len(jog)
        extra = median(r['gv_speed'] - r['speed_xy'] for r in jog)
        good = (share > .8 if ours else not share) and (abs(extra) < .5) == matched
        checks[f'{name} arms'] = ['passed' if good else 'failed',
                                  f'Our arms in {share:.0%} of {len(jog)} jogging samples, Starfield animates {extra:+.2f} m/s off our speed']
    return checks


def gun_checks(rows):
    """Whether each filmed route reached what it is meant to show. The look is judged in the videos."""
    checks = {}
    order = [(gun, ours, route) for gun, ours in GUNS.items() for route in GUN_ROUTES]
    for marker, (gun, ours, route) in enumerate(order, 1):
        part = [r for r in rows if r['marker'] == marker]
        moving = [r for r in part if r['speed_xy'] > 1 and r['weapon_state'] == 3]
        raised = [r for r in moving if r['mm_lower_owner'] == 'gasp_combat' and r['mm_upper_owner'] == 'weapon_vanilla']
        if route == 'Lowered':
            jog = [r for r in moving if r['mm_lower_owner'] in ('gasp_360', 'gasp_360_lowered')]
            share = sum(r['mm_upper_owner'].startswith('gasp') for r in jog) / max(len(jog), 1)
            # Starfield's gun pose is 1 or 3 while the gun is up. Our arms would stretch it out in front.
            stretched = sum(r['mm_upper_owner'].startswith('gasp') and r.get('gv_gun_pose') in (1, 3) for r in jog)
            seen = len(jog)
            detail = f'Our arms in {share:.0%} of {len(jog)} lowered moving samples, {stretched} of them with the gun up'
            good = share > .6 and stretched < 6 if ours else not share
        elif route == 'Wall':
            seen = sum(math.hypot(r['move_x'], r['move_y']) > .5 and r['speed_xy'] < .3 and r['weapon_state'] == 3 for r in part)
            detail, good = f'{seen} samples walking into the wall with the gun drawn', True
        elif route == 'View':
            first = sum(r['cam_state'] == 0 for r in part)
            seen, detail, good = min(first, len(part) - first), f'{first} of {len(part)} samples in first person', True
        elif route == 'Holster':
            jog = [r['weapon_state'] for r in part if r['speed_xy'] > 1]
            seen = min(jog.count(0), jog.count(3))
            detail, good = f'{jog.count(3)} moving samples with the gun drawn and {jog.count(0)} without', True
        else:
            seen, detail, good = len(raised), f'{len(raised)} moving samples with the gun raised', True
        checks[f'{gun} {route.lower()}'] = ['blocked' if seen < 60 else 'passed' if good else 'failed', detail]
    return checks


def walk_checks(rows):
    """Whether our clips played each filmed walk at walking speed and the run above it."""
    checks = {}
    for marker, name in enumerate(('Arms', 'Curves', 'Turns', 'Run'), 1):
        moving = [r for r in rows if r['marker'] == marker and r['speed_xy'] > .8]
        if len(moving) < 120:
            checks[name] = ['blocked', f'{len(moving)} moving samples']
            continue
        share = sum(r['mm_lower_owner'] == r['mm_upper_owner'] == 'gasp_360' for r in moving) / len(moving)
        speed = median(r['speed_xy'] for r in moving)
        paced = speed > 3 if name == 'Run' else speed < 2.2
        checks[name] = ['passed' if share > .95 and paced else 'failed',
                        f'Our clips in {share:.0%} of {len(moving)} moving samples at {speed:.2f} m/s']
    return checks


def idle_checks(rows, names):
    """Whether he stood in our idle in each filmed clip, and in Starfield's in the last one."""
    checks = {}
    for marker, name in enumerate(IDLE_ROUTES, 1):
        still = [r for r in rows if r['marker'] == marker and r['speed_xy'] < .05]
        if len(still) < 240:
            checks[name] = ['blocked', f'{len(still)} standing samples']
            continue
        ours = [names[int(r['mm_clip'])] if r['mm_active'] and r['mm_lower_owner'] == r['mm_upper_owner'] == 'gasp_360' else ''
                for r in still]
        share = sum(map(bool, ours)) / len(ours)
        fidgets = sorted({clip.rsplit('_', 1)[-1] for clip in ours if 'Stand_Idle_Break' in clip})
        good = not share if name == 'Starfield' else share > .95
        checks[name] = ['passed' if good else 'failed',
                        f'Our clips in {share:.0%} of {len(still)} standing samples, fidgets {", ".join(fidgets) or "none"}']
    return checks


def combat_checks(rows, animation=False):
    checks = {}
    groups = {m: [r for r in rows if r['marker'] == m] for m in range(1, 6)}
    for marker in range(1, 6 if animation else 5):
        if len(groups[marker]) < 20:
            return {'Route': ['blocked', f'Missing marker {marker}']}

    def record(label, passed, detail):
        checks[label] = ['passed' if passed else 'failed', detail]

    def moving(part, owner, key, sign):
        drawn = owner != 'gasp_360'
        upper = 'weapon_vanilla' if drawn else 'gasp_360'
        clips = 316 if owner == 'gasp_combat' else 252
        return [r for r in part if r[key] * sign > .5 and r['speed_xy'] > .5 and
                bool(r['weapon_state']) == drawn and r['mm_active'] and r['mm_lower_owner'] == owner and
                r['mm_upper_owner'] == upper and 0 <= r['mm_clip'] < clips]

    start = moving(groups[1], 'gasp_360', 'move_y', 1)
    record('Holstered approach', len(start) >= 12, f'{len(start)} moving full-body samples')
    drawn = groups[2]
    if not any(r['weapon_state'] for r in drawn):
        checks['Draw'] = ['blocked', 'No drawn posture observed in the fixture']
        return checks
    for m, owner, label in ((2, 'gasp_combat', 'Combat strafe'), (3, 'gasp_360_lowered', 'Relaxed 360')):
        part = groups[m]
        left, right = (moving(part, owner, 'move_x', s) for s in (-1, 1))
        clips = {int(r['mm_clip']) for r in left + right}
        record(label, min(len(left), len(right)) >= 12,
               f'{len(left)} left and {len(right)} right moving samples, {len(clips)} clips with native upper body')

    active = [r for m in (2, 3, 4) for r in groups[m] if r['mm_lower_owner'] in ('gasp_combat', 'gasp_360_lowered')]
    wrong = sum(r['mm_upper_owner'] != 'weapon_vanilla' for r in active)
    record('Upper body', active and not wrong, f'{wrong} unexpected owners across {len(active)} lower-body samples')
    end = groups[4]
    back = moving(end, 'gasp_360', 'move_y', -1)
    record('Return to holstered', len(back) >= 12 and all(r['mm_lower_owner'] == 'gasp_360' and
           not r['weapon_state'] for r in end[-10:]), f'{len(back)} moving full-body samples after sheathing')
    bad = [r for r in rows if r['mm_yield_reason'] in ('weaponDrawn(noCombatBank)', 'dbUnloaded', 'incompatibleRig')]
    record('Bank and rig availability', not bad, f'{len(bad)} unavailable samples')

    if animation:
        probe = groups[5]
        playing = [i for i, r in enumerate(probe) if r['osf_active']]
        if len(playing) < 10:
            checks['Animation playback'] = ['blocked', 'Missing sustained player playback']
            return checks
        before, after = probe[:playing[0]], probe[playing[-1]+1:]
        yielded = [r for r in probe if r['osf_active'] and r['mm_yield_reason'] == 'osfScene']
        contested = sum(probe[i]['mm_lower_owner'].startswith('gasp_') for i in playing)
        record('Animation playback', any(r['mm_lower_owner'] == 'gasp_360' for r in before) and
               len(yielded) >= 10 and not contested, f'{len(playing)} playback samples, {len(yielded)} scene yields, '
               f'{contested} competing lower-body samples')
        recovered = moving(after, 'gasp_360', 'move_y', 1)
        record('Animation handback', len(recovered) >= 12 and all(r['mm_lower_owner'] == 'gasp_360' and
               not r['osf_active'] for r in after[-10:]), f'{len(recovered)} moving full-body samples after playback')
    return checks
