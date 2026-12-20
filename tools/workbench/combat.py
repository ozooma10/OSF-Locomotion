"""Packed movement transitions and optional OSF Animation playback handback."""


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
        clips = 304 if owner == 'gasp_combat' else 209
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
