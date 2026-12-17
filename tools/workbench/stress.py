"""Additional checks for the extended, marker-separated movement capture."""
from itertools import groupby
from math import atan2, cos, degrees, hypot, remainder, sin, tau
from statistics import mean, pstdev

from feel.speed_profile import PROFILES


def direction(r):
    return ('W' if r['move_y'] > .5 else 'S' if r['move_y'] < -.5 else '') + (
        'D' if r['move_x'] > .5 else 'A' if r['move_x'] < -.5 else '')


def groups(rows, key):
    return [(k, list(g)) for k, g in groupby(rows, key)]


def speed(r):
    return hypot(r['cmd_vel_x'], r['cmd_vel_y'])


def along(r):
    angle = r['cam_yaw'] + atan2(r['move_x'], r['move_y'])
    return r['vel_x'] * sin(angle) + r['vel_y'] * cos(angle)


def compass_rates(presses):
    """Measure steady steering, excluding the launch, direction reversal and stop."""
    result = []
    for first, sign in ((3, 1), (11, -1)):
        rows = [r for _, hold in presses[first:first+5] for r in hold]
        if len(rows) < 2 or any('heading' not in r for r in rows):
            return None
        rates = []
        for a, b in zip(rows, rows[1:]):
            dt = b['time_s'] - a['time_s']
            if b['frame'] != a['frame'] + 1 or dt <= 0:
                return None
            rates.append(sign * degrees(remainder(b['heading'] - a['heading'], tau)) / dt)
        result.append((mean(rates), pstdev(rates)))
    return result


def sprint_circle(part, scale, sprint_mps=PROFILES['Matched'][2]):
    held = [r for r in part if direction(r) and r['sprint']]
    if len(held) < 100 or held[-1]['time_s'] - held[0]['time_s'] < 6:
        return ['blocked', 'Missing sustained sprint']
    if not all(r['mm_active'] and r['filter_qpc'] and abs(r['speed_scale'] - scale) < .01 for r in held):
        return ['blocked', 'Missing ownership, speed scaling or movement samples']
    start = held[0]['time_s']
    straight = [speed(r) for r in held if 1.8 < r['time_s'] - start < 2.1]
    curve = [r for r in held if r['time_s'] - start > 2.2]
    arc = sum(remainder(b['cam_yaw'] - a['cam_yaw'], tau) for a,b in zip(curve, curve[1:]))
    if not straight or abs(arc) < 5.5:
        return ['blocked', 'Incomplete straight approach or camera sweep']
    rate = abs(arc) / (curve[-1]['time_s'] - curve[0]['time_s'])
    if not 1.35 <= rate <= 1.65:
        return ['blocked', f'Camera turned at {rate:.2f} rad/s, expected 1.50 +/- 10%']
    # A completed physics step becomes observable at the next Move. Use the
    # controller's travel over that step to avoid render-frame extrapolation.
    actual = [hypot(b['ctrl_before_x'] - a['ctrl_before_x'], b['ctrl_before_y'] - a['ctrl_before_y'])
              / a['world_step_dt'] for a,b in zip(curve, curve[1:])
              if a['world_steps'] == 1 and a['world_step_dt'] > 0 and
              0 < a['ctrl_qpc'] < b['ctrl_qpc'] and b['frame'] == a['frame'] + 1]
    target = sprint_mps * scale
    if len(actual) < 100 or max(straight) < .95 * target:
        return ['blocked', f'Incomplete physics data or sprint approach (peak {max(straight):.2f} m/s)']
    over = sum(v > target * 1.02 for v in actual)
    peak = max(map(speed, curve))
    low = sum(v < target * .5 for v in actual)
    # The mover owns the command. Actual travel may also include collision
    # response, so keep physical anomalies separate from a command regression.
    result = 'review' if over or low else 'passed'
    if (max(max(straight), peak) > target + .001 or
            any(r.get('movement_locked') for r in part) or abs(part[-1]['speed_scale'] - 1) > .01 or
            max(r['speed_xy'] for r in part[-5:]) > .2):
        result = 'failed'
    return [result, f'{rate:.2f} rad/s. Target {target:.2f}, straight {max(straight):.2f}, turn command {peak:.2f}, '
            f'controller peak {max(actual):.2f} m/s, {over}/{len(actual)} steps above target by over 2%, '
            f'{low} below half speed']


def curve_checks(rows, first_marker, sprint_mps=PROFILES['Matched'][2]):
    return {f'Sprint circle {scale:.0%}': sprint_circle([r for r in rows if r['marker'] == m], scale, sprint_mps)
            for m, scale in enumerate((1, 1.5, 2.25), first_marker)}


def backward_steps(rows, position='log'):
    for a, b in zip(rows, rows[1:]):
        if a['marker'] != b['marker'] or speed(a) < 1.5 or not b['filter_qpc']:
            continue
        if position == 'projected' and not (a['ctrl_interpolated'] and b['ctrl_interpolated']):
            continue
        delta = sum((b[position + k] - a[position + k]) * a['cmd_vel' + k]
                    for k in ('_x', '_y')) / speed(a)
        if delta < -.01:
            yield delta, int(b['frame'])


def stress_checks(rows, sprint_mps=PROFILES['Matched'][2]):
    checks = {}
    parts = {m: [r for r in rows if r['marker'] == m] for m in range(7, 16)}
    for m, label in enumerate(('Opposite key overlap', 'Tap and release', 'Rolling diagonals',
                               'Sprint changes', 'Midair turns', 'Camera flicks', 'Slalom on',
                               'Slalom off', 'Moving F6 handoff'), 7):
        part = parts[m]
        runs = groups(part, direction)
        presses = [(key, g) for key, g in runs if key and len(g) >= 3]
        keys = [k for k, g in presses]
        active = [r for k, g in presses for r in g]
        if not active or not all(r.get('ctrl_qpc') for r in active):
            checks[label] = ['blocked', f'Missing input or controller data at marker {m}']
            continue
        held = [r for r in active if r['mm_active']]
        if (m <= 13 and len(held) < len(active) * .98) or (m == 14 and held):
            checks[label] = ['blocked', 'Unexpected locomotion ownership']
            continue
        if m == 7:
            coverage = keys == list('WSSWADDA') * 3
            exits = sum(sum(along(r) > 2 for r in g[-24:]) >= 6 for _, g in presses[1::2])
            passed = exits == 12
            detail = f'{len(keys)} directions, {exits}/12 exits in the new direction'
        elif m == 8:
            coverage = keys == ['W','S','WA','SD','WD','SA'] * 4
            rests = [g for k, g in runs[1:] if not k and len(g) >= 40]
            coverage = coverage and len(rests) == 24
            stopped = sum(max(speed(r) for r in g[-5:]) < .1 and
                          max(r['speed_xy'] for r in g[-5:]) < .2 for g in rests)
            # A 45 ms tap while facing away can move less than a millimetre.
            # Require an actual native request and measure weak responses separately.
            responses = sum(any(speed(r) > .001 and hypot(r['ctrl_input_x'], r['ctrl_input_y']) > .00001
                                for r in g) for _, g in presses)
            weak = sum(max(speed(r) for r in g) < .05 for _, g in presses)
            passed = stopped == responses == 24
            detail = f'{responses}/24 responses ({weak} below 0.05 m/s), {stopped}/24 settled releases'
        elif m == 9:
            coverage = keys == 'W WD D SD S SA A WA W WA A SA S SD D WD W'.split()
            tracked = sum(sum(along(r) > 1 for r in g[-12:]) >= 6 for _, g in presses)
            passed = tracked == 17
            detail = f'{tracked}/17 directions followed through both circuits'
            if coverage:
                rates = compass_rates(presses)
                if rates:
                    detail += '. Mean turn rate and standard deviation in deg/s, ' + ', '.join(
                        f'{label} {avg:.1f} +/- {sd:.1f}' for label, (avg, sd) in zip(('CW', 'CCW'), rates))
                else:
                    detail += '. No continuous heading samples for rate comparison'
        elif m == 10:
            bursts = [g for sprint, g in groups(active, lambda r: r['sprint']) if sprint]
            coverage = keys in (['S','W'], ['W','S']) and len(bursts) == 6
            peaks = [max(speed(r) for r in g) for g in bursts]
            passed = all(p > 5 for p in peaks[1::3] + peaks[2::3])
            detail = f'{len(bursts)} sprint holds, command peaks ' + ', '.join(f'{x:.2f}' for x in peaks) + ' m/s'
        elif m == 11:
            jumps = [g[0] for key, g in groups(part, lambda r: r['jump']) if key]
            coverage = keys == list('WSSWADDA') and len(jumps) == 4
            recovered = 0
            for j, (_, g) in zip(jumps, presses[1::2]):
                landing = next((r for r in g if r['land_impact_mps'] > 0), None)
                if (g[0]['cap_z'] - j['cap_z'] > .35 and not g[0]['filter_qpc'] and landing and
                        any(r['filter_qpc'] and r['time_s'] >= landing['time_s'] and
                            r['time_s'] - landing['time_s'] < .2 for r in g) and
                        sum(along(r) > 2 for r in g[-24:]) >= 6):
                    recovered += 1
            passed = recovered == 4
            detail = f'{recovered}/4 airborne direction changes with landing and exit'
        elif m == 12:
            yaw = [remainder(b['cam_yaw'] - a['cam_yaw'], tau) for a,b in zip(active, active[1:])]
            arc = sum(map(abs, yaw))
            bursts = []
            for index, delta in enumerate(yaw, 1):
                if abs(delta) > .01:
                    if not bursts or active[index]['time_s'] - active[bursts[-1]]['time_s'] > .1:
                        bursts.append(index)
                    else:
                        bursts[-1] = index
            coverage = keys == ['W'] and len(bursts) == 8 and arc > 5.5*tau/2 and abs(sum(yaw)) < .5
            # An actual 180 can cross zero. Require recovery after each flick.
            recovered = sum(sum(along(r) > 2 for r in active[i:] if
                                .55 < r['time_s'] - active[i]['time_s'] < .88) >= 6 for i in bursts)
            longest = max((len(g) for low, g in groups(active[40:], lambda r: speed(r) < .15) if low), default=0)
            passed = recovered == 8 and longest < 6
            detail = f'{degrees(arc):.0f} degrees, {recovered}/8 exits, longest interval below 0.15 m/s {longest} frames'
        elif m in (13, 14):
            coverage = any(keys == [k for base in order for k in [base] +
                                    [x for side in 'AD'*6 for x in (base+side, base)]]
                           for order in ('SW','WS'))
            stalls = sum(r['speed_xy'] < .15 for r in active if len(direction(r)) == 2)
            passed = sum(along(r) > 1 for r in active) > .75 * len(active)
            detail = f'{sum(len(k)==2 for k in keys)} diagonals, {stalls} short steps below 0.15 m/s'
        else:
            modes = [bool(on) for on, g in groups(active, lambda r: r['mm_active']) if len(g) >= 20]
            coverage = keys == ['S'] and modes == [False, True, False, True]
            low = min(r['speed_xy'] for r in active[60:]) if len(active) > 60 else 0
            passed = sum(along(r) > 2 for r in active[-24:]) >= 6
            detail = f'{len(modes)} ownership intervals, minimum moving speed {low:.2f} m/s'
        if not coverage:
            checks[label] = ['blocked', f'Incomplete sequence at marker {m}. ' + detail]
        elif not passed:
            checks[label] = ['failed', detail]
        elif max(speed(r) for r in part[-5:]) > .1 or max(r['speed_xy'] for r in part[-5:]) > .2:
            checks[label] = ['failed', 'Did not settle at the end of the sequence']
        else:
            checks[label] = ['passed', detail]

    checks.update(curve_checks(rows, 16, sprint_mps))
    extended = [r for r in rows if 7 <= r['marker'] <= 18]
    if extended:
        locks = [r for r in extended if r['movement_locked']]
        checks['Unexpected locks'] = ['failed' if locks else 'passed',
            f'{len(locks)} locked frames' + (' at ' + ', '.join(
                f"{r['frame']:.0f}" for r in locks[:8]) if locks else '')]
        snaps = list(backward_steps(extended))
        checks['Backward steps'] = ['review' if snaps else 'passed',
            f'{len(snaps)} over 1 cm against prior command' + (', largest ' + ', '.join(
                f'{-100*d:.2f} cm at {frame}' for d,frame in sorted(snaps)[:5]) if snaps else '')]
    return checks
