"""Score one marked F7 workbench capture. No game or NumPy required."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct

from feel.speed_profile import PROFILES, read_profile


class Missing(Exception):
    """Scenario did not run, or telemetry is insufficient."""


def need(condition, message):
    if not condition:
        raise Missing(message)


def check(condition, message):
    if not condition:
        raise ValueError(message)


def cmd(r):
    return math.hypot(r['cmd_vel_x'], r['cmd_vel_y'])


def step(r):
    return math.hypot(r['commit_local_x'], r['commit_local_y'])


def dot(a, b):
    return a['move_x'] * b['move_x'] + a['move_y'] * b['move_y']


def signed(prev, r):
    return ((r['cap_x'] - prev['cap_x']) * math.sin(prev['heading']) +
            (r['cap_y'] - prev['cap_y']) * math.cos(prev['heading']))


def clip_names(db):
    if db.suffix == '.ozzpack':
        # The live runner verifies the whole file through the plugin's checksum.
        # Read only the first (holstered MMDB) section to label the F7 indices.
        header = struct.Struct('<Q4sI6I')
        with db.open('rb') as stream:
            prefix = stream.read(header.size)
            need(len(prefix) == header.size, 'Truncated pack header')
            _, tag, ver, *sizes = header.unpack(prefix)
            need(tag == b'OSFL' and ver == 1 and min(sizes) > 0 and
                 header.size + sum(sizes) == db.stat().st_size <= 512 * 1024**2, 'Invalid pack header')
            data = stream.read(sizes[0])
    else:
        data = db.read_bytes()
    need(len(data) >= 24, 'Truncated motion database')
    magic, version, count = struct.unpack_from('<4sII', data)
    need(magic == b'MMDB' and version == 1 and 0 < count <= 4096, 'Unsupported motion database')
    need(len(data) >= 24 + count*144, 'Truncated clip table')
    return [data[i:i+64].split(b'\0')[0].decode() for i in range(24, 24+144*count, 144)]


def reversals(rows, names):
    events = []
    for i in range(3, len(rows)-2):
        a, b = rows[i-1], rows[i]
        if dot(a, a) < .9 or dot(b, b) > .01:
            continue
        j = i
        while j < len(rows) and dot(rows[j], rows[j]) < .01:
            j += 1
        if j >= len(rows) or dot(a, rows[j]) > -.9 or rows[j]['time_s'] - b['time_s'] >= .1:
            continue
        if min(r['speed_xy'] for r in rows[i-3:i-1]) < 2.5:
            continue
        span = rows[i-2:j+1]
        need(all(r['filter_qpc'] and r['commit_qpc'] for r in span), 'Missing reversal filter or commit')
        check(min(r['speed_xy'] for r in rows[i:j+1]) > .05 and
              min(cmd(r) for r in rows[i-1:j+1]) > .05 and signed(rows[i-2], a) >= -.01,
              f"Abrupt stop or backward step at {b['time_s']:.3f} s")
        turns = [int(r['mm_clip']) for r in rows[j:] if r['time_s'] - rows[j]['time_s'] <= .16]
        check(any(0 <= k < len(names) and 'Turn' in names[k] and '180' in names[k] for k in turns),
              f"No moving 180 turn at {b['time_s']:.3f} s")
        if a['early_release']:
            check(a['native_speed'] == 0 and not a['movement_locked'] and
                  math.hypot(a['filter_move_x'], a['filter_move_y']) > .9, 'Inconsistent early release')
        exit_rows = [r for r in rows[j:] if .5 < r['time_s'] - rows[j]['time_s'] < 1.15]
        need(exit_rows, 'Incomplete reversal exit')
        direction = b['cam_yaw'] + math.atan2(rows[j]['move_x'], rows[j]['move_y'])
        check(sum(r['vel_x'] * math.sin(direction) + r['vel_y'] * math.cos(direction) > 2
                  for r in exit_rows) >= 3, f"No exit in new direction at {b['time_s']:.3f} s")
        events.append((bool(a['sprint']), (a['move_x'], a['move_y']), bool(a['early_release'])))
    n = len(events)
    need(n == 12 and len({x[0] for x in events}) == 2 and len({x[1] for x in events}) == 4,
         f'{n} qualifying turns, need twelve across all four directions and both gaits')
    need(any(x[2] for x in events), 'No early-release disagreement observed')
    return f'{n} moving turns, {sum(x[2] for x in events)} confirmed early releases'


def jump(rows):
    pressed = next((i for i, r in enumerate(rows) if r['jump']), None)
    need(pressed is not None and pressed > 0, 'No jump input')
    need(any(r['sprint'] and r['speed_xy'] > 4.5 for r in rows[:pressed]), 'No sprint approach')
    high = max(r['cap_z'] for r in rows[pressed:]) - rows[pressed-1]['cap_z']
    need(high > .35, 'No airborne travel')
    land = next((i for i, r in enumerate(rows) if i > pressed and r['land_impact_mps'] > 0), None)
    check(land is not None, 'No landing after takeoff')
    check(any(not r['filter_qpc'] for r in rows[pressed:land]), 'No native airborne handoff')
    reverse = next((i for i, r in enumerate(rows) if i > land and r['move_y'] < -.9), None)
    need(reverse is not None, 'No post-landing reversal input')
    resumed = next((r for r in rows[land:] if r['filter_qpc']), None)
    check(resumed and resumed['time_s'] - rows[land]['time_s'] < .2, 'Late grounded takeover')
    check(cmd(resumed) > 1 and cmd(resumed) < 7.5, 'Unexpected touchdown command')
    check(sum(bool(r['filter_qpc']) and r['move_y'] < -.9 and
              r['vel_x'] * math.sin(r['cam_yaw']) + r['vel_y'] * math.cos(r['cam_yaw']) < -2
              for r in rows[reverse:]) >= 3, 'No sustained exit in reverse')
    return f'{high:.2f} m rise, landing, grounded control and reverse movement'


def curves(rows):
    moving = [r for r in rows if r['move_y'] > .9 and r['filter_qpc']]
    need(len(moving) > 30, 'No sustained forward input')
    deltas = [math.remainder(b['cam_yaw'] - a['cam_yaw'], math.tau)
              for a, b in zip(moving, moving[1:])]
    left = sum(-x for x in deltas if x < 0)
    right = sum(x for x in deltas if x > 0)
    need(min(left, right) > 5, f'Insufficient opposing sweeps ({left:.2f}, {right:.2f} radians)')
    active = [r for r in moving if r['time_s'] > moving[0]['time_s'] + .5]
    need(active, 'Too short to judge camera tracking')
    check(min(cmd(r) for r in active) > 1, 'Unexpected pivot or command stall')
    check(not any(a['speed_xy'] < .3 and b['speed_xy'] < .3 for a, b in zip(active, active[1:])),
          'Sustained stall on camera sweep')
    return f'Opposing sweeps {math.degrees(left):.0f} and {math.degrees(right):.0f} deg, minimum command {min(map(cmd,active)):.2f} m/s'


def stick(rows):
    valid = [r for r in rows if r['filter_qpc']]
    partial = [r for r in valid if .12 < r['filter_move_y'] < .9]
    full = [r for r in valid if r['filter_move_y'] > .99]
    need(len(partial) > 10 and full, 'Missing simulated stick ramp')
    need(partial[0]['time_s'] < full[0]['time_s'] < partial[-1]['time_s'], 'Incomplete analog sweep')
    check(max(map(cmd, full)) > 3.5 and max(r['speed_xy'] for r in full) > 3, 'Full stick never reached jog')
    walk = [cmd(r) for r in partial if r['time_s'] < full[0]['time_s'] and r['filter_move_y'] < .55]
    need(walk, 'No low stick travel observed')
    check(.5 < max(walk) < 2, 'Partial stick did not produce a walk')
    check(max(abs(cmd(b)-cmd(a)) for a,b in zip(valid,valid[1:])) < .75, 'Discontinuous stick response')
    check(cmd(valid[-1]) < .08 and valid[-1]['speed_xy'] < .15, 'Did not settle at neutral')
    return f'{len(partial)} partial stick samples, peak command {max(map(cmd, full)):.2f} m/s, settled at neutral'


def lock(rows):
    locked = [i for i,r in enumerate(rows) if r['movement_locked']]
    need(locked, 'No lock observed from SpeedMult change')
    a, b = locked[0], locked[-1]
    need(a > 0 and rows[b]['time_s'] - rows[a]['time_s'] > .2 and
         all(r['filter_move_y'] > .9 and r['commit_qpc'] for r in rows[a-1:b+1]), 'No continuous held W across lock')
    check(cmd(rows[a-1]) > 2.5, 'Not moving immediately before lock')
    check(all(r['movement_locked'] and not r['early_release'] and cmd(r) < .001 and step(r) < .0001
              for r in rows[a:b+1]), 'Movement leaked on or during lock')
    check(all(r['speed_xy'] < .15 for r in rows[a+1:b+1]), 'Capsule kept moving during lock')
    check(any(r['move_y'] > .9 and cmd(r) > 2.5 and r['speed_xy'] > 2 for r in rows[b+1:]),
          'No recovery while holding W')
    return f'{len(locked)} locked ticks, zero submitted motion from the first tick, then recovered'


def lock_position(rows, enabled):
    # With F6 off there is no filter timestamp. Align to the last moving sample
    # before sustained rest, checking one frame on either side of that boundary.
    need(len(rows) > 20, 'Missing lock samples')
    if enabled:
        onset = next((i for i,r in enumerate(rows) if r['movement_locked']), None)
        need(onset is not None and onset > 0, 'No observed lock')
        change = signed(rows[onset-1], rows[onset])
    else:
        need(not any(r['mm_active'] or r['filter_qpc'] for r in rows), 'F6 did not disable the mover')
        onset = next((i for i in range(2, len(rows)-15)
                      if rows[i-1]['speed_xy'] > .15 and
                      all(r['speed_xy'] < .15 and r['move_y'] > .9 for r in rows[i:i+15])), None)
        need(onset is not None and max(r['speed_xy'] for r in rows[:onset]) > 2.5 and
             any(r['move_y'] > .9 and r['speed_xy'] > 2 for r in rows[onset+15:]),
             'No unambiguous held-key stop and restart with F6 off')
        change = min(signed(rows[i-1], rows[i]) for i in range(1, onset+2) if rows[i]['move_y'] > .9)
    label = 'first locked step' if enabled else 'minimum held step through observed stop'
    return ['review' if abs(change) > .01 else 'passed',
            f"{label} {change*100:+.2f} cm at {rows[onset]['time_s']:.3f} s"]


def controller_lock(rows):
    # A steady approach to the lock gives an independent expected offset.
    onset = next((i for i, r in enumerate(rows) if r['movement_locked']), None)
    need(onset is not None and onset > 0, 'Missing controller lock boundary')
    prev, r = rows[onset-1:onset+1]
    locked = [x for x in rows if x['movement_locked']]
    last = 0
    for x in [prev, *locked]:
        need(last < x['filter_qpc'] <= x['commit_qpc'] <= x['ctrl_qpc'],
             'Stale or unpaired controller sample')
        last = x['ctrl_qpc']
    need(0 <= prev['world_remainder_s'] < prev['world_step_dt'] and cmd(prev) > 2.5,
         'Missing moving approach or physics timing')

    def xy(row, key):
        return complex(row[key + '_x'], row[key + '_y'])

    check(all(abs(xy(x, 'ctrl_input')) < .0001 and abs(xy(x, 'ctrl_desired')) < .001 for x in locked),
          'Nonzero native controller input or desired velocity during lock')
    actor, before, after = (xy(r, key) for key in ('actor_before', 'ctrl_before', 'ctrl_after'))
    need(abs(actor - xy(prev, 'log')) <= .001, 'Actor position changed before the sampled move')
    lead = actor - before
    need(prev.get('ctrl_interpolated') and r.get('ctrl_interpolated'), 'Missing ground interpolation at lock')
    remaining = prev['world_remainder_s'] - prev['world_step_dt']
    predicted = xy(prev, 'cmd_vel') * remaining
    error = max(abs(lead - predicted), abs(after - before), abs(xy(r, 'log') - after),
                abs(xy(r, 'cap') - after))
    detail = (f"Frame {r['frame']:.0f}, {1 / prev['world_step_dt']:.1f} Hz physics. "
              f"Zero controller input, {100 * abs(after-before):.3f} cm movement inside Move. "
              f"Actor {'lag' if remaining < 0 else 'lead'} {100 * abs(lead):.2f} cm, "
              f"predicted {100 * abs(predicted):.2f} cm at {cmd(prev):.2f} m/s for {1000 * abs(remaining):.2f} ms. "
              f"Maximum discrepancy {1000 * error:.2f} mm.")
    return ['review' if error > .001 else 'passed', detail]


def obstacle_checks(rows, names):
    checks = {}
    missing = ['blocked', 'Missing obstacle route or reaction telemetry']
    if not all('wall_blocked' in r and 'wall_brace' in r for r in rows):
        return {'Wall slide': missing, 'Cargo': missing}

    def matches(r, stopped):
        idx = int(r['mm_clip'])
        if not (r['mm_active'] and 0 <= idx < len(names) and r['wall_blocked'] and .25 <= r['wall_brace'] <= 1):
            return False
        return ('_Stop_' in names[idx] or '_Idle_Loop' in names[idx]) == stopped

    for sign, label in ((1, 'forward'), (-1, 'backward')):
        key = 'Wall slide ' + label
        held = [r for r in rows if r['marker'] == 2 and r['move_x'] < -.5 and sign * r['move_y'] > .5]
        if len(held) < 2 or held[-1]['time_s'] - held[0]['time_s'] < 1.35:
            checks[key] = missing
            continue
        moving = [r for r in held if held[0]['time_s'] + .45 <= r['time_s'] <= held[-1]['time_s'] - .05]
        travel = sign * (held[-1]['cap_y'] - held[0]['cap_y'])
        near = all(abs(r['ctrl_before_x'] + 14.58) < .15 for r in held)
        active = sum(matches(r, False) for r in moving)
        ok = travel >= .9 and near and len(moving) >= 10 and active >= .9 * len(moving)
        checks[key] = ['passed' if ok else 'failed', f'{travel:.2f} m along wall, {active}/{len(moving)} moving and braced']

    approach = [r for r in rows if r['marker'] == 3 and r['move_y'] > .9]
    away = [r for r in rows if r['marker'] == 3 and r['move_y'] < -.9]
    checks['Cargo'] = missing
    if not approach or not away:
        return checks
    held = [r for r in approach if .05 <= approach[-1]['time_s'] - r['time_s'] <= .80]
    if (len(held) < 10 or held[-1]['time_s'] - held[0]['time_s'] < .65 or
            approach[-1]['cap_y'] - approach[0]['cap_y'] < 15 or
            not all(abs(r['ctrl_before_y'] - 25.66) < .20 and abs(r['ctrl_before_x'] + 3) < 1.3 for r in held)):
        checks['Cargo'] = ['blocked', 'No sustained approach at the fixture cargo']
        return checks
    retreat = held[-1]['cap_y'] - away[-1]['cap_y']
    stopped = sum(matches(r, True) for r in held)
    ok = stopped == len(held) and retreat >= 1 and not any(r['wall_blocked'] for r in away)
    checks['Cargo'] = ['passed' if ok else 'failed', f'{stopped}/{len(held)} braced at rest, {retreat:.2f} m retreat']
    return checks


def wall_checks(rows, names):
    from itertools import groupby
    from stress import backward_steps

    # The pinned fixture faces slightly off north. Each leftward approach
    # ends with a sharp reduction in X travel while Y can continue sliding.
    part = [r for r in rows if r['marker'] == 1]
    attempts = [list(g) for left, g in groupby(part, lambda r: r['move_x'] < -.5) if left]
    contacts = []
    for run in attempts:
        for a, b in zip(run, run[1:]):
            if (a['cmd_vel_x'] < -2 and a['world_steps'] == 1 and
                    0 < a['ctrl_qpc'] < b['ctrl_qpc'] and abs(b['ctrl_before_x'] + 14.58) < .15 and
                    abs(b['ctrl_before_x'] - a['ctrl_before_x']) < abs(a['cmd_vel_x']) * a['world_step_dt'] * .5):
                # Exclude the final 50 ms because the input filter can observe
                # a release ahead of the UI button snapshot.
                contacts.append([r for r in run if b['time_s'] + .16 <= r['time_s'] <= run[-1]['time_s'] - .05])
                break
    if len(contacts) != 4 or len(attempts) != 4:
        return {'Wall contacts': ['blocked', f'{len(contacts)}/4 measured in {len(attempts)} approaches']}

    # Confirm the stamped clip as well as the controller's decision. A glancing
    # approach can still travel along the wall, so only require a stop at rest.
    if not all('wall_brace' in r and 'wall_blocked' in r for r in part):
        reaction = ['blocked', 'Capture lacks wall reaction telemetry']
    elif any(len(w) < 2 or w[-1]['time_s'] - w[0]['time_s'] < .05 for w in contacts):
        reaction = ['blocked', 'Insufficient sustained contact after impact']
    else:
        def responded(window):
            stationary = abs(window[-1]['cap_y'] - window[0]['cap_y']) < .35 * (
                window[-1]['time_s'] - window[0]['time_s'])
            for r in window:
                idx = int(r['mm_clip'])
                if not (r['mm_active'] and 0 <= idx < len(names) and
                        r['wall_blocked'] == 1 and .25 <= r['wall_brace'] <= 1):
                    return False
                stopped = '_Stop_' in names[idx] or '_Idle_Loop' in names[idx]
                if stationary and not stopped:
                    return False
            return True

        count = sum(map(responded, contacts))
        stuck = sum(1 for r in part if r['move_x'] > .5 and r['wall_blocked'])
        reaction = ['passed' if count == 4 and not stuck else 'failed',
                    f'{count}/4 braced with matching gait, {stuck} blocked frames moving away']

    native = list(backward_steps(part, 'projected'))
    actor = list(backward_steps(part))
    root = list(backward_steps(part, 'cap'))
    return {
        'Wall contacts': ['passed', '4/4 approaches lost horizontal travel at the wall'],
        'Wall animation': reaction,
        'Native projection': ['passed' if native else 'blocked',
                              f'{len(native)} backsteps over 1 cm before interpolation'],
        'Wall response': ['failed' if actor or root else 'passed',
                          f'{len(actor)} actor and {len(root)} root backsteps over 1 cm'],
        'Step timing': uneven_steps(part),
    }


def uneven_indices(rows):
    # Diagnostic only. Camera and collision response can change the measured
    # displacement even when the submitted movement is continuous.
    for i in range(1, len(rows) - 1):
        prev, a, b = rows[i-1:i+2]
        first = math.hypot(a['cap_x']-prev['cap_x'], a['cap_y']-prev['cap_y'])
        second = math.hypot(b['cap_x']-a['cap_x'], b['cap_y']-a['cap_y'])
        if (a['commit_qpc'] and b['commit_qpc'] and min(cmd(a),cmd(b)) > 2 and
                dot(a,b) > .9 and first < step(a)*.25 and second > step(b)*1.5 and
                abs(first + second - step(a) - step(b)) < .4*step(a)):
            yield i


def uneven_steps(rows):
    times = [rows[i]['time_s'] for i in uneven_indices(rows)]
    return ['review' if times else 'passed', f'{len(times)} short step{"s" if len(times) != 1 else ""} followed by catch-up' +
            (', first at ' + ', '.join(f'{x:.3f} s' for x in times[:4]) if times else '')]


def position_review(rows):
    """Separate controller travel from changes in the actor's lead over it."""
    from stress import backward_steps
    events = {i: 'backward' for _, i in backward_steps(rows)}
    events.update({i: 'short/catch-up' for i in uneven_indices(rows)})
    events.update({i: 'lock' for i in range(1, len(rows))
                   if rows[i]['movement_locked'] and not rows[i-1]['movement_locked']})

    def xy(r, key):
        return complex(r[key + '_x'], r[key + '_y'])

    def continuous(a, b):
        return (a['frame'] + 1 == b['frame'] and a['marker'] == b['marker'] and
                0 < a['filter_qpc'] <= a['commit_qpc'] <= a['ctrl_qpc'] < b['ctrl_qpc'] and
                a['mm_lower_owner'] == 'gasp_360' and a['ctrl_input_dt'] > 0 and
                0 <= a['world_remainder_s'] < a['world_step_dt'] and
                abs(xy(a, 'log') - xy(b, 'actor_before')) <= .001)

    for i, kind in sorted(events.items()):
        prev, r = rows[i-1:i+1]
        event = dict(frame=i, marker=int(r['marker']), kind=kind, x=r['log_x'], y=r['log_y'])
        # Physics runs after Move. Its result is visible just before the NEXT
        # Move, not in ctrl_after. A catch-up needs one more completed sample.
        # Include the recovery from a backstep when available. A correction
        # can be too large for the short-step detector yet rebound in one tick.
        follow = kind == 'backward' and i+2 < len(rows) and continuous(rows[i+1], rows[i+2])
        count = 2 if kind == 'short/catch-up' or follow else 1
        window = rows[i-1:i+count+1]
        if (len(window) != count + 2 or cmd(prev) < .01 or
                not all(continuous(a, b) for a, b in zip(window, window[1:]))):
            yield dict(event, status='unpaired')
            continue
        axis = xy(prev, 'cmd_vel') / cmd(prev)

        def cm(v):
            return 100 * (v * axis.conjugate()).real

        steps = []
        for a, b in zip(window[1:], window[2:]):
            cmd_v = xy(a, 'cmd_vel')
            heading = a['commit_heading']
            local = cmd_v * complex(math.cos(heading), math.sin(heading)) * a['ctrl_input_dt']
            submitted = xy(a, 'commit_local')
            request_error = max(abs(local - submitted), abs(submitted - xy(a, 'ctrl_input')),
                                abs(xy(a, 'ctrl_desired') * a['ctrl_input_dt'] - submitted))
            travel = xy(b, 'ctrl_before') - xy(a, 'ctrl_before')
            expected = cmd_v * a['world_steps'] * a['world_step_dt']
            lead = xy(b, 'actor_before') - xy(b, 'ctrl_before')
            steps.append(dict(actor_cm=cm(xy(b, 'actor_before') - xy(a, 'actor_before')),
                              controller_cm=cm(travel), expected_cm=cm(expected),
                              lead_cm=cm(lead), predicted_lead_cm=cm(cmd_v * a['world_remainder_s']),
                              request_error_mm=1000 * request_error,
                              travel_error_mm=1000 * abs(travel - expected)))
        yield dict(event, status='paired', prior_lead_cm=cm(xy(r, 'actor_before') - xy(r, 'ctrl_before')),
                   steps=steps)


def lock_segment(rows):
    # F6 is toggled between runs while stationary. Its release blend is still
    # labelled marker 5 until the F8 edge that begins the comparison.
    end = len(rows)
    while end and rows[end-1].get('mm_yield_reason') == 'disabled(F6)' and \
            rows[end-1]['speed_xy'] < .05 and dot(rows[end-1], rows[end-1]) == 0:
        end -= 1
    return rows[:end]


def score(rows, names):
    checks = {}
    for marker, (label, fn) in enumerate([
        ('Reversals', lambda part: reversals(part, names)), ('Jump and reverse', jump),
        ('Camera figure eight', curves), ('Simulated stick', stick), ('Scripted speed lock', lock),
    ], 1):
        part = [r for r in rows if r['marker'] == marker]
        if marker == 5:
            part = lock_segment(part)
        try:
            need(len(part) > 10, f'Missing marker {marker}')
            need(all(r['mm_active'] and r['mm_lower_owner'] == 'gasp_360' for r in part), 'Lost locomotion ownership')
            check(marker == 5 or not any(r['movement_locked'] for r in part), 'Unrequested movement lock')
            detail = fn(part)
            checks[label] = ['passed', detail]
        except Missing as e:
            checks[label] = ['blocked', str(e)]
        except ValueError as e:
            checks[label] = ['failed', str(e)]
    for marker, mode in [(5, 'on'), (6, 'off')]:
        try:
            checks['Lock position, F6 ' + mode] = lock_position([r for r in rows if r['marker'] == marker], marker == 5)
        except Missing as e:
            checks['Lock position, F6 ' + mode] = ['blocked', str(e)]
    if rows:
        checks['Step timing'] = uneven_steps(rows)
        if 'ctrl_qpc' in rows[0]:
            try:
                checks['Controller at lock'] = controller_lock([r for r in rows if r['marker'] == 5])
            except Missing as e:
                checks['Controller at lock'] = ['blocked', str(e)]
            except ValueError as e:
                checks['Controller at lock'] = ['failed', str(e)]
    rev = [r for r in rows if r['marker'] == 1 and r['dt'] > 0]
    rate = 1 / statistics.mean(r['dt'] for r in rev) if rev else 0
    checks['120 FPS coverage'] = ['passed' if 114 <= rate <= 126 else 'blocked',
                                  f'{rate:.2f} FPS during reversals (target 120 +/- 5%)']
    return checks


def validate_capture_count(perf, count):
    # PlayerTotal also times cached pose replays. BeginCompose returns early
    # on those calls, before the bus, original compose timer and CSV writer.
    # Each fresh update times telemetry twice, before and after compose.
    total = perf['player_frames']
    need(1 < count <= total, 'Incomplete CSV')
    if count == total:
        return 0
    calls = {s['name']: s['calls'] for s in perf.get('stages', [])}
    need(calls.get('Hook_ModelNode_PlayerTotal') == total and
         calls.get('Compose_CharacterBus') == calls.get('Hook_ModelNode_OrigCompose') == count and
         calls.get('Compose_TelemetryCapture') == 2 * count, 'Incomplete CSV')
    return total - count


def workbench_profile(folder):
    ini = folder / 'OSF Locomotion.ini'
    log = folder / 'speed-profile.log'
    need(ini.is_file() and log.is_file(), 'Missing captured INI or speed-profile.log')
    speed = read_profile(ini, log, 'Natural')
    need(speed['targets'], 'Missing workbench speed selector')
    return speed['profile'], speed['targets'][2]


def analyze(path, dll, stress=False, sprint_curves=False, combat=False, combat_animation=False, wall=False, armed=False, walk=False, idle=False, guns=False):
    perf = json.loads(path.with_name(path.name.replace('locomotion_', 'perf_')).with_suffix('.json').read_text())
    build = perf['metadata']['build_id']
    guid, age = build.split('-')
    data = dll.read_bytes()
    need(b'RSDS'+bytes.fromhex(guid)+struct.pack('<I',int(age)) in data, 'Profiler and test DLL do not match')
    root = dll.parent/'OSF/Locomotion'
    pack = root/'Locomotion.ozzpack'
    # A review DLL may stand alone. Nothing about the filmed routes needs clip names.
    names = None if armed or walk or guns else clip_names(pack if pack.is_file() else root/'gasp_holstered/holstered.mmdb')
    with path.open(newline='') as stream:
        rows = [{k:(v if k in ('mm_lower_owner','mm_upper_owner','mm_yield_reason') else float(v))
                 for k,v in r.items()} for r in csv.DictReader(stream)]
    replays = validate_capture_count(perf, len(rows))
    need(rows, 'Empty capture')
    profile, sprint_mps = workbench_profile(path.parent)
    need(all(r['frame'] == i and (not i or r['time_s'] > rows[i-1]['time_s']) and
             all(math.isfinite(v) for v in r.values() if isinstance(v,float)) for i,r in enumerate(rows)),
         'Invalid timeline')
    if wall:
        checks = wall_checks(rows, names)
        checks.update(obstacle_checks(rows, names))
    elif armed or walk:
        from combat import armed_checks, walk_checks
        checks = (walk_checks if walk else armed_checks)(rows)
    elif idle:
        from combat import idle_checks
        checks = idle_checks(rows, names)
    elif guns:
        from combat import gun_checks
        checks = gun_checks(rows)
    elif combat or combat_animation:
        from combat import combat_checks
        checks = combat_checks(rows, combat_animation)
    elif sprint_curves:
        from stress import curve_checks
        checks = curve_checks(rows, 1, sprint_mps)
        checks['Step timing'] = uneven_steps(rows)
    else:
        checks = score(rows, names)
    if not sprint_curves and not armed and not walk and not idle and not guns and (stress or any(r['marker'] >= 7 for r in rows)):
        from stress import stress_checks
        checks.update(stress_checks(rows, sprint_mps))
    if replays:
        checks['Pose replays'] = ['review', f'Cached calls {replays}, fresh updates and CSV rows {len(rows)}']
    result = {'build_id':build, 'sha256':hashlib.sha256(data).hexdigest(), 'capture':path.name,
              'frames':len(rows), 'p95_us':perf['player_p95_total_us'], 'checks':checks,
              'speed_profile':profile, 'sprint_mps':sprint_mps}
    report = ['# OSF Locomotion live workbench', '', f"{len(rows)} frames, player plugin p95 {result['p95_us']:.2f} us.",
              f'Speed profile · {profile}, sprint {sprint_mps:.2f} m/s at 100%.',
              '', '| Scenario | Result | Observation |', '|---|---|---|']
    for label,(outcome, detail) in checks.items():
        report.append(f'| {label} | {outcome} | {detail} |')
    if 'world_remainder_s' in rows[0]:
        result['positions'] = list(position_review(rows))
        if result['positions']:
            report.extend(['', '### Position observations', '',
                           'Distances in cm along the preceding command. Each actor step equals controller travel '
                           'plus the change in actor lead. Paired rows use the next Move sample. '
                           'The final column shows the following actor step when available for backward and short steps.', '',
                           '| Frame | Marker | Event | Actor step | Controller / expected | Lead before / after | Request error (mm) | Next actor step |',
                           '|---|---|---|---:|---:|---:|---:|---:|'])
            for e in result['positions']:
                label = f"| {e['frame']} | {e['marker']} | {e['kind']} |"
                if e['status'] == 'unpaired':
                    report.append(label + ' unpaired | - | - | - | - |')
                    continue
                s = e['steps'][0]
                following = f"{e['steps'][1]['actor_cm']:.2f}" if len(e['steps']) > 1 else '-'
                report.append(label + f" {s['actor_cm']:.2f} | {s['controller_cm']:.2f} / {s['expected_cm']:.2f} | "
                              f"{e['prior_lead_cm']:.2f} / {s['lead_cm']:.2f} | {s['request_error_mm']:.3f} | {following} |")
    if wall:
        report.extend(['', 'The native projection and final positions come from the same controller steps.'])
    elif armed:
        report.extend(['', 'This checks who poses the arms and at what speed. Judge the grip, clipping and handovers in the videos.'])
    elif walk:
        report.extend(['', 'This checks that our clips played at a walk and at a run. Judge the arms and lean in the videos.'])
    elif idle:
        report.extend(['', "This checks that our idle played, and Starfield's own in the last clip. Judge the stance in the videos."])
    elif guns:
        report.extend(['', 'This checks that each route reached what it films. Judge the arms, torso and handovers in the videos.'])
    elif combat or combat_animation:
        report.extend(['', 'The combat route checks motion ownership in the packed workbench. '
                       'The optional playback marker runs the sibling Animation compose probe.'])
    elif sprint_curves:
        report.extend(['', 'This focused run measures controller speed on three sprint circles. '
                       'Command overspeed fails the test. Review flags identify controller speed anomalies or uneven steps.'])
    else:
        report.extend(['', 'Review flags identify position changes over 1 cm at lock onset or uneven steps despite steady commands. '
                       'The F6-off comparison uses observed rest because it has no movement filter timestamps.',
                       '', 'The private DLL substitutes a stick ramp at the plugin input boundary. Starfield still receives W. '
                       'Controller hardware, drivers, visual quality and dialogue locks are outside this check.'])
    report.extend(['', f"Build ID \x60{build}\x60. SHA-256 \x60{result['sha256']}\x60.", '', f'[F7 capture]({path.name})'])
    path.with_name('workbench.json').write_text(json.dumps(result, indent=2))
    path.with_name('workbench.md').write_text('\n'.join(report)+'\n', encoding='utf-8')
    print('\n'.join(report))
    states = {status for status,_ in checks.values()}
    return 1 if 'failed' in states else 2 if 'blocked' in states else 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('capture', type=Path)
    parser.add_argument('--dll', required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--combat', action='store_true', help='score packed combat transitions')
    mode.add_argument('--combat-animation', action='store_true', help='require Animation playback and handback too')
    mode.add_argument('--armed', action='store_true', help='score the filmed weapons')
    mode.add_argument('--walk', action='store_true', help='score the filmed walks')
    mode.add_argument('--idle', action='store_true', help='score the filmed idle')
    mode.add_argument('--guns', action='store_true', help='score the filmed guns')
    mode.add_argument('--wall', action='store_true', help='check side-on wall contacts')
    mode.add_argument('--stress', action='store_true', help='require the extended input markers')
    mode.add_argument('--sprint-curves', action='store_true', help='only the three sprint circles')
    args = parser.parse_args()
    try:
        raise SystemExit(analyze(args.capture, args.dll, args.stress, args.sprint_curves, args.combat, args.combat_animation, args.wall, args.armed, args.walk, args.idle, args.guns))
    except (Missing, OSError, ValueError, KeyError, TypeError, struct.error) as e:
        print(f'Cannot validate workbench evidence. {e}')
        raise SystemExit(2)
