"""Retarget a saved SOMA prediction, fit contacts, export both rigs and score the splice."""
import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from bridges import Case, HZ, gait, load, mb


def blend(a, b, w):
    return a + gait.scale(w, b - a)


def mix(a, b, w):
    return gait.q_unit(blend(a, gait.q_near(b, a), w))


def upsample(x):
    return CubicSpline(np.arange(len(x)), x)(np.arange(2 * len(x) - 1) * .5)


def smooth_signal(x, sigma):
    return gaussian_filter1d(x, sigma, axis=0, mode='nearest')


def continuous(q):
    flips = (q[1:] * q[:-1]).sum(-1, keepdims=True) < 0
    result = q.copy()
    result[1:] *= np.cumprod(np.where(flips, -1., 1.), axis=0)
    return result


def fit_foot(target, toe_delta, contacts, floor):
    """Fit a single ankle path. Heel and toe constraints permit a rolling step."""
    eye = np.eye(len(target))
    d1, d2 = np.diff(eye, axis=0), np.diff(eye, 2, axis=0)
    heel, toe = (400 * np.minimum(a[1:], a[:-1])**2 for a in contacts.T)
    weight = np.ones(len(target))
    weight[[0, -1]] = 500.
    matrix = np.diag(weight) + 6 * d2.T @ d2 + (d1.T * (heel + toe)) @ d1
    rhs = weight[:, None] * target[:, :2] - (d1.T * toe) @ np.diff(toe_delta[:, :2], axis=0)
    fixed = target.copy()
    fixed[:, :2] = np.linalg.solve(matrix, rhs)
    # Follow whichever end of the foot reaches the floor first.
    minimum = np.maximum(floor, .012 - toe_delta[:, 2])
    z = np.maximum(minimum, target[:, 2])
    support = contacts.max(axis=1)
    z = blend(z, minimum, support)
    # SOMA has shorter ankle-to-sole offsets. Give fast, unplanted swings clearance
    # over the floor in the game rig. Use both ends so a rolling boot stays down.
    def speed(x):
        return HZ * np.linalg.norm(np.gradient(x, axis=0), axis=1)
    speed_xy = np.minimum(speed(fixed[:, :2]), speed((fixed + toe_delta)[:, :2]))
    free = (1. - support) * gait.ramp(.15, 1.8, speed_xy)
    clearance = .054 * smooth_signal(gait.running_max(free, 2), 2.2)
    fixed[:, 2] = np.maximum(minimum, smooth_signal(np.maximum(z, minimum + clearance), 1.6))
    return fixed


def clear_hands(sk, points, axes, rot):
    # Use the instantaneous hip axis so the correction follows a turning actor.
    across = gait.unit(points[:, sk.legs[1][0]] - points[:, sk.legs[0][0]])
    for side, (_, shoulder, _, wrist) in enumerate(sk.arms):
        out = across * (2 * side - 1)
        gap = points[:, wrist] - points[:, sk.legs[side][0]]
        lateral = (gap * out).sum(1)
        radial = np.linalg.norm(gap - lateral[:, None] * out, axis=1)
        limit = np.sqrt(np.maximum(0., (gait.HAND_CLEARANCE + .005)**2 - radial**2))
        short = np.maximum(0., limit - lateral) * gait.ramp(.14, .11, radial)
        travel = smooth_signal(gait.running_max(short, 5), 3.)
        arm = points[:, wrist] - points[:, shoulder]
        swing = gait.q_between(gait.unit(arm), gait.unit(arm + gait.scale(travel, out)))
        par = axes[:, sk.parents[shoulder]]
        rot[:, shoulder] = gait.q_mul(gait.q_conj(par), gait.q_mul(swing, axes[:, shoulder]))


def fit(window, take, rt, sk, poses, contacts, *, stopping):
    old = take.sf_local_rot[window]
    pos, rot = (np.repeat(b[None], len(poses), axis=0) for b in (sk.bind_pos, sk.bind_rot))
    feet = np.array([rt.decode(p, np.zeros(3), pos[i], rot[i]) for i, p in enumerate(poses)])
    if len(old) != 2 * len(rot) - 1 or contacts.shape != (len(poses), 4):
        raise ValueError('Generated window length or contact shape mismatch')
    rot = gait.q_unit(upsample(continuous(rot)))
    pos = upsample(pos)
    feet = upsample(feet)
    contacts = upsample(contacts).clip(0., 1.)
    i = np.arange(len(old))
    ease = gait.ease(np.minimum(i, i[::-1]) / 10.)
    # Retain some of the original female hip action and upper-body carriage at low frequencies.
    style = sk.styled
    source = gait.q_unit(smooth_signal(continuous(old[:, style]), 3.))
    rot[:, style] = mix(rot[:, style], source, np.full(len(i), .28))
    original = take.sf_local_pos[window, sk.com]
    shift = smooth_signal(original[:, :2] - pos[:, sk.com, :2], 7.) * .45
    pos[:, sk.com, :2] += shift
    feet[:, :, :2] += shift[:, None, :]
    # Keep the exact entry and exit foot positions in the support fit.
    before = sk.world(take.sf_local_pos[window], old)[0]
    points, axes = sk.world(pos, rot)
    targets = []
    drop = np.zeros(len(i))
    for side, (hip, knee, ankle, toe) in enumerate(sk.legs):
        confidence = contacts[:, 2 * side:2 * side + 2]
        target = fit_foot(blend(before[:, ankle], feet[:, side], ease), points[:, toe] - points[:, ankle],
                          confidence, rt.ankle)
        targets.append(target)
        across = ((target[:, :2] - points[:, hip, :2]) ** 2).sum(1)
        reach = .984 * sk.leg_length[side]
        highest = target[:, 2] + np.sqrt(np.maximum(0., reach**2 - across))
        drop = np.maximum(drop, confidence.max(1) * (points[:, hip, 2] - highest))
    pos[:, sk.com, 2] -= smooth_signal(gait.running_max(drop, 3), 3.)
    points, axes = sk.world(pos, rot)
    for side, (_, _, ankle, _) in enumerate(sk.legs):
        pole = gait.unit(smooth_signal(sk.knee(points, axes, side), 2.))
        gait._solve_leg(sk, points, axes, rot, side, targets[side], axes[:, ankle], pole, give=.018)
    clear_hands(sk, points, axes, rot)
    result = replace(take, name=take.name + '_MotionBricks', sf_local_pos=take.sf_local_pos.copy(),
                     sf_local_rot=take.sf_local_rot.copy())
    result.sf_local_pos[window, sk.com] = blend(original, pos[:, sk.com], ease)
    result.sf_local_rot[window] = mix(old, rot, ease)
    if stopping:
        # Ease the arms through the fast change from a moving wrist to a braking pose.
        # Give the shoulders more time to join than the weight-bearing legs.
        upper = sk.spine[2:] + sk.arms[0] + sk.arms[1]
        result.sf_local_rot[window, upper] = mix(old[:, upper], rot[:, upper],
                                                gait.ease(np.minimum(i, i[::-1]) / 18.))
    return result


def score(x):
    def change(p):
        return np.linalg.norm(np.diff(p, 2, axis=0), axis=-1) * 100
    knee = change(x[:, [9, 13]] - x[:, [8, 12]])
    ankle, toe = x[:, [10, 14]], x[:, [11, 15]]
    low = (ankle[..., 2] <= .14) & (toe[..., 2] <= .05)
    flat = low[1:] & low[:-1]
    def travel(p, lag):
        return np.linalg.norm(p[lag:, :, :2] - p[:-lag, :, :2], axis=-1)
    speed = np.minimum(travel(ankle, 1), travel(toe, 1))[flat] * HZ
    held = np.lib.stride_tricks.sliding_window_view(low, 7, axis=0).all(axis=-1)
    drift = np.minimum(travel(ankle, 6), travel(toe, 6))[held]
    if not drift.size:
        raise ValueError('No sustained low-foot samples')
    return dict(knee95_cm=float(np.percentile(knee, 95)), knee_peak_cm=float(knee.max()),
                wrist_peak_cm=float(change(x[:, [19, 23]]).max()), body95_cm=float(np.percentile(change(x[:, [1, 7]]), 95)),
                travel_cm_s=float(100 * speed.mean()), intervals=int(flat.sum()), drift_cm=float(100 * drift.max()),
                toe_min_cm=float(100 * toe[..., 2].min()), hip_min_cm=float(100 * x[:, 1, 2].min()))


def process(case, folder, sk, rt):
    take, ids, current, rows = load(case, folder, sk, rt.rig)
    with np.load(folder / 'soma.npz') as data:
        if not np.array_equal(current, data['original']) or not np.array_equal(ids, data['ids']):
            raise ValueError('Replay and prediction disagree')
        result = fit(case.span, take, rt, sk, data['poses'], data['contacts'], stopping='Stop' in case.expected)
    fitted = sk.world(result.sf_local_pos, result.sf_local_rot)[0][:, ids]
    inside = slice(case.span.start + 1, case.span.stop - 1)
    # Preserve recorded samples outside the edit, including the boundary frames.
    proposed = current.copy()
    proposed[inside] = fitted[inside]
    if not np.isfinite(proposed).all() or np.max(abs(proposed - current)) < .01:
        raise ValueError('Invalid or empty edit')
    region = slice(case.span.start - 2, case.span.stop + 2)
    stats = {label: score(points[region]) for label, points in [('current', current), ('candidate', proposed)]}
    root = np.array([[r['x_m'], r['y_m']] for r in rows], dtype=float)
    np.savez_compressed(folder / 'pair.npz', current=current, candidate=proposed, root=root)
    for version, clip in [('current', take), ('candidate', result)]:
        mb.write_glb(clip, rt.rig, folder / (version + '.glb'))
    print(case.name, *(f"{k} {v:.2f}/{stats['candidate'][k]:.2f}" for k, v in stats['current'].items()))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    rig = mb.load_starfield_rig(mb.DEFAULT_RIG)
    sk = gait.Skeleton(rig)
    soma = mb.load_skeleton_from_usd(mb.get_asset_file('human', 'soma_base_skel_minimal_no_root.usd'),
                                     mb.SOMA_SKELETON_PRIM_PATH)
    rt = mb.Retarget(rig, soma)
    source = json.loads((args.run / 'source.json').read_text())
    cases = [Case(**spec) for spec in source['cases']]
    results = {c.name: process(c, args.run / c.name, sk, rt) for c in cases}
    (args.run / 'scores.json').write_text(json.dumps(results, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
