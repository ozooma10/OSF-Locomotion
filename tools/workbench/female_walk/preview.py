"""Show exact matched frames for the eight walk examples and an optional sweep counterexample."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'retarget_gasp'))
import toolkit  # noqa: F401
from osf_anim.review.schematic_viewer import write_schematic_pair

JOINTS = [1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 17, 18, 19, 21, 22, 23]
LABELS = {
    'turn': 'Right turn · extra shuffle', 'tight': 'Right turn · tight arc',
    'start': 'Walk start · first steps', 'join': 'Walk start · into stride',
    'left': 'Left stop · entry 40', 'leftAlt': 'Left stop · entry 37',
    'right': 'Right stop · entry 38', 'slide': 'Right stop · sliding foot',
    'stop_54': 'Left stop · drift regression',
}


def comparison(folder, spec):
    name = spec['name']
    with np.load(folder / 'pair.npz') as pair:
        root = np.rint(pair['root'] * 1000).astype(int)
        current, new = pair['current'], pair['candidate']
    with (folder / 'poses.csv').open() as f:
        clips = [r['clip'] for r in csv.DictReader(f)][-len(root):]
    cue = 24
    first = cue + spec['first']
    last = first + 2 * (4 * spec['tokens'] - 7)
    if name in ('turn', 'tight'):
        focus = next(i for i, label in enumerate(clips) if 'Shuffle' in label)
        mark, origin = 'shuffle', 'turn'
    elif name == 'join':
        focus = cue = next(i for i, label in enumerate(clips) if 'Loop' in label)
        mark, origin = 'handoff', 'loop entry'
    elif name == 'start':
        knee = current[:, [9, 13]] - current[:, [8, 12]]
        focus = first + 1 + np.linalg.norm(np.diff(knee[first:last+1], 2, axis=0), axis=-1).max(1).argmax()
        mark, origin = 'knee peak', 'start'
    else:
        focus = cue + (6 if name == 'slide' else 10)
        mark, origin = 'braking', 'release'
    def phase(clip):
        return next(label for label in ('Idle', 'Start', 'Turn', 'Arc', 'Shuffle', 'Stop', 'Loop') if label in clip)
    rows = []
    for lane, points in enumerate((current, new)):
        sequence = []
        for i, (x, y) in enumerate(root.tolist()):
            caption = 'AI bridge' if lane and first < i < last else phase(clips[i])
            sequence.append([y, caption, x, *np.rint(points[i, JOINTS].ravel() * 1000).astype(int).tolist()])
        rows.append(sequence)
    return dict(label=LABELS[name], rows=rows, cue=cue, focus=int(focus), mark=mark,
                origin=origin, first=first, last=last)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--sweep', type=Path)
    args = parser.parse_args()
    def specs(folder):
        return json.loads((folder / 'source.json').read_text())['cases']
    data = {s['name']: comparison(args.run / s['name'], s) for s in specs(args.run)}
    if args.sweep:
        example = next(s for s in specs(args.sweep) if s['name'] == 'stop_54')
        data['stop_54'] = comparison(args.sweep / 'stop_54', example)
    write_schematic_pair(args.run, Path(__file__).with_name('preview.html'), data, brand='OSF Locomotion',
                         title='Female walking transitions', leg_note='Orange marks the left leg',
                         caption='Current female replay and fitted MotionBricks poses')


if __name__ == '__main__':
    main()
