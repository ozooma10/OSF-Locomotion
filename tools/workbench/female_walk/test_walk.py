"""Offline verification of the paired exports. Pass the selected run directory as argument."""
import json
from pathlib import Path
import sys
import unittest

import numpy as np

from bridges import CASES, COUNT, HZ, gait, mb
from fit import fit_foot, score


def read_export(path, sk):
    data = path.read_bytes()
    length = int.from_bytes(data[12:16], 'little')
    gltf = json.loads(data[20:20+length])
    anim, = gltf['animations']
    pos, rot = (np.repeat(bind[None], COUNT, 0) for bind in (sk.bind_pos, sk.bind_rot))

    def track(index):
        acc = gltf['accessors'][index]
        view = gltf['bufferViews'][acc['bufferView']]
        return np.frombuffer(data, '<f4', view['byteLength'] // 4, 28 + length + view['byteOffset'])

    for ch in anim['channels']:
        s = anim['samplers'][ch['sampler']]
        np.testing.assert_allclose(track(s['input']), np.arange(COUNT) / HZ, atol=1e-6)
        target = ch['target']
        dest = rot if target['path'] == 'rotation' else pos
        dest[:, target['node']] = track(s['output']).reshape(COUNT, -1)
    np.testing.assert_allclose(np.linalg.norm(rot, axis=-1), 1., atol=1e-5)
    return sk.world(pos, rot)[0]


class Walk(unittest.TestCase):
    def test_contact_and_swing(self):
        p = np.zeros((61, 3))
        p[:, 2] = .115
        p[:, 1] = np.sin(np.linspace(0, np.pi, len(p))) * .04
        pinned = fit_foot(p, p * 0, np.ones((61, 2)), .115)
        self.assertLess(np.ptp(pinned[:, 1]), .02)
        p[:, 1] = np.linspace(0, 2., len(p))
        swing = fit_foot(p, p * 0, np.zeros((61, 2)), .115)
        self.assertGreater(swing[30, 2], .15)
        np.testing.assert_allclose(p[:, :2], swing[:, :2], atol=1e-7)

    def test_drift_uses_slower_end_and_requires_support(self):
        x = np.zeros((60, 24, 3))
        x[:, 10, 0] = np.arange(60) * .01
        self.assertEqual(score(x)['drift_cm'], 0.)
        x[:, 11, 0] = np.arange(60) * .005
        self.assertAlmostEqual(score(x)['drift_cm'], 3.)
        x[:, [11, 15], 2] = .1
        with self.assertRaises(ValueError):
            score(x)

    def test_exported_pairs(self):
        sk = gait.Skeleton(mb.load_starfield_rig(mb.DEFAULT_RIG))
        scores = json.loads((self.run_dir / 'scores.json').read_text())
        for case in CASES:
            with self.subTest(case=case.name):
                folder = self.run_dir / case.name
                with np.load(folder / 'pair.npz') as pair, np.load(folder / 'soma.npz') as raw:
                    np.testing.assert_array_equal(pair['current'], raw['original'])
                    self.assertEqual(len(raw['poses']), 4 * case.tokens - 6)
                    self.assertTrue(np.isfinite(raw['poses']).all())
                    diff = np.linalg.norm(pair['current'] - pair['candidate'], axis=2)
                    self.assertGreater(diff.max(), .01)
                    self.assertEqual(diff[:case.span.start + 1].max(), 0.)
                    self.assertEqual(diff[case.span.stop - 1:].max(), 0.)
                    region = slice(case.span.start - 2, case.span.stop + 2)
                    for lane in ('current', 'candidate'):
                        glb = read_export(folder / (lane + '.glb'), sk)
                        error = np.linalg.norm(glb[:, raw['ids']] - pair[lane], axis=2)
                        self.assertLess(error.max(), .001)
                        self.assertEqual(score(pair[lane][region]), scores[case.name][lane])


if __name__ == '__main__':
    Walk.run_dir = Path(sys.argv.pop(1))
    unittest.main()
