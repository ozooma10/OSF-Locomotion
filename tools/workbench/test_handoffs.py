"""Negative controls for per-step traces, including a second additive write."""
import unittest

from handoffs import HEADER, ROW, VALUES, score


def record(marker, kind, values):
    data = [0.] * 16
    for i, value in values.items():
        data[i] = value
    return ROW.pack(marker, kind, 1, VALUES.pack(*data))


def observations(rows):
    return score(HEADER.pack(0, len(rows), 1000) + b"".join(rows))[0]


class HandoffScoring(unittest.TestCase):
    def test_vertical_paths(self):
        for direct in (False, True):
            with self.subTest(direct=direct):
                native = -0.015
                added = 3 / 60
                forwarded = native if direct else native + added
                step = {0: 1 / 60, 1: 3, 2: 1, 3: not direct, 4: not direct, 5: native,
                        6: forwarded, 7: 1, 8: 1, 9: forwarded, 10: native + added}
                rows = [record(20, 2, {0: 1})] + [record(20, 1, step)] * 10
                self.assertEqual(observations(rows)["vertical20"]["outcome"], "passed")
                for wrong in (native, native + 2 * added):
                    rows[-1] = record(20, 1, {**step, 10: wrong})
                    result = observations(rows)["vertical20"]
                    self.assertEqual(result["outcome"], "failed")
                    self.assertEqual(result["firstErrors"], [9])
                rows[-1] = record(20, 1, {**step, 8: 0})
                self.assertEqual(observations(rows)["vertical20"]["outcome"], "failed")

    def test_replay_must_be_observed_and_unstamped(self):
        before = record(2, 2, {0: 1, 3: 256, 4: 1, 7: 1, 8: 1})
        self.assertEqual(observations([before])["replay2"]["outcome"], "passed")
        self.assertEqual(observations([before])["replay3"]["outcome"], "blocked")
        for stamped, expected in ((0, "passed"), (1, "failed")):
            after = record(3, 2, {0: 1, 4: stamped, 7: 1, 8: 1, 9: 1})
            self.assertEqual(observations([before, after])["replay3"]["outcome"], expected)

    def test_native_speed_rebound_after_braking_fails(self):
        frames = [record(13, 2, {0: 1, 10: 1})] * 10
        for residual, expected in ((0, "passed"), (1.6, "failed")):
            moves = [record(13, 1, {0: 1 / 60, 8: 1, 12: v / 60})
                     for v in (3.83, 1.24, residual, 0, 0, 0, 0)]
            self.assertEqual(observations(frames + moves)["stop13"]["outcome"], expected)
