"""Render two matched baseline / add-on replays into an offline comparison."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from compare import STOP, read_case

JOINTS = ["c_hips", "c_spine2", "c_chest", "c_neck", "c_head"]
JOINTS += [s + "_" + name for s in "lr" for name in ("thigh", "calf", "foot", "toe")]
JOINTS += [s + "_" + name for s in "lr" for name in ("biceps", "forearm", "wrist")]
# For each foot show the earliest and latest common entries plus a matched frame 17.
SHOW = {"L": [(172, 13), (150, 17), (154, 19)], "R": [(156, 14), (162, 17), (170, 20)]}


def tracks(folder):
    data = {}
    for key, release, entry in ((side + str(i), f, e) for side, pairs in SHOW.items()
                                for i, (f, e) in enumerate(pairs)):
        data[key] = []
        for name in ("bank", "model"):
            prefix = folder / f"{name}-{release}"
            info, joints, root = read_case(prefix, release)
            if info["foot"] != key[0] + "foot" or info["entry"] != entry:
                raise ValueError("The two selected replays no longer have matched entries")
            with prefix.with_suffix(".csv").open() as file:
                clips = [r["clip"] for r in csv.DictReader(file)]
            sequence = []
            for i in range(release - 24, len(root)):
                phase = 1 if clips[i].startswith(STOP) else 0 if "Sprint" in clips[i] else 2
                points = np.concatenate([joints[j][i] for j in JOINTS])
                sequence.append([round(root[i, 1] * 1000), phase, *np.rint(points * 1000).astype(int).tolist()])
            data[key].append(sequence)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    data = tracks(args.run / "replay")
    fragment = Path(__file__).with_name("preview.html").read_text(encoding="utf-8")
    fragment = fragment.replace("__OSF_TRACKS__", json.dumps(data, separators=(",", ":")))
    (args.run / "comparison.fragment.html").write_text(fragment, encoding="utf-8")
    shell = Path(__file__).with_name("shell.html").read_text(encoding="utf-8")
    (args.run / "comparison.html").write_text(shell.replace("<!--preview-->", fragment), encoding="utf-8")


if __name__ == "__main__":
    main()
