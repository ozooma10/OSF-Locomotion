"""Render two matched baseline / add-on replays into an offline comparison."""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np

from compare import STOP, read_case
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "retarget_gasp"))
import toolkit  # noqa: F401
from osf_anim.review.schematic_viewer import write_schematic_pair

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
    write_schematic_pair(args.run, Path(__file__).with_name("preview.html"), data, brand="OSF Locomotion",
                         title="Sprint to stop", leg_note="Orange marks the selected leg",
                         caption="Recorded joints after foot placement")


if __name__ == "__main__":
    main()
