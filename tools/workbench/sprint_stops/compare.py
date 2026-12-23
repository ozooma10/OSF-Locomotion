"""Compare both packed stops through the production offline movement replay."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
from detect_pose_snaps import STAGE_FINAL_WORLD, read_bone_trace

EXE = ROOT / "build/windows/x64/releasedbg/osf-locomotion-matching-test.exe"
HZ = 60
RELEASES = range(144, 180)
TAIL = 108
STOP = "M_Relaxed_Sprint_Stop_F_"


def fixture(path, release):
    # ReplayCaptureCsv reads time, raw axes, facing and capsule origin by column index.
    fields = ["frame", "time", "dt", "sprint", "mx", "my"] + [f"unused{i}" for i in range(6, 23)]
    fields[13], fields[16], fields[17], fields[22] = "heading", "cap_x", "cap_y", "cam_yaw"
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(fields)
        for i in range(release + TAIL):
            active = int(i < release)
            writer.writerow([i, i / HZ, 1 / HZ, active, 0, active] + [0] * 17)


def measure(points):
    # Independent of the tested contact curves. Count only full, low-foot intervals.
    travel, samples = 0., 0
    for side in "lr":
        ankle, toe = points[side + "_foot"], points[side + "_toe"]
        low = (ankle[:, 2] <= .14) & (toe[:, 2] <= .05)
        flat = low[1:] & low[:-1]
        delta = np.linalg.norm(np.diff(ankle[:, :2], axis=0), axis=1)
        travel += float(delta[flat].sum())
        samples += int(flat.sum())
    if not samples:
        raise ValueError("No low-foot intervals")
    knee = max(np.linalg.norm(np.diff(points[side + "_calf"], n=2, axis=0), axis=1).max() for side in "lr")
    return dict(hip_min_cm=float(100 * points["c_hips"][:, 2].min()),
                toe_min_cm=float(100 * min(points[s + "_toe"][:, 2].min() for s in "lr")),
                low_ankle_cm_s=100 * HZ * travel / samples, low_intervals=samples,
                peak_knee_accel_m_s2=float(knee * HZ**2))


def read_case(prefix, release):
    trace = read_bone_trace(prefix.with_suffix(".bin"))
    with prefix.with_suffix(".csv").open() as file:
        rows = list(csv.DictReader(file))
    n = release + TAIL
    if len(rows) != n or len(trace.frames) != n or any(
        f.frame_index != i or f.valid_masks[STAGE_FINAL_WORLD] != (1 << len(trace.bone_names)) - 1
        or abs(f.time_s - i / HZ) > 1e-5 for i, f in enumerate(trace.frames)
    ):
        raise ValueError(f"Incomplete replay {prefix}")
    points = {name: np.array([f.stages[STAGE_FINAL_WORLD][i][0] for f in trace.frames])
              for i, name in enumerate(trace.bone_names)}
    if not all(np.isfinite(v).all() for v in points.values()):
        raise ValueError("Invalid bone samples")
    stops = [r for r in rows[release:] if r["clip"].startswith(STOP)]
    if not stops or len({r["clip"] for r in stops}) != 1:
        raise ValueError(f"Expected one sprint stop variant in {prefix}, saw {set(r['clip'] for r in rows)}")
    obs = measure({k: v[release:] for k, v in points.items()})
    braking = measure({k: v[release:release + 46] for k, v in points.items()})
    obs.update(brake_cm_s=braking["low_ankle_cm_s"], brake_intervals=braking["low_intervals"])
    obs.update(release=release, foot=stops[0]["clip"][len(STOP):], entry=float(stops[0]["phase"]),
               last=float(stops[-1]["phase"]), stop_frames=len(stops))
    return obs, points, np.array([f.actor_root_pos for f in trace.frames])


def replay(folder, release):
    drive = folder / f"drive-{release}.csv"
    fixture(drive, release)
    results = {}
    for name in ("bank", "model"):
        prefix = folder / f"{name}-{release}"
        args = [EXE, "--replay", drive, "--pose-csv", prefix.with_suffix(".csv"), "--bones", prefix.with_suffix(".bin")]
        if name == "model":
            args.extend(["--addon", folder.parent / "MotionBricksStops.ozzpack"])
        with prefix.with_suffix(".log").open("w") as log:
            subprocess.run(args, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
        obs, points, root = read_case(prefix, release)
        results[name] = obs
        if name == "bank":
            original = points
            travel = root
        else:
            results["root_max_cm"] = float(100 * np.linalg.norm(root - travel, axis=1).max())
            results["hip_delta_cm"] = float(100 * np.linalg.norm(points["c_hips"] - original["c_hips"], axis=1).max())
            if results["hip_delta_cm"] < 0.1:
                raise ValueError("No measurable change from the add-on")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    inputs = json.loads((run / "source.json").read_text())
    bank = ROOT / "assets/gasp_holstered"
    for key, path in (("bank", bank / "holstered.mmdb"), ("pack", run / "MotionBricksStops.ozzpack"),
                      ("sprint.stop.forward.left_foot", bank / "clips" / (STOP + "Lfoot.glb")),
                      ("sprint.stop.forward.right_foot", bank / "clips" / (STOP + "Rfoot.glb"))):
        if hashlib.sha256(path.read_bytes()).hexdigest() != inputs[key]:
            raise ValueError(f"Changed replay input {path}")
    folder = run / "replay"
    folder.mkdir(exist_ok=False)
    results = []
    for release in RELEASES:
        result = replay(folder, release)
        results.append(result)
        print(release, *(f"{o['foot']} {o['entry']:.1f}-{o['last']:.1f} hip {o['hip_min_cm']:.1f} "
                         f"toe {o['toe_min_cm']:.1f} travel {o['low_ankle_cm_s']:.1f} knee {o['peak_knee_accel_m_s2']:.0f}"
                         for o in (result["bank"], result["model"])), flush=True)
    for name in ("bank", "model"):
        if {v[name]["foot"] for v in results} != {"Lfoot", "Rfoot"}:
            raise ValueError(f"Missing a foot variant for {name}")
    summary = dict(replay_sha256=hashlib.sha256(EXE.read_bytes()).hexdigest(), pack=inputs["pack"],
                   hz=HZ, cases=results)
    (folder / "result.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
