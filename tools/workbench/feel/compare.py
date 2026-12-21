"""Compare actor travel in the same third-person course, including vanilla."""
import argparse
import csv
import hashlib
import json
import struct
import sys
from pathlib import Path

import numpy as np
from speed_profile import read_profile, style_name

MODES = ("Vanilla", "Snappy", "Natural", "Weighted")
ACTIONS = ("return", "align", "jog", "reverse", "right", "reset")
ROW = np.dtype([("tick", "<i8"), ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                ("yaw", "<f4"), ("camera", "<f4"), ("cell", "<u4")])
STEP = 0.005  # interpolation grid, not timing accuracy


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def hash_file(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def driver_hash(folder, run_id):
    driver = folder / "scenario-source/MovementInput.cs"
    if driver.is_file():
        return hash_file(driver)

    # The cloud evidence allowlist omits C# files. Require the exact submitted
    # bytes in this checkout and bind the relay manifest to the captured run.
    job = read_json(folder / "job.json")
    require(job["id"] == folder.name and job["resultSummary"]["id"] == run_id, "wrong cloud run")
    hashes = [entry["rawSha256"].lower() for entry in job["files"]
              if entry["path"] == "tools/workbench/MovementInput.cs"]
    local = hash_file(Path(__file__).resolve().parents[1] / "MovementInput.cs")
    require(hashes == [local], "missing or mismatched cloud input driver")
    return local


def read_trace(path, cell):
    raw = path.read_bytes()
    active, count, hz = struct.unpack_from("<iiq", raw)
    require(not active and 0 < count < 32768 and len(raw) == 16 + count * 32 and hz > 0,
            "incomplete capture")
    rows = np.frombuffer(raw, ROW, offset=16)
    require(np.all(rows["cell"] == cell) and np.all(np.diff(rows["tick"]) > 0),
            "cell change or non-monotonic clock")
    for k in ("x", "y", "z", "yaw", "camera"):
        require(np.isfinite(rows[k]).all(), f"nonfinite {k}")
    return rows, hz


def read_inputs(path, hz, first=5):
    with path.open(newline="", encoding="utf-8-sig") as f:
        inputs = list(csv.DictReader(f))
    expected = [(0, "lead")] + [(i, a) for i in range(1, 6) for a in ACTIONS]
    require(len(inputs) >= 1 + first * len(ACTIONS) and
            [(int(r["trial"]), r["action"]) for r in inputs] == expected[:len(inputs)],
            "missing or duplicate leg")
    last = 0
    for r in inputs:
        a = r["action"]
        start, change, release = [int(r[k]) for k in ("start", "change", "release")]
        require((start - last) / hz > .90, f"{a} missing rest")
        first = {"lead": 2.4, "return": 1.95, "align": .7, "reset": 1.25}.get(a, 1.4)
        second = {"reverse": 1.62, "right": 1.25, "reset": 1.4}.get(a, 0)
        require(bool(change) == bool(second) and abs(((change or release) - start) / hz - first) < .03,
                f"{a} bad hold duration")
        if second:
            require(abs((release - change) / hz - second) < .03, f"{a} bad second hold")
        last = release
    return inputs


def sustained(condition, duration=.06, *, threshold="threshold"):
    length = round(duration / STEP) + 1
    found = np.flatnonzero(np.convolve(condition, np.ones(length), mode="valid") == length)
    require(len(found), f"{threshold} was not sustained for {duration * 1000:.0f} ms")
    return float(found[0] * STEP * 1000)


def degrees(radians):
    return np.rad2deg(np.arctan2(np.sin(radians), np.cos(radians)))


def measure(rows, hz, leg, curves=None):
    """Use measured approach as the forward axis. Positive turns go right."""
    action = leg["action"]
    start, change, release = [int(leg[k]) for k in ("start", "change", "release")]
    edge = change or release
    keep = (rows["tick"] > start - .32 * hz) & (rows["tick"] < release + .92 * hz)
    r = rows[keep]
    t = (r["tick"] - edge) / hz
    launch = (start - edge) / hz
    end = (release - edge) / hz
    require(len(t) > 50 and t[0] < launch - .2 and t[-1] > end + .80, "incomplete leg")
    gap = np.diff(t).max()
    require(gap <= .050, f"sample gap {gap * 1000:.1f} ms")
    require(np.ptp(r["z"]) < .16, "height change")
    xy = np.stack([r["x"], r["y"]]).astype(float)
    def pos(at):
        return np.array([np.interp(at, t, v) for v in xy])
    approach = (pos(-.05) - pos(-.40)) / .35
    speed = np.linalg.norm(approach)
    require(2.5 < speed < 6.5, f"invalid approach {speed:.2f} m/s")
    forward = approach / speed
    right = np.array([forward[1], -forward[0]])
    yaw = np.unwrap(r["yaw"].astype(float))
    def heading(at):
        return np.interp(at, t, yaw)
    def velocity(at):
        return (pos(at + .04) - pos(at - .04)) / .08
    angles = degrees(np.arctan2(*forward) - r["camera"][np.searchsorted(t, -.2)])
    approach_yaw = degrees(heading(-.05) - np.arctan2(*forward))
    settle = np.median(xy[:, t > end + .70], axis=1)
    require(np.linalg.norm(pos(launch) - pos(launch - .18)) < .025, "moving before input")
    require(np.linalg.norm(pos(end + .70) - pos(end + .82)) < .025, "moving after release")
    info = dict(trial=int(leg["trial"]), action=action, max_gap_ms=gap * 1000,
                approach_mps=speed, approach_facing_deg=approach_yaw, camera_error_deg=angles)
    grid = np.arange(0., 1.15, STEP)
    # Even spacing for inspection only. Thresholds use the full sampling grid.
    points = np.arange(51) * .02
    def series(key, values):
        if curves is not None:
            curves.setdefault(key, []).append(values)
    if action == "jog":
        v = forward @ velocity(grid + launch)
        distance = np.linalg.norm(pos(np.arange(0., .76, STEP)) - settle[:, None], axis=0)
        outside = np.flatnonzero(distance > .01)
        info.update(start90_ms=sustained(v >= .9 * speed, threshold="90% jog speed"),
                    start3_ms=sustained(v >= 3., threshold="3 m/s jog speed"),
                    stop_cm=distance[0] * 100,
                    stop_ms=float((outside[-1] + 1) * STEP * 1000) if len(outside) else 0.,
                    start_facing_error_deg=degrees(heading(launch) - np.arctan2(*forward)))
        series("start", forward @ velocity(points + launch))
        series("brake", forward @ (pos(points[:36]) - pos(0)[:, None]) * 100)

    elif action == "right":
        v = velocity(grid)
        turn = np.rad2deg(np.arctan2(right @ v, forward @ v))
        require(np.median(turn[-30:]) > 65, "turn not completed")
        series("travel", np.interp(points, grid, turn))
        series("facing", degrees(heading(points) - heading(0)))
        info.update(turn45_ms=sustained(turn >= 45, threshold="45 degree right turn"),
                    turn80_ms=sustained(turn >= 80, threshold=f"80 degree right turn (peak {turn.max():.1f})"),
                    facing167_deg=degrees(heading(1/6) - heading(0)),
                    facing1000_deg=degrees(heading(1.) - heading(0)),
                    travel167_deg=np.interp(1/6, grid, turn),
                    overshoot_cm=100 * max(forward @ (pos(grid) - pos(0)[:, None])))
    else:
        v = forward @ velocity(grid)
        require(np.median(v[-30:]) < -1., "reversal not completed")
        series("reverse", forward @ velocity(points))
        info.update(reverse_ms=sustained(v <= -.25, threshold="0.25 m/s backward"),
                    reverse_cm=100 * max(forward @ (pos(grid) - pos(0)[:, None])),
                    reverse_facing_deg=abs(degrees(heading(1.2) - heading(0))))
    return info


def read_capture(folder, first=5):
    run = read_json(folder / "result.json")
    # Never change the original verdict. A focus interruption can leave
    # complete earlier trials because the driver logs only after key-up and rest.
    interrupted = (first < 5 and run["outcome"] == "blocked" and
                   "Lost owned game window" in run["message"] and "shutdown failed" not in run["message"].lower())
    require((run["outcome"] == "passed" or interrupted) and run["temporaryCleanup"]["status"] == "removed",
            "incomplete capture or cleanup")
    fixture = read_json(folder / "fixture.json")
    session = read_json(folder / "session.json")
    recorded = run["feel"]["preset"]
    mode = style_name(recorded)
    require(mode in MODES and run["scenario"] == "LocomotionFeel" + recorded, "wrong scenario")
    modules = (folder / "modules.txt").read_text(encoding="utf-8-sig").lower().splitlines()
    require(("osf locomotion.dll" in modules) == (mode != "Vanilla"), "wrong loaded DLLs")
    require("osffeelprobe.dll" in modules and "dymc.dll" not in modules, "recorder or Stride mismatch")
    if mode != "Vanilla":
        require(run["releaseSha256"] == run["feel"]["modules"]["OSF Locomotion.dll"], "wrong release")
        speed = read_profile(folder / "OSF Locomotion.ini", folder / "logs/OSF Locomotion.log", mode)
        require(run.get("speedProfile", speed["profile"]) == speed["profile"], "recorded speed profile mismatch")
        run["feel"]["speed"] = speed
    rows, hz = read_trace(folder / "actor.bin", fixture["cellFormId"])
    require(len(rows) == run["feel"]["samples"], "sample count mismatch")
    return run, fixture, session, mode, rows, hz, interrupted


def check_centers(rows, legs):
    for leg in legs:
        if leg["action"] == "return":
            start = np.searchsorted(rows["tick"], int(leg["start"])) - 1
            require(start >= 0 and abs(float(rows["x"][start]) + 9) <= 1.6 and
                    abs(float(rows["y"][start]) - 12) <= 1.6, f"trial {leg['trial']} outside clear lane")


def score(folder, first=5):
    run, fixture, session, mode, rows, hz, interrupted = read_capture(folder, first)
    require(run["feel"].get("course") != "travel", "wrong course")
    legs = read_inputs(folder / "inputs.csv", hz, first if interrupted else 5)
    require(rows["tick"][0] < int(legs[0]["start"]) and
            rows["tick"][-1] > int(legs[-1]["release"]) + .7 * hz, "truncated trace")
    centered = run["feel"].get("centered", False)
    if centered:
        require(run["feel"].get("aligned") and fixture["cellFormId"] == 2876329 and
                run["feel"].get("companionPauseRequested") == "Starfield.esm:00005986", "wrong lane fixture")
        check_centers(rows, legs)
    trials, gaps, curves, extra = [], [], {}, []
    for leg in legs:
        if leg["action"] not in ("jog", "reverse", "right"):
            continue
        selected = int(leg["trial"]) <= first
        try:
            leg_curves = {}
            values = measure(rows, hz, leg, leg_curves)
            if not selected:
                extra.append(values)
                continue
            trials.append(values)
            for k, series in leg_curves.items():
                curves.setdefault(k, []).extend(series)
        except ValueError as exc:
            if selected:
                gaps.append(f"{leg['trial']} {leg['action']} {exc}")
            else:
                extra.append(dict(trial=int(leg['trial']), action=leg['action'], excluded=str(exc)))
    fields = sorted(set().union(*(t.keys() for t in trials)) - {"action", "trial"})
    stats = {}
    for k in fields:
        values = [float(r[k]) for r in trials if k in r]
        stats[k] = dict(median=float(np.median(values)), low=min(values), high=max(values), n=len(values))
    return dict(mode=mode, id=run["id"], game=session["gameVersion"], fixture=fixture["files"],
                speed=run["feel"].get("speed"), capture_status=run["outcome"], capture_message=run["message"],
                completed_repetitions=(len(legs) - 1) // len(ACTIONS),
                probe=run["feel"]["modules"]["OSFFeelProbe.dll"],
                harness=run["feel"]["modules"]["OSFTestHarness.dll"],
                driver=driver_hash(folder, run["id"]), aligned=run["feel"].get("aligned", False),
                centered=centered,
                release=run.get("releaseSha256"), pack=run.get("packSha256"),
                archive=run.get("archiveSha256"), trace=hash_file(folder / "actor.bin"),
                samples=len(rows), sample_rate=(len(rows)-1)*hz/float(rows["tick"][-1]-rows["tick"][0]),
                first=first, gaps=gaps, trials=trials, stats=stats, additional_legs=extra,
                medians_20ms={k: np.median(arr, axis=0).round(3).tolist() for k, arr in curves.items()})


METRICS = {
    "approach_mps": "Approach speed (m/s)",
    "start3_ms": "Start to 3 m/s (ms)",
    "start90_ms": "Start to 90% jog speed (ms)",
    "stop_cm": "Travel after release (cm)",
    "stop_ms": "Settle within 1 cm (ms)",
    "turn45_ms": "Travel turns 45° (ms)",
    "turn80_ms": "Travel turns 80° (ms)",
    "overshoot_cm": "Forward carry in a right turn (cm)",
    "facing167_deg": "Facing change at 167 ms (°)",
    "travel167_deg": "Travel change at 167 ms (°)",
    "facing1000_deg": "Facing change after 1 s (°)",
    "reverse_ms": "Reverse travel begins (ms)",
    "reverse_cm": "Forward carry on reversal (cm)",
    "reverse_facing_deg": "Facing change after 1.2 s of reversal (°)",
}


def report(captures, out):
    data = {c["mode"]: c for c in captures}
    require(len(data) == len(captures) == 4 and set(data) == set(MODES), "need all four distinct captures")
    for key in ("game", "fixture", "probe", "harness", "driver", "aligned", "centered", "archive", "first"):
        require(all(c[key] == captures[0][key] for c in captures), f"mismatched {key}")
    for key in ("release", "pack"):
        require(len({data[m][key] for m in MODES[1:]}) == 1 and data["Snappy"][key], f"mismatched {key}")
    require(all(data[m]["speed"] == data["Snappy"]["speed"] for m in MODES[1:]), "mismatched speed settings")
    out.mkdir(parents=True, exist_ok=False)
    complete = not any(c["gaps"] for c in captures)
    result = dict(selected_trials_complete=complete, scorer=hash_file(Path(__file__)), captures=data)
    (out / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    first = captures[0]["first"]
    lines = ["# Third-person jogging in Starfield", "",
             f"Locomotion speed profile · {data['Snappy']['speed']['profile']}", "",
             f"Medians and observed ranges for the first {first} of 5 repetitions per setup. Each setup uses one fresh launch.",
             "", "| Measurement | " + " | ".join(MODES) + " |", "|---|---:|---:|---:|---:|"]
    for key, label in METRICS.items():
        cells = []
        for name in MODES:
            stat = data[name]["stats"].get(key)
            if not stat:
                cells.append("Missing")
                continue
            places = 2 if key.endswith("mps") else 0 if key.endswith("ms") else 1
            unit = [f"{stat[k]:.{places}f}" for k in ("median", "low", "high")]
            cells.append(f"{unit[0]} ({unit[1]}–{unit[2]})")
        lines.append("| " + " | ".join([label] + cells) + " |")
    lines += ["", "## Captures", ""]
    for m in MODES:
        c = data[m]
        lines.append(f"- {m} · {c['id']} · {c['samples']} samples · {c['sample_rate']:.1f} Hz")
        if c["capture_status"] != "passed":
            lines.append(f"  - Full capture blocked after {c['completed_repetitions']} repetitions. "
                         "The window lost focus. Only complete earlier trials are compared.")
        lines.extend(f"  - Excluded trial {g}" for g in c["gaps"])
        lines.extend(f"  - Outside the comparison, trial {v['trial']} ({v['action']}) failed the check for {v['excluded']}."
                     for v in c["additional_legs"] if "excluded" in v)
    lines += ["", "## Method", "",
              "Same save, keyboard and third-person view. Vanilla used the test harness and recorder with Locomotion absent. "
              "All presets used the same release DLL and pack. All captures completed cleanup.",
              "", "Timing starts at the injected key event. Actor position includes the effects of smoothing and input delay. "
              "Speeds use a centered 80 ms displacement. The reference is the last steady 350 ms ending 50 ms before each input change. "
              "Thresholds must hold for 60 ms. Travel angle is relative to the approach. Facing uses actor yaw.",
              "", "Stop distance is the displacement from release to rest. Reversal time ends when backward travel reaches 0.25 m/s. "
              "Forward carry is the furthest point along the original line during the next 1.15 s. "
              "See comparison.json for build identities and individual trials."]
    if not complete:
        lines.insert(2, "**Incomplete. See excluded trials below.**")
    (out / "comparison.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return complete


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs=4)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--first", type=int, default=5, choices=(3, 4, 5),
                        help="Compare the same initial repetitions if later legs reach clutter. Preserve all observations.")
    args = parser.parse_args()
    try:
        ok = report([score(path, args.first) for path in args.runs], args.out)
        print(args.out / "comparison.md")
        sys.exit(0 if ok else 2)
    except (ValueError, OSError, KeyError, struct.error) as exc:
        print(f"Blocked. {exc}", file=sys.stderr)
        sys.exit(2)
