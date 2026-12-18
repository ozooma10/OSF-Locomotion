"""Score a single travel capture or a matched vanilla plus three-preset set."""
import argparse
import csv
import json
import struct
import sys
from pathlib import Path

import numpy as np

from compare import MODES, driver_hash, hash_file, measure, read_capture, require
from speed_profile import PROFILES

GAITS = ("walk", "jog", "sprint")


def drift(t, feet):
    """Horizontal displacement over 50 ms at each low toe pass, in cm.

    Select by height and duration so a fast sliding foot cannot filter itself out.
    This is a repeatable proxy, not a measurement of shoe/terrain contact.
    """
    samples = []
    for side in (0, 2):
        ankle, toe = feet[:, side], feet[:, side + 1]
        z = toe[:, 2]
        require(np.ptp(z) > .04, "no toe swing")
        low = np.flatnonzero(z <= np.percentile(z, 5) + .015)
        for group in np.split(low, np.flatnonzero(np.diff(t[low]) > .045) + 1):
            # Reject brief toe passes during swing and truncated plants.
            if len(group) < 3 or np.ptp(t[group]) < .065 or group[0] == 0 or group[-1] == len(t) - 1:
                continue
            center = (t[group[0]] + t[group[-1]]) / 2
            window = center + np.array([-.025, .025])
            if window[0] < t[0] or window[1] > t[-1]:
                continue
            def shift(point):
                delta = [np.diff(np.interp(window, t, axis))[0] for axis in point[:, :2].T]
                return 100 * np.linalg.norm(delta)
            samples.append(dict(side="LR"[side // 2], time=center, toe_cm=shift(toe), ankle_cm=shift(ankle)))
    return samples


def cadence(t, feet, gait):
    """Fit a full left-right cycle to the measured ankle and toe heights."""
    grid = np.arange(t[0], t[-1], .002)
    height = np.array([np.interp(grid, t, p[:, 2]) for p in feet.transpose(1, 0, 2)])
    signal = height[:2] - height[2:]
    signal -= signal.mean(axis=1, keepdims=True)
    power = np.mean(signal ** 2)
    require(power > .0001, "missing alternating steps")
    # Compare equal phases, not the count of low toe passes. Foot roll or
    # a brief contact can split a plant. At half a cycle the feet swap.
    lags = np.arange(425, 926) if gait == "walk" else np.arange(175, 401)
    errors = np.array([np.mean((signal[:, i:] - signal[:, :-i]) ** 2) for i in lags])
    lag = int(lags[np.argmin(errors)])
    half = lag // 2
    require(lags[0] < lag < lags[-1] and errors.min() < .25 * power and
            np.mean(signal[:, half:] * signal[:, :-half]) < 0, "no stable alternating cycle")
    return 120 / (.002 * lag)


def recovery_cm(t, feet, stop_ms):
    """Maximum horizontal travel of either ankle from its position at rest."""
    start = stop_ms / 1000
    keep = (t >= start) & (t < 1.)
    times = t[keep]
    ankles = feet[keep, ::2, :2]
    require(len(times) >= 3 and times[0] - start < .05 and times[-1] > .95 and
            np.diff(times).max() < .05 and np.isfinite(ankles).all(), "incomplete jog recovery")
    return float(100 * np.linalg.norm(ankles - ankles[0], axis=2).max())


def walk_retreat(t, rows, feet):
    """Measure continuous low passes. Keep missing support windows separate from zero drift."""
    keep = (t >= 0) & (t <= .35)
    times, points = t[keep], feet[keep]
    require(len(times) >= 8 and times[0] < .05 and times[-1] > .30 and np.diff(times).max() < .05
            and np.isfinite(points).all(), "incomplete walk brake")
    approach = (t >= -.4) & (t <= -.05)
    require(approach.sum() >= 2, "missing walk approach")
    direction = np.array([rows[k][approach][-1] - rows[k][approach][0] for k in ("x", "y")])
    require(np.linalg.norm(direction) > .15, "missing walk approach")
    forward = points[:, :, :2] @ (direction / np.linalg.norm(direction))
    heights = points[:, :, 2] - rows["z"][keep, None]

    def retreat(index, mask, duration=0.):
        low = np.flatnonzero(mask)
        passes = np.split(low, np.flatnonzero(np.diff(low) > 1) + 1)
        distances = []
        for group in passes:
            if len(group) >= 2 and times[group[-1]] - times[group[0]] >= duration:
                y = forward[group, index]
                distances.append(float(np.max(np.maximum.accumulate(y) - y)) * 100)
        return max(distances, default=None)

    result = dict(low_ankle_retreat_cm={}, low_toe_retreat_cm={}, heel_rise_toe_retreat_cm={})
    for i, side in ((0, "left"), (2, "right")):
        ankle = heights[:, i]
        toe = heights[:, i+1] <= .025
        result["low_ankle_retreat_cm"][side] = retreat(i, ankle <= .145)
        result["low_toe_retreat_cm"][side] = retreat(i+1, toe & (ankle <= .125), .03)
        result["heel_rise_toe_retreat_cm"][side] = retreat(i+1, toe & (ankle <= .170), .03)
    require(any(v is not None for v in result["low_ankle_retreat_cm"].values()), "no low ankle during walk brake")
    return result


def cruise(rows, feet, hz, leg):
    start, change, release = (int(leg[k]) for k in ("start", "change", "release"))
    gait = leg["action"]
    if gait == "sprint":
        require(abs((change - start) / hz - .25) < .035, "missing sprint input")
    else:
        require(change == 0, "unexpected input")
    duration = 3.65 if gait == "sprint" else 3.4
    require(abs((release - (change or start)) / hz - duration) < .035, "wrong hold")
    t = (rows["tick"] - release) / hz
    mask = (t >= -1.7) & (t <= -.1)
    r, t, points = rows[mask], t[mask], feet[mask]
    require(len(t) >= 60 and np.ptp(t) > 1.54 and np.diff(t).max() < .05, "sparse travel samples")
    require(np.ptp(r["z"]) < .08, "uneven lane")
    require(np.isfinite(points).all(), "missing foot transforms")
    xy = np.array([r["x"], r["y"]], dtype=float).T
    def rate(selection):
        return np.linalg.norm(np.polyfit(t[selection], xy[selection], 1)[0])
    speed = rate(slice(None))
    require(.8 < speed < 12 and max(abs(rate(m) / speed - 1) for m in (t < -.9, t >= -.9)) < .06,
            f"{gait} did not reach steady speed ({speed:.3f})")
    # The shorter pace window can cut both right-foot plants in half at
    # walking cadence. Include complete cycles from 0.8 s after walk onset.
    if gait == "walk":
        t = (rows["tick"] - release) / hz
        mask = (t >= -2.6) & (t <= -.1)
        t, points = t[mask], feet[mask]
        require(np.ptp(t) > 2.44 and np.diff(t).max() < .05 and np.isfinite(points).all(),
                "incomplete walk contacts")
    plants = drift(t, points)
    cycle_t = (rows["tick"] - release) / hz
    window = (cycle_t >= (-2.60 if gait == "walk" else -2.0)) & (cycle_t <= -.1)
    cycle_t, joints = cycle_t[window], feet[window]
    require(np.ptp(cycle_t) > (2.44 if gait == "walk" else 1.84) and np.diff(cycle_t).max() < .05
            and np.isfinite(joints).all(), "incomplete cadence trace")
    spm = cadence(cycle_t, joints, gait)
    result = dict(trial=int(leg["trial"]), action=gait, speed=speed, spm=spm,
                  step_m=speed * 60 / spm, plants=plants)
    if gait == "walk":
        result.update(walk_retreat((rows["tick"] - release) / hz, rows, feet))
    if gait == "jog":
        # Fit again on the speed samples to show how much the first
        # 300 ms influence the official 1.9 s cadence.
        try:
            result["speed_window_spm"] = cadence(t, points, gait)
        except ValueError as exc:
            result["speed_window_spm"] = None
            result["speed_window_error"] = str(exc)
        result.update(measure(rows, hz, leg))
        result["recovery_cm"] = recovery_cm((rows["tick"] - release) / hz, feet, result["stop_ms"])
    return result


def score(folder):
    run, fixture, session, mode, rows, hz, _ = read_capture(folder)
    require(run["feel"]["course"] == "travel", "wrong course")
    feet = np.fromfile(folder / "feet.bin", dtype="<f4").reshape(-1, 4, 3)
    require(len(rows) == len(feet), "incomplete feet")
    with (folder / "inputs.csv").open(encoding="utf-8-sig", newline="") as f:
        inputs = list(csv.DictReader(f))
    expected = [(0, "lead")] + [(i, k) for i in range(1, 4) for k in GAITS] + [(1, "reverse"), (1, "right")]
    require([(int(l["trial"]), l["action"]) for l in inputs] == expected, "incomplete course")
    require(all(int(b["start"]) - int(a["release"]) >= hz for a, b in zip(inputs, inputs[1:])), "missing rest")
    trials = [cruise(rows, feet, hz, leg) for leg in inputs[1:-2]]
    stats = {}
    for gait in GAITS:
        legs = [l for l in trials if l["action"] == gait]
        speeds = [l["speed"] for l in legs]
        plants = [p for l in legs for p in l["plants"]]
        require(all(sum(p["side"] == s for p in plants) >= 2 for s in "LR"), f"{gait} insufficient contacts")
        stats[gait] = dict(mps=np.median(speeds), low=min(speeds), high=max(speeds), contacts=len(plants),
                           spm=np.median([l["spm"] for l in legs]), step_m=np.median([l["step_m"] for l in legs]),
                           toe_cm=np.median([p["toe_cm"] for p in plants]),
                           toe_p90_cm=np.percentile([p["toe_cm"] for p in plants], 90),
                           ankle_cm=np.median([p["ankle_cm"] for p in plants]))
    require(stats["walk"]["high"] < 2.8 < stats["jog"]["low"] and
            stats["sprint"]["low"] > stats["jog"]["high"] * 1.12, "gait not observed")
    momentum = {k: np.median([l[k] for l in trials if k in l])
                for k in ("start90_ms", "stop_ms", "stop_cm", "recovery_cm")}
    turns = [measure(rows, hz, leg) for leg in inputs[-2:]]
    return dict(mode=mode, id=run["id"], game=session["gameVersion"], fixture=fixture["files"],
                companion_pause_requested=run["feel"].get("companionPauseRequested"),
                probe=run["feel"]["modules"]["OSFFeelProbe.dll"], harness=run["feel"]["modules"]["OSFTestHarness.dll"],
                driver=driver_hash(folder, run["id"]), release=run.get("releaseSha256"),
                pack=run.get("packSha256"), speed=run["feel"].get("speed"), stats=stats, momentum=momentum, turns=turns, trials=trials,
                evidence={name: hash_file(folder / name) for name in ("actor.bin", "feet.bin", "inputs.csv")})


def check(data):
    require(set(data) == set(MODES), "need vanilla and all presets")
    for key in ("game", "fixture", "probe", "harness", "driver"):
        require(all(c[key] == data["Vanilla"][key] for c in data.values()), f"mismatched {key}")
    for key in ("release", "pack"):
        require(len({data[m][key] for m in MODES[1:]}) == 1 and data["Snappy"][key], f"mismatched {key}")
    speed = data["Snappy"]["speed"]
    require(speed and all(data[m]["speed"] == speed for m in MODES[1:]), "mismatched speed settings")
    errors = []
    for index, gait in enumerate(GAITS):
        baseline = data["Vanilla"]["stats"][gait]
        target = speed["targets"][index] if speed["targets"] else baseline["mps"]
        native = speed["profile"] == "Legacy" or target == PROFILES["Vanilla"][index]
        cadence_ref = baseline["spm"] if native else np.median([data[m]["stats"][gait]["spm"] for m in MODES[1:]])
        for m in MODES[1:]:
            v = data[m]["stats"][gait]
            v["target_mps"] = target
            v["difference_pct"] = 100 * (v["mps"] / target - 1)
            if abs(v["difference_pct"]) > 1:
                errors.append(f"{m} {gait} exceeds 1% of target {target:.3f} m/s")
            v["cadence_reference"] = "Vanilla" if native else "preset median"
            v["target_spm"] = cadence_ref
            v["cadence_pct"] = 100 * (v["spm"] / cadence_ref - 1)
            if abs(v["cadence_pct"]) > 2:
                errors.append(f"{m} {gait} cadence exceeds 2% difference")
    for metric in ("start90_ms", "stop_ms", "stop_cm"):
        # Responsive eases off over the entire running stride. Weighted
        # still takes longer to launch but sheds speed faster on release.
        order = MODES[1:] if metric == "start90_ms" else ("Snappy", "Weighted", "Responsive")
        if not np.all(np.diff([data[m]["momentum"][metric] for m in order]) > 0):
            errors.append(f"preset ordering changed for {metric}")
    return errors


def report(data, errors):
    profile = next((c["speed"] for c in data.values() if c["speed"]), None)
    reference = "measured vanilla" if not profile or not profile["targets"] else (
        profile["profile"] + " · " + " / ".join(f"{v:g}" for v in profile["targets"]) + " m/s")
    lines = ["# Third-person travel speeds", "",
             f"Speed reference · {reference}. Percentages show deviation from this reference.", "",
             "Three forward runs per gait in the same flat cell. Each speed is the median of three "
             "position fits over the final 1.6 seconds ending 100 ms before key release.", "",
             "| Setup | Walk (m/s) | Jog (m/s) | Sprint (m/s) |",
             "|---|---:|---:|---:|"]
    for mode in MODES:
        if mode not in data:
            continue
        s = data[mode]["stats"]
        values = []
        for g in GAITS:
            suffix = f' ({s[g]["difference_pct"]:+.2f}%)' if "difference_pct" in s[g] else ""
            values.append(f'{s[g]["mps"]:.3f}' + suffix)
        lines.append(f'| {mode} | {" | ".join(values)} |')
    paused = [m for m in MODES if m in data and data[m].get("companion_pause_requested")]
    if paused:
        lines += ["", "The runner requested a companion AI pause to keep the turn clear in " +
                  ", ".join(paused) + "."]
    lines += ["", "## Cadence and step length", "",
              "Each cell shows steps per minute and meters per step. Cadence comes from repeating left and "
              "right foot heights in the recording. Step length is measured travel speed divided by step frequency. "
              "Cadence differences use vanilla for native-speed gaits and the three-preset median otherwise.", "",
              "| Setup | Walk | Jog | Sprint |", "|---|---:|---:|---:|"]
    for mode in MODES:
        if mode in data:
            cells = []
            for gait in GAITS:
                g = data[mode]["stats"][gait]
                diff = f' ({g["cadence_pct"]:+.2f}%)' if "cadence_pct" in g else ""
                cells.append(f'{g["spm"]:.1f}{diff} / {g["step_m"]:.2f} m')
            lines.append(f'| {mode} | {" | ".join(cells)} |')
    lines += ["", "## Jog cycle timing", "",
              "Left-right cycle duration in ms for each trial, measured in 2 ms increments. "
              "Both windows end 100 ms before release. Only the 1.9 s fit determines cadence acceptance. "
              "The 1.6 s fit uses the same samples as speed. A dash indicates an unavailable fit.", "",
              "| Setup | Scored 1.9 s | Speed window 1.6 s |", "|---|---:|---:|"]
    for mode in MODES:
        jogs = [leg for leg in data.get(mode, {}).get("trials", []) if leg["action"] == "jog"]
        if jogs:
            cells = [" / ".join(f'{120000 / leg[key]:.0f}' if leg.get(key) else "–" for leg in jogs)
                     for key in ("spm", "speed_window_spm")]
            lines.append(f'| {mode} | {" | ".join(cells)} |')
    lines += ["", "## Walk release", "",
              "Maximum backward travel in cm over the first 350 ms, across both feet. Each cell shows "
              "ankle / toe / toe with heel rise. Ankle height up to 14.5 cm can include swing. "
              "Toe passes require at least 30 ms within 2.5 cm of ground, with ankle height up to 12.5 or "
              "17 cm respectively. A dash means no such window. The observer cannot identify support or clip selection.", "",
              "| Setup | Trial 1 | Trial 2 | Trial 3 |", "|---|---:|---:|---:|"]
    def peak(values):
        value = max((v for v in values.values() if v is not None), default=None)
        return f"{value:.2f}" if value is not None else "–"

    metrics = ("low_ankle_retreat_cm", "low_toe_retreat_cm", "heel_rise_toe_retreat_cm")
    for mode in MODES:
        if mode in data:
            cells = [" / ".join(peak(trial[key]) for key in metrics)
                     for trial in data[mode].get("trials", []) if trial["action"] == "walk"]
            if cells:
                lines.append(f'| {mode} | {" | ".join(cells)} |')
    lines += ["", "## Jogging", "",
              "Starts and stops are medians of three runs. Start time ends at 90% of the approach speed. "
              "Stop time ends when the player stays within 1 cm of the resting position. "
              "Recovery measures the largest horizontal displacement of either ankle from then until one "
              "second after release. It includes deliberate steps. "
              "The direction changes are single observations. W to D measures an 80° change in travel direction. "
              "W to S measures time to 0.25 m/s backward.", "",
              "| Setup | Start (ms) | Stop (ms) | Travel after release (cm) | Recovery (cm) | W to D (ms) | W to S (ms) |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for mode in MODES:
        if mode in data:
            m = data[mode]["momentum"]
            reverse, right = data[mode]["turns"]
            lines.append(f'| {mode} | {m["start90_ms"]:.0f} | {m["stop_ms"]:.0f} | {m["stop_cm"]:.1f} | '
                         f'{m["recovery_cm"]:.1f} | {right["turn80_ms"]:.0f} | {reverse["reverse_ms"]:.0f} |')
    lines += ["", "## Foot movement", "",
              "Each value is the median horizontal toe displacement in cm over 50 ms centered on a low "
              "toe pass. A rolling foot can move during contact. These measurements cannot establish zero sliding.", "",
              "| Setup | Walk | Jog | Sprint |", "|---|---:|---:|---:|"]
    for mode in MODES:
        if mode in data:
            values = [f'{data[mode]["stats"][g]["toe_cm"]:.2f}' for g in GAITS]
            lines.append(f'| {mode} | {" | ".join(values)} |')
    if errors is not None:
        lines += ["", *errors] if errors else ["", "All nine speeds are within 1% of target and cadences within 2% of reference. "
            "Jog launch time increases from Snappy through Responsive to Weighted. "
            "Stop time and distance increase from Snappy through Weighted to Responsive."]
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    try:
        require(len(args.runs) in (1, 4), "supply one or four runs")
        data = {}
        for path in args.runs:
            c = score(path)
            data[c["mode"]] = c
        errors = check(data) if len(args.runs) == 4 else None
        summary = report(data, errors)
        print(summary)
        if args.out:
            args.out.mkdir(exist_ok=False, parents=True)
            (args.out / "travel.md").write_text(summary, encoding="utf-8")
            (args.out / "travel.json").write_text(json.dumps(dict(captures=data, errors=errors,
                scorer=hash_file(Path(__file__))), indent=2, allow_nan=False), encoding="utf-8")
        if errors:
            sys.exit(1)
    except (OSError, KeyError, ValueError, struct.error) as exc:
        print(f"Blocked. {exc}", file=sys.stderr)
        sys.exit(2)
