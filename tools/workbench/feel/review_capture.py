"""Extract observations from a completed independent review capture. No visual verdict."""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from compare import degrees, hash_file, measure, read_json, read_trace, require
from speed_profile import read_profile, style_name
from travel import drift


# Recovery extension v1 of OSFFeelProbe. Each row shares its actor sample's tick.
CAMERA = np.dtype([(k, "<f4") for k in ("free_x", "field220", "zoom_target", "zoom_current",
                                        "field22c", "field230")] +
                  [(k, "u1") for k in ("free", "screen", "aim", "reserved")] + [("state", "<u4")])
CAMERA_MARKS = ("orbit-start", "orbit--85", "orbit-85", "zoom-120", "zoom--120",
                "drawn-start", "drawn-end", "aim-end")


def camera_observations(rows, hz, marks, samples):
    require(len(rows) == len(samples), "mismatched camera sample count")
    require(list(marks) == list(CAMERA_MARKS), "incomplete camera sequence")
    ticks = [marks[name]["tick"] for name in CAMERA_MARKS]
    require(rows["tick"][0] < ticks[0] and np.all(np.diff(ticks) > 0), "invalid camera marks")
    selected = rows["tick"] >= ticks[0] - .25 * hz
    require(np.all(samples["state"][selected] == 20), "missing third-person camera")
    for name in CAMERA.names[:6]:
        require(np.isfinite(samples[name][selected]).all(), f"nonfinite {name}")

    # Preserve raw radians at each stop and compare directions modulo one turn.
    # The view is sampled on the queue drain, independently of plugin hooks.
    stops = {}
    for name, tick in zip(CAMERA_MARKS, ticks):
        mask = (rows["tick"] > tick - .25 * hz) & (rows["tick"] <= tick)
        require(mask.sum() >= 5 and tick - rows["tick"][mask][-1] < .1 * hz,
                f"missing settled samples at {name}")
        stop = {k: float(np.median(samples[k][mask])) for k in CAMERA.names[:6]}
        stop.update({k: int(samples[k][mask][-1]) for k in ("free", "screen", "aim")})
        stop.update({k: float(rows[k][mask][-1]) for k in ("camera", "yaw")})
        stops[name] = stop

    def error(mask):
        delta = samples["field230"][mask].astype(float) - rows["camera"][mask]
        return dict(samples=len(delta), p95_deg=float(np.percentile(abs(degrees(delta)), 95)),
                    max_deg=float(max(abs(degrees(delta)))))

    masks = {"orbit": (rows["tick"] >= ticks[0]) & (rows["tick"] <= ticks[2]),
             "zoom": (rows["tick"] >= ticks[2]) & (rows["tick"] <= ticks[4]),
             "drawn_turn": (rows["tick"] >= ticks[5]) & (rows["tick"] <= ticks[6]),
             "aim": (rows["tick"] >= ticks[6]) & (rows["tick"] <= ticks[7]) & (samples["aim"] != 0)}
    return dict(stops=stops, current_view_error={k: error(v) if v.any() else None for k, v in masks.items()})


def timing(ticks, hz):
    gaps = np.diff(ticks) * 1000. / hz
    require(len(gaps) > 1 and min(gaps) > 0, "missing or non-monotonic samples")
    return dict(intervals=len(gaps), mean_ms=np.mean(gaps), median_ms=np.median(gaps),
                p95_ms=np.percentile(gaps, 95), p99_ms=np.percentile(gaps, 99),
                max_ms=max(gaps), over_50ms=int(sum(gaps > 50)))


def lateral(rows, hz, feet, inputs):
    expected = [(key, sprint, gap) for sprint in ("False", "True")
                for gap in (0, 24, 48) for key in "AD"]
    require([(r["first"], r["sprint"], int(r["gap"])) for r in inputs] == expected,
            "incomplete turn sequence")
    results = []
    last = 0
    for i, leg in enumerate(inputs, 1):
        start, up, change, release = [int(leg[k]) for k in ("start", "up", "change", "release")]
        require(last < start < up <= change < release and abs((up - start) / hz - .920) < .03 and
                abs((release - change) / hz - 1.25) < .03 and
                abs((change - up) / hz * 1000 - int(leg["gap"])) < 10, "unexpected turn inputs")
        last = release
        info = measure(rows, hz, dict(leg, trial=i, action="reverse"))
        t = (rows["tick"] - change) / hz
        window = (t >= -.25) & (t <= 1.0)
        yaw = np.unwrap(rows["yaw"][window].astype(float))
        require(np.isfinite(feet[window]).all(), "missing foot samples")
        info.update(first=leg["first"], sprint=leg["sprint"] == "True", gap=int(leg["gap"]),
                    max_yaw_step_deg=np.max(np.abs(degrees(np.diff(yaw)))),
                    plants=drift(t[window], feet[window]))
        results.append(info)
    return results


def settings_video(folder, rows, hz, capture_id):
    media = read_json(folder / "media.json")
    if (folder / "job.json").exists():
        job = read_json(folder / "job.json")
        receipt = read_json(folder / "media-receipt.json")
        require(job["status"] == "passed" and job["case"] == "SettingsVideo" and
                job["resultSummary"]["captureId"] == capture_id and capture_id in job["scriptArgs"] and
                media["mode"] in job["scriptArgs"] and receipt["acknowledged"] and
                receipt["job"] == job["id"] and receipt["runner"] == job["runnerId"] and
                receipt["indexHash"] == hash_file(folder / "media.json") and receipt["clips"] == 3 and
                receipt["bytes"] == sum(c["bytes"] for c in media["clips"]), "wrong relay receipt")
    clips = media["clips"]
    require(media["id"] == capture_id and media["clockHz"] == hz and
            [c["name"] for c in clips] == ["JogStop", "JogAD", "SprintDA"], "wrong settings recording")
    fps = {"Visual": 60, "Precision": 120}[media["mode"]]
    feet = np.fromfile(folder / "feet.bin", dtype="<f4").reshape(len(rows), 4, 3)
    previous = int(rows["tick"][0])
    results = {}
    for i, clip in enumerate(clips, 1):
        name, key = clip["name"], f"m{i:02d}"
        require(clip["key"] == key and clip["marker"] == i and
                hash_file(folder / f"{key}.mp4") == clip["sha256"], f"{name} video identity")
        frames = [json.loads(line) for line in (folder / f"{key}-video-frames.jsonl").read_text().splitlines()]
        stamps = np.array([f["qpc100ns"] for f in frames], dtype=np.int64)
        require(len(frames) == clip["frames"] and len(frames) > 1 and clip["fps"] == fps and
                all(f["index"] == j for j, f in enumerate(frames)), f"{name} frame count")
        gaps = np.diff(stamps) / 10000.
        require(min(gaps) > 0 and max(gaps) <= 3000 / fps and 1000 / np.mean(gaps) >= .95 * fps,
                f"{name} frame cadence")
        first, last = stamps[[0, -1]] * (hz / 1e7)
        begin, trigger, end = clip["begin"], clip["trigger"], clip["end"]
        require(previous < first < begin < trigger <= end < last < rows["tick"][-1], f"{name} coverage")
        previous = last
        inside = (rows["tick"] >= first) & (rows["tick"] <= last)
        r = rows[inside]
        require(len(r) > 20 and np.isfinite(feet[inside]).all(), f"{name} missing actor or foot samples")
        # The lane faces +Y. Require movement on both sides of each reversal.
        axis = r["y"] if i == 1 else r["x"] * (-1 if i == 2 else 1)
        distance = float(np.max(axis) - axis[0])
        back = float(np.max(axis) - axis[-1])
        require(distance > 1 and (back > 1 if i > 1 else back < .1), f"{name} incomplete travel")
        results[name] = dict(frames=len(frames), fps=1000 / np.mean(gaps), max_gap_ms=max(gaps),
                             approach_m=distance, return_m=back, queue=timing(r["tick"], hz))
    return results


def menu_resume(rows, hz, trials):
    """Measure unpaused game-queue intervals. The paused gap is not a frame."""
    names = ["control", "toggle-matched", "fast-sprint", "repeat-control"]
    if len(trials) == 5:
        names.append("native-pause")
    require([trial["trial"] for trial in trials] == names, "incomplete menu sequence")
    previous = 0
    results = {}
    ticks = rows["tick"]
    for trial in trials:
        name = trial["trial"]
        start, end, request = (int(trial[k]) for k in ("resumeIndex", "endIndex", "closeTick"))
        require(previous < start < end <= len(rows) and
                ticks[start - 1] + 6 * hz < request <= ticks[start], f"{name} missing pause boundary")
        previous = end
        elapsed = (ticks[start:end] - ticks[start]) / hz
        require(3.5 <= elapsed[-1] < 8 and np.all(np.diff(elapsed) > 0), f"{name} incomplete recovery")
        distance = float(np.hypot(*[rows[axis][end-1] - rows[axis][start] for axis in ("x", "y")]))
        if name != "native-pause":
            require(distance > .25, f"{name} missing movement")
        # Include the first sample beyond the cut so a long interval that
        # straddles the one-second mark stays in the early window.
        cut = np.searchsorted(elapsed, 1.)
        results[name] = dict(travel_m=distance,
                             first_second=timing(ticks[start:start+cut+1], hz),
                             recovery=timing(ticks[start+cut:end], hz))
    return results


def check_run(run):
    require(run["outcome"] == "passed" and run["temporaryCleanup"]["status"] == "removed",
            "incomplete run or cleanup")
    mode, route = run["feel"]["preset"], run["feel"]["course"]
    require(style_name(mode) in ("Natural", "Vanilla") and
            route.lower() in ("lateral", "neon", "gym", "parkour", "recovery", "settings", "menuresume"), "unknown route")
    require(run["scenario"].lower() == f"LocomotionReview{route}{mode}".lower(), "wrong route")
    loaded = run["feel"]["modules"]
    if route.lower() == "menuresume":
        require(loaded.get("OSFSettings.dll") and run.get("schemaSha256"), "missing Settings fixture")
    require(bool(run.get("releaseSha256")) == (mode != "Vanilla") and
            loaded.get("OSF Locomotion.dll") == run.get("releaseSha256") and
            ("OSF Locomotion.dll" in loaded) == (mode != "Vanilla"), "wrong release")
    if route.lower() == "parkour":
        require(mode != "Vanilla" and run.get("parkourSha256") and
                loaded.get("OSF Parkour.dll") == run["parkourSha256"], "wrong Parkour build")
    else:
        require("OSF Parkour.dll" not in loaded, "unexpected Parkour")
    return route.lower(), loaded


def inspect(folder):
    run = read_json(folder / "result.json")
    route, loaded = check_run(run)
    marks = {}
    for line in (folder / "events.jsonl").read_text(encoding="utf-8-sig").splitlines():
        event = json.loads(line)
        if event["kind"] == "review":
            require(event["name"] not in marks, "duplicate marker")
            marks[event["name"]] = event["data"]
    cell = next(iter(marks.values()))["cell"] if marks else read_json(folder / "fixture.json")["cellFormId"]
    rows, hz = read_trace(folder / "actor.bin", cell)
    require(len(rows) == run["feel"]["samples"], "sample count")
    require(all(m["cell"] == cell for m in marks.values()), "marker cell change")
    out = dict(id=run["id"], modules=loaded, cell=cell, samples=len(rows), marks=marks)
    if route == "menuresume":
        require(cell == 2876329, "wrong menu fixture")
        with (folder / "menu-resume.csv").open(encoding="utf-8-sig", newline="") as f:
            out["resume"] = menu_resume(rows, hz, list(csv.DictReader(f)))
    elif route == "settings":
        require(cell == 2876329 and style_name(run["feel"]["preset"]) == "Natural" and run.get("packSha256"),
                "wrong settings fixture")
        out["speed"] = read_profile(folder / "OSF Locomotion.ini", folder / "logs/OSF Locomotion.log", "Natural")
        require(out["speed"]["profile"] in ("FastSprint", "Matched"), "wrong settings speed")
        out["clips"] = settings_video(folder, rows, hz, run["captureId"])
    elif route == "recovery" and "cameraVersion" in run["feel"]:
        require(run["feel"]["cameraVersion"] == 1, "unknown camera version")
        raw = (folder / "camera.bin").read_bytes()
        require(len(raw) == len(rows) * CAMERA.itemsize, "wrong camera byte count")
        out["camera"] = camera_observations(rows, hz, marks, np.frombuffer(raw, CAMERA))
    elif route == "lateral":
        feet = np.fromfile(folder / "feet.bin", dtype="<f4").reshape(len(rows), 4, 3)
        with (folder / "lateral.csv").open(encoding="utf-8-sig", newline="") as f:
            out["turns"] = lateral(rows, hz, feet, list(csv.DictReader(f)))
    elif route == "neon":
        legs = [f"{action}-{i}" for i in range(1, 5) for action in ("out", "back")]
        require(cell == 0x71D5A and list(marks) == ["start", *legs, "end"], "incomplete Neon route")
        inside = (rows["tick"] >= marks["start"]["tick"]) & (rows["tick"] <= marks["end"]["tick"])
        out["queue"] = timing(rows["tick"][inside], hz)
    elif route in ("gym", "parkour"):
        out["terrain"] = {}
        trials = ("stairs", "ramp", "knee", "rail", "corner", "mantle", "stack")
        require((cell & 0xFFFFFF) == 0x800 and run.get("gymSha256") and
                list(marks) == [t+s for t in trials for s in ("", "-end", "-retreat")],
                "incomplete gym route")
        for name in trials:
            mask = (rows["tick"] >= marks[name]["tick"]) & (rows["tick"] <= marks[name+"-end"]["tick"])
            r = rows[mask]
            require(len(r) > 20, f"missing {name}")
            out["terrain"][name] = dict(peak_z=float(max(r["z"])), end_z=float(r["z"][-1]),
                                        dx=float(np.ptp(r["x"])), dy=float(np.ptp(r["y"])))
    return out


if __name__ == "__main__":
    print(json.dumps(inspect(Path(sys.argv[1])), indent=2, allow_nan=False))
