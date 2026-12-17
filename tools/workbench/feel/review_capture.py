"""Extract observations from a completed independent review capture. No visual verdict."""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from compare import degrees, measure, read_json, read_trace, require
from travel import drift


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


def check_run(run):
    require(run["outcome"] == "passed" and run["temporaryCleanup"]["status"] == "removed",
            "incomplete run or cleanup")
    mode, route = run["feel"]["preset"], run["feel"]["course"]
    require(mode in ("Responsive", "Vanilla") and
            route.lower() in ("lateral", "neon", "gym", "parkour", "recovery"), "unknown route")
    require(run["scenario"].lower() == f"LocomotionReview{route}{mode}".lower(), "wrong route")
    loaded = run["feel"]["modules"]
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
    if route == "lateral":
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
