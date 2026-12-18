"""Coverage of the signed, disposable locomotion review route. Never infer visual quality."""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

TRIALS = ("AD", "DA", "JumpLeft", "JumpRight", "WallStop")


def motion(rows, marker, names):
    if not rows or not all(r["mm_active"] for r in rows):
        return "blocked", "Missing owned samples"
    active = [r for r in rows if abs(r["move_x"]) > .5]
    if not active:
        return "blocked", "No lateral input"
    sign = -1 if marker in (1, 3, 5) else 1
    if active[0]["move_x"] * sign <= 0:
        return "blocked", "Unexpected approach"
    if marker < 3:
        exit_rows = [r for r in active if r["move_x"] * sign < -.5]
        if not exit_rows or not any(r["sprint"] for r in active) or any(r["wall_blocked"] for r in active):
            return "blocked", "Missing clean sprint crossover"
        if not any(r["vel_x"] * sign > 2 for r in active):
            return "blocked", "No moving approach"
        good = any(r["vel_x"] * sign < -2 for r in exit_rows)
        return ("passed" if good else "failed"), f"Opposite velocity reached {good}"
    if marker < 5:
        peak = max(r["cap_z"] for r in rows) - rows[0]["cap_z"]
        clips = {int(r["mm_clip"]) for r in rows}
        starts = [names[c] for c in sorted(clips) if 0 <= c < len(names) and "_Jump_" in names[c] and "_Start_" in names[c]]
        lands = [names[c] for c in sorted(clips) if 0 <= c < len(names) and "_Jump_" in names[c] and "_Land_" in names[c]]
        detail = f"Rise {peak:.2f} m, jump {starts}, landing {lands}"
        take = "_Jump_LL_Start_" if marker == 3 else "_Jump_RL_Start_"
        if (not any(take in c for c in starts) or not any("_Jump_F_" not in c for c in lands)
                or peak < .3 or any(r["wall_blocked"] for r in active)):
            return "blocked", detail
        good = abs(rows[-1]["cap_z"] - rows[0]["cap_z"]) < .12 and any(r["vel_x"]*sign > 1 for r in active)
        return ("passed" if good else "failed"), detail
    contact = [r for r in active if r["wall_blocked"] and r["wall_brace"] >= .25]
    if not contact or not any(r["sprint"] and r["speed_xy"] > 3 for r in active):
        return "blocked", "Missing sprint stop at wall"
    # WallReach writes take + 1 to ws_take. Values 3 and 4 are the two sprint stops.
    stops = [r for r in contact if r["ws_take"] in (3,4) and r["ws_weight"] > .55]
    detail = f"{len(contact)} blocked brace samples, {len(stops)} active sprint stop samples"
    return ("passed" if any(r["speed_xy"] < .2 for r in stops) else "failed"), detail


def evaluate(root, rows, names, mode):
    checks = {}
    if not rows or any(not math.isfinite(x) for r in rows for x in r.values()) or any(
        b["frame"] != a["frame"]+1 or b["time_s"] <= a["time_s"] for a,b in zip(rows,rows[1:])):
        checks["Trace"] = ("blocked","Invalid or interrupted telemetry")
    clips = []
    if mode != "Standard":
        media = json.loads((root/"media.json").read_text(encoding="utf-8-sig"))
        freq, clips = media["clockHz"], media["clips"]
        if (media["mode"] != mode or freq <= 0 or len(clips) > len(TRIALS) or any(
                c["key"] != f"m{i:02d}" or c["marker"] != i or c["name"] != TRIALS[i-1]
                for i,c in enumerate(clips,1))):
            raise ValueError("Inconsistent capture index")
    for i, name in enumerate(TRIALS, 1):
        group = [r for r in rows if r["marker"] == i]
        checks[name] = motion(group,i,names)
        if mode == "Standard":
            continue
        clip = next((c for c in clips if c["marker"] == i and c["name"] == name), None)
        if not clip or not group:
            checks[name+" capture"] = ("blocked","Missing required clip")
            continue
        fps = 120 if mode == "Precision" else 60
        frames = [json.loads(s) for s in (root/(clip["key"]+"-video-frames.jsonl")).read_text().splitlines()]
        stamps = [f["qpc100ns"] for f in frames]
        gaps = [(b-a)/10000 for a,b in zip(stamps,stamps[1:])]
        q = [round(r["ctrl_qpc"] * 1e7 / freq) for r in group]
        good = (len(stamps) > 1 and min(gaps) > 0 and len(stamps) == clip["frames"] and clip["fps"] == fps
                and all(f["index"] == j for j,f in enumerate(frames))
                and round(1000 * len(gaps) / sum(gaps), 2) == clip["actualFps"]
                and round(max(gaps),2) == clip["maxGapMs"]
                and q[0] > 0 and all(a < b for a,b in zip(q,q[1:]))
                and q[0] <= stamps[0] < stamps[-1] <= q[-1]
                and stamps[0] < clip["begin"]*1e7/freq <= clip["trigger"]*1e7/freq < clip["end"]*1e7/freq < stamps[-1]
                and clip["actualFps"] >= .95*fps and clip["maxGapMs"] <= 3000/fps)
        checks[name+" capture"] = ("passed" if good else "blocked",
            f"{clip['frames']} frames, {clip['actualFps']} FPS, max gap {clip['maxGapMs']} ms")
    return checks


def score(path, dll, mode):
    from analyze import clip_names
    names = clip_names(dll.parent/"OSF/Locomotion/Locomotion.ozzpack")
    root = path.parent
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = [{k: float(v) for k,v in r.items() if k not in ("mm_lower_owner","mm_upper_owner","mm_yield_reason")}
                for r in csv.DictReader(f)]
    checks = evaluate(root, rows, names, mode)
    result = dict(checks=checks, frames=len(rows), sha256=hashlib.sha256(dll.read_bytes()).hexdigest())
    (root/"workbench.json").write_text(json.dumps(result,indent=2))
    report = "# Locomotion visual review\n\n" + "\n".join(f"- **{k}** {v[0]} · {v[1]}" for k,v in checks.items())
    (root/"workbench.md").write_text(report+"\n\nMedia transfer and visual inspection are independent checks.\n",encoding="utf-8")
    print(report.encode("ascii","replace").decode())
    states = {v[0] for v in checks.values()}
    return 1 if "failed" in states else 2 if "blocked" in states else 0


if __name__ == "__main__":
    try:
        sys.exit(score(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3]))
    except Exception as error:
        print(f"Incomplete review evidence: {error}", file=sys.stderr)
        sys.exit(2)
