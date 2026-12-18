"""Score OSFPowerProbe captures, including release builds without CSV logging."""
import argparse
import json
from pathlib import Path
import struct

import numpy as np


FIELDS = ("x y z yaw speed jump power oxygen stage paralyzed dt gravity mx my input "
          "flags extra extra2 active air measured desired camera phase clip scale weapon health").split()
ROW = np.dtype([("tick", "<i8"), ("marker", "<i4"), ("source", "<u4"),
                ("data", "<f4", (28,))])


def load(path):
    data = path.read_bytes()
    stopped, count, frequency = struct.unpack_from("<iiq", data)
    if not (stopped == 0 and 0 < count < 65536 and frequency > 0 and len(data) == 16 + count * ROW.itemsize):
        raise ValueError("Incomplete power recording")
    rows = np.frombuffer(data, dtype=ROW, offset=16)
    if (np.diff(rows["tick"]) < 0).any() or (np.diff(rows["marker"]) < 0).any():
        raise ValueError("Out of order recording")
    for marker in np.unique(rows["marker"]):
        group = rows[rows["marker"] == marker]
        times = (group["tick"] - group["tick"][0]) / frequency
        frames = group["source"] == 0
        events = [(round(t, 4), int(r["source"]), r["data"].tobytes().split(b"\0")[0].decode(errors="replace"))
                  for t, r in zip(times[~frames], group[~frames])]
        yield int(marker), dict(t=times[frames], **dict(zip(FIELDS, group["data"][frames].T))), events


def distance(d, mask):
    dx, dy = (d[k][mask] for k in ("x", "y"))
    return float(np.hypot(dx[-1] - dx[0], dy[-1] - dy[0]))


def score_cast(d, events, start, check):
    def edge(tag):
        matches = [float(t) for t, _, name in events if name == tag]
        if len(matches) != 1:
            raise ValueError(f"expected one {tag}, saw {len(matches)}")
        return matches[0]

    t = d["t"]
    begin, fire, end = map(edge, (start, "SpellFireLeftHand", "CastEnd"))
    if not (begin <= fire <= end and end - begin > .2 and end + .2 < t[-1]):
        raise ValueError("incomplete cast interval")
    if float(np.ptp(d["power"])) < 2:
        raise ValueError("no power consumption")
    inside = (t > begin + .04) & (t < end - .04)
    if inside.sum() < 6:
        raise ValueError("missing cast samples")
    casting = (d["extra2"].astype(int) & 1024) != 0
    check("cast through CastEnd", bool(casting[inside].all()), int((~casting[inside]).sum()))
    check("cast released", not casting[-1], float(t[-1]))
    travel = distance(d, inside)
    if start.startswith("GravDash"):
        dash = (d["extra"].astype(int) & 2) != 0
        check("native through CastEnd", bool(dash[inside].all()), int((~dash[inside]).sum()))
        settled = inside & (t > begin + .3)
        check("no matched clip during dash", settled.any() and (d["clip"][settled] < 0).all())
        check("dash released", not dash[t > end + .1].any())
        travel = distance(d, (t >= begin) & (t <= end))
        turn = float(np.ptp(np.unwrap(d["yaw"][inside])))
        check("no carried turn during dash", turn < .12, turn)
        minimum = {"GravDashStart_Short": 7, "GravDashStart_Medium": 13, "GravDashStart_Long": 19}[start]
        check(f"dash travel > {minimum} m", travel > minimum, travel)
    if start == "CastTargetStart":
        k = np.argmin(abs(t - fire))
        delta = d["yaw"][k] - d["camera"][k]
        error = float(abs(np.arctan2(np.sin(delta), np.cos(delta))))
        check("fire heading within 0.15 rad", error <= .15, error)
    return inside, travel


def score_impact(d, events, marker, check):
    t = d["t"]
    stage = d["stage"]
    launch = np.flatnonzero(stage == 2)
    if not len(launch) or not (stage[:launch[0]] == 1).any():
        raise ValueError("missing NPC power launch")
    # Wave and Supernova are instantaneous. HasMagicEffect can miss them entirely.
    start = t[launch[0]]
    effects = (t >= start) & (t < start + 2)
    hit = (stage[effects] == 3).any()
    damage = float(d["health"][launch[0]] - d["health"][effects].min())
    stagger = [ts for ts, _, tag in events if tag == "StaggerStart" and start - .05 <= ts < start + 2]
    if not hit and not stagger and damage < 1:
        raise ValueError("NPC cast without observed player impact")
    if marker == 2 and not hit:
        raise ValueError("missing Sunless Space effect")
    motion = (t > start + 15) & (d["my"] < -.8)
    if motion.sum() < 6:
        raise ValueError("missing recovery input")
    if marker == 4:
        slowed = (stage == 3) & (d["speed"] < 95)
        moving = slowed & (d["my"] > .8)
        if moving.sum() < 6:
            raise ValueError("missing Create Vacuum slow during movement")
        # A SpeedMult change alone cannot prove the controller used it.
        # Compare equal 900 ms inputs, excluding the initial acceleration.
        def settled_speed(mask):
            return float(np.median(d["measured"][mask & (t > t[mask][-1] - .15)]))

        recovered = settled_speed(motion)
        check("vacuum slows movement", d["speed"][-1] > 95 and
              np.allclose(d["scale"][moving], .8, atol=.02) and np.allclose(d["scale"][motion], 1, atol=.02)
              and d["active"][moving].any() and distance(d, moving) > .3
              and recovered > .5 and .7 < settled_speed(moving) / recovered < .9,
              float(d["speed"][moving].min()))
    if hit:
        check("magic effect expired", stage[-1] == 4)
    if marker == 3 and not stagger:
        raise ValueError("missing Gravity Wave stagger")
    if stagger:
        end = next((ts for ts, _, tag in events if tag == "StaggerEnd" and ts > stagger[0]), None)
        if end is None:
            raise ValueError("missing stagger exit")
        held = (t > stagger[0] + .25) & (t < end - .05)
        check("stagger yields to native animation", held.any() and not d["active"][held].any())
    travel = distance(d, motion)
    check("movement resumes after impact", travel > .5 and d["active"][motion].any()
          and d["air"][-1] == 0 and d["paralyzed"][-1] == 0, travel)


def score(recording, suite="Movement"):
    results = []
    cases = {i: (d, events) for i, d, events in load(recording)}
    starts = {2: "GravDashStart_Short", 3: "CastSelfStart", 4: "GravDashStart_Short",
              6: "CastSelfStart", 8: "CastSelfStart", 9: "CastSelfStart",
              **{i: "CastTargetStart" for i in range(10, 14)},
              14: "GravDashStart_Short", 15: "GravDashStart_Medium", 16: "GravDashStart_Long",
              18: "CastSelfStart", 19: "GravDashStart_Long", 20: "CastTargetStart"}
    distances = {}
    stacking = suite == "Stacking"
    if stacking:
        starts[2] = starts[4] = starts[10] = "GravDashStart_Medium"
        del starts[11]
    count = {"Casting": 16, "Movement": 21, "Impacts": 5, "Stacking": 11}[suite]
    for i in range(1, count + 1):
        def check(name, ok, value=None):
            results.append(dict(marker=i, name=name, outcome="passed" if ok else "failed", observed=value))

        try:
            if i not in cases:
                raise ValueError("missing marker")
            d, events = cases[i]
            t = d["t"]
            if len(t) < 20 or np.diff(t).max() > .25 or not all(np.isfinite(x).all() for x in d.values()):
                raise ValueError("invalid or discontinuous samples")
            if suite == "Impacts" and i > 1:
                score_impact(d, events, i, check)
                continue
            if suite == "Casting" and i > 1:
                start = [name for _, _, name in events if name in ("CastSelfStart", "CastTargetStart")]
                if len(start) != 1:
                    raise ValueError("missing or ambiguous cast request")
                inside, travel = score_cast(d, events, start[0], check)
                check("moving cast > 0.5 m", travel > .5 and d["active"][inside].any(), travel)
                continue
            if i in starts:
                inside, travel = score_cast(d, events, starts[i], check)
                if starts[i].startswith("GravDash"):
                    distances[i] = travel
                    control = {4: 2, 19: 16}.get(i)
                    if control in distances and distances[control] > 0:
                        ratio = distances[i] / distances[control]
                        check("phased travel within 15% of same tier", .85 <= ratio <= 1.15, ratio)
            if i in (1, 5, 7, 21) or (stacking and i == 11):
                moving = abs(d["my"]) > .8
                if moving.sum() < 6:
                    raise ValueError("no movement input")
                travel = distance(d, moving)
                check("matched movement > 0.5 m", travel > .5 and d["active"][moving].any(), travel)
                rate = float(d["dt"][moving].sum() / np.ptp(t[moving]))
                if stacking and i == 5:
                    check("slow movement after dash", .3 < rate < .85, rate)
                else:
                    check("normal movement clock", .85 < rate < 1.15, rate)
            if i in (4, 19, 20):
                scale = float(d["dt"][inside].sum() / np.ptp(t[inside]))
                check("slow simulation during power (0.3 to 0.85)", .3 < scale < .85, scale)
            if i == 20:
                fire = next(ts for ts, _, tag in events if tag == "SpellFireLeftHand")
                if d["mx"][np.argmin(abs(t - fire))] > -.8:
                    raise ValueError("missing strafe at fire")
                dx, dy = (float(np.ptp(d[k][inside])) for k in ("x", "y"))
                check("lateral travel stays on course", dx > .5 and dy < .15, dy)
            if i == 6:
                rooted = (d["speed"] <= 1.01) & (d["jump"] <= -99)
                attempt = rooted & (d["my"] > .8)
                if attempt.sum() < 6 or not (rooted & ((d["input"].astype(int) & 4) != 0)).any():
                    raise ValueError("missing root, movement or jump attempt")
                if stacking:
                    rate = float(d["dt"][attempt].sum() / np.ptp(t[attempt]))
                    check("Phased Time persists into Moon Form", .3 < rate < .85, rate)
                span = float(np.linalg.norm([np.ptp(d[k][rooted]) for k in "xyz"]))
                check("Moon Form drift < 0.05 m", span < .05, span)
                check("root released", d["speed"][-1] > 90 and d["jump"][-1] > -1)
            if stacking and i >= 8:
                if i == 8:
                    check("Earthbound takes effect", d["gravity"][0] < .3 and abs(d["gravity"][-1] - 1) < .02)
                if i == 9:
                    check("oxygen rises in Earth gravity", np.ptp(d["oxygen"]) > 50 and
                          np.allclose(d["gravity"][inside], 1, atol=.02))
                if i == 10:
                    if 9 not in cases or not len(cases[9][0]["oxygen"]):
                        raise ValueError("missing pre-atmosphere baseline")
                    check("Earthbound and Personal Atmosphere during dash",
                          np.allclose(d["gravity"][inside], 1, atol=.02) and
                          d["oxygen"][inside].min() > cases[9][0]["oxygen"][0] + 50)
                    check("low gravity returns after dash", abs(d["gravity"][-1] - .25) < .02)
                continue
            if i in range(8, 14) or i == 20:
                check("moving cast > 0.5 m", travel > .5 and d["active"][inside].any(), travel)
            if i == 8:
                check("Earthbound from low gravity", d["gravity"][0] < .3 and
                      np.allclose(d["gravity"][t > 1.6], 1, atol=.02))
                check("Earthbound jump and landing", np.ptp(d["z"]) > .25 and d["air"][-1] == 0)
            if i == 9:
                check("oxygen rises", np.ptp(d["oxygen"]) > 50, float(np.ptp(d["oxygen"])))
                check("return to low gravity", (d["gravity"] < .3).any())
            if i in (14, 19):
                edge = next(ts for ts, _, name in events if name == starts[i])
                before = (t > edge - .12) & (t < edge)
                check("airborne dash", (d["z"][before] > d["z"][0] + .25).any()
                      and (d["air"][before] > 0).any())
                check("air dash lands", d["air"][-1] == 0 and d["active"][-1])
            if i == 17:
                # The gravity change rebuilds the graph, which can duplicate
                # SpellFireLeftHand and retire the cast without CastEnd.
                on = [float(ts) for ts, _, tag in events if tag == "GravityOn"]
                off = [float(ts) for ts, _, tag in events if tag == "GravityOff"]
                if len(on) != 2 or len(off) != 1 or not (on[0] + 8 < off[0] < on[1] - 1):
                    raise ValueError("missing Earthbound onset, expiry or fixture gravity restoration")
                if not any(tag == "SpellFireLeftHand" and abs(ts - on[0]) < .25 for ts, _, tag in events):
                    raise ValueError("missing Earthbound fire event")
                zero = (t < on[0] - .3) | ((t > off[0] + .4) & (t < on[1] - .3))
                held = (t > on[0] + 2) & (t < off[0] - .4)
                check("zero G yields with zero reported gravity", (d["flags"][zero].astype(int) & 16).all()
                      and (d["gravity"][zero] <= .02).all() and not d["active"][zero].any())
                check("Earthbound releases cast after graph switch", not (d["extra2"][held].astype(int) & 1024).any())
                check("Earthbound resumes matched travel", np.allclose(d["gravity"][held], 1, atol=.02)
                      and d["active"][held].all() and distance(d, held) > .5)
                check("fixture gravity recovery", d["active"][-1] and abs(d["gravity"][-1] - 1) < .02)
        except ValueError as exc:
            results.append(dict(marker=i, name=str(exc), outcome="blocked"))
    return results


def describe(path):
    for i, d, events in load(path):
        t = d["t"]
        print(i, len(t), round(t[-1], 2), "sim", round(float(d["dt"].sum()), 2),
              "xy", round(float(np.hypot(np.ptp(d["x"]), np.ptp(d["y"]))), 2),
              "z", round(float(np.ptp(d["z"])), 2))
        print(" ".join(f"{k}={min(d[k]):.3g}..{max(d[k]):.3g}" for k in
                       "speed jump power oxygen stage paralyzed gravity active air extra extra2".split()))
        print(" ".join(f"{t:.2f}/{tag}" for t, _, tag in events if
                       any(s in tag.lower() for s in ("cast","fire","grav","spell","power","stagger","paral"))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("recording", type=Path)
    parser.add_argument("--suite", choices=("Movement", "Casting", "Stacking", "Impacts"), default="Movement")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.output:
        checks = score(args.recording, args.suite)
        args.output.write_text(json.dumps(checks, indent=2), encoding="utf8")
        for check in checks:
            if check["outcome"] != "passed":
                print(check)
        statuses = {c["outcome"] for c in checks}
        raise SystemExit(1 if "failed" in statuses else 2 if "blocked" in statuses else 0)
    else:
        describe(args.recording)
