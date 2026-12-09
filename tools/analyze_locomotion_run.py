#!/usr/bin/env python3
"""Automated analyzer for OSF Locomotion Phase 3 telemetry CSVs (markers 1..7)."""

import csv
import math
import sys
from collections import defaultdict
from pathlib import Path


def wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def wrap_2pi(rad: float) -> float:
    r = math.fmod(rad, 2.0 * math.pi)
    return r + 2.0 * math.pi if r < 0.0 else r


def deg(rad: float) -> float:
    return math.degrees(rad)


def ang_diff_deg(a: float, b: float) -> float:
    return deg(wrap_pi(a - b))


# Secondary-motion columns (pelvis spring, toes, breathing/posture, corridor tuck, micro-steps).
# Optional: captures from builds before these columns existed simply skip the summary.
SECONDARY_COLS = (
    "gravity_g", "land_impact_mps", "pel_dyn_mm", "toe_l_deg", "toe_r_deg",
    "exertion", "breath_deg", "posture_pitch_deg", "slope_roll_deg", "clav_lift_deg",
    "tuck_l", "tuck_r", "tuck_prox_l", "tuck_prox_r", "tuck_yaw_deg", "tuck_roll_deg", "mm_micro",
)


def load_rows(path: Path) -> list[dict]:
    rows = []
    with path.open("r", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            secondary = {c: float(r[c]) for c in SECONDARY_COLS if r.get(c) not in (None, "")}
            rows.append(secondary | {
                "frame": int(r["frame"]),
                "time_s": float(r["time_s"]),
                "dt": float(r["dt"]),
                "marker": int(r["marker"]),
                "move_x": float(r["move_x"]),
                "move_y": float(r["move_y"]),
                "cam_state": int(r["cam_state"]),
                "cam_yaw": float(r["cam_yaw"]),
                "weapon_state": int(r["weapon_state"]),
                "heading": float(r["heading"]),
                "cap_x": float(r["cap_x"]),
                "cap_y": float(r["cap_y"]),
                "vel_x": float(r["vel_x"]),
                "vel_y": float(r["vel_y"]),
                "speed_xy": float(r["speed_xy"]),
                "gv_dir": float(r["gv_dir"]),
                "mm_active": int(r["mm_active"]),
                "mm_clip": r["mm_clip"],
            })
    return rows


def unwrapped_span_deg(angles: list[float]) -> float:
    if len(angles) < 2:
        return 0.0
    total = 0.0
    for a, b in zip(angles, angles[1:]):
        total += wrap_pi(b - a)
    return deg(total)


def max_deviation_deg(angles: list[float], ref: float) -> float:
    return max((abs(ang_diff_deg(a, ref)) for a in angles), default=0.0)


def rising_edges(values: list[float], threshold: float) -> int:
    return sum(1 for a, b in zip(values, values[1:]) if a <= threshold < b)


def sign_flips(values: list[float], deadband: float) -> int:
    """Counts sign changes ignoring samples inside +/-deadband (spring bounce / flicker indicator)."""
    signs = [1 if v > 0.0 else -1 for v in values if abs(v) >= deadband]
    return sum(1 for a, b in zip(signs, signs[1:]) if a != b)


def print_secondary_summary(by_marker: dict[int, list[dict]]) -> bool:
    """Informational per-marker stats for the secondary-motion layers. Never affects PASS/FAIL."""
    if not any(all(c in r for c in SECONDARY_COLS) for seg in by_marker.values() for r in seg[:1]):
        print("Secondary motion: columns not present in this capture (older build) - skipped")
        return False

    print("Secondary motion (informational, per marker):")
    for marker in sorted(by_marker.keys()):
        seg = [r for r in by_marker[marker] if all(c in r for c in SECONDARY_COLS)]
        if len(seg) < 2:
            continue
        dur = seg[-1]["time_s"] - seg[0]["time_s"]
        active_pct = 100.0 * sum(1 for r in seg if r["mm_active"]) / len(seg)
        grav = sorted(r["gravity_g"] for r in seg)[len(seg) // 2]
        print(f"  marker {marker}: frames={len(seg)} dur={dur:.1f}s mm_active={active_pct:.0f}% gravity={grav:.2f}G")

        pel = [r["pel_dyn_mm"] for r in seg]
        impacts = [r["land_impact_mps"] for r in seg]
        print(f"    pelvis spring : deepest dip={min(pel):+.1f} mm, peak rebound={max(pel):+.1f} mm, "
              f"sign flips(>1mm)={sign_flips(pel, 1.0)} | landings={rising_edges(impacts, 0.0)} "
              f"peak impact={max(impacts):.2f} m/s")

        toe_l = [r["toe_l_deg"] for r in seg]
        toe_r = [r["toe_r_deg"] for r in seg]
        print(f"    toe bend      : L {min(toe_l):+.1f}..{max(toe_l):+.1f} deg, R {min(toe_r):+.1f}..{max(toe_r):+.1f} deg")

        ex = [r["exertion"] for r in seg]
        breath = [r["breath_deg"] for r in seg]
        breath_mean = sum(breath) / len(breath)
        inhale_times = [b["time_s"] for a, b in zip(seg, seg[1:])
                        if a["breath_deg"] <= breath_mean < b["breath_deg"]]
        rate = (60.0 * (len(inhale_times) - 1) / (inhale_times[-1] - inhale_times[0])
                if len(inhale_times) >= 2 and inhale_times[-1] > inhale_times[0] else 0.0)
        print(f"    breathing     : exertion start={ex[0]:.2f} peak={max(ex):.2f} end={ex[-1]:.2f} | "
              f"chest swing={max(breath) - min(breath):.2f} deg, ~{rate:.0f} breaths/min")

        pitch = [r["posture_pitch_deg"] for r in seg]
        roll = [r["slope_roll_deg"] for r in seg]
        clav = [r["clav_lift_deg"] for r in seg]
        print(f"    posture       : pitch {min(pitch):+.2f}..{max(pitch):+.2f} deg, slope roll {min(roll):+.2f}..{max(roll):+.2f} deg, "
              f"clavicle {min(clav):+.2f}..{max(clav):+.2f} deg")

        for side, key, prox in (("L", "tuck_l", "tuck_prox_l"), ("R", "tuck_r", "tuck_prox_r")):
            tuck = [r[key] for r in seg]
            tucked_pct = 100.0 * sum(1 for t in tuck if t > 0.05) / len(tuck)
            max_rate = max((abs(b[key] - a[key]) / max(b["dt"], 1e-4) for a, b in zip(seg, seg[1:])), default=0.0)
            print(f"    corridor tuck {side}: peak={max(tuck):.2f} tucked={tucked_pct:.0f}% of frames, "
                  f"engages={rising_edges(tuck, 0.05)}, fastest change={max_rate:.1f}/s, "
                  f"peak wall proximity={max(r[prox] for r in seg):.2f}")
        yaw = [r["tuck_yaw_deg"] for r in seg]
        troll = [r["tuck_roll_deg"] for r in seg]
        print(f"    corridor torso: yaw {min(yaw):+.2f}..{max(yaw):+.2f} deg (flips={sign_flips(yaw, 0.5)}), "
              f"roll {min(troll):+.2f}..{max(troll):+.2f} deg")

        micro = [r["mm_micro"] for r in seg]
        print(f"    micro-steps   : activations={rising_edges(micro, 0.5)} frames={sum(1 for m in micro if m > 0.5)}")
    print()
    return True


def main() -> int:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    secondary_only = "--secondary-only" in sys.argv[1:]
    if not args:
        print("Usage: analyze_locomotion_run.py [--secondary-only] <locomotion_*.csv>", file=sys.stderr)
        return 2

    csv_path = Path(args[0])
    rows = load_rows(csv_path)
    if not rows:
        print(f"FAIL: empty CSV {csv_path}")
        return 1

    by_marker: dict[int, list[dict]] = defaultdict(list)
    for r in rows:
        by_marker[r["marker"]].append(r)

    cam_states = sorted({r["cam_state"] for r in rows})
    print(f"CSV: {csv_path.name} | frames={len(rows)} | dur={rows[-1]['time_s'] - rows[0]['time_s']:.2f}s | cam_states={cam_states} | markers={sorted(by_marker.keys())}")

    has_secondary = print_secondary_summary(by_marker)
    if secondary_only:
        return 0 if has_secondary else 1

    failures = []

    def check(cond: bool, label: str, detail: str) -> None:
        tag = "PASS" if cond else "FAIL"
        print(f"  [{tag}] {label}: {detail}")
        if not cond:
            failures.append(f"{label}: {detail}")

    # M1: Standing mouse orbit
    m1 = by_marker.get(1, [])
    if m1:
        cam_orbit = unwrapped_span_deg([r["cam_yaw"] for r in m1])
        head_dev = max_deviation_deg([r["heading"] for r in m1], m1[0]["heading"])
        tp_pct = 100.0 * sum(1 for r in m1 if r["cam_state"] == 20) / len(m1)
        check(tp_pct > 90.0, "M1 3rd-person active", f"{tp_pct:.0f}% frames in cam_state=20")
        check(abs(cam_orbit) > 30.0, "M1 camera orbits freely", f"cam_orbit={cam_orbit:+.1f} deg (start={deg(m1[0]['cam_yaw']):.1f}, end={deg(m1[-1]['cam_yaw']):.1f})")
        check(head_dev < 3.0, "M1 standing player stays planted", f"max |dHead|={head_dev:.2f} deg (start={deg(m1[0]['heading']):.1f}, end={deg(m1[-1]['heading']):.1f})")
    else:
        failures.append("M1 missing")

    # M2..M5: W, D, S, A camera-relative directional jogs
    dirs = [
        (2, "W (cam+0)",   0.0),
        (3, "D (cam+90)",  math.pi / 2.0),
        (4, "S (cam+180)", math.pi),
        (5, "A (cam-90)", -math.pi / 2.0),
    ]
    for m_id, name, offset_rad in dirs:
        seg = by_marker.get(m_id, [])
        if not seg:
            failures.append(f"M{m_id} missing")
            continue
        moving = [r for r in seg if abs(r["move_x"]) > 0.1 or abs(r["move_y"]) > 0.1]
        if len(moving) < 5:
            check(False, f"M{m_id} {name} input seen", f"only {len(moving)} moving frames")
            continue
        cam_drift = max_deviation_deg([r["cam_yaw"] for r in moving], moving[0]["cam_yaw"])
        tail = moving[len(moving) // 2:]
        peak_spd = max(r["speed_xy"] for r in moving)
        # Compare final heading to camera + offset (check both +atan2 and -atan2 signs in diagnostic)
        target_plus = wrap_2pi(tail[-1]["cam_yaw"] + offset_rad)
        err_plus = ang_diff_deg(tail[-1]["heading"], target_plus)
        med_vdir = sorted(abs(deg(r["gv_dir"])) for r in tail)[len(tail) // 2]
        clips = sorted({r["mm_clip"] for r in tail if r["mm_clip"]})
        check(cam_drift < 5.0, f"M{m_id} {name} camera steady", f"max cam drift={cam_drift:.2f} deg")
        check(peak_spd > 1.2, f"M{m_id} {name} moves", f"peak_spd={peak_spd:.2f} m/s, clips={clips[:3]}")
        check(abs(err_plus) < 25.0, f"M{m_id} {name} heading aligns",
              f"cam={deg(tail[-1]['cam_yaw']):.1f} target={deg(target_plus):.1f} head={deg(tail[-1]['heading']):.1f} err={err_plus:+.1f} deg (med |gv_dir|={med_vdir:.1f} deg)")
        # Verify actual capsule displacement & tail world velocity direction match target!
        dx = moving[-1]["cap_x"] - moving[0]["cap_x"]
        dy = moving[-1]["cap_y"] - moving[0]["cap_y"]
        dist = math.hypot(dx, dy)
        move_dir = wrap_2pi(math.atan2(dx, dy)) if dist > 0.1 else 0.0
        move_err = ang_diff_deg(move_dir, target_plus)
        tail_fast = [r for r in tail if r["speed_xy"] > 0.5]
        if tail_fast:
            vw_last = wrap_2pi(math.atan2(tail_fast[-1]["vel_x"], tail_fast[-1]["vel_y"]))
            vw_err = ang_diff_deg(vw_last, target_plus)
        else:
            vw_last, vw_err = 0.0, 180.0
        check(dist > 0.5 and abs(move_err) < 35.0 and abs(vw_err) < 25.0,
              f"M{m_id} {name} capsule moves along target",
              f"dist={dist:.2f}m move_dir={deg(move_dir):.1f} (err={move_err:+.1f}) tail_vw={deg(vw_last):.1f} (err={vw_err:+.1f} deg)")

    # M6: Mid-jog W -> S 180-degree reversal
    m6 = by_marker.get(6, [])
    if m6:
        w_frames = [r for r in m6 if r["move_y"] > 0.5]
        s_frames = [r for r in m6 if r["move_y"] < -0.5]
        cam_drift = max_deviation_deg([r["cam_yaw"] for r in m6], m6[0]["cam_yaw"])
        check(cam_drift < 5.0, "M6 W->S reversal camera steady", f"max cam drift={cam_drift:.2f} deg")
        if w_frames and s_frames:
            w_head = w_frames[-1]["heading"]
            s_head = s_frames[-1]["heading"]
            turn_deg = abs(ang_diff_deg(s_head, w_head))
            target_s = wrap_2pi(s_frames[-1]["cam_yaw"] + math.pi)
            err_s = ang_diff_deg(s_head, target_s)
            check(turn_deg > 140.0 and abs(err_s) < 30.0, "M6 W->S 180-deg pivot",
                  f"w_head={deg(w_head):.1f} -> s_head={deg(s_head):.1f} (turn={turn_deg:.1f} deg, err vs cam+180={err_s:+.1f} deg)")
            s_tail = [r for r in s_frames[len(s_frames) // 2:] if r["speed_xy"] > 0.3]
            if s_tail:
                s_vw = wrap_2pi(math.atan2(s_tail[-1]["vel_x"], s_tail[-1]["vel_y"]))
                s_vw_err = ang_diff_deg(s_vw, target_s)
                check(abs(s_vw_err) < 30.0, "M6 S tail moves along cam+180",
                      f"s_vw={deg(s_vw):.1f} target={deg(target_s):.1f} err={s_vw_err:+.1f} deg (spd={s_tail[-1]['speed_xy']:.2f})")
            else:
                check(False, "M6 S tail moves along cam+180", "no moving frames in S tail")
            # Measure lateral drift across the W->S transition (should stay tight, no wide U-turn swing).
            cam0 = w_frames[-1]["cam_yaw"]
            rx, ry = math.sin(cam0 + math.pi / 2.0), math.cos(cam0 + math.pi / 2.0)
            px0, py0 = w_frames[-1]["cap_x"], w_frames[-1]["cap_y"]
            lat_swing = max(abs((r["cap_x"] - px0) * rx + (r["cap_y"] - py0) * ry) for r in s_frames)
            check(lat_swing < 0.55, "M6 W->S tight pivot (no wide lateral swing)",
                  f"max lateral excursion during S={lat_swing:.2f} m (limit < 0.55 m)")
        else:
            check(False, "M6 W->S inputs captured", f"w_frames={len(w_frames)} s_frames={len(s_frames)}")
    else:
        failures.append("M6 missing")

    # M7: Draw -> orbit -> sheath -> orbit
    m7 = by_marker.get(7, [])
    if m7:
        ws_vals = sorted({r["weapon_state"] for r in m7})
        drawn = [r for r in m7 if r["weapon_state"] != 0]
        holstered_after = []
        seen_drawn = False
        for r in m7:
            if r["weapon_state"] != 0:
                seen_drawn = True
            elif seen_drawn:
                holstered_after.append(r)
        check(len(drawn) > 5 and len(holstered_after) > 5, "M7 draw & sheath transitions",
              f"weapon_states={ws_vals}, drawn_frames={len(drawn)}, post_sheath_frames={len(holstered_after)}")
        if holstered_after:
            post_cam_orbit = unwrapped_span_deg([r["cam_yaw"] for r in holstered_after])
            post_head_dev = max_deviation_deg([r["heading"] for r in holstered_after], holstered_after[0]["heading"])
            check(abs(post_cam_orbit) > 15.0 and post_head_dev < 3.0, "M7 post-sheath 360 restored",
                  f"cam_orbit={post_cam_orbit:+.1f} deg, max |dHead|={post_head_dev:.2f} deg")
    else:
        failures.append("M7 missing")

    print()
    if failures:
        print(f"OVERALL: FAIL ({len(failures)} check(s) failed)")
        return 1
    print("OVERALL: PASS (all Phase 3 telemetry checks passed)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
