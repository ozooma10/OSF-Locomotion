"""Compare Genesis clip markers and player observations to the engine's first hit frame."""

import argparse
from bisect import bisect_left
from collections import defaultdict
from hashlib import sha256
import json
import math
from pathlib import Path
import re
from statistics import median
import struct
import xml.etree.ElementTree as ET


# Order in MeleeAttacks.agx, not alphabetical order. The opener is a light.
MOVES = {
    "light1": "MeleeAttackPower_A", "light2": "MeleeAttack_B", "light3": "MeleeAttack_C",
    "light4": "MeleeAttack_A", "light5": "Flavor05", "standing": "Flavor06",
    "running": "FlavorLrg01", "sprint": "MeleeAttackSprint",
}
PLAYER = "00000014"


def clips(meshes):
    folder = meshes / "Actors/Human/Animations/Melee/OneHanded/Player"
    graphs = meshes / "AnimTextData/Tables/Graphs"
    inputs = [graphs / f"{name}.agx" for name in ("MeleeAttacks", "MeleeActions", "Player_Melee")]
    moves = {}
    for label, name in MOVES.items():
        path = folder / f"{name}.afx"
        inputs.extend([path, path.with_suffix(".af")])
        marks = {}
        for event in ET.parse(path).findall("./events/event"):
            frame = int(event.findtext("frame"))
            tag = event.findtext("name")
            if tag == "AssignVariable" and (event.findtext("payload") or "").startswith("bTailAttack="):
                marks.setdefault("tail", frame)
                marks.setdefault("code", int(event.findtext("payload").split("=")[1]))
            elif tag in ("WeaponSwing", "PreHitFrame", "HitFrame", "AttackEnd"):
                marks.setdefault(tag, frame)
        lead = {k: round((marks["HitFrame"] - marks[k]) * 1000 / 30, 1)
                for k in ("tail", "PreHitFrame", "WeaponSwing")}
        moves[label] = dict(clip=name, **marks, lead_ms=lead)
        print(f"{label:9} tail {marks['code']} at frame {marks['tail']}, hit {marks['HitFrame']:2}."
              f" Nominal lead {lead['tail']:5.1f} ms, PreHitFrame {lead['PreHitFrame']}, WeaponSwing {lead['WeaponSwing']}")
    if len({m["code"] for m in moves.values()}) != len(moves) or any(
            m["tail"] >= m["HitFrame"] or m["code"] == 0 for m in moves.values()):
        raise ValueError("Ambiguous Genesis move codes")
    return dict(moves=moves, fps=30, sha256={str(p.relative_to(meshes)): sha256(p.read_bytes()).hexdigest()
                                          for p in inputs})


def trials(folder):
    log = (folder / "FightProbe.log").read_text(errors="replace")
    markers = list(re.finditer(r"\[Limb\] trial (\S+) at=(\d+)", log))
    if not markers or len(markers) % 2:
        raise ValueError(f"Missing trial boundaries in {folder}")
    for start, stop in zip(markers[::2], markers[1::2]):
        a, b = int(start[2]), int(stop[2])
        if stop[1] != "end" or start[1] == "end" or b <= a:
            raise ValueError(f"Unpaired trial {start[1]}")
        body = log[start.end():stop.start()]
        presses = re.findall(r"\[Limb\] act actor=00000014 action=0 accepted=(\w+)", body)
        yield start[1], a, b, presses, body.count("[Limb] shot")


def blade_samples(folder):
    hits, poses = [], []
    with (folder / "BladeSweepProbe.csv").open() as samples:
        for line in samples:
            if not line.startswith(("S,", "P,")):
                continue
            fields = line.rstrip().split(",")
            if fields[3] != PLAYER:
                continue
            if fields[0] == "S":
                if fields[4] == "1":
                    hits.append(int(fields[1]))
            else:
                # BladeSweep.h joint 8 (right wrist) relative to joint 0 (hips), in metres.
                wrist = tuple(float(fields[i+24]) - float(fields[i]) for i in range(20, 23))
                poses.append((int(fields[1]), wrist))
    poses.sort()
    return sorted(hits), poses


def wrist_trigger(poses, start):
    """Wait for two consecutive samples above 10 cm. Timestamp the second sample."""
    i = bisect_left(poses, (start,))
    if not i or start - poses[i-1][0] > 50_000:
        raise ValueError(f"Missing wrist baseline at {start}")
    last, base = poses[i-1]
    above = False
    for j in range(i, len(poses)):
        time, wrist = poses[j]
        if time - last > 50_000:
            raise ValueError(f"Gap in wrist recording at {last}")
        if time > start + 200_000:
            return None
        moved = math.dist(wrist, base) > 0.10
        if moved and above and time > last:
            return time
        above, last = moved, time
    raise ValueError("Incomplete wrist recording")


def stats(us):
    if not us:
        return None
    return dict(min=round(min(us)/1000, 1), median=round(median(us)/1000, 1), max=round(max(us)/1000, 1))


def archive(folders):
    groups = defaultdict(list)
    for folder in folders:
        plan = json.loads((folder / "plan.json").read_text(encoding="utf-8-sig"))["trials"]
        hits, poses = blade_samples(folder)
        for name, start, end, presses, shots in trials(folder):
            trial = plan[name]
            kind = trial["attack"]
            if trial["view"] != "third" or kind not in ("press", "power"):
                continue
            if (kind == "press" and len(presses) != 1) or "isKnife" in trial:
                raise ValueError(f"Expected single Genesis trial in {folder}/{name}")
            frames = [t - start for t in hits if start <= t < end]
            gap = None
            try:
                trigger = wrist_trigger(poses, start)
            except ValueError as error:
                gap, trigger = str(error), None
            if shots != len(frames):
                raise ValueError(f"Shot and hit frame counts disagree for {folder}/{name}")
            groups[kind].append(dict(run=folder.name, trial=name, start_us=start, presses=presses, shots=shots,
                                     frames_us=frames, wrist_us=trigger-start if trigger else None,
                                     gap=gap, prior_motion=wrist_trigger(poses, start-250_000) is not None))

    summary = {}
    for kind, records in groups.items():
        positive = [r for r in records if r["frames_us"]]
        early = [r for r in positive if r["wrist_us"] is not None and r["wrist_us"] < r["frames_us"][0]]
        summary[kind] = dict(
            trials=len(records), accepted=sum(r["presses"] == ["true"] for r in records) if kind == "press" else None,
            with_hit=len(positive), multiple_frames=sum(len(r["frames_us"]) > 1 for r in positive),
            early=len(early), wrist_without_hit=sum(not r["frames_us"] and r["wrist_us"] is not None for r in records),
            detected_by_ms={ms: sum(r["wrist_us"] <= ms*1000 for r in early) for ms in (50, 100, 150)},
            missing_samples=sum(r["gap"] is not None for r in records),
            prior_motion=sum(r["prior_motion"] for r in records),
            first_hit_ms=stats([r["frames_us"][0] for r in positive]),
            wrist_ms=stats([r["wrist_us"] for r in early]),
            lead_ms=stats([r["frames_us"][0] - r["wrist_us"] for r in early]))
        print(kind, json.dumps(summary[kind], indent=2))
    if not summary:
        raise ValueError("No third-person Genesis trials")
    return dict(summary=summary, trials=groups)


HEADER = struct.Struct("<4i")
ROW = struct.Struct("<qIIiifi48s48s")


def recording(data, codes):
    if len(data) < HEADER.size:
        raise ValueError("Missing swing recording header")
    ready, count, dropped, version = HEADER.unpack_from(data)
    if (ready != 1 or not 0 < count <= 65536 or dropped or version != 1
            or len(data) != HEADER.size + count * ROW.size):
        raise ValueError("Invalid or incomplete swing recording")
    signals, samples = [], []
    previous = {}
    # Graph and pose callbacks can overlap. Sort by observation time, not publication order.
    for time, source, frame, tail, attack, floating, flag, raw_tag, payload in sorted(ROW.iter_unpack(data[HEADER.size:])):
        if source:
            origin = {1: "notify", 2: "sink"}[source]
            tag = raw_tag.partition(b"\0")[0].decode(errors="replace").casefold()
            arg = payload.partition(b"\0")[0].decode(errors="replace")
            signals.append((time, f"{origin}/{tag}", arg))
            match = re.fullmatch(r"btailattack=(\d+)", arg, re.I)
            if tag == "assignvariable" and match and int(match[1]) in codes:
                signals.append((time, f"{origin}/move", codes[int(match[1])]))
            continue
        values = {"tailInt": tail, "tailFloat": floating, "tailBool": flag, "attack": attack}
        samples.append((time, frame, values))
        for key, value in values.items():
            old = previous.get(key, -1)
            if old < 0 or value == old:
                continue
            if key in ("tailInt", "tailFloat") and value in codes:
                signals.append((time, key, codes[value]))
            elif key in ("tailBool", "attack") and old == 0 and value > 0:
                signals.append((time, key, value))
        previous = values
    return signals, samples


def match_frames(times, frames):
    """Each candidate can predict only the next hit frame, at most one second ahead."""
    leads = []
    for i, hit in enumerate(frames):
        j = bisect_left(times, hit) - 1
        if j >= 0 and (not i or times[j] > frames[i-1]) and hit - times[j] <= 1_000_000:
            leads.append(hit - times[j])
    return leads


def score(rows):
    result = {}
    for name in sorted({key for row in rows for key in row["signals"]}):
        matched, singles, misses, extras, controls = [], [], 0, 0, 0
        for row in rows:
            if name == "wrist" and row["kind"] in ("combo", "rapid"):
                continue  # One wrist baseline only covers a single attempt.
            times = [item[0] for item in row["signals"].get(name, [])]
            if row["kind"] in ("draw", "idle", "gun"):
                controls += len(times)
                continue
            frames = row["frames_us"]
            leads = match_frames(times, frames)
            matched.extend(leads)
            if row["kind"] in ("light", "power") and len(frames) == len(times) == len(leads) == 1:
                singles.append(times[0])
            misses += len(frames) - len(leads)
            extras += len(times) - len(leads)
        result[name] = dict(matched=len(matched), missed=misses, extra=extras,
                            controls=controls, lead_ms=stats(matched), single_onset_ms=stats(singles))
    return result


def rescore(folder):
    moves = json.loads((folder / "clips.json").read_text())["moves"]
    codes = {move["code"]: label for label, move in moves.items()}
    signals, samples = recording((folder / "swings.bin").read_bytes(), codes)
    hits, wrists = blade_samples(folder)
    rows, issues = [], []
    expected = {"draw", "idle", "gun"}
    for kind, count in (("light", 8), ("power", 4), ("combo", 3), ("rapid", 3)):
        expected.update(f"{kind}/{i+1}" for i in range(count))
    for name, start, end, presses, shots in trials(folder):
        if name not in expected:
            issues.append(f"Unexpected trial {name}")
        expected.discard(name)
        kind = name.split("/")[0]
        times = defaultdict(list)
        for t, key, value in signals:
            if start <= t < end:
                times[key].append([t-start, value])
        frames = [t-start for t in hits if start <= t < end]
        poses = [t for t, _, _ in samples if start <= t < end]
        boundaries = [start, *poses, end]
        max_gap = max(b-a for a, b in zip(boundaries, boundaries[1:]))
        if len(poses) < 2 or max_gap > 100_000:
            issues.append(f"{name} missing pose coverage")
        if kind in ("light", "power", "idle", "draw", "gun"):
            try:
                wrist = wrist_trigger(wrists, start)
                if wrist:
                    times["wrist"].append([wrist-start, None])
            except ValueError as error:
                issues.append(f"{name} {error}")
        if kind in ("draw", "idle", "gun"):
            if frames or (kind == "gun" and not shots):
                issues.append(f"{name} invalid negative control")
        elif shots != len(frames):
            issues.append(f"{name} shot and hit frame counts disagree")
        if len(presses) != {"light": 1, "combo": 5, "rapid": 3, "gun": 3}.get(kind, 0):
            issues.append(f"{name} missing press")
        rows.append(dict(name=name, kind=kind, start_us=start, presses=presses, shots=shots, frames_us=frames,
                         samples=len(poses), max_gap_ms=max_gap/1000,
                         signals=times))
    if expected:
        issues.append(f"Missing trials {sorted(expected)}")
    for kind in ("light", "power", "combo", "rapid"):
        if not any(row["kind"] == kind and len(row["frames_us"]) >= (2 if kind == "combo" else 1) for row in rows):
            issues.append(f"No observed {kind} sequence")
    totals = score(rows)
    for source in ("sink/", "notify/"):
        if not any(key.startswith(source) for key in totals):
            issues.append(f"Missing {source} events")
    return dict(issues=issues, signals=totals, trials=rows,
                readable={k: sum(values[k] >= 0 for _, _, values in samples)
                          for k in ("tailInt", "tailFloat", "tailBool", "attack")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--meshes", type=Path)
    source.add_argument("--archive", type=Path, nargs="+")
    source.add_argument("--run", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.meshes:
        result = clips(args.meshes)
    elif args.archive:
        result = archive(args.archive)
    else:
        result = rescore(args.run)
        for key, metrics in result["signals"].items():
            if metrics["matched"] or key.startswith("tail"):
                print(key, metrics)
        for issue in result["issues"]:
            print("Incomplete:", issue)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2), encoding="utf-8")
    return int(bool(result.get("issues")))


if __name__ == "__main__":
    raise SystemExit(main())
