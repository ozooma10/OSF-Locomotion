"""Rescore a ZLocomotionStepProbe capture. Exit 2 means missing coverage."""
from collections import defaultdict
from pathlib import Path
import json
import math
import statistics
import struct
import sys

HEADER = struct.Struct("<iiq")
ROW = struct.Struct("<iiq64s")
VALUES = struct.Struct("<16f")


def score(raw):
    _, count, hz = HEADER.unpack_from(raw)
    if not 0 < count < 65536 or hz <= 0 or len(raw) != HEADER.size + count * ROW.size:
        raise ValueError("Incomplete or full recording")
    poses, steps, tags = (defaultdict(list) for _ in range(3))
    for marker, kind, tick, data in ROW.iter_unpack(raw[HEADER.size:]):
        if kind == 3:
            tags[marker].append(data.split(b"\0", 1)[0].decode("ascii", errors="replace"))
            continue
        values = VALUES.unpack(data)
        if kind not in (1, 2) or not all(map(math.isfinite, values)):
            raise ValueError(f"Invalid event at {tick}")
        (steps if kind == 1 else poses)[marker].append(values)
    checks = {}

    def check(name, covered, passed, **metrics):
        result = "blocked" if not covered else "passed" if passed else "failed"
        checks[name] = dict(outcome=result, **metrics)

    def first(frame):
        return bool(int(frame[0]) & 1)

    def leased(frame):
        return bool(int(frame[3]) & 256)

    for marker in (2, 4, 5):
        frames = [f for f in poses[marker] if first(f) and not f[8]]
        tail = frames[-10:]
        active = sum(bool(f[4]) for f in tail)
        check(f"pose{marker}", len(tail) == 10, all(leased(f) == (marker != 5) for f in tail)
              and active == (0 if marker == 5 else 10), frames=len(frames), activeLast10=active)
    for marker in (2, 3):
        replay = [f for f in poses[marker] if first(f) and f[8] and f[7]]
        check(f"replay{marker}", replay, all(leased(f) == (marker == 2) and bool(f[4]) == (marker == 2)
              and bool(f[9]) == (marker == 3) for f in replay),
              frames=len(replay), stamped=sum(bool(f[4]) for f in replay))
    rest = [f for f in poses[3] if first(f) and f[8] and f[9] and not f[7]]
    if rest:
        check("naturalReplay", rest, all(not leased(f) and not f[4] for f in rest), frames=len(rest))

    distances = defaultdict(list)
    for marker in (11, 12, 13, 43, 42, 41, 52, 53, 51):
        frames = poses[marker]
        travel = [(s[12], s[12] / min(0.1, s[0])) for s in steps[marker] if s[8] == 1 and s[0] > 0]
        peak = max((v for _, v in travel), default=0)
        # Exclude the last full-speed step. Measure the remaining commanded XY,
        # including any native residual after the mover reaches zero.
        end = max((i for i, (_, v) in enumerate(travel) if v >= peak * 0.97), default=-1)
        tail = travel[end+1:]
        distance = sum(d for d, _ in tail)
        if len(frames) >= 10 and len(tail) >= 5 and peak > 2:
            distances[marker % 10].append(distance)
        speeds = [v for _, v in tail]
        check(f"stop{marker}", len(frames) >= 10 and len(tail) >= 5 and peak > 2,
              all(first(f) and f[10] for f in frames) and bool(speeds) and speeds[-1] < 0.08
              and all(b <= a + 0.01 for a, b in zip(speeds, speeds[1:])),
              peakMps=peak, stopM=distance, samples=len(travel), speedMps=speeds[:7])
    medians = [statistics.median(distances[i]) for i in (1, 2, 3) if len(distances[i]) == 3]
    check("braking", len(medians) == 3, len(medians) == 3 and medians[0] > medians[1] > medians[2],
          medianStopM=medians)

    for marker in (30, 31):
        frames = [f for f in poses[marker] if first(f) and not f[8]]
        casting = [f for f in frames if int(f[2]) & 1024]
        events = [t for t in tags[marker] if "cast" in t.lower()]
        check(f"cast{marker}", len(frames) >= 20 and events, casting and
              any(t.lower() == "castend" for t in events) and
              all(not (int(f[2]) & 1024) for f in frames[-10:]) and
              any(f[6] > 0.5 for f in frames) == (marker == 31),
              frames=len(frames), castFrames=len(casting), simSec=sum(f[5] for f in casting), events=events)

    direct = arbiter = 0
    for marker, velocity in ((1, 0), (20, 3), (21, -3), (22, 3), (24, -3), (23, 0),
                             (26, -3), (27, 3), (28, 0)):
        moves = [s for s in steps[marker] if s[0] > 0 and (s[2] or s[3] or s[7] or s[8])]
        errors = []
        bad = []
        driven = via_arbiter = 0
        for i, s in enumerate(moves):
            dt, requested, accepted, arb_in, arb_out, raw_z, arb_z, commit_in, commit_out, pre_z, final_z = s[:11]
            expected = min(dt, 0.1) * requested
            if arb_in == arb_out == 0:
                err = abs(final_z - pre_z - expected)
            else:
                err = max(abs(arb_z - raw_z - expected), abs(final_z - pre_z), abs(final_z - raw_z - expected))
            errors.append(err)
            pulsed = marker in (26, 27)
            if requested:
                driven += 1
                via_arbiter += int(arb_in == arb_out == 1)
            if ((requested != velocity and not (pulsed and requested == 0)) or
                    accepted != bool(requested) or arb_in != arb_out or arb_in > 1 or
                    commit_in != 1 or commit_out != 1 or err > 0.00001):
                bad.append(i)
        if velocity:
            direct += driven - via_arbiter
            arbiter += via_arbiter
        frames = poses[marker]
        covered = len(moves) >= 10 and frames and (marker not in (26, 27) or driven >= 5)
        check(f"vertical{marker}", covered, not bad and
              all(first(f) == (marker in (20, 21)) for f in frames),
              steps=len(moves), driven=driven, viaArbiter=via_arbiter, errors=len(bad), firstErrors=bad[:5],
              maxErrorM=max(errors, default=None))
    air = [f for f in poses[22] if int(f[0]) & 8]
    contact = [f for f in poses[24] if int(f[15]) == 5]
    check("landing", air and poses[23] and contact, poses[23] and not (int(poses[23][-1][0]) & 8),
          airFrames=len(air), landingFrames=len(contact))
    check("paths", direct >= 10 and arbiter >= 10, True, directSteps=direct, arbiterSteps=arbiter)
    outcomes = {c["outcome"] for c in checks.values()}
    return checks, 1 if "failed" in outcomes else 2 if "blocked" in outcomes else 0


if __name__ == "__main__":
    results, status = score(Path(sys.argv[1]).read_bytes())
    Path(sys.argv[2]).write_text(json.dumps(results, indent=2), encoding="utf-8")
    for name, result in results.items():
        print(name, result)
    sys.exit(status)
