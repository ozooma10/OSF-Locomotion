"""Embed the local arm rotations for each phase of a wall reach."""
import json
from pathlib import Path
import sys


def generate(poses):
    tracks = ["clavicle", "biceps", "forearm", "wrist", "biceps_twist", "biceps_twist1",
              "wrist_twist", "wrist_twist1", "wrist_twist2"]
    tracks.extend(finger + suffix for finger in ("index", "middle", "ring", "pinky", "thumb")
                  for suffix in ("", "1", "2"))
    names = [f"{side}_{bone}" for side in ("l", "r") for bone in tracks]
    lines = ["// Generated from wall_reach.json. Rotations are local XYZW, scaled by 32767.",
             "inline constexpr const char* kNames[] = {" + ", ".join(map(json.dumps, names)) + "};",
             "inline constexpr short kKeys[4][9][48][4] = {"]
    for take in ("Run_L", "Run_R", "Sprint_L", "Sprint_R"):
        data = poses[take]
        if set(data) != set(names) or any(len(track) != 9 for track in data.values()):
            raise ValueError(f"{take} requires nine samples for all 48 joints")
        lines.append("{")
        for frame in range(9):
            keys = []
            for name in names:
                q = data[name][frame]
                if (len(q) != 4 or any(type(v) is not int or abs(v) > 32767 for v in q)
                        or abs(sum(v * v for v in q) ** 0.5 - 32767) > 2):
                    raise ValueError(f"Invalid {take} rotation for {name} at frame {frame}")
                keys.append("{" + ",".join(map(str, q)) + "}")
            lines.append("{" + ",".join(keys) + "},")
        lines.append("},")
    return "\n".join(lines) + "\n};\n"


if __name__ == "__main__":
    source = Path(__file__).resolve().parents[2] / "assets/gasp_holstered/wall_reach.json"
    data = generate(json.loads(source.read_text(encoding="utf-8"))).encode("ascii")
    output = Path(sys.argv[1])
    if not output.exists() or output.read_bytes() != data:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(data)
