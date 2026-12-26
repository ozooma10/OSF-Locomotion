"""Replay the standard and the low-gravity gait side by side with the plugin's own movement and clip selection.

Build the pack first with tools/retarget_gasp/build_low_gravity_pack.py. The replay cannot set the gravity, so this
compiles a copy of the pack that plays unconditionally.
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "tools/retarget_gasp")]
from detect_pose_snaps import STAGE_FINAL_WORLD, read_bone_trace
import toolkit  # noqa: F401
from osf_anim.review.schematic_viewer import write_schematic_pair

HZ = 60
BIN = ROOT / "build/windows/x64/releasedbg"
# The joints pose_view.js draws, in its order.
JOINTS = [1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 17, 18, 19, 21, 22, 23]
WALK, JOG = 1.7, 5.0  # native speeds that ask for each gait

# Seconds, native speed and camera turn in degrees per second. A speed of 0 lets go of the stick.
SCENES = {
    "walk": ("Walk", [(0.5, 0, 0), (7.0, WALK, 0), (2.0, 0, 0)]),
    "jog": ("Jog", [(0.5, 0, 0), (7.0, JOG, 0), (2.0, 0, 0)]),
    "walkCurve": ("Walk in curves", [(0.5, 0, 0), (3.0, WALK, 0), (2.5, WALK, 60), (2.5, WALK, -60), (2.0, WALK, 0)]),
    "jogCurve": ("Jog in curves", [(0.5, 0, 0), (3.0, JOG, 0), (2.0, JOG, 90), (2.0, JOG, -90), (2.0, JOG, 0)]),
    "pace": ("Walk to jog and back", [(0.5, 0, 0), (4.0, WALK, 0), (4.0, JOG, 0), (4.0, WALK, 0), (2.0, 0, 0)]),
}


def write_input(path, parts):
    fields = ["frame", "time", "dt", "sprint", "mx", "my"] + [f"x{i}" for i in range(6, 23)] + ["native_speed"]
    fields[13], fields[16], fields[17], fields[22] = "cam_yaw", "cap_x", "cap_y", "heading"
    camera, frame = 0.0, 0
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        for seconds, speed, rate in parts:
            for _ in range(round(seconds * HZ)):
                camera -= np.radians(rate) / HZ  # the game's yaw grows clockwise
                row = [frame, frame / HZ, 1 / HZ, 0, 0, int(speed > 0), *[0] * 17, speed or JOG]
                row[13] = camera % (2 * np.pi)
                writer.writerow(row)
                frame += 1


def replay(folder, name, bank, addon=None):
    """Clip names, capsule path and world joints of one replay."""
    command = [BIN / "osf-locomotion-matching-test.exe", "--replay", folder / "input.csv", "--pack", bank,
               "--pose-csv", folder / f"{name}.csv", "--bones", folder / f"{name}.bin"]
    if addon:
        command += ["--addon", addon]
    subprocess.run(command, check=True, cwd=ROOT, stdout=subprocess.DEVNULL)
    with (folder / f"{name}.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    trace = read_bone_trace(folder / f"{name}.bin")
    points = np.array([[joint[0] for joint in frame.stages[STAGE_FINAL_WORLD]] for frame in trace.frames])
    return rows, np.array([frame.actor_root_pos for frame in trace.frames]), points


def unconditional(pack_folder, sex, out):
    """The clips of one sex without their conditions."""
    manifest = json.loads((pack_folder / "low_gravity.json").read_text(encoding="utf-8"))
    loops = next(entry["overrides"] for entry in manifest["sets"] if entry["when"].get("sex", "male") == sex)
    path, pack = out / "always.json", out / "always.ozzpack"
    path.write_text(json.dumps({"id": "low_gravity_preview", "default": loops}), encoding="utf-8")
    subprocess.run([BIN / "osf-locomotion-pack.exe", "--addon", path, pack_folder / "low_gravity.mmdb", pack],
                   check=True, stdout=subprocess.DEVNULL)
    return pack


def lane(rows, root, points):
    def label(clip):
        return next((word for word in ("Idle", "Start", "Stop", "Transition", "Arc", "Turn", "Loop") if word in clip), "")
    root, joints = np.rint(root * 1000).astype(int), np.rint(points[:, JOINTS] * 1000).astype(int)
    return [[int(at[1]), label(row["clip"]), int(at[0]), *pose.ravel().tolist()]
            for row, at, pose in zip(rows, root, joints)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="fresh output folder")
    parser.add_argument("--pack", type=Path, default=ROOT / "build/low_gravity_pack", help="output of the pack builder")
    parser.add_argument("--bank", type=Path, required=True, help="standard Locomotion.ozzpack")
    parser.add_argument("--sex", choices=("male", "female"), default="male")
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    out, bank = args.out.resolve(), args.bank.resolve()
    addon = unconditional(args.pack.resolve(), args.sex, out)
    data = {}
    for name, (label, parts) in SCENES.items():
        folder = out / name
        folder.mkdir()
        write_input(folder / "input.csv", parts)
        data[name] = dict(label=label, rows=[lane(*replay(folder, "earth", bank)), lane(*replay(folder, "luna", bank, addon))])
    print(write_schematic_pair(
        out, Path(__file__).with_name("preview.html"), data, brand="OSF Locomotion", title="Lunar walk and jog",
        leg_note="Orange marks the left leg", caption="The plugin's own movement and clip selection on flat ground"))


if __name__ == "__main__":
    main()
