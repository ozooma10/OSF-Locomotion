"""Prepare local poses and stream the actual Locomotion preview. No game process or MO2 writes."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "build/arena"
# A worktree under build/worktrees shares the packs and the sibling repositories of its main checkout.
MAIN = next((path for path in ROOT.parents if (path / ".git").is_dir()), ROOT.parent / "OSF Locomotion")
TOOLS = Path(os.environ.get("OSF_ANIMATION_TOOLS") or MAIN.parent / "OSF Animation Tools")
os.environ["OSF_LOCOMOTION"] = str(ROOT)
sys.path.insert(0, str(TOOLS / "recipes/locomotion"))

import locomotion
from bench import starfield
from osf_anim.core.math import q_rotate
from osf_anim.core.rig import Skeleton, parse_starfield_rig
from osf_anim.io import af
from osf_anim.io.ba2 import Ba2Archive
from osf_anim.paths import GAME_ANIMATIONS, GAME_HUMAN_RIG_IN_BA2, DEFAULT_STARFIELD_DATA
from osf_anim.review.game_body import pack_body
sys.path.insert(0, str(ROOT / "tools/workbench"))
from saber_timing import MOVES

PREVIEW = locomotion.BIN / "osf-locomotion-preview.exe"
MOVESET = "Star Wars Genesis - Lightsaber Moveset/Meshes"
GENESIS = (Path(r"C:\Star Wars Genesis\Game\mods") / MOVESET, Path(r"C:\Modding\Starfield\MO2\mods") / MOVESET,
           BUILD / "genesis/Meshes")
CLIPS = "Actors/Human/Animations/Melee/OneHanded/Player"
VANILLA = ("MeleeAttack_A", "MeleeAttack_B", "MeleeAttack_C", "MeleeAttackPower_B",
           "MeleeAttackPower_A", "MeleeAttackSprint")
INPUT = struct.Struct("<5fI")
FEEL = struct.Struct("<9f")
ARENA = struct.Struct("<ifIIffi")
DUMMY = struct.Struct("<4f")
DRAWN = 16 | 32
JUMP, LIGHT, POWER, MOVING, RECOIL = 8, 128, 256, 512, 1024
STEP = 1 / 120


def start(mode, close=False):
    """Finish the draw. Optionally approach the front dummy off-axis, then stop."""
    flags = DRAWN | mode
    idle = INPUT.pack(STEP, 0, 0, 0, 0, flags)
    approach = INPUT.pack(STEP, .23, math.sqrt(1 - .23**2), 0, 0, flags)
    return idle * 156 + (approach * 74 + idle * 110 if close else b"")


def base_pack():
    expected = json.loads((ROOT / "assets/animations.json").read_text())["packs/Locomotion.ozzpack"]
    paths = [repo / "assets/packs/Locomotion.ozzpack" for repo in (ROOT, MAIN)]
    packs = [path for path in paths if path.is_file()]
    for path in packs:
        if sha256(path.read_bytes()).hexdigest() == expected:
            return path
    if not packs:
        raise FileNotFoundError("Missing assets/packs/Locomotion.ozzpack in this and the main checkout")
    print(f"Not the approved base pack: {packs[0]}", flush=True)
    return packs[0]


def strike_data(motion, events, skeleton, heavy):
    """Use authored markers and travel. Estimate spacing from the forwardmost blade sample near contact."""
    marks = {}
    for event in ET.fromstring(events).findall("./events/event"):
        marks.setdefault(event.findtext("name"), int(event.findtext("frame")))
    end = motion.frames - 1
    hit = marks["HitFrame"]
    if not 1 < hit < end:
        raise ValueError(f"HitFrame {hit} outside clip of {motion.frames} frames")
    # Missing graph transitions are preview estimates, in 30 Hz clip frames.
    free = min(end, hit + (10 if heavy else 4))
    chain = min(end, max(free, marks.get("AttackStateNextAttack", hit + (13 if heavy else 6))))
    window = slice(max(hit - 3, 0), hit + 6)
    p, q = skeleton.world(motion.pos[window], motion.rot[window])
    weapon = skeleton.index["Weapon"]
    tip = p[:, weapon] + q_rotate(q[:, weapon], np.array([0., 0., .80]))
    x, y, _ = tip[tip[:, 1].argmax()]
    stop = float(np.clip(math.hypot(x, y) - .12, .86, 1.28))
    nose = float(np.clip(-math.degrees(math.atan2(x, y)), -30, 30))
    return dict(frames=motion.frames, hit=hit, next=chain, free=free, blend=.10 if heavy else .075,
                stop=stop, nose=nose, takeoff=max(1, hit // 3), stretch=.45 if heavy else 0.,
                travel=motion.root.tolist())


def export(path, joints, meshes):
    names = list(MOVES.values()) if meshes else VANILLA
    header = dict(joints=[*joints, "Weapon"], combo=len(names) - 3, strikes=[])
    poses = []
    with Ba2Archive(GAME_ANIMATIONS) as archive:
        rig = archive.read(GAME_HUMAN_RIG_IN_BA2)
        skeleton = Skeleton(parse_starfield_rig(rig))
        bones = [skeleton.index[joint] for joint in header["joints"]]
        for index, name in enumerate(names):
            clip = f"{CLIPS}/{name}.af"
            if meshes:
                data, events = (meshes / clip).read_bytes(), (meshes / (clip + "x")).read_bytes()
            else:
                data, events = archive.read("meshes/" + clip), archive.read("meshes/" + clip + "x")
            motion = af.decode_af_to_motion(data, rig, skeleton)
            header["strikes"].append(strike_data(motion, events, skeleton, index >= header["combo"]))
            poses.append(np.concatenate((motion.pos[:, bones], motion.rot[:, bones]), axis=2).astype("<f4"))
    description = json.dumps(header, allow_nan=False).encode()
    pending = path.with_suffix(".tmp")
    with pending.open("wb") as output:
        output.write(struct.pack("<I", len(description)) + description)
        for clip in poses:
            clip.tofile(output)
    pending.replace(path)


class Assets:
    def __init__(self, meshes=None, slashes=None):
        BUILD.mkdir(parents=True, exist_ok=True)
        self.command = [PREVIEW, "--pack", base_pack()]
        base = subprocess.run(self.command, input=b"", stdout=subprocess.PIPE, check=True)
        self.joints = [joint["name"] for joint in json.loads(base.stdout)["joints"]]
        starfield.CACHE = BUILD
        weapon = starfield.poses("melee", "male", self.joints)
        if slashes:
            self.source = slashes.name
        else:
            if meshes is None:
                meshes = next((path for path in GENESIS if path.is_dir()), None)
            self.source = "Genesis" if meshes else "Starfield fallback"
            slashes = BUILD / ("genesis.slashes" if meshes else "starfield.slashes")
            export(slashes, self.joints, meshes)
        self.command += ["--saber", slashes, "--weapon", weapon]
        print(f"Saber arena using {self.source} ({slashes})", flush=True)

    def body(self):
        key = sha256(str(self.joints).encode()).hexdigest()[:12]
        path = BUILD / f"flight-{key}.body"
        if not path.exists():
            data = pack_body(DEFAULT_STARFIELD_DATA, "male", "Flight suit", self.joints)
            partial = path.with_suffix(".tmp")
            partial.write_bytes(data)
            partial.replace(path)
        return path


class Player:
    def __init__(self, assets):
        self.process = subprocess.Popen(assets.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            self.about = json.loads(self.process.stdout.readline())
            self.about["source"] = assets.source
            self.modes = self.about["modes"]
            self.tail = 64 + 28 * len(self.about["joints"])
            self.size = self.tail + ARENA.size + DUMMY.size * self.about["dummies"]
        except Exception:
            self.close()
            raise

    def step(self, inputs, reset=False):
        count = len(inputs) // INPUT.size
        self.process.stdin.write((b"R" if reset else b"") + struct.pack("<cI", b"S", count) + inputs)
        self.process.stdin.flush()
        frames = self.process.stdout.read(self.size * count)
        if len(frames) != self.size * count:
            raise RuntimeError("Preview stopped during a swing. See the arena console.")
        return frames

    def tune(self, feel):
        """How the plugin's own assist steers from the next cut on. See PreviewPlayer::GameFeel."""
        self.process.stdin.write(b"F" + FEEL.pack(*feel))

    def close(self):
        self.process.stdin.close()
        self.process.stdout.close()
        try:
            self.process.wait(2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
