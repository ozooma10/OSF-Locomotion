"""Inpaint the braking step of the two standard GASP sprint stops with MotionBricks SOMA."""
import argparse
from dataclasses import replace
from hashlib import file_digest
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import warp as wp
from motionbricks.io.usd import load_skeleton_from_usd
from motionbricks.io.utils import SOMA_SKELETON_PRIM_PATH, get_asset_file
from motionbricks.model.config import MotionBricksInferenceConfig
from motionbricks.model.soma.contract import SOMA_N1_FP32_ONNX_PATH
from motionbricks.model.soma.engine import MotionBricksSOMAEngine

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/retarget_gasp"))
import toolkit  # noqa: F401
from base_slots import HOLSTERED
from osf_anim.core import (
    compute_fk, load_starfield_rig, q_conj_s as q_conj, q_from_vectors, q_mul_s as q_mul, q_nlerp, q_rot,
    rebuild_clip, solve_two_bone_leg_ik,
)
from osf_anim.io import load_gasp_clip, load_uefn_skeleton, write_glb, write_mmdb
from osf_anim.paths import DEFAULT_RIG, DEFAULT_VAULT
from osf_anim.retarget import retarget_clip

BANK = ROOT / "assets/gasp_holstered"
MB = ROOT / "build/motionbricks"
STOPS = [spec for spec in HOLSTERED if spec.slot.startswith("sprint.stop.forward.")]
# SOMA (+X left, +Y up, +Z forward) to Starfield (+X right, +Y forward, +Z up).
BASIS = (0., 2 ** -0.5, 2 ** -0.5, 0.)
LINKS = {"Hips": "C_Hips", "Spine1": "C_Spine", "Spine2": "C_Spine2",
         "Chest": "C_Chest", "Neck1": "C_Neck", "Neck2": "C_Neck1", "Head": "C_Head"}
AXES = {"Leg": "Shin", "Shin": "Foot", "Arm": "ForeArm", "ForeArm": "Hand"}
for side in ("Left", "Right"):
    for name, sf in zip(("Leg", "Shin", "Foot", "ToeBase", "Shoulder", "Arm", "ForeArm", "Hand"),
                        ("Thigh", "Calf", "Foot", "Toe", "Clavicle", "Biceps", "Forearm", "Wrist")):
        LINKS[side + name] = side[0] + "_" + sf


def world(parents, pose):
    return compute_fk(parents, pose[:, :3].tolist(), pose[:, 3:].tolist())


def smooth(t):
    t = np.clip(t, 0., 1.)
    return t * t * (3. - 2. * t)


class Retarget:
    """Map world rotations in the bind frames, compensating A/T pose and hip socket height."""
    def __init__(self, rig, skeleton):
        self.rig = rig
        self.sf = rig.name_to_idx
        self.parents = [b.parent for b in rig.bones]
        self.soma = {n: skeleton.joint_index(n) for n in LINKS}
        if min(self.soma.values()) < 0 or self.soma["Hips"] != 0:
            raise ValueError("Unexpected SOMA skeleton")
        self.mp = skeleton.parent_indices.numpy().tolist()
        self.rest = skeleton.reference_local_transforms.numpy().astype(float)
        positions, rotations = world(self.mp, self.rest)
        rest = np.array([q_rot(BASIS, p) for p in positions])
        sf = np.array(rig.world_bind_pos)
        self.mapping = {}
        for name, bone in LINKS.items():
            m, b = self.soma[name], self.sf[bone]
            align = (0., 0., 0., 1.)
            for limb, end in AXES.items():
                if name in ("Left" + limb, "Right" + limb):
                    child = name.removesuffix(limb) + end
                    align = q_from_vectors(rest[self.soma[child]] - rest[m],
                                           sf[self.sf[LINKS[child]]] - sf[b])
            self.mapping[m] = (b, q_mul(q_conj(rig.world_bind_rot[b]), q_mul(align, q_mul(BASIS, rotations[m]))))
        self.legs = [[self.sf[s + "_" + part] for part in ("Thigh", "Calf", "Foot")] for s in "LR"]
        self.sockets = [leg[0] for leg in self.legs]
        self.offset = np.mean(self.rest[[self.soma[s + "Leg"] for s in ("Left", "Right")], :3], axis=0)
        self.scale = sum(np.linalg.norm(self.rest[self.soma[n], :3]) for n in ("LeftShin", "LeftFoot")) / sum(
            np.linalg.norm(rig.bones[i].bind_pos) for i in self.legs[0][1:])
        self.ankle = sf[self.legs[0][-1], 2]
        self.model_ankle = rest[self.soma["LeftFoot"], 2]

    def encode(self, clip, frame):
        p, r = compute_fk(self.parents, clip.sf_local_pos[frame], clip.sf_local_rot[frame])
        pose = self.rest.copy()
        mapped = {m: q_mul(q_conj(BASIS), q_mul(r[b], delta)) for m, (b, delta) in self.mapping.items()}
        for m, rotation in mapped.items():
            pose[m, 3:] = q_mul(q_conj(mapped[self.mp[m]]), rotation) if m else rotation
        center = np.mean([p[i] for i in self.sockets], axis=0) + clip.root_pos_world[frame]
        center[2] -= self.ankle
        center *= self.scale
        center[2] += self.model_ankle
        pose[0, :3] = np.array(q_rot(q_conj(BASIS), center)) - q_rot(mapped[0], self.offset)
        return pose

    def decode(self, pose, root, positions, rotations):
        p, r = world(self.mp, pose)
        mapped = {b: q_mul(q_mul(BASIS, r[m]), q_conj(delta)) for m, (b, delta) in self.mapping.items()}
        # Spine and pelvis are siblings on the game rig. Interpolate its extra lumbar joint.
        b = self.sf["C_Spine1"]
        binds = self.rig.world_bind_rot
        lo, hi = self.sf["C_Spine"], self.sf["C_Spine2"]
        mapped[b] = q_mul(q_nlerp(q_mul(mapped[lo], q_conj(binds[lo])),
                                 q_mul(mapped[hi], q_conj(binds[hi])), .5), binds[b])
        for i, rotation in mapped.items():
            par = self.parents[i]
            rotations[i] = q_mul(q_conj(mapped.get(par, binds[par])), rotation)
        feet = []
        for name in ("Left", "Right"):
            foot = np.array(q_rot(BASIS, p[self.soma[name + "Foot"]]))
            foot[2] -= self.model_ankle
            feet.append(foot / self.scale + [0, 0, self.ankle])
        center = np.array(q_rot(BASIS, p[0])) + q_rot(q_mul(BASIS, r[0]), self.offset)
        center[2] -= self.model_ankle
        center = center / self.scale + [0, 0, self.ankle] - root
        com = self.sf["COM"]
        current = compute_fk(self.parents, positions, rotations)[0]
        positions[com] = tuple(positions[com] + center - np.mean([current[i] for i in self.sockets], axis=0))
        return feet


def generate(engine, skeleton, encoded, first, tokens):
    last = first + 4 * tokens - 7
    if first < 3 or last + 4 > len(encoded):
        raise ValueError("Incomplete four-pose context")
    context, target = engine.create_input(skeleton), engine.create_input(skeleton)
    out = engine.create_output(skeleton)
    for token, start in ((context, first - 3), (target, last)):
        token.update_from_poses(wp.array(encoded[start:start + 4], dtype=wp.transform), stream=engine.stream)
    engine.generate_animation(context, target, out, config=MotionBricksInferenceConfig(allowed_token_counts=(tokens,)))
    engine.synchronize()
    poses = out.poses.numpy()[:out.num_frames].astype(float)
    contact = out.foot_contacts.numpy()[:out.num_frames].astype(float)
    if len(poses) != last - first + 1 or not np.isfinite(poses).all() or not np.isfinite(contact).all():
        raise ValueError("Invalid generation")
    return poses, contact


def read_tracks(path, clip, rig):
    """Read the exact bank keys at 30 Hz (the production writer inserts a midpoint at 60 Hz)."""
    data = path.read_bytes()
    size = int.from_bytes(data[12:16], "little")
    gltf = json.loads(data[20:20 + size])
    anim, = gltf["animations"]
    if [b["name"] for b in gltf["nodes"]] != [b.name for b in rig.bones]:
        raise ValueError("Bank skeleton mismatch")
    for channel in anim["channels"]:
        index = channel["target"]["node"]
        track = channel["target"]["path"]
        acc = gltf["accessors"][anim["samplers"][channel["sampler"]]["output"]]
        view = gltf["bufferViews"][acc["bufferView"]]
        if acc["count"] != 2 * clip.num_frames - 1 or acc["componentType"] != 5126:
            raise ValueError("Expected the OSF 60 Hz float tracks")
        dims = 3 if track == "translation" else 4
        values = np.frombuffer(data, "<f4", acc["count"] * dims, 28 + size + view["byteOffset"])
        dest = clip.sf_local_pos if dims == 3 else clip.sf_local_rot
        for frame, value in zip(dest, values.reshape(-1, dims)[::2], strict=True):
            frame[index] = tuple(value.tolist())


def load_standard(spec, rig, ue):
    raw = load_gasp_clip(DEFAULT_VAULT / "Animations" / spec.source, ue)
    clip = retarget_clip(raw, ue, rig)
    if clip.fps != 30 or max(map(abs, clip.root_yaw_world)) > 1e-5:
        raise ValueError("Expected a straight 30 Hz stop")
    read_tracks(BANK / "clips" / (clip.name + ".glb"), clip, rig)
    return clip


def anchor(ankles, confidence, floor, adjustment):
    """Damp world slip during support. Keep the unconstrained swing between plants."""
    speed = np.linalg.norm(np.gradient(ankles[:, :2], axis=0), axis=1) * 30
    low = smooth((floor + .10 - ankles[:, 2]) / .075)
    support = low * smooth((1.8 - speed) / 1.25)
    contact = np.maximum(support, confidence * low * smooth((2.4 - speed) / 1.4))
    # Penalize distance from predictions, velocity in stance, and acceleration of corrections.
    ident = np.eye(len(ankles))
    d1, d2 = np.diff(ident, axis=0), np.diff(ident, n=2, axis=0)
    weights = np.minimum(contact[1:], contact[:-1]) ** 2
    regular = ident + 3 * d2.T @ d2
    # Shift an entire support interval together. Measuring speed after the warp would break pins.
    ankles = ankles + adjustment
    corrected = ankles.copy()
    corrected[:, :2] = np.linalg.solve(regular + 100 * (d1.T * weights) @ d1, regular @ ankles[:, :2])
    corrected[:, 2] = np.maximum(floor, ankles[:, 2] + contact * (floor - ankles[:, 2]))
    return corrected, contact


def bake(rt, base, first, poses, contacts):
    frames = range(first, first + len(poses))
    if frames.stop > base.num_frames or contacts.shape != (len(poses), 4):
        raise ValueError("Invalid splice")
    pos = [row.copy() for row in base.sf_local_pos]
    rot = [row.copy() for row in base.sf_local_rot]
    features = base.features.copy()
    ankles = np.array([rt.decode(g, base.root_pos_world[f], pos[f], rot[f]) for g, f in zip(poses, frames)])
    # The model can brake earlier than the capsule. Correct only the slow fore/aft drift.
    com = rt.sf["COM"]
    drift = np.array([base.sf_local_pos[f][com][1] - pos[f][com][1] for f in frames])
    curvature = np.diff(np.eye(len(frames)), n=2, axis=0)
    adjustment = np.zeros((len(frames), 3))
    adjustment[:, 1] = .85 * np.linalg.solve(np.eye(len(frames)) + 100 * curvature.T @ curvature, drift)
    targets = [anchor(ankles[:, k], contacts[:, 2*k:2*k+2].max(axis=1), rt.ankle, adjustment) for k in (0, 1)]
    for i, f in enumerate(frames):
        # Fade across four keys at each end. Preserve the original root, entry window and secondary tracks.
        w = float(smooth(min(i, len(poses)-1-i) / 4))
        if not w:
            pos[f], rot[f] = base.sf_local_pos[f], base.sf_local_rot[f]
            continue
        pos[f][com] = tuple(pos[f][com] + adjustment[i])
        p, r = compute_fk(rt.parents, pos[f], rot[f])
        for k, leg in enumerate(rt.legs):
            target = targets[k][0][i] - base.root_pos_world[f]
            toe = rt.sf["LR"[k] + "_Toe"]
            target[2] = max(target[2], p[leg[2]][2] - p[toe][2] + .012)
            solve_two_bone_leg_ik(rt.rig, rt.parents, pos[f], rot[f], r, *leg, target)
        pos[f][com] = tuple((1-w) * np.array(base.sf_local_pos[f][com]) + w * np.array(pos[f][com]))
        rot[f] = [q_nlerp(a, b, w) for a, b in zip(base.sf_local_rot[f], rot[f])]
        old = features[f]
        features[f] = replace(old, contact_l=(1-w)*old.contact_l + w*targets[0][1][i],
                              contact_r=(1-w)*old.contact_r + w*targets[1][1][i])
    points = [compute_fk(rt.parents, p, r)[0] for p, r in zip(pos, rot)]
    return rebuild_clip(replace(base, features=features), rt.rig, pos, rot, points)


def digest(path):
    with Path(path).open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--first", type=int, default=16)
    parser.add_argument("--tokens", type=int, choices=range(6, 17), default=13)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    wp.init()
    wp.set_device("cuda:0")
    rig = load_starfield_rig(DEFAULT_RIG)
    ue = load_uefn_skeleton(DEFAULT_VAULT / "Meshes/SK_UEFN_Mannequin.uasset")
    skel = load_skeleton_from_usd(get_asset_file("human", "soma_base_skel_minimal_no_root.usd"), SOMA_SKELETON_PRIM_PATH)
    rt = Retarget(rig, skel)
    audit = {"model": digest(SOMA_N1_FP32_ONNX_PATH), "rig": digest(DEFAULT_RIG),
             "bank": digest(BANK / "holstered.mmdb"), "first": args.first, "tokens": args.tokens,
             "motionbricks": subprocess.check_output(["git", "-C", MB, "rev-parse", "HEAD"], text=True).strip()}
    built, overrides = [], {}
    with MotionBricksSOMAEngine(SOMA_N1_FP32_ONNX_PATH, cache_dir=MB / ".trt-cache") as engine, wp.ScopedStream(engine.stream):
        for spec in STOPS:
            base = load_standard(spec, rig, ue)
            audit[spec.slot] = digest(BANK / "clips" / (base.name + ".glb"))
            encoded = np.array([rt.encode(base, i) for i in range(base.num_frames)], dtype=np.float32)
            poses, contacts = generate(engine, skel, encoded, args.first, args.tokens)
            np.savez(out / (spec.slot + ".npz"), poses=poses, contacts=contacts, encoded=encoded)
            clip = bake(rt, base, args.first, poses, contacts)
            rel = f"clips/{clip.name}.glb"
            write_glb(clip, rig, out / rel)
            built.append((clip, rel))
            overrides[spec.slot] = clip.name
            print(spec.slot, args.first, args.first + len(poses) - 1, clip.entry_window)
    db = out / "stops.mmdb"
    manifest = out / "manifest.json"
    write_mmdb(built, db, out / "stops.mmdb.json")
    manifest.write_text(json.dumps({"id": "MotionBricksStops", "default": overrides}, indent=2))
    exe = ROOT / "build/windows/x64/releasedbg/osf-locomotion-pack.exe"
    pack = out / "MotionBricksStops.ozzpack"
    subprocess.run([exe, "--addon", manifest, db, pack], check=True)
    audit.update(pack=digest(pack), tool=digest(exe))
    (out / "source.json").write_text(json.dumps(audit, indent=2))


if __name__ == "__main__":
    run()
