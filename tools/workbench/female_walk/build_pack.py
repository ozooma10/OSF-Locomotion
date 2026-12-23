"""Create a female-only OSFA overlay from authored clips for use in the game."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np

from bridges import Take, gait, mb
from fit import continuous, fit, upsample


# 30 Hz source keys. The last pose of a window is first + 4 * tokens - 7.
WINDOWS = {
    'walk.start.forward.left_foot': [(6, 11), (60, 12)],
    'walk.start.forward.right_foot': [(6, 11), (60, 12)],
    'walk.stop.forward.left_foot': [(40, 13)],
    'walk.stop.forward.right_foot': [(39, 14)],
    'walk.turn.right.90.left_foot': [(30, 11)],
    # Finish the right-foot edit before the matcher looks for the shuffle.
    'walk.turn.right.90.right_foot': [(24, 7)],
    'walk.shuffle.forward.left_foot': [(53, 6)],
}
FEMALE = 'OSF_Locomotion_Female.ozzpack'
PACK = 'MotionBricksFemaleWalk.ozzpack'
TOOL = mb.ROOT / 'build/windows/x64/releasedbg/osf-locomotion-pack.exe'


def source_clip(work, spec, rig, ue):
    raw = mb.load_gasp_clip(mb.DEFAULT_VAULT / 'Animations' / spec.source, ue)
    clip = mb.retarget_clip(raw, ue, rig, is_loop=spec.loop, apply_gaze_leveling=True)
    if clip.fps != 30 or clip.is_loop:
        raise ValueError(f'Expected a 30 Hz non-looping transition for {spec.slot}')
    mb.read_tracks(work / 'clips' / (clip.name + '.glb'), clip, rig)
    return clip


def room_pose(clip, sk):
    """Carry the removed root and the COM facing on the two parent branches for the SOMA adapter."""
    pos, rot = np.array(clip.sf_local_pos), np.array(clip.sf_local_rot)
    yaw = gait.q_exp(np.array(clip.root_yaw_world)[:, None] * [0., 0., 1.])
    origin = np.array(clip.root_pos_world)
    origin[:, 2] = 0.
    pos[:, sk.com] = gait.q_rotate(yaw, pos[:, sk.com]) + origin
    facing = gait.q_mul(yaw, rot[:, sk.com])
    for joint in (sk.hips, sk.spine[2]):
        rot[:, joint] = gait.q_mul(facing, rot[:, joint])
    rot[:, sk.com] = sk.bind_rot[sk.com]
    return pos, rot, yaw, facing, origin


def bake(clip, windows, rt, sk, engine, soma, out):
    room, angles, yaw, facing, origin = room_pose(clip, sk)
    pos, rot = np.array(clip.sf_local_pos), np.array(clip.sf_local_rot)
    original = rot.copy()
    features = clip.features.copy()
    take = Take(clip.name, room, angles, np.zeros_like(origin))
    encoded = np.array([rt.encode(take, f) for f in range(clip.num_frames)], dtype=np.float32)
    mapped = [b for b, delta in rt.mapping.values()] + [sk.spine[3]]
    for first, tokens in windows:
        poses, contacts = mb.generate(engine, soma, encoded, first, tokens)
        span = slice(first, first + len(poses))
        np.savez_compressed(out / f'{clip.name}-{first}.npz', poses=poses, contacts=contacts,
                            encoded=encoded, first=first)
        # Fit the predicted heel and toe paths at 60 Hz, then store the bank's 30 Hz keys.
        ref = Take(clip.name, upsample(room[span]), gait.q_unit(upsample(continuous(angles[span]))),
                   np.zeros((2 * len(poses) - 1, 3)))
        result = fit(slice(None), ref, rt, sk, poses, contacts, stopping='Stop' in clip.name)
        local = result.sf_local_rot[::2].copy()
        for joint in (sk.hips, sk.spine[2]):
            local[:, joint] = gait.q_mul(gait.q_conj(facing[span]), local[:, joint])
        com = gait.q_rotate(gait.q_conj(yaw[span]), result.sf_local_pos[::2, sk.com] - origin[span])
        rot[span, mapped] = local[:, mapped]
        pos[span, sk.com] = com
        # Preserve masks, entry windows and trajectory. Transition between contact curves
        # over the same interval as the pose fade.
        for i, contact in enumerate(contacts):
            w = float(gait.ease(min(i, len(poses) - 1 - i) / 5.))
            old = features[first + i]
            l, r = contact.reshape(2, 2).max(axis=1).clip(0., 1.)
            features[first + i] = replace(old, contact_l=float((1-w)*old.contact_l + w*l),
                                          contact_r=float((1-w)*old.contact_r + w*r))
    for helper, bone, share in sk.twists:
        roll = share * gait.wrap(sk.roll(rot, bone) - sk.roll(original, bone))
        rot[:, helper] = gait.q_unit(gait.q_mul(rot[:, helper], gait.q_exp(roll[:, None] * [1., 0., 0.])))
    points = sk.world(pos, rot)[0]
    if not np.isfinite(points).all() or not np.isfinite(rot).all():
        raise ValueError(f'Invalid fitted motion for {clip.name}')
    return mb.rebuild_clip(replace(clip, features=features), rt.rig, pos.tolist(), rot.tolist(), points)


def pack(out, built, slots, priority):
    db = out / 'walk.mmdb'
    manifest = out / 'walk.json'
    mb.write_mmdb(built, db, out / 'walk.mmdb.json')
    manifest.write_text(json.dumps(dict(id='motionbricks_female_walk', priority=priority, female=slots), indent=2))
    subprocess.run([TOOL, '--addon', manifest, db, out / 'Packs' / PACK], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--source', type=Path, default=mb.ROOT / 'build/female_pack_carriage')
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    work = args.source / 'work'
    base = args.source / FEMALE
    manifest = work / 'female_gasp.manifest.json'
    current = json.loads(manifest.read_text())
    (out / 'Packs').mkdir()
    (out / 'ComparePacks').mkdir()
    baseline = out / 'ComparePacks' / FEMALE
    subprocess.run([TOOL, '--addon', manifest, work / 'female_gasp.mmdb', baseline], check=True)
    if mb.digest(baseline) != mb.digest(base):
        raise ValueError('Source clips do not match the compiled female pack')
    # The local resolver test needs the same lower-priority pack as the MO2 base mod.
    shutil.copyfile(base, out / 'Packs' / FEMALE)
    mb.wp.init()
    mb.wp.set_device('cuda:0')
    rig = mb.load_starfield_rig(mb.DEFAULT_RIG)
    ue = mb.load_uefn_skeleton(mb.DEFAULT_VAULT / 'Meshes/SK_UEFN_Mannequin.uasset')
    sk = gait.Skeleton(rig)
    soma = mb.load_skeleton_from_usd(mb.get_asset_file('human', 'soma_base_skel_minimal_no_root.usd'),
                                     mb.SOMA_SKELETON_PRIM_PATH)
    rt = mb.Retarget(rig, soma)
    built, slots = [], {}
    with mb.MotionBricksSOMAEngine(mb.SOMA_N1_FP32_ONNX_PATH, cache_dir=mb.MB / '.trt-cache') as engine, \
            mb.wp.ScopedStream(engine.stream):
        for spec in mb.HOLSTERED:
            windows = WINDOWS.get(spec.slot)
            if not windows:
                continue
            clip = source_clip(work, spec, rig, ue)
            if current['female'][spec.slot] != clip.name:
                raise ValueError(f'Unexpected source for {spec.slot}')
            candidate = bake(clip, windows, rt, sk, engine, soma, out)
            path = f'clips/{clip.name}.glb'
            mb.write_glb(candidate, rig, out / path)
            built.append((candidate, path))
            slots[spec.slot] = candidate.name
            print(spec.slot, windows, flush=True)
    if slots.keys() != WINDOWS.keys():
        raise ValueError(f'Missing holstered slots: {WINDOWS.keys() - slots.keys()}')
    pack(out, built, slots, current['priority'] + 1)

    # Ship just the overlay plus a snapshot for the development build's F7 switch.
    mod = out / 'mod' / 'SFSE/Plugins/OSF/Locomotion'
    for directory, name in [('Packs', PACK), ('ComparePacks', FEMALE)]:
        (mod / directory).mkdir(parents=True)
        shutil.copyfile(out / directory / name, mod / directory / name)


if __name__ == '__main__':
    main()
