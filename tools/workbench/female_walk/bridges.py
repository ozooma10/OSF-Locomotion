"""Inpaint exact female walk replay transitions using SOMA, including cross-clip handoffs."""
import argparse
import csv
from dataclasses import asdict, dataclass, replace
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'tools/workbench')]
from detect_pose_snaps import STAGE_FINAL_WORLD, read_bone_trace
from sprint_stops import generate as mb
from sprint_stops.compare import EXE
from osf_anim import core as gait

PRE = 24
COUNT = 144
HZ = 60


@dataclass(frozen=True)
class Case:
    name: str
    cue: int
    first: int  # relative to cue, at 60 Hz
    tokens: int
    expected: str

    @property
    def last(self):
        return self.first + 2 * (4 * self.tokens - 7)

    @property
    def span(self):
        return slice(PRE + self.first, PRE + self.last + 1)


CASES = (
    Case('turn', 246, 12, 11, 'Shuffle_F_RFF_to_LFF_Lfoot'),
    Case('tight', 258, 22, 10, 'Shuffle_F_RFF_to_LFF_Lfoot'),
    Case('start', 30, 0, 12, 'Walk_Start_F_Lfoot'),
    Case('join', 179, -18, 10, 'Walk_Loop_F'),
    Case('left', 246, 0, 13, 'Walk_Stop_F_Lfoot'),
    Case('leftAlt', 288, 0, 13, 'Walk_Stop_F_Lfoot'),
    Case('right', 258, 0, 13, 'Walk_Stop_F_Rfoot'),
    Case('slide', 468, 0, 13, 'Walk_Stop_F_Rfoot'),
)


@dataclass
class Take:
    name: str
    sf_local_pos: np.ndarray
    sf_local_rot: np.ndarray
    root_pos_world: np.ndarray
    fps = HZ
    is_loop = False
    num_frames = COUNT


def write_input(path, cue, count, *, turning=False):
    ending = cue + 102 if turning else cue
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        fields = ['frame', 'time', 'dt', 'sprint', 'mx', 'my'] + [f'x{i}' for i in range(6, 23)]
        fields[13], fields[16], fields[17], fields[22] = 'heading', 'cap_x', 'cap_y', 'cam_yaw'
        writer.writerow(fields)
        for i in range(count):
            moving = 30 <= i < ending
            right = moving and turning and i >= cue
            writer.writerow([i, i / HZ, 1 / HZ, 0, int(right), int(moving and not right)] + [0] * 17)


def replay(case, folder, bank, addon):
    cue = 870 if case.name in ('start', 'join') else case.cue
    write_input(folder / 'input.csv', cue, case.cue + COUNT - PRE, turning=case.name.startswith(('turn', 'tight')))
    with (folder / 'replay.log').open('w') as log:
        subprocess.run([EXE, '--replay', folder / 'input.csv', '--walk', '--pack', bank, '--addon', addon,
                        '--pose-csv', folder / 'poses.csv', '--bones', folder / 'poses.bin'],
                       check=True, stdout=log, stderr=subprocess.STDOUT)


def load(case, folder, sk, rig):
    """Recover local tracks from the 24 recorded world joints. Keep root travel on COM for export."""
    trace = read_bone_trace(folder / 'poses.bin')
    with (folder / 'poses.csv').open() as stream:
        rows = list(csv.DictReader(stream))[case.cue - PRE:]
    frames = trace.frames[case.cue - PRE:]
    if len(rows) != COUNT or len(frames) != COUNT or any(
        f.valid_masks[STAGE_FINAL_WORLD] != (1 << len(trace.bone_names)) - 1 or
        abs(f.sim_dt * HZ - 1) > 1e-4 for f in frames
    ):
        raise ValueError('Incomplete 60 Hz female replay')
    if not any(case.expected in r['clip'] for r in rows[case.span]):
        raise ValueError(f'{case.name} did not select {case.expected}')
    ids = [next(i for i, b in enumerate(rig.bones) if b.name.lower() == n) for n in trace.bone_names]
    coords, quats = (np.array([[joint[k] for joint in f.stages[STAGE_FINAL_WORLD]] for f in frames])
                     for k in (0, 1))
    pos, rot = (np.repeat(bind[None], COUNT, axis=0) for bind in (sk.bind_pos, sk.bind_rot))
    world = np.repeat(sk.world_bind[None], COUNT, axis=0)
    world[:, ids] = gait.q_unit(quats)
    pos[:, sk.com] = coords[:, ids.index(sk.com)]
    # The bank GLB writer keys COM translation only. Carry world facing on its two branches.
    world[:, sk.com] = sk.world_bind[sk.com]
    # The trace skips the upper neck. Recover its swing from head position, leaving twist on the head.
    neck, upper, head = (rig.name_to_idx[n] for n in ('C_Neck', 'C_Neck1', 'C_Head'))
    v = coords[:, ids.index(head)] - coords[:, ids.index(neck)] - gait.q_rotate(world[:, neck], sk.bind_pos[upper])
    ref = gait.q_mul(world[:, neck], sk.bind_rot[upper])
    world[:, upper] = gait.q_mul(gait.q_between(gait.unit(gait.q_rotate(ref, sk.bind_pos[head])), gait.unit(v)), ref)
    for i in ids + [upper]:
        rot[:, i] = gait.q_mul(gait.q_conj(world[:, sk.parents[i]]), world[:, i])
    error = np.linalg.norm(sk.world(pos, rot)[0][:, ids] - coords, axis=-1).max()
    if error > .001:
        raise ValueError(f'Rig and replay disagree by {error * 1000:.2f} mm')
    return Take(case.name, pos, rot, np.zeros((COUNT, 3))), ids, coords, rows


def generate(case, folder, rt, sk, engine, soma):
    take, ids, coords, rows = load(case, folder, sk, rt.rig)
    start, end = case.span.start, case.span.stop - 1
    if start < 6 or end + 6 >= COUNT:
        raise ValueError('Need four boundary poses on each side at 30 Hz')
    samples = list(range(start - 6, end + 7, 2))
    encoded = np.array([rt.encode(take, i) for i in samples], dtype=np.float32)
    poses, contacts = mb.generate(engine, soma, encoded, 3, case.tokens)
    if len(poses) != (end - start) // 2 + 1:
        raise ValueError('SOMA duration mismatch')
    np.savez_compressed(folder / 'soma.npz', poses=poses, contacts=contacts, encoded=encoded,
                        frames=samples, ids=ids, original=coords)
    print(case.name, 'SOMA frames', len(poses), 'cue offsets', case.first, case.last, flush=True)


def prepare(out, bank, addon, sweep):
    templates = {c.name: c for c in CASES}
    trials = CASES if not sweep else [
        replace(templates[key], name=f'{kind}_{i}', cue=246 + i)
        for kind, key in [('turn', 'turn'), ('stop', 'left')] for i in range(0, 246, 6)]
    for case in trials:
        folder = out / case.name
        folder.mkdir()
        replay(case, folder, bank, addon)
        if sweep:
            with (folder / 'poses.csv').open() as stream:
                clips = [r['clip'] for r in csv.DictReader(stream)][case.cue:case.cue + 100]
            if case.name.startswith('turn'):
                if not any(case.expected in clip for clip in clips):
                    continue  # No shuffle to replace on this entry.
                template = 'tight' if any('Arc_F_Tight_R' in clip for clip in clips) else 'turn'
            else:
                template = 'left' if any('Walk_Stop_F_Lfoot' in clip for clip in clips) else 'right'
            case = replace(templates[template], name=case.name, cue=case.cue)
        yield case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--sweep', action='store_true', help='Repeat over 41 turn and stop timings each')
    parser.add_argument('--bank', type=Path, help='Installed Locomotion folder containing the base and Packs')
    args = parser.parse_args()
    bank = args.bank or Path(os.environ['XSE_SF_MODS_PATH']) / 'OSF Locomotion/SFSE/Plugins/OSF/Locomotion'
    base = bank / 'Locomotion.ozzpack'
    addon = bank / 'Packs/OSF_Locomotion_Female.ozzpack'
    paths = [base, addon, EXE, mb.DEFAULT_RIG, mb.SOMA_N1_FP32_ONNX_PATH]
    source = {p.name: mb.digest(p) for p in paths}
    source['motionbricks'] = subprocess.check_output(['git', '-C', mb.MB, 'rev-parse', 'HEAD'], text=True).strip()
    args.out.mkdir(parents=True, exist_ok=False)
    cases = list(prepare(args.out, base, addon, args.sweep))
    source['cases'] = list(map(asdict, cases))
    (args.out / 'source.json').write_text(json.dumps(source, indent=2))
    mb.wp.init()
    mb.wp.set_device('cuda:0')
    rig = mb.load_starfield_rig(mb.DEFAULT_RIG)
    sk = gait.Skeleton(rig)
    soma = mb.load_skeleton_from_usd(mb.get_asset_file('human', 'soma_base_skel_minimal_no_root.usd'),
                                     mb.SOMA_SKELETON_PRIM_PATH)
    rt = mb.Retarget(rig, soma)
    with mb.MotionBricksSOMAEngine(mb.SOMA_N1_FP32_ONNX_PATH, cache_dir=mb.MB / '.trt-cache') as engine, \
            mb.wp.ScopedStream(engine.stream):
        for case in cases:
            generate(case, args.out / case.name, rt, sk, engine, soma)


if __name__ == '__main__':
    main()
