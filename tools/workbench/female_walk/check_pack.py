"""Replay both sides of the female walk mod with the production pack resolver on flat ground."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np

from bridges import EXE, HZ, STAGE_FINAL_WORLD, mb, read_bone_trace, write_input
from build_pack import FEMALE, PACK, WINDOWS
from fit import score


def run(bank, directory, sex, folder, name, verbose=False):
    command = [EXE, '--replay', folder / 'input.csv', '--walk', '--pack', bank,
               f'--{sex}-packs', directory, '--bones', folder / f'{name}.bin', '--pose-csv', folder / f'{name}.csv']
    if verbose:
        command.append('--verbose')
    output = subprocess.check_output(command, text=True)
    return dict(line.split()[1:] for line in output.splitlines() if line.startswith('Provider '))


def check_providers(bank, normal, combined, compare, out):
    write_input(out / 'input.csv', 246, 366)
    for sex in ('female', 'male'):
        def replay(directory, label):
            return run(bank, directory, sex, out, f'{sex}-{label}', verbose=True)
        off = replay(normal, 'off')
        on = replay(combined, 'on')
        original = replay(compare, 'original')
        if len(off) != 252 or off != original or off.keys() != on.keys():
            raise ValueError(f'Unexpected {sex} slot inventory')
        if mb.digest(out / f'{sex}-off.bin') != mb.digest(out / f'{sex}-original.bin'):
            raise ValueError(f'F7 baseline differs from disabling the mod for {sex}')
        if sex == 'male':
            if on != off or mb.digest(out / 'male-off.bin') != mb.digest(out / 'male-on.bin'):
                raise ValueError('Male replay changed')
        else:
            expected = {**off, **dict.fromkeys(WINDOWS, 'motionbricks_female_walk')}
            if set(off.values()) != {'osf_locomotion_female'} or on != expected:
                raise ValueError('Incorrect female overrides')
        (out / f'{sex}-providers.json').write_text(json.dumps(on, indent=2))


def measure(folder, name, count):
    trace = read_bone_trace(folder / f'{name}.bin')
    with (folder / f'{name}.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != count or len(trace.frames) != count or any(
        f.valid_masks[STAGE_FINAL_WORLD] != (1 << len(trace.bone_names)) - 1 or
        f.frame_index != i or abs(f.sim_dt * HZ - 1) > 1e-4 for i, f in enumerate(trace.frames)
    ):
        raise ValueError(f'Incomplete replay in {folder}/{name}')
    points = np.array([[j[0] for j in f.stages[STAGE_FINAL_WORLD]] for f in trace.frames])
    if not np.isfinite(points).all():
        raise ValueError(f'Invalid positions in {folder}/{name}')
    return rows, points, np.array([f.actor_root_pos for f in trace.frames])


def check_case(bank, compare, combined, out, case):
    movement, cue = case
    folder = out / f'{movement}_{cue}'
    folder.mkdir()
    count = cue + (222 if movement == 'turn' else 120)
    write_input(folder / 'input.csv', cue, count, turning=movement == 'turn')
    sections = [('start', 30, 120), ('join', 168, 223), ('loop', 300, 500)] if movement == 'walk' else [
        (movement, cue, cue + 100)]
    results = {}
    for lane, directory in [('original', compare), ('candidate', combined)]:
        run(bank, directory, 'female', folder, lane)
        rows, points, root = measure(folder, lane, count)
        if lane == 'original':
            reference, path = points, root
        else:
            np.testing.assert_array_equal(path, root)
        for part, start, end in sections:
            if part == 'loop':
                np.testing.assert_array_equal(points[start:end], reference[start:end])
            elif lane == 'candidate' and np.max(abs(points[start:end] - reference[start:end])) < .001:
                raise ValueError(f'No visible change in {part} at frame {cue}')
            clips = list(dict.fromkeys(row['clip'] for row in rows[start:end]))
            results.setdefault(part, {})[lane] = dict(clips=clips, **score(points[start:end]))
    return dict(movement=movement, cue=cue, sections=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mod', type=Path, help='Staged or installed MO2 mod directory')
    parser.add_argument('out', type=Path)
    parser.add_argument('--bank', type=Path)
    args = parser.parse_args()
    base = args.bank or Path(os.environ['XSE_SF_MODS_PATH']) / 'OSF Locomotion/SFSE/Plugins/OSF/Locomotion'
    bank = base / 'Locomotion.ozzpack'
    normal = base / 'Packs'
    root = args.mod / 'SFSE/Plugins/OSF/Locomotion'
    compare = root / 'ComparePacks'
    overlay = root / 'Packs' / PACK
    if mb.digest(compare / FEMALE) != mb.digest(normal / FEMALE):
        raise ValueError('The F7 snapshot differs from the installed female pack')
    args.out.mkdir(parents=True)
    combined = args.out / 'Packs'
    shutil.copytree(normal, combined)
    shutil.copyfile(overlay, combined / PACK)
    check_providers(bank, normal, combined, compare, args.out)
    cases = [('walk', 870)] + [(kind, 246 + i) for kind in ('turn', 'stop') for i in range(0, 246, 6)]
    with ThreadPoolExecutor(2) as pool:
        results = list(pool.map(lambda c: check_case(bank, compare, combined, args.out, c), cases))
    hashes = {p.name: mb.digest(p) for p in (bank, normal / FEMALE, overlay, EXE)}
    report = dict(hashes=hashes, cases=results)
    (args.out / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    print(f'Checked {len(results)} replay pairs and {len(WINDOWS)} female overrides')


if __name__ == '__main__':
    main()
