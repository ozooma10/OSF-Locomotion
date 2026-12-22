"""Decode Starfield .af animations into per-frame local transforms.

The layout follows AFImport.cpp in OSF Animation. Keys store rotation and translation relative to the bind
pose. Scale, prediction and additive blocks are skipped because locomotion clips do not use them.
"""
from __future__ import annotations

import struct
from typing import Dict, Tuple

import numpy as np

FPS = 30.0
_COMPONENTS = np.array([[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]])  # kept when x, y, z or w is dropped

Track = Tuple[np.ndarray, np.ndarray]


class _Cursor:
    def __init__(self, data: bytes, offset: int) -> None:
        self.data, self.offset = data, offset

    def align(self, size: int) -> None:
        self.offset += -self.offset % size

    def array(self, kind: str, count: int, width: int = 1) -> np.ndarray:
        dtype = np.dtype(kind)
        values = np.frombuffer(self.data, dtype, count * width, self.offset)
        self.offset += count * width * dtype.itemsize
        return values.reshape(count, width) if width > 1 else values


def decode_af(data: bytes, low: float, high: float) -> Tuple[int, Dict[int, Tuple[Track, Track]]]:
    """Frame count and, for each animated bone, its rotation and translation keys.

    `low` and `high` are the rig's translation scales.
    """
    flags = data[36]
    bones, frames, atlas_size, filler, has_preamble = struct.unpack_from("<5H", data, 42)
    count_type = "<u2" if flags & 2 else "u1"
    key_type = "<u2" if flags & 4 else "u1"
    cursor = _Cursor(data, 64)
    if has_preamble:
        cursor.align(4)
        for _ in range(int(cursor.array("<u4", 1)[0])):
            cursor.align(2)
            channels = int(cursor.array("<u2", 1)[0])
            cursor.align(4)
            cursor.offset += 8 * channels + 4 * frames
            cursor.align(2)
            cursor.offset += 3 * channels
    if filler:
        cursor.align(4)
        cursor.offset += 4 * filler
    cursor.align(4)
    atlas = cursor.array("u1", atlas_size)
    if int(atlas.sum()) != bones:
        raise ValueError("animation track table does not match its bone count")

    def count() -> int:
        cursor.align(np.dtype(count_type).itemsize)
        return int(cursor.array(count_type, 1)[0])

    def keys(size: int) -> np.ndarray:
        if size:
            cursor.align(np.dtype(key_type).itemsize)
        return cursor.array(key_type, size).astype(int)

    def tracks() -> Tuple[Track, Track]:
        rotations, rotation_runs, moves, move_runs, scales, priorities = (count() for _ in range(6))
        rotation_keys, move_keys = keys(rotations), keys(moves)
        keys(scales), keys(priorities)
        rotation_fine = cursor.array("i1", rotations, 3).astype(float)
        rotation_coarse = cursor.array("u1", rotation_runs, 4).astype(int)
        move_fine = cursor.array("i1", moves, 3).astype(float)
        if move_runs:
            cursor.align(2)
        move_coarse = cursor.array("<i2", move_runs, 4).astype(int)
        if scales:
            cursor.align(2)
        cursor.offset += 2 * scales + priorities
        return (_rotations(rotation_keys, rotation_fine, rotation_coarse),
                _translations(move_keys, move_fine, move_coarse, low, high))

    # The table alternates between runs of untouched and animated bones.
    out, bone = {}, 0
    for run, length in enumerate(atlas):
        for bone in range(bone, bone + int(length)):
            if run % 2:
                out[bone] = tracks()
            bone += 1
    return frames, out


def _rotations(keys: np.ndarray, fine: np.ndarray, coarse: np.ndarray) -> Track:
    """Smallest-three quaternions: runs of coarse values refined by one signed byte per key."""
    if not len(keys):
        return keys, np.zeros((0, 4))
    coarse = coarse[np.repeat(np.arange(len(coarse)), (coarse[:, 3] & 63) + 1)[:len(keys)]]
    value = coarse[:, :3] & 127
    value = np.where(value >= 64, value - 128, value)
    kept = np.sqrt(0.5) * (value / 64 + fine * 8.0 ** (coarse[:, :3] >> 7) / 16384)
    dropped = coarse[:, 3] >> 6
    quat = np.empty((len(keys), 4))
    np.put_along_axis(quat, _COMPONENTS[dropped], kept, 1)
    quat[np.arange(len(keys)), dropped] = np.sqrt(np.maximum(0, 1 - (kept * kept).sum(1)))
    return keys, quat


def _translations(keys: np.ndarray, fine: np.ndarray, coarse: np.ndarray, low: float, high: float) -> Track:
    if not len(keys):
        return keys, np.zeros((0, 3))
    coarse = coarse[np.repeat(np.arange(len(coarse)), coarse[:, 3] & 0xFFFF)[:len(keys)]]
    return keys, coarse[:, :3] * low + fine * high
