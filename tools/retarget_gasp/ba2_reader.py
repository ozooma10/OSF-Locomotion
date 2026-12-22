"""Read files from a Starfield BA2 archive."""
from __future__ import annotations

import struct
import zlib
from pathlib import Path
from typing import Dict, Tuple

_HEADER_SIZES = {1: 24, 2: 32, 3: 36}
_ENTRY = struct.Struct("<I4sIIQIII")


class Ba2Archive:
    """A general (GNRL) archive. Names ignore case and use forward slashes."""

    def __init__(self, path: str | Path) -> None:
        self._file = open(path, "rb")
        magic, version, kind, count, names_offset = struct.unpack("<4sI4sIQ", self._file.read(24))
        if magic != b"BTDX" or kind != b"GNRL" or version not in _HEADER_SIZES:
            self._file.close()
            raise ValueError(f"{path} is not a supported general BA2 archive")
        self._file.seek(_HEADER_SIZES[version])
        table = self._file.read(_ENTRY.size * count)
        self._file.seek(names_offset)
        self._entries: Dict[str, Tuple[int, int, int]] = {}
        for _, _, _, _, offset, packed, size, _ in _ENTRY.iter_unpack(table):
            length, = struct.unpack("<H", self._file.read(2))
            name = self._file.read(length).decode("utf-8", "replace")
            self._entries[self._key(name)] = offset, packed, size

    @staticmethod
    def _key(name: str) -> str:
        return name.replace("\\", "/").lower()

    def __enter__(self) -> "Ba2Archive":
        return self

    def __exit__(self, *_) -> None:
        self._file.close()

    def read(self, name: str) -> bytes:
        offset, packed, size = self._entries[self._key(name)]
        self._file.seek(offset)
        data = self._file.read(packed or size)
        return zlib.decompress(data) if packed else data
