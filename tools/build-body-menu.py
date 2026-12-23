"""Build the body preview page's movies and link Starfield's fonts and menu events."""
from pathlib import Path
import os
import struct
import subprocess
import sys
import zlib

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "scaleform"
MENU = "OSFLocomotionBodyMenu"


def tag(code: int, data: bytes = b"") -> bytes:
    size = len(data)
    header = struct.pack("<H", (code << 6) | min(size, 63))
    return header + (struct.pack("<I", size) if size >= 63 else b"") + data


def text_symbol() -> bytes:
    # DefineEditText referencing $NB_Grotesk_Semibold with no embedded glyphs; AS3 resizes the field.
    bits = "10000" + "".join(f"{v:016b}" for v in (0, 20000, 0, 2000)) + "000"
    rect = int(bits, 2).to_bytes(9, "big")
    field = tag(37, b"\x01\x00" + rect + b"\x8c\xb1$NB_Grotesk_Semibold\0"
                + struct.pack("<HI", 560, 0xFFFFFFFF) + bytes(11))
    place = tag(26, b"\x26\x01\x00\x01\x00\x00textField\0")
    sprite = tag(39, struct.pack("<HH", 2, 1) + place + tag(1) + tag(0))
    return field + sprite + tag(76, struct.pack("<HH", 1, 2) + b"BodyMenuTextField\0")


def link_movie(raw: bytes, suffix: str) -> bytes:
    if raw[:3] not in (b"CWS", b"FWS"):
        raise ValueError("Invalid SWF header")
    body = zlib.decompress(raw[8:]) if raw[:3] == b"CWS" else raw[8:]
    first = (5 + 4 * (body[0] >> 3) + 7) // 8 + 4
    if len(body) + 8 != int.from_bytes(raw[4:8], "little") or body[first:first + 2] != tag(69, bytes(4))[:2]:
        raise ValueError("Invalid SWF length or FileAttributes")
    offset = first
    frame = None
    while offset < len(body):
        code, size = divmod(struct.unpack_from("<H", body, offset)[0], 64)
        if code not in (0, 1, 9, 41, 43, 65, 69, 76, 77, 82):
            raise ValueError(f"Unexpected compiled asset tag {code}")
        if code == 1 and frame is None:
            frame = offset
        offset += 2
        if size == 63:
            size = struct.unpack_from("<I", body, offset)[0]
            offset += 4
        offset += size
    if frame is None or offset != len(body):
        raise ValueError("Incomplete movie")
    imports = b"".join(tag(71, name.encode("ascii") + b"\0\x01\0\0\0")
                       for name in ("fonts_en.swf", f"SettingsPanel{suffix}.swf"))
    body = body[:first + 6] + imports + body[first + 6:frame] + text_symbol() + body[frame:]
    return b"FWS" + raw[3:4] + struct.pack("<I", len(body) + 8) + body


def resolve_toolchain() -> tuple[Path, Path, Path]:
    default_tools = ROOT.parent / "OSF Settings" / "external"
    flex = Path(os.environ.get("OSF_FLEX_ROOT", default_tools / "flex"))
    jdk = Path(os.environ.get("OSF_JDK_ROOT", default_tools / "temurin8"))
    compiler = flex / "bin/mxmlc.bat"
    player = flex / "frameworks/libs/player/10.3/playerglobal.swc"
    java = jdk / "bin/java.exe"
    return compiler, player, jdk


def build(output: Path, force: bool = False) -> list[Path]:
    compiler, player, jdk = resolve_toolchain()
    java = jdk / "bin/java.exe"
    if not all(path.is_file() for path in (java, player, compiler)):
        sys.exit(
            "Flex SDK / Temurin JDK 8 not found. Set OSF_FLEX_ROOT and OSF_JDK_ROOT "
            "(or place them under '../OSF Settings/external/{flex,temurin8}')."
        )
    output.mkdir(parents=True, exist_ok=True)
    newest = max(p.stat().st_mtime_ns for p in [Path(__file__), compiler, java, player, *SOURCE.glob("*.as")])
    built: list[Path] = []
    for suffix, large in (("", "false"), ("_LRG", "true")):
        movie = output / f"{MENU}{suffix}.swf"
        if not force and movie.exists() and movie.stat().st_mtime_ns >= newest:
            built.append(movie)
            continue
        raw = movie.with_suffix(".raw.swf")
        subprocess.run(
            [
                str(compiler),
                "-load-config=",
                "-target-player=10.3",
                "-swf-version=12",
                f"-external-library-path+={player}",
                "-use-network=false",
                "-debug=false",
                "-optimize=true",
                f"-define=CONFIG::largeText,{large}",
                f"-output={raw}",
                str(SOURCE / f"{MENU}.as"),
            ],
            env={**os.environ, "JAVA_HOME": str(jdk)},
            check=True,
        )
        raw.write_bytes(link_movie(raw.read_bytes(), suffix))
        raw.replace(movie)
        built.append(movie)
    return built


def main() -> int:
    force = "--force" in sys.argv[1:]
    positional = [a for a in sys.argv[1:] if not a.startswith("--")]
    output = Path(positional[0]).resolve() if positional else (ROOT / "build" / "Interface")
    movies = build(output, force=force)
    for m in movies:
        data = m.read_bytes()
        assert data[:3] == b"FWS" and len(data) == int.from_bytes(data[4:8], "little")
        print(f"Built {m} ({len(data)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
