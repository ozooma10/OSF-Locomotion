"""Publish generated assets only after the complete requested set has built."""
from pathlib import Path
import shutil
import sys
import tempfile
import time


def _replace(src: Path, dst: Path) -> None:
    for attempt in range(4):
        try:
            src.replace(dst)
            return
        except PermissionError:
            if attempt == 3:
                raise
            time.sleep(0.05 * (attempt + 1))


def _publish(staged: Path, out: Path, files: list[Path], prune: bool) -> None:
    # Keep unrelated files. Replace the database last so readers never see
    # references to clips we have not finished installing.
    # Keep originals outside the disposable staging tree in case the destination
    # is still locked when we try to roll back.
    backup = Path(tempfile.mkdtemp(dir=out.parent, prefix=f".{out.name}-backup-"))
    installed = []
    try:
        for rel in sorted(files, key=lambda p: p.suffix == ".mmdb"):
            dst = out / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            if dst.exists():
                (backup / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(dst, backup / rel)
            _replace(staged / rel, dst)
            installed.append(rel)
        if prune:
            for old in (out / "clips").glob("*.glb"):
                rel = old.relative_to(out)
                if rel not in files:
                    (backup / rel).parent.mkdir(parents=True, exist_ok=True)
                    _replace(old, backup / rel)
                    installed.append(rel)
    except BaseException as cause:
        failed = []
        for rel in reversed(installed):
            try:
                if (backup / rel).is_file():
                    _replace(backup / rel, out / rel)
                else:
                    (out / rel).unlink(missing_ok=True)
            except OSError:
                failed.append(str(rel))
        if failed:
            raise OSError(f"{cause}. Could not restore {', '.join(failed)}. Backups kept at {backup}") from cause
        shutil.rmtree(backup)
        raise
    shutil.rmtree(backup)


def build_bank(out: Path, required, expected, generate, *, prune=False) -> int:
    missing = [path for path in required if not path.is_file()]
    if missing:
        for path in missing:
            print(f"ERROR: missing {path}", file=sys.stderr)
        return 1

    out = out.resolve()
    try:
        out.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=out.parent, prefix=f".{out.name}-") as tmp:
            staged = Path(tmp) / "new"
            staged.mkdir()
            if generate(staged) != 0:
                return 1
            files = [Path(name) for name in expected]
            for rel in files:
                path = staged / rel
                if not path.is_file() or path.stat().st_size == 0:
                    raise ValueError(f"missing or empty generated asset {rel}")
            _publish(staged, out, files, prune)
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    print(f"Published {len(files)} files to {out}")
    return 0
