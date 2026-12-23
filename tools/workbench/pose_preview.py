"""Bundle the shared joint renderer with local replay data for offline inspection."""
import json
from pathlib import Path


def write_pair(out, script, data, title, leg, caption):
    template = Path(script).with_name("preview.html").read_text(encoding="utf-8")
    renderer = Path(__file__).with_name("pose-view.js").read_text(encoding="utf-8")
    tracks = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    fragment = template.replace("__POSE_VIEW__", renderer).replace("__OSF_TRACKS__", tracks)
    (out / "comparison.fragment.html").write_text(fragment, encoding="utf-8")
    shell = Path(__file__).with_name("pose-shell.html").read_text(encoding="utf-8")
    shell = shell.replace("__TITLE__", title).replace("__LEG__", leg).replace("__CAPTION__", caption)
    (out / "comparison.html").write_text(shell.replace("<!--preview-->", fragment), encoding="utf-8")
