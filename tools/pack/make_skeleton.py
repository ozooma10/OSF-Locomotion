"""Write the bare player rig: bones and a still pose, no animation data.

skeleton.glb keeps the game's Z-up axes for the pack tool. rig.glb is the same
skeleton turned to glTF's Y-up, so it stands upright when imported in Blender.

Usage: make_skeleton.py <any built-in clip.glb> <output folder>
"""
import json
import math
from pathlib import Path
import struct
import sys


def skeleton_glb(clip: bytes, upright: bool) -> bytes:
    size = struct.unpack_from("<I", clip, 12)[0]
    source = json.loads(clip[20:20 + size])
    nodes = source["nodes"]
    parent = {child: i for i, node in enumerate(nodes) for child in node.get("children", [])}
    # Built-in clips animate exactly the bones that Locomotion drives.
    keep = set()
    for channel in source["animations"][0]["channels"]:
        bone = channel["target"]["node"]
        while bone is not None:
            keep.add(bone)
            bone = parent.get(bone)
    index = {old: new for new, old in enumerate(sorted(keep))}
    bones = []
    for old in sorted(keep):
        bone = {key: nodes[old][key] for key in ("name", "translation", "rotation")}
        children = [index[child] for child in nodes[old].get("children", []) if child in keep]
        if children:
            bone["children"] = children
        bones.append(bone)
    roots = [index[old] for old in sorted(keep) if old not in parent]
    if upright:
        for root in roots:
            bones[root]["rotation"] = [-math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    com = next(i for i, bone in enumerate(bones) if bone["name"] == "COM")

    data = struct.pack("<2f", 0, 1) + struct.pack("<3f", *bones[com]["translation"]) * 2
    document = {
        "asset": {"version": "2.0", "generator": "OSF Locomotion skeleton"},
        "scene": 0,
        "scenes": [{"nodes": roots}],
        "nodes": bones,
        "skins": [{"joints": list(range(len(bones)))}],
        "buffers": [{"byteLength": len(data)}],
        "bufferViews": [{"buffer": 0, "byteLength": 8}, {"buffer": 0, "byteOffset": 8, "byteLength": 24}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": 2, "type": "SCALAR", "min": [0], "max": [1]},
            {"bufferView": 1, "componentType": 5126, "count": 2, "type": "VEC3"},
        ],
        "animations": [{
            "name": "Rest",
            "samplers": [{"input": 0, "output": 1}],
            "channels": [{"sampler": 0, "target": {"node": com, "path": "translation"}}],
        }],
    }
    text = json.dumps(document, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    return (struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(data)) +
            struct.pack("<I4s", len(text), b"JSON") + text +
            struct.pack("<I4s", len(data), b"BIN\0") + data)


if __name__ == "__main__":
    source, output = Path(sys.argv[1]).read_bytes(), Path(sys.argv[2])
    (output / "skeleton.glb").write_bytes(skeleton_glb(source, upright=False))
    (output / "rig.glb").write_bytes(skeleton_glb(source, upright=True))
