"""Serve one independent, fixed-step preview per local browser tab."""
import argparse
import asyncio
import json
import math
from pathlib import Path
import sys

from player import Assets, BUILD, Player, INPUT, LIGHT, POWER, MOVING, RECOIL, DRAWN, FEEL, STEP, start

sys.path.insert(0, str(BUILD / "packages"))
from aiohttp import web, WSMsgType

PAGE = Path(__file__).parent
THREE = BUILD / "node_modules/three/build"


def inputs(data, modes):
    if not data or len(data) > INPUT.size * 12 or len(data) % INPUT.size:
        return False
    for dt, x, y, yaw, pitch, flags in INPUT.iter_unpack(data):
        if not math.isclose(dt, STEP, rel_tol=1e-6) or not math.hypot(x, y) <= 1.001:
            return False
        if not abs(yaw) <= math.tau or not abs(pitch) <= 1.5:
            return False
        if (flags & ~(DRAWN | LIGHT | POWER | MOVING | RECOIL | 15)) not in modes:
            return False
    return True


def feel(text):
    try:
        values = json.loads(text)
    except ValueError:
        return None
    count = FEEL.size // 4
    if not isinstance(values, list) or len(values) != count:
        return None
    return values if all(type(value) in (int, float) and 0 <= value <= 1000 for value in values) else None


def arena(assets, port):
    files = {"/": PAGE / "index.html", "/suit": assets.body()}
    for name in ("arena.css", "arena.js", "stage.js"):
        files["/" + name] = PAGE / name
    for name in ("three.module.js", "three.core.js"):
        files["/" + name] = THREE / name

    @web.middleware
    async def local(request, handler):
        host = f"127.0.0.1:{port}"
        if request.host != host or request.headers.get("Origin", f"http://{host}") != f"http://{host}":
            raise web.HTTPForbidden()
        return await handler(request)

    async def page(request):
        if request.path not in files:
            raise web.HTTPNotFound()
        return web.FileResponse(files[request.path], headers={"Cache-Control": "no-cache",
                                                           "Cross-Origin-Resource-Policy": "same-origin"})

    async def play(request):
        ws = web.WebSocketResponse(max_msg_size=512, compress=False, heartbeat=20)
        await ws.prepare(request)
        player = await asyncio.to_thread(Player, assets)
        try:
            info = player.about
            await ws.send_json(dict(joints=len(info["joints"]), step=STEP, size=player.size,
                                    **{key: info[key] for key in ("modes", "strikes", "dummies", "source", "combo", "blade")}))
            resets = {f"{key}{mode}": (mode, key == "T") for mode in player.modes for key in "RT"}
            async for msg in ws:
                if msg.type == WSMsgType.TEXT and msg.data[:1] == "F" and (values := feel(msg.data[1:])):
                    player.tune(values)
                    continue
                reset = msg.type == WSMsgType.TEXT and msg.data in resets
                if reset:
                    batch = start(*resets[msg.data])
                elif msg.type == WSMsgType.BINARY and inputs(msg.data, player.modes):
                    batch = msg.data
                else:
                    await ws.close(code=1008, message=b"Invalid arena input")
                    break
                data = await asyncio.to_thread(player.step, batch, reset)
                await ws.send_bytes(data[-player.size:] if reset else data)
        finally:
            await asyncio.to_thread(player.close)
        return ws

    app = web.Application(middlewares=[local])
    app.router.add_get("/play", play)
    app.router.add_get("/{name:.*}", page)
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18761)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--meshes", type=Path, help="Genesis Lightsaber Moveset Meshes folder")
    source.add_argument("--slashes", type=Path, help="Use an existing exported moveset")
    args = parser.parse_args()
    web.run_app(arena(Assets(args.meshes, args.slashes), args.port), host="127.0.0.1", port=args.port,
                access_log=None)
