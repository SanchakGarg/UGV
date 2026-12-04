"""A pretend rover for working on the web interface without hardware.

Serves web/ and speaks the same WebSocket protocol as the firmware, with made-up telemetry.

    pip install aiohttp
    python tools/mock_rover.py            # then open http://localhost:8080
"""

import asyncio
import json
import math
import os
import random
import sys
import time

from aiohttp import WSMsgType, web

WEB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web")
T0 = time.time()

cfg = {
    "name": "tink",
    "wifi": {"nets": [{"ssid": "HomeHub", "lock": True}], "ap_ssid": "Tink", "ap_lock": False, "timeout": 12},
    "ctrl": {"src": "any", "timeout": 500, "max": 1, "ramp": 4, "decel": 3, "brake_duty": 0.1, "brake_ms": 0,
             "fs": "brake", "turn": 0.7},
    "mot": {"freq": 20000, "inv": [False] * 4, "side": [0, 1, 0, 1], "en": [True] * 4,
            "apv": 28.9, "trip": 25, "fault_v": 1.3, "deadband": 0.02},
    "port": {"mode": "uart", "baud": 115200, "can_kbps": 500, "i2c_addr": 66, "can_cmd": 256, "can_tel": 384, "tel_hz": 10},
    "io35": "off",
    "imu": {"en": True, "rot": 0, "z": 1},
    "pwr": {"en": True, "addr": 64, "shunt": 0.1, "vmin": 9.9, "vmax": 12.6},
    "led": {"n": [16, 16], "br": 60, "fx": "status", "color": "#ff8a00"},
}
state = {"arm": False, "es": False, "why": "", "target": [0.0] * 4, "duty": [0.0] * 4, "last": 0.0, "src": "", "io": 0}
clients = set()


def merge(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            merge(dst[k], v)
        elif k == "ap_pass":
            dst["ap_lock"] = bool(v)
        else:
            dst[k] = v


def telemetry():
    t = time.time() - T0
    yaw, roll, pitch = t * 0.4, math.sin(t * 0.9) * 0.25, math.sin(t * 0.6) * 0.18
    cy, sy, cr, sr, cp, sp = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(roll / 2), math.sin(roll / 2),
                              math.cos(pitch / 2), math.sin(pitch / 2))
    q = [cr * cp * cy + sr * sp * sy, cr * sp * cy + sr * cp * sy, sr * cp * cy - cr * sp * sy, cr * cp * sy - sr * sp * cy]
    duty = state["duty"]
    amps = [abs(d) * 6 + random.uniform(0, 0.08) for d in duty]
    st = [2 if abs(d) > 0.02 else (6 if state["arm"] else 1) for d in duty]
    if state["arm"] and abs(duty[3]) > 0.25:
        st[3], amps[3] = 3, 0.01  # pretend M4 is unplugged
    v = 11.8 - sum(amps) * 0.03 + math.sin(t) * 0.02
    a = sum(amps) + 0.35
    return {
        "t": "tel", "up": int(t * 1000), "arm": state["arm"], "en": state["arm"], "es": state["es"], "why": state["why"],
        "fs": state["arm"] and time.time() - state["last"] > 0.5, "src": state["src"], "lock": cfg["ctrl"]["src"],
        "m": {"t": state["target"], "d": [round(d, 2) for d in duty], "a": [round(x, 2) for x in amps],
              "v": [round(x / cfg["mot"]["apv"], 3) for x in amps], "s": st},
        "imu": {"ok": True, "q": [round(x, 4) for x in q],
                "e": [round(math.degrees(yaw) % 360, 1), round(math.degrees(roll), 1), round(math.degrees(pitch), 1)],
                "g": [round(math.cos(t * 0.9) * 13, 1), round(math.cos(t * 0.6) * 6, 1), 22.9],
                "a": [0.1, 0.2, 9.8], "l": [round(random.gauss(0, 0.15), 2) for _ in range(3)],
                "m": [round(22 * math.cos(yaw), 1), round(-22 * math.sin(yaw), 1), -40.2],
                "cal": [3, 3, 2, 3], "tc": 31, "hz": 50, "addr": 40, "cs": True},
        "pw": {"ok": True, "v": round(v, 2), "a": round(a, 2), "w": round(v * a, 1), "wh": round(t / 400, 2),
               "ah": round(t / 4800, 3), "pct": int((v - 9.9) / 2.7 * 100)},
        "net": {"state": "online", "ssid": "HomeHub", "ip": "192.168.1.42", "rssi": -58, "host": "tink.local"},
        "port": {"mode": cfg["port"]["mode"], "st": "UART 115200 baud", "rx": 0, "tx": 0, "err": 0},
        "io": -1 if cfg["io35"] == "off" else state["io"],
        "sys": {"heap": 201344, "hz": 998, "gap": 3, "ct": 41.5, "ws": len(clients),
                "ctl": {"hz": 1000, "max": 140, "gap": 1060}},
    }


async def ticker():
    while True:
        dt = 0.05
        if state["arm"] and time.time() - state["last"] > cfg["ctrl"]["timeout"] / 1000:
            state["target"] = [0.0] * 4
        for i in range(4):
            tgt = state["target"][i] * cfg["ctrl"]["max"] if state["arm"] else 0
            d = state["duty"][i]
            if d != 0 and (tgt * d <= 0 or abs(tgt) < abs(d)):  # slowing: decel ramp, then brake
                floor = abs(tgt) if tgt * d > 0 else 0
                mag = max(abs(d) - cfg["ctrl"]["decel"] * dt, floor)
                if floor == 0 and mag <= cfg["ctrl"]["brake_duty"]:
                    mag = 0
                state["duty"][i] = math.copysign(mag, d)
            else:
                step = cfg["ctrl"]["ramp"] * dt
                state["duty"][i] = min(d + step, tgt) if d < tgt else max(d - step, tgt)
        msg = json.dumps(telemetry())
        for ws in list(clients):
            try:
                await ws.send_str(msg)
            except Exception:
                clients.discard(ws)
        await asyncio.sleep(dt)


async def reply(ws, o):
    await ws.send_str(json.dumps(o))


async def broadcast(o):
    for ws in list(clients):
        await reply(ws, o)


async def handle(ws, m):
    t = m.get("t")
    if t == "hello":
        await reply(ws, {"t": "info", "fw": "1.0.0-mock", "board": "UGV Controller (Glyph ESP32-S3)", "chip": "ESP32-S3",
                         "rev": 0, "mac": "34:85:18:00:00:01", "flash": 4194304, "built": "mock", "link": "web", "cfg": cfg})
        await reply(ws, {"t": "log", "l": "i", "ms": 1200, "msg": "Joined \"HomeHub\": http://192.168.1.42 or http://tink.local"})
    elif t == "ping":
        await reply(ws, {"t": "pong", "id": m.get("id")})
    elif t == "arm":
        state.update(arm=True, es=False, why="", last=time.time())
    elif t == "disarm":
        state["arm"] = False
    elif t == "estop":
        state.update(arm=False, es=True, why="Stop pressed (web)", target=[0.0] * 4)
    elif t in ("drive", "tank", "motors"):
        state["last"], state["src"] = time.time(), "web"
        if t == "drive":
            y, x = m.get("y", 0), m.get("x", 0) * cfg["ctrl"]["turn"]
            l, r = y + x, y - x
        elif t == "tank":
            l, r = m.get("l", 0), m.get("r", 0)
        if t == "motors":
            state["target"] = list(m.get("d", [0] * 4))
        else:
            state["target"] = [r if cfg["mot"]["side"][i] else l for i in range(4)]
    elif t == "cfg":
        if "set" in m:
            merge(cfg, m["set"])
            await broadcast({"t": "cfg", "cfg": cfg})
        else:
            await reply(ws, {"t": "cfg", "cfg": cfg})
    elif t == "wifi_scan":
        await asyncio.sleep(1.2)
        await reply(ws, {"t": "wifi_scan", "nets": [
            {"ssid": "HomeHub", "rssi": -52, "ch": 6, "lock": True, "saved": True},
            {"ssid": "Makerspace", "rssi": -64, "ch": 11, "lock": True, "saved": False},
            {"ssid": "Guest", "rssi": -79, "ch": 1, "lock": False, "saved": False}]})
    elif t == "i2c_scan":
        await asyncio.sleep(0.3)
        await reply(ws, {"t": "i2c_scan", "found": [0x28, 0x40]})
    elif t == "probe":
        await asyncio.sleep(0.35)
        await broadcast({"t": "probe", "m": m.get("m", 0), "ok": m.get("m") != 3, "amps": 1.3 if m.get("m") != 3 else 0})
    elif t == "cli":
        await reply(ws, {"t": "cli", "out": f"(mock) {m.get('line')}"})
    elif t == "can_send":
        await reply(ws, {"t": "ack", "of": t, "ok": False, "msg": "The expansion port is not in CAN mode"})
    elif t == "io":
        state["io"] = int(m.get("v", 0))


async def ws_handler(request):
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    clients.add(ws)
    try:
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try:
                    await handle(ws, json.loads(msg.data))
                except json.JSONDecodeError:
                    pass
    finally:
        clients.discard(ws)
    return ws


async def index(_):
    return web.FileResponse(os.path.join(WEB, "index.html"))


async def ota(request):
    """Pretend firmware update: read the upload, check it looks like an ESP32 image, report the size."""
    size, first = 0, b""
    async for part in (await request.multipart()):
        while chunk := await part.read_chunk():
            first = first or chunk[:1]
            size += len(chunk)
    headers = {"Access-Control-Allow-Origin": "*"}
    if first != b"\xe9":
        return web.json_response({"ok": False, "error": "Not an ESP32 firmware image"}, status=400, headers=headers)
    state.update(arm=False)
    await broadcast({"t": "log", "l": "i", "ms": 0, "msg": f"Firmware update written ({size} bytes), restarting"})
    return web.json_response({"ok": True}, headers=headers)


async def main(port):
    app = web.Application(client_max_size=4 * 1024 * 1024)
    app.router.add_get("/ws", ws_handler)
    app.router.add_post("/api/ota", ota)
    app.router.add_get("/", index)
    app.router.add_static("/", WEB)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "0.0.0.0", port).start()
    print(f"Mock rover on http://localhost:{port}")
    await ticker()


if __name__ == "__main__":
    asyncio.run(main(int(sys.argv[1]) if len(sys.argv) > 1 else 8080))
