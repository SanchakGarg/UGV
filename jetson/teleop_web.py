"""Web version of teleop.py: drive the UGV and record it from a browser.

    python teleop_web.py                       # then open http://<jetson>:8000 (or http://localhost:8000)
    python teleop_web.py --record              # start recording straight away
    python teleop_web.py --no-camera           # start with the camera off (turn it on from the page)

Same panels and keys as the terminal version, plus the live colour feed. Browsers report real key presses and
releases, so driving follows the keys exactly, even over Wi-Fi: no terminal or SSH in between.

Camera: the OAK's colour sensor runs two outputs at once, and the OAK's own hardware encoders do all the video work:
  - 4K (3840x2160) -> H.264 encoder -> written as is into the .rrd recording
  - 1080p          -> JPEG encoder  -> passed on to the browser
The Jetson never decodes or re-encodes a frame. Every browser only ever gets the newest JPEG, so a slow link drops
frames instead of queueing them, and the recording runs on its own thread: neither can hold up the other or driving.

A recording (`r`) holds, on one wall-clock timeline "time":
  camera/rgb      4K H.264 video (rr.VideoStream)
  rover/*         drive command, motor target / duty / current, IMU, battery, arm state (as in teleop.py)
  world/rover     orientation from the board's BNO055
  log             board log, acks, key presses, markers
"""
import argparse
import asyncio
import collections
import json
import os
import queue
import re
import shutil
import signal
import socket
import subprocess
import threading
import time
from datetime import datetime

import rerun as rr
import rerun.blueprint as rrb
from aiohttp import WSMsgType, web

import teleop as T

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


# --------------------------------------------------------------------------------------------- log with sequence

class WebLog(T.Log):
    """The terminal version's log, numbered so each browser can ask for what it hasn't seen."""

    def __init__(self):
        super().__init__()
        self.seq = 0
        self.items = collections.deque(maxlen=200)  # (seq, time, level, text)

    def __call__(self, msg: str, level: str = "i"):
        self.seq += 1
        self.items.append((self.seq, time.strftime("%H:%M:%S"), level, msg))
        super().__call__(msg, level)

    def since(self, seq: int) -> list:
        return [i for i in list(self.items) if i[0] > seq]


def layout() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(origin="camera/rgb", name="RGB 4K"),
                rrb.TextLogView(origin="log", name="Log"),
                row_shares=[4, 1],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(origin="rover/cmd", name="Command"),
                rrb.TimeSeriesView(origin="rover/motors/duty", name="Duty"),
                rrb.TimeSeriesView(origin="rover/motors/amps", name="Motor current (A)"),
                rrb.TimeSeriesView(origin="rover/imu/euler", name="Heading / roll / pitch (°)"),
                rrb.TimeSeriesView(origin="rover/power", name="Battery"),
            ),
            column_shares=[3, 1],
        ),
        collapse_panels=True,
    )


# --------------------------------------------------------------------------------------------- camera

class Preview:
    """The newest preview JPEG, handed from the camera thread to the web server's event loop."""

    def __init__(self):
        self.loop = None
        self.jpeg = None
        self.seq = 0
        self.event = None
        self.viewers = 0  # browsers showing the live view; with none, the camera doesn't send previews at all

    def bind(self, loop):
        self.loop = loop
        self.event = asyncio.Event()

    def publish(self, jpeg: bytes) -> None:  # camera thread
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._set, jpeg)

    def _set(self, jpeg: bytes) -> None:  # event loop
        self.jpeg = jpeg
        self.seq += 1
        ev, self.event = self.event, asyncio.Event()
        ev.set()  # wakes every client waiting for a newer frame


class Camera:
    """The OAK, run in a child process (oak_camera.py), so a camera crash can never take the page or driving down.

    This side keeps the recording logic: 4K frames go into the .rrd only while recording, starting at a keyframe.
    If the child fails or dies soon after starting, the next one gets lighter settings (see profiles()).
    It records whether or not anyone watches; the live view is only produced while a browser shows it.
    The camera can be restarted from the page, and switched on when started with --no-camera."""

    WORKER = os.environ.get("UGV_CAMERA_WORKER", "oak_camera:run")  # tests point this at a software camera

    def __init__(self, args, rec: T.Recorder, log: WebLog, preview: Preview, enabled: bool = True):
        self.a, self.rec, self.log, self.preview = args, rec, log, preview
        self.enabled = enabled
        self.status = "starting" if enabled else "off"
        self.fps = {}
        self.running = True
        self.level = 0            # index into profiles(): how far we have stepped down
        self.profile = self.profiles()[0]
        self.proc = None
        self.stop_ev = None
        self.q = None
        self.wake = threading.Event()
        import multiprocessing as mp
        self.ctx = mp.get_context("spawn")  # a clean interpreter: no threads or locks copied from this one
        self.view_ev = self.ctx.Event()  # set while some browser is watching: the child sends previews only then
        # recording state, only touched by the manager thread
        self.video_path = None    # the recording the video is going into
        self.wait_key = True      # a recording starts at a keyframe, or the video can't be decoded
        self.video_frames = 0
        rec.set_static("camera/rgb", rr.VideoStream(codec=rr.VideoCodec.H264))
        threading.Thread(target=self._manage, daemon=True, name="camera").start()

    # ---- settings ladder

    def profiles(self) -> list:
        """Camera settings, heaviest first. If the OAK crashes running one, the next is tried."""
        a = self.a
        rec, prev, fps, q = list(a.record_size), list(a.preview_size), a.fps, a.preview_quality
        small = [min(prev[0], 1280), min(prev[1], 720)]
        out = [dict(rec=rec, prev=prev, fps=fps, q=q, why="as set")]
        if small != prev:
            out.append(dict(rec=rec, prev=small, fps=fps, q=min(q, 70), why="720p view"))
        if fps > 15:
            out.append(dict(rec=rec, prev=small, fps=15, q=min(q, 70), why="720p view, 15 fps"))
        if rec[0] > 1920:
            out.append(dict(rec=[1920, 1080], prev=small, fps=min(fps, 15), q=min(q, 70),
                            why="1080p recording, 720p view, 15 fps"))
        return out

    # ---- control (from the web page)

    def set_enabled(self, on: bool) -> None:
        if on == self.enabled:
            return
        self.enabled = on
        if on:
            self.level = 0
            self.log("Camera on")
        else:
            self.log("Camera off")
        self.wake.set()

    def restart(self) -> None:
        self.level = 0
        self.enabled = True
        self._kill()
        self.log("Camera restarting with the full settings")
        self.wake.set()

    # ---- the child process

    def _spawn(self) -> None:
        import importlib

        ctx = self.ctx
        mod, fn = self.WORKER.split(":")
        target = getattr(importlib.import_module(mod), fn)
        ladder = self.profiles()
        self.profile = ladder[min(self.level, len(ladder) - 1)]
        self.q = ctx.Queue(maxsize=64)
        self.stop_ev = ctx.Event()
        self.proc = ctx.Process(target=target, args=(self.profile, self.a.bitrate, self.q, self.stop_ev, self.view_ev),
                                daemon=True, name="oak-camera")
        self.proc.start()
        self.status = "starting…"
        self.wait_key = True  # a new encoder: its frames can't follow the old one's, so start at its keyframe

    def _kill(self) -> None:
        proc, self.proc = self.proc, None
        if proc is None:
            return
        self.stop_ev.set()
        end = time.monotonic() + 3
        while proc.is_alive() and time.monotonic() < end:
            self._drain()  # the child can't exit while its queue's pipe is full
            proc.join(0.05)
        if proc.is_alive():
            proc.terminate()
            proc.join(2)
        if proc.is_alive():
            proc.kill()
        self.fps = {}

    def _drain(self) -> None:
        try:
            while True:
                self.q.get_nowait()
        except (queue.Empty, OSError, EOFError, ValueError):
            pass

    def _manage(self) -> None:
        while self.running:
            if not self.enabled:
                if self.proc is not None:
                    self._kill()
                self.status = "off"
                self.wake.wait(0.5)
                self.wake.clear()
                continue
            self._spawn()
            started, frames, err = time.monotonic(), 0, None
            while self.running and self.enabled and self.proc is not None:
                if (self.preview.viewers > 0) != self.view_ev.is_set():
                    (self.view_ev.set if self.preview.viewers > 0 else self.view_ev.clear)()
                try:
                    msg = self.q.get(timeout=0.5)
                except queue.Empty:
                    if not self.proc.is_alive():
                        break
                    continue
                kind = msg[0]
                if kind == "video":
                    frames += 1
                    self.on_video(msg[1], msg[2], msg[3])
                elif kind == "preview":
                    self.on_preview(msg[1])
                elif kind == "fps":
                    self.fps = msg[1]
                elif kind == "status":
                    self.status = msg[1]
                elif kind == "log":
                    self.log(msg[1], msg[2])
                elif kind == "error":
                    err = msg[1]
                    break
            proc = self.proc
            if proc is None:  # switched off or restarted from the page
                continue
            self._kill()
            if not self.running or not self.enabled:
                continue
            code = proc.exitcode
            if err:
                why = err
            elif code == -signal.SIGABRT:
                why = "camera crashed (depthai aborted; often the OAK browning out on USB power)"
            elif code:
                why = f"camera process died (exit code {code})"
            else:
                why = "camera stopped"
            self.status = f"error: {why}"
            self.log(f"Camera: {why}", "e")
            ladder = self.profiles()
            if (frames or "crash" in why.lower() or code) and time.monotonic() - started < 60 \
                    and self.level < len(ladder) - 1:
                self.level += 1
                nxt = ladder[self.level]
                self.log(f"Camera: trying lighter settings ({nxt['why']}): record {nxt['rec'][0]}x{nxt['rec'][1]}, "
                         f"view {nxt['prev'][0]}x{nxt['prev'][1]}, {nxt['fps']:g} fps", "w")
            self.wake.wait(3)  # give the OAK time to reboot
            self.wake.clear()
        self._kill()

    def stop(self) -> None:
        self.running = False
        self.wake.set()
        self._kill()

    # ---- frames

    def on_video(self, data: bytes, keyframe: bool, t: float) -> None:
        """One encoded 4K frame. Written only while recording, starting at a keyframe."""
        if not self.rec.active:
            self.video_path = None
            return
        if self.video_path != self.rec.path:  # a new recording: wait for its first keyframe
            self.video_path, self.wait_key, self.video_frames = self.rec.path, True, 0
        if self.wait_key:
            if not keyframe:
                return
            self.wait_key = False
        self.video_frames += 1
        self.rec.write("camera/rgb", rr.VideoStream.from_fields(sample=data, is_keyframe=keyframe), t, block=True)

    def on_preview(self, jpeg: bytes) -> None:
        self.preview.publish(jpeg)


# --------------------------------------------------------------------------------------------- driving

class Drive:
    """Turns the keys held in the browsers into drive commands at a steady rate (its own thread)."""

    def __init__(self, args, rover: T.Rover, rec: T.Recorder, log: WebLog):
        self.a, self.rover, self.rec, self.log = args, rover, rec, log
        self.lock = threading.Lock()
        self.clients = {}            # client id -> (set of held keys, time of its last message)
        self.speed = args.speed
        self.latch = False
        self.latched = (0.0, 0.0)
        self.dir = (0.0, 0.0)
        self.cmd = (0.0, 0.0)
        self.moving_until = 0.0
        self.running = True
        # health, as in the terminal version
        self.last_send = 0.0
        self.was_sending = False
        self.send_gaps = collections.deque()
        self.sends, self.send_rate, self.rate_t = 0, 0.0, time.monotonic()
        self.fs_events = 0
        self.prev_fs = False
        self.thread = threading.Thread(target=self._loop, daemon=True, name="drive")
        self.thread.start()

    def held(self, cid: str, keys: list) -> None:
        now = time.monotonic()
        keys = {k for k in keys if k in T.DRIVE}
        with self.lock:
            before = self.clients.get(cid, (set(), 0))[0]
            self.clients[cid] = (keys, now)
            if self.latch:
                for k in keys - before:  # a newly pressed key sets the latched direction
                    self.latched = T.DRIVE[k]

    def drop(self, cid: str) -> None:
        with self.lock:
            self.clients.pop(cid, None)

    def stop(self) -> None:
        with self.lock:
            self.latched = (0.0, 0.0)
            for cid in self.clients:
                self.clients[cid] = (set(), self.clients[cid][1])

    def worst_gap(self) -> float:
        return max((g for _, g in self.send_gaps), default=0.0)

    def _loop(self):
        period = 1 / self.a.rate
        nxt = time.monotonic()
        while self.running:
            now = time.monotonic()
            with self.lock:
                self._tick(now)
            nxt += period
            if nxt < now:
                nxt = now + period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _tick(self, now: float):
        # A browser that went quiet (closed, asleep, network gone) holds nothing.
        for cid, (keys, t) in list(self.clients.items()):
            if keys and now - t > self.a.client_timeout:
                self.clients[cid] = (set(), t)
        if self.latch:
            self.dir = self.latched
        else:
            held = set().union(*[k for k, _ in self.clients.values()]) if self.clients else set()
            y = sum(T.DRIVE[k][0] for k in held)
            x = sum(T.DRIVE[k][1] for k in held)
            self.dir = (max(-1.0, min(1.0, y)), max(-1.0, min(1.0, x)))
        y = self.dir[0] * self.speed
        x = self.dir[1] * self.speed * self.a.turn
        if y or x:
            self.moving_until = now + 0.3
        sent = False
        if now <= self.moving_until:
            sent = self.rover.send({"t": "drive", "y": round(y, 3), "x": round(x, 3)})
            if sent:
                if self.was_sending:
                    self.send_gaps.append((now, now - self.last_send))
                self.last_send = now
                self.sends += 1
        self.was_sending = sent
        while self.send_gaps and now - self.send_gaps[0][0] > 5.0:
            self.send_gaps.popleft()
        if now - self.rate_t >= 1.0:
            self.send_rate, self.sends, self.rate_t = self.sends / (now - self.rate_t), 0, now
        tel = self.rover.tel
        fs = bool(tel and tel.get("fs"))
        if fs and not self.prev_fs and now - self.last_send < 0.3:
            self.fs_events += 1
            self.log(f"Board failsafe tripped while driving (worst command gap {self.worst_gap() * 1000:.0f} ms)", "w")
        self.prev_fs = fs
        if (y, x) != self.cmd or self.rec.active:
            self.rec.write("rover/cmd", rr.Scalars([y, x]), now)
        self.cmd = (y, x)


# --------------------------------------------------------------------------------------------- web server

class App:
    def __init__(self, args, rover, drive, cam, rec, log, preview):
        self.a, self.rover, self.drive, self.cam, self.rec, self.log, self.preview = \
            args, rover, drive, cam, rec, log, preview
        self.sockets = {}  # ws -> {"id", "log_seq"}
        self.next_id = 0

    # ---- what every browser sees

    def state(self) -> dict:
        r, tel, d, rec = self.rover, self.rover.tel, self.drive, self.rec
        fresh = tel is not None and time.monotonic() - r.tel_t < 1.5
        t = None
        if fresh:
            imu, pw = tel.get("imu") or {}, tel.get("pw") or {}
            t = {k: tel.get(k) for k in ("arm", "es", "why", "fs", "src", "lock")}
            t["m"] = tel.get("m")
            t["imu"] = {"ok": imu.get("ok"), "e": imu.get("e")}
            t["pw"] = {k: pw.get(k) for k in ("ok", "v", "a", "pct")}
        size = 0.0
        if rec.active and rec.path and os.path.exists(rec.path):
            size = os.path.getsize(rec.path) / 1e6
        return {
            "t": "state",
            "rover": {"connected": r.connected, "port": r.port, "hz": round(r.tel_hz_seen, 1), "tel": t},
            "drive": {"cmd": d.cmd, "dir": d.dir, "speed": d.speed, "latch": d.latch,
                      "rate": round(d.send_rate, 1), "gap": round(d.worst_gap() * 1000),
                      "failsafe": d.fs_events, "target": self.a.rate,
                      "drivers": sum(1 for k, _ in d.clients.values() if k)},
            "cam": {
                "on": self.cam.enabled, "status": self.cam.status, "fps": {k: round(v, 1) for k, v in self.cam.fps.items()},
                "target": (self.cam.profile or {}).get("fps", self.a.fps),
                "rec": (self.cam.profile or {}).get("rec", self.a.record_size),
                "prev": (self.cam.profile or {}).get("prev", self.a.preview_size),
                "kbps": self.a.bitrate},
            "rec": {"active": rec.active, "saving": rec.saving, "path": rec.path, "outdir": rec.outdir,
                    "secs": time.monotonic() - rec.started if rec.active else 0, "mb": round(size, 1),
                    "markers": rec.markers, "dropped": rec.dropped, "queue": rec.q.qsize(), "qmax": rec.QUEUE,
                    "video": self.cam.video_frames if rec.active else 0},
            "clients": len(self.sockets),
        }

    async def broadcast(self):
        while True:
            await asyncio.sleep(0.1)
            if not self.sockets:
                continue
            st = self.state()
            for ws, info in list(self.sockets.items()):
                items = self.log.since(info["log_seq"])
                if items:
                    info["log_seq"] = items[-1][0]
                msg = dict(st, log=[i[1:] for i in items])
                try:
                    await ws.send_str(json.dumps(msg, separators=(",", ":")))
                except Exception:
                    pass

    # ---- commands from a browser

    def command(self, k: str, v=None):
        d, rover = self.drive, self.rover
        if k == "stop":
            d.stop()
            rover.send({"t": "stop"})
            self.log("stop")
        elif k == "arm":
            rover.send({"t": "arm"})
            self.log("arm")
        elif k == "disarm":
            d.stop()
            rover.send({"t": "disarm"})
            self.log("disarm")
        elif k == "estop":
            d.stop()
            rover.send({"t": "estop"})
            self.log("EMERGENCY STOP", "w")
        elif k == "speed" and isinstance(v, (int, float)):
            d.speed = max(0.05, min(1.0, round(float(v), 2)))
        elif k == "latch":
            with d.lock:
                d.latch = not d.latch
                d.latched = (0.0, 0.0)
            self.log(f"latch mode {'on' if d.latch else 'off'}")
        elif k == "rec":
            self.rec.toggle()
        elif k == "marker":
            self.rec.marker()
        elif k == "camera":
            if v == "restart":
                self.cam.restart()
            else:
                self.cam.set_enabled(v == "on" if v in ("on", "off") else not self.cam.enabled)

    async def ws(self, request):
        ws = web.WebSocketResponse(heartbeat=5)
        await ws.prepare(request)
        self.next_id += 1
        cid = f"c{self.next_id}"
        self.sockets[ws] = {"id": cid, "log_seq": max(0, self.log.seq - 40)}
        self.log(f"Browser connected ({request.remote})")
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    m = json.loads(msg.data)
                except ValueError:
                    continue
                t = m.get("t")
                if t == "held":
                    self.drive.held(cid, m.get("keys") or [])
                elif t == "cmd":
                    self.command(m.get("k"), m.get("v"))
                elif t == "ping":
                    await ws.send_str(json.dumps({"t": "pong", "ts": m.get("ts")}))
        finally:
            self.sockets.pop(ws, None)
            self.drive.drop(cid)  # its keys are released with it
            self.log(f"Browser disconnected ({request.remote})")
        return ws

    async def video(self, request):
        """multipart MJPEG: each client gets the newest frame whenever it's ready for one, never a backlog."""
        resp = web.StreamResponse(headers={
            "Content-Type": "multipart/x-mixed-replace; boundary=frame",
            "Cache-Control": "no-store", "X-Accel-Buffering": "no"})
        await resp.prepare(request)
        seen = -1
        self.preview.viewers += 1
        try:
            while True:
                pv = self.preview
                if pv.jpeg is None or pv.seq == seen:
                    await pv.event.wait()
                    continue
                seen, jpeg = pv.seq, pv.jpeg
                await resp.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
        except (ConnectionError, asyncio.CancelledError):  # the browser left (or hid its view)
            pass
        finally:
            self.preview.viewers -= 1
        return resp

    # ---- recordings: list and download

    REC_NAME = re.compile(r"^teleop_(\d{8}_\d{6})\.rrd$")  # the only names served: no paths, no other files

    def recordings(self) -> dict:
        d, rec = self.rec.outdir, self.rec
        items = []
        try:
            names = os.listdir(d)
        except FileNotFoundError:
            names = []
        for name in names:
            m = self.REC_NAME.match(name)
            if not m:
                continue
            path = os.path.join(d, name)
            try:
                stt = os.stat(path)
            except OSError:
                continue
            start = datetime.strptime(m.group(1), "%Y%m%d_%H%M%S")
            busy = path == rec.path and (rec.active or rec.saving)
            items.append({"name": name, "start": start.isoformat(), "bytes": stt.st_size,
                          "secs": max(0.0, stt.st_mtime - start.timestamp()), "busy": busy})
        items.sort(key=lambda i: i["start"], reverse=True)
        try:
            du = shutil.disk_usage(d)
            disk = {"free": du.free, "total": du.total}
        except OSError:
            disk = None
        return {"dir": d, "items": items, "disk": disk}

    async def api_recordings(self, request):
        return web.json_response(self.recordings(), headers={"Cache-Control": "no-store"})

    async def download(self, request):
        name = request.match_info["name"]
        if not self.REC_NAME.match(name):
            raise web.HTTPNotFound()
        path = os.path.join(self.rec.outdir, name)
        if not os.path.isfile(path):
            raise web.HTTPNotFound()
        if path == self.rec.path and (self.rec.active or self.rec.saving):
            raise web.HTTPConflict(text="Still recording: stop it first, then download.")
        return web.FileResponse(path, headers={"Content-Disposition": f'attachment; filename="{name}"',
                                               "Content-Type": "application/octet-stream"})

    async def index(self, request):
        return web.FileResponse(os.path.join(WEB, "index.html"), headers={"Cache-Control": "no-cache"})


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0", help="address to serve on (default all)")
    ap.add_argument("--http-port", type=int, default=8000, help="web port (default 8000)")
    ap.add_argument("--port", help="serial port (default: the first Espressif USB device, else /dev/ttyACM*)")
    ap.add_argument("--baud", type=int, default=115200, help="only matters on a real UART such as /dev/ttyTHS1")
    ap.add_argument("--tel-hz", type=int, default=20, help="board telemetry rate (default 20)")
    ap.add_argument("--rate", type=float, default=20, help="drive command rate, Hz (default 20)")
    ap.add_argument("--speed", type=float, default=0.4, help="starting speed, 0-1 (default 0.4)")
    ap.add_argument("--turn", type=float, default=1.0, help="turn input scale, on top of the board's ctrl.turn")
    ap.add_argument("--client-timeout", type=float, default=0.5,
                    help="s without a message from a browser before its keys count as released (default 0.5)")
    ap.add_argument("--out", default="~/ugv_recordings", help="folder for recordings")
    ap.add_argument("--record", action="store_true", help="start recording immediately")
    ap.add_argument("--no-camera", action="store_true", help="start with the camera off (it can be turned on from the page)")
    ap.add_argument("--fps", type=float, default=24, help="camera frame rate (default 24)")
    ap.add_argument("--record-size", type=int, nargs=2, default=[3840, 2160], metavar=("W", "H"),
                    help="recorded resolution (default 3840 2160; width must be a multiple of 32)")
    ap.add_argument("--bitrate", type=int, default=20000, help="4K H.264 bitrate, kbit/s (default 20000)")
    ap.add_argument("--preview-size", type=int, nargs=2, default=[1920, 1080], metavar=("W", "H"),
                    help="browser feed resolution (default 1920 1080)")
    ap.add_argument("--preview-quality", type=int, default=75, help="browser feed JPEG quality (default 75)")
    args = ap.parse_args()

    log = WebLog()
    rec = T.Recorder(args.out, log, layout=layout)
    log.rec = rec
    T.rover_statics(rec)
    rover = T.Rover(args.port, args.baud, args.tel_hz, rec, log)
    drive = Drive(args, rover, rec, log)
    preview = Preview()
    cam = make_camera(args, rec, log, preview, enabled=not args.no_camera)
    app_state = App(args, rover, drive, cam, rec, log, preview)

    async def on_startup(app):
        loop = asyncio.get_running_loop()
        preview.bind(loop)

        def hangup():  # an SSH drop: shut down as cleanly as Ctrl+C (rover stopped, files closed)
            raise web.GracefulExit()

        loop.add_signal_handler(signal.SIGHUP, hangup)
        app["bcast"] = asyncio.create_task(app_state.broadcast())
        if args.record:
            rec.start()

    async def on_shutdown(app):
        drive.running = False
        drive.thread.join(0.5)
        for _ in range(3):
            rover.send({"t": "stop"})
        rover.send({"t": "disarm"})
        rec.stop()
        cam.stop()

    app = web.Application()
    app.router.add_get("/", app_state.index)
    app.router.add_get("/ws", app_state.ws)
    app.router.add_get("/video.mjpg", app_state.video)
    app.router.add_get("/api/recordings", app_state.api_recordings)
    app.router.add_get("/recordings/{name}", app_state.download)
    app.router.add_static("/static/", WEB)
    app.on_startup.append(on_startup)
    app.on_shutdown.append(on_shutdown)
    urls = [f"http://{ip}:{args.http_port}" for ip in local_ips()] or [f"http://<this machine>:{args.http_port}"]
    print("UGV teleop is starting. Open one of these in a browser on the same network:", flush=True)
    for u in urls:
        print("   ", u, flush=True)
    print(f"    (on this machine: http://localhost:{args.http_port})", flush=True)
    log("Open " + "  or  ".join(urls))
    web.run_app(app, host=args.host, port=args.http_port, print=None, handle_signals=True, shutdown_timeout=2)
    os._exit(0)  # depthai can crash during interpreter teardown if its thread is still searching for a camera


def local_ips() -> list:
    """This machine's IPv4 addresses, without loopback and container bridges."""
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
    except Exception:
        out = []
    if not out:
        try:
            out = [i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)]
        except OSError:
            out = []
    seen = []
    for ip in out:
        if ":" in ip or ip.startswith("127.") or ip.startswith("172.17.") or ip in seen:
            continue
        seen.append(ip)
    return seen


def make_camera(args, rec, log, preview, enabled=True):
    return Camera(args, rec, log, preview, enabled)


if __name__ == "__main__":
    main()
