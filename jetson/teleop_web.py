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
SETTINGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "settings.json")


# --------------------------------------------------------------------------------------------- settings
# What the page can change. Saved settings are the next run's defaults; a flag on the command line still wins.

REC_SIZES = [[3840, 2160], [1920, 1080], [1280, 720]]
PREV_SIZES = [[1920, 1080], [1280, 720], [960, 540], [640, 360]]
CAMERA_KEYS = ("fps", "record_size", "preview_size", "preview_quality", "bitrate", "depth", "depth_fps")


def max_fps(record_size) -> int:
    """The OAK's colour camera and H.264 encoder: 30 fps at 4K, 60 at 1080p and below."""
    return 30 if record_size[0] > 1920 else 60


def _num(kind, lo, hi):
    def clean(v):
        v = kind(v)
        if not lo <= v <= hi:
            raise ValueError(f"must be {lo}–{hi}")
        return v
    return clean


def _size(choices):
    def clean(v):
        v = [int(v[0]), int(v[1])]
        if v not in choices:
            raise ValueError("not a supported size")
        return v
    return clean


def _folder(v):
    v = str(v).strip()
    if not v:
        raise ValueError("can't be empty")
    return v


EDITABLE = {
    "fps": _num(float, 1, 60),
    "record_size": _size(REC_SIZES),
    "preview_size": _size(PREV_SIZES),
    "preview_quality": _num(int, 30, 95),
    "bitrate": _num(int, 2000, 50000),
    "depth": bool,
    "depth_fps": _num(float, 1, 30),
    "speed": _num(float, 0.05, 1.0),
    "turn": _num(float, 0.1, 2.0),
    "rate": _num(float, 5, 50),
    "client_timeout": _num(float, 0.2, 2.0),
    "tel_hz": _num(int, 1, 50),
    "record": bool,
    "no_camera": bool,
    "out": _folder,
}


def load_settings(path: str) -> tuple:
    """The saved settings that are still valid, and a list of problems with the rest."""
    try:
        with open(path) as f:
            raw = json.load(f)
    except FileNotFoundError:
        return {}, []
    except (OSError, ValueError) as e:
        return {}, [f"{path}: {e}"]
    good, bad = {}, []
    for k, v in raw.items() if isinstance(raw, dict) else []:
        if k not in EDITABLE:
            continue
        try:
            good[k] = EDITABLE[k](v)
        except (TypeError, ValueError, IndexError) as e:
            bad.append(f"{k}: {e}")
    return good, bad


def save_settings(path: str, args) -> None:
    data = {k: getattr(args, k) for k in EDITABLE}
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)  # never a half-written file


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
                rrb.Horizontal(
                    rrb.Spatial2DView(origin="depth", name="Depth"),
                    rrb.Spatial3DView(origin="depth", name="Depth 3D"),
                ),
                rrb.TextLogView(origin="log", name="Log"),
                row_shares=[4, 3, 1],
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
        self.restart_req = False
        import multiprocessing as mp
        self.ctx = mp.get_context("spawn")  # a clean interpreter: no threads or locks copied from this one
        self.view_ev = self.ctx.Event()  # set while some browser is watching: the child sends previews only then
        self.rec_ev = self.ctx.Event()   # set while recording: the child encodes and sends depth only then
        # recording state, only touched by the manager thread
        self.video_path = None    # the recording the video is going into
        self.wait_key = True      # a recording starts at a keyframe, or the video can't be decoded
        self.video_frames = 0
        self.depth_path = None    # the recording the depth is going into
        self.depth_frames = 0
        rec.set_static("camera/rgb", rr.VideoStream(codec=rr.VideoCodec.H264))
        threading.Thread(target=self._manage, daemon=True, name="camera").start()

    # ---- settings ladder

    def profiles(self) -> list:
        """Camera settings, heaviest first. If the OAK crashes running one, the next is tried."""
        a = self.a
        rec, prev, fps, q = list(a.record_size), list(a.preview_size), a.fps, a.preview_quality
        d = dict(depth=a.depth, depth_fps=a.depth_fps)
        dslow = dict(depth=a.depth, depth_fps=min(a.depth_fps, 10))
        small = [min(prev[0], 1280), min(prev[1], 720)]
        out = [dict(rec=rec, prev=prev, fps=fps, q=q, why="as set", **d)]
        if small != prev:
            out.append(dict(rec=rec, prev=small, fps=fps, q=min(q, 70), why="720p view", **d))
        if fps > 15:
            out.append(dict(rec=rec, prev=small, fps=15, q=min(q, 70), why="720p view, 15 fps", **dslow))
        if rec[0] > 1920:
            out.append(dict(rec=[1920, 1080], prev=small, fps=min(fps, 15), q=min(q, 70),
                            why="1080p recording, 720p view, 15 fps", **dslow))
        if a.depth:  # last resort: drop the stereo pair, the biggest extra load on the OAK
            last = dict(out[-1])
            last.update(depth=False, why=last["why"] + ", no depth")
            out.append(last)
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
        """Asks the camera thread to restart the camera: only that thread touches the child process."""
        self.level = 0
        self.enabled = True
        self.restart_req = True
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
        self.proc = ctx.Process(target=target, args=(self.profile, self.a.bitrate, self.q, self.stop_ev, self.view_ev, self.rec_ev),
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
            self.restart_req = False
            self._spawn()
            started, frames, err = time.monotonic(), 0, None
            while self.running and self.enabled and not self.restart_req:
                if (self.preview.viewers > 0) != self.view_ev.is_set():
                    (self.view_ev.set if self.preview.viewers > 0 else self.view_ev.clear)()
                if self.rec.active != self.rec_ev.is_set():
                    (self.rec_ev.set if self.rec.active else self.rec_ev.clear)()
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
                elif kind == "depth":
                    self.on_depth(msg[1], msg[2])
                elif kind == "calib":
                    self.on_calib(msg[1], msg[2], msg[3])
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
            self._kill()
            if not self.running or not self.enabled or self.restart_req:  # switched off or restarted from the page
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

    def on_depth(self, png: bytes, t: float) -> None:
        """One 16-bit PNG depth frame (mm), aligned to the colour camera. Written only while recording."""
        if not self.rec.active:
            return
        if self.depth_path != self.rec.path:  # a new recording
            self.depth_path, self.depth_frames = self.rec.path, 0
        self.depth_frames += 1
        self.rec.write("depth/image", rr.EncodedDepthImage(png, media_type="image/png", meter=1000.0,
                                                          colormap="turbo", depth_range=[200.0, 8000.0]),
                       t, block=True)

    def on_calib(self, K, size, calib_json: str) -> None:
        """The depth image's pinhole (so Rerun can show it in 3D) and the OAK's calibration, in every recording."""
        self.rec.set_static("depth", rr.Pinhole(image_from_camera=K, resolution=size,
                                                camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.3))
        if calib_json:
            self.rec.set_static("calibration", rr.TextDocument(calib_json, media_type="text/plain"))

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
        nxt = time.monotonic()
        while self.running:
            period = 1 / self.a.rate  # can be changed from the page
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
        self.settings_seq = 0  # bumped on every change, so pages know to refresh their settings form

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
                "kbps": self.a.bitrate,
                "depth": (self.cam.profile or {}).get("depth", self.a.depth),
                "depth_fps": (self.cam.profile or {}).get("depth_fps", self.a.depth_fps)},
            "rec": {"active": rec.active, "saving": rec.saving, "path": rec.path, "outdir": rec.outdir,
                    "secs": time.monotonic() - rec.started if rec.active else 0, "mb": round(size, 1),
                    "markers": rec.markers, "dropped": rec.dropped, "queue": rec.q.qsize(), "qmax": rec.QUEUE,
                    "video": self.cam.video_frames if rec.active else 0,
                    "depth": self.cam.depth_frames if rec.active and self.cam.depth_path == rec.path else 0},
            "clients": len(self.sockets),
            "settings": {"v": {k: getattr(self.a, k) for k in EDITABLE}, "seq": self.settings_seq,
                         "file": self.a.settings, "max_fps": max_fps(self.a.record_size),
                         "rec_sizes": REC_SIZES, "prev_sizes": PREV_SIZES},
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

    def save(self) -> bool:
        try:
            save_settings(self.a.settings, self.a)
            return True
        except OSError as e:
            self.log(f"Couldn't save settings to {self.a.settings}: {e}", "e")
            return False

    def apply_settings(self, new: dict) -> tuple:
        """Settings from the page: check them all, then apply, save, and restart the camera if its settings changed."""
        if not isinstance(new, dict):
            return False, "bad request"
        changed, errors = {}, []
        for k, raw in new.items():
            if k not in EDITABLE:
                continue
            try:
                val = EDITABLE[k](raw)
            except (TypeError, ValueError, IndexError) as e:
                errors.append(f"{k.replace('_', ' ')}: {e}")
                continue
            if getattr(self.a, k) != val:
                changed[k] = val
        if errors:
            return False, "; ".join(errors)
        size = changed.get("record_size", self.a.record_size)
        fps = changed.get("fps", self.a.fps)
        if fps > max_fps(size):
            return False, f"fps: at most {max_fps(size)} when recording {size[0]}×{size[1]}"
        for k, v in changed.items():
            setattr(self.a, k, v)
        if "speed" in changed:
            self.drive.speed = self.a.speed
        if "tel_hz" in changed:
            self.rover.tel_hz = self.a.tel_hz
            self.rover.send({"t": "hello", "stream": self.a.tel_hz})
        if "out" in changed:
            self.rec.outdir = os.path.expanduser(self.a.out)  # the recording in progress stays where it is
        self.settings_seq += 1
        saved = self.save()
        cam_changed = [k for k in CAMERA_KEYS if k in changed]
        if cam_changed and self.cam.enabled:
            self.cam.restart()  # new settings, from the top of the fallback ladder
        text = ("nothing changed" if not changed else "changed " + ", ".join(k.replace("_", " ") for k in changed))
        text += f" · saved to {self.a.settings}" if saved else " · NOT saved (see the log)"
        if cam_changed and self.cam.enabled:
            text += " · camera restarting"
        if changed:
            self.log("Settings: " + text)
        return True, text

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
            if d.speed != self.a.speed:  # remembered for next time
                self.a.speed = d.speed
                self.settings_seq += 1
                self.save()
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
                elif t == "settings":
                    ok, text = self.apply_settings(m.get("v") or {})
                    await ws.send_str(json.dumps({"t": "settings", "ok": ok, "text": text}))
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
    ap.add_argument("--depth", action=argparse.BooleanOptionalAction, default=True,
                    help="record stereo depth, aligned to the colour camera (default on; --no-depth to skip)")
    ap.add_argument("--depth-fps", type=float, default=15, help="depth frame rate (default 15)")
    ap.add_argument("--preview-quality", type=int, default=75, help="browser feed JPEG quality (default 75)")
    ap.add_argument("--settings", default=SETTINGS,
                    help="settings file: what the page saves, used as the defaults here (default: settings.json "
                         "next to this script). A flag given on the command line still wins.")
    pre, _ = ap.parse_known_args()
    saved, problems = load_settings(os.path.expanduser(pre.settings))
    ap.set_defaults(**saved)
    args = ap.parse_args()
    args.settings = os.path.expanduser(args.settings)
    if args.fps > max_fps(args.record_size):
        problems.append(f"fps {args.fps:g} is more than the camera can do at {args.record_size[0]}×"
                        f"{args.record_size[1]}: using {max_fps(args.record_size)}")
        args.fps = max_fps(args.record_size)

    log = WebLog()
    if saved:
        log(f"Settings loaded from {args.settings}")
    for p in problems:
        log(f"Settings: {p}", "w")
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
