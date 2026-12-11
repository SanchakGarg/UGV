"""Web version of teleop.py: drive the UGV and record it from a browser.

    python teleop_web.py                       # then open http://<jetson>:8000 (or http://localhost:8000)
    python teleop_web.py --record              # start recording straight away
    python teleop_web.py --no-camera           # start with the camera off (turn it on from the page)

Same panels and keys as the terminal version, plus the live colour feed. Browsers report real key presses and
releases, so driving follows the keys exactly, even over Wi-Fi: no terminal or SSH in between.

Camera: as little work for the OAK as possible, because every extra job costs it power (and on a weak USB port,
too much makes it brown out and crash):
  - nobody watching and not recording: the camera isn't running at all;
  - watching: one output (2K by default, 4K if set), into the OAK's H.264 encoder. The Jetson repackages those frames for the browser
    (no decoding or re-encoding), and the browser decodes them;
  - recording: the same H.264 stream, written as is into the .rrd, plus stereo depth.
A slow browser skips ahead to the next keyframe instead of queueing, and the recording runs on its own thread:
neither can hold up the other or driving.

Navigation (`n`, or the Nav button on the rover's own page): nav.py runs visual SLAM on a small extra camera stream
plus depth and the OAK's IMU, maps obstacles, plans a path to the point you tap on the map, and drives there. See
nav.py and README.md.

A recording (`r`) holds, on one wall-clock timeline "time":
  camera/rgb      H.264 video, 2K (2560x1440) by default (rr.VideoStream)
  world/rover/camera/depth   stereo depth, 640x360 16-bit mm, aligned to the colour camera; with the camera's
                             pinhole and mount (--cam-xyz), it shows as a point cloud in the 3D view
  calibration     the OAK's calibration
  rover/*         drive command, motor target / duty / current, IMU, battery, arm state (as in teleop.py)
  world/rover     orientation from the board's BNO055
  log             board log, acks, key presses, markers
"""
import argparse
import asyncio
import collections
import io
import json
import os
import queue
import re
import shutil
import signal
import socket
import sys
import subprocess
import threading
import time
from datetime import datetime

import rerun as rr
import rerun.blueprint as rrb
from aiohttp import WSMsgType, web

import nav as N
import teleop as T

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
SETTINGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "settings.json")


# --------------------------------------------------------------------------------------------- the Jetson's load


class SysStats:
    """CPU, GPU, memory, temperature and free disk of this machine, for the page's header. Read from /proc and /sys
    on the Jetson (no tegrastats needed); elsewhere only what the OS offers."""

    GPU_LOAD = ("/sys/devices/gpu.0/load", "/sys/devices/platform/gpu.0/load", "/sys/devices/platform/*.gpu/load",
                "/sys/devices/platform/bus@0/*.gpu/load", "/sys/devices/platform/*/*.gpu/load",
                "/sys/class/devfreq/*.gpu/device/load", "/sys/class/devfreq/*gv11b*/device/load",
                "/sys/class/devfreq/*ga10b*/device/load", "/sys/class/devfreq/*gp10b*/device/load")

    def __init__(self, disk_dir):
        import glob
        self.disk_dir = disk_dir
        self.prev = None
        self.t = 0.0
        self.cache = {}
        self.gpu = next((p for pat in self.GPU_LOAD for p in sorted(glob.glob(pat))), None)
        self.zones = []
        for z in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
            try:
                with open(os.path.join(z, "type")) as f:
                    kind = f.read().strip()
            except OSError:
                continue
            if "pmic" not in kind.lower():  # PMIC-Die reads a fixed 100 °C on Jetsons
                self.zones.append((kind, os.path.join(z, "temp")))

    @staticmethod
    def _read(path):
        with open(path) as f:
            return f.read()

    def _cpu(self):
        try:
            v = [int(x) for x in self._read("/proc/stat").split("\n", 1)[0].split()[1:9]]
        except (OSError, ValueError):
            try:
                return round(min(100.0, os.getloadavg()[0] / (os.cpu_count() or 1) * 100))
            except OSError:
                return None
        idle, total = v[3] + v[4], sum(v)
        prev, self.prev = self.prev, (idle, total)
        if prev is None or total <= prev[1]:
            return None
        return round(100 * (1 - (idle - prev[0]) / (total - prev[1])))

    def get(self) -> dict:
        now = time.monotonic()
        if now - self.t < 1.5:
            return self.cache
        self.t = now
        s = {"cpu": self._cpu()}
        try:
            mi = dict(line.split(":", 1) for line in self._read("/proc/meminfo").splitlines() if ":" in line)
            tot, avail = int(mi["MemTotal"].split()[0]), int(mi["MemAvailable"].split()[0])
            s["mem"] = [round((tot - avail) / 1048576, 1), round(tot / 1048576, 1)]  # GB used, total
        except (OSError, KeyError, ValueError):
            pass
        if self.gpu:
            try:
                s["gpu"] = round(int(self._read(self.gpu).strip()) / 10)  # per mille
            except (OSError, ValueError):
                pass
        temps = {}
        for kind, path in self.zones:
            try:
                temps[kind] = int(self._read(path).strip()) / 1000
            except (OSError, ValueError):
                pass
        if temps:
            hot = max(temps, key=temps.get)
            s["temp"], s["temp_of"] = round(temps[hot]), hot
        try:
            s["disk"] = round(shutil.disk_usage(os.path.expanduser(self.disk_dir)).free / 1e9, 1)
        except OSError:
            pass
        self.cache = s
        return s


# --------------------------------------------------------------------------------------------- settings
# What the page can change. Saved settings are the next run's defaults; a flag on the command line still wins.

REC_SIZES = [[3840, 2160], [2560, 1440], [1920, 1080], [1280, 720]]
CAMERA_KEYS = ("video", "fps", "record_size", "bitrate", "depth", "depth_fps", "depth_preset", "depth_close", "focus",
               "max_exposure", "nav_fps")
DEPTH_PRESETS = ["DEFAULT", "ROBOTICS", "FAST_ACCURACY", "ACCURACY", "FAST_DENSITY", "DENSITY", "HIGH_DETAIL"]


def max_fps(record_size) -> int:
    """The OAK's colour camera and H.264 encoder: 30 fps above 1080p (2K, 4K), 60 at 1080p and below."""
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


def _choice(choices):
    def clean(v):
        if v not in choices:
            raise ValueError("not one of " + ", ".join(choices))
        return v
    return clean


def _focus(v):
    """"calib" (locked where the OAK was calibrated), "auto", or a lens position 0-255 (bigger = closer)."""
    if v in ("calib", "auto"):
        return v
    v = int(v)
    if not 0 <= v <= 255:
        raise ValueError("lens position must be 0–255")
    return v


def _folder(v):
    v = str(v).strip()
    if not v:
        raise ValueError("can't be empty")
    return v


EDITABLE = {
    "fps": _num(float, 1, 60),
    "record_size": _size(REC_SIZES),
    "bitrate": _num(int, 2000, 50000),
    "video": bool,
    "depth": bool,
    "depth_fps": _num(float, 1, 30),
    "depth_preset": _choice(DEPTH_PRESETS),
    "depth_close": bool,
    "max_exposure": _num(float, 0, 33),
    "nav_fps": _num(float, 5, 30),
    "focus": _focus,
    "speed": _num(float, 0.05, 1.0),
    "turn_speed": _num(float, 0.05, 1.0),
    "rate": _num(float, 5, 50),
    "client_timeout": _num(float, 0.2, 2.0),
    "tel_hz": _num(int, 1, 50),
    "record": bool,
    "no_camera": bool,
    "out": _folder,
    "nav_explore": bool,
    "nav_turn": _num(float, 0.1, 1.5),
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
                rrb.Spatial2DView(origin="camera/rgb", name="RGB"),
                rrb.Horizontal(
                    rrb.Spatial2DView(origin="world/rover/camera", name="Depth"),
                    rrb.Spatial3DView(origin="world", name="3D: rover + depth"),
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

class Live:
    """The live view, made from the recording's own H.264 stream: no second resolution, no JPEG encoder on the OAK.

    The H.264 frames are repackaged (not decoded or re-encoded) as fragmented MP4, one frame per fragment, and sent
    over a WebSocket. The browser plays it with Media Source Extensions and its own video decoder. A browser that
    falls behind skips ahead to the next keyframe (one a second), so it never builds a backlog.

    "Behind" is measured by age, not by count: every fragment carries the time it reached the Jetson, and one that's
    waited longer than MAX_AGE when its turn to be sent comes is dropped, with the rest up to the next keyframe.
    The socket's buffer is kept small (SNDBUF, LOWAT), so the frames wait here, where their age is seen, and not in
    the kernel's self-sizing buffer: on a link slower than the video that grows to megabytes, seconds of video that
    can't be dropped (and the connection's pings wait behind it until it times out)."""

    GRACE = 10.0     # s the camera keeps running after the last viewer leaves (a page reload shouldn't reboot it)
    BACKLOG = 24     # fragments a slow browser may be behind before it skips to the next keyframe
    MAX_AGE = 0.35   # s: a fragment older than this when it's to be sent is dropped (skip to the next keyframe)
    SNDBUF = 64 * 1024  # bytes the kernel may hold for one viewer (SO_SNDBUF; Linux doubles it)
    LOWAT = 32 * 1024   # and of those, not yet sent, before it asks for more (TCP_NOTSENT_LOWAT)

    def __init__(self, log):
        self.log = log
        self.loop = None
        self.clients = set()
        self.idle_since = 0.0
        self.mux = None      # (container, sink), built at the first keyframe of each camera session
        self.init = None     # {"codec", "w", "h"} and the init segment (ftyp+moov)
        self.init_seg = b""
        self.t0 = None
        self.last_pts = -1
        self.buf = b""
        self.frag = []
        self.frag_key = False
        self.key_queue = collections.deque()  # keyframe flags of frames muxed but not yet out as fragments
        self.warned = False

    def bind(self, loop) -> None:
        self.loop = loop

    def wanted(self) -> bool:
        return bool(self.clients) or time.monotonic() - self.idle_since < self.GRACE

    # ---- camera thread

    def reset(self) -> None:
        """A new camera session (or nobody watching): the next viewer gets a fresh init segment and keyframe."""
        if self.mux is not None:
            try:
                self.mux[0].close()
            except Exception:
                pass
        self.mux, self.t0, self.last_pts, self.buf, self.frag = None, None, -1, b"", []

    def feed(self, data: bytes, keyframe: bool, t: float, size) -> None:
        if not self.clients:
            if self.mux is not None:
                self.reset()
            return
        if self.mux is None:
            if not keyframe:
                return
            if not self._open(data, size):
                return
            self.t0 = t
        import av
        container, stream = self.mux
        pts = int(round((t - self.t0) * 90000))
        pts = max(pts, self.last_pts + 1)
        self.last_pts = pts
        pkt = av.Packet(data)
        pkt.stream, pkt.pts, pkt.dts, pkt.time_base, pkt.is_keyframe = stream, pts, pts, stream.time_base, keyframe
        self.key_queue.append((keyframe, t, time.monotonic()))
        try:
            container.mux(pkt)
        except Exception as e:
            self.log(f"Live view: {e}", "w")
            self.reset()

    def _open(self, data: bytes, size) -> bool:
        try:
            import av
        except ImportError:
            if not self.warned:
                self.warned = True
                self.log("Live view needs PyAV: pip install av", "e")
            return False
        from fractions import Fraction
        nals = [n for n in re.split(b"\x00\x00\x01", data) if n]
        sps = [n.rstrip(b"\x00") for n in nals if n[0] & 0x1F == 7]
        pps = [n.rstrip(b"\x00") for n in nals if n[0] & 0x1F == 8]
        if not sps or not pps:
            return False  # a keyframe without its parameter sets: wait for the next one
        codec = "avc1." + sps[0][1:4].hex()
        live = self

        class Sink(io.RawIOBase):
            def writable(self):
                return True

            def write(self, b):
                live._out(bytes(b))
                return len(b)

        self.buf, self.frag, self.init_seg, self.key_queue = b"", [], b"", collections.deque()
        self.init = {"codec": codec, "w": size[0], "h": size[1]}
        container = av.open(Sink(), "w", format="mp4",
                            options={"movflags": "empty_moov+default_base_moof+frag_every_frame+skip_trailer"})
        stream = container.add_stream("h264", rate=24)
        stream.width, stream.height = size
        stream.time_base = Fraction(1, 90000)
        stream.codec_context.extradata = b"".join(b"\x00\x00\x00\x01" + n for n in sps[:1] + pps[:1])
        self.mux = (container, stream)
        self.t0 = None
        return True

    def _out(self, b: bytes) -> None:
        """Muxer output: split it into top-level MP4 boxes, and hand on the init segment and each fragment."""
        self.buf += b
        while len(self.buf) >= 8:
            n = int.from_bytes(self.buf[:4], "big")
            if n < 8 or len(self.buf) < n:
                break
            box, kind, self.buf = self.buf[:n], self.buf[4:8], self.buf[n:]
            if kind in (b"ftyp", b"moov"):
                self.init_seg += box
                if kind == b"moov":
                    self._publish("init", dict(self.init), self.init_seg)
            elif kind == b"moof":
                self.frag = [box]
            elif kind == b"mdat" and self.frag:
                now = time.monotonic()
                info = self.key_queue.popleft() if self.key_queue else (False, now, now)  # (key, taken, arrived)
                self._publish("frag", info, b"".join(self.frag) + box)
                self.frag = []

    def _publish(self, kind, info, data) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._dispatch, kind, info, data)

    # ---- event loop

    def _dispatch(self, kind, info, data) -> None:
        for c in list(self.clients):
            c.offer(kind, info, data, self.BACKLOG)

    def join(self, client) -> None:
        self.clients.add(client)

    def leave(self, client) -> None:
        self.clients.discard(client)
        if not self.clients:
            self.idle_since = time.monotonic()


class LiveClient:
    """One browser's live view: an init segment, then fragments from a keyframe on."""

    def __init__(self):
        self.pending = collections.deque()
        self.event = asyncio.Event()
        self.waiting_key = True
        self.skips = 0
        self.closed = False
        self.ages = collections.deque(maxlen=48)  # (camera -> Jetson, Jetson -> socket) in s, recent fragments
        self.sent_bytes = 0

    def too_old(self, t: float, max_age: float) -> bool:
        """At send time: a fragment that's waited too long starts a skip to the next keyframe."""
        if time.monotonic() - t <= max_age:
            return False
        self.pending = collections.deque(m for m in self.pending if m[0] == "init")
        self.waiting_key = True
        self.skips += 1
        return True

    def offer(self, kind, info, data, backlog) -> None:
        if kind == "init":
            self.pending.clear()
            self.pending.append(("init", info, data))
            self.waiting_key = True
        else:
            key = info[0]
            if self.waiting_key and not key:
                return
            if len(self.pending) > backlog:  # this browser is behind: drop the backlog, resume at a keyframe
                self.pending = collections.deque(m for m in self.pending if m[0] == "init")
                self.skips += 1
                if not key:
                    self.waiting_key = True
                    self.event.set()
                    return
            self.waiting_key = False
            self.pending.append(("frag", info, data))
        self.event.set()


class Camera:
    """The OAK, run in a child process (oak_camera.py), so a camera crash can never take the page or driving down.

    It runs only when it's needed, and does only what's needed, because every extra job costs the OAK power:
      - nobody watching and not recording: the camera isn't running at all;
      - someone watching: one H.264 stream (2K by default), which the browser decodes (see Live);
      - recording: the same stream, written to the .rrd, plus stereo depth.
    If the child fails or dies soon after starting, the next one gets lighter settings (see profiles())."""

    WORKER = os.environ.get("UGV_CAMERA_WORKER", "oak_camera:run")  # tests point this at a software camera

    def __init__(self, args, rec: T.Recorder, log: WebLog, live: Live, enabled: bool = True):
        self.a, self.rec, self.log, self.live = args, rec, log, live
        self.enabled = enabled
        self.nav = None           # nav.NavLink: while navigation is on, the camera also runs its frames and depth
        self.status = "idle" if enabled else "off"
        self.fps = {}
        self.running = True
        self.level = 0            # index into profiles(): how far we have stepped down
        self.profile = None       # what the running camera was started with, or None
        self.proc = None
        self.stop_ev = None
        self.q = None
        self.wake = threading.Event()
        self.restart_req = False
        self.rec_pending = False  # "r" pressed: the recording opens at the camera's first keyframe
        self.pending_since = 0.0
        import multiprocessing as mp
        self.ctx = mp.get_context("spawn")  # a clean interpreter: no threads or locks copied from this one
        # recording state, only touched by the recording thread
        self.video_path = None    # the recording the video is going into
        self.wait_key = True      # a recording starts at a keyframe, or the video can't be decoded
        self.video_frames = 0
        self.depth_path = None    # the recording the depth is going into
        self.depth_frames = 0
        # The camera thread only reads the OAK's messages and feeds the live view; writing them into the recording
        # happens on its own thread, so a recorder that's briefly behind can't hold up (and delay) the live view.
        self.to_rec = queue.Queue(maxsize=self.REC_BACKLOG)
        self.rec_backlog_max = 0
        threading.Thread(target=self._record_loop, daemon=True, name="camera-rec").start()
        threading.Thread(target=self._manage, daemon=True, name="camera").start()

    # ---- what to run

    def profiles(self) -> list:
        """Camera settings, heaviest first. If the OAK crashes running one, the next is tried."""
        a = self.a
        size, fps = list(a.record_size), a.fps
        if self.nav is not None and self.nav.active:
            # navigation already has the OAK running depth and a second colour output: recording 2K/4K on top is
            # the heaviest load there is (and the likeliest to crash it): at most 1080p at 15 fps meanwhile, then
            # 720p at 10 if that crashes too (depth stays: navigation needs it)
            first = [min(size[0], 1920), min(size[1], 1080)]
            return [dict(size=first, fps=min(fps, 15), depth_fps=a.depth_fps, depth_ok=True,
                         why=f"{first[1]}p, {min(fps, 15):g} fps while navigating"),
                    dict(size=[1280, 720], fps=10, depth_fps=a.depth_fps, depth_ok=True,
                         why="720p, 10 fps while navigating")]
        # Depth keeps its rate as long as possible: the colour camera gives way first.
        out = [dict(size=size, fps=fps, depth_fps=a.depth_fps, depth_ok=True, why="as set")]
        if fps > 15:
            out.append(dict(size=size, fps=15, depth_fps=a.depth_fps, depth_ok=True, why="colour 15 fps"))
        if size[0] > 1920:
            out.append(dict(size=[1920, 1080], fps=min(fps, 15), depth_fps=a.depth_fps, depth_ok=True,
                            why="colour 1080p, 15 fps"))
        if a.depth:  # last resort: drop the stereo pair, the biggest extra load on the OAK
            last = dict(out[-1])
            last.update(depth_ok=False, why=last["why"] + ", no depth")
            out.append(last)
        return out

    def ladder_step(self) -> dict:
        ladder = self.profiles()
        return ladder[min(self.level, len(ladder) - 1)]

    def want(self):
        """None: camera not needed. Otherwise (colour, depth, nav): what the OAK has to run right now.
        Colour: someone watching, or recording with video on. Depth: recording with depth on, or navigating.
        Nav: navigation's own small frames."""
        if not self.enabled:
            return None
        recording = self.rec.active or self.rec_pending
        nav = bool(self.nav is not None and self.nav.active)
        colour = self.live.wanted() or (recording and self.a.video)
        depth = (recording and bool(self.a.depth and self.ladder_step()["depth_ok"])) or nav
        return (colour, depth, nav) if colour or depth or nav else None

    def _start_recording(self) -> None:
        """Open the file. The video stream is declared only when video is recorded, so a depth-only file doesn't
        look like one whose video went missing."""
        with self.rec.lock:
            if self.a.video:
                self.rec.static[("camera/rgb", "VideoStream")] = rr.VideoStream(codec=rr.VideoCodec.H264)
            else:
                self.rec.static.pop(("camera/rgb", "VideoStream"), None)
        self.rec.start()

    def records_something(self) -> bool:
        return self.enabled and (self.a.video or self.a.depth)

    # ---- control (from the web page)

    def set_enabled(self, on: bool) -> None:
        if on == self.enabled:
            return
        self.enabled = on
        if on:
            self.level = 0
        self.log("Camera allowed" if on else "Camera off")
        self.wake.set()

    START_WAIT = 30.0  # s to wait for the camera (through a step down to lighter settings) before recording without
    REC_BACKLOG = 2000  # camera messages waiting to be written (~20 s at full rate)

    def toggle_record(self) -> None:
        """`r`: stop a recording, or start one once the camera is up, so the file begins with video (the camera may
        be resting, or need a restart to add depth: that takes a few seconds)."""
        if self.rec.active or self.rec.saving:
            self.rec.toggle()
        elif self.rec_pending:
            self.rec_pending = False
            self.log("Recording cancelled (the camera wasn't ready yet)")
        elif not self.records_something():
            self._start_recording()  # no camera, or neither video nor depth recorded: telemetry only, straight away
        else:
            self.pending_since = time.monotonic()
            self.rec_pending = True
            self.log("Recording starts as soon as the camera is ready…")
            self.wake.set()

    def _check_pending(self) -> None:
        if self.rec_pending and time.monotonic() - self.pending_since > self.START_WAIT:
            self.rec_pending = False
            self.log(f"Camera not ready after {self.START_WAIT:g} s: recording without video", "w")
            self._start_recording()
            self.log(f"Recording started without video: the camera sent none within {self.START_WAIT:g} s", "w")

    def restart(self) -> None:
        """Asks the camera thread to restart the camera: only that thread touches the child process."""
        self.level = 0
        self.enabled = True
        self.restart_req = True
        self.log("Camera restarting with the full settings")
        self.wake.set()

    # ---- the child process

    def _spawn(self, want: tuple) -> None:
        colour, depth, nav = want
        import importlib

        mod, fn = self.WORKER.split(":")
        target = getattr(importlib.import_module(mod), fn)
        step = self.ladder_step()
        self.profile = dict(rec=step["size"], fps=step["fps"], colour=colour, depth=depth, depth_fps=step["depth_fps"],
                            depth_preset=self.a.depth_preset, depth_close=self.a.depth_close, focus=self.a.focus,
                            max_exposure=self.a.max_exposure, nav=nav, nav_fps=self.a.nav_fps, why=step["why"])
        self.q = self.ctx.Queue(maxsize=64)
        self.stop_ev = self.ctx.Event()
        self.proc = self.ctx.Process(target=target, args=(self.profile, self.a.bitrate, self.q, self.stop_ev),
                                     daemon=True, name="oak-camera")
        self.proc.start()
        self.status = "starting…"
        self.wait_key = True  # a new encoder: its frames can't follow the old one's, so start at its keyframe
        self.live.reset()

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
        self.profile = None

    def _drain(self) -> None:
        try:
            while True:
                self.q.get_nowait()
        except (queue.Empty, OSError, EOFError, ValueError):
            pass

    def _manage(self) -> None:
        while self.running:
            self._check_pending()
            want = self.want()
            if want is None:
                self.status = "idle" if self.enabled else "off"
                self.wake.wait(0.2)
                self.wake.clear()
                continue
            self.restart_req = False
            self._spawn(want)
            started, frames, err, planned = time.monotonic(), 0, None, False
            while True:
                self._check_pending()
                if not self.running or self.restart_req or self.want() != want:
                    planned = True  # no longer needed, needed differently (depth), or restarted from the page
                    break
                try:
                    msg = self.q.get(timeout=0.2)
                except queue.Empty:
                    if not self.proc.is_alive():
                        break
                    continue
                kind = msg[0]
                if kind == "video":
                    frames += 1
                    self.on_video(msg[1], msg[2], msg[3])
                elif kind == "depth":
                    self.on_depth(msg[1], msg[2])
                elif kind == "nav":
                    if self.nav is not None:
                        self.nav.feed_frame(msg[1], msg[2], msg[3], msg[4])
                elif kind == "imu":
                    self.on_imu(msg[1])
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
            self.live.reset()
            if planned:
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
            no_device = "no available devices" in why.lower() or "couldn't find" in why.lower()
            if (frames or err or code) and not no_device and time.monotonic() - started < 60 \
                    and self.level < len(ladder) - 1:
                self.level += 1
                nxt = ladder[self.level]
                self.log(f"Camera: trying lighter settings ({nxt['why']}): {nxt['size'][0]}x{nxt['size'][1]}, "
                         f"{nxt['fps']:g} fps", "w")
            self.wake.wait(3)  # give the OAK time to reboot
            self._check_pending()
            self.wake.clear()
        self._kill()

    def stop(self) -> None:
        self.running = False
        self.wake.set()
        self._kill()

    # ---- frames

    # Camera thread: start a waiting recording, feed the live view, and queue what's recorded (never waiting).

    def on_video(self, data: bytes, keyframe: bool, t: float) -> None:
        """One encoded frame: to the live view if anyone watches, and to the .rrd while recording (if video is on)."""
        if keyframe and self.a.video:
            self._ready()
        self.live.feed(data, keyframe, t, self.profile["rec"] if self.profile else self.a.record_size)
        if self.rec.active and self.a.video:
            self._to_rec(("video", self.rec.path, data, keyframe, t))

    def on_depth(self, png: bytes, t: float) -> None:
        """One 16-bit PNG depth frame (mm), aligned to the colour camera. Written only while recording."""
        if not self.a.video:
            self._ready()  # no video recorded: the first depth frame is the start
        if self.nav is not None and self.nav.active:
            self.nav.feed_depth(png, t)
        if self.rec.active:
            self._to_rec(("depth", self.rec.path, png, t))

    def on_imu(self, batch) -> None:
        """The OAK's accelerometer (m/s²) and gyro (rad/s), in the camera's IMU frame (see calibration), while
        recording."""
        if self.nav is not None and self.nav.active:
            self.nav.feed_imu(batch)
        if self.rec.active:
            self._to_rec(("imu", self.rec.path, batch))

    def _to_rec(self, item) -> None:
        try:
            self.to_rec.put_nowait(item)
        except queue.Full:  # the recorder has been behind for many seconds: lose the oldest, not the live view
            try:
                self.to_rec.get_nowait()
                self.rec.dropped += 1
            except queue.Empty:
                pass
            self._to_rec(item)
        self.rec_backlog_max = max(self.rec_backlog_max, self.to_rec.qsize())

    # Recording thread: into the .rrd, in order.

    def _record_loop(self) -> None:
        while True:
            item = self.to_rec.get()
            try:
                if item[1] != self.rec.path or not self.rec.active:
                    continue  # that recording has stopped since
                getattr(self, "_rec_" + item[0])(*item[2:])
            except Exception as e:  # never let one bad sample stop the recording thread
                self.log(f"Recording: {e}", "w")

    def _rec_video(self, data: bytes, keyframe: bool, t: float) -> None:
        if self.video_path != self.rec.path:  # a new recording: wait for its first keyframe
            self.video_path, self.wait_key, self.video_frames = self.rec.path, True, 0
        if self.wait_key:
            if not keyframe:
                return
            self.wait_key = False
        self.video_frames += 1
        self.rec.write("camera/rgb", rr.VideoStream.from_fields(sample=data, is_keyframe=keyframe), t, block=True)

    def _rec_depth(self, png: bytes, t: float) -> None:
        if self.depth_path != self.rec.path:  # a new recording
            self.depth_path, self.depth_frames = self.rec.path, 0
        self.depth_frames += 1
        self.rec.write("world/rover/camera/depth", rr.EncodedDepthImage(png, media_type="image/png", meter=1000.0,
                                                          colormap="turbo", depth_range=[200.0, 8000.0]),
                       t, block=True)

    def _rec_imu(self, batch) -> None:
        times = [b[0] for b in batch]
        self.rec.write_series("oak/imu/accel", times, [b[1:4] for b in batch], block=True)
        self.rec.write_series("oak/imu/gyro", times, [b[4:7] for b in batch], block=True)

    def _ready(self) -> None:
        """A waiting recording starts at the first frame it will keep, once the camera runs what it needs."""
        if self.rec_pending and self.profile is not None \
                and (self.profile["colour"], self.profile["depth"], self.profile["nav"]) == self.want():
            self.rec_pending = False
            self._start_recording()
            self.log(f"Camera ready after {time.monotonic() - self.pending_since:.1f} s: recording")

    def on_calib(self, K, size, calib_json: str) -> None:
        """Where the camera sits on the rover, its pinhole (so the 3D view shows depth as a point cloud that turns
        with the rover's IMU orientation), and the OAK's calibration, in every recording."""
        # optical frame (x right, y down, z forward) -> rover (x forward, y left, z up)
        self.rec.set_static("world/rover/camera", rr.Transform3D(
            translation=self.a.cam_xyz, mat3x3=[[0, 0, 1], [-1, 0, 0], [0, -1, 0]]))
        self.rec.set_static("world/rover/camera", rr.Pinhole(
            image_from_camera=K, resolution=size, camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.3))
        if calib_json:
            self.rec.set_static("calibration", rr.TextDocument(calib_json, media_type="text/plain"))
        if self.nav is not None:
            self.nav.feed_calib(K, size, calib_json)


# --------------------------------------------------------------------------------------------- driving

class Drive:
    """Turns the keys held in the browsers into drive commands at a steady rate (its own thread)."""

    def __init__(self, args, rover: T.Rover, rec: T.Recorder, log: WebLog):
        self.a, self.rover, self.rec, self.log = args, rover, rec, log
        self.lock = threading.Lock()
        self.clients = {}            # client id -> (set of held keys, time of its last message)
        self.speed = args.speed
        self.turn_speed = args.turn_speed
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
        self.nav = None              # nav.NavLink: drives when navigating and nobody holds a key
        self.nav_rec = self.nav_st = None  # the last navigation status put in the recording
        self.auto = False            # the last command came from navigation
        self.tel_seen = 0.0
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
            left = max(0.0, nxt - time.monotonic())
            ev = getattr(self.nav, "cmd_ev", None)
            if ev is None:
                time.sleep(left)
            elif ev.wait(left):  # navigation has a new command: send it now, not up to a tick later
                ev.clear()
                nxt = time.monotonic()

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
        x = self.dir[1] * self.turn_speed
        human = bool(y or x)
        auto = None
        if self.nav is not None and self.nav.active:
            if self.rover.tel_t != self.tel_seen:  # arm state and IMU for navigation
                self.tel_seen = self.rover.tel_t
                self.nav.feed_board(self.rover.tel, self.rover.tel_t)
            auto = self.nav.drive_command(now)
            if auto is not None and human:  # a person drives: navigation lets go of its goal
                self.nav.takeover("driven from the Jetson's page")
                auto = None
        if auto is not None:
            # never faster than set on the page: forward up to `speed`, turning up to `turn_speed`, both scaled by
            # the same factor so the rover keeps to the same arc
            y, x = auto
            f = min(1.0, self.speed / max(abs(y), 1e-6), self.turn_speed / max(abs(x), 1e-6))
            y, x = y * f, x * f
        self.auto = auto is not None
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
        if self.rec.active and self.nav is not None and self.nav.active:
            self._record_nav(now)

    def _record_nav(self, now: float) -> None:
        """What navigation thinks, into the recording (each new status, ~5 a second): its state, pose, goal and
        path, and the command it wants (before the page's speed limit), so a drive can be looked at afterwards."""
        s = self.nav.status
        if s is self.nav_rec:
            return
        self.nav_rec = s
        w = self.rec.write
        st = (s.get("st"), s.get("why"))
        if st != self.nav_st:
            self.nav_st = st
            w("nav/state", rr.TextLog(f"{st[0]}{': ' + st[1] if st[1] else ''}"), now)
        if s.get("pose"):
            w("nav/pose", rr.Scalars(s["pose"]), now)                  # x, y (m), heading (rad)
        if s.get("cmd"):
            w("nav/cmd", rr.Scalars(s["cmd"]), now)                    # throttle, turn (x > 0 turns right)
        w("nav/tracking", rr.Scalars([float(s.get("inl") or 0), float(s.get("ms") or 0)]), now)
        if s.get("corr"):  # last drift fix (cm, deg) and what's still being worked in (cm, deg)
            w("nav/corr", rr.Scalars([float(v) for v in s["corr"]]), now)
        if s.get("goal"):
            w("nav/goal", rr.Scalars(s["goal"]), now)
        status = {k: v for k, v in s.items() if k != "trail"}
        w("nav/status", rr.TextLog(json.dumps(status, separators=(",", ":"))), now)


# --------------------------------------------------------------------------------------------- web server

class App:
    def __init__(self, args, rover, drive, cam, rec, log, live, nav):
        self.a, self.rover, self.drive, self.cam, self.rec, self.log, self.live, self.nav = \
            args, rover, drive, cam, rec, log, live, nav
        self.sockets = {}  # ws -> {"id", "log_seq"}
        self.next_id = 0
        self.loop = None
        rover.on_message = self.from_board
        self.settings_seq = 0  # bumped on every change, so pages know to refresh their settings form
        self.sys = SysStats(args.out)
        self.maps_seq = 0      # bumped when a map is saved, so pages refresh their list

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
            "nav": self.nav.page_status(),
            "drive": {"cmd": d.cmd, "dir": d.dir, "speed": d.speed, "turn_speed": d.turn_speed, "latch": d.latch, "auto": d.auto,
                      "rate": round(d.send_rate, 1), "gap": round(d.worst_gap() * 1000),
                      "failsafe": d.fs_events, "target": self.a.rate,
                      "drivers": sum(1 for k, _ in d.clients.values() if k)},
            "cam": {
                "on": self.cam.enabled, "status": self.cam.status, "fps": {k: round(v, 1) for k, v in self.cam.fps.items()},
                "target": (self.cam.profile or {}).get("fps", self.a.fps),
                "rec": (self.cam.profile or {}).get("rec", self.a.record_size),
                "kbps": self.a.bitrate,
                "running": self.cam.profile is not None,
                "video": self.a.video,                                    # recorded with colour video
                "colour_now": bool((self.cam.profile or {}).get("colour")),
                "depth": self.a.depth,                                    # recorded with depth
                "depth_now": bool((self.cam.profile or {}).get("depth")),  # stereo running right now
                "depth_fps": (self.cam.profile or {}).get("depth_fps", self.a.depth_fps),
                "viewers": len(self.live.clients)},
            "rec": {"active": rec.active, "saving": rec.saving, "path": rec.path, "outdir": rec.outdir,
                    "secs": time.monotonic() - rec.started if rec.active else 0, "mb": round(size, 1),
                    "pending": self.cam.rec_pending, "markers": rec.markers, "dropped": rec.dropped, "queue": rec.q.qsize() + self.cam.to_rec.qsize(),
                    "qmax": rec.QUEUE + self.cam.REC_BACKLOG,
                    "video": self.cam.video_frames if rec.active else 0,
                    "depth": self.cam.depth_frames if rec.active and self.cam.depth_path == rec.path else 0},
            "clients": len(self.sockets),
            "sys": self.sys.get(),
            "maps_seq": self.maps_seq + self.nav.maps_seq,
            "settings": {"v": {k: getattr(self.a, k) for k in EDITABLE}, "seq": self.settings_seq,
                         "file": self.a.settings, "max_fps": max_fps(self.a.record_size),
                         "rec_sizes": REC_SIZES, "depth_presets": DEPTH_PRESETS},
        }

    def host_status(self) -> dict:
        """What the ESP's web page shows about the camera and recording (sent to the board twice a second)."""
        c, rec = self.cam, self.rec
        if not c.enabled:
            cam = "off"
        elif c.status.startswith("error"):
            cam = "err"
        elif c.profile is None:
            cam = "rest"
        else:
            cam = "on" if "USB" in c.status else "start"
        return {"t": "host", "rec": rec.active, "pend": c.rec_pending,
                "secs": int(time.monotonic() - rec.started) if rec.active else 0,
                "cam": cam, "depth": bool((c.profile or {}).get("depth")), "msg": c.status[:60],
                "file": os.path.basename(rec.path) if rec.active and rec.path else "",
                "nav": self.nav.board_status()}

    def from_board(self, m: dict) -> None:
        """A message from the board that teleop.Rover doesn't handle itself (serial thread)."""
        if m.get("t") == "host_cmd" and m.get("k") == "rec" and self.loop is not None:
            self.loop.call_soon_threadsafe(self.board_rec, str(m.get("v", "toggle")), str(m.get("from", "")))
        elif m.get("t") == "host_cmd" and m.get("k") == "nav" and self.loop is not None:
            self.loop.call_soon_threadsafe(self.board_nav, m)

    def board_rec(self, v: str, src: str) -> None:
        busy = self.rec.active or self.cam.rec_pending
        if v == "toggle" or (v == "start" and not busy) or (v == "stop" and busy):
            self.log(f"Recording {'stop' if busy else 'start'} from the rover's {src or 'board'} page")
            self.cam.toggle_record()

    def board_nav(self, m: dict) -> None:
        """Navigation from the board: its page's Nav button, or a code block's host.send("nav", ...)."""
        v, src = str(m.get("v", "toggle")), str(m.get("from", "")) or "board"
        where = {"script": "a code block on the rover", "button": "the rover's button"}.get(src, f"the rover's {src} page")
        if v in ("start", "stop", "toggle"):
            if v == "toggle":
                v = "stop" if self.nav.active else "start"
            if v == "start" and not self.cam.enabled:
                self.log("Navigation needs the camera: turn it on first", "w")
                return
            self.log(f"Navigation {v} from {where}")
            self.nav.command(v)
            self.cam.wake.set()
        elif v in ("home", "clear"):
            self.log(f"Navigation: {'go home' if v == 'home' else 'cancel the goal'} from {where}")
            self.nav.command(v)
            self.cam.wake.set()
        elif v == "goto":
            try:
                x, y = float(m.get("x", 0)), float(m.get("y", 0))
            except (TypeError, ValueError):
                return
            self.log(f"Navigation: go {x:g} m ahead, {y:g} m left, from {where}")
            self.nav.command("goto", x=x, y=y)
            self.cam.wake.set()

    async def host_loop(self):
        """Tell the board (and so its web page) what the camera and recording are doing."""
        while True:
            await asyncio.sleep(0.5)
            if self.rover.connected and not self.rover.no_host:
                self.rover.send(self.host_status())

    async def broadcast(self):
        """The page's state, ten times a second, to each browser whose last one has left. Sent regardless, a slow
        link (weak Wi-Fi, a phone at the edge of it) queued them up and the page showed the rover seconds late,
        however idle the Jetson; now that browser just gets fewer, each the newest. The trail (the longest part)
        goes at most once a second; the page keeps the last one."""
        while True:
            await asyncio.sleep(0.1)
            if not self.sockets:
                continue
            st = self.state()
            nav = st.get("nav") or {}
            short = dict(st, nav=dict({k: v for k, v in nav.items() if k != "trail"}, trail_kept=True)) \
                if "trail" in nav else st
            now = time.monotonic()
            for ws, info in list(self.sockets.items()):
                tr = info.get("tr")
                if tr is not None and tr.get_write_buffer_size() > 0:
                    continue  # the last one is still on its way
                items = self.log.since(info["log_seq"])
                full = now - info.get("trail_t", 0.0) >= 1.0
                msg = dict(st if full else short, log=[i[1:] for i in items])
                try:
                    await ws.send_str(json.dumps(msg, separators=(",", ":")))
                except Exception:
                    continue
                if items:
                    info["log_seq"] = items[-1][0]
                if full:
                    info["trail_t"] = now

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
        if "speed" in changed or "turn_speed" in changed:
            self.drive.speed, self.drive.turn_speed = self.a.speed, self.a.turn_speed
            self.nav.set_options(speed=self.a.speed, turn_speed=self.a.turn_speed)
        if "tel_hz" in changed:
            self.rover.tel_hz = self.a.tel_hz
            self.rover.send({"t": "hello", "stream": self.a.tel_hz})
        if "out" in changed:
            self.rec.outdir = os.path.expanduser(self.a.out)  # the recording in progress stays where it is
        if "nav_explore" in changed or "nav_turn" in changed:
            self.nav.set_options(explore=self.a.nav_explore, k_turn=self.a.nav_turn)
        if "depth_close" in changed:  # the stereo sees nearer: less of what's in front has to be remembered
            self.nav.set_options(depth_min=0.25 if self.a.depth_close else 0.40)
        self.settings_seq += 1
        saved = self.save()
        cam_changed = [k for k in CAMERA_KEYS if k in changed]
        if cam_changed and self.cam.profile is not None:
            self.cam.restart()  # new settings, from the top of the fallback ladder
        text = ("nothing changed" if not changed else "changed " + ", ".join(k.replace("_", " ") for k in changed))
        text += f" · saved to {self.a.settings}" if saved else " · NOT saved (see the log)"
        if cam_changed and self.cam.profile is not None:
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
            self.nav.set_options(speed=d.speed)  # navigation cruises at the page's speed too
            if d.speed != self.a.speed:  # remembered for next time
                self.a.speed = d.speed
                self.settings_seq += 1
                self.save()
        elif k == "turn_speed" and isinstance(v, (int, float)):
            d.turn_speed = max(0.05, min(1.0, round(float(v), 2)))
            self.nav.set_options(turn_speed=d.turn_speed)  # navigation turns no harder either
            if d.turn_speed != self.a.turn_speed:
                self.a.turn_speed = d.turn_speed
                self.settings_seq += 1
                self.save()
        elif k == "latch":
            with d.lock:
                d.latch = not d.latch
                d.latched = (0.0, 0.0)
            self.log(f"latch mode {'on' if d.latch else 'off'}")
        elif k == "rec":
            self.cam.toggle_record()
        elif k == "marker":
            self.rec.marker()
        elif k == "nav":
            op = v.get("op") if isinstance(v, dict) else v
            if op in ("start", "toggle") and not self.nav.active and not self.cam.enabled:
                self.log("Navigation needs the camera: turn it on first", "w")
                return
            if op == "load" and not self.nav.active and not self.cam.enabled:
                self.log("Navigation needs the camera: turn it on first", "w")
                return
            if op == "goal" and isinstance(v, dict):
                try:
                    self.nav.command("goal", x=float(v["x"]), y=float(v["y"]))
                except (KeyError, TypeError, ValueError):
                    return
            elif op == "goto" and isinstance(v, dict):
                try:
                    x, y = float(v.get("x", 0)), float(v.get("y", 0))
                except (TypeError, ValueError):
                    return
                if abs(x) > 50 or abs(y) > 50:
                    self.log("Navigation: goals are limited to 50 m away", "w")
                    return
                self.nav.command("goto", x=x, y=y)
            elif op in ("load", "save") and isinstance(v, dict):
                name = N.map_name(v.get("name"))
                if op == "load":
                    # only a file that's on the list (from any of the folders searched), never any path at all
                    found = {m["path"]: m for m in self.find_maps()}
                    path = v.get("path") if v.get("path") in found else N.map_path(self.a.maps, name)
                    if path not in found:
                        self.log(f"No saved map called {name}", "w")
                        return
                    self.nav.command(op, name=found[path]["name"], path=path, fixed=bool(v.get("fixed", True)))
                else:
                    self.nav.command(op, name=name)
            elif op == "fix" and isinstance(v, dict):
                self.nav.command("fix", on=bool(v.get("on", True)))
            elif op in ("start", "stop", "toggle", "home", "clear", "here"):
                self.nav.command(op)
            self.cam.wake.set()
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
        self.sockets[ws] = {"id": cid, "log_seq": max(0, self.log.seq - 40), "tr": request.transport}
        self._low_water(request, sndbuf=16 * 1024, lowat=8 * 1024)  # a few states at most wait in the kernel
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
                    await ws.send_str(json.dumps({"t": "settings", "ok": ok, "text": text, "quick": bool(m.get("quick"))}))
                elif t == "ping":
                    await ws.send_str(json.dumps({"t": "pong", "ts": m.get("ts")}))
        finally:
            self.sockets.pop(ws, None)
            self.drive.drop(cid)  # its keys are released with it
            self.log(f"Browser disconnected ({request.remote})")
        return ws

    def _low_water(self, request, sndbuf=None, lowat=None) -> None:
        """A small kernel buffer for this viewer, so a slow link backs up where frames can be dropped (see Live)."""
        sock = request.transport.get_extra_info("socket") if request.transport else None
        if sock is None:
            return
        opt_lowat = getattr(socket, "TCP_NOTSENT_LOWAT", 25 if sys.platform.startswith("linux") else None)
        for level, opt, val in ((socket.SOL_SOCKET, socket.SO_SNDBUF, sndbuf or self.live.SNDBUF),
                                (socket.IPPROTO_TCP, opt_lowat, lowat or self.live.LOWAT)):
            if opt is not None:
                try:
                    sock.setsockopt(level, opt, val)
                except OSError:
                    pass

    async def live_ws(self, request):
        """The live view: a WebSocket of fragmented MP4 (see Live). Watching is what starts the camera."""
        ws = web.WebSocketResponse(heartbeat=5, max_msg_size=0)
        await ws.prepare(request)
        client = LiveClient()
        self._low_water(request)
        self.live.join(client)
        self.cam.wake.set()

        async def reader():  # notices the browser closing straight away (and answers its pings)
            async for _ in ws:
                pass
            client.closed = True
            client.event.set()

        async def stats():  # what this viewer's delay is, on the Jetson's side, once a second
            last_skips = 0
            while not client.closed:
                await asyncio.sleep(1.0)
                cam = sorted(a for a, _ in client.ages)
                jet = sorted(b for _, b in client.ages)
                med = lambda v: round(v[len(v) // 2] * 1000) if v else None
                await ws.send_str(json.dumps({
                    "t": "stat", "cam": med(cam), "jet": med(jet), "skips": client.skips - last_skips,
                    "kbps": round(client.sent_bytes * 8 / 1000), "now": round(time.monotonic(), 3)}))
                last_skips, client.sent_bytes = client.skips, 0

        rt = asyncio.create_task(reader())
        st = asyncio.create_task(stats())
        try:
            while not client.closed:
                await client.event.wait()
                client.event.clear()
                while client.pending and not client.closed:
                    kind, info, data = client.pending.popleft()
                    if kind == "init":
                        await ws.send_str(json.dumps({"t": "init", **info}))
                    elif client.too_old(info[2], self.live.MAX_AGE):
                        continue  # behind: skip to the next keyframe rather than show old frames
                    await ws.send_bytes(data)
                    client.sent_bytes += len(data)
                    if kind == "frag":
                        client.ages.append((info[2] - info[1], time.monotonic() - info[2]))
        except (ConnectionError, asyncio.CancelledError):  # the browser left (or hid its view)
            pass
        finally:
            rt.cancel()
            st.cancel()
            self.live.leave(client)
        return ws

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

    def find_maps(self):
        return N.find_maps(self.a.maps, [self.a.out])

    async def api_maps(self, request):
        """Saved navigation maps, newest first."""
        return web.json_response({"maps": self.find_maps(), "dir": os.path.realpath(os.path.expanduser(self.a.maps)),
                                  "loaded": self.nav.status.get("map_name")})

    async def navmap(self, request):
        """The navigation map as a picture; X-Nav-Map says where it sits in the map frame."""
        png, meta = self.nav.map_png, self.nav.map_meta
        if png is None or meta is None:
            raise web.HTTPNotFound()
        return web.Response(body=png, content_type="image/png",
                            headers={"Cache-Control": "no-store", "X-Nav-Map": json.dumps(meta)})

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
    ap.add_argument("--turn-speed", type=float, default=0.4,
                    help="starting turn speed, 0-1: the turn command a/d send, on top of the board's ctrl.turn (default 0.4)")
    ap.add_argument("--client-timeout", type=float, default=0.5,
                    help="s without a message from a browser before its keys count as released (default 0.5)")
    ap.add_argument("--out", default="~/ugv_recordings", help="folder for recordings")
    ap.add_argument("--record", action="store_true", help="start recording immediately")
    ap.add_argument("--no-camera", action="store_true", help="start with the camera off (it can be turned on from the page)")
    ap.add_argument("--fps", type=float, default=24, help="camera frame rate (default 24)")
    ap.add_argument("--record-size", type=int, nargs=2, default=[2560, 1440], metavar=("W", "H"),
                    help="camera resolution, recorded and watched: 3840 2160, 2560 1440 (default, 2K), "
                         "1920 1080 or 1280 720")
    ap.add_argument("--bitrate", type=int, default=12000,
                    help="H.264 bitrate, kbit/s (default 12000; 20000 suits 4K); also what the live view needs "
                         "from the network")
    ap.add_argument("--video", action=argparse.BooleanOptionalAction, default=True,
                    help="record the colour video (default on; --no-video for depth and telemetry only)")
    ap.add_argument("--depth", action=argparse.BooleanOptionalAction, default=True,
                    help="record stereo depth, aligned to the colour camera (default on; --no-depth to skip)")
    ap.add_argument("--depth-fps", type=float, default=15, help="depth frame rate (default 15)")
    ap.add_argument("--depth-preset", default="DEFAULT", choices=DEPTH_PRESETS,
                    help="stereo preset: *ACCURACY keeps only sure pixels, *DENSITY fills more of the picture but "
                         "with noise (default DEFAULT)")
    ap.add_argument("--depth-close", action="store_true",
                    help="extended disparity: depth down to ~20 cm instead of ~35 cm (more work for the OAK)")
    ap.add_argument("--focus", type=_focus, default="calib",
                    help="colour camera focus: calib (locked at the calibrated lens position, default), auto "
                         "(autofocus, can hunt and blur), or a lens position 0-255 (bigger = closer)")
    ap.add_argument("--cam-xyz", type=float, nargs=3, default=[0.15, 0.0, 0.10], metavar=("X", "Y", "Z"),
                    help="camera position on the rover, m (x forward, y left, z up), for the 3D view and navigation")
    ap.add_argument("--nav-explore", action=argparse.BooleanOptionalAction, default=True,
                    help="navigation may plan through places it hasn't seen yet (default on; --no-nav-explore keeps "
                         "it on floor it has seen)")
    ap.add_argument("--nav-turn", type=float, default=N.OPTIONS["k_turn"],
                    help=f"navigation's steering strength: turn command per radian off course (default "
                         f"{N.OPTIONS['k_turn']}; higher turns harder but overshoots, lower may not turn at all)")
    ap.add_argument("--nav-fps", type=float, default=20,
                    help="navigation's camera frames per second (default 20; more follows turns better, if the "
                         "tracking keeps up: see ms/frame)")
    ap.add_argument("--max-exposure", type=float, default=8,
                    help="longest exposure the cameras may use, ms (default 8: less motion blur when turning, more "
                         "noise in the dark; 0 = no limit)")
    ap.add_argument("--maps", default=N.MAPS_DIR, help=f"folder for saved navigation maps (default {N.MAPS_DIR})")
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
    live = Live(log)
    cam = make_camera(args, rec, log, live, enabled=not args.no_camera)
    nav = N.NavLink(log, args.cam_xyz, {"speed": args.speed, "explore": args.nav_explore, "k_turn": args.nav_turn,
                                        "turn_speed": args.turn_speed,
                                        "depth_min": 0.25 if args.depth_close else 0.40}, maps=args.maps)
    cam.nav = drive.nav = nav
    app_state = App(args, rover, drive, cam, rec, log, live, nav)

    async def on_startup(app):
        loop = asyncio.get_running_loop()
        live.bind(loop)

        def hangup():  # an SSH drop: shut down as cleanly as Ctrl+C (rover stopped, files closed)
            raise web.GracefulExit()

        loop.add_signal_handler(signal.SIGHUP, hangup)
        app["bcast"] = asyncio.create_task(app_state.broadcast())
        app_state.loop = loop
        app["host"] = asyncio.create_task(app_state.host_loop())
        if args.record:
            cam.toggle_record()  # waits for the camera, like pressing r

    async def on_shutdown(app):
        drive.running = False
        drive.thread.join(0.5)
        for _ in range(3):
            rover.send({"t": "stop"})
        rover.send({"t": "disarm"})
        nav.stop()
        rec.stop()
        cam.stop()

    app = web.Application()
    app.router.add_get("/", app_state.index)
    app.router.add_get("/ws", app_state.ws)
    app.router.add_get("/live", app_state.live_ws)
    app.router.add_get("/api/recordings", app_state.api_recordings)
    app.router.add_get("/api/navmap.png", app_state.navmap)
    app.router.add_get("/api/maps", app_state.api_maps)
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


def make_camera(args, rec, log, live, enabled=True):
    return Camera(args, rec, log, live, enabled)


if __name__ == "__main__":
    main()
