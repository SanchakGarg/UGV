"""Drive the UGV from a Jetson terminal and record what it sees to a Rerun file.

    python teleop.py                         # finds the Glyph on USB and the OAK-D, waits for keys
    python teleop.py --record                # start recording straight away
    python teleop.py --port /dev/ttyTHS1 --baud 115200 --tel-hz 5    # J6 UART instead of USB
    python teleop.py --no-camera             # drive only
    python teleop.py --mesh-relay            # also carry ProxiMesh's mesh traffic to the Glyph (see README.md)

Works over SSH: it's a plain terminal program (curses). Nothing is streamed. While recording, everything is saved to
a .rrd file in --out (default ~/ugv_recordings); open it later with `rerun FILE.rrd`.

Keys
  w a s d / arrows   drive (hold). q e = forward arcs, z c = backward arcs
  space              stop (stays armed)
  g                  arm          b  disarm        x  emergency stop
  1-9, 0             speed 10 %..90 %, 100 %       - =  speed -/+ 5 %
  l                  latch mode: a drive key keeps going until space or another key
  r                  start / stop recording        m  drop a marker into the recording
  Ctrl+C             quit (stops and disarms the rover first)

What a recording holds, all on one wall-clock timeline "time":
  world/rover                 orientation from the board's BNO055, with the camera mounted on it
  world/rover/camera/rgb      colour (JPEG), with the calibrated pinhole
  world/rover/camera/depth    stereo depth aligned to colour (16-bit mm), shown as a point cloud in 3D
  stereo/left, stereo/right   the two mono cameras with their own pinholes (JPEG, or raw with --lossless)
  oak/imu/*                   the OAK's IMU, when it has one
  rover/*                     drive command sent, motor target / duty / current, IMU, battery, arm state
  log                         board log, acks, key presses, markers
  calibration                 the OAK's full calibration (JSON), for offline stereo / VSLAM work
"""
import argparse
import collections
import curses
import json
import locale
import os
import queue
import signal
import threading
import time
from datetime import datetime

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
import serial
import serial.tools.list_ports

ESPRESSIF_VID = 0x303A
W, H = 640, 480  # colour + aligned depth; the OAK-D Lite mono sensors are 640x480 as well
WALL_OFFSET = time.time() - time.monotonic()  # monotonic -> epoch seconds, for the "time" timeline


# --------------------------------------------------------------------------------------------- shared log

class Log:
    """Lines for the bottom of the screen. Also copied into the recording, if one is running."""

    def __init__(self):
        self.lines = collections.deque(maxlen=200)
        self.rec = None  # set once the Recorder exists

    def __call__(self, msg: str, level: str = "i"):
        self.lines.append((time.strftime("%H:%M:%S"), level, msg))
        if self.rec is not None:
            lvl = {"i": rr.TextLogLevel.INFO, "w": rr.TextLogLevel.WARN, "e": rr.TextLogLevel.ERROR}.get(level, "INFO")
            self.rec.write("log", rr.TextLog(msg, level=lvl), time.monotonic())


# --------------------------------------------------------------------------------------------- recording

def blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial3DView(origin="world", name="3D"),
                rrb.TextLogView(origin="log", name="Log"),
                row_shares=[3, 1],
            ),
            rrb.Vertical(
                rrb.Spatial2DView(origin="world/rover/camera/rgb", name="RGB"),
                rrb.Spatial2DView(origin="world/rover/camera/depth", name="Depth"),
                rrb.Horizontal(rrb.Spatial2DView(origin="stereo/left", name="Left"),
                               rrb.Spatial2DView(origin="stereo/right", name="Right")),
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(origin="rover/cmd", name="Command"),
                rrb.TimeSeriesView(origin="rover/motors/duty", name="Duty"),
                rrb.TimeSeriesView(origin="rover/motors/amps", name="Motor current (A)"),
                rrb.TimeSeriesView(origin="rover/imu/euler", name="Heading / roll / pitch (°)"),
                rrb.TimeSeriesView(origin="rover/power", name="Battery"),
            ),
            column_shares=[3, 3, 2],
        ),
        collapse_panels=True,
    )


class Recorder:
    """One .rrd file per start/stop.

    Every thread hands its data to a queue and moves on; one writer thread puts it in the file. So a slow disk can
    never hold up the drive loop or the serial link: if the queue fills, samples are dropped (and counted)."""

    QUEUE = 400  # items; at 24 fps that's a few seconds of camera frames

    def __init__(self, outdir: str, log: Log, layout=None):
        self.outdir = os.path.expanduser(outdir)
        self.log = log
        self.layout = layout or blueprint  # the viewer layout saved into each file
        self.lock = threading.Lock()  # guards self.rec, held only by the writer thread and start/stop/set_static
        self.q = queue.Queue(maxsize=self.QUEUE)
        self.rec = None
        self.recording = False   # producers check this before doing any work
        self.saving = False      # the last recording is still being written out
        self.path = None
        self.started = 0.0
        self.markers = 0
        self.errors = 0
        self.dropped = 0
        self.static = {}  # (path, archetype) -> archetype, written at the start of every recording
        threading.Thread(target=self._writer, daemon=True, name="recorder").start()

    @property
    def active(self) -> bool:
        return self.recording

    def set_static(self, path: str, obj) -> None:
        with self.lock:
            self.static[(path, type(obj).__name__)] = obj  # a path can hold several (Transform3D + Pinhole)
            if self.rec is not None:
                self.rec.log(path, obj, static=True)

    def start(self) -> None:
        if self.recording:
            return
        if self.saving:
            self.log("Still saving the last recording, try again in a moment", "w")
            return
        with self.lock:
            os.makedirs(self.outdir, exist_ok=True)
            self.path = os.path.join(self.outdir, datetime.now().strftime("teleop_%Y%m%d_%H%M%S.rrd"))
            rec = rr.RecordingStream("ugv_teleop")
            rec.save(self.path, default_blueprint=self.layout())
            for (path, _), obj in self.static.items():
                rec.log(path, obj, static=True)
            self.rec, self.started, self.markers, self.dropped, self.errors = rec, time.monotonic(), 0, 0, 0
        self.recording = True
        self.log(f"Recording to {self.path}")

    def stop(self, wait: bool = True) -> None:
        """Stop taking data, write out what's queued, close the file. wait=False returns at once (the UI)."""
        if not self.recording:
            return
        self.recording = False
        self.saving = True
        done = threading.Event()
        self.q.put(("__close__", done, None))  # behind everything already queued
        if wait:
            done.wait(60)
        else:
            threading.Thread(target=done.wait, args=(60,), daemon=True).start()

    def toggle(self) -> None:
        self.stop(wait=False) if self.recording else self.start()

    def marker(self) -> None:
        if not self.recording:
            self.log("Not recording: marker not saved", "w")
            return
        self.markers += 1
        self.log(f"MARKER {self.markers}")

    def write(self, path: str, obj, t_mono: float, block: bool = False) -> None:
        """Queue one sample. block=True (camera thread only) waits for room instead of dropping."""
        if not self.recording:
            return
        try:
            self.q.put((path, obj, t_mono), block=block, timeout=1.0 if block else None)
        except queue.Full:
            self.dropped += 1

    def write_series(self, path: str, times, values, block: bool = False) -> None:
        """Many samples of one scalar series in one go (an IMU batch): one queue item, one call to Rerun."""
        if not self.recording:
            return
        try:
            self.q.put(("__series__", (path, times, values), 0.0), block=block, timeout=1.0 if block else None)
        except queue.Full:
            self.dropped += len(times)

    def _writer(self) -> None:
        while True:
            path, obj, t = self.q.get()
            if path == "__series__":
                with self.lock:
                    if self.rec is not None:
                        try:
                            p, times, values = obj
                            self.rec.send_columns(p, indexes=[rr.TimeColumn("time", timestamp=[x + WALL_OFFSET for x in times])],
                                                  columns=rr.Scalars.columns(scalars=values))
                        except Exception:
                            self.errors += 1
                continue
            if path == "__close__":
                with self.lock:
                    rec, self.rec = self.rec, None
                if rec is not None:
                    for close in (rec.flush, rec.disconnect):  # disconnect closes the file sink
                        try:
                            close()
                        except Exception:
                            pass
                    size = os.path.getsize(self.path) / 1e6 if os.path.exists(self.path) else 0
                    extra = f", {self.dropped} samples dropped (disk too slow?)" if self.dropped else ""
                    self.saving = False
                    self.log(f"Saved {self.path} ({size:.0f} MB, {time.monotonic() - self.started:.0f} s{extra})")
                self.saving = False
                obj.set()
                continue
            with self.lock:
                if self.rec is None:
                    continue
                try:
                    self.rec.set_time("time", timestamp=t + WALL_OFFSET)
                    self.rec.log(path, obj)
                except Exception:  # never let a bad sample take the writer down
                    self.errors += 1


# --------------------------------------------------------------------------------------------- rover link

def find_port() -> str | None:
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid == ESPRESSIF_VID:
            return p.device
    for p in ports:
        if "ttyACM" in p.device or "usbmodem" in p.device:
            return p.device
    return None


class Rover:
    """Newline-JSON link to the Tink firmware (see firmware/README.md, "JSON protocol")."""

    def __init__(self, port: str | None, baud: int, tel_hz: int, rec: Recorder, log: Log):
        self.want_port, self.baud, self.tel_hz = port, baud, tel_hz
        self.rec, self.log = rec, log
        self.ser = None
        self.port = None
        self.wlock = threading.Lock()
        self.tel = None          # latest telemetry dict
        self.tel_t = 0.0         # monotonic time it arrived
        self.tel_count = 0
        self.tel_hz_seen = 0.0
        self.info = None
        self.last_err = None
        self.on_message = None   # called (on the serial thread) with any other message, e.g. "host_cmd"
        self.no_host = False     # the firmware doesn't know "host" (too old): stop sending it
        self.running = True
        self.mesh_relay = None   # --mesh-relay: a TeleopMeshRelay, set in main()
        threading.Thread(target=self._run, daemon=True, name="rover").start()

    @property
    def connected(self) -> bool:
        return self.ser is not None

    def send(self, obj: dict) -> bool:
        with self.wlock:
            if self.ser is None:
                return False
            try:
                self.ser.write((json.dumps(obj, separators=(",", ":")) + "\n").encode())
                return True
            except Exception as e:
                self.log(f"Serial write failed: {e}", "e")
                self._close()
                return False

    def _close(self):
        s, self.ser = self.ser, None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass

    def _open(self) -> bool:
        port = self.want_port or find_port()
        if port is None:
            return False
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, self.baud, 0.05
        # ESP32-S3 USB-Serial/JTAG resets the chip when RTS is asserted with DTR low; keep DTR up, RTS down.
        s.dtr, s.rts = True, False
        try:
            s.exclusive = True
        except Exception:
            pass
        try:
            s.open()
        except Exception as e:
            msg = f"Can't open {port}: {e}"
            if msg != self.last_err:  # retried every second: say it once
                self.log(msg, "e")
                self.last_err = msg
            return False
        self.last_err = None
        self.ser, self.port = s, port
        self.log(f"Connected to {port}")
        self.send({"t": "hello", "stream": self.tel_hz})  # first JSON line switches the link to JSON
        return True

    def _run(self):
        buf = b""
        partial = True  # the first line after opening is usually cut off
        last_try = 0.0
        hello_t = 0.0
        count_t = time.monotonic()
        while self.running:
            if self.ser is None:
                if time.monotonic() - last_try > 1.0:
                    last_try = time.monotonic()
                    if self._open():
                        buf, hello_t, partial = b"", time.monotonic(), True
                if self.ser is None:
                    time.sleep(0.1)
                    continue
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except Exception as e:
                self.log(f"Lost {self.port}: {e}", "e")
                self._close()
                self.tel = None
                continue
            now = time.monotonic()
            if chunk:
                buf += chunk
                *lines, buf = buf.split(b"\n")
                if partial and lines:
                    lines, partial = lines[1:], False
                for line in lines:
                    self._handle(line.strip(), now)
                if len(buf) > 65536:
                    buf = b""
            # No telemetry for 2 s: the board may have rebooted into text mode. Say hello again.
            if self.tel_hz and now - max(self.tel_t, hello_t) > 2.0:
                hello_t = now
                self.send({"t": "hello", "stream": self.tel_hz})
            if now - count_t >= 1.0:
                self.tel_hz_seen = self.tel_count / (now - count_t)
                self.tel_count, count_t = 0, now

    def _handle(self, line: bytes, now: float):
        if not line:
            return
        if not line.startswith(b"{"):
            self.log("board: " + line.decode(errors="replace"))
            return
        try:
            m = json.loads(line)
        except ValueError:
            return
        t = m.get("t")
        if t == "tel":
            self.tel, self.tel_t = m, now
            self.tel_count += 1
            if self.rec.active:
                log_telemetry(self.rec, m, now)
        elif t == "info":
            self.info = m
            self.log(f"Board: {m.get('board', '?')} fw {m.get('fw', '?')} ({m.get('chip', '')})")
        elif t == "log":
            self.log("board: " + str(m.get("msg", "")), m.get("l", "i"))
        elif t == "ack" and m.get("of") == "host" and not m.get("ok", True):
            if not self.no_host:
                self.no_host = True
                self.log("The board's firmware is too old to show recording on its web page: flash the latest", "w")
        elif t == "ack":
            if not m.get("ok", True) or m.get("msg"):
                self.log(f"{m.get('of')}: {'ok' if m.get('ok') else 'refused'} {m.get('msg', '')}",
                         "i" if m.get("ok") else "w")
        elif t == "mesh" and self.mesh_relay is not None:
            self.mesh_relay.feed(m)   # one non-blocking UDP send; never raises
        elif self.on_message is not None:
            self.on_message(m)


def log_telemetry(rec: Recorder, m: dict, t: float) -> None:
    mot = m.get("m") or {}
    for key, name in (("t", "target"), ("d", "duty"), ("a", "amps")):
        if key in mot:
            rec.write(f"rover/motors/{name}", rr.Scalars(mot[key]), t)
    rec.write("rover/state", rr.Scalars([float(bool(m.get("arm"))), float(bool(m.get("es"))),
                                       float(bool(m.get("fs")))]), t)
    imu = m.get("imu") or {}
    if imu.get("ok"):
        if "q" in imu:
            w, x, y, z = imu["q"]
            rec.write("world/rover", rr.Transform3D(rotation=rr.Quaternion(xyzw=[x, y, z, w])), t)
        for key, name in (("e", "euler"), ("g", "gyro"), ("a", "accel"), ("l", "linacc"), ("m", "mag"),
                          ("cal", "calib")):
            if key in imu:
                rec.write(f"rover/imu/{name}", rr.Scalars(imu[key]), t)
    pw = m.get("pw") or {}
    if pw.get("ok"):
        for key, name in (("v", "volts"), ("a", "amps"), ("pct", "percent")):
            if key in pw:
                rec.write(f"rover/power/{name}", rr.Scalars(pw[key]), t)


def rover_statics(rec: Recorder) -> None:
    rec.set_static("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP)
    rec.set_static("world/rover/body", rr.Boxes3D(half_sizes=[[0.2, 0.15, 0.06]], colors=[[255, 138, 0]]))
    for path, names in (("rover/motors/target", ["M1", "M2", "M3", "M4"]),
                        ("rover/motors/duty", ["M1", "M2", "M3", "M4"]),
                        ("rover/motors/amps", ["M1", "M2", "M3", "M4"]),
                        ("rover/state", ["armed", "e-stop", "failsafe"]),
                        ("rover/imu/euler", ["heading", "roll", "pitch"]),
                        ("rover/imu/gyro", ["x", "y", "z"]),
                        ("rover/imu/accel", ["x", "y", "z"]),
                        ("rover/imu/linacc", ["x", "y", "z"]),
                        ("rover/imu/mag", ["x", "y", "z"]),
                        ("rover/imu/calib", ["system", "gyro", "accel", "mag"]),
                        ("rover/cmd", ["throttle", "turn"]),
                        ("oak/imu/accel", ["x", "y", "z"]),
                        ("oak/imu/gyro", ["x", "y", "z"])):
        rec.set_static(path, rr.SeriesLines(names=names))


# --------------------------------------------------------------------------------------------- camera

class Camera:
    """OAK-D (depthai v3). Always running so the link is warm and the frame rate is visible; frames are only
    encoded and saved while recording."""

    def __init__(self, args, rec: Recorder, log: Log):
        self.args, self.rec, self.log = args, rec, log
        self.status = "starting"
        self.fps = {}
        self.running = True
        self.clock_offset = None  # added to the OAK's host-synced timestamps to get time.monotonic()
        threading.Thread(target=self._run, daemon=True, name="camera").start()

    def _run(self):
        import depthai as dai  # imported here so --no-camera works without depthai
        self.dai = dai
        last_err = None
        while self.running:
            try:
                self._session(dai)
            except Exception as e:
                self.status = f"error: {e}"
                if str(e) != last_err:  # retried every 3 s: say it once
                    self.log(f"Camera: {e}", "e")
                    last_err = str(e)
            if self.running:
                time.sleep(3)  # retry: unplugged, or still held by another program

    def _ts(self, msg) -> float:
        t = msg.getTimestamp().total_seconds()
        if self.clock_offset is None:
            gap = time.monotonic() - t
            self.clock_offset = gap if abs(gap) > 0.5 else 0.0  # same clock on Linux: offset stays 0
        return t + self.clock_offset

    def _session(self, dai):
        a = self.args
        self.status = "searching for the OAK on USB…"
        device = dai.Device()
        name = f"{device.getDeviceName()} USB {device.getUsbSpeed().name}"
        try:
            imu_name = device.getConnectedIMU()
        except Exception:
            imu_name = ""
        has_imu = bool(imu_name) and imu_name.upper() != "NONE"
        self.log(f"Camera: {name}, IMU {imu_name if has_imu else 'none'}")

        calib = device.readCalibration()
        K = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, W, H))
        KL = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_B, 640, 480))
        KR = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_C, 640, 480))
        # Camera on the rover: optical frame (x right, y down, z forward) -> rover (x forward, y left, z up).
        self.rec.set_static("world/rover/camera", rr.Transform3D(
            translation=a.cam_xyz, mat3x3=[[0, 0, 1], [-1, 0, 0], [0, -1, 0]]))
        self.rec.set_static("world/rover/camera", rr.Pinhole(
            image_from_camera=K, resolution=[W, H], camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.3))
        self.rec.set_static("stereo/left", rr.Pinhole(image_from_camera=KL, resolution=[640, 480]))
        self.rec.set_static("stereo/right", rr.Pinhole(image_from_camera=KR, resolution=[640, 480]))
        try:
            self.rec.set_static("calibration", rr.TextDocument(json.dumps(calib.eepromToJson(), indent=1),
                                                               media_type="text/plain"))
        except Exception:
            pass

        with dai.Pipeline(device) as p:
            rgb_out = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A).requestOutput(
                (W, H), dai.ImgFrame.Type.NV12, fps=a.fps)
            left_out = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B).requestOutput(
                (640, 480), fps=a.fps)
            right_out = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C).requestOutput(
                (640, 480), fps=a.fps)
            queues = {
                "rgb": rgb_out.createOutputQueue(maxSize=4, blocking=False),
                "left": left_out.createOutputQueue(maxSize=4, blocking=False),
                "right": right_out.createOutputQueue(maxSize=4, blocking=False),
            }
            if not a.no_depth:
                stereo = p.create(dai.node.StereoDepth).build(
                    left_out, right_out, presetMode=dai.node.StereoDepth.PresetMode.__members__[a.preset])
                stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
                stereo.setOutputSize(W, H)
                stereo.setLeftRightCheck(True)
                stereo.setSubpixel(True)
                queues["depth"] = stereo.depth.createOutputQueue(maxSize=4, blocking=False)
            if has_imu:
                imu = p.create(dai.node.IMU)
                imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
                imu.setBatchReportThreshold(5)
                imu.setMaxBatchReports(20)
                queues["imu"] = imu.out.createOutputQueue(maxSize=50, blocking=False)

            p.start()
            self.status = name
            counts = collections.Counter()
            last = time.monotonic()
            q = a.jpeg
            while self.running and p.isRunning():
                got = False
                rec = self.rec.active
                if (f := queues["rgb"].tryGet()) is not None:
                    got = True; counts["rgb"] += 1
                    if rec:
                        img = rr.Image(f.getCvFrame(), color_model="BGR")
                        self.rec.write("world/rover/camera/rgb", img.compress(jpeg_quality=q) if q else img,
                                       self._ts(f), block=True)
                if "depth" in queues and (f := queues["depth"].tryGet()) is not None:
                    got = True; counts["depth"] += 1
                    if rec:
                        self.rec.write("world/rover/camera/depth",
                                     rr.DepthImage(f.getFrame(), meter=1000.0, colormap="turbo",
                                                   depth_range=[200, 8000]), self._ts(f), block=True)
                for side in ("left", "right"):
                    if (f := queues[side].tryGet()) is not None:
                        got = True; counts[side] += 1
                        if rec:
                            arr = f.getCvFrame()
                            img = rr.Image(arr, color_model="L" if arr.ndim == 2 else "BGR")
                            if q and not a.lossless:
                                img = img.compress(jpeg_quality=q)
                            self.rec.write(f"stereo/{side}", img, self._ts(f), block=True)
                if "imu" in queues:
                    for msg in queues["imu"].tryGetAll():
                        got = True
                        for pk in msg.packets:
                            counts["imu"] += 1
                            if rec:
                                ac, gy = pk.acceleroMeter, pk.gyroscope
                                self.rec.write("oak/imu/accel", rr.Scalars([ac.x, ac.y, ac.z]), self._ts(ac))
                                self.rec.write("oak/imu/gyro", rr.Scalars([gy.x, gy.y, gy.z]), self._ts(gy))
                now = time.monotonic()
                if now - last >= 1.0:
                    self.fps = {k: v / (now - last) for k, v in counts.items()}
                    counts.clear()
                    last = now
                if not got:
                    time.sleep(0.002)
        self.status = "closed"


# --------------------------------------------------------------------------------------------- keys + screen

DRIVE = {  # key name -> (throttle, turn) direction
    "w": (1, 0), "up": (1, 0), "s": (-1, 0), "down": (-1, 0),
    "a": (0, -1), "left": (0, -1), "d": (0, 1), "right": (0, 1),
    "q": (1, -0.5), "e": (1, 0.5), "z": (-1, -0.5), "c": (-1, 0.5),
}
MOTOR_STATE = ["off", "idle", "run", "noload", "FAULT", "probe"]
PRESS, REPEAT, RELEASE = 1, 2, 3
# kitty keyboard protocol flags: 1 disambiguate, 2 report press/repeat/release, 8 every key as an escape code
# (needed for releases of plain letters). Supported by kitty, WezTerm, Ghostty, foot, iTerm2, Alacritty and others.
KITTY_FLAGS = 1 | 2 | 8


class KeyReader:
    """Turns terminal input bytes into (key name, event) pairs.

    Plain terminals only send key presses (and auto-repeats of them). Terminals that speak the kitty keyboard
    protocol also send real releases: then driving follows the keys exactly, and several can be held at once."""

    ARROWS = {"A": "up", "B": "down", "C": "right", "D": "left"}

    def __init__(self):
        self.buf = []
        self.esc_t = None

    def feed(self, b: int) -> None:
        self.buf.append(b)

    def events(self, now: float) -> list:
        out, buf = [], self.buf
        while buf:
            b = buf[0]
            if b != 27:
                buf.pop(0)
                if b == 3:
                    out.append(("ctrl-c", PRESS))
                elif b == 4:
                    out.append(("ctrl-d", PRESS))
                elif b in (10, 13):
                    out.append(("enter", PRESS))
                elif 32 <= b < 127:
                    out.append((chr(b).lower(), PRESS))
                continue
            if len(buf) == 1:  # a lone ESC, or the start of a sequence still on its way
                if self.esc_t is None:
                    self.esc_t = now
                if now - self.esc_t > 0.05:
                    buf.pop(0)
                    self.esc_t = None
                    out.append(("esc", PRESS))
                break
            self.esc_t = None
            if buf[1] == ord("O"):  # SS3 arrows
                if len(buf) < 3:
                    break
                f = chr(buf[2])
                del buf[:3]
                if f in self.ARROWS:
                    out.append((self.ARROWS[f], PRESS))
                continue
            if buf[1] != ord("["):  # Alt+key: drop the ESC, keep the key
                buf.pop(0)
                continue
            i = 2
            while i < len(buf) and not 0x40 <= buf[i] <= 0x7E:
                i += 1
            if i >= len(buf):
                if len(buf) > 64:
                    buf.clear()
                break
            params, final = bytes(buf[2:i]).decode(errors="replace"), chr(buf[i])
            del buf[:i + 1]
            try:
                ev = self._csi(params, final)
            except ValueError:
                ev = None
            if ev:
                out.append(ev)
        return out

    def _csi(self, params: str, final: str):
        if params.startswith("?"):
            return ("kitty-ok", PRESS) if final == "u" else None  # reply to the support query (or DA reply)
        if params == "" and final in "IO":
            return ("focus-in" if final == "I" else "focus-out", PRESS)
        parts = params.split(";")
        mods, ev = 1, PRESS
        if len(parts) > 1 and parts[1]:
            m = parts[1].split(":")
            mods = int(m[0] or 1)
            if len(m) > 1 and m[1]:
                ev = int(m[1])
        if final == "u":
            code = int(parts[0].split(":")[0] or 0)
            ctrl = (mods - 1) & 4
            if ctrl and code in (99, 100):
                return ("ctrl-c" if code == 99 else "ctrl-d", ev)
            if code == 13:
                return ("enter", ev)
            if code == 27:
                return ("esc", ev)
            if 32 <= code < 127:
                return (chr(code).lower(), ev)
            return None  # modifier keys, keypad, function keys
        if final in self.ARROWS:
            return (self.ARROWS[final], ev)
        return None


class Teleop:
    def __init__(self, args, rover: Rover, cam: Camera | None, rec: Recorder, log: Log):
        self.a, self.rover, self.cam, self.rec, self.log = args, rover, cam, rec, log
        self.speed = args.speed
        self.latch = False
        self.dir = (0.0, 0.0)
        self.moving_until = 0.0  # keep sending zeros briefly after a release so the board ramps down cleanly
        self.cmd = (0.0, 0.0)
        self.kitty = False       # terminal reports real key releases
        self.held = {}           # kitty mode: drive key -> time of its last press/repeat
        # auto-repeat mode: hold until a deadline that each repeat pushes out, learned from how repeats arrive
        self.deadline = 0.0
        self.last_key = None
        self.last_key_t = 0.0
        self.awaiting_first_repeat = False
        self.gaps = collections.deque(maxlen=400)   # time between repeats of a held key (~10 s of holding)
        self.delays = collections.deque(maxlen=20)  # time from a press to its first repeat
        # The drive loop runs on its own thread; this lock keeps key handling and it from interleaving.
        self.dlock = threading.Lock()
        self.running = True
        # Diagnostics, shown on the Drive panel: which part stutters, if anything does
        self.last_send = 0.0
        self.was_sending = False
        self.send_gaps = collections.deque()  # (time, gap between drive commands) while driving, last 5 s
        self.sends, self.send_rate, self.rate_t = 0, 0.0, time.monotonic()
        self.key_stalls = 0      # auto-repeats paused long enough that the rover stopped
        self.fs_events = 0       # board failsafe tripped while we were driving
        self.prev_fs = False
        self.last_warn = 0.0

    # ---- auto-repeat timing

    def release_timeout(self) -> float:
        """How long after the last repeat a key counts as released. Covers the slowest repeats seen recently
        (network jitter over SSH), within --hold-repeat .. --hold-max."""
        if len(self.gaps) < 8:
            return self.a.hold_repeat
        # The slowest recent gap, not a percentile: a stall every few seconds is rare but is exactly what stutters.
        return min(self.a.hold_max, max(self.a.hold_repeat, 1.2 * max(self.gaps) + 0.03))

    def first_hold(self) -> float:
        """How long one press drives before the first auto-repeat must arrive: the keyboard's repeat delay."""
        if not self.delays:
            return self.a.hold_first
        d = sorted(self.delays)[len(self.delays) // 2]
        return min(1.0, max(0.25, 1.15 * d + 0.05))

    def _repeat_drive(self, name: str, now: float) -> None:
        gap = now - self.last_key_t
        if name == self.last_key and gap < 1.0:
            if now > self.deadline:  # the rover had already stopped: the key repeats paused too long
                self.key_stalls += 1
                self._warn(now, f"Key repeats paused {gap * 1000:.0f} ms: the rover stopped briefly "
                                "(terminal / SSH lag; see the input line)")
            if self.awaiting_first_repeat:
                self.delays.append(gap)
                self.awaiting_first_repeat = False
            elif gap < self.a.hold_max:  # longer gaps are a release and a new press: can't be bridged anyway
                self.gaps.append(gap)
            self.deadline = now + self.release_timeout()
        else:
            self.awaiting_first_repeat = True
            self.deadline = now + self.first_hold()
        self.dir = DRIVE[name]
        self.last_key, self.last_key_t = name, now

    def _warn(self, now: float, msg: str) -> None:
        if now - self.last_warn > 2.0:  # at most one every 2 s
            self.last_warn = now
            self.log(msg, "w")

    def worst_gap(self) -> float:
        return max((g for _, g in self.send_gaps), default=0.0)

    # ---- keys

    def enable_kitty(self) -> None:
        if not self.kitty:
            self.kitty = True
            os.write(1, f"\x1b[>{KITTY_FLAGS}u\x1b[?1004h".encode())  # push flags; report focus in/out
            self.log("Terminal reports key releases: driving follows the keys exactly")

    def disable_kitty(self) -> None:
        if self.kitty:
            os.write(1, b"\x1b[<u\x1b[?1004l")
            self.kitty = False

    def key(self, name: str, ev: int, now: float) -> bool:
        """Handle one key event. Returns False to quit."""
        if name in ("ctrl-c", "ctrl-d"):
            return ev != PRESS
        if name == "kitty-ok":
            self.enable_kitty()
            return True
        if name == "focus-out":  # releases can't arrive while another window has the keyboard
            self.held.clear()
            return True
        if name in DRIVE:
            if self.latch:
                if ev == PRESS:
                    self.dir = DRIVE[name]
            elif self.kitty:
                if ev == RELEASE:
                    self.held.pop(name, None)
                else:
                    self.held[name] = now
            else:
                self._repeat_drive(name, now)
            return True
        if ev != PRESS:
            return True
        self.last_key = None
        if name == " ":
            self.dir = (0.0, 0.0)
            self.held.clear()
            self.rover.send({"t": "stop"})
            self.log("stop")
        elif name == "g":
            self.rover.send({"t": "arm"})
            self.log("arm")
        elif name == "b":
            self.dir = (0.0, 0.0)
            self.held.clear()
            self.rover.send({"t": "disarm"})
            self.log("disarm")
        elif name == "x":
            self.dir = (0.0, 0.0)
            self.held.clear()
            self.rover.send({"t": "estop"})
            self.log("EMERGENCY STOP", "w")
        elif len(name) == 1 and name.isdigit():
            self.speed = 1.0 if name == "0" else int(name) / 10
        elif name in ("-", "_"):
            self.speed = max(0.05, round(self.speed - 0.05, 2))
        elif name in ("=", "+"):
            self.speed = min(1.0, round(self.speed + 0.05, 2))
        elif name == "l":
            self.latch = not self.latch
            self.dir = (0.0, 0.0)
            self.held.clear()
            self.log(f"latch mode {'on' if self.latch else 'off'}")
        elif name == "r":
            self.rec.toggle()
        elif name == "m":
            self.rec.marker()
        return True

    def tick(self, now: float) -> None:
        """Called at the drive rate (20 Hz)."""
        if self.latch:
            pass
        elif self.kitty:
            # Release events are what stop the rover; this only catches one that never arrived.
            for k in [k for k, t in self.held.items() if now - t > self.a.hold_safety]:
                del self.held[k]
            y = sum(DRIVE[k][0] for k in self.held)
            x = sum(DRIVE[k][1] for k in self.held)
            self.dir = (max(-1.0, min(1.0, y)), max(-1.0, min(1.0, x)))
        elif now > self.deadline:
            self.dir = (0.0, 0.0)
        y = self.dir[0] * self.speed
        x = self.dir[1] * self.speed * self.a.turn
        if y or x:
            self.moving_until = now + 0.3
        sent = False
        if now <= self.moving_until:
            sent = self.rover.send({"t": "drive", "y": round(y, 3), "x": round(x, 3)})
            if sent:
                if self.was_sending:  # only gaps inside a stream of commands, not pauses between drives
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
        if fs and not self.prev_fs and now - self.last_send < 0.3:  # tripped although we are sending
            self.fs_events += 1
            self._warn(now, f"Board failsafe tripped while driving (worst command gap {self.worst_gap() * 1000:.0f} ms)")
        self.prev_fs = fs
        if (y, x) != self.cmd or self.rec.active:
            self.rec.write("rover/cmd", rr.Scalars([y, x]), now)
        self.cmd = (y, x)

    # ---- main loop

    def run(self, scr) -> None:
        curses.raw()  # Ctrl+C arrives as a key, so the quit path always stops the rover
        curses.curs_set(0)
        ui = Screen(scr)
        scr.keypad(False)  # escape sequences are parsed by KeyReader (it also understands the kitty protocol)
        scr.timeout(10)
        reader = KeyReader()
        if not self.a.no_kitty:
            os.write(1, b"\x1b[?u\x1b[c")  # ask for kitty keyboard support (DA after it, so old terminals answer too)
        self.drive_thread = threading.Thread(target=self._drive_loop, daemon=True, name="drive")
        self.drive_thread.start()
        next_draw = time.monotonic()
        try:
            while True:
                k = scr.getch()
                while k != -1:
                    if k == curses.KEY_RESIZE:
                        scr.clear()
                    elif 0 <= k < 256:
                        reader.feed(k)
                    k = scr.getch()
                now = time.monotonic()
                for name, ev in reader.events(now):
                    with self.dlock:
                        ok = self.key(name, ev, now)
                    if not ok:
                        return
                if now >= next_draw:
                    ui.draw(self)
                    next_draw = now + 0.1
        finally:
            self.running = False
            self.disable_kitty()

    def _drive_loop(self) -> None:
        """Drive commands at a steady rate, whatever the screen, the keys or the recording are doing."""
        period = 1 / self.a.rate
        nxt = time.monotonic()
        while self.running:
            now = time.monotonic()
            with self.dlock:
                self.tick(now)
            nxt += period
            if nxt < now:  # fell behind (machine busy): don't burst to catch up
                nxt = now + period
            time.sleep(max(0.0, nxt - time.monotonic()))


class Screen:
    """The curses dashboard: rover, drive, camera and recording panels, the keys, and the log."""

    MIN_W, MIN_H = 84, 31

    def __init__(self, scr):
        self.scr = scr
        curses.start_color()
        curses.use_default_colors()
        grey = 8 if curses.COLORS >= 16 else curses.COLOR_WHITE
        pairs = {
            "red": (curses.COLOR_RED, -1), "green": (curses.COLOR_GREEN, -1), "yellow": (curses.COLOR_YELLOW, -1),
            "cyan": (curses.COLOR_CYAN, -1), "magenta": (curses.COLOR_MAGENTA, -1), "grey": (grey, -1),
            "b_red": (curses.COLOR_WHITE, curses.COLOR_RED), "b_green": (curses.COLOR_BLACK, curses.COLOR_GREEN),
            "b_yellow": (curses.COLOR_BLACK, curses.COLOR_YELLOW), "b_cyan": (curses.COLOR_BLACK, curses.COLOR_CYAN),
            "b_grey": (curses.COLOR_WHITE, grey),
        }
        self.c = {}
        for i, (name, (fg, bg)) in enumerate(pairs.items(), start=1):
            curses.init_pair(i, fg, bg)
            self.c[name] = curses.color_pair(i)
        self.blink = 0

    # drawing primitives (all clipped, so a small terminal never raises)

    def put(self, y, x, s, attr=0):
        h, w = self.scr.getmaxyx()
        if 0 <= y < h and 0 <= x < w - 1:
            try:
                self.scr.addnstr(y, x, s, w - 1 - x, attr)
            except curses.error:
                pass

    def box(self, y, x, h, w, title, color):
        line = self.c["grey"]
        self.put(y, x, "╭" + "─" * (w - 2) + "╮", line)
        for r in range(1, h - 1):
            self.put(y + r, x, "│", line)
            self.put(y + r, x + w - 1, "│", line)
        self.put(y + h - 1, x, "╰" + "─" * (w - 2) + "╯", line)
        self.put(y, x + 2, f" {title} ", color | curses.A_BOLD)

    @staticmethod
    def signed_bar(v, half):
        n = int(round(min(1.0, abs(v)) * half))
        left = (" " * (half - n) + "█" * n) if v < 0 else " " * half
        right = ("█" * n + " " * (half - n)) if v > 0 else " " * half
        return left, right

    def gauge(self, y, x, frac, width, color):
        n = int(round(max(0.0, min(1.0, frac)) * width))
        self.put(y, x, "▰" * n, color)
        self.put(y, x + n, "▱" * (width - n), self.c["grey"])

    # panels

    def draw(self, t: "Teleop"):
        scr, c = self.scr, self.c
        self.blink = (self.blink + 1) % 10
        scr.erase()
        H, W = scr.getmaxyx()
        if W < self.MIN_W or H < self.MIN_H:
            self.put(0, 0, f"UGV teleop: make the terminal at least {self.MIN_W}x{self.MIN_H} "
                           f"(now {W}x{H}). Keys still work.", c["yellow"])
            scr.refresh()
            return

        # header bar
        self.put(0, 0, " " * (W - 1), c["b_cyan"])
        self.put(0, 1, " UGV TELEOP ", c["b_cyan"] | curses.A_BOLD)
        if t.rec.active:
            dur = time.monotonic() - t.rec.started
            dot = "●" if self.blink < 6 else " "
            tag = f" {dot} REC {int(dur // 60):02d}:{int(dur % 60):02d} "
            self.put(0, W - len(tag) - 2, tag, c["b_red"] | curses.A_BOLD)
        else:
            tag = " ○ NOT RECORDING "
            self.put(0, W - len(tag) - 2, tag, c["b_grey"])
        self.put(0, 15, time.strftime("%H:%M:%S"), c["b_cyan"])

        lw = (W - 1) // 2
        rw = W - 1 - lw
        y = 1
        self.rover_panel(t, y, 0, 11, lw)
        self.drive_panel(t, y, lw, 11, rw)
        y += 11
        self.camera_panel(t, y, 0, 7, lw)
        self.record_panel(t, y, lw, 7, rw)
        y += 7
        self.keys_panel(y, 0, 6, W - 1)
        y += 6
        self.log_panel(t, y, 0, H - y, W - 1)
        scr.refresh()

    def rover_panel(self, t, y, x, h, w):
        c, r, tel = self.c, t.rover, t.rover.tel
        self.box(y, x, h, w, "ROVER", c["cyan"])
        if r.connected:
            self.put(y + 1, x + 2, "link  ", c["grey"])
            self.put(y + 1, x + 8, f"● {r.port}", c["green"])
            self.put(y + 1, x + 10 + len(r.port) + 1, f"{r.tel_hz_seen:4.0f} Hz", c["grey"])
        else:
            self.put(y + 1, x + 2, "link  ", c["grey"])
            self.put(y + 1, x + 8, "○ searching for the board on USB…", c["yellow"])
        stale = tel is None or time.monotonic() - r.tel_t > 1.5
        self.put(y + 2, x + 2, "state ", c["grey"])
        if stale:
            self.put(y + 2, x + 8, " NO TELEMETRY ", c["b_grey"])
            return
        if tel.get("es"):
            self.put(y + 2, x + 8, " E-STOP ", c["b_red"] | curses.A_BOLD)
            self.put(y + 2, x + 17, str(tel.get("why", ""))[: w - 19], c["red"])
        elif tel.get("arm"):
            self.put(y + 2, x + 8, " ARMED ", c["b_green"] | curses.A_BOLD)
            extra = "failsafe: idle" if tel.get("fs") else f"driver {tel.get('src') or '-'}"
            self.put(y + 2, x + 16, f"{extra}  · allowed {tel.get('lock', '-')}", c["grey"])
        else:
            self.put(y + 2, x + 8, " DISARMED ", c["b_yellow"] | curses.A_BOLD)
            self.put(y + 2, x + 19, "press g to arm", c["grey"])

        pw = tel.get("pw") or {}
        self.put(y + 3, x + 2, "batt  ", c["grey"])
        if pw.get("ok"):
            pct = pw.get("pct", 0) or 0
            col = c["green"] if pct > 40 else c["yellow"] if pct > 15 else c["red"]
            self.gauge(y + 3, x + 8, pct / 100, 10, col)
            self.put(y + 3, x + 19, f"{pct:3.0f}%  {pw.get('v', 0):5.2f} V  {pw.get('a', 0):5.1f} A", col)
        else:
            self.put(y + 3, x + 8, "no INA226", c["grey"])

        imu = tel.get("imu") or {}
        self.put(y + 4, x + 2, "imu   ", c["grey"])
        if imu.get("ok") and "e" in imu:
            hd, rl, pt = imu["e"]
            self.put(y + 4, x + 8, f"hdg {hd:5.1f}°  roll {rl:+5.1f}°  pitch {pt:+5.1f}°")
        else:
            self.put(y + 4, x + 8, "no BNO055", c["grey"])

        m = tel.get("m") or {}
        if "d" in m:
            self.put(y + 5, x + 2, "motor  duty                amps  state", c["grey"])
            half = 6
            for i in range(4):
                d, a, s = m["d"][i], m["a"][i], m["s"][i]
                l, rgt = self.signed_bar(d, half)
                yy = y + 6 + i
                if yy >= y + h - 1:
                    break
                self.put(yy, x + 2, f"M{i + 1}", curses.A_BOLD)
                self.put(yy, x + 6, l, c["magenta"])
                self.put(yy, x + 6 + half, "│", c["grey"])
                self.put(yy, x + 7 + half, rgt, c["green"])
                self.put(yy, x + 8 + 2 * half, f"{d:+.2f}")
                self.put(yy, x + 28, f"{a:4.1f}")
                st = MOTOR_STATE[s] if 0 <= s < len(MOTOR_STATE) else "?"
                col = c["red"] if st == "FAULT" else c["yellow"] if st == "noload" else \
                    c["green"] if st == "run" else c["grey"]
                self.put(yy, x + 34, st, col)

    def drive_panel(self, t, y, x, h, w):
        c = self.c
        self.box(y, x, h, w, "DRIVE", c["green"])
        thr, trn = t.cmd
        half = max(6, min(14, (w - 30) // 2))
        for i, (name, v) in enumerate((("throttle", thr), ("turn", trn))):
            l, rgt = self.signed_bar(v, half)
            yy = y + 1 + i
            self.put(yy, x + 2, f"{name:9s}", c["grey"])
            self.put(yy, x + 11, "▕" + l, c["magenta"])
            self.put(yy, x + 12 + half, "┃", c["grey"])
            self.put(yy, x + 13 + half, rgt + "▏", c["green"])
            self.put(yy, x + 15 + 2 * half, f"{v:+.2f}", curses.A_BOLD)
        self.put(y + 3, x + 2, "speed    ", c["grey"])
        self.gauge(y + 3, x + 12, t.speed, 2 * half + 1, c["cyan"])
        self.put(y + 3, x + 15 + 2 * half, f"{t.speed * 100:3.0f}%", curses.A_BOLD)
        self.put(y + 4, x + 2, "mode     ", c["grey"])
        if t.latch:
            self.put(y + 4, x + 12, " LATCH ", c["b_yellow"] | curses.A_BOLD)
            self.put(y + 4, x + 20, "keys keep driving until space", c["grey"])
        else:
            self.put(y + 4, x + 12, " HOLD ", c["b_cyan"] | curses.A_BOLD)
            self.put(y + 4, x + 19, "drives while a key is held", c["grey"])

        # key pad, lit for the direction being driven
        sy = (t.dir[0] > 0) - (t.dir[0] < 0)
        sx = (t.dir[1] > 0) - (t.dir[1] < 0)
        active = PAD_DIRS.get((sy, sx))
        for r, row in enumerate(("qwe", "asd", "zxc")):
            for col, ch in enumerate(row):
                yy, xx = y + 5 + r, x + 4 + col * 5
                if ch == "x":
                    self.put(yy, xx, " ·  " if active else " ■  ", c["grey"] if active else c["red"])
                elif ch == active:
                    self.put(yy, xx, f" {ch.upper()}  ", c["b_green"] | curses.A_BOLD)
                else:
                    self.put(yy, xx, f" {ch}  ", c["grey"])
        hint = ["arrows work too", "space = stop", "x = E-STOP"]
        for i, s in enumerate(hint):
            self.put(y + 5 + i, x + 22, s, c["grey"])
        self.put(y + 8, x + 2, "input    ", c["grey"])
        if t.kitty:
            self.put(y + 8, x + 12, "● key press + release", c["green"])
            self.put(y + 8, x + 34, "w+a / w+d arc", c["grey"])
        else:
            self.put(y + 8, x + 12, "◐ auto-repeat", c["yellow"])
            self.put(y + 8, x + 26, f"release after {t.release_timeout():.2f} s", c["grey"])
        # what stutters, if anything: keys arriving late, commands sent late, or the board timing out
        gap = t.worst_gap() * 1000
        self.put(y + 9, x + 2, "health   ", c["grey"])
        cells = [(f"{t.send_rate:2.0f} cmd/s", c["green"] if t.send_rate == 0 or t.send_rate > 0.8 * t.a.rate
                  else c["yellow"]),
                 (f"gap {gap:3.0f} ms", c["green"] if gap < 120 else c["yellow"] if gap < 300 else c["red"]),
                 (f"key stalls {t.key_stalls}", c["green"] if not t.key_stalls else c["yellow"]),
                 (f"failsafe {t.fs_events}", c["green"] if not t.fs_events else c["red"])]
        xx = x + 12
        for text, col in cells:
            self.put(y + 9, xx, text, col)
            xx += len(text) + 2

    def camera_panel(self, t, y, x, h, w):
        c = self.c
        self.box(y, x, h, w, "CAMERA", c["magenta"])
        if t.cam is None:
            self.put(y + 1, x + 2, "off (--no-camera)", c["grey"])
            return
        st = t.cam.status
        col = c["red"] if st.startswith("error") else c["green"] if "USB" in st else c["yellow"]
        self.put(y + 1, x + 2, ("● " if col == c["green"] else "○ ") + st[: w - 6], col)
        streams = ["rgb", "depth", "left", "right", "imu"]
        for i, s in enumerate(streams):
            fps = t.cam.fps.get(s)
            yy, xx = y + 2 + i % 3, x + 2 + (i // 3) * ((w - 4) // 2)
            if yy >= y + h - 1:
                continue
            self.put(yy, xx, f"{s:6s}", c["grey"])
            if fps is None:
                self.put(yy, xx + 7, "  —", c["grey"])
            else:
                target = t.a.fps if s != "imu" else 200
                ok = fps >= 0.8 * target
                self.put(yy, xx + 7, f"{fps:5.1f}", c["green"] if ok else c["yellow"])
                self.put(yy, xx + 13, "fps" if s != "imu" else "Hz", c["grey"])
        rec = "saving" if t.rec.active else "idle (live only)"
        self.put(y + h - 2, x + 2, f"jpeg {t.a.jpeg or 'off'}  · mono {'raw' if t.a.lossless else 'jpeg'}  · {rec}",
                 c["grey"])

    def record_panel(self, t, y, x, h, w):
        c, rec = self.c, t.rec
        self.box(y, x, h, w, "RECORDING", c["red"])
        if rec.active:
            dur = time.monotonic() - rec.started
            size = os.path.getsize(rec.path) / 1e6 if os.path.exists(rec.path) else 0
            dot = "●" if self.blink < 6 else "○"
            self.put(y + 1, x + 2, f"{dot} RECORDING", c["red"] | curses.A_BOLD)
            self.put(y + 1, x + 15, f"{int(dur // 60):02d}:{int(dur % 60):02d}   {size:7.1f} MB"
                                    f"   {size / max(dur, 1):4.1f} MB/s", curses.A_BOLD)
            self.put(y + 2, x + 2, "file  ", c["grey"])
            self.put(y + 2, x + 8, os.path.basename(rec.path))
            self.put(y + 3, x + 2, "marks ", c["grey"])
            self.put(y + 3, x + 8, str(rec.markers))
            q = rec.q.qsize()
            self.put(y + 4, x + 2, "queue ", c["grey"])
            self.put(y + 4, x + 8, f"{q}/{rec.QUEUE}" + (f"   dropped {rec.dropped}" if rec.dropped else ""),
                     c["red"] if rec.dropped else c["yellow"] if q > rec.QUEUE // 2 else c["grey"])
            self.put(y + 5, x + 2, "r stop & save    m drop a marker", c["grey"])
        else:
            self.put(y + 1, x + 2, "◌ saving…" if rec.saving else "○ not recording",
                     c["yellow"] if rec.saving else c["grey"] | curses.A_BOLD)
            self.put(y + 2, x + 2, "folder ", c["grey"])
            self.put(y + 2, x + 9, rec.outdir[: w - 11])
            if rec.path:
                self.put(y + 3, x + 2, "last   ", c["grey"])
                self.put(y + 3, x + 9, os.path.basename(rec.path)[: w - 11])
            self.put(y + 5, x + 2, "r start a new recording, any time", c["grey"])

    def keys_panel(self, y, x, h, w):
        c = self.c
        self.box(y, x, h, w, "KEYS", c["yellow"])
        rows = [
            [("w a s d ↑←↓→", "drive"), ("q e z c", "arcs"), ("space", "stop"), ("l", "hold / latch")],
            [("g", "arm"), ("b", "disarm"), ("x", "E-STOP"), ("1-9 0", "speed 10-100%"), ("- =", "speed ∓5%")],
            [("r", "record start / stop"), ("m", "marker"), ("Ctrl+C", "quit (stops + disarms)")],
        ]
        for i, row in enumerate(rows):
            xx = x + 2
            for k, desc in row:
                self.put(y + 1 + i, xx, f" {k} ", c["b_grey"] | curses.A_BOLD)
                self.put(y + 1 + i, xx + len(k) + 3, desc, c["grey"])
                xx += len(k) + len(desc) + 6

    def log_panel(self, t, y, x, h, w):
        c = self.c
        self.box(y, x, h, w, "LOG", c["grey"])
        lines = list(t.log.lines)[-(h - 2):] if h > 2 else []
        for i, (ts, lvl, msg) in enumerate(lines):
            col = c["red"] if lvl == "e" else c["yellow"] if lvl == "w" else 0
            self.put(y + 1 + i, x + 2, ts, c["grey"])
            self.put(y + 1 + i, x + 11, msg[: w - 13], col)


PAD_DIRS = {(1, 0): "w", (-1, 0): "s", (0, -1): "a", (0, 1): "d",
            (1, -1): "q", (1, 1): "e", (-1, -1): "z", (-1, 1): "c"}  # sign of (throttle, turn) -> key


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the first Espressif USB device, else /dev/ttyACM*)")
    ap.add_argument("--baud", type=int, default=115200, help="only matters on a real UART such as /dev/ttyTHS1")
    ap.add_argument("--tel-hz", type=int, default=20, help="board telemetry rate (default 20; use 5 on a 115200 UART)")
    ap.add_argument("--rate", type=float, default=20, help="drive command rate, Hz (default 20)")
    ap.add_argument("--speed", type=float, default=0.4, help="starting speed, 0-1 (default 0.4)")
    ap.add_argument("--turn", type=float, default=1.0, help="turn input scale, on top of the board's ctrl.turn")
    ap.add_argument("--hold-first", type=float, default=0.55,
                    help="s a key press drives before key auto-repeat must take over (default 0.55)")
    ap.add_argument("--hold-repeat", type=float, default=0.15,
                    help="s after the last auto-repeat before stopping, at least (default 0.15; it adapts upward "
                         "to the slowest repeats seen, up to --hold-max)")
    ap.add_argument("--hold-max", type=float, default=0.7,
                    help="s, upper limit of that adaptive release time (default 0.7)")
    ap.add_argument("--hold-safety", type=float, default=1.0,
                    help="s, with real key releases: drop a key that sent no event for this long (default 1.0)")
    ap.add_argument("--no-kitty", action="store_true",
                    help="don't use the kitty keyboard protocol even if the terminal supports it")
    ap.add_argument("--out", default="~/ugv_recordings", help="folder for .rrd files")
    ap.add_argument("--record", action="store_true", help="start recording immediately")
    ap.add_argument("--no-camera", action="store_true", help="no OAK-D: drive and record telemetry only")
    ap.add_argument("--fps", type=float, default=24, help="camera frame rate (default 24)")
    ap.add_argument("--jpeg", type=int, default=90, help="JPEG quality for colour and mono (0 = raw; default 90)")
    ap.add_argument("--lossless", action="store_true", help="save the mono stereo pair raw (for VSLAM); much larger")
    ap.add_argument("--no-depth", action="store_true", help="don't compute or save stereo depth")
    ap.add_argument("--preset", default="DEFAULT", help="stereo depth preset, e.g. DEFAULT, ROBOTICS, FAST_DENSITY")
    ap.add_argument("--cam-xyz", type=float, nargs=3, default=[0.15, 0.0, 0.10], metavar=("X", "Y", "Z"),
                    help="camera position on the rover, m, x forward y left z up (3D view only)")
    ap.add_argument("--mesh-relay", action="store_true",
                    help="pass ProxiMesh mesh messages (UWB position, mesh status) between proximesh_ros on this "
                         "machine (UDP 127.0.0.1:47830 / 47831) and the Glyph. Needs the glyph_mesh_zone firmware")
    args = ap.parse_args()

    log = Log()
    rec = Recorder(args.out, log)
    log.rec = rec
    rover_statics(rec)
    rover = Rover(args.port, args.baud, args.tel_hz, rec, log)
    if args.mesh_relay:
        from teleop_mesh_relay import TeleopMeshRelay  # imported here: without the flag nothing of it runs
        rover.mesh_relay = TeleopMeshRelay(rover.send, log=log)
    cam = None if args.no_camera else Camera(args, rec, log)
    if args.record:
        rec.start()

    tele = Teleop(args, rover, cam, rec, log)
    locale.setlocale(locale.LC_ALL, "")  # box drawing characters

    # An SSH drop (SIGHUP), a closed terminal window or `kill` (SIGTERM) must still stop the rover and close the
    # recording: a .rrd that is never closed is cut off mid-chunk and the viewer refuses it.
    class Hangup(Exception):
        pass

    def on_signal(signum, _frame):
        raise Hangup(signal.Signals(signum).name)

    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, on_signal)
    try:
        curses.wrapper(tele.run)
    except (KeyboardInterrupt, Hangup, curses.error):  # curses.error: the terminal went away under endwin()
        pass
    finally:
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, signal.SIG_IGN)  # nothing may interrupt the shutdown below
        tele.running = False
        if rover.mesh_relay is not None:
            rover.mesh_relay.stop()  # before the stop and disarm below: it sends nothing to the board after this
        if getattr(tele, "drive_thread", None) is not None:
            tele.drive_thread.join(0.5)  # so no drive command can follow the stop below
        for _ in range(3):  # stop and disarm before anything else
            rover.send({"t": "stop"})
        rover.send({"t": "disarm"})
        rec.stop()
        rover.running = False
        if cam is not None:
            cam.running = False
        time.sleep(0.2)
        try:  # the terminal may be gone (SSH dropped)
            for _, _, msg in list(log.lines)[-3:]:
                print(msg)
            if rover.mesh_relay is not None:  # slow_sends should be 0 (README.md)
                print("Mesh relay:", json.dumps(rover.mesh_relay.stats()))
        except OSError:
            pass
        # The rover is stopped and the file is closed. Skip interpreter teardown: depthai can crash there if its
        # thread is still inside Device() (searching for a camera).
        os._exit(0)


if __name__ == "__main__":
    main()
