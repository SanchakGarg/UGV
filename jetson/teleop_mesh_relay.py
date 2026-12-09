"""Drop-in relay between the ProxiMesh ROS 2 package and the UGV's jetson/teleop.py.

teleop.py owns the UGV controller Glyph's USB-C serial port, so the ProxiMesh package (proximesh_ros) cannot open
it. This module lets teleop carry the package's mesh traffic over that one port:

    proximesh_ros --UDP 127.0.0.1:47830--> TeleopMeshRelay --send(obj)--> teleop's Rover --> Glyph --> mesh
    proximesh_ros <--UDP 127.0.0.1:47831-- TeleopMeshRelay <--feed(msg)-- teleop's line handler <-- Glyph

Standard library only, Python 3.8+. One file; copy it next to teleop.py (see TELEOP-INTEGRATION.md).

What it accepts: only datagrams from 127.0.0.1 that are one JSON object of at most MAX_DATAGRAM bytes, with
"t":"mesh" and "op" either "pos" (a position: numeric fields x, y, st and the optional f, cxx, cyy, cxy, n, rb, age,
seq) or "status". The object handed to `send` is rebuilt from those whitelisted fields, so nothing else the sender
wrote reaches the board. Never drive, arm, stop, settings or the mesh's own control ops (on, off, hold, release,
zone_on, zone_off). At most MAX_RATE_HZ messages per second are passed on (the firmware itself drops more than 25
positions per second), the rest are dropped and counted. When `send` reports that teleop's board link is down
(returns False), the message is dropped and counted.

What it returns: `feed(msg)` is called by teleop for every JSON message the board sent. Only {"t":"mesh", ...}
messages (the mesh status reply and refused positions) are forwarded, as one datagram each, to 127.0.0.1:47831.

Fail-safe: no method raises into teleop. Errors are counted in `stats()` and the relay carries on or goes quiet; a
port that is already in use only disables the relay. `feed` does one non-blocking UDP send and never waits. Nothing
here runs on teleop's drive thread: the module's own thread calls `send`, which at most waits for the write lock
that teleop's Rover holds during one serial write. `stats()` reports how many `send` calls took longer than
SLOW_SEND_S and the longest one (`send_max_ms`), so a stall that could reach the drive commands is visible.
After `stop()` nothing more is passed to `send`.
"""
import errno
import json
import socket
import threading
import time

DEFAULT_LISTEN_PORT = 47830  # datagrams from proximesh_ros arrive here
DEFAULT_REPLY_PORT = 47831  # the Glyph's mesh replies go here
HOST = "127.0.0.1"
MAX_DATAGRAM = 512  # a pos line is about 120 bytes
MAX_RATE_HZ = 30.0  # sustained messages per second passed to the board (pos is capped at 25/s by the firmware)
BURST = 5
SLOW_SEND_S = 0.02  # a `send` call that takes longer than this is counted: it held teleop's serial write lock
OPS = ("pos", "status")

# `pos` fields and whether they are required; all must be integers (a JSON number without fraction).
_POS_FIELDS = ("x", "y", "st", "f", "cxx", "cyy", "cxy", "n", "rb", "age", "seq")
_POS_REQUIRED = ("x", "y", "st")
_INT_LIMIT = 2 ** 31  # same range as the firmware's int32 fields


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool) and -_INT_LIMIT <= v < _INT_LIMIT


def sanitize(obj):
    """The object to send to the board for a datagram's JSON object, or None if it is not acceptable."""
    if not isinstance(obj, dict) or obj.get("t") != "mesh":
        return None
    op = obj.get("op")
    if op == "status":
        return {"t": "mesh", "op": "status"}
    if op != "pos":
        return None
    out = {"t": "mesh", "op": "pos"}
    for k in _POS_FIELDS:
        if k in obj:
            v = obj[k]
            if isinstance(v, float) and v == v and abs(v) < _INT_LIMIT and v == int(v):
                v = int(v)  # 1234.0 from a sloppy sender
            if not _is_int(v):
                return None
            out[k] = v
        elif k in _POS_REQUIRED:
            return None
    if not 0 <= out["st"] <= 2:
        return None
    if "age" in out and out["age"] < 0:
        return None
    return out


class TeleopMeshRelay:
    def __init__(self, send, listen_port=DEFAULT_LISTEN_PORT, reply_port=DEFAULT_REPLY_PORT, log=None,
                 max_rate_hz=MAX_RATE_HZ):
        """`send(obj)` is teleop's function that writes one JSON object to the board and returns True, or False
        when the board is not connected (Rover.send). `log(msg, level)` is optional (teleop's Log: "i", "w", "e")."""
        self._send = send
        self._log = log
        self._reply = (HOST, int(reply_port))
        self._rate = float(max_rate_hz)
        self._tokens = float(BURST)
        self._t_tokens = time.monotonic()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._counts = {"rx": 0, "sent": 0, "bad": 0, "rate_dropped": 0, "disconnected": 0, "send_errors": 0,
                        "fed": 0, "reply_sent": 0, "reply_dropped": 0, "slow_sends": 0}
        self._send_max = 0.0
        self._rx = None
        self._tx = None
        self._thread = None
        self.listen_port = None
        self.error = None
        try:
            self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._tx.setblocking(False)
            self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._rx.bind((HOST, int(listen_port)))
            self._rx.settimeout(0.2)
            self.listen_port = self._rx.getsockname()[1]
            self._thread = threading.Thread(target=self._run, name="mesh-relay", daemon=True)
            self._thread.start()
            self._say("mesh relay listening on %s:%d, replies to %s:%d" % (HOST, self.listen_port, *self._reply))
        except Exception as e:  # port in use, no loopback: the relay is off, teleop is not affected
            self.error = str(e)
            self._close_sockets()
            self._say("mesh relay disabled: %s" % e, "w")

    # ---- teleop calls these

    def feed(self, msg):
        """Call for every JSON object the board sent (a dict). Forwards the mesh ones to proximesh_ros."""
        try:
            if not isinstance(msg, dict) or msg.get("t") != "mesh" or self._tx is None:
                return
            data = json.dumps(msg, separators=(",", ":")).encode()
            self._bump("fed")
            if len(data) > MAX_DATAGRAM * 4:
                self._bump("reply_dropped")
                return
            self._tx.sendto(data, self._reply)  # non-blocking; nobody listening is not an error here
            self._bump("reply_sent")
        except Exception:
            self._bump("reply_dropped")

    def stop(self):
        """Call once when teleop quits. Idempotent. Returns within milliseconds, and nothing reaches teleop's
        send after it returns."""
        try:
            self._stop.set()
            if self._thread is not None and self._thread is not threading.current_thread():
                self._wake()
                self._thread.join(timeout=1.0)
            self._close_sockets()
        except Exception:
            pass

    def _wake(self):
        """End the receive thread's wait now instead of at its 0.2 s socket timeout: one empty datagram to our
        own port. The thread sees the stop flag and drops it."""
        try:
            if self._tx is not None and self.listen_port:
                self._tx.sendto(b"", (HOST, self.listen_port))
        except OSError:
            pass

    def stats(self):
        with self._lock:
            d = dict(self._counts)
            d["send_max_ms"] = round(self._send_max * 1000, 1)
        d["listening"] = self._thread is not None and self._thread.is_alive()
        d["error"] = self.error
        return d

    # ---- internals

    def _say(self, msg, level="i"):
        try:
            if self._log:
                self._log(msg, level)
        except Exception:
            pass

    def _bump(self, key):
        with self._lock:
            self._counts[key] += 1

    def _close_sockets(self):
        for s in (self._rx, self._tx):
            try:
                if s is not None:
                    s.close()
            except Exception:
                pass

    def _take_token(self):
        now = time.monotonic()
        self._tokens = min(float(BURST), self._tokens + (now - self._t_tokens) * self._rate)
        self._t_tokens = now
        if self._tokens >= 1.0:
            self._tokens -= 1.0
            return True
        return False

    def _handle(self, data, addr):
        self._bump("rx")
        if self._stop.is_set():
            return
        if addr[0] != HOST or len(data) > MAX_DATAGRAM:
            self._bump("bad")
            return
        try:
            obj = sanitize(json.loads(data))
        except (ValueError, RecursionError):
            obj = None
        if obj is None:
            self._bump("bad")
            return
        if not self._take_token():
            self._bump("rate_dropped")
            return
        t0 = time.monotonic()
        try:
            ok = self._send(obj)
        except Exception:
            self._bump("send_errors")
            return
        finally:
            took = time.monotonic() - t0
            with self._lock:
                self._send_max = max(self._send_max, took)
                if took > SLOW_SEND_S:
                    self._counts["slow_sends"] += 1
        self._bump("sent" if ok else "disconnected")

    def _run(self):
        while not self._stop.is_set():
            try:
                data, addr = self._rx.recvfrom(MAX_DATAGRAM + 1)
            except socket.timeout:
                continue
            except OSError as e:
                if self._stop.is_set():
                    return
                if e.errno == errno.EMSGSIZE or getattr(e, "winerror", None) == 10040:
                    self._bump("rx")  # Windows reports a datagram larger than the buffer as an error
                    self._bump("bad")
                    continue
                time.sleep(0.2)
                continue
            except Exception:
                return
            if self._stop.is_set():
                return  # the wake datagram from stop(), or one that arrived with it: not forwarded, not counted
            try:
                self._handle(data, addr)
            except Exception:
                self._bump("send_errors")
