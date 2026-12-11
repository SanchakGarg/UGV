"""Go to a point: drive along the line to it, and round whatever the camera sees in the way. No map is kept.

Live, teleop_web.py runs this in its own process while navigation is on (the Nav button on the Jetson's page or the
rover's own page, or `{"t":"nav","v":"start"}` from the board). On a recording it replays the drive and plans a way
back, so you can see what the rover would do:

    python nav.py ~/Downloads/teleop_20261209_205214.rrd                # replay, then plan back to the start
    python nav.py FILE.rrd --goal 12 -3                                  # ...or to this point (m)
    python nav.py FILE.rrd --no-viewer                                   # just write FILE_nav.png

How it works, once per camera frame (about 10 a second on the Jetson):
  1. Where am I: vslam.py's tracker (ORB features + the OAK's depth + its IMU, and the BNO055 compass against
     heading drift) gives the camera's pose. Positions are measured from where navigation started: x straight
     ahead, y to the left, z up, metres. That's all it keeps of the past: where it is, not what it saw.
  2. What's in the way: each depth frame becomes points around the rover. Points at floor height are floor; points
     from just above the floor up to the rover's height are obstacles; higher ones (table tops, the ceiling) are
     ignored. They go into a small grid (5 cm cells, 16 m across) that moves with the rover, and everything in it
     fades back to "unknown" within a few seconds (`forget`). So it only knows what the camera sees now and saw a
     moment ago (enough to remember a box it's turning away from), and nothing piles up into a map.
  3. Which way: a straight line to the goal, if that keeps clear of everything it sees. If not, A* finds a way
     round: obstacles grown by the rover's radius are off limits, cells near them cost more, and places it can't
     see count as open (it will look when it gets there). It checks again every second, and at once when something
     comes within a metre in front; when the way is clear again it goes back to the straight line.
  4. Drive: pure pursuit. Aim at a point 0.5 m along the path; turn on the spot if it's far off to one side. The
     latest depth frame is also checked directly: anything in front of the rover closer than stop_dist stops it.
It stops (and says why) when tracking is lost, the board is disarmed or e-stopped, or a person drives.
"""
import argparse
import collections
import heapq
import math
import os
import queue
import signal
import sys
import time

import numpy as np

import vslam as V

# Defaults. Lengths in metres, commands in the board's drive units (-1..1).
OPTIONS = dict(
    feat_w=640,          # features found at this width: 640 keeps up on the Jetson
    res=0.05,            # occupancy grid cell
    plan_res=0.10,       # planning cell
    max_range=4.0,       # depth beyond this isn't mapped (too noisy)
    robot_radius=0.30,   # half the rover's diagonal (36 x 35 cm over the tyres: 0.25 m) plus 5 cm: the path's middle
                         # stays this far from obstacles (a tyre caught on corners with 2 cm)
    robot_height=0.30,   # obstacles higher than this (plus 10 cm) are passed under (tables)
    obst_min=0.06,       # higher than this above the floor is an obstacle
    depth_min=0.40,      # m from the camera: nearer, the OAK's stereo measures nothing (~36 cm on an OAK-D Lite; with
                         # "depth close" ~20 cm: the page sets 0.25 then). Nearer is remembered, not seen.
    cam_height=None,     # camera above the floor; None: found from the depth
    speed=0.35,          # drive command when going straight
    turn_speed=0.4,      # largest turn command: the page's turn speed (Drive panel), like the keys
    min_turn=0.30,       # smallest turn command that turns the rover on the spot
    k_turn=0.5,          # turn command per radian of heading error: half of 1.0, because the pose arrives late (camera,
                         # depth, tracking, the drive loop, the motors' ramp: a few tenths of a second) and a strong
                         # correction overshoots (a 90 degree turn swings to 180 and back; straight lines zigzag)
    lookahead=0.5,
    straight_tol=2.0,    # degrees: heading errors smaller than this aren't steered at while driving (noise, and the
                         # skid-steer scrub, would make every tiny correction a wiggle)
    path_keep=True,      # keep following the current path unless a new one is clearly better (or this one is blocked)
    goal_tol=0.25,       # arrived when this close
    stop_dist=0.40,      # stop if something is this close in front (from the front of the rover)
    slow_dist=1.0,       # slow down from here
    forget=10.0,         # s: what the camera saw fades toward "unknown" by 1/e in this long. Only matters out of
                         # view: what's in view is cleared at once when it moves. An obstacle seen clearly is planned
                         # round for ~1.7x this after it left the picture (a wall beside the rover, a box it has
                         # turned away from); much shorter and it turns back into what it has just gone round
    window=16.0,         # m: the grid of what it has seen lately, a square around the rover
    straight_clear=0.15, # the straight line to the goal is taken if it passes this much more than robot_radius from
                         # everything it has seen
    unknown_cost=0.5,    # extra cost of a cell it hasn't seen (open floor costs 1): a little, so a way round prefers
                         # floor it can see, but it still heads into what it can't see when that's the way
    map_hz=5.0,          # depth frames added to the grid per second
    plan_period=1.0,
    lost_stop=0.5,       # s of IMU-only tracking before stopping
    focal_scale=V.FOCAL_SCALE,  # the colour camera's focal length over what its calibration says (vslam.py)
    rover_len=0.36, rover_width=0.35,   # over the tyres
    predict=True,        # steer from the heading the commands already sent will lead to (needs a measured delay)
    compass=True,        # pull the heading slowly toward the board's BNO055 compass (only when it's fully calibrated)
    compass_cal=3,       # BNO055 magnetometer calibration (0-3) needed to use it
    compass_tau=10.0,    # s: how slowly (the camera is right over seconds; the compass over minutes)
    compass_gate=30.0,   # degrees: a bigger disagreement is a magnetic disturbance (steel, motors), not drift
)
HIT, MISS, L_MIN, L_MAX = 0.85, -0.4, -2.0, 3.5
OCC, FREE = 0.6, -0.4


def options(**kw):
    import types
    o = dict(OPTIONS)
    o.update({k: v for k, v in kw.items() if v is not None or k == "cam_height"})
    return types.SimpleNamespace(**o)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------------------------------ the map


class Grid:
    """What the camera has seen lately, as log-odds per cell (row = y, column = x) in a square window that moves
    with the rover. Every cell fades back to "unknown" (0) as time goes by, and what falls off the window's edge is
    dropped: nothing is kept for long, and nothing is saved."""

    def __init__(self, res, size=16.0):
        self.res = res
        n = int(round(size / res))
        self.L = np.zeros((n, n), np.float32)
        self.x0 = self.y0 = None   # position of cell [0, 0]'s corner
        self.version = 0
        self.t = None              # camera time of the last fade

    def follow(self, x, y):
        """Keep the rover in the middle half of the window, moving the window (by whole cells) when it leaves it."""
        r, n = self.res, self.L.shape[0]
        half = n * r / 2
        nx0, ny0 = math.floor((x - half) / r) * r, math.floor((y - half) / r) * r
        if self.x0 is None:
            self.x0, self.y0 = nx0, ny0
            return
        if abs(x - (self.x0 + half)) < half / 2 and abs(y - (self.y0 + half)) < half / 2:
            return
        di, dj = int(round((ny0 - self.y0) / r)), int(round((nx0 - self.x0) / r))
        L = np.zeros_like(self.L)
        si, sj = slice(max(0, di), min(n, n + di)), slice(max(0, dj), min(n, n + dj))
        ti, tj = slice(max(0, -di), min(n, n - di)), slice(max(0, -dj), min(n, n - dj))
        L[ti, tj] = self.L[si, sj]
        self.L, self.x0, self.y0 = L, nx0, ny0
        self.version += 1

    def fade(self, t, tau):
        """Everything moves toward unknown: by 1/e every tau seconds of camera time (tau 0: forget at once)."""
        last, self.t = self.t, t
        if last is None or t <= last:
            return
        self.L *= np.float32(0.0 if tau <= 0 else math.exp(-(t - last) / tau))
        self.version += 1

    def inside(self, xy):
        n = self.L.shape[0] * self.res
        return (xy[:, 0] >= self.x0) & (xy[:, 0] < self.x0 + n) & (xy[:, 1] >= self.y0) & (xy[:, 1] < self.y0 + n)

    def visit(self, x, y, radius):
        """The rover is here: its footprint is floor (anything "seen" there was a depth error or has moved)."""
        r = self.res
        n = int(math.ceil(radius / r))
        ci, cj = int((y - self.y0) / r), int((x - self.x0) / r)
        ii, jj = np.mgrid[ci - n:ci + n + 1, cj - n:cj + n + 1]
        H, W = self.L.shape
        m = (((ii - ci) ** 2 + (jj - cj) ** 2) * r * r <= radius * radius) & (ii >= 0) & (ii < H) & (jj >= 0) & (jj < W)
        ii, jj = ii[m], jj[m]
        self.L[ii, jj] = np.minimum(self.L[ii, jj], FREE - 0.5)

    def mark(self, xy):
        """Obstacles known to be there though the camera can't see them now (too close, or beside the rover):
        kept occupied, however long since they were seen."""
        xy = xy[self.inside(xy)] if len(xy) else xy
        if len(xy):
            Lf = self.L.reshape(-1)
            k = np.unique(self.flat(xy))
            Lf[k] = np.maximum(Lf[k], OCC + 0.4)

    def flat(self, xy):
        j = np.floor((xy[:, 0] - self.x0) / self.res).astype(np.int64)
        i = np.floor((xy[:, 1] - self.y0) / self.res).astype(np.int64)
        return i * self.L.shape[1] + j

    def integrate(self, cam_xy, ends, hits, blind=0.0):
        """Free along each ray from the camera to its end; occupied at each hit. Within `blind` m of the camera it
        can't see (too close for the stereo, and the floor is below the picture): there a ray only clears cells
        not already known to hold something, so a foot or a corner it drove up to isn't erased the moment it's
        too close to see. Only what's inside the window counts (the camera is in its middle half, and sees 4 m)."""
        ends = ends[self.inside(ends)] if len(ends) else ends
        hits = hits[self.inside(hits)] if len(hits) else hits
        free = np.zeros(0, np.int64)
        if len(ends):
            d = ends - cam_xy
            n = np.maximum(1, np.ceil(np.linalg.norm(d, axis=1) / (self.res * 0.5)).astype(np.int64))
            ray = np.repeat(np.arange(len(ends)), n)
            k = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
            frac = k / n[ray]
            cells = self.flat(cam_xy + d[ray] * frac[:, None])
            if blind > 0:
                near = (frac * np.linalg.norm(d, axis=1)[ray]) < blind
                Lf = self.L.reshape(-1)
                cells = cells[~near | (Lf[cells] <= OCC)]
            free = np.unique(cells)
        hit = np.unique(self.flat(hits)) if len(hits) else np.zeros(0, np.int64)
        free = np.setdiff1d(free, hit, assume_unique=True)
        Lf = self.L.reshape(-1)
        Lf[free] = np.maximum(L_MIN, Lf[free] + MISS)
        Lf[hit] = np.minimum(L_MAX, Lf[hit] + HIT)
        self.version += 1

    def occupied(self):
        return self.L > OCC

    def known_free(self):
        return self.L < FREE


def depth_points(D, K, stride=4, near=0.2, far=6.0):
    """Camera-frame points (n, 3) of a depth image (mm), every `stride` pixels, without "flying pixels" along depth
    edges; also their pixel columns (for per-column rays)."""
    import cv2
    Df = D.astype(np.float32)
    big = Df.copy()
    big[big == 0] = 65535
    mx = cv2.dilate(Df, np.ones((3, 3), np.uint8))
    mn = cv2.erode(big, np.ones((3, 3), np.uint8))
    good = (D > 0) & ((mx - mn) < 0.05 * Df)
    vs, us = np.mgrid[stride // 2:D.shape[0]:stride, stride // 2:D.shape[1]:stride]
    keep = good[vs, us]
    z = Df[vs, us] / 1000.0
    keep &= (z > near) & (z < far)
    us, vs, z = us[keep], vs[keep], z[keep]
    x = (us - K[0, 2]) / K[0, 0] * z
    y = (vs - K[1, 2]) / K[1, 1] * z
    return np.stack([x, y, z], axis=1), us // stride


class Floor:
    """The camera's height above the floor: from the depth, unless given."""

    def __init__(self, fixed=None):
        self.h = fixed
        self.fixed = fixed is not None

    def update(self, h_rel, r):
        """h_rel: points' height relative to the camera (m, z up); r: their horizontal distance."""
        if self.fixed:
            return
        if self.h is None:
            m = (r > 0.5) & (r < 3.0) & (h_rel < -0.05) & (h_rel > -1.5)
            if m.sum() < 300:
                return
            hist, edges = np.histogram(-h_rel[m], bins=np.arange(0.05, 1.5, 0.01))
            if hist.max() < 100:
                return
            peak = edges[int(np.argmax(hist))] + 0.005
            near = np.abs(-h_rel[m] - peak) < 0.03
            self.h = float(np.median(-h_rel[m][near]))
            return
        m = (r > 0.5) & (r < 3.0) & (np.abs(-h_rel - self.h) < 0.03 + 0.01 * r)
        if m.sum() > 200:
            self.h += 0.05 * (float(np.median(-h_rel[m])) - self.h)


def classify(P_w, p_cam, floor_z, o):
    """Floor / obstacle masks for map points, with a tolerance that grows with distance (depth and tilt errors)."""
    r = np.hypot(P_w[:, 0] - p_cam[0], P_w[:, 1] - p_cam[1])
    h = P_w[:, 2] - floor_z
    tol = 0.04 + 0.02 * r
    floor = np.abs(h) < tol
    obst = (h > np.maximum(o.obst_min, tol)) & (h < o.robot_height + 0.10) & (r < o.max_range)
    return floor, obst, r


def scan(P_w, cols, p_cam, floor_z, o, ncols):
    """From one depth frame: obstacle points, and one ray per image column: to its nearest obstacle, or else to the
    farthest floor it saw. Returns (ray ends xy, hits xy, floor mask, obstacle mask)."""
    floor, obst, r = classify(P_w, p_cam, floor_z, o)
    inf = np.float32(np.inf)
    r_obst = np.full(ncols, inf)
    np.minimum.at(r_obst, cols[obst], r[obst])
    has_obst = np.isfinite(r_obst)
    ends = []
    if has_obst.any():  # the nearest obstacle point in each column
        sel = obst & (r <= r_obst[cols] + 1e-6)
        _, first = np.unique(cols[sel], return_index=True)
        ends.append(P_w[sel][first, :2])
    fl = floor & (r < o.max_range) & (r < r_obst[cols])
    if fl.any():  # columns with no obstacle: as far as the floor goes
        rf = np.zeros(ncols)
        np.maximum.at(rf, cols[fl], r[fl])
        sel = fl & ~has_obst[cols] & (r >= rf[cols] - 1e-6)
        _, first = np.unique(cols[sel], return_index=True)
        ends.append(P_w[sel][first, :2])
    ends = np.vstack(ends) if ends else np.zeros((0, 2))
    return ends, P_w[obst, :2], floor, obst


# ------------------------------------------------------------------------------------------ planning


class Planner:
    """The way to the goal over what the camera has seen lately, at plan_res: the straight line when it's clear,
    else A* round what's in the way, with the rover's radius kept clear of obstacles."""

    def __init__(self, o):
        self.o = o
        self.cost = None
        self.margin = None         # off-limits cells near obstacles, as the grid had them (for the picture)
        self.goal_moved = False    # the last plan ends short of the goal, which is in (or next to) an obstacle
        self.x0 = self.y0 = 0.0
        self.res = o.plan_res

    def update(self, grid: Grid):
        import cv2
        o = self.o
        f = max(1, int(round(o.plan_res / grid.res)))
        h, w = grid.L.shape
        H, W = h // f, w // f
        L = grid.L[:H * f, :W * f].reshape(H, f, W, f)
        occ = (L > OCC).any(axis=(1, 3))
        free = (L < FREE).any(axis=(1, 3)) & ~occ
        dist = cv2.distanceTransform((~occ).astype(np.uint8) * 255, cv2.DIST_L2, 5) * o.plan_res
        # a little dearer near obstacles, so a way round keeps some room; not so much that the middle of a corridor
        # costs more than a long way round through places it hasn't seen
        cost = 1.0 + 2.0 * np.exp(-np.maximum(0.0, dist - o.robot_radius) / 0.25)
        cost[~free & ~occ] += o.unknown_cost
        cost[dist < o.robot_radius] = np.inf
        self.cost, self.dist, self.res = cost, dist, o.plan_res
        self.x0, self.y0 = grid.x0, grid.y0
        self.margin = (dist < o.robot_radius, grid.x0, grid.y0)

    def cell(self, x, y):
        return int(math.floor((y - self.y0) / self.res)), int(math.floor((x - self.x0) / self.res))

    def xy(self, i, j):
        return self.x0 + (j + 0.5) * self.res, self.y0 + (i + 0.5) * self.res

    def inside(self, i, j):
        H, W = self.cost.shape
        return 0 <= i < H and 0 <= j < W

    def _free_near(self, i, j, radius_m):
        """The nearest passable cell to (i, j) within radius (the rover may sit inside the margin of a wall)."""
        H, W = self.cost.shape
        R = int(radius_m / self.res)
        i0, i1, j0, j1 = max(0, i - R), min(H, i + R + 1), max(0, j - R), min(W, j + R + 1)
        ok = np.isfinite(self.cost[i0:i1, j0:j1])
        if not ok.any():
            return None
        ii, jj = np.nonzero(ok)
        k = int(np.argmin((ii + i0 - i) ** 2 + (jj + j0 - j) ** 2))
        return int(ii[k] + i0), int(jj[k] + j0)

    def straight(self, a, b):
        """True if the straight line from the rover (a) to b keeps clear of what it has seen (robot_radius +
        straight_clear from all of it), not counting the cells around the rover itself (it's there, so it fits)."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(math.hypot(*(b - a)) / (self.res * 0.5)))
        Q = a + (b - a) * np.linspace(0.0, 1.0, n + 1)[:, None]
        i = np.floor((Q[:, 1] - self.y0) / self.res).astype(int)
        j = np.floor((Q[:, 0] - self.x0) / self.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.cost.shape[0]) & (j < self.cost.shape[1])
        d = np.full(len(Q), 99.0)  # off the grid: nothing seen there
        d[ok] = self.dist[i[ok], j[ok]]
        mine = np.hypot(Q[:, 0] - a[0], Q[:, 1] - a[1]) <= self.o.robot_radius + self.res
        return bool(np.all(d[~mine] >= self.o.robot_radius + self.o.straight_clear))

    def plan(self, start, goal, max_expand=150000):
        """List of (x, y) from start to goal, or (None, why)."""
        if self.cost is None:
            return None, "nothing seen yet"
        si, sj = self.cell(*start)
        gi, gj = self.cell(*goal)
        H, W = self.cost.shape
        if not self.inside(si, sj):
            return None, "the rover is outside what it has seen"
        # the goal may be beyond what the camera has seen: grow the cost map (open) to hold it
        if not self.inside(gi, gj):
            pad = 10
            top, left = max(0, -gi + pad), max(0, -gj + pad)
            bottom, right = max(0, gi - H + 1 + pad), max(0, gj - W + 1 + pad)
            self.cost = np.pad(self.cost, ((top, bottom), (left, right)), constant_values=1.0 + self.o.unknown_cost)
            self.dist = np.pad(self.dist, ((top, bottom), (left, right)), constant_values=99.0)
            self.x0 -= left * self.res
            self.y0 -= top * self.res
            si, sj, gi, gj = si + top, sj + left, gi + top, gj + left
            H, W = self.cost.shape
        goal_ok = bool(np.isfinite(self.cost[gi, gj]))
        self.goal_moved = not goal_ok  # inside (or right next to) an obstacle: it goes as close as it can
        if goal_ok and self.straight(start, goal):
            self.expanded = 0
            return [tuple(start), tuple(goal)], ""
        s = (si, sj) if np.isfinite(self.cost[si, sj]) else self._free_near(si, sj, 0.6)
        g = (gi, gj) if goal_ok else self._free_near(gi, gj, 0.5)
        if s is None:
            return None, "the rover is boxed in"
        if g is None:
            return None, "the goal is inside an obstacle"
        cost = self.cost
        c = cost.ravel().tolist()
        INF = math.inf
        gs = [INF] * (H * W)
        parent = {}
        S, G = s[0] * W + s[1], g[0] * W + g[1]
        gi_, gj_ = g
        wh = 1.3  # a slightly greedy heuristic: much faster, paths a few % longer at most
        gs[S] = 0.0
        closed = bytearray(H * W)
        heap = [(0.0, 0.0, S)]
        R2 = math.sqrt(2)
        nb = [(-W, 1.0, -1, 0), (W, 1.0, 1, 0), (-1, 1.0, 0, -1), (1, 1.0, 0, 1),
              (-W - 1, R2, -1, -1), (-W + 1, R2, -1, 1), (W - 1, R2, 1, -1), (W + 1, R2, 1, 1)]
        n = 0
        found = False
        while heap:
            _, gc, u = heapq.heappop(heap)
            if closed[u]:
                continue
            closed[u] = 1
            if u == G:
                found = True
                break
            n += 1
            if n > max_expand:
                break
            ui, uj = divmod(u, W)
            cu = c[u]
            for off, step, di, dj in nb:
                vi, vj = ui + di, uj + dj
                if vi < 0 or vi >= H or vj < 0 or vj >= W:
                    continue
                v = u + off
                cv = c[v]
                if cv == INF or closed[v]:
                    continue
                ng = gc + step * 0.5 * (cu + cv)
                if ng < gs[v]:
                    gs[v] = ng
                    parent[v] = u
                    heapq.heappush(heap, (ng + wh * math.hypot(gi_ - vi, gj_ - vj), ng, v))
        if not found:
            return None, "no way round what it sees" if n <= max_expand else "gave up searching (too far?)"
        self.expanded = n
        cells = [G]
        while cells[-1] != S:
            cells.append(parent[cells[-1]])
        cells.reverse()
        path = [self.xy(*divmod(k, W)) for k in cells]
        path = self._shortcut(path)
        if s != (si, sj):
            path.insert(0, tuple(start))
        return path, ""

    def _clear(self, a, b, worst):
        """True if the straight line a-b passes only cells no dearer than `worst`."""
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(2, int(d / (self.res * 0.5)))
        for k in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            i, j = self.cell(x, y)
            if not self.inside(i, j) or not self.cost[i, j] <= worst:
                return False
        return True

    def _shortcut(self, path):
        """Straight lines where they stay as far from obstacles as the A* path did (fewer zig-zags)."""
        if len(path) < 3:
            return path
        out, i = [path[0]], 0
        while i < len(path) - 1:
            j = min(len(path) - 1, i + 60)
            seg_cost = max(self.cost[self.cell(*p)] for p in path[i:j + 1])
            while j > i + 1 and not self._clear(path[i], path[j], max(seg_cost, 2.0)):
                j -= 1
            out.append(path[j])
            i = j
        return out

    def path_cost(self, path, start_idx=0, near=None):
        """What A* would say the path costs now: each cell's cost times the distance through it (inf if it crosses
        an off-limits cell). near: the rover, whose own cells aren't counted (it's there, so it fits)."""
        P = np.asarray(path, float)[start_idx:]
        if len(P) < 2:
            return 0.0
        total = 0.0
        for a, b in zip(P[:-1], P[1:]):
            L = math.hypot(*(b - a))
            n = max(1, int(L / (self.res * 0.5)))
            Q = a + (b - a) * ((np.arange(n) + 0.5) / n)[:, None]
            i = ((Q[:, 1] - self.y0) / self.res).astype(int)
            j = ((Q[:, 0] - self.x0) / self.res).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < self.cost.shape[0]) & (j < self.cost.shape[1])
            c = np.full(n, 1.0 + self.o.unknown_cost)
            c[ok] = self.cost[i[ok], j[ok]]
            if near is not None:
                c[np.hypot(Q[:, 0] - near[0], Q[:, 1] - near[1]) <= self.o.robot_radius + self.res] = 1.0
            total += float(c.sum()) * L / n
        return total

    def blocked(self, path, start_idx=0, near=None):
        """True if the path now crosses a cell that's off limits (something new appeared on it), anywhere along
        it from segment start_idx on, not just at its corners (a straightened path has them metres apart)."""
        P = np.asarray(path, float)[start_idx:]
        if len(P) == 0:
            return False
        pts = [P[:1]]
        for a, b in zip(P[:-1], P[1:]):
            n = max(1, int(math.hypot(*(b - a)) / (self.res * 0.5)))
            pts.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
        Q = np.concatenate(pts)
        i = ((Q[:, 1] - self.y0) / self.res).astype(int)
        j = ((Q[:, 0] - self.x0) / self.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.cost.shape[0]) & (j < self.cost.shape[1])
        if near is not None:  # where the rover is now: it's there, so it fits (it may be inside the margin)
            ok &= np.hypot(Q[:, 0] - near[0], Q[:, 1] - near[1]) > self.o.robot_radius + self.res
        return bool(np.any(~np.isfinite(self.cost[i[ok], j[ok]])))


class Follower:
    """Pure pursuit for a skid-steer rover without wheel encoders: only the SLAM pose closes the loop."""

    def __init__(self, o):
        self.o = o
        self.idx = 0
        self.spin = 0   # turning on the spot: +1 left, -1 right, 0 not

    def reset(self):
        self.idx = 0
        self.spin = 0

    def target(self, P, x, y):
        """The point `lookahead` metres along the path from the rover's own place on it (its projection onto the
        nearest segment, searched forward from the last one). Measured from the nearest corner instead, the point
        stood still while the rover drove up to it (a straightened path has corners metres apart): steering grew
        sharper the closer it got, and the rover weaved."""
        if len(P) < 2:
            return P[-1]
        lo, hi = self.idx, min(len(P) - 1, self.idx + 40)
        A, B = P[lo:hi], P[lo + 1:hi + 1]
        d = B - A
        L2 = np.maximum((d * d).sum(1), 1e-12)
        u = np.clip(((x - A[:, 0]) * d[:, 0] + (y - A[:, 1]) * d[:, 1]) / L2, 0.0, 1.0)
        Q = A + d * u[:, None]
        k = int(np.argmin(np.hypot(Q[:, 0] - x, Q[:, 1] - y)))
        self.idx = lo + k  # only ever forward along the path
        q, left, i = Q[k], self.o.lookahead, self.idx
        while i < len(P) - 1:
            seg = P[i + 1] - q
            n = math.hypot(seg[0], seg[1])
            if left <= n:
                return q + seg * (left / max(n, 1e-9))
            left -= n
            q = P[i + 1]
            i += 1
        return P[-1]

    def __call__(self, x, y, yaw, path, front):
        """(throttle, turn, distance to goal, why). front: free distance ahead of the rover (m) or None."""
        o = self.o
        P = np.asarray(path)
        dgoal = math.hypot(P[-1, 0] - x, P[-1, 1] - y)
        if dgoal < o.goal_tol:
            return 0.0, 0.0, dgoal, "arrived"
        tx, ty = self.target(P, x, y)
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        if abs(err) > math.radians(50):  # far off to one side: turn on the spot first
            # with the goal nearly behind, left and right are about as far: keep the way it's already turning,
            # or it swaps every frame and wiggles in place
            if not self.spin or abs(err) < math.radians(120):
                self.spin = 1 if err > 0 else -1
            t = max(o.min_turn, min(o.turn_speed, o.k_turn * abs(err)))
            return 0.0, -self.spin * t, dgoal, "turning"
        self.spin = 0
        v = o.speed * max(0.3, math.cos(err)) * min(1.0, 0.35 + dgoal / 1.0)
        why = "driving"
        if front is not None:
            if front < o.stop_dist:
                v, why = 0.0, f"blocked: something {front:.2f} m ahead"
            elif front < o.slow_dist:
                v *= 0.4 + 0.6 * (front - o.stop_dist) / (o.slow_dist - o.stop_dist)
        x_cmd = float(np.clip(-o.k_turn * err, -o.turn_speed, o.turn_speed))
        if v > 0.0 and abs(err) < math.radians(o.straight_tol):
            x_cmd = 0.0  # close enough: going straight
        if v == 0.0 and abs(x_cmd) < o.min_turn and abs(err) > math.radians(8):
            x_cmd = -math.copysign(o.min_turn, err)
        return v, x_cmd, dgoal, why


# ------------------------------------------------------------------------------------------ live: one step per frame


class AnyImu:
    """The OAK's own IMU once it sends anything (200 Hz, on the camera's clock), else the board's BNO055."""

    def __init__(self, oak, bno):
        self.oak, self.bno = oak, bno

    @property
    def cur(self):
        return self.oak if self.oak is not None and self.oak.last_t is not None else self.bno

    @property
    def name(self):
        c = self.cur
        return c.name if c.last_t is not None else "none yet"

    @property
    def last_t(self):
        return self.cur.last_t

    def delta_cam(self, t0, t1):
        return self.cur.delta_cam(t0, t1)

    def down_cam(self, t):
        return self.cur.down_cam(t)


class DepthRing:
    """The last second or two of depth frames (PNG), decoded when needed."""

    def __init__(self, n=30):
        self.items = collections.deque(maxlen=n)
        self.cache = collections.OrderedDict()

    def add(self, png, t):
        self.items.append((t, png))

    def newest(self):
        return self.items[-1] if self.items else None

    def decode(self, t, png):
        D = self.cache.get(t)
        if D is None:
            D = V.decode_depth(png)
            self.cache[t] = D
            while len(self.cache) > 4:
                self.cache.popitem(last=False)
        return D

    def near(self, t, tol):
        best = None
        for td, png in self.items:
            if abs(td - t) <= tol and (best is None or abs(td - t) < abs(best[0] - t)):
                best = (td, png)
        return None if best is None else (self.decode(*best), best[0])


def rot_z(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])


class NavCore:
    """Everything navigation does, one camera frame at a time. No threads, no I/O: the worker process and the
    replay feed it."""

    def __init__(self, K640, calib_json, cam_xyz, o, log=print, R_bc=V.R_BC_DEFAULT):
        self.o, self.log = o, log
        self.K = V.scaled_K(K640, o.focal_scale)  # the OAK's calibration is a little off: see V.FOCAL_SCALE
        self.R_bc, self.R_cb = R_bc, R_bc.T
        self.cam_xyz = np.asarray(cam_xyz, float)
        R_ci = V.oak_imu_to_cam(calib_json) if calib_json else None
        self.oak = V.OakImu(R_ci, keep=20.0) if R_ci is not None else None
        self.bno = V.BnoImu(R_bc, 0.03, keep=20.0)
        self.imu = AnyImu(self.oak, self.bno)
        self.depth = DepthRing()
        self.slam = V.Slam(self.K, self.imu, self.depth, V.slam_options(sync=0.05), feat_w=o.feat_w)
        self.slam.defer_kf = True  # track each frame as soon as it's in; only a new keyframe waits for its depth
        self.feat = V.Features(o.feat_w)
        self.grid = Grid(o.res, o.window)
        self.floor = Floor(o.cam_height)
        self.planner = Planner(o)
        self.follow = Follower(o)
        self.state, self.why = "starting", "waiting for the camera"
        self.pose = None            # rover (x, y, yaw), from where navigation started
        self.p_wb = self.R_wb = None
        self.home = None
        self.home = None            # where navigation started: "back to start" goes here
        self.now_t = 0.0            # `now` of the last frame
        self.goal = None
        self.path = None
        self.trail = []
        self.plan_t = -1e9
        self.map_t = -1e9           # last depth frame time put in the grid
        self.map_wall = -1e9
        self.front = None
        self.front_t = -1e9
        self.near_obst = np.zeros((0, 3))  # obstacle points near the rover it saw but can't see now
        self.obst_keys = np.zeros(0, np.int64)  # the last depth frame's obstacle cells (5 cm), to confirm them
        self.lost_since = None
        self.track_mode, self.inliers = "", 0
        self.cmd = (0.0, 0.0)
        self.dgoal = None
        self.board = {"arm": None, "es": False, "src": ""}
        self.board_src = ""
        self.frames = 0
        self.step_ms = 0.0
        self.first_t = None
        self.warned_up = False
        self.yaw_hist = collections.deque()   # (camera time, heading): what the rover did
        self.cmd_hist = collections.deque()   # (time, turn command, navigation was driving): what it was told
        self.resp = None                      # (delay s, turn rate per unit, fit): see fit_response
        self.resp_t = -1e9
        self.pose_t = 0.0
        self.age = 0.0                        # how old the newest frame was when it was used (s)
        self.lat = None                       # (camera to the worker, held in the worker) for the last frame, s
        self.comp = collections.deque()       # (time, rover heading from the BNO055)
        self.mag_cal = None                   # its magnetometer's calibration, 0-3
        self.comp_off = None                  # navigation's heading minus compass heading (fixed once learned)
        self.comp_learn = []                  # (t, offset) while learning it
        self.comp_t = None
        self.comp_sm = None                   # camera minus compass, smoothed
        self.comp_hist = collections.deque()  # (t, that plus the corrections made): for how fast it changes
        self.comp_corr = 0.0                  # heading turned toward the compass so far
        self.comp_dist = None                 # (since, disagreement before) while the compass is pulled off
        self.comp_hold = -1e9
        self.comp_state, self.comp_err = "off", None

    # ---- inputs
    def add_imu(self, batch):
        if self.oak is not None:
            for s in batch:
                self.oak.add_gyro(s[0], s[4:7])
                self.oak.add_acc(s[0], s[1:4])

    def add_bno(self, t, q_wxyz, mag_cal=None):
        w, x, y, z = q_wxyz
        self.bno.add_q(t, (x, y, z, w))
        R = V.quat_to_R(x, y, z, w)  # the board's axes are the rover's (x forward, z up)
        self.comp.append((t - self.bno.lag, math.atan2(R[1, 0], R[0, 0])))
        while self.comp and t - self.comp[0][0] > 5.0:
            self.comp.popleft()
        if mag_cal is not None:
            self.mag_cal = int(mag_cal)

    def compass_at(self, t):
        """The BNO055's rover heading at t, or None (none within 0.15 s)."""
        if not self.comp:
            return None
        k = min(range(len(self.comp)), key=lambda i: abs(self.comp[i][0] - t))
        return self.comp[k][1] if abs(self.comp[k][0] - t) < 0.15 else None

    def use_compass(self, t, mode):
        """The camera's heading is right from frame to frame but drifts; the compass is noisy and disturbed near steel
        and motors but doesn't drift. Learn the angle between navigation's x axis and magnetic north (a few steady
        seconds), then turn the heading toward the compass's a little each frame (tau seconds to close the gap),
        but only while the two disagree steadily and by less than the gate: a sudden or big difference is the
        compass being pulled off, not the camera drifting."""
        o = self.o
        if not o.compass or self.pose is None:
            self.comp_state = "off"
            return
        yb = self.compass_at(t)
        if yb is None:
            self.comp_state = "no compass"
            return
        if self.mag_cal is None or self.mag_cal < o.compass_cal:
            self.comp_state = f"not calibrated ({self.mag_cal if self.mag_cal is not None else '?'}/3)"
            self.comp_learn = []
            return
        yaw = self.pose[2]
        if self.comp_off is None:
            if mode != "visual":
                return
            self.comp_learn.append((t, wrap(yaw - yb)))
            self.comp_learn = [h for h in self.comp_learn if t - h[0] < 3.0]
            if len(self.comp_learn) >= 15 and t - self.comp_learn[0][0] > 2.0:
                a = np.array([h[1] for h in self.comp_learn])
                m = math.atan2(np.sin(a).mean(), np.cos(a).mean())
                if np.degrees(np.std([wrap(v - m) for v in a])) < 4.0:  # steady (the compass is a degree or two noisy)
                    self.comp_off = m
                    self.comp_sm = None
                    self.log(f"Navigation: compass in use (start heading {math.degrees(m):.0f}° from magnetic north)")
            self.comp_state = "learning"
            return
        e = wrap(yb + self.comp_off - yaw)
        last, self.comp_t = self.comp_t, t
        dt = 0.0 if last is None else max(0.0, t - last)
        # smoothed over about a second: the compass's noise averages out, a disturbance or drift doesn't
        prev = self.comp_sm
        self.comp_sm = e if prev is None else wrap(prev + min(1.0, dt / 1.0) * wrap(e - prev))
        self.comp_err = self.comp_sm
        # how fast the disagreement grows over the last second (leaving out the corrections made here): the camera
        # drifts slower than 3°/s; a steel door, a radiator or the motors' current pull the compass faster
        self.comp_hist.append((t, self.comp_sm + self.comp_corr))
        while len(self.comp_hist) > 2 and t - self.comp_hist[1][0] >= 1.0:
            self.comp_hist.popleft()
        t0, v0 = self.comp_hist[0]
        now_v = self.comp_sm + self.comp_corr
        if t - t0 >= 0.8 and math.degrees(abs(now_v - v0)) / (t - t0) > 3.0:
            if self.comp_dist is None:  # remember what it was before it was pulled off
                self.comp_dist = (t, v0)
            self.comp_hold = t + 2.0
        if self.comp_dist is not None:
            ts, base = self.comp_dist
            if t < self.comp_hold or abs(now_v - base) > math.radians(5):
                if t - ts > 60.0:  # a minute and it hasn't come back: the field is different here; learn anew
                    self.comp_dist, self.comp_off = None, None
                    self.comp_learn, self.comp_hist = [], collections.deque()
                    self.log("Navigation: compass off for a minute (magnetic disturbance): learning north again", "w")
                self.comp_state = "disturbed"
                return
            self.comp_dist = None  # back to where it was: the disturbance has passed
        if abs(self.comp_sm) > math.radians(o.compass_gate):
            self.comp_state = "disagrees"
            return
        self.comp_state = "ok"
        g = min(1.0, dt / o.compass_tau)
        s = self.slam
        R = rot_z(g * self.comp_sm)
        c = s.p_wc.copy()
        self._move(R, c - R @ c, max(0, len(s.kfs) - s.LOCAL_KFS))
        self.comp_corr += g * self.comp_sm

    def add_depth(self, png, t):
        self.depth.add(png, t)

    def imu_behind(self, t):
        """True while the IMU hasn't caught up with a frame at t (its samples come in batches)."""
        return self.oak is not None and self.oak.last_t is not None and self.oak.last_t < t

    def behind(self, t):
        """True while the IMU or the depth for a frame at t may still be on its way."""
        d = self.depth.newest()
        return self.imu_behind(t) or (d is not None and d[0] < t)

    # ---- commands
    def set_goal(self, x, y):
        self.goal = (float(x), float(y))
        self.path, self.plan_t = None, -1e9
        self.follow.reset()
        self.state, self.why = "planning", ""
        return True

    def goto_rel(self, fwd, left):
        if self.pose is None:
            return False
        x, y, yaw = self.pose
        return self.set_goal(x + fwd * math.cos(yaw) - left * math.sin(yaw),
                             y + fwd * math.sin(yaw) + left * math.cos(yaw))

    def clear_goal(self, why=""):
        self.goal, self.path, self.cmd = None, None, (0.0, 0.0)
        self.follow.reset()
        if self.state not in ("starting", "lost"):
            self.state, self.why = "ready", why

    # ---- one frame
    def step(self, t, bgr, now=None):
        """Track this frame, add the newest depth to what it has seen, plan, steer. Returns the drive command."""
        now = time.monotonic() if now is None else now
        self.now_t = now
        t0 = time.perf_counter()
        pts, des, small, _ = self.feat(bgr)
        if self.slam.R_wc is None and self.imu.down_cam(t) is None:
            # the tracker takes "up" from the IMU when it starts: give the IMU a moment to say where down is
            self.first_t = self.first_t or now
            if now - self.first_t < 3.0:
                self.state, self.why = "starting", "waiting for the IMU to find which way is down"
                self.cmd = (0.0, 0.0)
                return self.cmd
            if not self.warned_up:
                self.warned_up = True
                self.log("Navigation: no gravity from the IMU: guessing which way is up from how the camera "
                         "is mounted", "w")
        mode, inl, kf, _ = self.slam.track(t, pts, des)
        self.frames += 1
        if mode == "waiting":
            self.state, self.why = "starting", self._why_not_started(t)
            self.cmd = (0.0, 0.0)
            return self.cmd
        self.track_mode, self.inliers = mode, inl
        R_wc, p_wc = self.slam.R_wc, self.slam.p_wc
        self.R_wb = R_wc @ self.R_cb
        self.p_wb = p_wc - self.R_wb @ self.cam_xyz
        yaw = math.atan2(self.R_wb[1, 0], self.R_wb[0, 0])
        self.pose = (float(self.p_wb[0]), float(self.p_wb[1]), yaw)
        self.pose_t = t
        self.age = max(0.0, now - t)
        if self.lost_since is None:
            self.yaw_hist.append((t, yaw))
        while self.yaw_hist and t - self.yaw_hist[0][0] > 15:
            self.yaw_hist.popleft()

        self.use_compass(t, mode)
        if self.home is None:
            self.home = self.pose[:2]
        self.grid.follow(*self.pose[:2])
        if not self.trail or math.hypot(self.trail[-1][0] - self.pose[0], self.trail[-1][1] - self.pose[1]) > 0.05:
            self.trail.append(self.pose[:2])
            del self.trail[:-2000]
            if self.lost_since is None:  # only where it's sure it was
                self.grid.visit(self.pose[0], self.pose[1], self.o.rover_width / 2)

        dep = self.depth.newest()
        if dep is not None and dep[0] != self.map_t and now - self.map_wall >= 1.0 / self.o.map_hz \
                and abs(dep[0] - t) < 0.1:
            self.add_to_grid(dep[0], self.depth.decode(*dep), t, R_wc, p_wc)
            self.map_wall = now

        lost = mode == "imu"
        if lost:
            self.lost_since = self.lost_since or now
        else:
            self.lost_since = None
        v, w = self.decide(now)
        # the page caps the speed and the turn speed anyway: do it here, so the commands remembered below are the
        # ones the board really gets (both scaled by the same factor, so the rover keeps to the same arc)
        f = min(1.0, self.o.speed / max(abs(v), 1e-6), self.o.turn_speed / max(abs(w), 1e-6))
        self.cmd = (round(v * f, 3), round(w * f, 3))
        self.cmd_hist.append((now, self.cmd[1], self.goal is not None and self.state == "driving"))
        while self.cmd_hist and now - self.cmd_hist[0][0] > 15:
            self.cmd_hist.popleft()
        if now - self.resp_t > 1.0:
            self.resp_t = now
            self.fit_response()
        self.step_ms = (time.perf_counter() - t0) * 1000
        return self.cmd

    def fit_response(self):
        """How the rover answers a turn command: after how long (D, s) and how fast (K, rad/s per unit; negative,
        as a positive command turns right), from the last 15 s of commands and of the headings the camera saw:
        heading rate(t) = K * command(t - D), best fit over D = 0..1.2 s. D is everything between deciding and
        the camera seeing the turn: the drive loop, serial, the board's ramp, the motors, the camera."""
        if len(self.yaw_hist) < 30 or len(self.cmd_hist) < 30:
            return
        T = np.array([h[0] for h in self.yaw_hist])
        Y = np.unwrap(np.array([h[1] for h in self.yaw_hist]))
        dt = np.diff(T)
        ok = (dt > 1e-3) & (dt < 0.3)
        tm, r = ((T[1:] + T[:-1]) / 2)[ok], (np.diff(Y)[ok] / dt[ok])
        keep = np.abs(r) < 6.0
        tm, r = tm[keep], r[keep]
        C = np.array([(c[0], c[1], c[2]) for c in self.cmd_hist])
        best = None
        for D in np.arange(0.0, 1.21, 1 / 30):
            i = np.searchsorted(C[:, 0], tm - D, side="right") - 1
            use = (i >= 0) & (C[np.clip(i, 0, None), 2] > 0)
            w = C[np.clip(i, 0, None), 1][use]
            rr = r[use]
            if (np.abs(w) > 0.05).sum() < 15:
                return  # not enough turning under navigation's command to tell
            ww = float(w @ w)
            K = float(w @ rr) / ww
            r2 = 1 - float(((rr - K * w) ** 2).sum()) / max(float(rr @ rr), 1e-9)
            if best is None or r2 > best[2]:
                best = (float(D), K, r2)
        D, K, r2 = best
        if r2 < 0.4 or K > -0.2:
            return  # no clear answer (or the rover turned the "wrong" way): don't predict from it
        if self.resp is None:
            self.resp = (D, K, r2)
        else:
            d0, k0, _ = self.resp
            self.resp = (0.7 * d0 + 0.3 * D, 0.7 * k0 + 0.3 * K, r2)

    def yaw_ahead(self, now):
        """The heading once the commands already sent have taken effect: what the camera saw at pose_t, plus what
        the commands from pose_t - D up to now will still turn (each lasts until the next). The next command acts
        from then on, so that's the heading to steer from."""
        yaw = self.pose[2]
        if self.resp is None or not self.o.predict:
            return yaw
        D, K, _ = self.resp
        lo = self.pose_t - D
        turn = 0.0
        h = self.cmd_hist
        for k in range(len(h)):
            a = h[k][0]
            b = h[k + 1][0] if k + 1 < len(h) else now
            a, b = max(a, lo), min(b, now)
            if b > a:
                turn += K * h[k][1] * (b - a)
        return wrap(yaw + max(-1.6, min(1.6, turn)))

    def _why_not_started(self, t):
        if not self.depth.items:
            return "no depth from the camera yet"
        gap = min(abs(td - t) for td, _ in self.depth.items)
        if gap > self.slam.a.sync:
            return (f"no depth within {self.slam.a.sync * 1000:.0f} ms of a frame (nearest {gap * 1000:.0f} ms): "
                    f"is depth running at its frame rate?")
        return "too few features with depth: point the camera at something with texture, 0.5-4 m away"

    def add_to_grid(self, td, D, t, R_wc, p_wc):
        """One depth frame into the grid of what it has seen lately (which fades as it goes), and the free distance
        straight ahead."""
        R = R_wc @ self.imu.delta_cam(t, td)  # the camera when the depth was taken
        Pc, cols = depth_points(D, self.K)
        P = Pc @ R.T + p_wc
        r = np.hypot(P[:, 0] - p_wc[0], P[:, 1] - p_wc[1])
        self.floor.update(P[:, 2] - p_wc[2], r)
        if self.floor.h is None:
            return
        floor_z = p_wc[2] - self.floor.h
        ends, hits, _, obst = scan(P, cols, p_wc, floor_z, self.o, (D.shape[1] + 3) // 4)
        self.grid.fade(td, self.o.forget)
        self.grid.integrate(p_wc[:2].copy(), ends, hits, self.o.depth_min)
        self.map_t = td
        # anything right in front of the rover: what this frame sees, and what it saw before that it can't see now
        # (closer than the stereo measures, or below the picture). A foot it drove up to used to vanish from the
        # depth at ~35 cm, and the rover took that for a clear way and pushed on into it.
        Pn = self._near_obstacles(P[obst], R, p_wc, D.shape)
        Pb = (Pn - self.p_wb) @ self.R_wb  # in the rover frame (x forward, y left)
        lane = (Pb[:, 0] > 0) & (np.abs(Pb[:, 1]) < self.o.rover_width / 2 + 0.07)
        ahead = np.sort(Pb[lane, 0])
        # the third nearest point, so one or two stray depth pixels don't stop it
        self.front = float(ahead[min(2, len(ahead) - 1)] - self.o.rover_len / 2) if len(ahead) >= 3 else None
        self.front_t = td
        # what it knows is close by but can't see now (too close for the stereo, or beside the rover since it
        # turned) stays in the grid however long ago it was seen: a box it's going round isn't forgotten while
        # it's alongside
        self.grid.mark(self.near_obst[:, :2])

    def _near_obstacles(self, Pobs, R, p_wc, shape, keep=1.5, cell=0.03):
        """This frame's obstacle points plus the remembered ones it can't see now, within `keep` m of the rover.
        Remembered are only points seen where the stereo is sure (5 cm beyond depth_min) and in two depth frames
        running: a speck at the edge of its range, remembered, would stop the rover for good. A remembered point
        is dropped once the camera would surely see it (in the picture, that far) and doesn't (it moved away), or
        once the rover stands on it (it isn't there)."""
        sure_z = self.o.depth_min + 0.05
        mem = self.near_obst
        if len(mem):
            Pc = (mem - p_wc) @ R  # in the camera, when the depth was taken
            z = Pc[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                u = self.K[0, 0] * Pc[:, 0] / z + self.K[0, 2]
                v = self.K[1, 1] * Pc[:, 1] / z + self.K[1, 2]
            seen = (z > sure_z) & (u >= 0) & (u < shape[1]) & (v >= 0) & (v < shape[0])
            mem = mem[~seen]
        Pobs = Pobs[np.hypot(Pobs[:, 0] - self.p_wb[0], Pobs[:, 1] - self.p_wb[1]) < keep]
        key = np.floor(Pobs[:, :2] / 0.05).astype(np.int64) + (1 << 20)
        again = np.zeros(len(Pobs), bool)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                again |= np.isin((key[:, 0] + di) << 21 | (key[:, 1] + dj), self.obst_keys)
        self.obst_keys = np.unique(key[:, 0] << 21 | key[:, 1])
        sure = again & (((Pobs - p_wc) @ R)[:, 2] > sure_z)
        P = np.vstack([mem, Pobs[sure]])
        Pb = (P - self.p_wb) @ self.R_wb
        under = (np.abs(Pb[:, 0]) < self.o.rover_len / 2) & (np.abs(Pb[:, 1]) < self.o.rover_width / 2)
        P = P[(np.hypot(Pb[:, 0], Pb[:, 1]) < keep) & ~under]
        if len(P):  # one point per few cm, so it doesn't grow
            _, first = np.unique(np.floor(P / cell).astype(np.int64), axis=0, return_index=True)
            P = P[first]
        self.near_obst = P
        return np.vstack([P, Pobs])

    def _better(self, path):
        """Switch to the new path? Only if the rover has come off the current one (0.35 m), or the new one is
        clearly cheaper than what's left of it (A*'s cost: length, and closeness to obstacles): a new plan every
        second that's a cell to one side would move the point it steers at, and the rover would weave."""
        x, y = self.pose[:2]
        P = np.asarray(self.path, float)[self.follow.idx:]
        if len(P) < 2:
            return True
        A, B = P[:-1], P[1:]
        d = B - A
        L2 = np.maximum((d * d).sum(1), 1e-9)
        u = np.clip(((x - A[:, 0]) * d[:, 0] + (y - A[:, 1]) * d[:, 1]) / L2, 0, 1)
        near = A + d * u[:, None]
        dist = np.hypot(near[:, 0] - x, near[:, 1] - y)
        k = int(np.argmin(dist))
        if dist[k] > 0.35:
            return True
        # what's left of it, from the rover's place on it, against the new one, both at today's costs: a path that
        # now runs past something new costs more (the cost rises near obstacles), so it's dropped for one around
        rest = [tuple(near[k])] + [tuple(p) for p in P[k + 1:]]
        old = self.planner.path_cost(rest, 0, (x, y)) + dist[k]
        new = self.planner.path_cost(path, 0, (x, y))
        return not math.isfinite(old) or new < old - max(0.3, 0.1 * old)

    def decide(self, now):
        o = self.o
        if self.goal is None:
            if self.state not in ("arrived",):
                self.state = "ready"
                self.why = "" if self.lost_since is None else "tracking lost"
            return (0.0, 0.0)
        if self.lost_since is not None and now - self.lost_since > o.lost_stop:
            self.state, self.why = "lost", "can't see enough to know where it is: stopped"
            return (0.0, 0.0)
        if self.board.get("es"):
            self.clear_goal("emergency stop")
            return (0.0, 0.0)
        src = self.board.get("src") or ""
        if src != self.board_src:
            self.board_src = src
            if src in ("web", "http", "can", "i2c"):  # a person drives from another link: let go of the goal
                self.clear_goal(f"driven from the rover's {src} link")
                self.log(f"Navigation: goal dropped, someone drove from the rover's {src} link", "w")
                return (0.0, 0.0)
        need = self.path is None or now - self.plan_t > o.plan_period
        forced = self.path is None
        ahead = self.front if now - self.front_t < 1.0 else None
        if ahead is not None and ahead < o.slow_dist and now - self.plan_t > 0.3:
            need = True  # something in the way: look for a way round now, not at the next plan
        if not need and self.planner.cost is not None and \
                self.planner.blocked(self.path, self.follow.idx, self.pose[:2]):
            need = forced = True
        if need:
            self.planner.update(self.grid)
            if not forced and self.planner.blocked(self.path, self.follow.idx, self.pose[:2]):
                forced = True
            path, why = self.planner.plan(self.pose[:2], self.goal)
            self.plan_t = now
            if path is None:
                self.path = None
                self.state, self.why = "blocked", why
                return (0.0, 0.0)
            # the straight line, once it's clear, always: that's where it's going
            if forced or not o.path_keep or len(path) == 2 or self._better(path):
                self.follow.reset()
                self.path = path
        if self.board.get("arm") is False:
            self.state, self.why = "waiting", "arm the rover to go"
            return (0.0, 0.0)
        front = self.front if now - self.front_t < 1.0 else None
        v, w, self.dgoal, why = self.follow(self.pose[0], self.pose[1], self.yaw_ahead(now), self.path, front)
        if why.startswith("blocked") and self.planner.goal_moved and self.dgoal < o.stop_dist + 0.2:
            # the goal is inside what's in front (a box, a wall): this is as close as it gets
            self.log(f"Navigation: arrived as close as it can get: the goal is inside something "
                     f"{math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1]):.2f} m away")
            self.goal, self.path = None, None
            self.state, self.why = "arrived", "as close as it can get"
            return (0.0, 0.0)
        if why == "arrived":
            self.log(f"Navigation: arrived ({self.dgoal:.2f} m from the goal)")
            self.goal, self.path = None, None
            self.state, self.why = "arrived", ""
            return (0.0, 0.0)
        self.state = "blocked" if why.startswith("blocked") else "driving"
        self.why = why if why.startswith("blocked") else ""
        return (round(v, 3), round(w, 3))

    def _move(self, R, t, first_kf=0):
        """Move the tracker (and its keyframes from first_kf on) by x -> R x + t."""
        s = self.slam
        for k in s.kfs[first_kf:]:
            k.Xw = k.Xw @ R.T + t
            k.R_wc = R @ k.R_wc
            k.p_wc = R @ k.p_wc + t
        s.R_wc = R @ s.R_wc
        s.p_wc = R @ s.p_wc + t
        s.v = R @ s.v
        if s.pending_kf is not None:
            pt, pts, des, Rk, pk, tol = s.pending_kf
            s.pending_kf = (pt, pts, des, R @ Rk, R @ pk + t, tol)

    # ---- what the pages show
    def status(self):
        s = {"st": self.state, "why": self.why, "track": self.track_mode, "inl": self.inliers,
             "ms": round(self.step_ms), "frames": self.frames}
        if self.pose is not None:
            s["pose"] = [round(self.pose[0], 3), round(self.pose[1], 3), round(self.pose[2], 3)]
        if self.home is not None:
            s["home"] = [round(v, 2) for v in self.home]
        if self.goal is not None:
            s["goal"] = [round(v, 2) for v in self.goal]
            if self.dgoal is not None:
                s["d"] = round(self.dgoal, 2)
        if self.path:
            s["path"] = [[round(x, 2), round(y, 2)] for x, y in self.path]
            s["straight"] = len(self.path) == 2  # the line to the goal, nothing in the way
        s["trail"] = [[round(x, 2), round(y, 2)] for x, y in self.trail[-400:]]
        s["cmd"] = list(self.cmd)
        s["age"] = round(self.age * 1000)
        s["compass"] = {"st": self.comp_state, "cal": self.mag_cal,
                        "err": None if self.comp_err is None else round(math.degrees(self.comp_err), 1)}
        if self.lat is not None:
            s["lat"] = [round(self.lat[0] * 1000), round(self.lat[1] * 1000)]
        if self.resp is not None:
            s["resp"] = [round(self.resp[0], 2), round(math.degrees(-self.resp[1])), round(self.resp[2], 2)]
        s["front"] = None if self.front is None else round(self.front, 2)
        s["cam_h"] = None if self.floor.h is None else round(self.floor.h, 3)
        if self.grid.x0 is not None:
            h, w = self.grid.L.shape
            s["map"] = {"x0": round(self.grid.x0, 3), "y0": round(self.grid.y0, 3), "res": self.grid.res,
                        "w": w, "h": h, "v": self.grid.version}
        return s


def render(grid: Grid, planner: Planner = None, scale=1):
    """What it has seen lately, as a picture with +y up: unknown dark, free grey, obstacles white, no-go margin
    red."""
    import cv2
    L = grid.L
    img = np.empty(L.shape + (3,), np.uint8)
    img[:] = (34, 30, 27)                       # unknown (BGR)
    img[L < FREE] = (82, 74, 66)                # free
    if planner is not None and planner.margin is not None and planner.margin[1:] == (grid.x0, grid.y0):
        f = max(1, int(round(planner.res / grid.res)))
        m = np.kron(planner.margin[0], np.ones((f, f), bool))
        hh, ww = min(m.shape[0], L.shape[0]), min(m.shape[1], L.shape[1])
        sub = img[:hh, :ww]
        sub[m[:hh, :ww] & (L[:hh, :ww] <= OCC)] = (52, 48, 110)
    img[L > OCC] = (235, 235, 235)              # obstacle
    img = img[::-1]                             # row 0 = top = largest y
    if scale != 1:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    return img


# ------------------------------------------------------------------------------------------ the worker process


def worker(inq, outq, opts: dict, *_):
    """Run by teleop_web.py in its own process (see NavLink). Messages in:
        ("calib", K, size, json)   ("frame", nv12 bytes, w, h, t)   ("depth", png, t)   ("imu", batch)
        ("bno", t, q_wxyz)         ("board", {arm, es, src})          ("cmd", op, args)   ("stop",)
    and out: ("cmd", throttle, turn, t)  ("status", dict)  ("map", png bytes, meta)  ("log", text, level)"""
    import cv2
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    o = options(**opts.get("o", {}))
    cam_xyz = opts.get("cam_xyz", V.CAM_XYZ_DEFAULT)

    def put(m):
        try:
            outq.put_nowait(m)
        except queue.Full:
            pass

    def log(text, level="i"):
        put(("log", text, level))

    core = None
    frames = collections.deque()  # (message, time received): waiting for their depth and IMU to arrive
    pending = []      # commands before the camera is ready
    status_t = map_t = 0.0
    map_v = -1
    dropped = 0
    while True:
        try:
            msgs = [inq.get(timeout=0.05)]
            while True:
                msgs.append(inq.get_nowait())
        except queue.Empty:
            pass
        except (EOFError, OSError):
            return
        for m in msgs if msgs and msgs[0] is not None else []:
            k = m[0]
            if k == "stop":
                return
            if k == "calib":
                if core is None:
                    core = NavCore(m[1], m[3], cam_xyz, o, log)
                    log(f"Navigation: features at {o.feat_w} px; IMU: the OAK's when it sends, else the board's BNO055"
                        if core.oak is not None else
                        f"Navigation: features at {o.feat_w} px; IMU: the board's BNO055 (the OAK has none)")
                    for c in pending:
                        try:
                            _command(core, *c, log)
                        except Exception as e:
                            log(f"Navigation: {c[0]}: {type(e).__name__}: {e}", "e")
                    pending = []
                continue
            if k == "frame":
                frames.append((m, time.monotonic()))
                while len(frames) > 3:  # falling behind: the oldest go
                    frames.popleft()
                    dropped += 1
                continue
            if core is None:
                if k == "cmd":
                    pending.append(m[1:])
                continue
            try:
                _handle(core, m, log)
            except Exception as e:
                log(f"Navigation: {k}: {type(e).__name__}: {e}", "e")
        now = time.monotonic()
        # Each frame is steered from as soon as it can be: once the IMU has caught up with it (its samples come in
        # batches; at most 60 ms). Only the very first frame waits for its depth too (up to 0.25 s), as the tracker
        # starts from it; after that a keyframe that needs depth waits for it on its own (Slam.defer_kf). When
        # frames queue up (a slow step), only the newest is used: steering from an old one is steering late.
        while core is not None and frames:
            started = core.slam.R_wc is not None
            ready = [i for i, (fm, rt) in enumerate(frames)
                     if (now - rt > (0.06 if started else 0.25))
                     or not (core.imu_behind(fm[4]) if started else core.behind(fm[4]))]
            if not ready:
                break
            for _ in range(ready[-1]):
                frames.popleft()
                dropped += 1
            (_, data, w, h, t), rt = frames.popleft()
            core.lat = (rt - t, now - rt)  # camera to here, and held here
            try:
                y, x = core.step(t, nv12_to_bgr(data, w, h), now)
            except Exception as e:  # keep going: one bad frame mustn't end navigation
                y, x = 0.0, 0.0
                log(f"Navigation: {type(e).__name__}: {e}", "e")
            put(("cmd", y, x, time.monotonic()))
            now = time.monotonic()
        if core is not None and now - status_t > 0.2:
            status_t = now
            try:
                st = core.status()
                st["dropped"] = dropped
                put(("status", st))
                if core.grid.x0 is not None and core.grid.version != map_v and now - map_t > 1.0:
                    map_t, map_v = now, core.grid.version
                    planner = core.planner if core.planner.cost is not None else None
                    ok, png = cv2.imencode(".png", render(core.grid, planner))
                    if ok:
                        put(("map", png.tobytes(), st.get("map")))
            except Exception as e:
                log(f"Navigation: status: {type(e).__name__}: {e}", "e")


def _handle(core, m, log):
    k = m[0]
    if k == "depth":
        core.add_depth(m[1], m[2])
    elif k == "imu":
        core.add_imu(m[1])
    elif k == "bno":
        core.add_bno(m[1], m[2], m[3] if len(m) > 3 else None)
    elif k == "board":
        core.board.update(m[1])
    elif k == "cmd":
        _command(core, *m[1:], log)


def nv12_to_bgr(data, w, h):
    """A raw NV12 frame (rows may be padded to a wider stride) as BGR."""
    import cv2
    buf = np.frombuffer(data, np.uint8)
    rows = h * 3 // 2
    if len(buf) % rows == 0 and len(buf) // rows >= w:
        img = buf.reshape(rows, len(buf) // rows)[:, :w]
        return cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_YUV2BGR_NV12)
    gray = buf[:w * h].reshape(h, w)  # unexpected layout: the brightness alone is enough for tracking
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def _command(core, op, args, log):
    if op == "goal":
        core.set_goal(args["x"], args["y"])
        log(f"Navigation: going to ({args['x']:.2f}, {args['y']:.2f})")
    elif op == "goto":
        if core.goto_rel(args.get("x", 0.0), args.get("y", 0.0)):
            log(f"Navigation: going {args.get('x', 0):.2f} m ahead, {args.get('y', 0):.2f} m left")
        else:
            log("Navigation: doesn't know where it is yet (camera starting), can't go anywhere", "w")
    elif op == "home":
        if core.home is not None and core.set_goal(*core.home):
            log("Navigation: going back to where it started")
        else:
            log("Navigation: doesn't know where it is yet (camera starting)", "w")
    elif op == "clear":
        core.clear_goal("goal cleared")
    elif op == "opts":  # settings changed on the page
        for k, v in args.items():
            if hasattr(core.o, k):
                setattr(core.o, k, v)
        core.plan_t = -1e9
    elif op == "takeover":
        if core.goal is not None:
            core.clear_goal(args.get("why", "someone else is driving"))
            log(f"Navigation: stopped, {args.get('why', 'someone else is driving')}", "w")


class NavLink:
    """teleop_web.py's side: starts and stops the worker process and passes messages both ways."""

    CMD_FRESH = 0.4   # s a drive command from the worker stays good for

    def __init__(self, log, cam_xyz, opts=None):
        import multiprocessing as mp
        self.log = log
        self.cam_xyz = list(cam_xyz)
        self.opts = dict(opts or {})
        self.ctx = mp.get_context("spawn")
        self.proc = self.inq = self.outq = None
        self.calib = None
        self.status = {"st": "off"}
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.map_png, self.map_meta, self.map_v = None, None, 0
        self.started = 0.0
        self.takeover_t = 0.0
        import threading
        self.lock = threading.Lock()
        self.cmd_ev = threading.Event()  # set when a new drive command comes in: the drive loop sends it at once

    @property
    def active(self) -> bool:
        return self.proc is not None

    def start(self):
        if self.proc is not None:
            return
        self.inq, self.outq = self.ctx.Queue(maxsize=120), self.ctx.Queue(maxsize=60)
        self.proc = self.ctx.Process(target=worker, args=(self.inq, self.outq, {"o": self.opts,
                                                                                 "cam_xyz": self.cam_xyz}),
                                     daemon=True, name="nav")
        self.proc.start()
        self.started = time.monotonic()
        self.status = {"st": "starting", "why": "waiting for the camera"}
        self.map_png = self.map_meta = None
        if self.calib is not None:
            self._put(("calib", *self.calib))
        import threading
        threading.Thread(target=self._reader, args=(self.proc, self.outq), daemon=True, name="nav-reader").start()
        self.log("Navigation on: tap the map, or give a point, to send the rover there")

    def stop(self, why=""):
        proc, self.proc = self.proc, None
        if proc is None:
            return
        try:
            self.inq.put(("stop",), timeout=0.5)
        except Exception:
            pass
        outq = self.outq

        def finish():  # off the caller's thread
            proc.join(5)
            if proc.is_alive():
                proc.terminate()
            try:  # its last words after _reader stopped listening
                while True:
                    m = outq.get_nowait()
                    if m[0] == "log":
                        self.log(m[1], m[2])
            except Exception:
                pass
        import threading
        threading.Thread(target=finish, daemon=True, name="nav-stop").start()
        self.cmd_t = 0.0
        self.status = {"st": "off"}
        self.log("Navigation off" + (f": {why}" if why else ""))

    def _put(self, m) -> bool:
        if self.proc is None:
            return False
        try:
            self.inq.put_nowait(m)
            return True
        except (queue.Full, ValueError, OSError):
            return False

    def _reader(self, proc, outq):
        while self.proc is proc:
            try:
                m = outq.get(timeout=0.3)
            except queue.Empty:
                if not proc.is_alive() and self.proc is proc:
                    self.proc = None
                    self.cmd_t = 0.0
                    self.status = {"st": "off", "why": f"navigation process stopped (exit {proc.exitcode})"}
                    self.log(f"Navigation process stopped (exit code {proc.exitcode})", "e")
                continue
            except (EOFError, OSError):
                return
            k = m[0]
            if k == "cmd":
                self.cmd, self.cmd_t = (m[1], m[2]), m[3]
                self.cmd_ev.set()
            elif k == "status":
                self.status = m[1]
            elif k == "map":
                self.map_png, self.map_meta = m[1], m[2]
                self.map_v += 1
            elif k == "log":
                self.log(m[1], m[2])

    # ---- in
    def feed_calib(self, K, size, calib_json):
        self.calib = (K, size, calib_json)
        self._put(("calib", K, size, calib_json))

    def feed_frame(self, data, w, h, t):
        self._put(("frame", data, w, h, t))

    def feed_depth(self, png, t):
        self._put(("depth", png, t))

    def feed_imu(self, batch):
        self._put(("imu", batch))

    def feed_board(self, tel, t):
        if tel is None:
            return
        self._put(("board", {"arm": bool(tel.get("arm")), "es": bool(tel.get("es")), "src": tel.get("src", "")}))
        imu = tel.get("imu") or {}
        q, cal = imu.get("q"), imu.get("cal")
        if q and len(q) == 4:
            self._put(("bno", t, q, cal[3] if isinstance(cal, list) and len(cal) == 4 else None))

    def command(self, op, **args):
        if op == "start":
            self.start()
        elif op == "stop":
            self.stop()
        elif op == "toggle":
            self.stop() if self.active else self.start()
        else:
            if not self.active:
                self.start()
            self._put(("cmd", op, args))

    # ---- out
    def drive_command(self, now):
        """(throttle, turn) while navigation is driving, else None."""
        if self.proc is None or now - self.cmd_t > self.CMD_FRESH:
            return None
        if self.status.get("st") not in ("driving", "blocked", "planning"):
            return None
        return self.cmd

    def takeover(self, why):
        """A person drives: drop the goal (at most twice a second, however long they hold the keys)."""
        now = time.monotonic()
        if now - self.takeover_t > 0.5:
            self.takeover_t = now
            self.cmd_t = 0.0
            self._put(("cmd", "takeover", {"why": why}))

    def set_options(self, **kw):
        self.opts.update(kw)
        self._put(("cmd", "opts", kw))

    def page_status(self):
        s = dict(self.status)
        s["on"] = self.active
        s["img"] = self.map_v if self.map_png is not None else None
        return s

    def board_status(self):
        """The short form the rover's own page shows (passed through the board)."""
        s = self.status
        out = {"st": s.get("st", "off")}
        if s.get("why"):
            out["why"] = s["why"][:48]
        if "d" in s:
            out["d"] = s["d"]
        return out


# ------------------------------------------------------------------------------------------ replay a recording


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("rrd", help="a teleop recording with colour video, depth and (ideally) the OAK's IMU")
    ap.add_argument("--goal", type=float, nargs=2, default=(5.0, 0.0), metavar=("X", "Y"),
                    help="the goal it plans to all along the drive, m from where the replay starts: X ahead, Y left "
                         "(default 5 0)")
    ap.add_argument("--rate", type=float, default=10, help="frames per second to track, as the Jetson would")
    ap.add_argument("--no-viewer", action="store_true", help="don't open Rerun")
    ap.add_argument("--start", type=float, default=0.0, help="replay from this many seconds into the recording")
    ap.add_argument("--until", type=float, help="...and stop this many seconds in")
    ap.add_argument("--out", help="output prefix (default: next to the recording)")
    ap.add_argument("--focal-scale", type=float, default=V.FOCAL_SCALE,
                    help=f"the colour camera's focal length over what its calibration says (default {V.FOCAL_SCALE}): "
                         "replay a drive that turns on the spot a few times with a few values; the right one draws "
                         "each wall once instead of as a fan")
    a = ap.parse_args()

    import cv2
    import rerun as rr
    import rerun.blueprint as rrb

    base = a.out or os.path.splitext(a.rrd)[0]
    print(f"reading {a.rrd} ...", flush=True)
    d = V.load(a.rrd)
    if not d["video"] or not d["depth"] or d["K"] is None:
        sys.exit("needs colour video, depth and the camera pinhole")
    K640 = d["K"]
    if d["res"] and d["res"] != (640, 360):
        K640 = K640.copy()
        K640[0] *= 640 / d["res"][0]
        K640[1] *= 360 / d["res"][1]
    cam_xyz = d["mount_t"] if d["mount_t"] is not None else V.CAM_XYZ_DEFAULT
    o = options(focal_scale=a.focal_scale)
    core = NavCore(K640, d["calib"] or "", cam_xyz, o, log=lambda *x: print(" ", x[0]))
    core.board = {"arm": False, "es": False, "src": ""}  # it plans, but the recording decides where the rover goes
    if not d["gyro"]:  # no OAK IMU in this recording: the board's BNO055 (all of it up front, as it's 20 Hz)
        core.oak = core.imu.oak = None
        core.bno.keep = None
        for t, q in d["bno"]:
            core.bno.add_q(t, q)
    print(f"  IMU: {core.imu.name if core.imu.last_t is not None else (core.oak or core.bno).name}")

    rr.init("ugv_nav")
    sinks = [rr.FileSink(base + "_nav.rrd")]
    if not a.no_viewer:
        rr.spawn(connect=False, memory_limit="30%")
        sinks.insert(0, rr.GrpcSink())
    rr.set_sinks(*sinks, default_blueprint=rrb.Blueprint(rrb.Horizontal(
        rrb.Spatial2DView(origin="map", name="What it sees, from above"),
        rrb.Vertical(rrb.Spatial2DView(origin="camera", name="Camera"),
                     rrb.TextLogView(origin="nav", name="Navigation")), column_shares=[3, 1]), collapse_panels=True))

    # feed everything in time order, tracking `rate` frames a second (the newest), like the worker does
    events = [(t, 1, "depth", p) for t, p in d["depth"]]
    if core.oak is not None:
        acc = dict((t, v) for t, v in d["acc"])
        events += [(t, 0, "imu", [t, *(acc.get(t) or (0.0, 9.8, 0.0)), *g]) for t, g in d["gyro"]]
    events.sort(key=lambda e: (e[0], e[1]))
    ei = 0
    cc = __import__("av").CodecContext.create("h264", "r")
    times, last_t, n = [], -1e9, 0
    kinds = collections.Counter()  # plans: straight, round, none
    t0_wall = time.monotonic()
    t_first = d["video"][0][0]
    import av
    for t, data in d["video"]:
        times.append(t)
        try:
            frames = cc.decode(av.Packet(data))
        except Exception:
            times.pop()
            continue
        for fr in frames:
            tf = times.pop(0)
            batch = []
            while ei < len(events) and events[ei][0] <= tf:
                e = events[ei]
                if e[2] == "depth":
                    core.add_depth(e[3], e[0])
                else:
                    batch.append(e[3])
                ei += 1
            if batch:
                core.add_imu(batch)
            if tf - last_t < 1.0 / a.rate - 1e-3 or tf - t_first < a.start:
                continue
            if a.until is not None and tf - t_first > a.until:
                break
            last_t = tf
            bgr = fr.reformat(width=640, height=360, format="bgr24").to_ndarray()
            plan_t = core.plan_t
            core.step(tf, bgr, now=tf)
            n += 1
            if core.goal is None and core.pose is not None and core.state != "starting":
                core.goto_rel(*a.goal)
            if core.plan_t != plan_t:
                kinds["none" if core.path is None else "straight" if len(core.path) == 2 else "round"] += 1
            if n % 5 == 0:
                rr.set_time("time", timestamp=tf)
                log_map(rr, core)
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
                rr.log("camera", rr.EncodedImage(contents=jpg.tobytes(), media_type="image/jpeg"))
            if n % 50 == 0 and core.pose is not None:
                plan = "-" if core.path is None else "straight" if len(core.path) == 2 else f"round ({len(core.path)} pts)"
                print(f"  {tf - t_first:6.1f} s  {core.track_mode:10s} {plan:15s} at "
                      f"({core.pose[0]:+.2f}, {core.pose[1]:+.2f})"
                      f"  floor {core.floor.h if core.floor.h is None else round(core.floor.h, 3)} m below the camera"
                      f"  {core.step_ms:.0f} ms/frame", flush=True)
    print(f"replayed {n} frames in {time.monotonic() - t0_wall:.0f} s; camera {core.floor.h:.3f} m above the floor")
    tot = max(1, sum(kinds.values()))
    print(f"plans to the goal: {kinds['straight']} straight ({100 * kinds['straight'] / tot:.0f}%), "
          f"{kinds['round']} round something ({100 * kinds['round'] / tot:.0f}%), {kinds['none']} no way")
    rr.set_time("time", timestamp=last_t + 1)
    log_map(rr, core)
    cv2.imwrite(base + "_nav.png", picture(core, core.path))
    print(f"wrote {base}_nav.png (the last frame) and {base}_nav.rrd")


def to_px(core, pts, scale=1):
    g = core.grid
    pts = np.asarray(pts, float).reshape(-1, 2)
    return np.c_[(pts[:, 0] - g.x0) / g.res, g.L.shape[0] - (pts[:, 1] - g.y0) / g.res] * scale


def log_map(rr, core):
    if core.grid.x0 is None:
        return
    img = render(core.grid, core.planner if core.planner.cost is not None else None)
    rr.log("map/grid", rr.Image(img, color_model="BGR"))
    if core.trail:
        rr.log("map/trail", rr.LineStrips2D([to_px(core, core.trail)], colors=[[230, 60, 50]], radii=1.0))
    if core.pose is not None:
        x, y, yaw = core.pose
        tip = (x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw))
        rr.log("map/rover", rr.Points2D(to_px(core, [core.pose[:2]]), radii=4.0, colors=[[255, 60, 40]]))
        rr.log("map/heading", rr.LineStrips2D([to_px(core, [core.pose[:2], tip])], colors=[[255, 160, 40]], radii=1.5))
    if core.home is not None:
        rr.log("map/home", rr.Points2D(to_px(core, [core.home]), radii=5.0, colors=[[60, 220, 90]]))
    if core.path:
        rr.log("map/path", rr.LineStrips2D([to_px(core, core.path)], colors=[[60, 170, 255]], radii=1.5))
    if core.goal is not None:
        rr.log("map/goal", rr.Points2D(to_px(core, [core.goal]), radii=6.0, colors=[[60, 170, 255]]))


def picture(core, path, scale=3):
    import cv2
    img = render(core.grid, core.planner, scale=scale)

    def line(pts, col, w):
        p = to_px(core, pts, scale).astype(np.int32)
        cv2.polylines(img, [p.reshape(-1, 1, 2)], False, col, w, cv2.LINE_AA)

    line(core.trail, (50, 60, 230), 2)
    if path:
        line(path, (255, 170, 60), 3)
    for pt, col in ((core.home, (90, 220, 60)), (core.goal, (255, 170, 60)), (core.pose[:2], (40, 60, 255))):
        if pt is not None:
            c = to_px(core, [pt], scale)[0].astype(int)
            cv2.circle(img, (int(c[0]), int(c[1])), 3 * scale, col, -1, cv2.LINE_AA)
    # crop to what's been seen
    seen = np.argwhere((img != (34, 30, 27)).any(axis=2))
    (r0, c0), (r1, c1) = seen.min(0), seen.max(0)
    pad = 20
    return img[max(0, r0 - pad):r1 + pad, max(0, c0 - pad):c1 + pad]


if __name__ == "__main__":
    main()
