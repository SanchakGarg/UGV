"""Seeded procedural city layout, in plain Python.

Builds a grid of streets (asphalt road + flush sidewalks) and blocks of buildings, then parked cars,
street furniture, obstacles on the default route and walking pedestrians. Nothing here touches USD
or Isaac: city_usd.py turns it into a stage, export_map() into Nav2's prior map, and draw_preview()
into a top-down PNG.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from .params import World

N_FACADE_STYLES = 8
N_SHOPFRONTS = 4
N_POSTERS = 96
N_WALL_STYLES = 4
GROUND_FLOOR_HEIGHT = 4.0

# kind -> (size x, size y, size z) of the footprint box, before yaw. Used for placement and preview.
PROP_SIZES = {
    "car": (4.3, 1.8, 1.45),
    "cone": (0.36, 0.36, 0.5),
    "barrier": (1.8, 0.4, 1.0),
    "bin": (0.6, 0.6, 1.0),
    "bench": (1.8, 0.6, 0.85),
    "lamp": (0.3, 0.3, 6.0),
    "bollard": (0.2, 0.2, 0.9),
    "planter": (1.0, 1.0, 3.5),      # pot + tree
    "hydrant": (0.35, 0.35, 0.75),
    "shelter": (3.6, 1.4, 2.6),
    "boxes": (1.2, 1.0, 1.1),        # pile of cardboard boxes
}


@dataclass
class Rect:
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def w(self) -> float:
        return self.x1 - self.x0

    @property
    def h(self) -> float:
        return self.y1 - self.y0

    @property
    def cx(self) -> float:
        return (self.x0 + self.x1) / 2

    @property
    def cy(self) -> float:
        return (self.y0 + self.y1) / 2

    def expand(self, d: float) -> "Rect":
        return Rect(self.x0 - d, self.y0 - d, self.x1 + d, self.y1 + d)

    def overlaps(self, o: "Rect") -> bool:
        return self.x0 < o.x1 and o.x0 < self.x1 and self.y0 < o.y1 and o.y0 < self.y1

    def contains(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


@dataclass
class Poster:
    side: str          # n, s, e, w
    u: float           # centre along the side, metres from its west/south end
    z: float           # centre height
    w: float
    h: float
    poster_id: int


@dataclass
class Building:
    rect: Rect
    height: float
    style: int
    tint: tuple
    shopfront: int
    street_sides: list
    posters: list = field(default_factory=list)


@dataclass
class Prop:
    kind: str
    x: float
    y: float
    yaw: float         # rad, 0 or pi/2 for everything except cones
    color: tuple
    variant: int = 0

    @property
    def size(self) -> tuple:
        return PROP_SIZES[self.kind]

    def footprint(self, pad: float = 0.0) -> Rect:
        sx, sy, _ = self.size
        if abs(math.sin(self.yaw)) > 0.7:
            sx, sy = sy, sx
        return Rect(self.x - sx / 2 - pad, self.y - sy / 2 - pad, self.x + sx / 2 + pad, self.y + sy / 2 + pad)


@dataclass
class Walker:
    p0: tuple
    p1: tuple
    speed: float
    phase: float       # 0..1 along the back-and-forth cycle
    color: tuple
    radius: float = 0.25
    height: float = 1.7

    def position(self, t: float) -> tuple:
        """Position (x, y) and heading (rad) at sim time t: walks p0 -> p1 -> p0 ..."""
        dx, dy = self.p1[0] - self.p0[0], self.p1[1] - self.p0[1]
        length = math.hypot(dx, dy)
        cycle = (t * self.speed / (2 * length) + self.phase) % 1.0
        f = cycle * 2 if cycle < 0.5 else 2 - cycle * 2
        heading = math.atan2(dy, dx) if cycle < 0.5 else math.atan2(-dy, -dx)
        return (self.p0[0] + dx * f, self.p0[1] + dy * f, heading)


@dataclass
class Layout:
    seed: int
    lines: list               # street centre coordinates (same for x and y)
    street_width: float
    road_width: float
    extent: float             # blocks span [-extent, extent]
    wall: float               # perimeter wall centre line at +/- wall
    wall_height: float
    blocks: list
    buildings: list
    plazas: list
    props: list
    walkers: list
    lane_marks: list          # white road paint rects
    wall_style_seed: int
    spawn: tuple
    goal: tuple
    route: list

    @property
    def sidewalk_width(self) -> float:
        return (self.street_width - self.road_width) / 2


# ------------------------------------------------------------------------------------------ helpers
def _split(rng: random.Random, a: float, b: float, n: int, min_len: float) -> list:
    """Split [a, b] into n random parts, each at least min_len long."""
    if n <= 1 or (b - a) < n * min_len:
        return [a, b]
    while True:
        cuts = sorted(rng.uniform(a + min_len, b - min_len) for _ in range(n - 1))
        pts = [a] + cuts + [b]
        if all(pts[i + 1] - pts[i] >= min_len for i in range(n)):
            return pts


def _street_cross_section(layout: Layout, axis: str, line: float, along: float, obstacles: list,
                          window: float = 1.5) -> float:
    """Largest free lateral gap (m) across a street at a point, given obstacle rects.

    axis 'x' = street runs along x (E-W street at y = line), lateral axis is y.
    """
    half = layout.street_width / 2
    lo, hi = line - half, line + half
    spans = []
    for r in obstacles:
        if axis == "x":
            if r.x1 < along - window or r.x0 > along + window:
                continue
            spans.append((max(lo, r.y0), min(hi, r.y1)))
        else:
            if r.y1 < along - window or r.y0 > along + window:
                continue
            spans.append((max(lo, r.x0), min(hi, r.x1)))
    spans = sorted(s for s in spans if s[1] > s[0])
    best, cur = 0.0, lo
    for s0, s1 in spans:
        best = max(best, s0 - cur)
        cur = max(cur, s1)
    return max(best, hi - cur)


# ------------------------------------------------------------------------------------------ build
def build_layout(world: World) -> Layout:
    rng = random.Random(world.seed)
    c, tr, pd = world.city, world.traffic, world.pedestrians
    K = int(c["streets_each_side"])
    S, W, RW = float(c["block_size"]), float(c["street_width"]), float(c["road_width"])
    P = S + W
    SW = (W - RW) / 2
    lines = [k * P for k in range(-K, K + 1)]
    extent = (K + 1) * P - W / 2
    wall = extent + float(c["wall_margin"])

    lay = Layout(seed=world.seed, lines=lines, street_width=W, road_width=RW, extent=extent, wall=wall,
                 wall_height=float(c["wall_height"]), blocks=[], buildings=[], plazas=[], props=[],
                 walkers=[], lane_marks=[], wall_style_seed=rng.randrange(1 << 30),
                 spawn=world.spawn, goal=world.goal, route=[])

    # blocks: cells between street lines, plus an outer ring of blocks
    for i in range(-K - 1, K + 1):
        for j in range(-K - 1, K + 1):
            lay.blocks.append(Rect(i * P + W / 2, j * P + W / 2, (i + 1) * P - W / 2, (j + 1) * P - W / 2))

    # buildings
    poster_ids = list(range(N_POSTERS))
    rng.shuffle(poster_ids)
    poster_next = 0
    for b in lay.blocks:
        nx = rng.choice([1, 2, 2, 3])
        ny = rng.choice([1, 2, 2])
        xs = _split(rng, b.x0, b.x1, nx, 8.0)
        ys = _split(rng, b.y0, b.y1, ny, 8.0)
        for ix in range(len(xs) - 1):
            for iy in range(len(ys) - 1):
                lot = Rect(xs[ix], ys[iy], xs[ix + 1], ys[iy + 1])
                if rng.random() < float(c["plaza_chance"]):
                    lay.plazas.append(lot)
                    continue
                gap = lambda: rng.choice([0.1, 0.1, 0.1, 1.5, 3.0]) / 2  # noqa: E731
                setback = lambda: rng.choice([0.0, 0.0, 0.3, 0.8])       # noqa: E731
                r = Rect(lot.x0 + (setback() if abs(lot.x0 - b.x0) < 1e-6 else gap()),
                         lot.y0 + (setback() if abs(lot.y0 - b.y0) < 1e-6 else gap()),
                         lot.x1 - (setback() if abs(lot.x1 - b.x1) < 1e-6 else gap()),
                         lot.y1 - (setback() if abs(lot.y1 - b.y1) < 1e-6 else gap()))
                floors = rng.randint(int(c["min_floors"]), int(c["max_floors"]))
                height = GROUND_FLOOR_HEIGHT + (floors - 1) * float(c["floor_height"])
                sides = [s for s, near in (("w", r.x0 - b.x0), ("e", b.x1 - r.x1),
                                           ("s", r.y0 - b.y0), ("n", b.y1 - r.y1)) if near < 1.5]
                bld = Building(rect=r, height=height, style=rng.randrange(N_FACADE_STYLES),
                               tint=tuple(rng.uniform(0.72, 1.08) for _ in range(3)),
                               shopfront=rng.randrange(N_SHOPFRONTS), street_sides=sides)
                for s in sides:
                    side_len = r.w if s in "ns" else r.h
                    for _ in range(rng.randint(1, 3)):
                        if side_len < 3.0:
                            break
                        pw, ph = rng.choice([(1.2, 1.7), (0.8, 1.2), (2.4, 1.2), (3.0, 2.0)])
                        if pw > side_len - 1.0:
                            continue
                        bld.posters.append(Poster(side=s, u=rng.uniform(pw / 2 + 0.5, side_len - pw / 2 - 0.5),
                                                  z=rng.uniform(1.6, 2.6) if ph < 1.8 else 2.3,
                                                  w=pw, h=ph, poster_id=poster_ids[poster_next % N_POSTERS]))
                        poster_next += 1
                lay.buildings.append(bld)

    # road paint: dashed centre lines, edge lines, zebra crossings
    bps = [-extent - 0.0]
    for l in lines:
        bps += [l - W / 2, l + W / 2]
    bps.append(extent + 0.0)
    segments = [(bps[i], bps[i + 1]) for i in range(0, len(bps), 2)]
    for l in lines:
        for a, b in segments:
            x = a + 4.0
            while x + 3.0 < b - 4.0:
                lay.lane_marks.append(Rect(x, l - 0.06, x + 3.0, l + 0.06))       # E-W street
                lay.lane_marks.append(Rect(l - 0.06, x, l + 0.06, x + 3.0))       # N-S street
                x += 6.0
            for s in (-1, 1):
                e = l + s * (RW / 2 - 0.15)
                lay.lane_marks.append(Rect(a + 3.5, e - 0.05, b - 3.5, e + 0.05))
                lay.lane_marks.append(Rect(e - 0.05, a + 3.5, e + 0.05, b - 3.5))
        for cross in lines:  # zebras on all four approaches of each crossing
            for s in (-1, 1):
                x0 = cross + s * (W / 2 + 0.5)
                x1 = cross + s * (W / 2 + 3.5)
                x0, x1 = min(x0, x1), max(x0, x1)
                yy = l - RW / 2 + 0.25
                while yy + 0.5 <= l + RW / 2:
                    lay.lane_marks.append(Rect(x0, yy, x1, yy + 0.5))
                    lay.lane_marks.append(Rect(yy, x0, yy + 0.5, x1))
                    yy += 1.0

    occupied: list = []
    sx, sy = world.spawn[0], world.spawn[1]
    gx, gy = world.goal[0], world.goal[1]
    keep_clear = [Rect(sx - 4.0, sy - 2.5, sx + 4.0, sy + 2.5), Rect(gx - 3.0, gy - 3.0, gx + 3.0, gy + 3.0)]

    def place(p: Prop, pad: float = 0.15) -> bool:
        fp = p.footprint(pad)
        if any(fp.overlaps(o) for o in occupied) or any(fp.overlaps(k) for k in keep_clear):
            return False
        if any(fp.overlaps(bl.rect) for bl in lay.buildings):
            return False
        occupied.append(p.footprint())
        lay.props.append(p)
        return True

    car_colors = [(0.75, 0.05, 0.05), (0.05, 0.15, 0.55), (0.85, 0.85, 0.85), (0.08, 0.08, 0.08),
                  (0.45, 0.45, 0.48), (0.9, 0.65, 0.1), (0.1, 0.4, 0.2), (0.55, 0.6, 0.7)]

    # parked cars along every kerb
    for l in lines:
        for a, b in segments:
            for s in (-1, 1):
                lat = l + s * (RW / 2 - 0.1 - 0.9)
                x = a + 5.0
                while x + 4.3 < b - 5.0:
                    if rng.random() < float(tr["parked_car_chance"]):
                        place(Prop("car", x + 2.15, lat, 0.0, rng.choice(car_colors), rng.randrange(3)))
                    if rng.random() < float(tr["parked_car_chance"]):
                        place(Prop("car", lat, x + 2.15, math.pi / 2, rng.choice(car_colors), rng.randrange(3)))
                    x += 6.0

    # sidewalk strips (along each block side) and their furniture
    strips = []  # (Rect, axis along which it runs, kerb side coordinate, building side coordinate)
    for b in lay.blocks:
        strips.append((Rect(b.x0, b.y1, b.x1, b.y1 + SW), "x", b.y1 + SW, b.y1))
        strips.append((Rect(b.x0, b.y0 - SW, b.x1, b.y0), "x", b.y0 - SW, b.y0))
        strips.append((Rect(b.x1, b.y0, b.x1 + SW, b.y1), "y", b.x1 + SW, b.x1))
        strips.append((Rect(b.x0 - SW, b.y0, b.x0, b.y1), "y", b.x0 - SW, b.x0))

    def strip_point(st, u: float, from_kerb: float) -> tuple:
        r, axis, kerb, bside = st
        lat = kerb + (from_kerb if bside > kerb else -from_kerb)
        return (r.x0 + u, lat) if axis == "x" else (lat, r.y0 + u)

    for st in strips:
        r, axis = st[0], st[1]
        length = r.w if axis == "x" else r.h
        yaw = 0.0 if axis == "x" else math.pi / 2
        u = rng.uniform(2.0, 6.0)
        while u < length - 1.0:  # lamps near the kerb
            x, y = strip_point(st, u, 0.4)
            place(Prop("lamp", x, y, yaw, (0.2, 0.22, 0.25)), pad=0.05)
            u += rng.uniform(13.0, 18.0)
        if length > 20 and rng.random() < 0.15:
            x, y = strip_point(st, rng.uniform(5.0, length - 5.0), SW - 0.75)
            place(Prop("shelter", x, y, yaw, (0.3, 0.3, 0.32), rng.randrange(N_POSTERS)))
        for _ in range(int(length / 7)):
            kind = rng.choice(["bin", "bench", "bollard", "bollard", "planter", "hydrant", "bin"])
            near_kerb = rng.random() < 0.6
            x, y = strip_point(st, rng.uniform(1.0, length - 1.0),
                               0.7 if near_kerb else SW - 0.55)
            place(Prop(kind, x, y, yaw, (0.25, 0.27, 0.3), rng.randrange(4)), pad=0.1)

    for pz in lay.plazas:  # trees and benches in plazas
        for _ in range(int(pz.w * pz.h / 40)):
            kind = rng.choice(["planter", "planter", "bench", "bin"])
            place(Prop(kind, rng.uniform(pz.x0 + 1, pz.x1 - 1), rng.uniform(pz.y0 + 1, pz.y1 - 1),
                       rng.choice([0.0, math.pi / 2]), (0.25, 0.27, 0.3), rng.randrange(4)))

    # the default route: along the spawn's street to the goal's street, then to the goal
    def on_street(v: float) -> float | None:
        return next((l for l in lines if abs(v - l) <= W / 2), None)

    ew = on_street(sy)
    ns = on_street(gx)
    if ew is not None and ns is not None:
        lay.route = [(sx, sy), (ns, ew), (gx, gy)]
    else:
        lay.route = [(sx, sy), (gx, gy)]

    obstacle_colors = {"cone": (0.95, 0.35, 0.05), "barrier": (0.85, 0.1, 0.1),
                       "bin": (0.15, 0.35, 0.2), "boxes": (0.55, 0.4, 0.25)}

    def drop_obstacle(px: float, py: float, axis: str, line: float) -> bool:
        kind = rng.choice(["cone", "cone", "barrier", "barrier", "bin", "boxes"])
        yaw = (math.pi / 2 if axis == "x" else 0.0) if kind == "barrier" else rng.choice([0.0, math.pi / 2])
        group = [Prop(kind, px, py, yaw, obstacle_colors[kind], rng.randrange(4))]
        if kind == "cone":  # cones come in short lines across the lane
            for k in (1, 2):
                dx, dy = (0.0, 0.9 * k) if axis == "x" else (0.9 * k, 0.0)
                group.append(Prop("cone", px + dx, py + dy, 0.0, obstacle_colors["cone"]))
        rects = [g.footprint(0.15) for g in group]
        if any(r.overlaps(o) for r in rects for o in occupied + keep_clear):
            return False
        if _street_cross_section(lay, axis, line, px if axis == "x" else py,
                                 occupied + [g.footprint() for g in group]) < 1.6:
            return False  # always leave the robot a way through
        for g in group:
            occupied.append(g.footprint())
            lay.props.append(g)
        return True

    # obstacles in the road along the route
    seg_list = list(zip(lay.route[:-1], lay.route[1:]))
    seg_len = [math.dist(a, b) for a, b in seg_list]
    placed, tries = 0, 0
    while placed < int(tr["route_obstacles"]) and tries < 2000:
        tries += 1
        d = rng.uniform(7.0, sum(seg_len) - 4.0)
        for (a, b), L in zip(seg_list, seg_len):
            if d <= L:
                break
            d -= L
        f = min(1.0, d / L)
        px, py = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
        axis = "x" if abs(b[0] - a[0]) > abs(b[1] - a[1]) else "y"
        line = on_street(py if axis == "x" else px)
        if line is None:
            continue
        lat = rng.uniform(-RW / 2 + 0.6, RW / 2 - 0.6)
        if axis == "x":
            py = line + lat
        else:
            px = line + lat
        placed += drop_obstacle(px, py, axis, line)

    # obstacles scattered over the other roads
    placed, tries = 0, 0
    while placed < int(tr["scatter_obstacles"]) and tries < 4000:
        tries += 1
        line = rng.choice(lines)
        along = rng.uniform(-extent, extent)
        lat = rng.uniform(-RW / 2 + 0.6, RW / 2 - 0.6)
        axis = rng.choice("xy")
        px, py = (along, line + lat) if axis == "x" else (line + lat, along)
        placed += drop_obstacle(px, py, axis, line)

    # pedestrians: some on the sidewalks next to the route, the rest anywhere; some crossing the route
    clothes = [(0.6, 0.1, 0.1), (0.1, 0.2, 0.6), (0.15, 0.15, 0.15), (0.8, 0.7, 0.2), (0.3, 0.5, 0.3),
               (0.9, 0.9, 0.9), (0.5, 0.25, 0.5), (0.85, 0.45, 0.2)]

    def near_route(st) -> bool:
        r = st[0].expand(3.0)
        for (a, b) in seg_list:
            for f in (0.0, 0.25, 0.5, 0.75, 1.0):
                if r.contains(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f):
                    return True
        return False

    route_strips = [st for st in strips if near_route(st)]
    n_cross = min(int(pd["crossing"]), int(pd["count"]))
    n_walk = int(pd["count"]) - n_cross
    for i in range(n_walk):
        pool = route_strips if (i < n_walk // 2 and route_strips) else strips
        st = rng.choice(pool)
        length = st[0].w if st[1] == "x" else st[0].h
        span = rng.uniform(10.0, min(25.0, length - 2.0))
        u0 = rng.uniform(1.0, length - 1.0 - span)
        p0 = strip_point(st, u0, SW / 2)
        p1 = strip_point(st, u0 + span, SW / 2)
        lay.walkers.append(Walker(p0, p1, rng.uniform(0.8, 1.4), rng.random(), rng.choice(clothes)))
    for _ in range(n_cross):
        for _try in range(50):
            d = rng.uniform(9.0, sum(seg_len) - 5.0)
            for (a, b), L in zip(seg_list, seg_len):
                if d <= L:
                    break
                d -= L
            f = min(1.0, d / L)
            px, py = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
            axis = "x" if abs(b[0] - a[0]) > abs(b[1] - a[1]) else "y"
            line = on_street(py if axis == "x" else px)
            if line is None:
                continue
            half = W / 2 - SW / 2
            p0, p1 = ((px, line - half), (px, line + half)) if axis == "x" else ((line - half, py), (line + half, py))
            if any(Rect(min(p0[0], p1[0]) - 0.4, min(p0[1], p1[1]) - 0.4,
                        max(p0[0], p1[0]) + 0.4, max(p0[1], p1[1]) + 0.4).overlaps(o) for o in occupied):
                continue
            lay.walkers.append(Walker(p0, p1, rng.uniform(0.9, 1.2), rng.random(), rng.choice(clothes)))
            break
    return lay


# ------------------------------------------------------------------------------------------ outputs
def occupancy(lay: Layout, resolution: float = 0.1):
    """Prior map: buildings and the perimeter wall as occupied. Returns (grid, x_min, y_min) where
    grid is a numpy bool array, row 0 = north edge, True = occupied."""
    import numpy as np

    margin = 1.0
    lo = -lay.wall - margin
    n = int(math.ceil((2 * (lay.wall + margin)) / resolution))
    grid = np.zeros((n, n), dtype=bool)

    def fill(r: Rect):
        i0 = max(0, int((r.x0 - lo) / resolution))
        i1 = min(n, int(math.ceil((r.x1 - lo) / resolution)))
        j0 = max(0, int((r.y0 - lo) / resolution))
        j1 = min(n, int(math.ceil((r.y1 - lo) / resolution)))
        grid[n - j1:n - j0, i0:i1] = True

    for b in lay.buildings:
        fill(b.rect)
    for r in wall_rects(lay, 0.3):
        fill(r)
    return grid, lo, lo


def wall_rects(lay: Layout, thickness: float = 0.3) -> list:
    w, t = lay.wall, thickness / 2
    return [Rect(-w - t, w - t, w + t, w + t), Rect(-w - t, -w - t, w + t, -w + t),
            Rect(-w - t, -w - t, -w + t, w + t), Rect(w - t, -w - t, w + t, w + t)]


def export_map(lay: Layout, yaml_path: str, resolution: float = 0.1) -> str:
    """Write a Nav2 map (PNG + YAML) in the VSLAM map frame (origin = spawn, spawn yaw is 0)."""
    import os
    import numpy as np
    from PIL import Image

    grid, x0, y0 = occupancy(lay, resolution)
    img = Image.fromarray(np.where(grid, 0, 254).astype(np.uint8), mode="L")
    png = os.path.splitext(yaml_path)[0] + ".png"
    os.makedirs(os.path.dirname(yaml_path), exist_ok=True)
    img.save(png, optimize=True)
    ox, oy = x0 - lay.spawn[0], y0 - lay.spawn[1]
    with open(yaml_path, "w") as f:
        f.write(f"# Prior map for seed {lay.seed}: building footprints + perimeter wall, generated by\n"
                f"# simulation/isaac/ugv_isaac/layout.py. Frame = VSLAM map = robot start pose\n"
                f"# (world spawn {lay.spawn[0]:g}, {lay.spawn[1]:g}).\n"
                f"image: {os.path.basename(png)}\nmode: trinary\nresolution: {resolution}\n"
                f"origin: [{ox:.3f}, {oy:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return yaml_path


def draw_preview(lay: Layout, path: str, ppm: float = 5.0) -> str:
    """Top-down PNG: roads, sidewalks, buildings, props, pedestrian paths, route, start and goal."""
    from PIL import Image, ImageDraw

    span = 2 * (lay.wall + 2)
    n = int(span * ppm)
    img = Image.new("RGB", (n, n), (70, 72, 76))
    d = ImageDraw.Draw(img)

    def P(x, y):
        return ((x + span / 2) * ppm, (span / 2 - y) * ppm)

    def R(r: Rect, fill, outline=None):
        (a, b), (c, e) = P(r.x0, r.y1), P(r.x1, r.y0)
        d.rectangle([a, b, c, e], fill=fill, outline=outline)

    sw = lay.sidewalk_width
    for b in lay.blocks:
        R(b.expand(sw), (150, 148, 140))
    for m in lay.lane_marks:
        R(m, (230, 230, 230))
    for r in wall_rects(lay, 0.6):
        R(r, (120, 110, 100))
    for b in lay.buildings:
        R(b.rect, (95, 100, 120), (40, 40, 50))
    for pz in lay.plazas:
        R(pz, (130, 160, 120))
    for p in lay.props:
        col = (255, 60, 20) if p.kind in ("cone", "barrier", "boxes") else tuple(int(255 * v) for v in p.color)
        R(p.footprint(), col)
    for wk in lay.walkers:
        d.line([P(*wk.p0), P(*wk.p1)], fill=(60, 220, 90), width=2)
        x, y = P(*wk.p0)
        d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(60, 220, 90))
    if len(lay.route) > 1:
        d.line([P(*p) for p in lay.route], fill=(255, 220, 0), width=2)
    for (x, y), col in ((lay.spawn[:2], (0, 200, 255)), (lay.goal[:2], (255, 0, 200))):
        cx, cy = P(x, y)
        d.ellipse([cx - 7, cy - 7, cx + 7, cy + 7], outline=col, width=3)
    d.text((8, 8), f"seed {lay.seed}  start (cyan)  goal (magenta)  route (yellow)  walkers (green)  "
                   f"obstacles (orange/red)  {len(lay.buildings)} buildings  {len(lay.props)} props",
           fill=(255, 255, 255))
    img.save(path)
    return path
