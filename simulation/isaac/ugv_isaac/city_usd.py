"""Turn a Layout into USD prims: textured meshes, materials, colliders, lights.

Plain pxr only (works in Isaac Sim and with `pip install usd-core`). Visual meshes carry metre-scaled
`st` UVs and UsdPreviewSurface materials; static colliders use UsdPhysics. One invisible box under
z = 0 is the ground collider, so wheels never catch on the seams between road and sidewalk meshes.
"""
from __future__ import annotations

import math

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from .layout import GROUND_FLOOR_HEIGHT, Layout, Rect, wall_rects
from .textures import FACADE_STYLES, FLOOR_M, TEX_SIZE_M

Z_PAVING = 0.003
Z_MARKS = 0.006


# ------------------------------------------------------------------------------------- materials
class Materials:
    def __init__(self, stage, textures: dict, root: str = "/World/Looks"):
        self.stage, self.tex, self.root = stage, textures, root
        self._cache = {}
        UsdGeom.Scope.Define(stage, root)

    def _surface(self, name: str, roughness: float, metallic: float, opacity: float):
        path = f"{self.root}/{name}"
        mat = UsdShade.Material.Define(self.stage, path)
        sh = UsdShade.Shader.Define(self.stage, f"{path}/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        if opacity < 1.0:
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return mat, sh

    def color(self, name: str, rgb, roughness=0.6, metallic=0.0, opacity=1.0):
        key = ("c", name)
        if key not in self._cache:
            mat, sh = self._surface(name, roughness, metallic, opacity)
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            self._cache[key] = mat
        return self._cache[key]

    def textured(self, name: str, tex: str, tint=(1.0, 1.0, 1.0), roughness=0.85):
        key = ("t", name)
        if key not in self._cache:
            mat, sh = self._surface(name, roughness, 0.0, 1.0)
            path = mat.GetPath().pathString
            st = UsdShade.Shader.Define(self.stage, f"{path}/StReader")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
            st_out = st.CreateOutput("result", Sdf.ValueTypeNames.Float2)
            tx = UsdShade.Shader.Define(self.stage, f"{path}/Diffuse")
            tx.CreateIdAttr("UsdUVTexture")
            tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(self.tex[tex])
            tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
            tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(tint[0], tint[1], tint[2], 1.0))
            rgb = tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
            self._cache[key] = mat
        return self._cache[key]

    def physics(self, name: str, static: float, dynamic: float):
        key = ("p", name)
        if key not in self._cache:
            mat = UsdShade.Material.Define(self.stage, f"{self.root}/{name}")
            api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
            api.CreateStaticFrictionAttr(static)
            api.CreateDynamicFrictionAttr(dynamic)
            api.CreateRestitutionAttr(0.0)
            self._cache[key] = mat
        return self._cache[key]


def bind(prim, mat, purpose: str | None = None):
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    if purpose:
        api.Bind(mat, UsdShade.Tokens.weakerThanDescendants, purpose)
    else:
        api.Bind(mat)


# ------------------------------------------------------------------------------------- geometry
def _side(r: Rect, s: str):
    """(left end seen from outside, rightwards unit vector, length) of a rect side n/s/e/w."""
    return {"n": ((r.x1, r.y1), (-1.0, 0.0), r.w), "s": ((r.x0, r.y0), (1.0, 0.0), r.w),
            "e": ((r.x1, r.y0), (0.0, 1.0), r.h), "w": ((r.x0, r.y1), (0.0, -1.0), r.h)}[s]


class QuadBatch:
    """Collects quads (4 points CCW seen from the front + 4 uvs) and writes them as one mesh."""

    def __init__(self):
        self.pts, self.uvs, self.nrm = [], [], []

    def add(self, pts, uvs):
        a, b, c = (Gf.Vec3f(*p) for p in pts[:3])
        n = Gf.GetNormalized(Gf.Cross(b - a, c - a))
        self.pts += [Gf.Vec3f(*p) for p in pts]
        self.uvs += [Gf.Vec2f(*u) for u in uvs]
        self.nrm += [n] * 4

    def side(self, r: Rect, s: str, z0: float, z1: float, tile, off: float = 0.0, u_start: float = 0.0,
             v0: float = 0.0, u0: float | None = None, u1: float | None = None):
        """Vertical quad on side s of r (pushed out by off), from u0..u1 metres along it."""
        (ax, ay), (rx, ry), L = _side(r, s)
        nx, ny = ry, -rx  # outward normal = right x up
        ax, ay = ax + nx * off, ay + ny * off
        u0 = 0.0 if u0 is None else u0
        u1 = L if u1 is None else u1
        p = [(ax + rx * u0, ay + ry * u0, z0), (ax + rx * u1, ay + ry * u1, z0),
             (ax + rx * u1, ay + ry * u1, z1), (ax + rx * u0, ay + ry * u0, z1)]
        tw, th = tile
        uv = [((u0 - u_start) / tw, (z0 - v0) / th), ((u1 - u_start) / tw, (z0 - v0) / th),
              ((u1 - u_start) / tw, (z1 - v0) / th), ((u0 - u_start) / tw, (z1 - v0) / th)]
        self.add(p, uv)

    def top(self, r: Rect, z: float, tile=(1.0, 1.0), stretch: bool = False):
        p = [(r.x0, r.y0, z), (r.x1, r.y0, z), (r.x1, r.y1, z), (r.x0, r.y1, z)]
        if stretch:
            uv = [(0, 0), (1, 0), (1, 1), (0, 1)]
        else:
            tw, th = tile
            uv = [(r.x0 / tw, r.y0 / th), (r.x1 / tw, r.y0 / th), (r.x1 / tw, r.y1 / th), (r.x0 / tw, r.y1 / th)]
        self.add(p, uv)

    def box(self, r: Rect, z0: float, z1: float, tile, top=True):
        for s in "nsew":
            self.side(r, s, z0, z1, tile)
        if top:
            self.top(r, z1, tile)

    def write(self, stage, path: str, mat=None, collider: str | None = None):
        if not self.pts:
            return None
        m = UsdGeom.Mesh.Define(stage, path)
        n = len(self.pts) // 4
        m.CreatePointsAttr(Vt.Vec3fArray(self.pts))
        m.CreateFaceVertexCountsAttr(Vt.IntArray([4] * n))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray(list(range(4 * n))))
        m.CreateNormalsAttr(Vt.Vec3fArray(self.nrm))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                  UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec2fArray(self.uvs))
        xs = [p[0] for p in self.pts]
        ys = [p[1] for p in self.pts]
        zs = [p[2] for p in self.pts]
        m.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(min(xs), min(ys), min(zs)), Gf.Vec3f(max(xs), max(ys), max(zs))]))
        if mat is not None:
            bind(m.GetPrim(), mat)
        if collider:
            UsdPhysics.CollisionAPI.Apply(m.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(collider)
        return m


def _pm(s: float) -> str:
    return "p" if s > 0 else "n"


def _xform(stage, path: str, x=0.0, y=0.0, z=0.0, yaw=0.0):
    xf = UsdGeom.Xform.Define(stage, path)
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    if yaw:
        xf.AddRotateZOp().Set(math.degrees(yaw))
    return xf


def _shape(stage, path: str, kind: str, mat, pos, size=None, radius=None, height=None, axis="Z",
           collide=True, visible=True):
    """Implicit shape (cube scaled to size, or cylinder/cone/sphere/capsule) with optional collider."""
    if kind == "cube":
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        g.AddTranslateOp().Set(Gf.Vec3d(*pos))
        g.AddScaleOp().Set(Gf.Vec3f(*size))
    else:
        cls = {"cylinder": UsdGeom.Cylinder, "cone": UsdGeom.Cone, "sphere": UsdGeom.Sphere,
               "capsule": UsdGeom.Capsule}[kind]
        g = cls.Define(stage, path)
        g.CreateRadiusAttr(radius)
        if kind != "sphere":
            g.CreateHeightAttr(height)
            g.CreateAxisAttr(axis)
        g.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if mat is not None:
        bind(g.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    if not visible:
        g.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    return g


# ------------------------------------------------------------------------------------- city
def build_city(stage, lay: Layout, textures: dict, lighting: dict, root: str = "/World/City"):
    UsdGeom.Xform.Define(stage, root)
    M = Materials(stage, textures)
    ground_phys = M.physics("GroundPhysics", 1.0, 0.8)
    half = lay.wall + 6.0

    # ground: one visual asphalt quad + one invisible collider box (top at z = 0)
    q = QuadBatch()
    q.top(Rect(-half, -half, half, half), 0.0, TEX_SIZE_M["asphalt"])
    q.write(stage, f"{root}/Road", M.textured("Asphalt", "asphalt"))
    col = _shape(stage, f"{root}/GroundCollider", "cube", None, (0, 0, -0.5), size=(2 * half, 2 * half, 1.0),
                 visible=False)
    bind(col.GetPrim(), ground_phys, "physics")

    # sidewalks / plazas (flush paving) and road paint
    q = QuadBatch()
    for b in lay.blocks:
        q.top(b.expand(lay.sidewalk_width), Z_PAVING, TEX_SIZE_M["paving"])
    q.write(stage, f"{root}/Paving", M.textured("Paving", "paving"))
    q = QuadBatch()
    for r in lay.lane_marks:
        q.top(r, Z_MARKS, stretch=True)
    q.write(stage, f"{root}/RoadMarks", M.color("RoadPaint", (0.85, 0.85, 0.82), roughness=0.7))

    # perimeter wall
    for k, r in enumerate(wall_rects(lay, 0.3)):
        q = QuadBatch()
        q.box(r, 0.0, lay.wall_height, TEX_SIZE_M["wall"])
        q.write(stage, f"{root}/Wall_{k}", M.textured(f"Wall_{k}", f"wall_{(lay.wall_style_seed + k) % 4}"),
                collider="convexHull")

    # buildings: facade (collider), roof, shopfronts and posters on street sides
    UsdGeom.Xform.Define(stage, f"{root}/Buildings")
    facade_tile = TEX_SIZE_M["facade"]
    for i, b in enumerate(lay.buildings):
        bp = f"{root}/Buildings/B{i:03d}"
        UsdGeom.Xform.Define(stage, bp)
        cols = FACADE_STYLES[b.style][2]
        pitch = facade_tile[0] / cols
        q = QuadBatch()
        for s in "nsew":
            L = _side(b.rect, s)[2]
            q.side(b.rect, s, 0.0, b.height, facade_tile, u_start=(L % pitch) / 2,
                   v0=GROUND_FLOOR_HEIGHT - FLOOR_M)
        q.write(stage, f"{bp}/Facade", M.textured(f"Facade_{i:03d}", f"facade_{b.style}", b.tint),
                collider="convexHull")
        q = QuadBatch()
        q.top(b.rect, b.height, TEX_SIZE_M["roof"])
        q.write(stage, f"{bp}/Roof", M.textured("Roof", "roof"))
        if b.street_sides:
            q = QuadBatch()
            for s in b.street_sides:
                q.side(b.rect, s, 0.0, GROUND_FLOOR_HEIGHT, TEX_SIZE_M["shopfront"], off=0.02)
            q.write(stage, f"{bp}/Shopfront", M.textured(f"Shopfront_{b.shopfront}", f"shopfront_{b.shopfront}"))
        for k, p in enumerate(b.posters):
            q = QuadBatch()
            q.side(b.rect, p.side, p.z - p.h / 2, p.z + p.h / 2, (p.w, p.h), off=0.04,
                   u_start=p.u - p.w / 2, v0=p.z - p.h / 2, u0=p.u - p.w / 2, u1=p.u + p.w / 2)
            q.write(stage, f"{bp}/Poster_{k}", M.textured(f"Poster_{p.poster_id}", f"poster_{p.poster_id}", roughness=0.4))

    build_props(stage, lay, M, f"{root}/Props")
    build_lights(stage, lighting)
    return M


def build_props(stage, lay: Layout, M: Materials, root: str):
    UsdGeom.Xform.Define(stage, root)
    metal = M.color("Metal", (0.22, 0.23, 0.25), roughness=0.4, metallic=0.6)
    black = M.color("Rubber", (0.03, 0.03, 0.03), roughness=0.9)
    glass = M.color("CarGlass", (0.05, 0.07, 0.1), roughness=0.05)
    white = M.color("WhitePaint", (0.9, 0.9, 0.9), roughness=0.5)
    green = M.color("Leaves", (0.16, 0.35, 0.12), roughness=0.9)
    bark = M.color("Bark", (0.3, 0.22, 0.15), roughness=0.9)
    pot = M.color("Concrete", (0.55, 0.54, 0.5), roughness=0.9)
    wood = M.color("Wood", (0.45, 0.3, 0.18), roughness=0.8)
    shelter_glass = M.color("ShelterGlass", (0.7, 0.8, 0.85), roughness=0.05, opacity=0.35)
    lamp_light = M.color("LampHead", (0.95, 0.92, 0.8), roughness=0.3)

    for i, p in enumerate(lay.props):
        pp = f"{root}/{p.kind}_{i:04d}"
        _xform(stage, pp, p.x, p.y, 0.0, p.yaw)
        c = M.color("Paint_%02x%02x%02x" % tuple(int(v * 255) for v in p.color), p.color, roughness=0.45)
        if p.kind == "car":
            L, W, H = p.size
            _shape(stage, f"{pp}/Body", "cube", c, (0, 0, 0.5), size=(L, W, 0.6), collide=False)
            cab = 2.3 if p.variant != 2 else 3.0
            _shape(stage, f"{pp}/Cabin", "cube", glass, (-0.2, 0, 1.1), size=(cab, W - 0.12, 0.62))
            _shape(stage, f"{pp}/CabinRoof", "cube", c, (-0.2, 0, 1.43), size=(cab - 0.2, W - 0.2, 0.05),
                   collide=False)
            for sx in (1, -1):
                for sy in (1, -1):
                    _shape(stage, f"{pp}/Wheel_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}", "cylinder",
                           black, (sx * (L / 2 - 0.75), sy * (W / 2 - 0.12), 0.32), radius=0.32, height=0.22,
                           axis="Y", collide=False)
                _shape(stage, f"{pp}/Light_{'f' if sx > 0 else 'r'}", "cube",
                       white if sx > 0 else M.color("TailLight", (0.7, 0.05, 0.05)),
                       (sx * L / 2, 0, 0.6), size=(0.04, W - 0.4, 0.12), collide=False)
            _shape(stage, f"{pp}/Collider", "cube", None, (0, 0, 0.42), size=(L, W, 0.84), visible=False)
        elif p.kind == "cone":
            _shape(stage, f"{pp}/Base", "cube", black, (0, 0, 0.015), size=(0.36, 0.36, 0.03))
            _shape(stage, f"{pp}/Cone", "cone", c, (0, 0, 0.27), radius=0.16, height=0.48)
            _shape(stage, f"{pp}/Band", "cylinder", white, (0, 0, 0.3), radius=0.105, height=0.07, collide=False)
        elif p.kind == "barrier":
            q = QuadBatch()
            q.box(Rect(-0.9, -0.06, 0.9, 0.06), 0.45, 0.95, TEX_SIZE_M["barrier"])
            q.write(stage, f"{pp}/Panel", M.textured("Barrier", "barrier", roughness=0.5), collider="convexHull")
            for sx in (1, -1):
                _shape(stage, f"{pp}/Leg_{_pm(sx)}", "cube", metal, (sx * 0.8, 0, 0.23), size=(0.05, 0.05, 0.46))
                _shape(stage, f"{pp}/Foot_{_pm(sx)}", "cube", black, (sx * 0.8, 0, 0.03), size=(0.12, 0.4, 0.06))
        elif p.kind == "bin":
            _shape(stage, f"{pp}/Body", "cylinder", c, (0, 0, 0.45), radius=0.28, height=0.9)
            _shape(stage, f"{pp}/Lid", "cylinder", metal, (0, 0, 0.93), radius=0.3, height=0.06)
        elif p.kind == "bench":
            _shape(stage, f"{pp}/Seat", "cube", wood, (0, 0, 0.45), size=(1.8, 0.45, 0.06))
            _shape(stage, f"{pp}/Back", "cube", wood, (0, -0.22, 0.7), size=(1.8, 0.05, 0.35))
            for sx in (1, -1):
                _shape(stage, f"{pp}/Leg_{_pm(sx)}", "cube", metal, (sx * 0.75, 0, 0.21), size=(0.06, 0.5, 0.42))
        elif p.kind == "lamp":
            _shape(stage, f"{pp}/Pole", "cylinder", metal, (0, 0, 3.0), radius=0.07, height=6.0)
            _shape(stage, f"{pp}/Arm", "cube", metal, (0, 0.6, 5.9), size=(0.08, 1.2, 0.08), collide=False)
            _shape(stage, f"{pp}/Head", "cube", lamp_light, (0, 1.15, 5.82), size=(0.3, 0.5, 0.12), collide=False)
        elif p.kind == "bollard":
            _shape(stage, f"{pp}/Post", "cylinder", metal, (0, 0, 0.42), radius=0.09, height=0.84)
            _shape(stage, f"{pp}/Top", "sphere", metal, (0, 0, 0.84), radius=0.09, collide=False)
            _shape(stage, f"{pp}/Band", "cylinder", white, (0, 0, 0.7), radius=0.095, height=0.06, collide=False)
        elif p.kind == "planter":
            _shape(stage, f"{pp}/Pot", "cylinder", pot, (0, 0, 0.3), radius=0.45, height=0.6)
            _shape(stage, f"{pp}/Trunk", "cylinder", bark, (0, 0, 1.4), radius=0.07, height=1.8)
            _shape(stage, f"{pp}/Canopy", "sphere", green, (0, 0, 2.6), radius=0.9 + 0.1 * p.variant, collide=False)
        elif p.kind == "hydrant":
            red = M.color("HydrantRed", (0.75, 0.08, 0.05), roughness=0.4)
            _shape(stage, f"{pp}/Body", "cylinder", red, (0, 0, 0.3), radius=0.12, height=0.6)
            _shape(stage, f"{pp}/Cap", "sphere", red, (0, 0, 0.62), radius=0.11, collide=False)
            _shape(stage, f"{pp}/Nozzle", "cylinder", red, (0, 0, 0.42), radius=0.05, height=0.36, axis="X",
                   collide=False)
        elif p.kind == "shelter":
            _shape(stage, f"{pp}/Roof", "cube", metal, (0, 0, 2.55), size=(3.6, 1.4, 0.08))
            _shape(stage, f"{pp}/Back", "cube", shelter_glass, (0, -0.65, 1.3), size=(3.5, 0.03, 2.4))
            for sx in (1, -1):
                _shape(stage, f"{pp}/Side_{_pm(sx)}", "cube", shelter_glass, (sx * 1.75, -0.2, 1.3), size=(0.03, 0.9, 2.4))
                _shape(stage, f"{pp}/Post_{_pm(sx)}", "cube", metal, (sx * 1.78, 0.62, 1.27), size=(0.06, 0.06, 2.55))
            q = QuadBatch()
            q.side(Rect(1.0, -0.6, 2.7, -0.6), "s", 0.4, 2.3, (1.7, 1.9), u_start=0.0, v0=0.4)
            q.write(stage, f"{pp}/Ad", M.textured(f"Poster_{p.variant}", f"poster_{p.variant}", roughness=0.3))
            _shape(stage, f"{pp}/Bench", "cube", wood, (-0.8, -0.4, 0.45), size=(1.6, 0.35, 0.05))
        elif p.kind == "boxes":
            cb = M.textured("Cardboard", "cardboard")
            for k, (bx, by, bz, s) in enumerate([(-0.3, 0.0, 0.0, 0.55), (0.3, 0.1, 0.0, 0.5),
                                                 (-0.1, 0.0, 0.55, 0.45)][: 2 + p.variant % 2]):
                q = QuadBatch()
                q.box(Rect(bx - s / 2, by - s / 2, bx + s / 2, by + s / 2), bz, bz + s, (s, s))
                q.write(stage, f"{pp}/Box_{k}", cb, collider="convexHull")


def build_walkers(stage, lay: Layout, collide: bool = True, root: str = "/World/Pedestrians") -> list:
    """Capsule pedestrians as kinematic bodies. Returns [(xform prim path, Walker)]; pedestrians.py
    moves them every frame."""
    UsdGeom.Xform.Define(stage, root)
    M = Materials(stage, {}, root="/World/Looks/Pedestrians")
    skin = M.color("Skin", (0.75, 0.55, 0.42), roughness=0.7)
    out = []
    for i, w in enumerate(lay.walkers):
        path = f"{root}/P{i:02d}"
        x, y, yaw = w.position(0.0)
        xf = UsdGeom.Xform.Define(stage, path)
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
        xf.AddRotateZOp().Set(math.degrees(yaw))
        c = M.color("Clothes_%02d" % i, w.color, roughness=0.8)
        body_h = w.height - 0.25
        _shape(stage, f"{path}/Body", "capsule", c, (0, 0, body_h / 2), radius=w.radius,
               height=body_h - 2 * w.radius, collide=collide)
        _shape(stage, f"{path}/Head", "sphere", skin, (0.03, 0, w.height - 0.12), radius=0.12, collide=False)
        _shape(stage, f"{path}/Bag", "cube", M.color("Bag", (0.15, 0.12, 0.1)), (-0.22, 0, 1.0),
               size=(0.15, 0.3, 0.4), collide=False)
        if collide:
            rb = UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
            rb.CreateKinematicEnabledAttr(True)
        out.append((path, w))
    return out


def build_lights(stage, lighting: dict, root: str = "/World/Lights"):
    UsdGeom.Xform.Define(stage, root)
    sun = UsdLux.DistantLight.Define(stage, f"{root}/Sun")
    sun.CreateIntensityAttr(float(lighting["sun_intensity"]))
    sun.CreateAngleAttr(0.53)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.9))
    e, a = math.radians(lighting["sun_elevation_deg"]), math.radians(lighting["sun_azimuth_deg"])
    d = Gf.Vec3d(-math.cos(e) * math.cos(a), -math.cos(e) * math.sin(a), -math.sin(e))  # light travel direction
    q = Gf.Rotation(Gf.Vec3d(0, 0, -1), d).GetQuat()
    sun.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q)
    sky = UsdLux.DomeLight.Define(stage, f"{root}/Sky")
    sky.CreateIntensityAttr(float(lighting["sky_intensity"]))
    sky.CreateColorAttr(Gf.Vec3f(0.62, 0.75, 1.0))


def set_stage_defaults(stage):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    if not stage.GetPrimAtPath("/World"):
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())


def add_physics_scene(stage, path: str = "/physicsScene"):
    """Only for stages built outside Isaac; in Isaac, SimulationManager creates the scene."""
    scene = UsdPhysics.Scene.Define(stage, path)
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    return scene
