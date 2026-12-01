"""Move the capsule pedestrians (built by city_usd.build_walkers) back and forth every frame.

They are kinematic rigid bodies, so PhysX takes their new poses from USD each step and the robot
bumps into them like into a person; with `collide: false` they are visual only (still seen by depth).
"""
from __future__ import annotations

import math

from pxr import Gf, Sdf, UsdGeom


class Pedestrians:
    def __init__(self, stage, walkers: list):
        self.items = []
        for path, walker in walkers:
            ops = UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()
            self.items.append((ops[0], ops[1], walker))  # translate, rotateZ

    def update(self, t: float):
        with Sdf.ChangeBlock():
            for translate, rotate, w in self.items:
                x, y, yaw = w.position(t)
                translate.Set(Gf.Vec3d(x, y, 0.0))
                rotate.Set(math.degrees(yaw))
