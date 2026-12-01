"""Build the UGV articulation from config/robot.yaml with plain pxr UsdPhysics.

    /World/ugv                     ArticulationRootAPI (floating base)
      chassis                      rigid body: box, OAK-D Lite body, left/right cameras, (IMU added in Isaac)
      wheel_fl, wheel_fr, ...      rigid bodies: cylinder colliders + wheel friction material
      joints/wheel_fl_joint, ...   revolute about +y, angular velocity drive

All four joints share the same unrotated frame, so a positive velocity drives every wheel forward
(the DifferentialController's [left, right] output can go straight to the front and rear pairs).
"""
from __future__ import annotations

import math

from pxr import Gf, Sdf, UsdGeom, UsdPhysics

from .city_usd import Materials, _shape, bind
from .params import WHEELS, Robot, wheel_joint, wheel_link

# USD camera looks down -Z with +Y up. This quaternion (w, x, y, z) turns it to look along robot +X
# with image-up = +Z and image-right = -Y.
CAM_LOOK_FORWARD = Gf.Quatd(0.5, 0.5, -0.5, -0.5)


def build_robot(stage, robot: Robot, spawn_xy=(0.0, 0.0), root: str = "/World/ugv") -> dict:
    M = Materials(stage, {}, root="/World/Looks/UGV")
    body_mat = M.color("ChassisWhite", (0.88, 0.88, 0.86), roughness=0.5)
    tyre_mat = M.color("Tyre", (0.04, 0.04, 0.04), roughness=0.9)
    hub_mat = M.color("Hub", (0.6, 0.6, 0.62), roughness=0.4, metallic=0.5)
    oak_mat = M.color("OakBody", (0.12, 0.12, 0.13), roughness=0.4, metallic=0.3)
    lens_mat = M.color("Lens", (0.02, 0.02, 0.03), roughness=0.05)
    wheel_phys = M.physics("WheelPhysics", robot.friction_static, robot.friction_dynamic)

    ugv = UsdGeom.Xform.Define(stage, root)
    ugv.AddTranslateOp().Set(Gf.Vec3d(spawn_xy[0], spawn_xy[1], 0.002))
    UsdPhysics.ArticulationRootAPI.Apply(ugv.GetPrim())
    _physx_articulation(ugv.GetPrim())

    # chassis: origin at the box centre
    cz = robot.chassis_center_z
    chassis_path = f"{root}/chassis"
    chassis = UsdGeom.Xform.Define(stage, chassis_path)
    chassis.AddTranslateOp().Set(Gf.Vec3d(0, 0, cz))
    UsdPhysics.RigidBodyAPI.Apply(chassis.GetPrim())
    UsdPhysics.MassAPI.Apply(chassis.GetPrim()).CreateMassAttr(robot.mass)
    _shape(stage, f"{chassis_path}/box", "cube", body_mat, (0, 0, 0),
           size=(robot.length, robot.width, robot.height))

    cam = robot.camera
    bx, by, bz = cam.body_center
    oak_path = f"{chassis_path}/oak"
    oak = UsdGeom.Xform.Define(stage, oak_path)
    oak.AddTranslateOp().Set(Gf.Vec3d(bx, by, bz - cz))
    oak.AddRotateYOp().Set(math.degrees(cam.pitch_down))
    _shape(stage, f"{oak_path}/body", "cube", oak_mat, (0, 0, 0), size=cam.body_size, collide=False)
    cams = {}
    for side in ("left", "right"):
        ox, oy, oz = cam.lens_offset(side)
        _shape(stage, f"{oak_path}/lens_{side}", "cylinder", lens_mat, (ox - 0.0035, oy, oz), radius=0.006,
               height=0.003, axis="X", collide=False)
        c = UsdGeom.Camera.Define(stage, f"{oak_path}/cam_{side}")
        c.AddTranslateOp().Set(Gf.Vec3d(ox, oy, oz))
        c.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(CAM_LOOK_FORWARD)
        c.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        c.CreateFocalLengthAttr(cam.focal_length)
        c.CreateHorizontalApertureAttr(cam.horizontal_aperture)
        c.CreateVerticalApertureAttr(cam.vertical_aperture)
        c.CreateHorizontalApertureOffsetAttr(0.0)
        c.CreateVerticalApertureOffsetAttr(0.0)
        c.CreateClippingRangeAttr(Gf.Vec2f(0.05, 300.0))  # USD default near clip is 1 m
        c.CreateFStopAttr(0.0)                              # no depth of field
        prim = c.GetPrim()
        prim.AddAppliedSchema("OmniSensorAPI")              # Isaac 6.x per-sensor render rate
        prim.CreateAttribute("omni:sensor:tickRate", Sdf.ValueTypeNames.Float).Set(float(cam.fps))
        cams[side] = c.GetPath().pathString

    # wheels: siblings of the chassis, joined by revolute joints
    UsdGeom.Scope.Define(stage, f"{root}/joints")
    r, w = robot.wheel_radius, robot.wheel_width
    wheel_inertia = (robot.wheel_mass * (3 * r * r + w * w) / 12, robot.wheel_mass * r * r / 2)
    for name in WHEELS:
        x, y, z = robot.wheel_position(name)
        wp = f"{root}/{wheel_link(name)}"
        wx = UsdGeom.Xform.Define(stage, wp)
        wx.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        UsdPhysics.RigidBodyAPI.Apply(wx.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(wx.GetPrim())
        mass.CreateMassAttr(robot.wheel_mass)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(wheel_inertia[0], wheel_inertia[1], wheel_inertia[0]))
        tyre = _shape(stage, f"{wp}/tyre", "cylinder", tyre_mat, (0, 0, 0), radius=r, height=w, axis="Y")
        bind(tyre.GetPrim(), wheel_phys, "physics")
        side = 1.0 if name[1] == "l" else -1.0
        _shape(stage, f"{wp}/hub", "cylinder", hub_mat, (0, side * (w / 2 + 0.001), 0), radius=0.6 * r,
               height=0.004, axis="Y", collide=False)
        _shape(stage, f"{wp}/spoke", "cube", tyre_mat, (0, side * (w / 2 + 0.004), 0),
               size=(1.1 * r, 0.004, 0.015), collide=False)  # makes wheel rotation visible

        j = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/joints/{wheel_joint(name)}")
        j.CreateAxisAttr("Y")
        j.CreateBody0Rel().SetTargets([chassis_path])
        j.CreateBody1Rel().SetTargets([wp])
        j.CreateLocalPos0Attr(Gf.Vec3f(x, y, z - cz))
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(robot.drive_damping)
        drive.CreateMaxForceAttr(robot.max_torque)
        drive.CreateTargetVelocityAttr(0.0)

    return {
        "root": root,
        "chassis": chassis_path,
        "oak": oak_path,
        "cam_left": cams["left"],
        "cam_right": cams["right"],
        "imu_parent": chassis_path,
        "imu_local": (bx, by, bz - cz),
        "front_joints": [wheel_joint("fl"), wheel_joint("fr")],
        "rear_joints": [wheel_joint("rl"), wheel_joint("rr")],
    }


def _physx_articulation(prim):
    """PhysX-only tuning; skipped when PhysxSchema isn't available (plain usd-core)."""
    try:
        from pxr import PhysxSchema
    except ImportError:
        return
    api = PhysxSchema.PhysxArticulationAPI.Apply(prim)
    api.CreateEnabledSelfCollisionsAttr(False)
    api.CreateSolverPositionIterationCountAttr(16)
    api.CreateSolverVelocityIterationCountAttr(4)
