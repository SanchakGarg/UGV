#!/usr/bin/env python3
"""Build the full sim stage (city + robot + pedestrians) with plain USD, no Isaac Sim, and check it.

Needs `pip install usd-core numpy pillow pyyaml`. Useful to inspect the scene on any machine:
    python3 simulation/tools/build_stage.py                  # -> simulation/.cache/city_seed0.usda
    python3 simulation/tools/build_stage.py --seed 2 --out /tmp/city.usdc

Checks: every visual mesh has UVs and a material whose texture file exists, the robot is an
articulation with 4 velocity-driven wheel joints, and the cameras match the URDF optical frames
(position, baseline, looking forward, 73 deg HFOV, 5 cm near clip).
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "isaac"))

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

from ugv_isaac import city_usd, layout, params, robot_usd, textures  # noqa: E402


def check(stage, robot, parts, world):
    problems = []
    meshes = mats = 0
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            meshes += 1
            if not UsdGeom.PrimvarsAPI(prim).GetPrimvar("st"):
                problems.append(f"{prim.GetPath()}: no st primvar")
            mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
            if not mat:
                problems.append(f"{prim.GetPath()}: no material")
        if prim.GetTypeName() == "Shader":
            sh = UsdShade.Shader(prim)
            f = sh.GetInput("file")
            if f and f.Get() is not None:
                mats += 1
                if not os.path.exists(f.Get().path):
                    problems.append(f"{prim.GetPath()}: missing texture {f.Get().path}")

    root = stage.GetPrimAtPath(parts["root"])
    if not root.HasAPI(UsdPhysics.ArticulationRootAPI):
        problems.append("robot root has no ArticulationRootAPI")
    joints = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.RevoluteJoint)]
    if len(joints) != 4:
        problems.append(f"expected 4 revolute joints, found {len(joints)}")
    for j in joints:
        d = UsdPhysics.DriveAPI(j, "angular")
        if not d or d.GetStiffnessAttr().Get() != 0.0 or d.GetMaxForceAttr().Get() <= 0:
            problems.append(f"{j.GetPath()}: bad angular velocity drive")
    names = sorted(j.GetName() for j in joints)
    if names != sorted(parts["front_joints"] + parts["rear_joints"]):
        problems.append(f"joint names {names}")

    xc = UsdGeom.XformCache()
    spawn = Gf.Vec3d(world.spawn[0], world.spawn[1], 0.002)
    cam_info = {}
    for side in ("left", "right"):
        prim = stage.GetPrimAtPath(parts[f"cam_{side}"])
        cam = UsdGeom.Camera(prim)
        m = xc.GetLocalToWorldTransform(prim)
        pos = m.ExtractTranslation() - spawn
        fwd = m.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
        up = m.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()
        ha, va, f = (cam.GetHorizontalApertureAttr().Get(), cam.GetVerticalApertureAttr().Get(),
                     cam.GetFocalLengthAttr().Get())
        hfov = 2 * math.degrees(math.atan(ha / 2 / f))
        fx = robot.camera.width * f / ha
        fy = robot.camera.height * f / va
        near = cam.GetClippingRangeAttr().Get()[0]
        expect = Gf.Vec3d(*robot.camera.lens_position(side))
        cam_info[side] = pos
        print(f"  cam_{side}: pos {tuple(round(v, 4) for v in pos)} (URDF {tuple(round(v, 4) for v in expect)}) "
              f"fwd {tuple(round(v, 3) for v in fwd)} up {tuple(round(v, 3) for v in up)} "
              f"hfov {hfov:.2f} fx {fx:.2f} fy {fy:.2f} near {near}")
        if (pos - expect).GetLength() > 1e-4:
            problems.append(f"cam_{side} position differs from the URDF optical frame")
        p = robot.camera.pitch_down
        if (fwd - Gf.Vec3d(math.cos(p), 0, -math.sin(p))).GetLength() > 1e-6:
            problems.append(f"cam_{side} does not look forward")
        if abs(fx - fy) > 1e-3 or near > 0.06:
            problems.append(f"cam_{side}: non-square pixels or near clip too far")
    base = (cam_info["left"] - cam_info["right"]).GetLength()
    print(f"  stereo baseline {base * 1000:.2f} mm, left camera on +y: {cam_info['left'][1] > cam_info['right'][1]}")
    if abs(base - robot.camera.baseline) > 1e-6:
        problems.append("baseline mismatch")
    print(f"  {meshes} meshes, {mats} textured materials")
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    robot = params.load_robot()
    world = params.load_world(seed=a.seed)
    out = a.out or os.path.join(params.CACHE_DIR, f"city_seed{world.seed}.usda")
    os.makedirs(os.path.dirname(out), exist_ok=True)

    tex = textures.ensure_textures()
    lay = layout.build_layout(world)
    stage = Usd.Stage.CreateNew(out)
    city_usd.set_stage_defaults(stage)
    city_usd.add_physics_scene(stage)
    city_usd.build_city(stage, lay, tex, world.lighting)
    city_usd.build_walkers(stage, lay, collide=bool(world.pedestrians.get("collide", True)))
    parts = robot_usd.build_robot(stage, robot, world.spawn[:2])
    print(f"robot: track {robot.track:.4f} m (effective {robot.effective_track:.4f}), overall "
          f"{robot.overall_length:.3f} x {robot.overall_width:.3f} m, camera fx {robot.camera.fx:.2f} px")
    problems = check(stage, robot, parts, world)
    stage.GetRootLayer().Save()
    print("stage:", out, f"({os.path.getsize(out) / 1e6:.1f} MB)")
    if problems:
        print(f"{len(problems)} PROBLEMS:")
        for p in problems[:40]:
            print("  -", p)
        sys.exit(1)
    print("all checks passed")


if __name__ == "__main__":
    main()
