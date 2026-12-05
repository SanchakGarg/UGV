#!/usr/bin/env python3
"""UGV in a procedural city, publishing an OAK-D Lite stereo pair over ROS 2 (Isaac Sim 6.2).

Run from the repo root with Isaac Sim's Python (system ROS 2 Jazzy sourced, same ROS_DOMAIN_ID as
the ROS stack):
    ~/isaacsim/python.sh simulation/isaac/run_sim.py
    ~/isaacsim/python.sh simulation/isaac/run_sim.py --headless --seed 3 --pedestrians 0

Then start the ROS side (see simulation/README.md):
    ros2 launch ugv_sim bringup.launch.py
    ros2 run ugv_sim go_to_goal
"""
import argparse
import os
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--headless", action="store_true", help="no viewport window")
ap.add_argument("--seed", type=int, default=None, help="city seed (default: config/world.yaml)")
ap.add_argument("--pedestrians", type=int, default=None, help="number of walking pedestrians")
ap.add_argument("--save-usd", default=None, help="also save the built stage to this .usd path")
args, _unknown = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402  (must come before any omni / pxr import)

app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

import carb  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

EXTENSIONS = [
    "isaacsim.ros2.bridge",
    "isaacsim.core.nodes",
    "isaacsim.robot.wheeled_robots.nodes",
    "isaacsim.sensors.physics.nodes",
    "isaacsim.sensors.experimental.physics",
]


def log(msg: str):
    print(f"[ugv] {msg}", flush=True)


# Setup watchdog: if one step takes over a minute, print where the main thread is (every 30 s),
# so a hang on a new machine shows up as a stack instead of a silent console.
_step = {"name": "starting", "t": time.time(), "done": False}


def step(msg: str):
    _step.update(name=msg, t=time.time())
    log(msg)


def _watchdog():
    main_id = threading.main_thread().ident
    while True:
        time.sleep(30)
        if _step["done"]:
            return
        waited = time.time() - _step["t"]
        if waited > 60:
            frame = sys._current_frames().get(main_id)
            where = "".join(traceback.format_stack(frame)[-6:]) if frame else "?"
            print(f"[ugv] still on '{_step['name']}' after {waited:.0f} s; main thread is at:\n{where}", flush=True)


threading.Thread(target=_watchdog, daemon=True).start()

ext_mgr = omni.kit.app.get_app().get_extension_manager()
for ext in EXTENSIONS:
    step(f"enabling extension {ext}")
    if not ext_mgr.set_extension_enabled_immediate(ext, True):
        carb.log_warn(f"[ugv] could not enable extension {ext}")
step("first app update")
app.update()
# On Windows the ROS bridge can drop out here (seen when Isaac was started from PowerShell, where the
# `set PATH=...jazzy\lib` line has no effect). Re-enable it once and say why if it won't stay up.
if not ext_mgr.is_extension_enabled("isaacsim.ros2.bridge"):
    log("WARNING: the ROS 2 bridge was shut down during startup; re-enabling it")
    ext_mgr.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
    app.update()
    if not ext_mgr.is_extension_enabled("isaacsim.ros2.bridge"):
        log("ERROR: the ROS 2 bridge won't stay enabled. On Windows start Isaac from Command Prompt (not "
            "PowerShell) after: set \"PATH=<isaacsim>\\exts\\isaacsim.ros2.core\\jazzy\\lib;%PATH%\"")
        app.close()
        sys.exit(1)

step("importing ugv_isaac")
from ugv_isaac import city_usd, layout, params, pedestrians, robot_usd, ros_graph, textures  # noqa: E402
from ugv_isaac.robot_usd import CAM_LOOK_FORWARD  # noqa: E402


def setup_timing(physics_dt: float, loop_dt: float) -> str:
    """Isaac Sim 6.x: RenderingManager sets the app-loop dt (before render products exist) and
    SimulationManager the physics dt (and creates /physicsScene). Falls back to the deprecated
    SimulationContext if the 6.x managers aren't there."""
    try:
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.core.simulation_manager import SimulationManager

        RenderingManager.set_dt(loop_dt)
        SimulationManager.setup_simulation(dt=physics_dt, device="cpu")
        return "SimulationManager / RenderingManager"
    except (ImportError, AttributeError, TypeError) as e:
        carb.log_warn(f"[ugv] 6.x timing API unavailable ({e}); using isaacsim.core.api.SimulationContext")
        from isaacsim.core.api import SimulationContext

        global _sim_context
        _sim_context = SimulationContext(physics_dt=physics_dt, rendering_dt=loop_dt, stage_units_in_meters=1.0)
        return "SimulationContext (deprecated)"


def create_imu(stage, parts: dict):
    """IMU at the OAK-D Lite body centre, axes aligned with the robot (x fwd, y left, z up)."""
    path = parts["imu_parent"] + "/oak_imu"
    try:
        from isaacsim.sensors.experimental.physics import IMU

        IMU.create(path)
    except Exception as e:  # noqa: BLE001
        carb.log_warn(f"[ugv] experimental IMU API failed ({e}); trying isaacsim.sensors.physics.IMUSensor")
        try:
            import numpy as np
            from isaacsim.sensors.physics import IMUSensor

            IMUSensor(prim_path=path, name="oak_imu", translation=np.array(parts["imu_local"]),
                      orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        except Exception as e2:  # noqa: BLE001
            carb.log_warn(f"[ugv] no IMU ({e2}); /oak/imu will not be published")
            return None
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    xf = UsdGeom.Xformable(prim)  # put it exactly at the local pose the URDF uses
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*parts["imu_local"]))
    return path


def add_chase_camera(stage, parts: dict):
    """A camera behind and above the robot, set as the viewport camera so you can watch it drive."""
    path = parts["chassis"] + "/chase_cam"
    cam = UsdGeom.Camera.Define(stage, path)
    cam.AddTranslateOp().Set(Gf.Vec3d(-2.2, 0.0, 1.2))
    look = Gf.Rotation(CAM_LOOK_FORWARD) * Gf.Rotation(Gf.Vec3d(0, 1, 0), 22.0)
    cam.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(look.GetQuat())
    cam.CreateFocalLengthAttr(18.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0))
    try:
        from omni.kit.viewport.utility import get_active_viewport

        get_active_viewport().camera_path = path
    except Exception as e:  # noqa: BLE001
        carb.log_warn(f"[ugv] could not set the viewport camera ({e})")


def main():
    robot = params.load_robot()
    world = params.load_world(seed=args.seed)
    if args.pedestrians is not None:
        world.pedestrians["count"] = args.pedestrians
        world.pedestrians["crossing"] = min(int(world.pedestrians["crossing"]), args.pedestrians)
    loop_hz, physics_hz = int(world.sim["loop_hz"]), int(world.sim["physics_hz"])
    if loop_hz % int(robot.camera.fps):
        raise SystemExit(f"world.yaml sim.loop_hz ({loop_hz}) must be a multiple of the camera fps "
                         f"({robot.camera.fps:g})")

    step("creating a new stage")
    ctx = omni.usd.get_context()
    ctx.new_stage()
    app.update()
    stage = ctx.get_stage()
    city_usd.set_stage_defaults(stage)

    step("generating textures (first run only, can take a few minutes) ...")
    tex = textures.ensure_textures()
    step("laying out the city")
    lay = layout.build_layout(world)
    step(f"building city seed {world.seed}: {len(lay.buildings)} buildings, {len(lay.props)} props, "
        f"{len(lay.walkers)} pedestrians")
    city_usd.build_city(stage, lay, tex, world.lighting)
    step("building pedestrians and the robot")
    walkers = city_usd.build_walkers(stage, lay, collide=bool(world.pedestrians.get("collide", True)))
    parts = robot_usd.build_robot(stage, robot, world.spawn[:2])
    imu_path = create_imu(stage, parts) if robot.imu_enabled else None
    if not args.headless:
        add_chase_camera(stage, parts)
    step("setting up physics and render timing")
    timing = setup_timing(1.0 / physics_hz, 1.0 / loop_hz)
    log(f"timing: physics {physics_hz} Hz, app loop {loop_hz} Hz, cameras {robot.camera.fps:g} Hz ({timing})")

    step("building the ROS 2 graphs")
    ros_graph.build_robot_graph(robot, parts, imu_path)
    ros_graph.build_camera_graph(robot, parts)
    peds = pedestrians.Pedestrians(stage, walkers)

    step("exporting the prior map")
    map_yaml = layout.export_map(lay, os.path.join(params.ROS_PKG_DIR, "maps", f"city_seed{world.seed}.yaml"))
    if args.save_usd:
        stage.Export(args.save_usd)
        log(f"saved stage to {args.save_usd}")

    gx, gy, gyaw = world.goal_in_map()
    log("ready. In another terminal (ROS 2 Jazzy, workspace sourced):")
    map_arg = "" if world.seed == 0 else f" map:={map_yaml}"
    log(f"    ros2 launch ugv_sim bringup.launch.py{map_arg}")
    log(f"    ros2 run ugv_sim go_to_goal --x {gx:g} --y {gy:g} --yaw {gyaw:g}")
    log("  goals are in the VSLAM map frame: origin = robot start, x = its forward direction, y = left")

    timeline = omni.timeline.get_timeline_interface()
    step("starting the simulation")
    timeline.play()
    app.update()
    _step["done"] = True
    log("running (close the window or press Ctrl+C to stop)")
    while app.is_running():
        app.update()
        if timeline.is_playing():
            peds.update(timeline.get_current_time())
    timeline.stop()


try:
    main()
except BaseException:  # print it ourselves: app.close() can end the process before Python reports it
    _step["done"] = True
    log(f"FAILED during '{_step['name']}':")
    traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    raise
finally:
    app.close()
