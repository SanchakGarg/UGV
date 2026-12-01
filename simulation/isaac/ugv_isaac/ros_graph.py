"""ROS 2 OmniGraphs (Isaac Sim 6.2 node types). Isaac-only.

ROS_Robot graph (every app-loop frame)
  /clock                    sim time
  /cmd_vel   -> DifferentialController -> front pair + rear pair wheel velocities (skid steer)
  /joint_states             wheel joints (robot_state_publisher draws the wheels)
  /ground_truth/odom        exact chassis pose relative to the start pose = ideal VSLAM `map` frame.
                            Topic only, no TF (frame gt_start; bringup makes gt_start = map for RViz).
  /oak/imu                  OAK-D Lite IMU (frame oak_imu_frame)
ROS_Cameras graph (camera fps, via the cameras' omni:sensor:tickRate)
  /oak/left/image_rect, /oak/right/image_rect     rgb8 640x480, identical stamps
  /oak/left/camera_info, /oak/right/camera_info   stereo: R = I, right P has Tx = -fx * baseline
  /oak/left/depth_raw       32FC1 metres from the left camera (oak_depth makes it OAK-like)
These names match what depthai-ros publishes on the real robot, so the ROS side doesn't change.
"""
from __future__ import annotations

import omni.graph.core as og
import usdrt.Sdf

from .params import IMU_FRAME, LEFT_OPTICAL, RIGHT_OPTICAL, Robot

ROS_NODES_NEEDING_CONTEXT = ("clock", "twist", "pub_js", "pub_gt", "pub_imu",
                             "rgb_left", "rgb_right", "depth_left", "info")


def _path(p: str):
    return [usdrt.Sdf.Path(p)]


def build_robot_graph(robot: Robot, parts: dict, imu_path: str | None, graph_path: str = "/World/ROS_Robot"):
    K = og.Controller.Keys
    nodes = [
        ("tick", "omni.graph.action.OnPlaybackTick"),
        ("ctx", "isaacsim.ros2.bridge.ROS2Context"),
        ("time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("twist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
        ("lin", "omni.graph.nodes.BreakVector3"),
        ("ang", "omni.graph.nodes.BreakVector3"),
        ("diff", "isaacsim.robot.wheeled_robots.DifferentialController"),
        ("art_front", "isaacsim.core.nodes.IsaacArticulationController"),
        ("art_rear", "isaacsim.core.nodes.IsaacArticulationController"),
        ("js", "isaacsim.sensors.physics.IsaacReadJointState"),
        ("pub_js", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ("odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("pub_gt", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
    ]
    conn = [
        ("tick.outputs:tick", "clock.inputs:execIn"),
        ("time.outputs:simulationTime", "clock.inputs:timeStamp"),
        # cmd_vel -> wheel speeds (the controller only runs when a new Twist arrives;
        # the articulation controllers re-apply the last command every frame)
        ("tick.outputs:tick", "twist.inputs:execIn"),
        ("twist.outputs:execOut", "diff.inputs:execIn"),
        ("twist.outputs:linearVelocity", "lin.inputs:tuple"),
        ("twist.outputs:angularVelocity", "ang.inputs:tuple"),
        ("lin.outputs:x", "diff.inputs:linearVelocity"),
        ("ang.outputs:z", "diff.inputs:angularVelocity"),
        ("tick.outputs:tick", "art_front.inputs:execIn"),
        ("tick.outputs:tick", "art_rear.inputs:execIn"),
        ("diff.outputs:velocityCommand", "art_front.inputs:velocityCommand"),
        ("diff.outputs:velocityCommand", "art_rear.inputs:velocityCommand"),
        # joint states
        ("tick.outputs:tick", "js.inputs:execIn"),
        ("js.outputs:execOut", "pub_js.inputs:execIn"),
        # ground truth
        ("tick.outputs:tick", "odom.inputs:execIn"),
        ("odom.outputs:execOut", "pub_gt.inputs:execIn"),
        ("time.outputs:simulationTime", "pub_gt.inputs:timeStamp"),
    ]
    conn += [(f"js.outputs:{a}", f"pub_js.inputs:{a}") for a in
             ("jointNames", "jointPositions", "jointVelocities", "jointEfforts", "jointDofTypes",
              "stageMetersPerUnit", "sensorTime")]
    conn += [(f"odom.outputs:{a}", f"pub_gt.inputs:{a}") for a in
             ("position", "orientation", "linearVelocity", "angularVelocity")]

    max_v = 2.0 * robot.max_linear_speed
    max_w = 2.0 * robot.max_angular_speed
    values = [
        ("diff.inputs:wheelRadius", robot.wheel_radius),
        ("diff.inputs:wheelDistance", robot.effective_track),
        ("diff.inputs:maxLinearSpeed", max_v),
        ("diff.inputs:maxAngularSpeed", max_w),
        ("diff.inputs:maxWheelSpeed", (max_v + max_w * robot.effective_track / 2) / robot.wheel_radius),
        ("twist.inputs:topicName", "cmd_vel"),
        ("art_front.inputs:robotPath", parts["root"]),
        ("art_front.inputs:jointNames", parts["front_joints"]),   # [left, right]
        ("art_rear.inputs:robotPath", parts["root"]),
        ("art_rear.inputs:jointNames", parts["rear_joints"]),     # [left, right]
        ("js.inputs:prim", _path(parts["root"])),
        ("pub_js.inputs:topicName", "joint_states"),
        ("odom.inputs:chassisPrim", _path(parts["chassis"])),
        ("pub_gt.inputs:topicName", "ground_truth/odom"),
        ("pub_gt.inputs:odomFrameId", "gt_start"),
        ("pub_gt.inputs:chassisFrameId", "base_footprint_gt"),
    ]
    if imu_path:
        nodes += [("imu", "isaacsim.sensors.physics.IsaacReadIMU"),
                  ("pub_imu", "isaacsim.ros2.bridge.ROS2PublishImu")]
        conn += [("tick.outputs:tick", "imu.inputs:execIn"),
                 ("imu.outputs:execOut", "pub_imu.inputs:execIn"),
                 ("imu.outputs:linAcc", "pub_imu.inputs:linearAcceleration"),
                 ("imu.outputs:angVel", "pub_imu.inputs:angularVelocity"),
                 ("imu.outputs:orientation", "pub_imu.inputs:orientation"),
                 ("time.outputs:simulationTime", "pub_imu.inputs:timeStamp")]
        values += [("imu.inputs:imuPrim", _path(imu_path)),
                   ("imu.inputs:readGravity", True),
                   ("pub_imu.inputs:topicName", "oak/imu"),
                   ("pub_imu.inputs:frameId", IMU_FRAME)]
    names = {n for n, _ in nodes}
    conn += [("ctx.outputs:context", f"{n}.inputs:context") for n in ROS_NODES_NEEDING_CONTEXT if n in names]

    og.Controller.edit({"graph_path": graph_path, "evaluator_name": "execution"},
                       {K.CREATE_NODES: nodes, K.CONNECT: conn, K.SET_VALUES: values})


def build_camera_graph(robot: Robot, parts: dict, graph_path: str = "/World/ROS_Cameras"):
    """Render products are created once (RunOneSimulationFrame), left first so both exist before the
    stereo camera-info helper runs. The publish rate comes from the cameras' tickRate."""
    K = og.Controller.Keys
    w, h = robot.camera.width, robot.camera.height
    nodes = [
        ("tick", "omni.graph.action.OnPlaybackTick"),
        ("ctx", "isaacsim.ros2.bridge.ROS2Context"),
        ("once", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
        ("rp_left", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
        ("rp_right", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
        ("rgb_left", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ("rgb_right", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ("depth_left", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ("info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
    ]
    conn = [
        ("tick.outputs:tick", "once.inputs:execIn"),
        ("once.outputs:step", "rp_left.inputs:execIn"),
        ("rp_left.outputs:execOut", "rp_right.inputs:execIn"),
        ("rp_left.outputs:execOut", "rgb_left.inputs:execIn"),
        ("rp_left.outputs:execOut", "depth_left.inputs:execIn"),
        ("rp_right.outputs:execOut", "rgb_right.inputs:execIn"),
        ("rp_right.outputs:execOut", "info.inputs:execIn"),
        ("rp_left.outputs:renderProductPath", "rgb_left.inputs:renderProductPath"),
        ("rp_left.outputs:renderProductPath", "depth_left.inputs:renderProductPath"),
        ("rp_right.outputs:renderProductPath", "rgb_right.inputs:renderProductPath"),
        ("rp_left.outputs:renderProductPath", "info.inputs:renderProductPath"),
        ("rp_right.outputs:renderProductPath", "info.inputs:renderProductPathRight"),
    ]
    conn += [("ctx.outputs:context", f"{n}.inputs:context") for n in ROS_NODES_NEEDING_CONTEXT
             if n in {m for m, _ in nodes}]
    values = [
        ("rp_left.inputs:cameraPrim", _path(parts["cam_left"])),
        ("rp_left.inputs:width", w),
        ("rp_left.inputs:height", h),
        ("rp_right.inputs:cameraPrim", _path(parts["cam_right"])),
        ("rp_right.inputs:width", w),
        ("rp_right.inputs:height", h),
        ("rgb_left.inputs:type", "rgb"),
        ("rgb_left.inputs:topicName", "oak/left/image_rect"),
        ("rgb_left.inputs:frameId", LEFT_OPTICAL),
        ("rgb_right.inputs:type", "rgb"),
        ("rgb_right.inputs:topicName", "oak/right/image_rect"),
        ("rgb_right.inputs:frameId", RIGHT_OPTICAL),
        ("depth_left.inputs:type", "depth"),
        ("depth_left.inputs:topicName", "oak/left/depth_raw"),
        ("depth_left.inputs:frameId", LEFT_OPTICAL),
        ("info.inputs:topicName", "oak/left/camera_info"),
        ("info.inputs:frameId", LEFT_OPTICAL),
        ("info.inputs:topicNameRight", "oak/right/camera_info"),
        ("info.inputs:frameIdRight", RIGHT_OPTICAL),
    ]
    og.Controller.edit({"graph_path": graph_path, "evaluator_name": "execution"},
                       {K.CREATE_NODES: nodes, K.CONNECT: conn, K.SET_VALUES: values})
