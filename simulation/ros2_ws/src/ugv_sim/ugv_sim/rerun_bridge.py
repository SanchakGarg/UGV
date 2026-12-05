"""Stream the sim run to a Rerun viewer (https://rerun.io), alongside or instead of RViz.

    ros2 run ugv_sim rerun_bridge           # or: ros2 launch ugv_sim bringup.launch.py rerun:=true
                                            # opens a viewer unless one already listens on 9876
    ros2 run ugv_sim rerun_bridge --ros-args -p save:=run.rrd    # record to a file instead

What it shows, all on the simulation clock (timeline "sim"):
  world/            3D, map frame: prior street map, robot box at the VSLAM pose, VSLAM path (yellow),
                    true path (green), depth points (orange), Nav2 plan (cyan), goal (magenta)
  camera/left, camera/right, camera/depth      the OAK-D Lite images (throttled to image_hz)
  plots/            VSLAM position error vs ground truth, cmd_vel, VSLAM tracking quality

Needs `pip install rerun-sdk` here and the same version of the viewer wherever it runs. The viewer
listens on TCP 9876; from WSL (mirrored networking) 127.0.0.1 reaches a viewer running on Windows.
"""
import math
import os
import sys

import numpy as np
import rclpy
import rerun as rr
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

try:
    from rtabmap_msgs.msg import OdomInfo
except ImportError:
    OdomInfo = None
try:
    from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
except ImportError:
    VisualSlamStatus = None

YELLOW, GREEN, ORANGE, CYAN, MAGENTA = (255, 210, 0), (40, 220, 80), (255, 140, 0), (0, 200, 255), (255, 0, 200)


# ---- small shims over Rerun API changes between versions (0.18 ... 0.2x) ----------------------------
def set_sim_time(t: float):
    try:
        rr.set_time("sim", duration=t)
    except (AttributeError, TypeError):
        rr.set_time_seconds("sim", t)


def log_scalar(path: str, v: float):
    rr.log(path, rr.Scalars(v) if hasattr(rr, "Scalars") else rr.Scalar(v))


def spawn_viewer(url: str) -> bool:
    """Start a local viewer, or just connect if one already listens on the port. The `rerun` binary
    next to this python (e.g. ~/rerun_venv/bin/rerun) is used when it isn't on PATH."""
    port = 9876
    try:
        port = int(url.split("//")[-1].split("/")[0].rsplit(":", 1)[1])
    except (IndexError, ValueError):
        pass
    exe = os.path.join(os.path.dirname(sys.executable), "rerun")
    kw = {"port": port, "connect": True}
    if os.path.exists(exe):
        kw["executable_path"] = exe
    try:
        rr.spawn(**kw)
    except TypeError:  # older SDK without executable_path
        kw.pop("executable_path", None)
        rr.spawn(**kw)
    return True


def connect(url: str):
    if hasattr(rr, "connect_grpc"):
        rr.connect_grpc(url)
    else:  # older SDKs: plain TCP host:port
        rr.connect_tcp(url.split("//")[-1].split("/")[0])


def quat_to_mat(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class RerunBridge(Node):
    def __init__(self):
        super().__init__("rerun_bridge", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        url = self.declare_parameter("connect", "rerun+http://127.0.0.1:9876/proxy").value
        save = self.declare_parameter("save", "").value
        spawn = self.declare_parameter("spawn", True).value
        self.image_period = 1.0 / max(0.1, self.declare_parameter("image_hz", 5.0).value)
        self.cloud_period = 1.0 / max(0.1, self.declare_parameter("cloud_hz", 2.0).value)
        self.max_points = int(self.declare_parameter("max_points", 20000).value)
        L, W, H, clear = (self.declare_parameter(n, v).value for n, v in
                          (("body_length", 0.36), ("body_width", 0.25), ("body_height", 0.10), ("clearance", 0.02)))

        rr.init("ugv_sim")
        if save:
            rr.save(save)
            self.get_logger().info(f"recording to {save}")
        elif spawn:
            spawn_viewer(url)
            self.get_logger().info("streaming to the Rerun viewer (started it if none was running)")
        else:
            connect(url)
            self.get_logger().info(f"streaming to the Rerun viewer at {url}")
        rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log("world/robot/body", rr.Boxes3D(half_sizes=[[L / 2, W / 2, H / 2]], centers=[[0, 0, clear + H / 2]],
                                             colors=[(230, 230, 230)]), static=True)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.vslam_path, self.gt_path = [], []
        self.gt = None
        self.last = {}

        sd = qos_profile_sensor_data
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, "/oak/left/image_rect", lambda m: self.on_image(m, "camera/left"), sd)
        self.create_subscription(Image, "/oak/right/image_rect", lambda m: self.on_image(m, "camera/right"), sd)
        self.create_subscription(Image, "/oak/depth/image", lambda m: self.on_image(m, "camera/depth"), sd)
        self.create_subscription(PointCloud2, "/oak/points", self.on_cloud, sd)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        self.create_subscription(Path, "/plan", self.on_plan, 5)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 5)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        if OdomInfo is not None:
            self.create_subscription(OdomInfo, "/rtabmap/odom_info", self.on_odom_info, 10)
        if VisualSlamStatus is not None:
            self.create_subscription(VisualSlamStatus, "/visual_slam/status", self.on_vslam_status, 10)
        self.create_timer(0.1, self.on_timer)  # VSLAM pose from TF, 10 Hz

    def throttled(self, key: str, t: float, period: float) -> bool:
        if t - self.last.get(key, -1e9) < period:
            return True
        self.last[key] = t
        return False

    # ---------------------------------------------------------------------------------- sensors
    def on_image(self, msg: Image, path: str):
        t = stamp_s(msg.header)
        if self.throttled(path, t, self.image_period):
            return
        set_sim_time(t)
        if msg.encoding == "32FC1":
            z = np.frombuffer(msg.data, dtype="<f4").reshape(msg.height, msg.step // 4)[:, : msg.width]
            rr.log(path, rr.DepthImage(np.nan_to_num(z, nan=0.0, posinf=0.0), meter=1.0))
            return
        ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(msg.encoding)
        if ch is None:
            self.get_logger().warn(f"{path}: unsupported encoding {msg.encoding}", throttle_duration_sec=10.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch) if ch > 1 else img
        if msg.encoding.startswith("bgr"):
            img = img[..., [2, 1, 0]]
        rr.log(path, rr.Image(img[..., :3] if ch == 4 else img))

    def on_cloud(self, msg: PointCloud2):
        t = stamp_s(msg.header)
        if self.throttled("cloud", t, self.cloud_period):
            return
        try:
            tf = self.tf.lookup_transform("map", msg.header.frame_id, Time())
        except Exception:  # noqa: BLE001
            return
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        if len(pts) == 0:
            return
        if len(pts) > self.max_points:
            pts = pts[:: math.ceil(len(pts) / self.max_points)]
        q, tr = tf.transform.rotation, tf.transform.translation
        pts = pts @ quat_to_mat(q.x, q.y, q.z, q.w).T + np.array([tr.x, tr.y, tr.z])
        set_sim_time(t)
        rr.log("world/depth_points", rr.Points3D(pts, colors=[ORANGE], radii=0.02))

    # ---------------------------------------------------------------------------------- poses
    def on_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        self.gt = (p.x, p.y, p.z)
        t = stamp_s(msg.header)
        if self.throttled("gt", t, 0.1):
            return
        self.gt_path.append([p.x, p.y, 0.01])
        set_sim_time(t)
        rr.log("world/true_path", rr.LineStrips3D([self.gt_path], colors=[GREEN], radii=0.03))

    def on_timer(self):
        try:
            tf = self.tf.lookup_transform("map", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return
        t = stamp_s(tf.header)
        if t <= 0 or self.throttled("vslam", t, 0.09):
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        set_sim_time(t)
        rr.log("world/robot", rr.Transform3D(translation=[tr.x, tr.y, tr.z], rotation=rr.Quaternion(xyzw=[q.x, q.y, q.z, q.w])))
        self.vslam_path.append([tr.x, tr.y, 0.02])
        rr.log("world/vslam_path", rr.LineStrips3D([self.vslam_path], colors=[YELLOW], radii=0.03))
        if self.gt is not None:
            log_scalar("plots/vslam_error_m", math.hypot(tr.x - self.gt[0], tr.y - self.gt[1]))

    # ---------------------------------------------------------------------------------- nav
    def on_cmd(self, msg: Twist):
        t = self.get_clock().now().nanoseconds * 1e-9
        set_sim_time(t)
        log_scalar("plots/cmd_vel/linear_m_s", msg.linear.x)
        log_scalar("plots/cmd_vel/angular_rad_s", msg.angular.z)

    def on_plan(self, msg: Path):
        if not msg.poses:
            return
        set_sim_time(self.get_clock().now().nanoseconds * 1e-9)
        line = [[ps.pose.position.x, ps.pose.position.y, 0.04] for ps in msg.poses]
        rr.log("world/plan", rr.LineStrips3D([line], colors=[CYAN], radii=0.04))
        rr.log("world/goal", rr.Points3D([line[-1]], colors=[MAGENTA], radii=0.25))

    def on_goal(self, msg: PoseStamped):
        p = msg.pose.position
        set_sim_time(self.get_clock().now().nanoseconds * 1e-9)
        rr.log("world/goal", rr.Points3D([[p.x, p.y, 0.04]], colors=[MAGENTA], radii=0.25))

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        grid = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        step = max(1, int(round(0.3 / info.resolution)))  # one point per ~0.3 m is plenty for a street map
        rows, cols = np.nonzero(grid[::step, ::step] > 50)
        x = info.origin.position.x + (cols * step + 0.5) * info.resolution
        y = info.origin.position.y + (rows * step + 0.5) * info.resolution
        pts = np.stack([x, y, np.zeros_like(x)], axis=1)
        rr.log("world/prior_map", rr.Points3D(pts, colors=[(90, 90, 110)], radii=step * info.resolution / 2), static=True)
        self.get_logger().info(f"prior map: {len(pts)} occupied cells logged")

    def on_odom_info(self, msg):
        set_sim_time(stamp_s(msg.header))
        log_scalar("plots/vslam_tracking/inliers", float(msg.inliers))
        log_scalar("plots/vslam_tracking/lost", float(msg.lost))

    def on_vslam_status(self, msg):
        set_sim_time(stamp_s(msg.header))
        log_scalar("plots/vslam_tracking/vo_state", float(msg.vo_state))


def main():
    rclpy.init()
    node = RerunBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
