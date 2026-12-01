"""Drive the UGV to a goal with Nav2 and report how well stereo VSLAM did.

    ros2 run ugv_sim go_to_goal                       # default goal of config/world.yaml, seed 0
    ros2 run ugv_sim go_to_goal --x 30 --y -10 --yaw 0 --log run.csv

Goals are in the VSLAM `map` frame: origin = where the robot started, x = its forward direction,
y = left (run_sim.py prints the default goal in this frame). The robot only knows where it is from
VSLAM; /ground_truth/odom (exact, from the simulator, same frame) is used here only to score it.

While driving it prints progress every few seconds. If cuVSLAM reports lost tracking
(/visual_slam/status vo_state == 2) it cancels the goal, so Nav2 doesn't drive on a frozen pose,
and resends it once tracking has been back for a second. At the end it prints where the robot
really is, how far off VSLAM was, and that error as a percentage of the distance driven.
"""
import argparse
import csv
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

try:
    from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
except ImportError:  # running with RTAB-Map: no cuVSLAM status topic
    VisualSlamStatus = None

LOST = 2
STATUS = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
          GoalStatus.STATUS_CANCELED: "CANCELED"}


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GoToGoal(Node):
    def __init__(self, a):
        super().__init__("go_to_goal", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.a = a
        self.goal = (a.x, a.y, math.radians(a.yaw))
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.gt = None
        self.gt_prev = None
        self.gt_zero = None
        self.path_len = 0.0
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.vo_state = None
        self.lost_since = None
        self.ok_since = None
        if VisualSlamStatus is not None:
            self.create_subscription(VisualSlamStatus, "/visual_slam/status", self.on_status, 10)
        self.goal_handle = None
        self.result_status = None
        self.paused_for_tracking = False
        self.resends = 0
        self.feedback = None
        self.max_err = 0.0
        self.writer = None
        if a.log:
            self.log_file = open(a.log, "w", newline="")
            self.writer = csv.writer(self.log_file)
            self.writer.writerow(["t", "gt_x", "gt_y", "gt_yaw", "vslam_x", "vslam_y", "vslam_yaw", "err"])

    # ---------------------------------------------------------------------------------- inputs
    def on_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        x, y, yaw = p.x, p.y, yaw_of(msg.pose.pose.orientation)
        if self.gt_zero is not None:  # express in the start frame (see run())
            ox, oy, oyaw = self.gt_zero
            c, s = math.cos(-oyaw), math.sin(-oyaw)
            x, y, yaw = c * (x - ox) - s * (y - oy), s * (x - ox) + c * (y - oy), yaw - oyaw
        self.gt = (x, y, yaw)
        if self.gt_prev is not None:
            self.path_len += math.dist(self.gt_prev, (x, y))
        self.gt_prev = (x, y)

    def on_status(self, msg):
        self.vo_state = msg.vo_state

    def vslam_pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, yaw_of(t.transform.rotation))

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------------------------- goal
    def send_goal(self):
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = self.goal[0], self.goal[1]
        g.pose.pose.orientation.z = math.sin(self.goal[2] / 2)
        g.pose.pose.orientation.w = math.cos(self.goal[2] / 2)
        self.result_status = None
        self.get_logger().info(f"goal -> x {self.goal[0]:.2f} y {self.goal[1]:.2f} yaw {math.degrees(self.goal[2]):.0f} deg (map)")
        self.client.send_goal_async(g, feedback_callback=self.on_feedback).add_done_callback(self.on_accept)

    def on_accept(self, fut):
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            self.get_logger().error("Nav2 rejected the goal")
            self.result_status = GoalStatus.STATUS_ABORTED
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, msg):
        self.feedback = msg.feedback

    def on_result(self, fut):
        status = fut.result().status
        if status == GoalStatus.STATUS_CANCELED and self.paused_for_tracking:
            return  # we cancelled it ourselves; it will be resent
        self.result_status = status

    def watchdog(self):
        if self.vo_state is None:
            return
        t = self.now_s()
        if self.vo_state == LOST:
            self.ok_since = None
            self.lost_since = self.lost_since or t
            if not self.paused_for_tracking and t - self.lost_since > 0.5 and self.goal_handle:
                self.get_logger().warn("VSLAM tracking LOST: cancelling the goal until it recovers")
                self.paused_for_tracking = True
                self.goal_handle.cancel_goal_async()
        else:
            self.lost_since = None
            self.ok_since = self.ok_since or t
            if self.paused_for_tracking and t - self.ok_since > 1.0:
                if self.resends >= self.a.max_resends:
                    self.get_logger().error("tracking lost too many times; giving up")
                    self.result_status = GoalStatus.STATUS_ABORTED
                    return
                self.resends += 1
                self.paused_for_tracking = False
                self.get_logger().info(f"VSLAM tracking back: resending the goal ({self.resends})")
                self.send_goal()

    def report(self, final=False):
        v = self.vslam_pose()
        if self.gt is None or v is None:
            return
        err = math.dist(v[:2], self.gt[:2])
        self.max_err = max(self.max_err, err)
        if self.writer:
            self.writer.writerow([f"{self.now_s():.2f}", *(f"{x:.3f}" for x in self.gt), *(f"{x:.3f}" for x in v), f"{err:.3f}"])
        if final:
            return
        rem = f"{self.feedback.distance_remaining:5.1f} m left, " if self.feedback else ""
        rec = f", {self.feedback.number_of_recoveries} recoveries" if self.feedback else ""
        self.get_logger().info(f"{rem}driven {self.path_len:5.1f} m | true ({self.gt[0]:6.2f}, {self.gt[1]:6.2f}) "
                               f"vslam ({v[0]:6.2f}, {v[1]:6.2f}) error {err:.2f} m{rec}")

    # ---------------------------------------------------------------------------------- main
    def run(self) -> int:
        last_msg = 0.0
        self.get_logger().info("waiting for /ground_truth/odom (sim) and map -> base_footprint TF (VSLAM) ...")
        while rclpy.ok() and (self.gt is None or self.vslam_pose() is None):
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.now_s() - last_msg > 10.0 and self.now_s() > 0:
                last_msg = self.now_s()
                self.get_logger().info(f"  ground truth {'ok' if self.gt else 'missing'}, "
                                       f"VSLAM TF {'ok' if self.vslam_pose() else 'missing'}")
        # The sim publishes ground truth relative to the start pose (= the ideal VSLAM map frame).
        # If it arrives in world coordinates instead (robot far from 0 while VSLAM is at 0), re-zero it.
        v = self.vslam_pose()
        if math.hypot(*self.gt[:2]) > 1.0 and v is not None and math.hypot(*v[:2]) < 0.5:
            self.get_logger().warn(f"ground truth looks like world coordinates {self.gt[:2]}; "
                                   "re-zeroing it at the current (start) pose")
            self.gt_zero, self.gt_prev, self.path_len = self.gt, None, 0.0
            self.gt = (0.0, 0.0, 0.0)
        self.get_logger().info("waiting for Nav2 (navigate_to_pose) ...")
        while rclpy.ok() and not self.client.wait_for_server(timeout_sec=1.0):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.send_goal()
        next_report = 0.0
        while rclpy.ok() and self.result_status is None:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.watchdog()
            if self.now_s() >= next_report:
                next_report = self.now_s() + self.a.every
                self.report()
        self.report(final=True)
        v, g = self.vslam_pose(), self.gt
        status = STATUS.get(self.result_status, str(self.result_status))
        print("\n================ result ================")
        print(f"Nav2: {status} after {self.resends} tracking-loss resends")
        if g:
            print(f"true position     x {g[0]:7.2f}  y {g[1]:7.2f}  yaw {math.degrees(g[2]):6.1f} deg")
            print(f"true distance to goal: {math.dist(g[:2], self.goal[:2]):.2f} m")
        if v:
            print(f"VSLAM position    x {v[0]:7.2f}  y {v[1]:7.2f}  yaw {math.degrees(v[2]):6.1f} deg")
        if v and g:
            err = math.dist(v[:2], g[:2])
            drift = 100 * err / self.path_len if self.path_len > 1 else float("nan")
            yaw_err = math.degrees(math.atan2(math.sin(v[2] - g[2]), math.cos(v[2] - g[2])))
            print(f"VSLAM error: {err:.2f} m ({drift:.2f} % of {self.path_len:.1f} m driven), "
                  f"yaw {yaw_err:+.1f} deg, max error on the way {self.max_err:.2f} m")
        print("========================================")
        if self.writer:
            self.log_file.close()
        return 0 if self.result_status == GoalStatus.STATUS_SUCCEEDED else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--x", type=float, default=22.0, help="goal x in the map frame, m (default: world.yaml goal)")
    ap.add_argument("--y", type=float, default=50.0, help="goal y in the map frame, m")
    ap.add_argument("--yaw", type=float, default=90.0, help="goal heading, deg (0 = start heading, 90 = left)")
    ap.add_argument("--every", type=float, default=3.0, help="progress print period, sim seconds")
    ap.add_argument("--max-resends", type=int, default=5, help="give up after this many tracking losses")
    ap.add_argument("--log", default=None, help="CSV of true vs VSLAM pose")
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = GoToGoal(a)
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        if node.goal_handle:
            node.goal_handle.cancel_goal_async()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
