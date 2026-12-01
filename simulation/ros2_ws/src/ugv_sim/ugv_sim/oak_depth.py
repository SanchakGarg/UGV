"""Make the simulator's perfect depth look like the OAK-D Lite's on-chip stereo depth.

    /oak/left/depth_raw (32FC1 m) + /oak/left/camera_info
        -> /oak/depth/image (32FC1 m, NaN = invalid, decimated) + /oak/depth/camera_info (scaled)

Stereo depth error grows with distance squared: sigma_z = z^2 * sigma_disparity / (fx * baseline).
Pixels closer than min_range (the OAK's maximum disparity) or beyond max_range are invalid, plus a
fraction of random dropouts. depth_image_proc treats 0.0 as a real point, so invalid pixels are NaN.
The output camera_info sits next to the image (same namespace, same stamp) because depth_image_proc
looks it up from the image topic name.
"""
import copy

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image


class OakDepth(Node):
    def __init__(self):
        super().__init__("oak_depth", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.baseline = self.declare_parameter("baseline", 0.075).value
        self.min_range = self.declare_parameter("min_range", 0.35).value
        self.max_range = self.declare_parameter("max_range", 10.0).value
        self.noise_px = self.declare_parameter("subpixel_noise_px", 0.1).value
        self.dropout = self.declare_parameter("dropout", 0.02).value
        self.dec = max(1, int(self.declare_parameter("decimation", 2).value))
        self.rng = np.random.default_rng(int(self.declare_parameter("seed", 0).value))
        self.info = None
        self.create_subscription(CameraInfo, "/oak/left/camera_info", self.on_info, 10)
        self.create_subscription(Image, "/oak/left/depth_raw", self.on_depth, 5)
        self.pub = self.create_publisher(Image, "/oak/depth/image", 5)
        self.pub_info = self.create_publisher(CameraInfo, "/oak/depth/camera_info", 5)
        self.get_logger().info(f"OAK depth model: {self.min_range}-{self.max_range} m, "
                               f"{self.noise_px} px disparity noise, decimation {self.dec}")

    def on_info(self, msg: CameraInfo):
        self.info = msg

    def on_depth(self, msg: Image):
        if self.info is None:
            self.get_logger().warn("waiting for /oak/left/camera_info", throttle_duration_sec=5.0)
            return
        if msg.encoding != "32FC1":
            self.get_logger().error(f"expected 32FC1 depth, got {msg.encoding}", throttle_duration_sec=5.0)
            return
        dt = np.dtype(">f4" if msg.is_bigendian else "<f4")
        z = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // 4)[:, : msg.width]
        d = self.dec
        z = z[::d, ::d].astype(np.float32)  # copy
        fx = self.info.k[0]
        with np.errstate(invalid="ignore"):
            bad = ~np.isfinite(z) | (z < self.min_range) | (z > self.max_range)
        z[bad] = np.nan
        sigma = z * z * (self.noise_px / (fx * self.baseline))
        z += self.rng.standard_normal(z.shape).astype(np.float32) * sigma
        z[self.rng.random(z.shape) < self.dropout] = np.nan

        out = Image()
        out.header = msg.header
        out.height, out.width = z.shape
        out.encoding = "32FC1"
        out.is_bigendian = 0
        out.step = out.width * 4
        out.data = z.astype("<f4").tobytes()
        info = copy.deepcopy(self.info)
        info.header = msg.header
        info.width, info.height = out.width, out.height
        k = list(info.k)
        k[0], k[2], k[4], k[5] = k[0] / d, k[2] / d, k[4] / d, k[5] / d
        info.k = k
        p = list(info.p)
        p[0], p[2], p[3], p[5], p[6] = p[0] / d, p[2] / d, p[3] / d, p[5] / d, p[6] / d
        info.p = p
        info.binning_x = info.binning_y = 0
        self.pub.publish(out)
        self.pub_info.publish(info)


def main():
    rclpy.init()
    node = OakDepth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
