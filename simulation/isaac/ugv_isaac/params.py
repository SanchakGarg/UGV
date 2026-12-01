"""Load config/robot.yaml and config/world.yaml into typed objects with derived values.

Plain Python (no Isaac, no numpy), so the URDF generator and the preview tools share it.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

SIM_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CONFIG_DIR = os.path.join(SIM_ROOT, "config")
CACHE_DIR = os.path.join(SIM_ROOT, ".cache")
ROS_PKG_DIR = os.path.join(SIM_ROOT, "ros2_ws", "src", "ugv_sim")

# Frame / joint names shared by the sim, the URDF and the ROS launch files.
BASE_FOOTPRINT = "base_footprint"
BASE_LINK = "base_link"
OAK_FRAME = "oak"
LEFT_OPTICAL = "oak_left_camera_optical_frame"
RIGHT_OPTICAL = "oak_right_camera_optical_frame"
IMU_FRAME = "oak_imu_frame"
WHEELS = ("fl", "fr", "rl", "rr")  # front-left, front-right, rear-left, rear-right


def wheel_joint(name: str) -> str:
    return f"wheel_{name}_joint"


def wheel_link(name: str) -> str:
    return f"wheel_{name}"


# --------------------------------------------------------------------------------------------- yaml
def _load_yaml(path: str) -> dict:
    try:
        import yaml  # PyYAML; present on most systems and in Isaac Sim
        with open(path) as f:
            return yaml.safe_load(f)
    except ImportError:
        with open(path) as f:
            return _mini_yaml(f.read())


def _scalar(s: str):
    s = s.strip()
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        return [_scalar(x) for x in inner.split(",")] if inner else []
    if s in ("true", "True"):
        return True
    if s in ("false", "False"):
        return False
    if s in ("null", "~", ""):
        return None
    try:
        return int(s)
    except ValueError:
        pass
    try:
        return float(s)
    except ValueError:
        return s.strip("'\"")


def _mini_yaml(text: str) -> dict:
    """Fallback for the subset used by our config files: nested block maps, scalars, flow lists."""
    root: dict = {}
    stack = [(-1, root)]
    for raw in text.splitlines():
        line = raw.split(" #")[0].rstrip() if not raw.lstrip().startswith("#") else ""
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        key, _, value = line.strip().partition(":")
        while stack[-1][0] >= indent:
            stack.pop()
        parent = stack[-1][1]
        if value.strip() == "":
            parent[key] = {}
            stack.append((indent, parent[key]))
        else:
            parent[key] = _scalar(value)
    return root


# --------------------------------------------------------------------------------------------- robot
@dataclass
class Camera:
    body_size: tuple          # (depth x, width y, height z)
    pitch_down: float         # rad
    baseline: float
    width: int
    height: int
    hfov: float               # rad
    fps: float
    depth: dict
    body_center: tuple        # in base_footprint frame
    focal_length: float = 1.93  # USD focalLength; only the ratio to the aperture matters

    @property
    def fx(self) -> float:
        return (self.width / 2.0) / math.tan(self.hfov / 2.0)

    @property
    def vfov(self) -> float:
        return 2.0 * math.atan((self.height / 2.0) / self.fx)

    @property
    def horizontal_aperture(self) -> float:
        return 2.0 * self.focal_length * math.tan(self.hfov / 2.0)

    @property
    def vertical_aperture(self) -> float:  # square pixels
        return self.horizontal_aperture * self.height / self.width

    def lens_offset(self, side: str) -> tuple:
        """Optical centre of the left/right camera in the oak body frame (2 mm in front of the front
        face, +/- B/2). The sim cameras and the URDF optical frames both use this."""
        y = self.baseline / 2.0 if side == "left" else -self.baseline / 2.0
        return (self.body_size[0] / 2.0 + 0.002, y, 0.0)

    def lens_position(self, side: str) -> tuple:
        """Optical centre in base_footprint frame, including the body pitch."""
        ox, oy, oz = self.lens_offset(side)
        p = self.pitch_down
        # rotation about +y by pitch_down: x -> (cos, 0, -sin)
        rx = ox * math.cos(p) + oz * math.sin(p)
        rz = -ox * math.sin(p) + oz * math.cos(p)
        cx, cy, cz = self.body_center
        return (cx + rx, cy + oy, cz + rz)


@dataclass
class Robot:
    length: float
    width: float
    height: float
    clearance: float
    mass: float
    wheel_radius: float
    wheel_width: float
    wheel_mass: float
    wheel_x: float
    wheel_y: float
    friction_static: float
    friction_dynamic: float
    drive_damping: float
    max_torque: float
    skid_track_factor: float
    camera: Camera
    imu_enabled: bool
    max_linear_speed: float
    max_angular_speed: float

    @property
    def chassis_center_z(self) -> float:
        return self.clearance + self.height / 2.0

    @property
    def track(self) -> float:
        return 2.0 * self.wheel_y

    @property
    def effective_track(self) -> float:
        return self.track * self.skid_track_factor

    @property
    def overall_width(self) -> float:
        return 2.0 * self.wheel_y + self.wheel_width

    @property
    def overall_length(self) -> float:
        return max(self.length, 2.0 * (self.wheel_x + self.wheel_radius))

    def wheel_position(self, name: str) -> tuple:
        """Wheel centre in base_footprint frame."""
        x = self.wheel_x if name[0] == "f" else -self.wheel_x
        y = self.wheel_y if name[1] == "l" else -self.wheel_y
        return (x, y, self.wheel_radius)

    @property
    def imu_position(self) -> tuple:
        return self.camera.body_center


def load_robot(path: str | None = None) -> Robot:
    c = _load_yaml(path or os.path.join(CONFIG_DIR, "robot.yaml"))
    ch, wh, cam, lim = c["chassis"], c["wheels"], c["camera"], c["limits"]
    radius = wh["diameter"] / 2.0
    wheel_y = ch["width"] / 2.0 + wh["side_gap"] + wh["width"] / 2.0
    body = tuple(float(v) for v in cam["body_size"])
    if cam.get("mount", "front_top") != "front_top":
        raise ValueError("camera.mount: only 'front_top' is implemented")
    body_center = (ch["length"] / 2.0 - body[0] / 2.0, 0.0,
                   ch["ground_clearance"] + ch["height"] + body[2] / 2.0)
    camera = Camera(
        body_size=body,
        pitch_down=math.radians(float(cam.get("pitch_down_deg", 0.0))),
        baseline=float(cam["baseline"]),
        width=int(cam["width"]),
        height=int(cam["height"]),
        hfov=math.radians(float(cam["hfov_deg"])),
        fps=float(cam["fps"]),
        depth=dict(cam["depth"]),
        body_center=body_center,
    )
    return Robot(
        length=ch["length"], width=ch["width"], height=ch["height"],
        clearance=ch["ground_clearance"], mass=ch["mass"],
        wheel_radius=radius, wheel_width=wh["width"], wheel_mass=wh["mass"],
        wheel_x=wh["x_offset"], wheel_y=wheel_y,
        friction_static=wh["friction_static"], friction_dynamic=wh["friction_dynamic"],
        drive_damping=wh["drive_damping"], max_torque=wh["max_torque"],
        skid_track_factor=wh["skid_track_factor"],
        camera=camera,
        imu_enabled=bool(c.get("imu", {}).get("enabled", True)),
        max_linear_speed=lim["max_linear_speed"], max_angular_speed=lim["max_angular_speed"],
    )


# --------------------------------------------------------------------------------------------- world
@dataclass
class World:
    seed: int
    city: dict
    traffic: dict
    pedestrians: dict
    spawn: tuple              # x, y, yaw_deg
    goal: tuple               # x, y, yaw_deg (world frame)
    lighting: dict
    sim: dict = field(default_factory=dict)

    def goal_in_map(self) -> tuple:
        """Goal in the VSLAM map frame (= the robot's start pose; spawn yaw is 0)."""
        return (self.goal[0] - self.spawn[0], self.goal[1] - self.spawn[1], self.goal[2])


def load_world(path: str | None = None, seed: int | None = None) -> World:
    c = _load_yaml(path or os.path.join(CONFIG_DIR, "world.yaml"))
    w = World(
        seed=int(c["seed"] if seed is None else seed),
        city=dict(c["city"]), traffic=dict(c["traffic"]), pedestrians=dict(c["pedestrians"]),
        spawn=tuple(float(v) for v in c["spawn"]), goal=tuple(float(v) for v in c["goal"]),
        lighting=dict(c["lighting"]), sim=dict(c["sim"]),
    )
    if abs(w.spawn[2]) > 1e-9:
        raise ValueError("world.yaml spawn yaw must be 0 (the prior map is exported axis-aligned)")
    s = w.sim
    if s["physics_hz"] % s["loop_hz"]:
        raise ValueError("world.yaml sim: physics_hz must be a multiple of loop_hz")
    return w
