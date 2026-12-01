"""Nav2 servers for VSLAM-only localisation (no AMCL): controller (MPPI), planner (Smac 2D),
behaviors, velocity smoother, BT navigator, and map_server for the prior street map."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    cfg = os.path.join(get_package_share_directory("ugv_sim"), "config")
    prior = LaunchConfiguration("prior_map").perform(context).lower() in ("true", "1", "yes")
    vslam = LaunchConfiguration("vslam").perform(context)
    files = [os.path.join(cfg, "nav2_params.yaml"), os.path.join(cfg, "robot_generated.yaml")]
    if not prior:
        files.append(os.path.join(cfg, "nav2_no_prior_map.yaml"))
    if vslam == "rtabmap":
        files.append(os.path.join(cfg, "nav2_rtabmap.yaml"))
    params = files + [{"use_sim_time": True}]
    to_smoother = [("cmd_vel", "cmd_vel_nav")]

    nodes, names = [], []
    if prior:
        map_yaml = LaunchConfiguration("map").perform(context)
        nodes.append(Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                          parameters=params + [{"yaml_filename": map_yaml}]))
        names.append("map_server")
    for pkg, exe, remaps in (
        ("nav2_controller", "controller_server", to_smoother),
        ("nav2_planner", "planner_server", []),
        ("nav2_behaviors", "behavior_server", to_smoother),
        ("nav2_velocity_smoother", "velocity_smoother", to_smoother + [("cmd_vel_smoothed", "cmd_vel")]),
        ("nav2_bt_navigator", "bt_navigator", []),   # last: it checks every action server exists
    ):
        nodes.append(Node(package=pkg, executable=exe, name=exe, output="screen", parameters=params,
                          remappings=remaps))
        names.append(exe)
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                      name="lifecycle_manager_navigation", output="screen",
                      parameters=params + [{"autostart": True, "node_names": names}]))
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory("ugv_sim")
    return LaunchDescription([
        DeclareLaunchArgument("prior_map", default_value="true"),
        DeclareLaunchArgument("vslam", default_value="cuvslam"),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "city_seed0.yaml")),
        OpaqueFunction(function=_setup),
    ])
