"""Everything on the ROS side of the sim (what would run on the Jetson Orin Nano):

  robot_state_publisher (URDF)       oak_depth -> depth_image_proc -> /oak/points
  VSLAM (cuVSLAM or RTAB-Map)        Nav2 (prior street map + camera obstacles)        RViz / Rerun

    ros2 launch ugv_sim bringup.launch.py
    ros2 launch ugv_sim bringup.launch.py vslam:=rtabmap prior_map:=false rviz:=false
    ros2 launch ugv_sim bringup.launch.py rerun:=true      # Rerun viewer must already be running
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    pkg = get_package_share_directory("ugv_sim")
    cfg = os.path.join(pkg, "config")
    with open(os.path.join(pkg, "urdf", "ugv.urdf")) as f:
        urdf = f.read()
    sim_time = {"use_sim_time": True}

    def include(name, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, "launch", name)),
                                        launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("vslam", default_value="cuvslam", choices=["cuvslam", "rtabmap"],
                              description="cuvslam = Isaac ROS Visual SLAM (GPU), rtabmap = RTAB-Map (CPU)"),
        DeclareLaunchArgument("prior_map", default_value="true",
                              description="give Nav2 the building-footprint map (false = explore with no map)"),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "city_seed0.yaml"),
                              description="prior map yaml (run_sim.py prints the one for its seed)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rerun", default_value="false",
                              description="stream to a Rerun viewer (pip install rerun-sdk; start `rerun` first)"),
        DeclareLaunchArgument("rerun_url", default_value="rerun+http://127.0.0.1:9876/proxy"),
        DeclareLaunchArgument("rerun_python", default_value="python3",
                              description="python with rerun-sdk installed, e.g. ~/rerun_venv/bin/python"),
        DeclareLaunchArgument("nav2_delay", default_value="8.0",
                              description="seconds to let VSLAM initialise before starting Nav2"),

        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, **sim_time}]),
        # ground truth is published in frame gt_start (= ideal map) so RViz can overlay it on VSLAM
        Node(package="tf2_ros", executable="static_transform_publisher", name="gt_start_tf",
             arguments=["--frame-id", "map", "--child-frame-id", "gt_start"], parameters=[sim_time]),

        Node(package="ugv_sim", executable="oak_depth", name="oak_depth", output="screen",
             parameters=[os.path.join(cfg, "robot_generated.yaml"), sim_time]),
        ComposableNodeContainer(
            name="depth_container", namespace="", package="rclcpp_components", executable="component_container",
            parameters=[sim_time], output="screen",
            composable_node_descriptions=[ComposableNode(
                package="depth_image_proc", plugin="depth_image_proc::PointCloudXyzNode", name="point_cloud_xyz",
                parameters=[{"queue_size": 5, **sim_time}],
                # camera_info is found next to the image: /oak/depth/camera_info
                remappings=[("image_rect", "/oak/depth/image"), ("points", "/oak/points")])]),

        GroupAction([include("vslam_cuvslam.launch.py")], condition=LaunchConfigurationEquals("vslam", "cuvslam")),
        GroupAction([include("vslam_rtabmap.launch.py")], condition=LaunchConfigurationEquals("vslam", "rtabmap")),

        TimerAction(period=LaunchConfiguration("nav2_delay"), actions=[include(
            "nav2.launch.py", prior_map=LaunchConfiguration("prior_map"), vslam=LaunchConfiguration("vslam"),
            map=LaunchConfiguration("map"))]),

        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(cfg, "ugv.rviz")],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration("rviz")), output="log"),
        Node(package="ugv_sim", executable="rerun_bridge", name="rerun_bridge", output="screen",
             prefix=[LaunchConfiguration("rerun_python"), " "],
             parameters=[{"connect": LaunchConfiguration("rerun_url"), **sim_time}],
             condition=IfCondition(LaunchConfiguration("rerun"))),
    ])
