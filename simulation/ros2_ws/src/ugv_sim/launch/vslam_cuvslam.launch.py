"""Isaac ROS Visual SLAM (cuVSLAM) on the OAK-D Lite stereo pair -> TF map -> odom -> base_footprint."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_sim"), "config", "cuvslam.yaml")
    vslam = ComposableNode(
        package="isaac_ros_visual_slam",
        plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
        name="visual_slam_node",
        parameters=[params],
        remappings=[
            ("visual_slam/image_0", "/oak/left/image_rect"),
            ("visual_slam/camera_info_0", "/oak/left/camera_info"),
            ("visual_slam/image_1", "/oak/right/image_rect"),
            ("visual_slam/camera_info_1", "/oak/right/camera_info"),
            ("visual_slam/imu", "/oak/imu"),
        ],
    )
    return LaunchDescription([
        ComposableNodeContainer(
            name="visual_slam_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", composable_node_descriptions=[vslam],
            parameters=[{"use_sim_time": True}], output="screen"),
    ])
