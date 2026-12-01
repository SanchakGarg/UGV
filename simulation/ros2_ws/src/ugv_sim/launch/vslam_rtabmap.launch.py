"""RTAB-Map stereo (fallback when Isaac ROS isn't installed): stereo_odometry publishes
odom -> base_footprint (/rtabmap/odom), rtabmap publishes map -> odom with loop closure."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    p = {
        "use_sim_time": True, "frame_id": "base_footprint", "odom_frame_id": "odom", "map_frame_id": "map",
        "subscribe_stereo": True, "subscribe_depth": False, "subscribe_rgb": False, "subscribe_odom_info": True,
        "approx_sync": True, "approx_sync_max_interval": 0.01, "sync_queue_size": 10, "topic_queue_size": 10, "publish_tf": True,
        "wait_for_transform": 0.2,
        "Rtabmap/ImagesAlreadyRectified": "true", "Reg/Force3DoF": "true", "Odom/Holonomic": "false",
        "Odom/Strategy": "0", "Odom/ResetCountdown": "1", "GFTT/MinDistance": "7", "Vis/MinInliers": "15",
        "RGBD/CreateOccupancyGrid": "true", "Grid/Sensor": "1", "Grid/3D": "false", "Grid/RayTracing": "true",
        "Grid/CellSize": "0.05", "Grid/RangeMax": "5.0", "Grid/NormalsSegmentation": "false",
        "Grid/MaxGroundHeight": "0.05", "Grid/MaxObstacleHeight": "0.8", "Optimizer/GravitySigma": "0",
    }
    r = [("left/image_rect", "/oak/left/image_rect"), ("right/image_rect", "/oak/right/image_rect"),
         ("left/camera_info", "/oak/left/camera_info"), ("right/camera_info", "/oak/right/camera_info"),
         ("odom", "/rtabmap/odom")]
    return LaunchDescription([
        Node(package="rtabmap_odom", executable="stereo_odometry", namespace="rtabmap", output="screen",
             parameters=[p], remappings=r),
        # its occupancy grid stays on /rtabmap/map; /map is the prior street map from map_server
        Node(package="rtabmap_slam", executable="rtabmap", namespace="rtabmap", output="screen",
             parameters=[p], remappings=r, arguments=["-d"]),  # -d: start with a fresh database
    ])
