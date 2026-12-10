"""Unitree 4D LiDAR L2 -> /lidar/points (sensor_msgs/PointCloud2, frame lidar_link), as in the sim bridge.

Driver: unitree_lidar_ros2 from https://github.com/unitreerobotics/unilidar_sdk2 (not packaged; build from source,
see docs/BRINGUP_LADDER.md). The driver lets us set topic and frame directly, so no relay is needed.
Parameters: config/sensors/lidar_l2.yaml.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from _common import have, missing  # noqa: E402


def generate_launch_description():
    if not have('unitree_lidar_ros2'):
        return LaunchDescription([missing('unitree_lidar_ros2', 'git clone https://github.com/unitreerobotics/'
                                          'unilidar_sdk2 (see docs/BRINGUP_LADDER.md)')])
    cfg = os.path.join(get_package_share_directory('masqiller_bringup'), 'config', 'sensors', 'lidar_l2.yaml')
    return LaunchDescription([
        Node(package='unitree_lidar_ros2', executable='unitree_lidar_ros2_node', name='unitree_lidar_ros2_node',
             output='screen', parameters=[cfg]),
    ])
