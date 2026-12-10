"""SLAMTEC RPLIDAR A1M8 -> /scan (sensor_msgs/LaserScan, frame laser_link), as the sim (masqiller_description lidar:=2d).

Driver (arg driver:=auto | rplidar_ros | sllidar_ros2; auto takes the first one installed):
  rplidar_ros  (ROS 2 branch, node rplidar_node)   sudo apt install ros-$ROS_DISTRO-rplidar-ros  (if released)
  sllidar_ros2 (node sllidar_node)                 git clone https://github.com/Slamtec/sllidar_ros2 into ~/ros2_ws/src
Parameters: config/sensors/lidar_rplidar_a1.yaml (serial /dev/ttyUSB0 @ 115200, frame laser_link, angle_compensate,
scan_mode Standard). Unlike the other sensor launches this one FAILS (raises) when no driver is installed: the A1M8
is the only lidar of the robot, so a silently missing /scan must not happen.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from _common import have  # noqa: E402

DRIVERS = {'rplidar_ros': 'rplidar_node', 'sllidar_ros2': 'sllidar_node'}


def setup(context):
    want = LaunchConfiguration('driver').perform(context)
    if want not in ('auto', *DRIVERS):
        raise RuntimeError(f'[masqiller_bringup] lidar_rplidar_a1: driver:={want!r} (auto | rplidar_ros | sllidar_ros2)')
    cands = list(DRIVERS) if want == 'auto' else [want]
    pkg = next((p for p in cands if have(p)), None)
    if pkg is None:
        raise RuntimeError(
            '[masqiller_bringup] lidar_rplidar_a1: no RPLIDAR driver installed (' + ' / '.join(cands) + '). Install '
            'ros-$ROS_DISTRO-rplidar-ros, or clone https://github.com/Slamtec/sllidar_ros2 into ~/ros2_ws/src and '
            'colcon build it; or start the robot with lidar:=l2 / lidar:=none.')
    cfg = os.path.join(get_package_share_directory('masqiller_bringup'), 'config', 'sensors', 'lidar_rplidar_a1.yaml')
    port = LaunchConfiguration('serial_port').perform(context)
    extra = {'serial_port': port} if port else {}
    return [Node(package=pkg, executable=DRIVERS[pkg], name=DRIVERS[pkg], output='screen',
                 parameters=[cfg, extra], remappings=[('scan', '/scan')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='auto', description='auto | rplidar_ros | sllidar_ros2'),
        DeclareLaunchArgument('serial_port', default_value='', description='override config serial_port (e.g. /dev/rplidar)'),
        OpaqueFunction(function=setup),
    ])
