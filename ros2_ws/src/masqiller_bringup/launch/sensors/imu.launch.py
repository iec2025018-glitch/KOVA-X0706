"""IMU -> /imu/data (sensor_msgs/Imu WITH orientation, frame imu_link), as the sim's gz IMU on imu_link.

The description does not name the IMU chip: imu_link is the 20 x 20 x 5 mm board 'IMU:1' in the under-tray
(base_link z -49.5 mm, on the centreline). Assumption until the part is confirmed:

  imu_driver:=bno055  Bosch BNO055 breakout on a USB-UART (or the SBC's I2C), driver ros-lyrical-bno055 (apt).
                      On-chip fusion gives the orientation the sim IMU provides (corner_leveler, EKF). IMU mode
                      (no magnetometer: the drive motors are 0.1-0.2 m away).
  imu_driver:=esp32   any IMU wired to the ESP32 sensor board (firmware/sensor_board), published by micro-ROS as
                      /imu/data directly; nothing to start here (the agent runs in tof_microros.launch.py).

Either way the message must carry orientation, angular_velocity, linear_acceleration and covariances, in imu_link
(x forward, y left, z up: mount the board with its axes along the robot's, or set the BNO055 axis remap).
If a raw-only IMU is used, add imu_filter_madgwick (ros-lyrical-imu-filter-madgwick): /imu/data_raw -> /imu/data.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from _common import have, missing  # noqa: E402


def setup(context):
    drv = LaunchConfiguration('imu_driver').perform(context)
    if drv == 'esp32':
        return [LogInfo(msg='[masqiller_bringup] IMU: published by the ESP32 sensor board (micro-ROS) on /imu/data')]
    if drv != 'bno055':
        return [LogInfo(msg=f'[masqiller_bringup] unknown imu_driver {drv!r} (bno055 | esp32): no IMU started')]
    if not have('bno055'):
        return [missing('bno055', 'sudo apt install ros-lyrical-bno055')]
    cfg = os.path.join(get_package_share_directory('masqiller_bringup'), 'config', 'sensors', 'imu_bno055.yaml')
    return [Node(package='bno055', executable='bno055', name='bno055', output='screen', parameters=[cfg],
                 remappings=[('bno055/imu', '/imu/data'), ('bno055/imu_raw', '/imu/data_raw'),
                             ('bno055/mag', '/imu/mag'), ('bno055/temp', '/imu/temp'),
                             ('bno055/calib_status', '/imu/calib_status')])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('imu_driver', default_value='bno055'),
                              OpaqueFunction(function=setup)])
