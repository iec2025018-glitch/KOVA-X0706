"""All real-robot sensor drivers, remapped to the simulation's topics and URDF frames.

  /scan (laser_link)                  RPLIDAR A1M8      lidar_rplidar_a1.launch.py   (lidar:=rplidar_a1, default)
  /lidar/points (lidar_link)          Unitree L2        lidar_l2.launch.py           (lidar:=l2; replaced 11 Dec 2026)
  /camera/image_raw, /camera/camera_info, /camera/depth/image_raw, /camera/points (camera_optical_frame)
                                      RealSense D435i   realsense_d435i.launch.py
  /imu/data (imu_link)                IMU               imu.launch.py (imu_driver:=bno055 | esp32)
  /tof/{fl,fr,bl,br}_{obstacle,cliff,side} (tof_*_link)  12 x VL53L1X on the ESP32 sensor board (micro-ROS)
                                                    tof_microros.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.join(get_package_share_directory('masqiller_bringup'), 'launch', 'sensors')


def inc(name, flag, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, name)),
                                    condition=IfCondition(LaunchConfiguration(flag)),
                                    launch_arguments=(args or {}).items())


def lidar_is(*vals):
    # lidar:=rplidar_a1 (default; 'true' = the default lidar) | l2 | none ('false')
    return IfCondition(PythonExpression(["'", LaunchConfiguration('lidar'), "' in " + repr(vals)]))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='rplidar_a1', description='rplidar_a1 | l2 | none'),
        DeclareLaunchArgument('lidar_driver', default_value='auto', description='RPLIDAR driver: auto | rplidar_ros | sllidar_ros2'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('imu_driver', default_value='bno055'),
        DeclareLaunchArgument('tof', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'lidar_rplidar_a1.launch.py')),
                                 condition=lidar_is('rplidar_a1', 'true'),
                                 launch_arguments={'driver': LaunchConfiguration('lidar_driver')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'lidar_l2.launch.py')),
                                 condition=lidar_is('l2')),
        inc('realsense_d435i.launch.py', 'camera'),
        inc('imu.launch.py', 'imu', {'imu_driver': LaunchConfiguration('imu_driver')}),
        # the micro-ROS agent serves the ToF board (and the IMU when imu_driver:=esp32)
        inc('tof_microros.launch.py', 'tof'),
    ])
