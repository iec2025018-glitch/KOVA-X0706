"""All real-robot sensor drivers, remapped to the simulation's topics and URDF frames.

  /lidar/points (lidar_link)          Unitree L2        lidar_l2.launch.py
  /camera/image_raw, /camera/camera_info, /camera/depth/image_raw, /camera/points (camera_optical_frame)
                                      RealSense D435i   realsense_d435i.launch.py
  /imu/data (imu_link)                IMU               imu.launch.py (imu_driver:=bno055 | esp32)
  /tof/{fl,fr,bl,br}_{obstacle,cliff} (tof_*_link)  8 x VL53L1X on the ESP32 sensor board (micro-ROS)
                                                    tof_microros.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.join(get_package_share_directory('masqiller_bringup'), 'launch', 'sensors')


def inc(name, flag, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, name)),
                                    condition=IfCondition(LaunchConfiguration(flag)),
                                    launch_arguments=(args or {}).items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('imu_driver', default_value='bno055'),
        DeclareLaunchArgument('tof', default_value='true'),
        inc('lidar_l2.launch.py', 'lidar'),
        inc('realsense_d435i.launch.py', 'camera'),
        inc('imu.launch.py', 'imu', {'imu_driver': LaunchConfiguration('imu_driver')}),
        # the micro-ROS agent serves the ToF board (and the IMU when imu_driver:=esp32)
        inc('tof_microros.launch.py', 'tof'),
    ])
