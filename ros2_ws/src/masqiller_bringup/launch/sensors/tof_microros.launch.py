"""micro-ROS agent for the ESP32 sensor board: 12 x VL53L1X -> /tof/{fl,fr,bl,br}_{obstacle,cliff,side}
(sensor_msgs/LaserScan, frames tof_*_link, same layout as the sim) and optionally /imu/data.

Firmware outline: masqiller_hardware/firmware/sensor_board/. The agent is not packaged for Lyrical: build it
(docs/BRINGUP_LADDER.md) or set agent:=docker. Serial device: /dev/masq_sensors (udev rule), 921600 baud.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from _common import have, missing  # noqa: E402


def setup(context):
    dev = LaunchConfiguration('device').perform(context)
    baud = LaunchConfiguration('baud').perform(context)
    if LaunchConfiguration('agent').perform(context) == 'docker':
        return [ExecuteProcess(cmd=['docker', 'run', '--rm', '--net=host', f'--device={dev}', '-v', '/dev:/dev',
                                    'microros/micro-ros-agent:rolling', 'serial', '--dev', dev, '-b', baud],
                               output='screen')]
    if not have('micro_ros_agent'):
        return [missing('micro_ros_agent', 'build micro-ROS/micro-ros-agent from source (docs/BRINGUP_LADDER.md)')]
    return [Node(package='micro_ros_agent', executable='micro_ros_agent', output='screen',
                 arguments=['serial', '--dev', dev, '-b', baud])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/masq_sensors'),
        DeclareLaunchArgument('baud', default_value='921600'),
        DeclareLaunchArgument('agent', default_value='native', description='native | docker'),
        OpaqueFunction(function=setup)])
