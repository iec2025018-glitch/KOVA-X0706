"""Decimated /clock bridge (opt-in replacement for the ros_gz_bridge /clock bridge).

  ros2 launch masqiller_sim_perf clock.launch.py rate:=200

gz-sim publishes /clock every physics step (1000 msgs per sim second at 1 ms); every rclpy node with use_sim_time
handles each one. rate:=200 forwards one message per 5 ms of sim time (rounded to whole physics steps), which cut
the masqiller demo stack's Python CPU per sim second by ~4x (rtf_work results). Timers of 10 ms or longer fire as
before; now() inside callbacks has the clock period as resolution. rate:=0 forwards every message.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rate', default_value='200.0', description='/clock messages per SIM second (0 = all)'),
        Node(package='masqiller_sim_perf', executable='clock_throttle', output='screen',
             parameters=[{'rate': LaunchConfiguration('rate')}]),
    ])
