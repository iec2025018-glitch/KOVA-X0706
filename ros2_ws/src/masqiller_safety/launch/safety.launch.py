"""masqiller safety layer.

  ros2 launch masqiller_safety safety.launch.py sim:=true      # + teensy_sim.py (board heartbeat stand-in)
  ros2 launch masqiller_safety safety.launch.py sim:=false     # real robot: heartbeat from masqiller_hardware

swerve_driver must run with speed_scale_topic:=/safety/speed_scale for the speed limits and the dead man
(spawn_masqiller.launch.py safety:=true / bringup.launch.py safety:=true do that).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('masqiller_safety'), 'config', 'safety.yaml')
    sim = LaunchConfiguration('sim')
    use_sim = {'use_sim_time': PythonExpression(["'", sim, "' == 'true'"])}
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('teensy_sim', default_value=sim, description='start teensy_sim.py (default: = sim)'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
        Node(package='masqiller_safety', executable='safety_supervisor.py', name='safety_supervisor', output='screen',
             parameters=[cfg, use_sim, {'cmd_topic': LaunchConfiguration('cmd_topic')}]),
        Node(package='masqiller_safety', executable='teensy_sim.py', name='teensy_sim', output='screen',
             parameters=[use_sim], condition=IfCondition(LaunchConfiguration('teensy_sim'))),
    ])
