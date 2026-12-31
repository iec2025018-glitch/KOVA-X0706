"""Opt-in vibration (run BESIDE a spawned masqiller; nothing else changes).
  ros2 launch <this file> level:=medium mount_fn:=0 filter:=false notch:=false
Clean topics stay as they are; shaken copies appear on <topic>/vib, filtered IMU on <topic>/vib/filtered_vib."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as C

S = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'roboterrain')


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in
            (('level', 'medium'), ('mount_fn', '0.0'), ('filter', 'false'), ('notch', 'false'))]
    ros = ['--ros-args', '-p', 'use_sim_time:=true']
    return LaunchDescription(args + [
        ExecuteProcess(cmd=['python3', os.path.join(S, 'vibration_model.py')] + ros +
                       ['-p', ['level:=', C('level')], '-p', ['mount_fn:=', C('mount_fn')]], output='screen'),
        ExecuteProcess(cmd=['python3', os.path.join(S, 'vib_filter.py')] + ros + ['-p', ['notch:=', C('notch')]],
                       condition=IfCondition(C('filter')), output='screen'),
    ])
