"""Opt-in draw-wire width sensor (not part of any other launch). sim:=true also starts the simulated sensor.
To let a fault actually hold the width, remap the driver: /track_width_offset:=/track_width_offset_checked."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node


def generate_launch_description():
    t = {'use_sim_time': C('sim')}
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        Node(package='masqiller_description', executable='width_sensor_sim.py', parameters=[t],
             condition=IfCondition(C('sim')), output='screen'),
        Node(package='masqiller_description', executable='width_check.py', parameters=[t], output='screen'),
    ])
