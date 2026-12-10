"""Roadmap B4/C2/C3: elevation map from the D435i depth + dynamic footprint publisher.

  ros2 launch masqiller_navigation terrain.launch.py sim:=true [elevation:=true] [footprint:=true]

elevation_mapper.py -> /elevation_map/cells (PointCloud2 of grid cells, frame odom) for the costmaps'
terrain_layer (masqiller_terrain_layer::TraversabilityLayer); footprint_publisher.py -> /local_costmap/footprint
and /global_costmap/footprint from the width joints. Parameters: config/sensors.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PKG = 'masqiller_navigation'


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'sensors.yaml')
    sim = {'use_sim_time': PythonExpression(["'", LaunchConfiguration('sim'), "' == 'true'"])}
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: use_sim_time'),
        DeclareLaunchArgument('elevation', default_value='true', description='run elevation_mapper.py'),
        DeclareLaunchArgument('footprint', default_value='true', description='run footprint_publisher.py'),
        DeclareLaunchArgument('attitude_topic', default_value='/imu/data',
                              description='roll/pitch source for the elevation map (/imu/data_filtered on the robot)'),
        Node(package=PKG, executable='elevation_mapper.py', name='elevation_mapper', output='screen',
             parameters=[cfg, sim, {'attitude_topic': LaunchConfiguration('attitude_topic')}],
             condition=IfCondition(LaunchConfiguration('elevation'))),
        Node(package=PKG, executable='footprint_publisher.py', name='footprint_publisher', output='screen',
             parameters=[cfg, sim], condition=IfCondition(LaunchConfiguration('footprint'))),
    ])
