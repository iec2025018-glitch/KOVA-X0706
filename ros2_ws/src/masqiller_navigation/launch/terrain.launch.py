"""Roadmap B4/C2/C3: elevation map from the D435i depth + dynamic footprint publisher.

  ros2 launch masqiller_navigation terrain.launch.py sim:=true [elevation:=true] [footprint:=true]

elevation_mapper.py -> /elevation_map/cells (PointCloud2 of grid cells, frame odom) for the costmaps'
terrain_layer (masqiller_terrain_layer::TraversabilityLayer); footprint_publisher.py -> /local_costmap/footprint
and /global_costmap/footprint from the width joints. Parameters: config/sensors.yaml.
attitude_source:=gt|filtered|fused (default: env MASQILLER_ATTITUDE_SOURCE, else gt): roll/pitch topic for every IMU consumer, gt = /imu/data (Gazebo ground-truth orientation in sim), filtered = /imu/data_filtered (imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py); an explicit topic argument still wins.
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
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='gt | filtered | fused: roll/pitch source (sets the topic below when it is empty)'),
        DeclareLaunchArgument('attitude_topic', default_value='',
                              description='roll/pitch topic for the elevation map (empty = from attitude_source)'),
        Node(package=PKG, executable='elevation_mapper.py', name='elevation_mapper', output='screen',
             parameters=[cfg, sim, {'attitude_topic': PythonExpression(["'", LaunchConfiguration('attitude_topic'), "' or {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}.get('", LaunchConfiguration('attitude_source'), "', '/imu/data')"])}],
             condition=IfCondition(LaunchConfiguration('elevation'))),
        Node(package=PKG, executable='footprint_publisher.py', name='footprint_publisher', output='screen',
             parameters=[cfg, sim], condition=IfCondition(LaunchConfiguration('footprint'))),
    ])
