"""Terrain classifier on the D435i colour camera (and, if wanted, the rear camera) + optional felt-terrain logger.

  ros2 launch masqiller_perception terrain_perception.launch.py                       # front, RGB model
  ros2 launch masqiller_perception terrain_perception.launch.py depth:=true           # + depth roughness
  ros2 launch masqiller_perception terrain_perception.launch.py rear:=true            # + /camera_rear/image_raw
  ros2 launch masqiller_perception terrain_perception.launch.py feel_log:=true        # + Stage E2 logger
On the real D435i use depth_topic:=/camera/aligned_depth_to_color/image_raw depth_aligned:=true.
open_set:=false restores the closed-set labels (no obstacle / unknown, no smoothing). attitude_source also levels the classifier geometry.
attitude_source:=gt|filtered|fused (default: env MASQILLER_ATTITUDE_SOURCE, else gt): roll/pitch topic for every IMU consumer, gt = /imu/data (Gazebo ground-truth orientation in sim), filtered = /imu/data_filtered (imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py); an explicit topic argument still wins.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    A = LaunchConfiguration
    use_sim = {'use_sim_time': A('use_sim_time')}
    ATT = PythonExpression(["'", A('imu_topic'), "' or {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}.get('", A('attitude_source'), "', '/imu/data')"])
    front = Node(package='masqiller_perception', executable='terrain_node', name='terrain_classifier', output='screen',
                 parameters=[use_sim, {
                     'image_topic': A('image_topic'), 'camera_info_topic': A('camera_info_topic'),
                     'depth_topic': PythonExpression(["'", A('depth_topic'), "' if '", A('depth'), "' == 'true' else ''"]),
                     'depth_aligned': A('depth_aligned'), 'mu_source': A('mu_source'), 'max_rate': A('max_rate'),
                     'prefix': '/perception', 'open_set': A('open_set'), 'geom_depth_topic': A('geom_depth_topic'),
                     'attitude_topic': ATT}])
    rear = Node(package='masqiller_perception', executable='terrain_node', name='terrain_classifier_rear',
                output='screen', condition=IfCondition(A('rear')),
                parameters=[use_sim, {
                    'image_topic': A('rear_image_topic'), 'camera_info_topic': A('rear_camera_info_topic'),
                    'mu_source': A('mu_source'), 'max_rate': A('max_rate'), 'prefix': '/perception/rear',
                    'open_set': A('open_set'), 'geom_depth_topic': '', 'attitude_topic': ATT,
                    # looks backwards: grid and corridor behind the robot (x < 0)
                    'grid_x_min': -3.0, 'grid_x_max': -0.5, 'corridor_x_min': -2.0, 'corridor_x_max': -0.5}])
    feel = Node(package='masqiller_perception', executable='feel_logger', name='feel_logger', output='screen',
                condition=IfCondition(A('feel_log')),
                parameters=[use_sim, {'odom_topic': A('odom_topic'), 'imu_topic': PythonExpression(["'", LaunchConfiguration('imu_topic'), "' or {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}.get('", LaunchConfiguration('attitude_source'), "', '/imu/data')"])}])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('depth', default_value='false'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('depth_aligned', default_value='false'),
        DeclareLaunchArgument('mu_source', default_value='preset', description='preset (A6 grip presets) | sim (Yosemite world mu)'),
        DeclareLaunchArgument('max_rate', default_value='5.0',
                              description='Hz of classified frames (camfix: 5 Hz; 0.1 m of travel per frame at 0.5 m/s, halves the CPU)'),
        DeclareLaunchArgument('rear', default_value='false'),
        DeclareLaunchArgument('open_set', default_value='true',
                              description='camfix: obstacle (depth) + unknown (OOD) + smoothing/trust; false = old closed-set labels'),
        DeclareLaunchArgument('geom_depth_topic', default_value='/camera/depth/image_raw',
                              description='depth for the obstacle geometry (real D435i: /camera/aligned_depth_to_color/image_raw + depth_aligned:=true)'),
        DeclareLaunchArgument('rear_image_topic', default_value='/camera_rear/image_raw'),
        DeclareLaunchArgument('rear_camera_info_topic', default_value='/camera_rear/camera_info'),
        DeclareLaunchArgument('feel_log', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='gt | filtered | fused: roll/pitch source (sets the topic below when it is empty)'),
        DeclareLaunchArgument('imu_topic', default_value='', description='feel_logger IMU (empty = from attitude_source)'),
        front, rear, feel,
    ])
