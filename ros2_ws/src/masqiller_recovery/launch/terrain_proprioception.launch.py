"""B5/D3 proprioception and stuck detection.

  ros2 launch masqiller_recovery terrain_proprioception.launch.py sim:=true [imu_topic:=/imu/data_filtered]

Needs /joint_states, /odometry/filtered (masqiller_navigation localization.launch.py), an IMU, TF; optional
/tof/*_cliff, /wheel_controller/commands, /motor_model/state (motor_model:=true in sim, current sense on the robot).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('masqiller_recovery'), 'config', 'terrain_proprioception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data',
                              description='/imu/data_filtered when the sim runs with sensor_noise (or on the robot)'),
        DeclareLaunchArgument('torque_source', default_value='auto', description='auto | motor | effort | none'),
        Node(package='masqiller_recovery', executable='terrain_proprioception.py', name='terrain_proprioception',
             output='screen',
             parameters=[cfg, {'use_sim_time': PythonExpression(["'", LaunchConfiguration('sim'), "' == 'true'"]),
                               'imu_topic': LaunchConfiguration('imu_topic'),
                               'torque_source': LaunchConfiguration('torque_source')}]),
    ])
