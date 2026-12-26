"""ros2 launch masqiller_kerb_climb kerb_climb.launch.py [sim:=true] [depth_info_topic:=/camera/camera_info for the real D435i]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    L = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'), DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('depth_info_topic', default_value='/camera/depth/camera_info'),
        Node(package='masqiller_kerb_climb', executable='kerb_climb_node.py', name='kerb_climb', output='screen',
             parameters=[{'use_sim_time': ParameterValue(L('sim'), value_type=bool), 'imu_topic': L('imu_topic'), 'depth_info_topic': L('depth_info_topic')}])])
