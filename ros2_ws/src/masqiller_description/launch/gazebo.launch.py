"""Gazebo Harmonic simulation of the masqiller rover (ROS 2 Jazzy).

ros2 launch masqiller_description gazebo.launch.py
ros2 launch masqiller_description gazebo.launch.py on_platform:=true      # start on the 250 mm platform (cliff test)
ros2 launch masqiller_description gazebo.launch.py rigid_suspension:=true # if your gz-physics ignores joint springs

Drive it:  ros2 run teleop_twist_keyboard teleop_twist_keyboard     (cmd_vel -> swerve_driver)
Ride height: ros2 topic pub --once /ride_height std_msgs/msg/Float64 "{data: 0.06}"
Track width: ros2 topic pub --once /track_width_offset std_msgs/msg/Float64 "{data: 0.08}"
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def dds_profile_actions(tag):
    """Fast DDS large-data profile, the sim default (swerve_sim_env launch/masq_dds.py; no-op without swerve_sim_env)"""
    try:
        import importlib.util
        p = os.path.join(get_package_share_directory('swerve_sim_env'), 'launch', 'masq_dds.py')
        spec = importlib.util.spec_from_file_location('masq_dds', p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod.actions(tag)
    except Exception:  # noqa: BLE001
        return []


def generate_launch_description():
    share = get_package_share_directory('masqiller_description')
    xacro_file = os.path.join(share, 'urdf', 'masqiller.urdf.xacro')
    world = LaunchConfiguration('world')
    rigid = LaunchConfiguration('rigid_suspension')
    on_platform = LaunchConfiguration('on_platform')

    description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=true', ' rigid_suspension:=', rigid]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 3 ', world], 'on_exit_shutdown': 'true'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': description, 'use_sim_time': True}])

    spawn_floor = Node(package='ros_gz_sim', executable='create', output='screen', condition=UnlessCondition(on_platform),
                       arguments=['-topic', 'robot_description', '-name', 'masqiller', '-x', '0', '-y', '0', '-z', '0.02'])
    spawn_platform = Node(package='ros_gz_sim', executable='create', output='screen', condition=IfCondition(on_platform),
                          arguments=['-topic', 'robot_description', '-name', 'masqiller', '-x', '-2.6', '-y', '0', '-z', '0.27'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(share, 'config', 'gz_bridge.yaml'), 'use_sim_time': True}])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', arguments=[name, '--controller-manager', '/controller_manager'])

    jsb = spawner('joint_state_broadcaster')
    others = [spawner(n) for n in ('width_controller', 'lift_controller', 'steering_controller', 'wheel_controller')]

    driver = Node(package='masqiller_description', executable='swerve_driver.py', output='screen',
                  parameters=[{'use_sim_time': True}])

    return LaunchDescription(dds_profile_actions('gazebo') + [
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'masqiller_test.sdf')),
        DeclareLaunchArgument('rigid_suspension', default_value='false'),
        DeclareLaunchArgument('on_platform', default_value='false'),
        # lets Gazebo resolve package://masqiller_description/... mesh URIs
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        gz, rsp, spawn_floor, spawn_platform, bridge, jsb,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=others + [driver])),
    ])
