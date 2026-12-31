"""B5/D3 proprioception and stuck detection.

  ros2 launch masqiller_recovery terrain_proprioception.launch.py sim:=true [imu_topic:=/imu/data_filtered]

Needs /joint_states, /odometry/filtered (masqiller_navigation localization.launch.py), an IMU, TF; optional
/tof/*_cliff, /wheel_controller/commands, /motor_model/state (motor_model:=true in sim, current sense on the robot).
attitude_source:=gt|filtered|fused (default: env MASQILLER_ATTITUDE_SOURCE, else gt): roll/pitch topic for every IMU consumer, gt = /imu/data (Gazebo ground-truth orientation in sim), filtered = /imu/data_filtered (imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py); an explicit topic argument still wins.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# drive_motor:=555 (31 Dec 2026): GM37-555PM 1:19 numbers in place of the 520 defaults of terrain_proprioception.py
# (kout = Ko 0.445 x eta 0.516; stall torque at the 6.5 A firmware limit). Datasheet, unbenched.
MOTOR_555 = dict(current_kout=0.2294, current_i0=0.25, current_stall_torque=1.43, enc_cpr=836.0)


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('masqiller_recovery'), 'config', 'terrain_proprioception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='gt | filtered | fused: roll/pitch source (sets the topic below when it is empty)'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='IMU topic (empty = from attitude_source; /imu/data_filtered with sensor noise / robot)'),
        DeclareLaunchArgument('torque_source', default_value='auto', description='auto | motor | effort | none'),
        DeclareLaunchArgument('drive_motor', default_value='', description="'' = 555 in sim, JGB37-520 on the robot | 555 | 520"),
        OpaqueFunction(function=lambda context: [
        Node(package='masqiller_recovery', executable='terrain_proprioception.py', name='terrain_proprioception',
             output='screen',
             parameters=[cfg, {'use_sim_time': PythonExpression(["'", LaunchConfiguration('sim'), "' == 'true'"]),
                               'imu_topic': PythonExpression(["'", LaunchConfiguration('imu_topic'), "' or {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}.get('", LaunchConfiguration('attitude_source'), "', '/imu/data')"]),
                               'torque_source': LaunchConfiguration('torque_source')}]
             + ([MOTOR_555] if LaunchConfiguration('drive_motor').perform(context) == '555'
                or (LaunchConfiguration('drive_motor').perform(context) == ''      # 1 Jan 2027: the sim drives the 555
                    and LaunchConfiguration('sim').perform(context) == 'true') else []))]),
    ])
