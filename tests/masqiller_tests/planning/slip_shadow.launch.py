"""Shadow localisation stack for the slip diagnosis (SLIP_LOCALISATION_12DEC.md). Test only: nothing here feeds Nav2.

Runs next to the default localization (ekf.yaml, /odometry/filtered + TF, unchanged), reading the same sensors:
  slip_odometry   -> /odom_slip        (imu /imu/data_unbiased: the bias-removed single IMU the default EKF uses)
  visual_odometry -> /visual_odom      (D435i colour + depth, gyro prior from /imu/data_unbiased)
  lidar_odometry  -> /lidar_odom       (2D /scan; frame 'odom', seeded from /odometry/sh_fused as in production)
  EKFs (publish_tf false), outputs /odometry/<name>:
    sh_vis    /odom_slip + /visual_odom + gyro   (= fused_sources:=slip,visual)
    sh_fused  /odom_slip + /lidar_odom + /visual_odom + gyro   (= localization_mode:=fused)
args: shadow_ekfs (comma list, default sh_vis,sh_fused; empty = sources only)
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

sys.path.insert(0, os.path.join(get_package_share_directory('masqiller_localization'), 'launch'))
import fused_localization  # noqa: E402

IMU = '/imu/data_unbiased'
VARIANTS = {'sh_vis': ['slip', 'visual'], 'sh_fused': ['slip', 'lidar', 'visual']}


def setup(context):
    st = {'use_sim_time': True}
    cfg = os.path.join(get_package_share_directory('masqiller_localization'), 'config', 'localization_sources.yaml')
    want = [v for v in LaunchConfiguration('shadow_ekfs').perform(context).split(',') if v.strip()]
    nodes = [
        Node(package='masqiller_localization', executable='slip_odometry.py', name='slip_odometry', output='screen',
             parameters=[cfg, st, {'imu_topic': IMU, 'attitude_topic': ''}]),
        Node(package='masqiller_localization', executable='visual_odometry.py', name='visual_odometry',
             output='screen', parameters=[cfg, st, {'imu_topic': IMU}]),
        Node(package='masqiller_localization', executable='lidar_odometry.py', name='lidar_odometry', output='screen',
             parameters=[cfg, st, {'imu_topic': IMU, 'init_pose_topic': '/odometry/sh_fused'
                                   if 'sh_fused' in want else ''}]),
    ]
    names = []
    for name in want:
        prm = dict(fused_localization.ekf_params(VARIANTS[name], imu_topic=IMU), publish_tf=False)
        names.append(name)
        nodes.append(LifecycleNode(package='robot_localization', executable='ekf_node', name=name, namespace='',
                                   output='screen', autostart=False, parameters=[prm, st],
                                   remappings=[('odometry/filtered', f'/odometry/{name}')]))
    if names:
        nodes.append(Node(package='masqiller_navigation', executable='lifecycle_activate.py', name='shadow_activate',
                          output='screen', parameters=[{'node_names': names}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('shadow_ekfs', default_value='sh_vis,sh_fused'),
        OpaqueFunction(function=setup),
    ])
