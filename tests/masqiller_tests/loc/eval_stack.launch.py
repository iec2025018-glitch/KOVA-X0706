"""Evaluation stack (test only, domain 31): odometry sources + several EKF variants side by side, no TF.

The default localization (masqiller_navigation localization.launch.py, /odometry/filtered + TF) is started by the
test separately, unchanged. Here:
  imu_fusion, slip_odometry, lidar_odometry, visual_odometry (masqiller_localization, config localization_sources.yaml)
  EKF variants (robot_localization, publish_tf false), output /odometry/<name>:
    e_odom_fimu   /odom (swerve_odometry) + /imu/data_fused gyro     (default inputs, better gyro)
    e_slip        /odom_slip + gyro
    e_slip_lidar  /odom_slip + /lidar_odom + gyro
    e_slip_vis    /odom_slip + /visual_odom + gyro
    fused         /odom_slip + /lidar_odom + /visual_odom + gyro      (= localization_mode:=fused)
imu_fusion gets fused_localization.sim_acc_cal(True) (accelerometer calibration, default on; MASQ_IMU_ACCEL_CAL=false
  turns it off), as the production localization launch does.
args: depth_topic, extra_params (JSON dict of parameter overrides per node name)
"""
import json
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

sys.path.insert(0, os.path.join(get_package_share_directory('masqiller_localization'), 'launch'))
import fused_localization  # noqa: E402

VARIANTS = {'e_slip': ['slip'], 'e_slip_lidar': ['slip', 'lidar'], 'e_slip_vis': ['slip', 'visual'],
            'fused': ['slip', 'lidar', 'visual']}


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    st = {'use_sim_time': True}
    extra = json.loads(arg('extra_params') or '{}')
    cfg = os.path.join(get_package_share_directory('masqiller_localization'), 'config', 'localization_sources.yaml')
    # accelerometer calibration as localization.launch.py gives it (fused_localization.sim_acc_cal: URDF chip offsets +
    # residual, default on, env MASQ_IMU_ACCEL_CAL=false = off). Without it the a/b/c offsets read as tilt in
    # /imu/attitude_fused (ramp5: pitch +0.72 deg, roll -0.42 deg) even when the env asks for calibration.
    cal = fused_localization.sim_acc_cal(True)
    if cal:
        print('[eval_stack] imu_fusion acc_bias (chip frames, m/s2): ' + ' '.join(f'{b:+.3f}' for b in cal['acc_bias']))
    nodes = [Node(package='masqiller_description', executable='imu_fusion.py', name='imu_fusion', output='screen',
                  parameters=[cfg, st, cal, extra.get('imu_fusion', {})])]
    for exe, name in (('slip_odometry.py', 'slip_odometry'), ('lidar_odometry.py', 'lidar_odometry'),
                      ('visual_odometry.py', 'visual_odometry')):
        p = dict(extra.get(name, {}))
        if name == 'visual_odometry' and arg('depth_topic'):
            p['depth_topic'] = arg('depth_topic')
        nodes.append(Node(package='masqiller_localization', executable=exe, name=name, output='screen',
                          parameters=[cfg, st, p]))
    names = []
    base = yaml.safe_load(open(os.path.join(get_package_share_directory('masqiller_navigation'), 'config',
                                            'ekf.yaml')))['ekf_filter_node']['ros__parameters']
    variants = {'e_odom_fimu': dict(base, imu0='/imu/data_fused')}
    for name, srcs in VARIANTS.items():
        variants[name] = fused_localization.ekf_params(srcs)
    for name, prm in variants.items():
        prm = dict(prm, publish_tf=False)
        prm.update(extra.get(name, {}))
        names.append(name)
        nodes.append(LifecycleNode(package='robot_localization', executable='ekf_node', name=name, namespace='',
                                   output='screen', autostart=False, parameters=[prm, st],
                                   remappings=[('odometry/filtered', f'/odometry/{name}')]))
    nodes.append(Node(package='masqiller_navigation', executable='lifecycle_activate.py', name='eval_ekf_activate',
                      output='screen', parameters=[{'node_names': names}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('depth_topic', default_value=''),
        DeclareLaunchArgument('extra_params', default_value=''),
        OpaqueFunction(function=setup),
    ])
