"""Helper for masqiller_navigation/launch/localization.launch.py localization_mode:=fused (opt-in).

ekf_and_sources(sim, sources, ...) returns (ekf parameter dict, [Node, ...]) for the fused EKF:
  sources  comma list of slip,lidar,visual (default all); the EKF inputs are renumbered so any subset works
           (robot_localization stops reading odomN at the first missing index).
  imu_fusion  start imu_fusion.py (/imu/data_fused from /imu/{a,b,c}/data) unless it already runs elsewhere.
Also usable stand-alone from a test harness (eval: ekf_name / output topic / publish_tf overrides).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

PKG = 'masqiller_localization'
SRC_TOPIC = {'slip': '/odom_slip', 'lidar': '/lidar_odom', 'visual': '/visual_odom'}


def ekf_params(sources=('slip', 'lidar', 'visual'), imu_topic='/imu/data_fused', ekf_yaml=None, node_key='ekf_filter_node'):
    cfg = ekf_yaml or os.path.join(get_package_share_directory(PKG), 'config', 'ekf_fused.yaml')
    base = yaml.safe_load(open(cfg))['ekf_filter_node']['ros__parameters']
    blocks = {}
    for k in [k for k in base if k[:4] == 'odom' and k[4:].isdigit()]:
        blocks[base[k]] = {s[len(k) + 1:]: base.pop(s) for s in [s for s in list(base) if s.startswith(k + '_')]}
        base.pop(k)
    want = [SRC_TOPIC[s] for s in sources if s in SRC_TOPIC]
    for i, topic in enumerate(t for t in want if t in blocks):
        base[f'odom{i}'] = topic
        for k, v in blocks[topic].items():
            base[f'odom{i}_{k}'] = v
    if imu_topic:
        base['imu0'] = imu_topic
    return base


def attitude_nodes(sim=True, imu_fusion=True):
    """only the /imu/attitude_fused producer (imu_fusion + slip_odometry), for attitude_source:=fused with the
    default EKF (slip_odometry also publishes /odom_slip; nothing subscribes to it then)."""
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'localization_sources.yaml')
    st = {'use_sim_time': sim}
    nodes = [Node(package='masqiller_description', executable='imu_fusion.py', name='imu_fusion', output='screen',
                  parameters=[cfg, st])] if imu_fusion else []
    return nodes + [Node(package=PKG, executable='slip_odometry.py', name='slip_odometry', output='screen',
                         parameters=[cfg, st])]


def ekf_and_sources(sim=True, sources='slip,lidar,visual', imu_fusion=True, depth_topic=None):
    srcs = [s.strip() for s in sources.split(',') if s.strip()]
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'localization_sources.yaml')
    st = {'use_sim_time': sim}
    nodes = []
    if imu_fusion:
        nodes.append(Node(package='masqiller_description', executable='imu_fusion.py', name='imu_fusion',
                          output='screen', parameters=[cfg, st]))
    exe = {'slip': 'slip_odometry.py', 'lidar': 'lidar_odometry.py', 'visual': 'visual_odometry.py'}
    for s in srcs:
        extra = {}
        if s == 'visual' and depth_topic:
            extra['depth_topic'] = depth_topic
        if s == 'lidar' and 'slip' not in srcs:
            extra['twist_topic'] = '/odom'
        nodes.append(Node(package=PKG, executable=exe[s], name=exe[s][:-3], output='screen',
                          parameters=[cfg, st, extra]))
    return ekf_params(srcs), nodes
