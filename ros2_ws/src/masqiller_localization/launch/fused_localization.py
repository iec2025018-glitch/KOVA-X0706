"""Helper for masqiller_navigation/launch/localization.launch.py localization_mode:=fused (opt-in).

ekf_and_sources(sim, sources, ...) returns (ekf parameter dict, [Node, ...]) for the fused EKF:
  sources  comma list of slip,lidar,visual (default all); the EKF inputs are renumbered so any subset works
           (robot_localization stops reading odomN at the first missing index).
  imu_fusion  start imu_fusion.py (/imu/data_fused from /imu/{a,b,c}/data) unless it already runs elsewhere.
  slip_gate   (12 Dec, SLIP_LOCALISATION_12DEC.md) slip_odometry's exteroceptive slip gate (ref_gate): the wheel
              twist is excluded while it disagrees with the reference twists of slip_gate_refs (comma list of the
              other sources, default visual) that are also running. Off = the slip odometry as before.
Also usable stand-alone from a test harness (eval: ekf_name / output topic / publish_tf overrides).
Accelerometer calibration (04_accel_offset.patch, sim only; default ON since the imufix of 11 Dec, env
MASQ_IMU_ACCEL_CAL=false turns it off): imu_fusion gets acc_bias = the imu_{a,b,c} turn-on offsets of the sim URDF
(masqiller_gazebo.xacro <mean>, chip frames) plus a residual (env MASQ_IMU_ACCEL_CAL_RESIDUAL, m/s^2, default 0.02),
i.e. what masqiller_calibration calib_imu.py gives the real robot through calibration_params.yaml. Without it the
offsets read as tilt in /imu/attitude_fused (loc ramp5: pitch +0.72 deg, roll -0.42 deg on flat and slope alike).
sim_acc_cal() is also used by masqiller_tests/loc/eval_stack.launch.py (it starts its own imu_fusion).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

PKG = 'masqiller_localization'


def sim_acc_cal(sim):
    """{'acc_bias': [9 floats]} for imu_fusion in sim unless MASQ_IMU_ACCEL_CAL=false (default true), else {}."""
    if not sim or os.environ.get('MASQ_IMU_ACCEL_CAL', 'true').strip().lower() != 'true':
        return {}
    import random
    import re
    xa = open(os.path.join(get_package_share_directory('masqiller_description'), 'urdf', 'masqiller_gazebo.xacro')).read()
    seed = os.environ.get('MASQ_SENSOR_NOISE_SEED')
    rng = random.Random(int(seed) + 5 if seed not in (None, '') else None)
    res = float(os.environ.get('MASQ_IMU_ACCEL_CAL_RESIDUAL', '0.02'))
    out = []
    for u in 'abc':
        blk = re.search(r'<sensor name="imu_%s".*?<linear_acceleration>(.*?)</linear_acceleration>' % u, xa, re.S)
        if blk is None:
            return {}
        means = [float(re.search(r'<%s>.*?<mean>([^<]+)</mean>' % ax, blk.group(1), re.S).group(1)) for ax in 'xyz']
        out += [m + rng.gauss(0.0, res) for m in means]
    return {'acc_bias': out}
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
                  parameters=[cfg, st, sim_acc_cal(sim)])] if imu_fusion else []
    return nodes + [Node(package=PKG, executable='slip_odometry.py', name='slip_odometry', output='screen',
                         parameters=[cfg, st])]


def ekf_and_sources(sim=True, sources='slip,lidar,visual', imu_fusion=True, depth_topic=None, slip_gate=False,
                    slip_gate_refs='visual'):
    srcs = [s.strip() for s in sources.split(',') if s.strip()]
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'localization_sources.yaml')
    st = {'use_sim_time': sim}
    nodes = []
    if imu_fusion:
        nodes.append(Node(package='masqiller_description', executable='imu_fusion.py', name='imu_fusion',
                          output='screen', parameters=[cfg, st, sim_acc_cal(sim)]))
    exe = {'slip': 'slip_odometry.py', 'lidar': 'lidar_odometry.py', 'visual': 'visual_odometry.py'}
    for s in srcs:
        extra = {}
        if s == 'visual' and depth_topic:
            extra['depth_topic'] = depth_topic
        if s == 'slip' and slip_gate:
            refs = [SRC_TOPIC[r.strip()] for r in slip_gate_refs.split(',') if r.strip() in srcs and r.strip() != 'slip']
            if refs:
                extra.update({'ref_gate': True, 'ref_gate_topics': refs})
        if s == 'lidar' and 'slip' not in srcs:
            extra['twist_topic'] = '/odom'
        if s == 'lidar':
            # the EKF fuses the LO pose absolutely (ekf_fused.yaml): a (re)started lidar_odometry starts from the EKF
            # pose, so its odom-frame pose agrees with the filter (from 0 it would pull the EKF to the wrong frame)
            extra['init_pose_topic'] = '/odometry/filtered'
        nodes.append(Node(package=PKG, executable=exe[s], name=exe[s][:-3], output='screen',
                          parameters=[cfg, st, extra]))
    return ekf_params(srcs), nodes
