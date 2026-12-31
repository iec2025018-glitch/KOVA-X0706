"""Realistic-sensor profile (27 Dec), opt-in: the 25 Dec drive stack (stack_yield.launch.py) reading its attitude from
the three noisy BMI088s instead of the ideal /imu/data: imu_fusion.py (offsets calibrated, as on the real robot after
one calibration) -> /imu/data_fused -> imu_complementary.py -> /imu/data_filtered. Run with run_realistic.sh.
31 Dec (noise + vibration): env VIB=low|medium|high adds change 48's vibration model (soft IMU mount VIB_MOUNT_HZ,
default 11; 20 Hz IMU filter; mapper reads the shaken LiDAR cloud). VIB unset / off = the 27 Dec profile."""
import os, json
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
D = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo')   # harness copy (risk suite): demo dir fixed


import random
_r = random.Random(1)
ACC_BIAS = [b + _r.gauss(0.0, 0.02) for b in (-0.149952, -0.214211, 0.00614573, 0.0287377, 0.1638, -0.275, 0.194638, -0.0508288, -0.0512909)]

def generate_launch_description():
    cfg, sim = os.path.join(D, 'reconf_demo.yaml'), {'use_sim_time': True}
    vib = os.environ.get('VIB', 'off')
    extra, fuse_in, mapper_vib = [], {}, {}
    if vib != 'off':
        vl = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/launch/vibration.launch.py')
        extra = [IncludeLaunchDescription(PythonLaunchDescriptionSource(vl), launch_arguments={
            'level': vib, 'mount_fn': os.environ.get('VIB_MOUNT_HZ', '11.0'), 'filter': 'true'}.items())]
        fuse_in = {'in_topics': [f'/imu/{u}/data/vib/filtered_vib' for u in 'abc']}
        mapper_vib = {'cloud_topics': ['/lidar/points/vib']}
    N = lambda pkg, ex, par, rm=(): Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim], remappings=list(rm) + [('/imu/data', '/imu/data_filtered')])  # noqa: E731
    # 1 Jan 2027 (change 62): the sim robot has the 555 drive motor and DC lifts (8 mm/s) by default
    mv = os.environ.get('MOTOR', 'gm37_555pm_12v_250rpm_enc')
    m555 = {} if mv.startswith('jgb') else {'current_kout': 0.2294, 'current_i0': 0.25, 'current_stall_torque': 1.43, 'enc_cpr': 836.0}
    lift = {} if os.environ.get('MASQ_LIFT_MOTOR') == 'stepper' else {'h_rate': 0.008}
    return LaunchDescription(extra + [
        Node(package='masqiller_description', executable='imu_fusion.py', output='screen',
             parameters=[{'acc_bias': ACC_BIAS, 'still_twist_topic': '/odom'}, fuse_in, sim] if fuse_in else
             [{'acc_bias': ACC_BIAS, 'still_twist_topic': '/odom'}, sim]),
        Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',
             parameters=[{'in_topic': '/imu/data_fused', 'out_topic': '/imu/data_filtered', 'accel_comp': True}, sim]),
        N('masqiller_navigation', 'elevation_mapper', [share('masqiller_navigation') + '/config/sensors.yaml', {'odom_topic': '/odom_gt'}, *([mapper_vib] if mapper_vib else []),
                                                            json.loads(os.environ.get('MAPPER_PARAMS', '{}'))]),
        N('masqiller_recovery', 'terrain_proprioception', [share('masqiller_recovery') + '/config/terrain_proprioception.yaml'] + ([m555] if m555 else []),
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height',
                                                          'motor_variant': os.environ.get('MOTOR', 'gm37_555pm_12v_250rpm_enc')}, lift, json.loads(os.environ.get('RECONF_PARAMS', '{}'))]),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, {'backend': 'follow', **({'escape_params': '{"stall_current": 4.5}'} if m555 else {})}])])
