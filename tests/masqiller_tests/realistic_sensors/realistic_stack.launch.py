"""Realistic-sensor profile (27 Dec), opt-in: the 25 Dec drive stack (stack_yield.launch.py) reading its attitude from
the three noisy BMI088s instead of the ideal /imu/data: imu_fusion.py (offsets calibrated, as on the real robot after
one calibration) -> /imu/data_fused -> imu_complementary.py -> /imu/data_filtered. Run with run_realistic.sh."""
import os, json
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
D = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo')   # harness copy (risk suite): demo dir fixed


import random
_r = random.Random(1)
ACC_BIAS = [b + _r.gauss(0.0, 0.02) for b in (-0.149952, -0.214211, 0.00614573, 0.0287377, 0.1638, -0.275, 0.194638, -0.0508288, -0.0512909)]

def generate_launch_description():
    cfg, sim = os.path.join(D, 'reconf_demo.yaml'), {'use_sim_time': True}
    N = lambda pkg, ex, par, rm=(): Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim], remappings=list(rm) + [('/imu/data', '/imu/data_filtered')])  # noqa: E731
    return LaunchDescription([
        Node(package='masqiller_description', executable='imu_fusion.py', output='screen',
             parameters=[{'acc_bias': ACC_BIAS, 'still_twist_topic': '/odom'}, sim]),
        Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',
             parameters=[{'in_topic': '/imu/data_fused', 'out_topic': '/imu/data_filtered', 'accel_comp': True}, sim]),
        N('masqiller_navigation', 'elevation_mapper', [share('masqiller_navigation') + '/config/sensors.yaml', {'odom_topic': '/odom_gt'}, json.loads(os.environ.get('MAPPER_PARAMS', '{}'))]),
        N('masqiller_recovery', 'terrain_proprioception', [share('masqiller_recovery') + '/config/terrain_proprioception.yaml'],
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height',
                                                          'motor_variant': os.environ.get('MOTOR', 'gm37_555pm_12v_250rpm_enc')}, json.loads(os.environ.get('RECONF_PARAMS', '{}'))]),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, {'backend': 'follow'}])])
