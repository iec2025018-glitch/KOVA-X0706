"""Phase 3/4: EKF (wheel odometry + IMU -> odom -> base_footprint), /scan from the 3D LiDAR, ToF clouds.

  ros2 launch masqiller_navigation localization.launch.py sim:=true

Needs swerve_odometry with publish_tf false (spawn arg odom_tf:=false), robot_state_publisher, /imu/data,
/lidar/points, /tof/*. Sim vs real: only sim:=true|false (use_sim_time).
  imu_orientation:=true     also fuse yaw from /imu/data_filtered (default: wheel twist + gyro rate only)
  scan_impl:=pointcloud_to_laserscan   use the official package once installed (same parameters)
  tof:=false                no ToF clouds
  lidar:=2d                 RPLIDAR A1M8 publishes /scan itself: no cloud_to_scan (SLAM then uses /scan)
  localization_mode:=fused  (opt-in, package masqiller_localization) EKF on slip-aware wheel odometry + 2D lidar
                            odometry + D435i visual odometry + triple-IMU gyro (config/ekf_fused.yaml there);
                            fused_sources:=slip,lidar,visual picks a subset, fused_depth_topic overrides the depth
                            image (sim with sensor noise: /camera/depth/image_noisy). Default mode is unchanged.
  slip_gate:=true           (default; only acts with localization_mode:=fused and a visual source) slip_odometry
                            excludes the wheel twist while it disagrees with the visual odometry (slip_gate_refs,
                            default visual) and de-weights it while VO is present: wheels spinning against an
                            obstacle or slipping together are otherwise integrated (SLIP_LOCALISATION_12DEC.md);
                            slip_gate:=false = the fused mode as before 12 Dec
  gyro_bias:=true           (default) the default EKF reads /imu/data_unbiased: imu_fusion.py on the single /imu/data
                            removes the gyro turn-on bias (boot calibration + ZARU while the wheel odometry is still);
                            false = raw /imu/data as before (its bias goes straight into the EKF yaw)
  attitude_source:=fused    (opt-in) start /imu/attitude_fused (roll/pitch for the elevation map, proprioception,
                            reconfig, leveler, guard: same arg / env MASQILLER_ATTITUDE_SOURCE in their launches)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

PKG = 'masqiller_navigation'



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


def default_lidar():
    """Same rule as the xacro: MASQILLER_LIDAR l2|2d, or auto (default) = 2d unless MASQILLER_SENSOR_MOUNT=v1."""
    v = os.environ.get('MASQILLER_LIDAR', 'auto')
    if v in ('l2', '2d'):
        return v
    return 'l2' if os.environ.get('MASQILLER_SENSOR_MOUNT', 'v2') == 'v1' else '2d'

def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    cfg = os.path.join(get_package_share_directory(PKG), 'config')
    sim = {'use_sim_time': arg('sim') == 'true'}
    ekf_over = {}
    if arg('imu_orientation') == 'true':
        # absolute yaw from an attitude filter (never from Gazebo's ground-truth /imu/data orientation)
        ekf_over.update({'imu1': arg('imu_orientation_topic'),
                         'imu1_config': [False] * 5 + [True] + [False] * 9,
                         'imu1_relative': True, 'imu1_differential': False, 'imu1_queue_size': 20,
                         'imu1_remove_gravitational_acceleration': True})
    ekf_cfg, extra_nodes = os.path.join(cfg, 'ekf.yaml'), []
    if arg('localization_mode') == 'fused':
        # opt-in: masqiller_localization supplies the EKF parameters and starts its odometry sources
        import sys
        sys.path.insert(0, os.path.join(get_package_share_directory('masqiller_localization'), 'launch'))
        import fused_localization
        ekf_cfg, extra_nodes = fused_localization.ekf_and_sources(
            sim=arg('sim') == 'true', sources=arg('fused_sources'), imu_fusion=arg('fused_imu_fusion') == 'true',
            depth_topic=arg('fused_depth_topic') or None, slip_gate=arg('slip_gate') == 'true',
            slip_gate_refs=arg('slip_gate_refs'))
    elif arg('localization_mode') != 'default':
        raise RuntimeError(f"localization_mode:={arg('localization_mode')} unknown (default | fused)")
    if arg('localization_mode') == 'default' and arg('gyro_bias') == 'true':
        # robot_localization has no gyro-bias state: an uncalibrated MEMS gyro (BMI088 +-1 deg/s) goes straight
        # into the yaw (loc dev1: -0.66 deg/s, 20 deg / 10 m). imu_fusion.py with one input removes it.
        ekf_over['imu0'] = '/imu/data_unbiased'
        extra_nodes = extra_nodes + [Node(
            package='masqiller_description', executable='imu_fusion.py', name='imu_bias', output='screen',
            parameters=[sim, {'in_topics': ['/imu/data'], 'out_topic': '/imu/data_unbiased', 'rate_hz': 100.0,
                              'use_tf': False, 'mount_rpy': [0.0, 0.0, 0.0], 'lever_arms': [0.0, 0.0, 0.0],
                              'still_twist_topic': '/odom'}],
            remappings=[('/imu/consistency', '/imu/bias_consistency')])]
    elif arg('attitude_source') == 'fused':
        # opt-in: /imu/attitude_fused (triple IMU + wheel-compensated tilt) for the attitude consumers
        import sys
        sys.path.insert(0, os.path.join(get_package_share_directory('masqiller_localization'), 'launch'))
        import fused_localization
        extra_nodes = fused_localization.attitude_nodes(sim=arg('sim') == 'true',
                                                        imu_fusion=arg('fused_imu_fusion') == 'true')
    # robot_localization is a lifecycle node in this distribution. launch autostart can leave it INACTIVE when
    # a change_state response is lost, so lifecycle_activate.py configures/activates it with retries.
    nodes = [LifecycleNode(package='robot_localization', executable='ekf_node', name='ekf_filter_node', namespace='',
                           output='screen', autostart=False,
                           parameters=[ekf_cfg, sim, ekf_over],
                           remappings=[('odometry/filtered', '/odometry/filtered')]),
             Node(package=PKG, executable='lifecycle_activate.py', name='ekf_activate', output='screen',
                  parameters=[{'node_names': ['ekf_filter_node']}])] + extra_nodes
    if arg('scan') == 'true' and arg('lidar') != '2d':
        impl = arg('scan_impl')
        pkg, exe = (PKG, 'cloud_to_scan.py') if impl == 'python' else ('pointcloud_to_laserscan',
                                                                        'pointcloud_to_laserscan_node')
        # /scan (0.10-1.0 m band) for costmaps and the collision monitor, /scan_slam (0.30-1.5 m) for SLAM
        for name, topic in (('pointcloud_to_laserscan', '/scan'), ('pointcloud_to_laserscan_slam', '/scan_slam')):
            nodes.append(Node(package=pkg, executable=exe, name=name, output='screen',
                              parameters=[os.path.join(cfg, 'sensors.yaml'), sim],
                              remappings=[('cloud_in', '/lidar/points'), ('scan', topic)]))
    if arg('tof') == 'true':
        nodes.append(Node(package=PKG, executable='tof_to_cloud.py', name='tof_to_cloud', output='screen',
                          parameters=[os.path.join(cfg, 'sensors.yaml'), sim],
                          remappings=[('~/obstacle_points', '/tof/obstacle_points'),
                                      ('~/cliff_points', '/tof/cliff_points')]))
    # sim default: Fast DDS large-data profile (masq_dds.py) before the nodes start; robot: see the bundle README
    return (dds_profile_actions('localization') if arg('sim') == 'true' else []) + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: use_sim_time (Gazebo /clock)'),
        DeclareLaunchArgument('imu_orientation', default_value='false',
                              description='also fuse yaw orientation from imu_orientation_topic (default: gyro rate only)'),
        DeclareLaunchArgument('imu_orientation_topic', default_value='/imu/data_filtered',
                              description='estimated attitude (not the ground-truth /imu/data orientation in sim)'),
        DeclareLaunchArgument('scan', default_value='true', description='publish /scan from /lidar/points'),
        DeclareLaunchArgument('scan_impl', default_value='python',
                              description='python (cloud_to_scan.py) | pointcloud_to_laserscan'),
        DeclareLaunchArgument('tof', default_value='true', description='ToF obstacle/cliff clouds'),
        DeclareLaunchArgument('lidar', default_value=default_lidar(),
                              description='l2: /scan + /scan_slam from /lidar/points; 2d: /scan comes from the RPLIDAR'),
        DeclareLaunchArgument('localization_mode', default_value='default',
                              description='default: ekf.yaml (wheel odometry + gyro) | fused: masqiller_localization '
                                          '(slip-aware wheel + lidar + visual odometry + triple IMU)'),
        DeclareLaunchArgument('fused_sources', default_value='slip,lidar,visual',
                              description='with localization_mode:=fused: comma list of slip, lidar, visual'),
        DeclareLaunchArgument('fused_imu_fusion', default_value='true',
                              description='with localization_mode:=fused: start imu_fusion.py (/imu/data_fused)'),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='fused: also start the /imu/attitude_fused producer (masqiller_localization) '
                                          'in the default mode (localization_mode:=fused always runs it)'),
        DeclareLaunchArgument('gyro_bias', default_value='true',
                              description='default mode: EKF imu0 = /imu/data_unbiased (bias-removed /imu/data); false = raw'),
        DeclareLaunchArgument('slip_gate', default_value='true',
                              description='with localization_mode:=fused: exclude the wheel twist while it disagrees '
                                          'with slip_gate_refs (slip_odometry ref_gate)'),
        DeclareLaunchArgument('slip_gate_refs', default_value='visual',
                              description='with slip_gate:=true: comma list of reference sources (visual, lidar)'),
        DeclareLaunchArgument('fused_depth_topic', default_value='',
                              description='with localization_mode:=fused: depth image for visual odometry (empty = yaml)'),
        OpaqueFunction(function=setup),
    ])
