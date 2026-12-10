"""Phase 3/4: EKF (wheel odometry + IMU -> odom -> base_footprint), /scan from the 3D LiDAR, ToF clouds.

  ros2 launch masqiller_navigation localization.launch.py sim:=true

Needs swerve_odometry with publish_tf false (spawn arg odom_tf:=false), robot_state_publisher, /imu/data,
/lidar/points, /tof/*. Sim vs real: only sim:=true|false (use_sim_time).
  imu_orientation:=true     also fuse yaw from /imu/data_filtered (default: wheel twist + gyro rate only)
  scan_impl:=pointcloud_to_laserscan   use the official package once installed (same parameters)
  tof:=false                no ToF clouds
  lidar:=2d                 RPLIDAR A1M8 publishes /scan itself: no cloud_to_scan (SLAM then uses /scan)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

PKG = 'masqiller_navigation'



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
    # robot_localization is a lifecycle node in this distribution. launch autostart can leave it INACTIVE when
    # a change_state response is lost, so lifecycle_activate.py configures/activates it with retries.
    nodes = [LifecycleNode(package='robot_localization', executable='ekf_node', name='ekf_filter_node', namespace='',
                           output='screen', autostart=False,
                           parameters=[os.path.join(cfg, 'ekf.yaml'), sim, ekf_over],
                           remappings=[('odometry/filtered', '/odometry/filtered')]),
             Node(package=PKG, executable='lifecycle_activate.py', name='ekf_activate', output='screen',
                  parameters=[{'node_names': ['ekf_filter_node']}])]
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
    return nodes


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
        OpaqueFunction(function=setup),
    ])
