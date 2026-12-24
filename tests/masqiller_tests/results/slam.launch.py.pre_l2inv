"""Phase 5: slam_toolbox online async on /scan -> map -> odom.

  ros2 launch masqiller_navigation slam.launch.py sim:=true [localization:=true]

Needs localization.launch.py (EKF odom -> base_footprint and /scan) running, or set with_localization:=true
to start it here as well. Save a map with
  ros2 run nav2_map_server map_saver_cli -f ~/swerve_metrics/maps/<name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from nav2_common.launch import RewrittenYaml

PKG = 'masqiller_navigation'



def default_lidar():
    """Same rule as the xacro: MASQILLER_LIDAR l2|2d, or auto (default) = 2d unless MASQILLER_SENSOR_MOUNT=v1."""
    v = os.environ.get('MASQILLER_LIDAR', 'auto')
    if v in ('l2', '2d'):
        return v
    return 'l2' if os.environ.get('MASQILLER_SENSOR_MOUNT', 'v2') == 'v1' else '2d'

def generate_launch_description():
    share = get_package_share_directory(PKG)
    sim = LaunchConfiguration('sim')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: use_sim_time'),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(share, 'config', 'slam_toolbox.yaml')),
        DeclareLaunchArgument('lidar', default_value=default_lidar(),
                              description='l2: SLAM on /scan_slam (3D cloud band); 2d: SLAM on the RPLIDAR /scan'),
        DeclareLaunchArgument('with_localization', default_value='false',
                              description='also start localization.launch.py (EKF + /scan + ToF)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
            launch_arguments={'sim': sim, 'lidar': LaunchConfiguration('lidar')}.items(),
            condition=IfCondition(LaunchConfiguration('with_localization'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch',
                                                       'online_async_launch.py')),
            # lidar:=2d: the RPLIDAR /scan is the only scan (no /scan_slam band from the 3D cloud)
            launch_arguments={'use_sim_time': sim,
                              'slam_params_file': RewrittenYaml(
                                  source_file=LaunchConfiguration('slam_params_file'), root_key='', convert_types=True,
                                  param_rewrites={'scan_topic': PythonExpression(
                                      ["'/scan' if '", LaunchConfiguration('lidar'), "' == '2d' else '/scan_slam'"])}),
                              'autostart': 'true'}.items()),
    ])
