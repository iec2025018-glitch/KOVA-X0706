"""Phase 6: Nav2 (MPPI Omni + Smac 2D + collision monitor) for masqiller, composed in one container.

  ros2 launch masqiller_navigation nav.launch.py sim:=true                  # + SLAM map (slam.launch.py)
  ros2 launch masqiller_navigation nav.launch.py sim:=true slam:=false      # map -> odom from elsewhere
  ros2 launch masqiller_navigation nav.launch.py sim:=true localization:=true   # also EKF + /scan + ToF
  terrain:=true (default)   elevation_mapper.py (D435i) + footprint_publisher.py (terrain.launch.py)
  lidar:=l2|2d              l2: /scan from /lidar/points (cloud_to_scan); 2d: RPLIDAR /scan used directly

Command chain: controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor
-> /cmd_vel (geometry_msgs/Twist) -> swerve_driver. Not started (not needed now): route, docking,
following, waypoint follower, smoother servers.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

PKG = 'masqiller_navigation'
LIFECYCLE = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother', 'collision_monitor',
             'bt_navigator']



def default_lidar():
    """Same rule as the xacro: MASQILLER_LIDAR l2|2d, or auto (default) = 2d unless MASQILLER_SENSOR_MOUNT=v1."""
    v = os.environ.get('MASQILLER_LIDAR', 'auto')
    if v in ('l2', '2d'):
        return v
    return 'l2' if os.environ.get('MASQILLER_SENSOR_MOUNT', 'v2') == 'v1' else '2d'

def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = get_package_share_directory(PKG)
    sim = arg('sim') == 'true'
    params = ParameterFile(RewrittenYaml(source_file=arg('params_file'), root_key='',
                                         param_rewrites={'use_sim_time': str(sim)}, convert_types=True),
                           allow_substs=True)
    common = [params, {'use_sim_time': sim}]
    comp = lambda pkg, plugin, name, remap=(): ComposableNode(  # noqa: E731
        package=pkg, plugin=plugin, name=name, parameters=common, remappings=list(remap))
    nodes = [
        comp('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        comp('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
        comp('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        comp('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
             [('cmd_vel', 'cmd_vel_nav')]),
        comp('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor'),
        comp('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
        ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                       name='lifecycle_manager_navigation',
                       parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': LIFECYCLE,
                                    'bond_timeout': 10.0}]),
    ]
    out = [SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
           ComposableNodeContainer(name='nav2_container', namespace='', package='rclcpp_components',
                                   executable='component_container_isolated', output='screen',
                                   composable_node_descriptions=nodes,
                                   # the file also on the container: the costmap sub-nodes (local_costmap/...)
                                   # take their parameters from the process-wide --params-file
                                   parameters=common)]
    if arg('localization') == 'true':
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
            launch_arguments={'sim': arg('sim'), 'lidar': arg('lidar')}.items()))
    if arg('slam') == 'true':
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam.launch.py')),
            launch_arguments={'sim': arg('sim'), 'lidar': arg('lidar')}.items()))
    if arg('terrain') == 'true':
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'terrain.launch.py')),
            launch_arguments={'sim': arg('sim'), 'footprint': arg('footprint')}.items()))
    elif arg('footprint') == 'true':
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'terrain.launch.py')),
            launch_arguments={'sim': arg('sim'), 'elevation': 'false'}.items()))
    return out


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: use_sim_time'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('slam', default_value='true', description='run slam_toolbox (map -> odom) as well'),
        DeclareLaunchArgument('localization', default_value='false',
                              description='also start localization.launch.py (EKF + /scan + ToF)'),
        DeclareLaunchArgument('terrain', default_value='true',
                              description='elevation map from the D435i depth for the terrain_layer (terrain.launch.py)'),
        DeclareLaunchArgument('footprint', default_value='true',
                              description='dynamic footprint from the width joints (footprint_publisher.py)'),
        DeclareLaunchArgument('lidar', default_value=default_lidar(),
                              description='l2: /scan from the 3D cloud; 2d: RPLIDAR A1M8 publishes /scan itself'),
        OpaqueFunction(function=setup),
    ])

