"""Phase 6: Nav2 (MPPI Omni + Smac 2D + collision monitor) for masqiller, composed in one container.

  ros2 launch masqiller_navigation nav.launch.py sim:=true                  # + SLAM map (slam.launch.py)
  ros2 launch masqiller_navigation nav.launch.py sim:=true slam:=false      # map -> odom from elsewhere
  ros2 launch masqiller_navigation nav.launch.py sim:=true localization:=true   # also EKF + /scan + ToF
  terrain:=true (default)   elevation_mapper.py (D435i) + footprint_publisher.py (terrain.launch.py)
  lidar:=l2|2d              l2: /scan from /lidar/points (cloud_to_scan); 2d: RPLIDAR /scan used directly
  motor_variant:=<variant>  merge config/terrain_motor_<variant>.yaml (motor-limited slope / uphill limits of the
                            terrain_layer, from the drive-motor model) over params_file. auto (default since 24 Dec 2026)
                            = swerve_sim_env motor_model.yaml's default `variant:` (the one spawn's motor model uses), so
                            spawn and nav agree; none (or '') = params_file unchanged (base nav2_params limits).

Command chain: controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor
-> /cmd_vel (geometry_msgs/Twist) -> swerve_driver. Not started (not needed now): route, docking,
following, waypoint follower, smoother servers.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

PKG = 'masqiller_navigation'
LIFECYCLE = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother', 'collision_monitor',
             'bt_navigator']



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
    """Same rule as the xacro: MASQILLER_LIDAR 2d, else l2 (auto = l2 since 24 Dec: the inverted Unitree L2)."""
    return '2d' if os.environ.get('MASQILLER_LIDAR', 'auto') == '2d' else 'l2'

def _merge(base, over):
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


PKG_SHARE_TOKEN = '$(find-pkg-share masqiller_navigation)'   # emitted by motor_slope_limits.py (portable BT paths)


def _resolve_tokens(d, share):
    """replace PKG_SHARE_TOKEN in every string of the merged parameters with this package's share dir"""
    if isinstance(d, dict):
        return {k: _resolve_tokens(v, share) for k, v in d.items()}
    if isinstance(d, list):
        return [_resolve_tokens(v, share) for v in d]
    if isinstance(d, str) and PKG_SHARE_TOKEN in d:
        return d.replace(PKG_SHARE_TOKEN, share)
    return d


def default_motor_variant():
    """motor_variant:=auto -> (variant, source): the `variant:` of swerve_sim_env config/masqiller_models/
    motor_model.yaml (spawn_masqiller.launch.py motor_variant '' uses the same), or ('', reason) if unavailable."""
    try:
        p = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models', 'motor_model.yaml')
        with open(p) as f:
            return str(yaml.safe_load(f)['motor_model']['variant']), p
    except Exception as e:  # noqa: BLE001  (robot without swerve_sim_env)
        return '', f'motor_model.yaml not readable ({e})'


def motor_overlay(params_file, variant, share):
    """motor_variant:=<v> -> params_file with config/terrain_motor_<v>.yaml deep-merged over it, written to a temp
    file. The overlays are generated from the motor model (swerve_metrics/masqiller_tests/planning/slope_limits/
    motor_slope_limits.py --write) and only lower the terrain_layer slope / uphill limits."""
    name = f'terrain_motor_{variant}.yaml'
    cfg = os.path.join(share, 'config')
    # installed copy, else the source config dir (symlink install: a new file shows up in share/ only after colcon build)
    cands = [os.path.join(cfg, name),
             os.path.join(os.path.dirname(os.path.realpath(os.path.join(cfg, 'nav2_params.yaml'))), name)]
    path = next((p for p in cands if os.path.isfile(p)), None)
    if path is None:
        raise RuntimeError(f'motor_variant:={variant}: no {name} in {cands} (generate it with motor_slope_limits.py)')
    with open(params_file) as f:
        base = yaml.safe_load(f)
    with open(path) as f:
        _merge(base, yaml.safe_load(f))
    base = _resolve_tokens(base, share)
    fd, out = tempfile.mkstemp(prefix=f'nav2_params_{variant}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(base, f, sort_keys=False)
    return out, path


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = get_package_share_directory(PKG)
    sim = arg('sim') == 'true'
    params_file, pre = arg('params_file'), []
    mv = arg('motor_variant').strip()
    if mv == 'auto':
        mv, src = default_motor_variant()
        pre.append(LogInfo(msg=f'nav.launch: motor_variant auto -> {mv or "none"} ({src})'))
    if mv and mv.lower() not in ('none', 'off', 'false'):
        params_file, ov = motor_overlay(params_file, mv, share)
        pre.append(LogInfo(msg=f'nav.launch: motor_variant {mv}: {ov} merged -> {params_file}'))
    else:
        pre.append(LogInfo(msg='nav.launch: motor_variant none: base params_file limits (no motor overlay)'))
    params = ParameterFile(RewrittenYaml(source_file=params_file, root_key='',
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
    dds = dds_profile_actions('nav') if arg('sim') == 'true' else []      # sim default; robot: see bundle README
    out = pre + dds + [SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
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
    if arg('narrow_gap') == 'true':
        out.append(Node(package=PKG, executable='narrow_gap.py', name='narrow_gap', output='screen',
                        parameters=[{'use_sim_time': sim}]))
    if arg('far_goals') == 'true':
        out.append(Node(package=PKG, executable='far_goal.py', name='far_goal', output='screen',
                        parameters=[{'use_sim_time': sim}]))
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
        DeclareLaunchArgument('motor_variant', default_value='auto',
                              description="drive motor variant: merge config/terrain_motor_<variant>.yaml "
                                          "(motor-limited slope limits) over params_file; auto = motor_model.yaml "
                                          "default variant (as spawn); none or '' = off"),
        DeclareLaunchArgument('narrow_gap', default_value=os.environ.get('MASQ_NARROW_GAP') or 'false',
                              description='true: narrow_gap.py takes goals on /narrow_gap/goal and drives openings only '
                                          'the narrowed rover fits (spawn needs chassis_feedback; MASQ_NARROW_GAP=true '
                                          'sets both)'),
        DeclareLaunchArgument('far_goals', default_value=os.environ.get('MASQ_FAR_GOALS') or 'false',
                              description='true: far_goal.py takes goals beyond the global window on /far_goal/goal '
                                          'and drives them by intermediate waypoints'),
        OpaqueFunction(function=setup),
    ])

