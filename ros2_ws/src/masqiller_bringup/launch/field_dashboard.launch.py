"""masqiller field dashboard: status aggregator + RViz2 (now) + Foxglove bridge (once installed).

  ros2 launch masqiller_bringup field_dashboard.launch.py                     # sim, robot already running
  ros2 launch masqiller_bringup field_dashboard.launch.py sim:=false          # real robot
  ros2 launch masqiller_bringup field_dashboard.launch.py rviz:=false foxglove:=true   # headless robot + Foxglove

The robot launch should run with stability_guard:=true motor_model:=true safety:=true (sim) / safety:=true (real) so
every source exists. Brought up here:
  field_dashboard.py         masqiller_safety: /dashboard/markers, /dashboard/status, typed /dashboard/* copies,
                             /diagnostics, RViz E-STOP / RESET buttons (interactive markers "dashboard_buttons")
  terrain_proprioception     masqiller_recovery (proprioception:=true; read-only use of its launch file)
  elevation_mapper           masqiller_navigation terrain.launch.py (elevation:=true; needs the D435i depth)
  terrain classifier         masqiller_perception (perception:=true; /perception/mu_grid from the colour camera)
  safety layer               masqiller_safety safety.launch.py (safety:=true: only if the robot launch did not start it)
  rviz2                      rviz/field_dashboard.rviz (rviz:=true)
  foxglove_bridge            foxglove:=true, ws://<robot>:8765; layout foxglove/field_dashboard_layout.json
                             (Foxglove: Layouts -> Import from file). Needs: sudo apt install ros-lyrical-foxglove-bridge
attitude_source:=gt|filtered|fused (default: env MASQILLER_ATTITUDE_SOURCE, else gt): roll/pitch topic for every IMU consumer, gt = /imu/data (Gazebo ground-truth orientation in sim), filtered = /imu/data_filtered (imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py); an explicit topic argument still wins (passed to the proprioception and elevation includes).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRINGUP = get_package_share_directory('masqiller_bringup')


def share(pkg):
    try:
        return get_package_share_directory(pkg)
    except PackageNotFoundError:
        return None


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = arg('sim') == 'true'
    use_sim = {'use_sim_time': sim}
    out = [Node(package='masqiller_safety', executable='field_dashboard.py', name='field_dashboard', output='screen',
                parameters=[use_sim])]

    def include(pkg, rel, args, flag):
        if arg(flag) != 'true':
            return
        d = share(pkg)
        if d is None:
            out.append(LogInfo(msg=f'[field_dashboard] {pkg} not found: {flag} skipped'))
            return
        out.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(d, 'launch', rel)),
                                            launch_arguments=args.items()))

    s = 'true' if sim else 'false'
    att = arg('attitude_source')
    include('masqiller_recovery', 'terrain_proprioception.launch.py',
            {'sim': s, 'imu_topic': arg('imu_topic'), 'attitude_source': att}, 'proprioception')
    include('masqiller_navigation', 'terrain.launch.py',
            {'sim': s, 'elevation': 'true', 'footprint': 'false', 'attitude_source': att}, 'elevation')
    include('masqiller_perception', 'terrain_perception.launch.py', {'use_sim_time': s}, 'perception')
    include('masqiller_safety', 'safety.launch.py', {'sim': s}, 'safety')
    if arg('rviz') == 'true':
        out.append(Node(package='rviz2', executable='rviz2', name='field_dashboard_rviz', output='log',
                        arguments=['-d', arg('rviz_config')], parameters=[use_sim]))
    if arg('foxglove') == 'true':
        fg = share('foxglove_bridge')
        if fg is None:
            out.append(LogInfo(msg='[field_dashboard] foxglove_bridge is not installed: '
                                   'sudo apt install ros-lyrical-foxglove-bridge, then foxglove:=true. Layout: '
                                   + os.path.join(BRINGUP, 'foxglove', 'field_dashboard_layout.json')))
        else:
            # The bridge include. Equivalent stand-alone command:
            #   ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
            # In Foxglove: Open connection -> Foxglove WebSocket -> ws://<robot-ip>:8765, then
            # Layouts -> Import from file -> masqiller_bringup/foxglove/field_dashboard_layout.json
            out.append(IncludeLaunchDescription(
                AnyLaunchDescriptionSource(os.path.join(fg, 'launch', 'foxglove_bridge_launch.xml')),
                launch_arguments={'port': arg('foxglove_port'), 'use_sim_time': s,
                                  # services too, so the layout's "Reset (service)" button works
                                  'capabilities': '[clientPublish,parameters,parametersSubscribe,services,'
                                                  'connectionGraph,assets]'}.items()))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='use_sim_time'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(BRINGUP, 'rviz', 'field_dashboard.rviz')),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='start foxglove_bridge (needs ros-lyrical-foxglove-bridge)'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('proprioception', default_value='true',
                              description='start terrain_proprioception (per-wheel OK/SLIPPING/STUCK/HANGING)'),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='gt | filtered | fused: roll/pitch source (sets the topic below when it is empty)'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='terrain_proprioception IMU (empty = from attitude_source)'),
        DeclareLaunchArgument('elevation', default_value='true', description='start elevation_mapper.py'),
        DeclareLaunchArgument('perception', default_value='false',
                              description='start the terrain classifier (/perception/mu_grid)'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='start masqiller_safety here (when the robot launch did not)'),
        OpaqueFunction(function=setup),
    ])
