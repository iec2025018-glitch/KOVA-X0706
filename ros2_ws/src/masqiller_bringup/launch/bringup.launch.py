"""masqiller bring-up: one entry point for the simulation and the real robot.

  sim:=true   (default)  the Gazebo robot. Start the WORLD first, in its own terminal:
                 ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon robot:=false
              then
                 ros2 launch masqiller_bringup bringup.launch.py sim:=true world_name:=challenge
              (world_name = <world name> of the running SDF: rt_rubicon challenge, rt_maze maze,
               rt_inspection inspection, rt_island moon, yosemite yosemite_real).
              This just includes swerve_sim_env/launch/spawn_masqiller.launch.py (robot_state_publisher, spawn,
              bridge, controllers, swerve_driver, swerve_odometry).

  sim:=false  the real robot (or mock:=true: the same stack with the hardware plugin in loopback, no boards):
              robot_state_publisher (masqiller_description URDF, sim:=false) + ros2_control_node with
              masqiller_hardware/MasqillerSystem + the controllers of masqiller_description/config/ros2_controllers.yaml
              + swerve_driver.py + swerve_odometry.py + sensor drivers (sensors:=true).

Same topics and frames in both: /cmd_vel, /joint_states, /odom, /scan (RPLIDAR A1M8; the sim needs
MASQILLER_LIDAR=2d until spawn_masqiller passes lidar:=2d) or /lidar/points (L2), /camera/*, /imu/data, /tof/*.
Shared parameters: config/masqiller_shared.yaml (geometry, timeouts), config/hardware.yaml (boards).
"""
import os
import pathlib
import re

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRINGUP = get_package_share_directory('masqiller_bringup')
DESC = get_package_share_directory('masqiller_description')
OUT = pathlib.Path.home() / '.ros' / 'masqiller_real'

# position_controllers / velocity_controllers are not packaged for ROS 2 Lyrical. Exactly like the sim's
# compatibility layer (swerve_sim_env/spawn_masqiller.launch.py), the same controllers (names, joints,
# /<name>/commands topics, Float64MultiArray) are loaded as forward_command_controller/ForwardCommandController
# with the matching interface_name.
GROUP_TYPES = {
    'position_controllers/JointGroupPositionController': 'position',
    'velocity_controllers/JointGroupVelocityController': 'velocity',
    'effort_controllers/JointGroupEffortController': 'effort',
}


def controllers_yaml(keep_types):
    src = yaml.safe_load(open(os.path.join(DESC, 'config', 'ros2_controllers.yaml')))
    cm = src['controller_manager']['ros__parameters']
    cm['use_sim_time'] = False
    if not keep_types:
        for name, val in list(cm.items()):
            if isinstance(val, dict) and val.get('type') in GROUP_TYPES:
                iface = GROUP_TYPES[val['type']]
                val['type'] = 'forward_command_controller/ForwardCommandController'
                src.setdefault(name, {'ros__parameters': {}})['ros__parameters']['interface_name'] = iface
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / 'controllers.yaml'
    path.write_text(yaml.safe_dump(src, sort_keys=False))
    return str(path), [n for n, v in cm.items() if isinstance(v, dict) and 'type' in v]


def real_520(path):
    """drive_motor:=520 (superseded JGB37-520): hardware.yaml with only the wheel scale changed back (827.2
    counts/rev). Flash pio run -e teensy41_520. The default since 1 Jan 2027 is the GM37-555 (UNTESTED ON HARDWARE)."""
    text = pathlib.Path(path).read_text()
    if len(re.findall(r'scale: 133\.0535', text)) != 1:
        raise RuntimeError(f'drive_motor:=520: {path} has no single "scale: 133.0535" wheel line')
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'hardware_520.yaml').write_text(re.sub(r'scale: 133\.0535[^\n]*', 'scale: 131.6549   # JGB37-520 (MEASURE)', text))
    return str(OUT / 'hardware_520.yaml')


def real(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    shared = arg('shared_params')
    if arg('drive_motor') not in ('', '555', '520'):
        raise RuntimeError("drive_motor: '' or 555 (GM37-555), or 520 (superseded JGB37-520)")
    m555 = arg('drive_motor') != '520'
    hw_yaml = arg('hardware_params') if m555 else real_520(arg('hardware_params'))
    urdf = xacro.process_file(os.path.join(BRINGUP, 'urdf', 'masqiller_real.urdf.xacro'),
                              mappings={'mock': arg('mock'), 'rigid_suspension': arg('rigid_suspension'),
                                        'hw_yaml': hw_yaml, 'shared_yaml': shared,
                                        # URDF lidar frame: laser_link (RPLIDAR A1M8) or lidar_link (L2)
                                        'lidar': 'l2' if arg('lidar') == 'l2' else '2d'}).toxml()
    (OUT).mkdir(parents=True, exist_ok=True)
    (OUT / 'masqiller_real.urdf').write_text(urdf)
    ctrl, names = controllers_yaml(arg('keep_controller_types') == 'true')
    no_sim_time = {'use_sim_time': False}

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': urdf}, no_sim_time])
    cm = Node(package='controller_manager', executable='ros2_control_node', output='screen',
              parameters=[ctrl, no_sim_time],
              remappings=[('~/robot_description', '/robot_description')])

    def spawner(*ctl):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=list(ctl) + ['--controller-manager', '/controller_manager', '--param-file', ctrl,
                                           '--controller-manager-timeout', '60'])

    jsb = spawner('joint_state_broadcaster')
    others = spawner(*[n for n in names if n != 'joint_state_broadcaster'])
    safety_on = arg('safety') == 'true'
    # opt-in: masqiller_calibration calib_merge.py output (wheel_radius, steer_offsets); '' = unchanged
    calp = [arg('calibration_params')] if arg('calibration_params') else []
    # side-drop guard (change 66): opt-in on the real robot until it has been tried on hardware
    drop_on = arg('side_drop_guard') == 'true'
    drop = [Node(package='masqiller_description', executable='side_drop_guard.py', output='screen',
                 parameters=[no_sim_time])] if drop_on else []
    driver = Node(package='masqiller_description', executable='swerve_driver.py', output='screen',
                  parameters=[shared] + calp + ([{'speed_scale_topic': '/safety/speed_scale'}] if safety_on else []),
                  remappings=[('/cmd_vel', '/cmd_vel_drop'), ('/track_width_offset', '/track_width_offset_drop')]
                  if drop_on else [])
    # masqiller_safety: watchdogs (cmd 0.25 s, board heartbeat 0.1 s), latching E-stop, LiPo cut-off, over-current
    safety = [Node(package='masqiller_safety', executable='safety_supervisor.py', name='safety_supervisor',
                   output='screen', parameters=[os.path.join(get_package_share_directory('masqiller_safety'), 'config',
                                                             'safety.yaml'), no_sim_time]
                   + ([{'motor_variant': 'gm37_555'}] if m555 else []))] if safety_on else []
    odom = Node(package='masqiller_description', executable='swerve_odometry.py', output='screen',
                parameters=[shared] + calp + [{'publish_tf': arg('odom_tf') == 'true'}])
    leveler = [Node(package='masqiller_description', executable='corner_leveler.py', output='screen',
                    parameters=[shared])] if arg('leveler') == 'true' else []
    # opt-in: complementary attitude filter -> /imu/data_filtered (attitude_source:=filtered consumers). It needs an
    # accelerometer WITH gravity: the BNO055 driver's fused /imu/data carries the gravity-removed LIA vector, so read
    # /imu/data_raw there. acc_bias: calibration_params (calib_merge.py --imu-level) or env MASQILLER_CALIBRATION_PARAMS
    filt_in = arg('imu_filter_topic') or ('/imu/data_raw' if arg('imu_driver') == 'bno055' else '/imu/data')
    imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', name='imu_complementary',
                     output='screen', parameters=[no_sim_time, {'in_topic': filt_in}] + calp)] \
        if arg('imu_filter') == 'true' else []
    sensors = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'launch', 'sensors', 'sensors.launch.py')),
        launch_arguments={k: arg(k) for k in ('lidar', 'camera', 'imu', 'imu_driver', 'tof')}.items())] \
        if arg('sensors') == 'true' else []
    mode = 'MOCK (loopback, no boards)' if arg('mock') == 'true' else 'REAL hardware'
    nodes = [driver, odom] + drop if arg('driver') == 'true' else []   # driver:=false: bench tests talk to the controllers
    return [LogInfo(msg=f'[masqiller_bringup] {mode}; controllers {names}; URDF -> {OUT}/masqiller_real.urdf'),
            rsp, cm, jsb,
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[others] + nodes + leveler))] \
        + sensors + safety + imu_filt


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('swerve_sim_env'), 'launch',
                                                   'spawn_masqiller.launch.py')),
        launch_arguments={'world_name': LaunchConfiguration('world_name'),
                          'rigid_suspension': LaunchConfiguration('rigid_suspension'),
                          'odom_tf': LaunchConfiguration('odom_tf'),
                          'leveler': LaunchConfiguration('leveler'),
                          'safety': LaunchConfiguration('safety')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: Gazebo robot; false: real robot'),
        DeclareLaunchArgument('drive_motor', default_value='',
                              description="sim:=false: '' or 555 = GM37-555 (default; firmware env teensy41) | 520 = "
                                          'superseded JGB37-520 (firmware env teensy41_520)'),
        DeclareLaunchArgument('mock', default_value='false',
                              description='sim:=false only: hardware plugin in loopback (no boards needed)'),
        DeclareLaunchArgument('world_name', default_value='challenge',
                              description='sim:=true only: <world name> of the already running world'),
        DeclareLaunchArgument('rigid_suspension', default_value='false'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='swerve_odometry publishes odom -> base_footprint (false when the EKF runs)'),
        DeclareLaunchArgument('leveler', default_value='false', description='start corner_leveler.py'),
        DeclareLaunchArgument('side_drop_guard', default_value='false',
                              description='sim:=false: stop motion towards a drop beside the rover (side ToFs)'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='masqiller_safety supervisor (sim: + teensy_sim; real: board heartbeat from '
                                          'masqiller_hardware); swerve_driver gets speed_scale_topic'),
        DeclareLaunchArgument('driver', default_value='true',
                              description='sim:=false: start swerve_driver + swerve_odometry (false for bench tests)'),
        DeclareLaunchArgument('sensors', default_value='true', description='sim:=false: start the sensor drivers'),
        DeclareLaunchArgument('lidar', default_value='rplidar_a1', description='sim:=false: rplidar_a1 | l2 | none'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('imu_driver', default_value='bno055', description='bno055 | esp32 (micro-ROS board)'),
        DeclareLaunchArgument('tof', default_value='true'),
        DeclareLaunchArgument('shared_params', default_value=os.path.join(BRINGUP, 'config', 'masqiller_shared.yaml')),
        DeclareLaunchArgument('hardware_params', default_value=os.path.join(BRINGUP, 'config', 'hardware.yaml')),
        DeclareLaunchArgument('calibration_params', default_value='',
                              description='sim:=false: calibration_params.yaml from masqiller_calibration calib_merge.py '
                                          '(swerve_driver / swerve_odometry; imu_complementary with imu_filter:=true); '
                                          'URDF overrides: export MASQILLER_CALIBRATION'),
        DeclareLaunchArgument('imu_filter', default_value='false',
                              description='sim:=false: start imu_complementary.py (swerve_sim_env) -> /imu/data_filtered '
                                          '(attitude_source:=filtered); acc_bias from calibration_params '
                                          '(calib_merge.py --imu-level) or env MASQILLER_CALIBRATION_PARAMS'),
        DeclareLaunchArgument('imu_filter_topic', default_value='',
                              description='imu_filter input; empty = /imu/data_raw with imu_driver:=bno055 (its '
                                          '/imu/data has gravity removed), else /imu/data'),
        DeclareLaunchArgument('keep_controller_types', default_value='false',
                              description='true: load the yaml types verbatim (needs position_/velocity_controllers)'),
        GroupAction([spawn], condition=IfCondition(sim)),
        GroupAction([OpaqueFunction(function=real)], condition=UnlessCondition(sim)),
    ])
