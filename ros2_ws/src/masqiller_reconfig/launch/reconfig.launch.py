"""Reconfiguration stack (roadmap D2 / E3 / D5): policy + corner leveler + lift arbiter (+ behaviour tree).

  ros2 launch masqiller_reconfig reconfig.launch.py [mode:=anticipatory|reactive|fixed] [bt:=true backend:=follow|nav2]

Start the robot with the stock leveler OFF (spawn_masqiller.launch.py leveler:=false, the default) and, recommended,
stability_guard:=true. This launch runs its own corner_leveler.py (unchanged code) with two remaps so nothing fights
over the lifts:
  leveler output /lift_controller/commands -> /corner_leveler/lift_commands   (merged by lift_arbiter.py)
  leveler input  /ride_height              -> /reconfig/ride_height           (the policy's common lift)
lift_arbiter.py is then the only writer of /lift_controller/commands (override > leveler > base), and
reconfig_policy.py the only writer of /track_width_offset (the leveler's width_command is forced off; its width_hint
becomes a policy requirement). leveler_profile / leveler_imu as in spawn_masqiller.launch.py. The driver never
sees /ride_height, so it does not write the lifts either. arbiter:=false: no leveler, no arbiter, the policy publishes
/ride_height and the driver applies it to all four lifts.
Inputs the policy uses when present: /elevation_map/cells (masqiller_navigation terrain.launch.py), /stability/*
(stability_guard), /terrain/wheel_states (masqiller_recovery terrain_proprioception.launch.py), /perception/mu_ahead.
attitude_source:=gt|filtered|fused (default: env MASQILLER_ATTITUDE_SOURCE, else gt): roll/pitch topic for every IMU consumer, gt = /imu/data (Gazebo ground-truth orientation in sim), filtered = /imu/data_filtered (imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py); an explicit topic argument still wins.
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'masqiller_reconfig'


def setup(context):
    a = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'reconfig.yaml')
    sim = {'use_sim_time': a('sim') == 'true'}
    arb = a('arbiter') == 'true'
    imu = a('imu_topic') or {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}.get(a('attitude_source'), '/imu/data')
    pol = {'mode': a('mode'), 'imu_topic': imu, 'height_topic': '/reconfig/ride_height' if arb else '/ride_height'}
    if a('chassis_feedback') == 'true':
        pol['width_topic'] = '/chassis/width_measured'
    if a('motor_variant'):
        pol['motor_variant'] = a('motor_variant')
    if a('fixed_width'):
        pol['fixed_width'] = float(a('fixed_width'))
    if a('fixed_height'):
        pol['fixed_height'] = float(a('fixed_height'))
    # 1 Jan 2027 (change 62): the sim's lifts are DC gearmotors at 8 mm/s (reconfig.yaml h_rate 0.012 = the old stepper,
    # still used on the robot and with lift_motor:=stepper)
    dc = a('sim') == 'true' and a('lift_motor') != 'stepper'
    if dc:
        pol['h_rate'] = 0.008
    nodes = [Node(package=PKG, executable='reconfig_policy.py', name='reconfig_policy', output='screen',
                  parameters=[cfg, sim, pol])]
    if arb:
        # same profiles as spawn_masqiller.launch.py (leveler_profile / leveler_imu), plus leveler_params (JSON) for any
        # other corner_leveler parameter. width_command is always forced off here: reconfig_policy is the only width
        # writer; the leveler's /corner_leveler/width_hint is read by the policy as a minimum-width requirement.
        lev = {'level_body': a('level_body') == 'true', 'imu_topic': imu}
        if a('leveler_profile') == 'load_balance':
            lev.update({'load_mode': 'load', 'lean_mode': 'centre', 'traction_mode': True, 'width_hint': True,
                        'tilt_source': 'auto', 'yaw_feedforward': True})
        if a('leveler_imu'):
            lev.update({'imu_topic': a('leveler_imu'), 'tilt_source': 'auto'})
        if a('leveler_params'):
            lev.update(json.loads(a('leveler_params')))
        lev['width_command'] = False
        nodes += [
            Node(package='masqiller_description', executable='corner_leveler.py', name='corner_leveler', output='screen',
                 parameters=[sim, lev],
                 remappings=[('/lift_controller/commands', '/corner_leveler/lift_commands'),
                             ('/ride_height', '/reconfig/ride_height')]),
            Node(package=PKG, executable='lift_arbiter.py', name='lift_arbiter', output='screen',
                 parameters=[cfg, sim, {'base_topic': '/reconfig/ride_height'}])]
    if a('bt') == 'true':
        bt = {'backend': a('backend'), 'imu_topic': imu}
        if a('sim') == 'true' and not a('motor_variant').startswith('jgb'):
            # GM37-555 draws more than the 520 the escape default (0.85 A) was set for
            bt['escape_params'] = json.dumps({'stall_current': 4.5})
        if a('waypoints'):
            bt['waypoints'] = [p for p in a('waypoints').split(';') if p]
        nodes.append(Node(package=PKG, executable='mission_bt.py', name='mission_bt', output='screen',
                          parameters=[cfg, sim, bt]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('mode', default_value='anticipatory', description='anticipatory | reactive | fixed'),
        DeclareLaunchArgument('fixed_width', default_value='', description='mode fixed: width offset (m)'),
        DeclareLaunchArgument('fixed_height', default_value='', description='mode fixed: ride height (m)'),
        DeclareLaunchArgument('arbiter', default_value='true', description='run corner_leveler + lift_arbiter'),
        DeclareLaunchArgument('level_body', default_value='true', description='leveler levels roll/pitch (lean)'),
        DeclareLaunchArgument('leveler_profile', default_value='default',
                              description='corner_leveler profile: default | load_balance (as spawn_masqiller.launch.py)'),
        DeclareLaunchArgument('leveler_imu', default_value='', description="leveler IMU topic (tilt_source auto)"),
        DeclareLaunchArgument('leveler_params', default_value='', description='JSON dict of extra corner_leveler params '
                              '(width_command is always forced false: the policy is the only width writer)'),
        DeclareLaunchArgument('motor_variant', default_value='',
                              description='JGB37 variant for the climb limit (same as spawn motor_variant; empty = yaml default)'),
        DeclareLaunchArgument('lift_motor', default_value=os.environ.get('MASQ_LIFT_MOTOR', ''),
                              description="sim lift motor, as spawn: '' / dc (8 mm/s) | stepper (12 mm/s)"),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', 'gt'),
                              description='gt | filtered | fused: roll/pitch source (sets the topic below when it is empty)'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='policy / leveler / mission_bt IMU (empty = from attitude_source)'),
        DeclareLaunchArgument('chassis_feedback', default_value=os.environ.get('MASQ_CHASSIS_FEEDBACK') or 'false',
                              description='true: the policy uses the measured width (spawn with chassis_feedback:=true)'),
        DeclareLaunchArgument('bt', default_value='false', description='run mission_bt.py'),
        DeclareLaunchArgument('backend', default_value='follow', description='follow | nav2'),
        DeclareLaunchArgument('waypoints', default_value='', description='follow backend: "x,y;x,y;..." in odom'),
        OpaqueFunction(function=setup),
    ])
