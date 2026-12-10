"""Reconfiguration stack (roadmap D2 / E3 / D5): policy + corner leveler + lift arbiter (+ behaviour tree).

  ros2 launch masqiller_reconfig reconfig.launch.py [mode:=anticipatory|reactive|fixed] [bt:=true backend:=follow|nav2]

Start the robot with the stock leveler OFF (spawn_masqiller.launch.py leveler:=false, the default) and, recommended,
stability_guard:=true. This launch runs its own corner_leveler.py (unchanged code) with two remaps so nothing fights
over the lifts:
  leveler output /lift_controller/commands -> /corner_leveler/lift_commands   (merged by lift_arbiter.py)
  leveler input  /ride_height              -> /reconfig/ride_height           (the policy's common lift)
lift_arbiter.py is then the only writer of /lift_controller/commands (override > leveler > base). The driver never
sees /ride_height, so it does not write the lifts either. arbiter:=false: no leveler, no arbiter, the policy publishes
/ride_height and the driver applies it to all four lifts.
Inputs the policy uses when present: /elevation_map/cells (masqiller_navigation terrain.launch.py), /stability/*
(stability_guard), /terrain/wheel_states (masqiller_recovery terrain_proprioception.launch.py), /perception/mu_ahead.
"""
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
    imu = a('imu_topic')
    pol = {'mode': a('mode'), 'imu_topic': imu, 'height_topic': '/reconfig/ride_height' if arb else '/ride_height'}
    if a('fixed_width'):
        pol['fixed_width'] = float(a('fixed_width'))
    if a('fixed_height'):
        pol['fixed_height'] = float(a('fixed_height'))
    nodes = [Node(package=PKG, executable='reconfig_policy.py', name='reconfig_policy', output='screen',
                  parameters=[cfg, sim, pol])]
    if arb:
        nodes += [
            Node(package='masqiller_description', executable='corner_leveler.py', name='corner_leveler', output='screen',
                 parameters=[sim, {'level_body': a('level_body') == 'true'}],
                 remappings=[('/lift_controller/commands', '/corner_leveler/lift_commands'),
                             ('/ride_height', '/reconfig/ride_height')] + ([('/imu/data', imu)] if imu != '/imu/data' else [])),
            Node(package=PKG, executable='lift_arbiter.py', name='lift_arbiter', output='screen',
                 parameters=[cfg, sim, {'base_topic': '/reconfig/ride_height'}])]
    if a('bt') == 'true':
        bt = {'backend': a('backend'), 'imu_topic': imu}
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
        DeclareLaunchArgument('imu_topic', default_value='/imu/data', description='/imu/data_filtered with sensor noise'),
        DeclareLaunchArgument('bt', default_value='false', description='run mission_bt.py'),
        DeclareLaunchArgument('backend', default_value='follow', description='follow | nav2'),
        DeclareLaunchArgument('waypoints', default_value='', description='follow backend: "x,y;x,y;..." in odom'),
        OpaqueFunction(function=setup),
    ])
