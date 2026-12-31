"""Width/height stack of masqiller_reconfig with the demo parameters (reconf_demo.yaml), terrain map and slip detector."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
D = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    cfg, sim = os.path.join(D, 'reconf_demo.yaml'), {'use_sim_time': True}
    N = lambda pkg, ex, par, rm=(): Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim], remappings=list(rm))  # noqa: E731
    # 1 Jan 2027 (change 62): the sim robot has the 555 drive motor and DC lifts (8 mm/s) by default
    mv = os.environ.get('MOTOR', 'gm37_555pm_12v_250rpm_enc')
    m555 = {} if mv.startswith('jgb') else {'current_kout': 0.2294, 'current_i0': 0.25, 'current_stall_torque': 1.43, 'enc_cpr': 836.0}
    lift = {} if os.environ.get('MASQ_LIFT_MOTOR') == 'stepper' else {'h_rate': 0.008}
    return LaunchDescription([
        N('masqiller_navigation', 'elevation_mapper', [share('masqiller_navigation') + '/config/sensors.yaml', {'odom_topic': '/odom_gt'}]),
        N('masqiller_recovery', 'terrain_proprioception', [share('masqiller_recovery') + '/config/terrain_proprioception.yaml'] + ([m555] if m555 else []),
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height',
                                                          'motor_variant': mv, **lift}]),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, {'backend': 'follow', **({'escape_params': '{"stall_current": 4.5}'} if m555 else {})}])])
