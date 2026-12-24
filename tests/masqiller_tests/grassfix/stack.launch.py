"""grassfix stack: the reconf demo stack (planning/demo/reconf_demo.launch.py) + the terrain classifier, with an extra
elevation_mapper parameter file (env GRASSFIX_MAPPER_YAML: vegetation layer on/off) and env MOTOR for the policy."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
DEMO = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo')


def generate_launch_description():
    cfg, sim = os.path.join(DEMO, 'reconf_demo.yaml'), {'use_sim_time': True}
    extra = os.environ.get('GRASSFIX_MAPPER_YAML', '')
    N = lambda pkg, ex, par, rm=(): Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim], remappings=list(rm))  # noqa: E731
    mp = [share('masqiller_navigation') + '/config/sensors.yaml', {'odom_topic': '/odom_gt'}] + ([extra] if extra else [])
    return LaunchDescription([
        N('masqiller_navigation', 'elevation_mapper', mp),
        N('masqiller_recovery', 'terrain_proprioception', [share('masqiller_recovery') + '/config/terrain_proprioception.yaml'],
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height',
                                                          'motor_variant': os.environ.get('MOTOR', 'jgb37_520_12v_330rpm')}]
          + ([os.environ['GRASSFIX_POLICY_YAML']] if os.environ.get('GRASSFIX_POLICY_YAML') else [])),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, {'backend': 'follow'}]),
        Node(package='masqiller_perception', executable='terrain_node', name='terrain_classifier', output='screen',
             parameters=[sim, {'max_rate': 3.0, 'prefix': '/perception'}])])
