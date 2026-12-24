"""reconf_demo.launch.py stack for the rear-lidar test; REAR_MODE=before: the pre-24-Dec behaviour (no cloud input to the
elevation map, no direction-aware obstacle stop / blind creep, no BT guard); after: the defaults of the new code."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
D = '/home/asus_kash/swerve_metrics/masqiller_tests/planning/demo'


def generate_launch_description():
    before = os.environ.get('REAR_MODE', 'after') == 'before'
    cfg, sim = os.path.join(D, 'reconf_demo.yaml'), {'use_sim_time': True}
    em = {'odom_topic': '/odom_gt'}
    pol = {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height', 'motor_variant': 'jgb37_520_12v_330rpm'}
    bt = {'backend': 'follow'}
    if before:
        em['cloud_topics'] = ['']
        pol.update(obstacle_stop=False, v_blind=0.0)
        bt['obstacle_guard'] = False
    N = lambda pkg, ex, par, rm=(): Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim], remappings=list(rm))  # noqa: E731
    return LaunchDescription([
        N('masqiller_navigation', 'elevation_mapper', [share('masqiller_navigation') + '/config/sensors.yaml', em]),
        N('masqiller_recovery', 'terrain_proprioception', [share('masqiller_recovery') + '/config/terrain_proprioception.yaml'],
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, pol]),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, bt])])
