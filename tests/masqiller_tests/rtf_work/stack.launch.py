"""rtf_work copy of planning/demo/reconf_demo.launch.py (same nodes, same parameters) with profiling hooks.
Env: PYSPY="name1,name2" runs those nodes under py-spy (raw stacks -> $PYSPY_DIR/<name>.txt)."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
D = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo')
SPY = {x for x in os.environ.get('PYSPY', '').split(',') if x}
SPY_DIR = os.environ.get('PYSPY_DIR', '/tmp')
# FROZEN=<dir>: run the snapshot copies <dir>/<pkg>/<script>.py (and <dir>/<pkg>/config/*.yaml) instead of the live
# packages, which other agents are editing while these A/B runs go on
FROZEN = os.environ.get('FROZEN', '')


def generate_launch_description():
    cfg, sim = os.path.join(D, 'reconf_demo.yaml'), {'use_sim_time': True}

    def N(pkg, ex, par, rm=()):
        pre = (f'{os.path.expanduser("~/.venvs/rtf/bin/py-spy")} record -r 100 --format raw -o {SPY_DIR}/{ex}.txt --'
               if ex in SPY else None)
        if FROZEN and os.path.exists(os.path.join(FROZEN, pkg, ex + '.py')):
            return Node(executable=os.path.join(FROZEN, pkg, ex + '.py'), name=ex, output='screen',
                        parameters=par + [sim], remappings=list(rm), prefix=pre)
        return Node(package=pkg, executable=ex + '.py', name=ex, output='screen', parameters=par + [sim],
                    remappings=list(rm), prefix=pre)

    def cfgf(pkg, f):
        fr = os.path.join(FROZEN, pkg, 'config', f)
        return fr if FROZEN and os.path.exists(fr) else share(pkg) + '/config/' + f
    return LaunchDescription([
        N('masqiller_navigation', 'elevation_mapper', [cfgf('masqiller_navigation', 'sensors.yaml'), {'odom_topic': '/odom_gt'}]),
        N('masqiller_recovery', 'terrain_proprioception', [cfgf('masqiller_recovery', 'terrain_proprioception.yaml')],
          [('/odometry/filtered', '/odom')]),
        N('masqiller_reconfig', 'reconfig_policy', [cfg, {'mode': 'anticipatory', 'height_topic': '/reconfig/ride_height',
                                                          'motor_variant': os.environ.get('MOTOR', 'jgb37_520_12v_330rpm')}]),
        N('masqiller_description', 'corner_leveler', [{'level_body': True, 'width_command': False}],
          [('/lift_controller/commands', '/corner_leveler/lift_commands'), ('/ride_height', '/reconfig/ride_height')]),
        N('masqiller_reconfig', 'lift_arbiter', [cfg, {'base_topic': '/reconfig/ride_height'}]),
        N('masqiller_reconfig', 'mission_bt', [cfg, {'backend': 'follow'}])])
