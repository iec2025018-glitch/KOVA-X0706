"""Spawn the masqiller rover (package masqiller_description) into an already running world.

  ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon robot:=false     # terminal 1: the world
  ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=challenge  # terminal 2: the robot

world_name is the <world name> of the running SDF (rt_rubicon: challenge, rt_maze: maze,
rt_inspection: inspection, rt_island: moon, yosemite: yosemite_real).

Compatibility layer, the robot package itself is not modified:
* visual STLs that are missing from meshes/visual are drawn with the link's collision shape
  (the real CAD meshes are used automatically as soon as the files exist);
* position_controllers / velocity_controllers are not packaged for this ROS distribution: the same
  controllers (names, joints, /<name>/commands topics) are loaded as
  forward_command_controller/ForwardCommandController with the matching interface;
* /clock is already bridged by the world launch, so it is dropped from the robot's bridge config;
* mimic joints (leaf cascade stages / visual arms) are fixed: this DART build has no mimic constraints.

Spawn once per world start: removing and re-adding a robot with gz_ros2_control crashes gz sim.
"""
import copy
import os
import pathlib
import sys
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# sim-fidelity models (roadmap A5/A6/A8) live next to this file (symlink install: resolve to the source dir)
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import masq_grip            # noqa: E402  A6: per-surface wheel friction / slip
import masq_sensor_noise    # noqa: E402  A8: datasheet sensor noise

PKG = 'masqiller_description'
OUT = pathlib.Path.home() / '.ros' / 'masqiller_sim'
# Ride-height lifts in sim (see fix_urdf): travel margin past 0 .. 0.080 m, DART joint velocity limit (kept out of
# reach, the real 0.012 m/s is applied by lift_actuator.py), self-locking lead-screw friction (N, > 1/4 body weight).
LIFT_MARGIN, LIFT_SIM_VLIM, LIFT_SELF_LOCK = 0.010, 0.5, 150.0
GROUP_TYPES = {
    'position_controllers/JointGroupPositionController': 'position',
    'velocity_controllers/JointGroupVelocityController': 'velocity',
    'effort_controllers/JointGroupEffortController': 'effort',
}


def resolve(uri, share):
    prefix = f'package://{PKG}/'
    return os.path.join(share, uri[len(prefix):]) if uri.startswith(prefix) else None


def fix_urdf(xml, share, ctrl_yaml, sensors=True, cascade=True, drop=(), payload=0.0, payload_xyz=(0.0, 0.0, 0.08),
             preload_shift=0.0, surface='default', sensor_noise='off', notes=None, wheel_collision='cylinder',
             noise_skip=()):
    root = ET.fromstring(xml)
    notes = notes if notes is not None else []
    cfg_dir = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models')
    if preload_shift:
        # what-if for the coilover preload collar: shift every spring's reference (free position) so the
        # static ride position moves by about preload_shift (negative = sits lower, more bump travel)
        for e in root.iter('springReference'):
            e.text = str(float(e.text) + preload_shift)
    # sensors=False: physics-only robot (RTF studies, long driving tests): drop every <sensor>.
    # drop: sensor-name prefixes to drop, e.g. ('tof',) or ('tof', 'd435i')
    for gz in root.findall('gazebo'):
        for sen in list(gz.findall('sensor')):
            if not sensors or any(sen.get('name', '').startswith(d) for d in drop if d):
                gz.remove(sen)
    if payload > 0:
        # payload test: a box of `payload` kg (0.25 x 0.18 x 0.06 m) bolted to base_link (merged into it by the
        # URDF->SDF fixed-joint lumping, so mass, CoG and inertia of the robot all change)
        a, b, c = 0.25, 0.18, 0.06
        ln = ET.SubElement(root, 'link', {'name': 'payload'})
        ine = ET.SubElement(ln, 'inertial')
        ET.SubElement(ine, 'origin', {'xyz': '0 0 0', 'rpy': '0 0 0'})
        ET.SubElement(ine, 'mass', {'value': str(payload)})
        ET.SubElement(ine, 'inertia', {'ixx': str(payload * (b * b + c * c) / 12), 'iyy': str(payload * (a * a + c * c) / 12),
                                       'izz': str(payload * (a * a + b * b) / 12), 'ixy': '0', 'ixz': '0', 'iyz': '0'})
        j = ET.SubElement(root, 'joint', {'name': 'payload_joint', 'type': 'fixed'})
        ET.SubElement(j, 'parent', {'link': 'base_link'}); ET.SubElement(j, 'child', {'link': 'payload'})
        ET.SubElement(j, 'origin', {'xyz': ' '.join(map(str, payload_xyz)), 'rpy': '0 0 0'})
    missing, used = 0, 0
    for link in root.findall('link'):
        cols = [c.find('geometry') for c in link.findall('collision') if c.find('geometry') is not None]
        for vis in list(link.findall('visual')):
            mesh = vis.find('geometry/mesh')
            if mesh is None:
                continue
            path = resolve(mesh.get('filename', ''), share)
            if path and os.path.exists(path):
                mesh.set('filename', 'file://' + path)
                used += 1
                continue
            missing += 1
            if not cols:
                link.remove(vis)
                continue
            # stand-in: the collision shape (collision origin, since the visual origin is the mesh's)
            col = link.find('collision')
            vis.remove(vis.find('geometry'))
            vis.append(copy.deepcopy(cols[0]))
            if vis.find('origin') is not None:
                vis.remove(vis.find('origin'))
            if col.find('origin') is not None:
                vis.insert(0, copy.deepcopy(col.find('origin')))
            cols = []          # one stand-in per link
    for p in root.iter('parameters'):
        p.text = str(ctrl_yaml)
    # DART in this gz-physics has no mimic constraints. cascade=True: each mimic joint stays a real joint,
    # driven by its own position controller that mimic_follower.py feeds with multiplier * master (the
    # belt-cascade stages slide and the 4-bar arms tilt, carrying their mass with them).
    # cascade=False: the old behaviour, mimic joints held fixed at their home pose.
    fixed, followers = set(), []
    for j in root.findall('joint'):
        lim = j.find('limit')
        if j.get('name', '').endswith('_lift_joint') and lim is not None:
            # DART checks a joint's constraints in a fixed order (position limit, velocity limit, servo) and the
            # servo only acts when neither limit is engaged. With the real 0.012 m/s screw speed as the joint
            # velocity limit, any jolt makes gravity hold the carriage on that limit (it creeps down at exactly
            # -12 mm/s with the servo ignored) until it reaches the lower stop, where the position limit then
            # holds it for good: the chassis never rises. So in sim:
            #  - joint velocity limit LIFT_SIM_VLIM (never reached), the 0.012 m/s screw speed is applied to the
            #    commands instead by lift_actuator.py;
            #  - LIFT_MARGIN of travel past each end, so commanded 0 .. 0.080 m never rests on a stop;
            #  - Coulomb friction LIFT_SELF_LOCK N: the T8x2 lead screw is self-locking, so the body cannot sag
            #    before the controllers start (the servo, once active, overrides it).
            lim.set('lower', str(float(lim.get('lower', '0')) - LIFT_MARGIN))
            lim.set('upper', str(float(lim.get('upper', '0.08')) + LIFT_MARGIN))
            lim.set('velocity', str(LIFT_SIM_VLIM))
            dyn = j.find('dynamics')
            if dyn is None:
                dyn = ET.SubElement(j, 'dynamics')
            dyn.set('friction', str(LIFT_SELF_LOCK))
        m = j.find('mimic')
        if m is None:
            continue
        # cascade='stages': only the belt-cascade stages follow; the 4-bar suspension arms (visual linkage, the
        # spring itself is the prismatic suspension joint) are held fixed -> 8 fewer follower joints, faster sim
        if cascade and not (cascade == 'stages' and '_arm_joint' in j.get('name', '')):
            master = m.get('joint')
            if master == 'width_left_joint' and j.get('name').startswith('right_'):
                master = 'width_right_joint'   # in sim the right arm has its own actuator: its stages follow it
            followers.append(f"{j.get('name')}:{master}:{m.get('multiplier', '1')}:{m.get('offset', '0')}")
            j.remove(m)
        else:
            j.set('type', 'fixed')
            fixed.add(j.get('name'))
            for tag in ('mimic', 'limit', 'axis', 'dynamics'):
                for e in j.findall(tag):
                    j.remove(e)
    for rc in root.iter('ros2_control'):
        for j in list(rc.findall('joint')):
            if j.get('name') in fixed:
                rc.remove(j)     # ros2_control rejects fixed joints
            elif j.get('name', '').endswith(('_wheel_joint', '_steer_joint', '_lift_joint')) and \
                    not any(si.get('name') == 'effort' for si in j.findall('state_interface')):
                # joint torque / force (from the joint transmitted wrench): motor load for the A5 motor model
                ET.SubElement(j, 'state_interface', {'name': 'effort'})
            if j.get('name', '').endswith('_lift_joint') and j.find('limits') is None:
                # ros2_control would rate-limit with the sim velocity limit above; lift_actuator.py does the real
                # 0.012 m/s instead.
                ET.SubElement(j, 'limits', {'enable': 'false'})
        if cascade:
            have = {j.get('name'): j for j in rc.findall('joint')}
            for f in followers:
                je = have.get(f.split(':')[0])        # the xacro may already list it (state only): reuse that entry
                if je is None:
                    je = ET.SubElement(rc, 'joint', {'name': f.split(':')[0]})
                for c in list(je):
                    je.remove(c)
                ET.SubElement(je, 'command_interface', {'name': 'position'})
                ET.SubElement(je, 'state_interface', {'name': 'position'})
                ET.SubElement(je, 'state_interface', {'name': 'velocity'})
    if wheel_collision == 'sphere':
        # contact test: a sphere of the wheel radius instead of the 30 mm wide cylinder. DART's ODE collision
        # detector handles sphere vs heightfield/mesh robustly; cylinders sank 7-15 mm into the Rubicon heightmap.
        for link in root.findall('link'):
            if link.get('name', '').endswith('_wheel'):
                for col in link.findall('collision'):
                    cyl = col.find('geometry/cylinder')
                    if cyl is not None:
                        g = col.find('geometry'); g.remove(cyl); ET.SubElement(g, 'sphere', {'radius': cyl.get('radius')})
        notes.append('wheel collision: sphere')
    notes.append(masq_grip.apply(root, surface, cfg_dir))
    notes.append(masq_sensor_noise.apply(root, sensor_noise, cfg_dir, skip=noise_skip))
    return ET.tostring(root, encoding='unicode'), used, missing, followers


def controller_yaml(share):
    src = yaml.safe_load(open(os.path.join(share, 'config', 'ros2_controllers.yaml')))
    cm = src['controller_manager']['ros__parameters']
    for name, val in list(cm.items()):
        if isinstance(val, dict) and val.get('type') in GROUP_TYPES:
            iface = GROUP_TYPES[val['type']]
            val['type'] = 'forward_command_controller/ForwardCommandController'
            src.setdefault(name, {'ros__parameters': {}})['ros__parameters']['interface_name'] = iface
    return src


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = get_package_share_directory(PKG)
    OUT.mkdir(parents=True, exist_ok=True)
    ctrl = OUT / 'controllers.yaml'
    cy0 = controller_yaml(share)
    if arg('controller_rate'):
        # RTF/test option: controller_manager (and so /joint_states, every controller) at another rate in sim time
        cy0['controller_manager']['ros__parameters']['update_rate'] = int(arg('controller_rate'))
    ctrl.write_text(yaml.safe_dump(cy0, sort_keys=False))
    bridge_src = [b for b in yaml.safe_load(open(os.path.join(share, 'config', 'gz_bridge.yaml')))
                  if b.get('ros_topic_name') != '/clock']
    bridge = OUT / 'bridge.yaml'
    tof_cone = arg('tof_output') == 'cone_min'
    cfg_dir = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models')

    doc = xacro.process_file(os.path.join(share, 'urdf', 'masqiller.urdf.xacro'),
                             mappings={'sim': 'true', 'rigid_suspension': arg('rigid_suspension')})
    notes = []
    urdf, used, missing, followers = fix_urdf(doc.toxml(), share, ctrl, sensors=arg('sensors') == 'true',
                                              cascade={'true': True, 'false': False}.get(arg('cascade'), arg('cascade')),
                                              drop=tuple(arg('drop_sensors').split(',')),
                                              payload=float(arg('payload_kg')),
                                              payload_xyz=tuple(float(v) for v in arg('payload_xyz').split()),
                                              preload_shift=float(arg('spring_preload_shift')),
                                              surface=arg('surface'), sensor_noise=arg('sensor_noise'), notes=notes,
                                              wheel_collision=arg('wheel_collision'),
                                              noise_skip=('tof',) if tof_cone else ())
    present = {e.get('name') for e in ET.fromstring(urdf).iter('sensor')}
    tofs = sorted(n[len('tof_'):] for n in present if n and n.startswith('tof_'))
    if tof_cone and tofs:
        # ros_gz_bridge keeps only the middle row of a gz LaserScan grid: bridge each ToF's full point grid instead,
        # tof_cone_min.py publishes /tof/<name> with the cone minimum (one value in all 5 ranges, as the firmware)
        bridge_src = [b for b in bridge_src if not str(b.get('ros_topic_name', '')).startswith('/tof/')] + [
            {'ros_topic_name': f'/tof/{n}/points', 'gz_topic_name': f'/tof/{n}/points',
             'ros_type_name': 'sensor_msgs/msg/PointCloud2', 'gz_type_name': 'gz.msgs.PointCloudPacked',
             'direction': 'GZ_TO_ROS'} for n in tofs]
        notes.append(f'ToF: cone minimum of the 5x5 grid ({len(tofs)} sensors, tof_cone_min.py)')
    bridge.write_text(yaml.safe_dump(bridge_src, sort_keys=False))
    if followers:
        cy = yaml.safe_load(ctrl.read_text())
        cy['controller_manager']['ros__parameters']['follower_controller'] = {
            'type': 'forward_command_controller/ForwardCommandController'}
        cy['follower_controller'] = {'ros__parameters': {'joints': [f.split(':')[0] for f in followers],
                                                         'interface_name': 'position'}}
        ctrl.write_text(yaml.safe_dump(cy, sort_keys=False))
    (OUT / 'masqiller_sim.urdf').write_text(urdf)
    msg = f'[masqiller] {used} CAD meshes, {missing} missing (drawn as collision shapes); ' + '; '.join(n for n in notes if n)

    sim = {'use_sim_time': True}
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': urdf}, sim])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', arg('world_name'), '-string', urdf, '-name', arg('name'),
                            '-x', arg('x'), '-y', arg('y'), '-z', arg('z'), '-Y', arg('yaw')])
    br = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
              parameters=[{'config_file': str(bridge)}, sim])

    def spawner(name, ros_args=()):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    # generous timeouts: on heavy worlds (Yosemite, RTF < 0.5) a controller switch can take > 10 s
                    arguments=[name, '--controller-manager', '/controller_manager', '--param-file', str(ctrl),
                               '--controller-manager-timeout', '120', '--service-call-timeout', '60',
                               '--switch-timeout', '60'] + [a for r in ros_args for a in ('--controller-ros-args', r)])

    # Everyone (driver, leveler, demos) keeps publishing lift targets on /lift_controller/commands; lift_actuator.py
    # applies the lead-screw speed and feeds the controller, whose input is remapped to /lift_controller/slewed.
    lift_spawner = spawner('lift_controller', ('-r /lift_controller/commands:=/lift_controller/slewed',))

    jsb = spawner('joint_state_broadcaster')
    # A5 motor model: drivers keep publishing wheel speeds on /wheel_controller/commands; motor_model.py turns them
    # into what the real DC motors can do (torque-speed curve, current limit, battery sag) on /wheel_controller/motor
    motor_on = arg('motor_model') == 'true'
    wheel_spawner = spawner('wheel_controller', ('-r /wheel_controller/commands:=/wheel_controller/motor',) if motor_on else ())
    motor = [Node(package='swerve_sim_env', executable='motor_model.py', output='screen',
                  parameters=[sim, {'config': os.path.join(get_package_share_directory('swerve_sim_env'), 'config',
                                                           'masqiller_models', 'motor_model.yaml'),
                                      'variant': arg('motor_variant')}])] if motor_on else []
    others = [spawner(n) for n in ('width_controller', 'steering_controller')
              + (('follower_controller',) if followers else ())] + [lift_spawner, wheel_spawner]
    lift_act = Node(package='swerve_sim_env', executable='lift_actuator.py', output='screen', parameters=[sim])
    follower = [Node(package='swerve_sim_env', executable='mimic_follower.py', output='screen',
                     parameters=[sim, {'followers': followers}])] if followers else []
    # Stage D1 stability guard: live tip margin; slows, blocks narrowing and module swings, stops near the limit.
    # Commands still go to /cmd_vel and /track_width_offset; the driver then listens to the *_safe topics.
    guard_on = arg('stability_guard') == 'true'
    driver = Node(package=PKG, executable='swerve_driver.py', output='screen', parameters=[sim],
                  remappings=[('/cmd_vel', '/cmd_vel_safe'), ('/track_width_offset', '/track_width_offset_safe')]
                  if guard_on else [])
    # wheel odometry -> /odom; it also publishes the odom -> base_footprint TF until an EKF takes that over
    odom = Node(package=PKG, executable='swerve_odometry.py', output='screen',
                parameters=[sim, {'publish_tf': LaunchConfiguration('odom_tf').perform(context) == 'true'}])
    # optional active posture (corner lifts): load balance + body levelling, see corner_leveler.py
    # Gazebo's IMU orientation is ground truth even with noise on; with imu_filter the attitude comes from a
    # complementary filter on the (noisy) gyro + accel instead, as on the real robot. auto = on when sensor_noise != off
    filt = arg('imu_filter') == 'true' or (arg('imu_filter') == 'auto' and arg('sensor_noise') != 'off')
    imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',
                     parameters=[sim])] if filt else []
    leveler = [Node(package=PKG, executable='corner_leveler.py', output='screen',
                    remappings=[('/imu/data', '/imu/data_filtered')] if filt else [],
                    parameters=[sim, {'level_body': arg('level_body') == 'true'}])] if arg('leveler') == 'true' else []
    guard = [Node(package=PKG, executable='stability_guard.py', output='screen', parameters=[sim],
                  remappings=[('/imu/data', '/imu/data_filtered')] if filt else [])] if guard_on else []
    # sensor realism extras
    tof_relay = [Node(package='swerve_sim_env', executable='tof_cone_min.py', output='screen',
                      parameters=[sim, {'sensors': tofs}, {f'noise_{k}': v for k, v in
                                                          masq_sensor_noise.tof_relay_noise(arg('sensor_noise'), cfg_dir).items()}])
                 ] if tof_cone and tofs else []
    noise_on = not masq_sensor_noise.is_off(arg('sensor_noise'))
    want = lambda n: arg(n) == 'true' or (arg(n) == 'auto' and noise_on)  # noqa: E731
    extras = []
    dn = masq_sensor_noise.depth_noise_params(arg('sensor_noise') if noise_on else 'datasheet', cfg_dir)
    if want('depth_noise') and 'd435i' in present and dn:
        extras.append(Node(package='swerve_sim_env', executable='depth_noise.py', output='screen', parameters=[sim, dn]))
        msg += f"; depth_noise.py -> {dn['out_topic']} (k {dn['k']:.5f} 1/m)"
    sd = masq_sensor_noise.sensor_delay_params(arg('sensor_noise') if noise_on else 'datasheet', cfg_dir)
    if want('sensor_delay') and present and sd:
        extras.append(Node(package='swerve_sim_env', executable='sensor_delay.py', output='screen', parameters=[sim, sd]))
        msg += f"; sensor_delay.py: {len(sd['topics'])} topics -> *{sd['suffix']}"
    return [LogInfo(msg=msg), rsp, spawn, br, jsb] + tof_relay + extras + [
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=others + [lift_act, driver, odom] + follower + imu_filt + leveler + guard + motor))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world_name', default_value='challenge'),
        DeclareLaunchArgument('name', default_value='masqiller'),
        DeclareLaunchArgument('x', default_value='-6.5'),
        DeclareLaunchArgument('y', default_value='-2.5'),
        DeclareLaunchArgument('z', default_value='4.0'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
        DeclareLaunchArgument('rigid_suspension', default_value='false'),
        DeclareLaunchArgument('cascade', default_value='true', description='true: belt-cascade stages and 4-bar arms move (mimic followers); stages: only the belt stages move; false: all held fixed'),
        DeclareLaunchArgument('sensors', default_value='true', description='false: no LiDAR/camera/ToF/IMU (physics only)'),
        DeclareLaunchArgument('spring_preload_shift', default_value='0', description='what-if: move the static ride position of every spring (m, negative = more bump travel)'),
        DeclareLaunchArgument('leveler', default_value='false', description='true: corner lifts balance wheel loads (and level the body)'),
        DeclareLaunchArgument('level_body', default_value='true', description='with leveler: also level roll/pitch from the IMU'),
        DeclareLaunchArgument('drop_sensors', default_value='', description='comma list of sensor-name prefixes to leave out, e.g. tof or tof,d435i'),
        DeclareLaunchArgument('payload_kg', default_value='0', description='extra payload box bolted to base_link (kg)'),
        DeclareLaunchArgument('payload_xyz', default_value='0 0 0.08', description='payload CoG in base_link (m)'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='wheel odometry publishes odom -> base_footprint (set false when the EKF runs)'),
        DeclareLaunchArgument('surface', default_value='default',
                              description='A6 wheel-ground preset from config/masqiller_models/grip_presets.yaml (default = mu 1.0, no slip model)'),
        DeclareLaunchArgument('sensor_noise', default_value='off',
                              description='A8 sensor noise level: off | datasheet | x2 (config/masqiller_models/sensor_noise.yaml)'),
        DeclareLaunchArgument('tof_output', default_value='cone_min',
                              description='ToF LaserScans: cone_min = min over the 5x5 grid in all 5 ranges (VL53L1X / firmware, '
                                          'tof_cone_min.py) | middle_row = old ros_gz_bridge output (middle row of the grid)'),
        DeclareLaunchArgument('depth_noise', default_value='auto',
                              description='A8 depth_noise.py (k z^2 depth sigma -> /camera/depth/image_noisy): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('sensor_delay', default_value='auto',
                              description='A8 sensor_delay.py (latency copies <topic>/delayed): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('wheel_collision', default_value='cylinder',
                              description='wheel contact shape: cylinder (CAD) | sphere (robust on heightmaps/meshes)'),
        DeclareLaunchArgument('motor_variant', default_value='',
                              description='with motor_model: JGB37 variant from motor_model.yaml (empty = the yaml default)'),
        DeclareLaunchArgument('stability_guard', default_value='false',
                              description='true: stability_guard.py filters /cmd_vel and /track_width_offset by the live tip margin (Stage D1)'),
        DeclareLaunchArgument('imu_filter', default_value='auto',
                              description='attitude from imu_complementary.py on /imu/data_filtered (leveler uses it): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('motor_model', default_value='false',
                              description='A5: true = wheel commands pass through the DC-motor + battery model (motor_model.py)'),
        DeclareLaunchArgument('controller_rate', default_value='',
                              description='controller_manager update rate in Hz (empty = ros2_controllers.yaml, 100)'),
        OpaqueFunction(function=setup),
    ])
