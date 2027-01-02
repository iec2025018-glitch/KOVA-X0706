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
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# sim-fidelity models (roadmap A5/A6/A8) live next to this file (symlink install: resolve to the source dir)
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import masq_grip            # noqa: E402  A6: per-surface wheel friction / slip
import masq_sensor_noise    # noqa: E402  A8: datasheet sensor noise
import masq_dds    # noqa: E402  Fast DDS large-data profile (sim default)
import masq_motor_profile  # noqa: E402  opt-in motor_profile:=oneleg

PKG = 'masqiller_description'
ATT_TOPICS = {'gt': '/imu/data', 'filtered': '/imu/data_filtered', 'fused': '/imu/attitude_fused'}
L2_GZ_TOPICS = ('/lidar/points',)   # Unitree L2 (sensor lidar_l2, gz <topic>lidar</topic>): split_l2_bridge
# 24 Dec 2026: generated controllers/bridge/URDF go to a per-GZ_PARTITION subfolder, so parallel sims on this
# machine (different partitions/domains, different sensor sets) no longer overwrite each other's files mid-launch.
OUT = pathlib.Path.home() / '.ros' / 'masqiller_sim' / (os.environ.get('GZ_PARTITION') or 'default')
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
             noise_skip=(), physics_params='', grip_overrides='', sensor_rates=(), sensor_res=()):
    root = ET.fromstring(xml)
    notes = notes if notes is not None else []
    cfg_dir = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models')
    if physics_params:
        notes.append(apply_physics_params(root, physics_params))
    if preload_shift:
        # what-if for the coilover preload collar: shift every spring's reference (free position) so the
        # static ride position moves by about preload_shift (negative = sits lower, more bump travel)
        for e in root.iter('springReference'):
            e.text = str(float(e.text) + preload_shift)
        for pl in spring_plugins(root).values():          # explicit spring-damper (11 Dec 2026): its target
            e = pl.find('initial_position')
            e.text = str(float(e.text) + preload_shift)
    # sensors=False: physics-only robot (RTF studies, long driving tests): drop every <sensor>.
    # drop: sensor-name prefixes to drop, e.g. ('tof',) or ('tof', 'd435i')
    for gz in root.findall('gazebo'):
        for sen in list(gz.findall('sensor')):
            if not sensors or any(sen.get('name', '').startswith(d) for d in drop if d):
                gz.remove(sen)
                continue
            # sensor_rates: (prefix, Hz) overrides of <update_rate> (test configs: less rendering per sim second)
            for pre, hz in sensor_rates:
                if sen.get('name', '').startswith(pre) and sen.find('update_rate') is not None:
                    sen.find('update_rate').text = str(hz)
                    break
            # sensor_res: (prefix, W, H) overrides of a camera's <image> size (grassfix v9: the rear colour camera at
            # 320x240 is enough for the per-hit colour test; fewer pixels to render and to bridge)
            for pre, w, h in sensor_res:
                im = sen.find('camera/image')
                if sen.get('name', '').startswith(pre) and im is not None:
                    for tag, val in (('width', w), ('height', h)):
                        (im.find(tag) if im.find(tag) is not None else ET.SubElement(im, tag)).text = str(val)
                    break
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
    notes.append(masq_grip.apply(root, surface, cfg_dir, overrides=grip_overrides))
    notes.append(masq_sensor_noise.apply(root, sensor_noise, cfg_dir, skip=noise_skip))
    return ET.tostring(root, encoding='unicode'), used, missing, followers


def width_force_drive(urdf, limit):
    """Drive the width joints with a gz JointPositionController in force mode, force clamped to +-limit; the
    ros2_control command interface is removed so nothing else drives the joint. (The position interface also obeys
    the URDF <limit effort> - checked 31 Dec with 0.5 N and width_assist:=false - so lowering that would do too.)"""
    root = ET.fromstring(urdf)
    names = ('width_left_joint', 'width_right_joint')
    found = 0
    for rc2 in root.findall('ros2_control'):
        for j in rc2.findall('joint'):
            if j.get('name') in names:
                for ci in j.findall('command_interface'):
                    j.remove(ci)
                    found += 1
    if found != 2:
        raise RuntimeError(f'width_effort: expected 2 width command interfaces, found {found}')
    for side, jn in zip(('left', 'right'), names):
        pl = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin', filename='gz-sim-joint-position-controller-system',
                           name='gz::sim::systems::JointPositionController')
        for tag, val in (('joint_name', jn), ('topic', f'/width_force/{side}'), ('initial_position', 0),
                         ('p_gain', 4000), ('i_gain', 0), ('d_gain', 300), ('i_max', 0), ('i_min', 0),
                         ('cmd_max', limit), ('cmd_min', -limit), ('use_velocity_commands', 'false')):
            ET.SubElement(pl, tag).text = str(val)
    return ET.tostring(root, encoding='unicode')


def spring_plugins(root):
    """{suspension joint: <plugin>} of the explicit spring-damper (spring-load audit 11 Dec 2026: a
    JointPositionController in force mode, p_gain = K, d_gain = D, initial_position = free position q_ref) that
    replaced <springStiffness>/<springReference> + <dynamics damping> (DART's implicit spring biased the load)"""
    out = {}
    for gz in root.findall('gazebo'):
        for pl in gz.findall('plugin'):
            jn = (pl.findtext('joint_name') or '').strip()
            if jn.endswith('_suspension_joint') and 'JointPositionController' in (pl.get('name') or '') \
                    and pl.find('initial_position') is not None:
                out[jn] = pl
    return out


def apply_physics_params(root, path):
    """Opt-in (launch arg physics_params:=<yaml>, default '' = nothing changed): measured physics from the sysid
    exporter (~/swerve_metrics/sysid/export_sim.py). YAML:
      joints: {<joint>: {spring_stiffness: N/m, spring_reference: m, damping: N s/m, friction: N}}   (any subset)
      links:  {<link>: {mass: kg, com: [x, y, z], inertia: {ixx: .., iyy: .., izz: .., ixy: .., ixz: .., iyz: ..}}}
    Spring keys need the sprung URDF (rigid_suspension:=false); a joint or link that is not in the URDF is an error.
    Suspension joints with the explicit spring-damper plugin (11 Dec 2026): spring_stiffness -> p_gain,
    spring_reference -> initial_position (free position), damping -> d_gain (the joint's <dynamics damping> stays 0,
    an implicit DART damper would bring the spring-load bias back)."""
    cfg = yaml.safe_load(open(path)) or {}
    joints = {j.get('name'): j for j in root.findall('joint')}
    links = {l.get('name'): l for l in root.findall('link')}
    springs = spring_plugins(root)
    n = 0
    for jn, d in (cfg.get('joints') or {}).items():
        if jn not in joints:
            raise ValueError(f'physics_params {path}: joint {jn!r} not in the URDF')
        j = joints[jn]
        if jn in springs:
            pl = springs[jn]
            for k, tag in (('spring_stiffness', 'p_gain'), ('spring_reference', 'initial_position'),
                           ('damping', 'd_gain')):
                if k in d:
                    pl.find(tag).text = f'{float(d[k]):g}'
            d = {k: v for k, v in d.items() if k not in ('spring_stiffness', 'spring_reference', 'damping')}
        if 'damping' in d or 'friction' in d:
            dyn = j.find('dynamics')
            if dyn is None:
                dyn = ET.SubElement(j, 'dynamics')
            for k in ('damping', 'friction'):
                if k in d:
                    dyn.set(k, f'{float(d[k]):g}')
        if 'spring_stiffness' in d or 'spring_reference' in d:
            gz = next((g for g in root.findall('gazebo') if g.get('reference') == jn), None)
            if gz is None:
                gz = ET.SubElement(root, 'gazebo', {'reference': jn})
            for k, tag in (('spring_stiffness', 'springStiffness'), ('spring_reference', 'springReference')):
                if k in d:
                    e = gz.find(tag)
                    if e is None:
                        e = ET.SubElement(gz, tag)
                    e.text = f'{float(d[k]):g}'
        n += 1
    for ln, d in (cfg.get('links') or {}).items():
        if ln not in links:
            raise ValueError(f'physics_params {path}: link {ln!r} not in the URDF')
        ine = links[ln].find('inertial')
        if ine is None:
            ine = ET.SubElement(links[ln], 'inertial')
        if 'mass' in d:
            m = ine.find('mass')
            if m is None:
                m = ET.SubElement(ine, 'mass')
            m.set('value', f"{float(d['mass']):g}")
        if 'com' in d:
            o = ine.find('origin')
            if o is None:
                o = ET.SubElement(ine, 'origin', {'rpy': '0 0 0'})
            o.set('xyz', ' '.join(f'{float(v):g}' for v in d['com']))
        if 'inertia' in d:
            i = ine.find('inertia')
            if i is None:
                i = ET.SubElement(ine, 'inertia')
            for k, v in d['inertia'].items():
                i.set(k, f'{float(v):g}')
        n += 1
    return f'physics_params {os.path.basename(path)}: {n} joint/link overrides'


def add_kinematic_imu(urdf, source, cutoff='', debug_csv='', notes=None):
    """imu_accel_source: kinematic (default since SWITCH_PLAN) | gz (old: one DART sample per output, aliases the 50 Hz
    wheel-command impulses: 0.2x-7.8x the true acceleration by sampling phase) | diagnose. kinematic adds the KinematicImu model
    plugin (swerve_sim_env src/masqiller/kinematic_imu.cc): every gz IMU of the robot then takes its acceleration
    from d/dt of the sensor point's true velocity at the physics rate, low-passed to the BMI088 accelerometer
    bandwidth (normal mode: ODR 100 Hz -> 40 Hz, 200 Hz -> 80 Hz), instead of one per-step DART sample; gravity,
    noise, gyro and topics stay those of the gz IMU. diagnose: plugin loaded but the gz value is kept (logging only)."""
    source = (source or 'gz').strip().lower()
    if source == 'gz':
        return urdf
    if source not in ('kinematic', 'diagnose'):
        raise ValueError(f'imu_accel_source must be gz | kinematic | diagnose, not {source!r}')
    root = ET.fromstring(urdf)
    if not any(s.find('imu') is not None or s.get('type') == 'imu' for s in root.iter('sensor')):
        if notes is not None:
            notes.append(f'imu_accel_source={source}: no IMU in the URDF, plugin not added')
        return urdf
    pl = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
                       {'filename': 'gz-sim-masq-kinematic-imu-system', 'name': 'masqiller::KinematicImu'})
    ET.SubElement(pl, 'mode').text = source
    if cutoff:
        ET.SubElement(pl, 'cutoff_hz').text = str(float(cutoff))
    if debug_csv:
        ET.SubElement(pl, 'debug_csv').text = debug_csv
    if notes is not None:
        notes.append(f'IMU accel: {source} (KinematicImu, low-pass {cutoff + " Hz" if cutoff else "BMI088 table"})')
    return ET.tostring(root, encoding='unicode')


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
    masq_motor_profile.apply(context)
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
                             mappings={'sim': 'true', 'rigid_suspension': arg('rigid_suspension'),
                                       'electronics': arg('electronics')})
    notes = []
    # m3 (risk suite 24 Dec): the xacro default is electronics:=false (CAD + 555 motors = 15.68 kg), but the 555
    # nav/slope overlays, grip_presets wheel_normal_force 40 N and the slip models assume 16.307 kg (with electronics
    # + large pack). The sim now spawns that robot by default; electronics:=false (or MASQILLER_ELECTRONICS=false)
    # restores the pre-fix 15.68 kg robot.
    notes.append(f"electronics {arg('electronics')}")
    urdf, used, missing, followers = fix_urdf(doc.toxml(), share, ctrl, sensors=arg('sensors') == 'true',
                                              cascade={'true': True, 'false': False}.get(arg('cascade'), arg('cascade')),
                                              drop=tuple(arg('drop_sensors').split(',')),
                                              payload=float(arg('payload_kg')),
                                              payload_xyz=tuple(float(v) for v in arg('payload_xyz').split()),
                                              preload_shift=float(arg('spring_preload_shift')),
                                              surface=arg('surface'), sensor_noise=arg('sensor_noise'), notes=notes,
                                              wheel_collision=arg('wheel_collision'),
                                              noise_skip=('tof',) if tof_cone else (),
                                              physics_params=arg('physics_params'), grip_overrides=arg('grip_overrides'),
                                              sensor_rates=tuple((kv.split(':')[0], float(kv.split(':')[1]))
                                                                 for kv in arg('sensor_rates').split(',') if ':' in kv),
                                              sensor_res=tuple((kv.split(':')[0], int(kv.split(':')[1].split('x')[0]),
                                                                int(kv.split(':')[1].split('x')[1]))
                                                               for kv in arg('sensor_res').split(',') if ':' in kv))
    urdf = masq_motor_profile.urdf(context, urdf)   # opt-in motor_profile:=oneleg
    if arg('width_effort'):   # opt-in: force-limited width drive (default: position interface, URDF limit 300 N)
        if arg('timing') not in ('', 'off'):
            raise RuntimeError('width_effort and timing:= cannot be combined')
        urdf = width_force_drive(urdf, float(arg('width_effort')))
        notes.append(f"width_effort {float(arg('width_effort'))} N per width joint (force-mode drive)")
    urdf = add_kinematic_imu(urdf, arg('imu_accel_source'), arg('imu_accel_cutoff'), arg('imu_accel_debug_csv'), notes)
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
    # opt-in timing layer (timing:=realistic|passthrough|stress, default off = nothing below changes): the plant-side
    # sensor topics move to /sim_true/..., teensy_emulator.py / timing_relay.py publish the usual names late
    timing = arg('timing').strip().lower()
    timing_on = timing not in ('', 'off', 'false')
    TRUE = '/sim_true'
    if timing_on:
        # imported only when used, so the default launch does not depend on it
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'roboterrain'))
        import timing_common  # noqa: E402
        tm = timing_common.load_model('', timing, arg('timing_overrides'))      # fails early on a bad profile
        moved = set(tm['imu']['topics'])
        if tm['lidar'].get('enabled', True):
            moved.add(tm['lidar']['topic'])
        if tm['camera'].get('enabled', True):
            moved |= set(tm['camera']['topics'])
        for b in bridge_src:
            if b.get('ros_topic_name') in moved:
                b['ros_topic_name'] = TRUE + b['ros_topic_name']
        notes.append(f'timing layer {timing}: {len(moved)} sensor topics via {TRUE}/*, /joint_states + wheel/steering '
                     'commands via teensy_emulator.py')
        # own file: ~/.ros/masqiller_sim/bridge.yaml is shared by every launch on this machine (other domains)
        bridge = OUT / f'bridge_timing_{os.getpid()}.yaml'
    # imu_covariance (default bmi088): with sensor_noise:=off the gz IMU message carries all-zero covariances and
    # robot_localization clamps them to 1e-9 (gyro over-trusted). The bridge then publishes <topic>_gz and
    # imu_cov_fill.py republishes <topic> with BMI088 values in the blocks that are all zero (others untouched).
    cov_topics = []
    if arg('imu_covariance').strip().lower() not in ('', 'off', 'false'):
        for b in bridge_src:
            if b.get('ros_topic_name') in ('/imu/data', TRUE + '/imu/data'):
                cov_topics.append(b['ros_topic_name'])
                b['ros_topic_name'] += '_gz'
    # split_l2_bridge (opt-in, default false = one bridge for every robot topic, as before): the Unitree L2 topics
    # (gz /lidar/points) get their own parameter_bridge, node name bridge_l2, so a test can SIGSTOP the L2 alone
    # (risk suite F2c full sensor freeze: INJECT sigstop=__node:=bridge_l2). /clock is on neither bridge (dropped
    # above; the world launch / rs_run.sh bridge or throttle it), so ROS time keeps running during such a freeze.
    l2_src = []
    if arg('split_l2_bridge') == 'true':
        l2_src = [b for b in bridge_src if b.get('gz_topic_name') in L2_GZ_TOPICS]
        bridge_src = [b for b in bridge_src if b.get('gz_topic_name') not in L2_GZ_TOPICS]
        # own files per launch (as the timing one): another launch in the same OUT folder keeps its full bridge.yaml
        bridge = OUT / f'bridge_main_{os.getpid()}.yaml'
        bridge_l2 = OUT / f'bridge_l2_{os.getpid()}.yaml'
        if l2_src:
            bridge_l2.write_text(yaml.safe_dump(l2_src, sort_keys=False))
            notes.append('split_l2_bridge: ' + ', '.join(b['ros_topic_name'] for b in l2_src) + ' via node bridge_l2')
        else:
            notes.append('split_l2_bridge: no L2 topic in the bridge config, single bridge')
    # 26 Dec sensor audit: gz labels the D435i point cloud with the optical frame of its images, but the points
    # are x-forward (camera_link), so the cloud came out rotated. Its own bridge relabels it (header only).
    cloud_src = [b for b in bridge_src if b.get('ros_topic_name', '').endswith('/camera/points')]
    bridge_src = [b for b in bridge_src if b not in cloud_src]
    bridge_cloud = OUT / f'bridge_cloud_{os.getpid()}.yaml'
    if cloud_src:
        bridge_cloud.write_text(yaml.safe_dump(cloud_src, sort_keys=False))
    est = arg('imu_orientation') == 'estimated' and not timing_on and (
        '/imu/data' in cov_topics or any(b.get('ros_topic_name') == '/imu/data' for b in bridge_src))
    if est and '/imu/data' not in cov_topics:                  # no imu_cov_fill: rename at the bridge
        for b in bridge_src:
            if b.get('ros_topic_name') == '/imu/data':
                b['ros_topic_name'] = '/imu/data_raw'
    bridge.write_text(yaml.safe_dump(bridge_src, sort_keys=False))
    if followers:
        cy = yaml.safe_load(ctrl.read_text())
        cy['controller_manager']['ros__parameters']['follower_controller'] = {
            'type': 'forward_command_controller/ForwardCommandController'}
        cy['follower_controller'] = {'ros__parameters': {'joints': [f.split(':')[0] for f in followers],
                                                         'interface_name': 'position'}}
        ctrl.write_text(yaml.safe_dump(cy, sort_keys=False))
    urdf = soil_urdf(urdf, arg, notes)   # opt-in soil_model: makes sure WheelSlip exists (default off: unchanged)
    (OUT / 'masqiller_sim.urdf').write_text(urdf)
    (OUT.parent / 'masqiller_sim.urdf').write_text(urdf)   # legacy path (yos_rock_test.py default); last writer wins
    msg = f'[masqiller] {used} CAD meshes, {missing} missing (drawn as collision shapes); ' + '; '.join(n for n in notes if n)

    sim = {'use_sim_time': True}
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': urdf}, sim])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', arg('world_name'), '-string', urdf, '-name', arg('name'),
                            '-x', arg('x'), '-y', arg('y'), '-z', arg('z'), '-Y', arg('yaw')])
    br = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
              parameters=[{'config_file': str(bridge)}, sim])
    br_l2 = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge_l2', output='screen',
                  parameters=[{'config_file': str(bridge_l2)}, sim])] if l2_src else []
    br_cloud = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge_cloud', output='screen',
                     parameters=[{'config_file': str(bridge_cloud), 'override_frame_id': 'camera_link'}, sim])] if cloud_src else []
    cov_fill = [Node(package='swerve_sim_env', executable='imu_cov_fill.py', output='screen',
                     parameters=[sim, {'in_topic': t + '_gz', 'out_topic': t + ('_raw' if est and t == '/imu/data' else '')}]) for t in cov_topics]

    def spawner(name, ros_args=()):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    # generous timeouts: on heavy worlds (Yosemite, RTF < 0.5) a controller switch can take > 10 s
                    arguments=[name, '--controller-manager', '/controller_manager', '--param-file', str(ctrl),
                               '--controller-manager-timeout', '120', '--service-call-timeout', '60',
                               '--switch-timeout', '60'] + [a for r in ros_args for a in ('--controller-ros-args', r)])

    # Everyone (driver, leveler, demos) keeps publishing lift targets on /lift_controller/commands; lift_actuator.py
    # applies the lead-screw speed and feeds the controller, whose input is remapped to /lift_controller/slewed.
    # Stepper + absolute encoder model (opt-in, stepper_model.py): the board and the motor sit between the commands
    # and the joints of the axes in stepper_axes; the steering / lift controllers then take /<name>/stepper (true
    # angles), and the driver, odometry, leveler and guard read /joint_states_hw (what the board reports).
    stp_on = arg('stepper_model') == 'true'
    if stp_on and timing_on:
        raise RuntimeError('stepper_model:=true and timing:=... cannot be combined yet (both re-route the steering '
                           'commands and /joint_states); run one of them')
    stp_axes = [a.strip() for a in arg('stepper_axes').split(',') if a.strip()] if stp_on else []
    lift_spawner = spawner('lift_controller', ('-r /lift_controller/commands:=/lift_controller/stepper',)
                           if 'lift' in stp_axes else ('-r /lift_controller/commands:=/lift_controller/slewed',))
    js_hw = [('/joint_states', '/joint_states_hw')] if stp_on else []
    stepper = [Node(package='swerve_sim_env', executable='stepper_model.py', output='screen',
                    parameters=[sim, {'config': masq_motor_profile.stepper_config(context, cfg_dir),
                                      'axes': ','.join(stp_axes),
                                      'steer_encoders': arg('steer_encoders') == 'true',
                                      'lift_encoders': arg('lift_encoders') == 'true',
                                      'slip': arg('stepper_slip') == 'true',
                                      'initial_steer_deg': arg('initial_steer_deg')}])] if stp_on else []

    jsb = spawner('joint_state_broadcaster', (f'-r /joint_states:={TRUE}/joint_states',) if timing_on else ())
    js_true = [('/joint_states', f'{TRUE}/joint_states')] if timing_on else []   # plant-side nodes see the ideal states
    # A5 motor model: drivers keep publishing wheel speeds on /wheel_controller/commands; motor_model.py turns them
    # into what the real DC motors can do (torque-speed curve, current limit, battery sag) on /wheel_controller/motor
    motor_on = arg('motor_model') == 'true'
    # 3-wheel fault-tolerance study (all off by default): fault_injection starts fault_injector.py (steering relay +
    # drive faults through the motor model), fault_mode:=aware the driver's / odometry's fault-aware allocation,
    # fault_detector the detector -> /fault/failed_wheels bridge
    fault_inj = arg('fault_injection') == 'true'
    fault_aware = {'fault_mode': arg('fault_mode')} if arg('fault_mode') != 'off' else None
    faults = ([Node(package='swerve_sim_env', executable='fault_injector.py', output='screen', parameters=[sim])]
              if fault_inj else []) + \
             ([Node(package=PKG, executable='fault_detector.py', output='screen',
                    parameters=[sim, {'steer_cmd_topic': '/steering_controller/commands_raw' if fault_inj
                                      else '/steering_controller/commands'}])] if arg('fault_detector') == 'true' else [])
    wheel_spawner = spawner('wheel_controller', ('-r /wheel_controller/commands:=/wheel_controller/motor',) if motor_on else
                            (f'-r /wheel_controller/commands:={TRUE}/wheel_controller/commands',) if timing_on else ())
    motor = [Node(package='swerve_sim_env', executable='motor_model.py', output='screen',
                  parameters=[sim, {'config': arg('motor_config') or os.path.join(get_package_share_directory('swerve_sim_env'), 'config',
                                                           'masqiller_models', 'motor_model.yaml'),
                                      'variant': arg('motor_variant')}]
                  + ([{'fault_topic': '/fault_injector/state'}] if fault_inj else []),
                  remappings=[('/wheel_controller/commands', f'{TRUE}/wheel_controller/commands')] + js_true
                  if timing_on else [])] if motor_on else []
    steer_spawner = spawner('steering_controller',
                            (f'-r /steering_controller/commands:={TRUE}/steering_controller/commands',) if timing_on else
                            ('-r /steering_controller/commands:=/steering_controller/stepper',) if 'steer' in stp_axes else ())
    others = ([] if arg('width_effort') else [spawner('width_controller')]) + [steer_spawner] + [spawner(n) for n in (
              ('follower_controller',) if followers else ())] + [lift_spawner, wheel_spawner]
    lift_act = Node(package='swerve_sim_env', executable='lift_dc.py' if arg('lift_motor') == 'dc' else 'lift_actuator.py', output='screen', parameters=[sim],
                    remappings=js_true)
    follower = [Node(package='swerve_sim_env', executable='mimic_follower.py', output='screen',
                     parameters=[sim, {'followers': followers}], remappings=js_true)] if followers else []
    tparams = [sim, {'profile': timing, 'overrides': arg('timing_overrides')}]
    timing_nodes = [Node(package='swerve_sim_env', executable='teensy_emulator.py', output='screen', parameters=tparams),
                    Node(package='swerve_sim_env', executable='timing_relay.py', output='screen', parameters=tparams)
                    ] if timing_on else []
    tofs_present = tofs
    # Stage D1 stability guard: live tip margin; slows, blocks narrowing and module swings, stops near the limit.
    # Commands still go to /cmd_vel and /track_width_offset; the driver then listens to the *_safe topics.
    guard_on = arg('stability_guard') == 'true'
    # opt-in object recognition (masqiller_perception object_safety): sits between the last velocity filter and the driver
    objects_on = arg('object_safety') == 'true'
    cmd_drv = '/cmd_vel_safe' if guard_on else '/cmd_vel'
    objects_node = [Node(package='masqiller_perception', executable='object_safety', output='screen',
                         parameters=[sim, {'cmd_in': cmd_drv, 'cmd_out': '/cmd_vel_objects'}])] if objects_on else []
    if objects_on:
        cmd_drv = '/cmd_vel_objects'
    # side-drop guard (change 66, on when the model has the side ToFs; side_drop_guard:=false turns it off): no motion
    # towards a drop beside the rover, no widening over one
    drop_on = arg('side_drop_guard') == 'true' and any(n.endswith('_side') for n in tofs_present)
    width_in0 = '/track_width_offset_safe' if guard_on else '/track_width_offset'
    drop_node = []
    if drop_on:
        drop_node = [Node(package=PKG, executable='side_drop_guard.py', output='screen',
                          parameters=[sim, {'cmd_in': cmd_drv, 'cmd_out': '/cmd_vel_drop', 'width_in': width_in0}])]
        cmd_drv = '/cmd_vel_drop'
    # opt-in chassis feedback (width sensor + leg height sensors + stuck reports): last filter before the driver
    chassis_on = arg('chassis_feedback') == 'true'
    width_drv = '/track_width_offset_drop' if drop_on else width_in0
    chassis_nodes = []
    if chassis_on:
        chassis_nodes = [
            Node(package=PKG, executable='width_sensor_sim.py', parameters=[sim], output='screen'),
            Node(package=PKG, executable='leg_height_sim.py', parameters=[sim], output='screen'),
            Node(package=PKG, executable='chassis_supervisor.py', output='screen',
                 parameters=[sim, {'width_in': width_drv, 'cmd_in': cmd_drv, 'cmd_out': '/cmd_vel_chassis'}])]
        cmd_drv, width_drv = '/cmd_vel_chassis', '/track_width_offset_checked'
    driver = Node(package=PKG, executable='swerve_driver.py', output='screen',
                  parameters=[sim] + ([{'steer_rate_scale_topic': '/stepper_model/steer_rate_scale'}]
                                      if 'steer' in stp_axes and arg('steer_encoders') == 'true' else [])
                  + ([fault_aware] if fault_aware else [])
                  + ([{'speed_scale_topic': '/safety/speed_scale'}] if arg('safety') == 'true' else [])
                  + ([{'width_feedforward': False}] if arg('width_assist') == 'false' else [])
                  + ([{'max_wheel_speed': float(arg('max_wheel_speed'))}] if arg('max_wheel_speed') else []),
                  remappings=([('/cmd_vel', cmd_drv)] if cmd_drv != '/cmd_vel' else [])
                  + ([('/track_width_offset', width_drv)] if width_drv != '/track_width_offset' else []) + js_hw
                  + ([('/steering_controller/commands', '/steering_controller/commands_raw')] if fault_inj else []))
    # wheel odometry -> /odom; it also publishes the odom -> base_footprint TF until an EKF takes that over
    odom = Node(package=PKG, executable='swerve_odometry.py', output='screen',
                parameters=[sim, {'publish_tf': LaunchConfiguration('odom_tf').perform(context) == 'true'}]
                + ([fault_aware] if fault_aware else []),
                remappings=js_hw)
    # optional active posture (corner lifts): load balance + body levelling, see corner_leveler.py
    # Gazebo's IMU orientation is ground truth even with noise on; with imu_filter the attitude comes from a
    # complementary filter on the (noisy) gyro + accel instead, as on the real robot. auto = on when sensor_noise != off
    # attitude_source (opt-in, empty = the behaviour above): gt = /imu/data, filtered = /imu/data_filtered (starts
    # imu_complementary.py), fused = /imu/attitude_fused (masqiller_localization slip_odometry.py, started by
    # masqiller_navigation localization.launch.py with the same attitude_source); applied to leveler and guard
    att_src = arg('attitude_source')
    if att_src and att_src not in ATT_TOPICS:
        raise RuntimeError(f'attitude_source:={att_src} unknown (gt | filtered | fused)')
    filt = arg('imu_filter') == 'true' or (arg('imu_filter') == 'auto' and (arg('sensor_noise') != 'off'
                                                                            or att_src == 'filtered'))
    att_topic = ATT_TOPICS[att_src] if att_src else ('/imu/data_filtered' if filt else '/imu/data')
    att_remap = [('/imu/data', att_topic)] if att_topic != '/imu/data' else []
    # accel_comp: remove the wheel-odometry body acceleration before the gravity tilt. Only valid when the IMU reads
    # the true acceleration (kinematic); with gz (0.4x) it over-compensates (imu_check/SWITCH_PLAN.md replay: 1.06 deg)
    # imu_accel_cal (04_accel_offset.patch; default true since the imufix of 11 Dec): the filter gets the accelerometer
    # offset as its calibration, as the real robot does after its one-time level / two-heading calibration; without it
    # the drawn turn-on offset (BMI055 +-70 mg, 1 sigma) reads as up to several degrees of tilt on level ground (loc
    # ramp5: drawn [-0.020 -0.395 +0.466] m/s2 -> /imu/data_filtered roll -2.2 deg). residual = calibration error left.
    filt_p = {'accel_comp': arg('imu_accel_source').strip().lower() == 'kinematic'}
    drawn = masq_sensor_noise.DRAWN.get('imu', {}).get('accel')
    if arg('imu_accel_cal') == 'true' and drawn:
        import random
        seed = os.environ.get('MASQ_SENSOR_NOISE_SEED')
        rng = random.Random(int(seed) + 4 if seed not in (None, '') else None)
        res = float(arg('imu_accel_cal_residual'))
        filt_p['acc_bias'] = [float(b + rng.gauss(0.0, res)) for b in drawn]
        msg += '; imu_accel_cal: /imu/data_filtered acc_bias [' + ' '.join(f'{b:+.3f}' for b in filt_p['acc_bias']) + '] m/s2'
    # 26 Dec sensor audit: gz's IMU orientation is the true attitude. By default the message goes to /imu/data_raw
    # and the filter republishes it as /imu/data (and /imu/data_filtered) with an ESTIMATED orientation.
    if arg('imu_orientation') not in ('estimated', 'truth'):
        raise RuntimeError(f"imu_orientation:={arg('imu_orientation')} unknown (estimated | truth)")
    if est:
        filt_p.update({'in_topic': '/imu/data_raw', 'out_topic': '/imu/data', 'also_topic': '/imu/data_filtered'})
        filt, att_remap = True, ([] if att_src != 'fused' else att_remap)
        msg += '; /imu/data orientation is estimated (imu_orientation:=truth for the gz attitude)'
    imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',
                     parameters=[sim, filt_p])] if filt else []
    # leveler_profile (opt-in, default = unchanged): load_balance = load-space twist, lean to the polygon centre on gentle ground and share lift travel by tip margin on slopes (lean_mode margin),
    # traction mode, width hint (~/swerve_metrics/research/load_balancing); leveler_imu: the leveller's IMU topic
    # (e.g. /imu/data_fused: tilt then comes from the accelerometer, the fused message has no orientation)
    lev_p = {'level_body': arg('level_body') == 'true'}
    if arg('leveler_profile') == 'load_balance':
        lev_p.update({'load_mode': 'load', 'lean_mode': 'margin', 'traction_mode': True, 'width_hint': True,
                      'tilt_source': 'orientation', 'yaw_feedforward': True})
    if arg('leveler_imu'):
        lev_p.update({'imu_topic': arg('leveler_imu'), 'tilt_source': 'auto'})
    leveler = [Node(package=PKG, executable='corner_leveler.py', output='screen',
                    remappings=(att_remap if not arg('leveler_imu') else []) + js_hw,
                    parameters=[sim, lev_p])] if arg('leveler') == 'true' else []
    guard = [Node(package=PKG, executable='stability_guard.py', output='screen', parameters=[sim],
                  remappings=att_remap + js_hw)] if guard_on else []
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
    if want('sensor_delay') and present and sd and timing_on:
        msg += '; sensor_delay.py not started (the timing layer models the latency)'
    elif want('sensor_delay') and present and sd:
        extras.append(Node(package='swerve_sim_env', executable='sensor_delay.py', output='screen', parameters=[sim, sd]))
        msg += f"; sensor_delay.py: {len(sd['topics'])} topics -> *{sd['suffix']}"
    width_force = [] if not arg('width_effort') else [
        ExecuteProcess(cmd=['python3', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'masq_width_force.py'),
                            '--ros-args', '-p', 'use_sim_time:=true'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge_width_force', output='screen',
             arguments=[f'/width_force/{s}@std_msgs/msg/Float64]gz.msgs.Double' for s in ('left', 'right')])]
    return [LogInfo(msg=msg), rsp, spawn, br, jsb] + width_force + br_l2 + br_cloud + cov_fill + timing_nodes + tof_relay + extras + [
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=others + [lift_act, driver, odom] + follower + imu_filt + leveler + guard + objects_node + drop_node + chassis_nodes + motor + stepper + faults))] \
        + safety_nodes(arg, sim, motor_on) + soil_nodes(arg, sim, js_true)


def soil_urdf(urdf, arg, notes):
    """Opt-in (soil_model:=true) terramechanics coupling: soil_contact.py re-tunes the WheelSlip parameters per soil
    zone, so WheelSlip must exist. With surface:=default it is added with zero slip compliance (and WheelSlip's mu 1.0,
    the robot's default), i.e. identical contact outside soil zones."""
    if arg('soil_model') != 'true':
        return urdf
    root = ET.fromstring(urdf)
    if any(p.get('name') == 'gz::sim::systems::WheelSlip' for p in root.iter('plugin')):
        notes.append('soil_model: soil_contact.py (WheelSlip from the surface preset)')
        return urdf
    cfg = masq_grip.load(os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models'))
    gz = ET.SubElement(root, 'gazebo')
    plug = ET.SubElement(gz, 'plugin', {'filename': 'gz-sim-wheel-slip-system', 'name': 'gz::sim::systems::WheelSlip'})
    for link in cfg['wheel_links']:
        ode = masq_grip._ode_friction(root, link)
        masq_grip._set(ode, 'fdir1', '0 0 1')     # collision frame: cylinder axis = axle (as masq_grip presets)
        w = ET.SubElement(plug, 'wheel', {'link_name': link})
        ET.SubElement(w, 'slip_compliance_lateral').text = '0'
        ET.SubElement(w, 'slip_compliance_longitudinal').text = '0'
        ET.SubElement(w, 'wheel_normal_force').text = f"{float(cfg['wheel_normal_force']):g}"
        ET.SubElement(w, 'wheel_radius').text = f"{float(cfg['wheel_radius']):g}"
    notes.append('soil_model: soil_contact.py + WheelSlip (zero slip, mu 1.0 outside soil zones)')
    return ET.tostring(root, encoding='unicode')


def soil_nodes(arg, sim, js_remap):
    """Opt-in (soil_model:=true) soil_contact.py: Bekker-Wong / Wong-Reece wheel-soil forces in the zones of
    soil_zones (YAML). Outside the zones the contact keeps the surface preset (restored on zone exit)."""
    if arg('soil_model') != 'true':
        return []
    preset = masq_grip.load(os.path.join(get_package_share_directory('swerve_sim_env'), 'config',
                                         'masqiller_models'))['presets'].get(arg('surface').partition(',')[0], {})
    noslip = arg('surface').partition(',')[2] == 'noslip'
    p = {'world': arg('world_name'), 'model': arg('name'), 'zones': arg('soil_zones'),
         'rigid_mu': float(preset.get('mu', 1.0)), 'rigid_mu2': float(preset.get('mu2', 1.0)),
         'rigid_slip_long': 0.0 if noslip else float(preset.get('slip_longitudinal', 0.0)),
         'rigid_slip_lat': 0.0 if noslip else float(preset.get('slip_lateral', 0.0)),
         'apply_resistance': arg('soil_resistance') == 'true', 'set_grip': arg('soil_grip') == 'true',
         'dig_in': arg('soil_dig_in') == 'true', 'hold_at_stall': arg('soil_hold') == 'true'}
    return [Node(package='swerve_sim_env', executable='soil_contact.py', output='screen', parameters=[sim, p],
                 remappings=js_remap)]


def safety_nodes(arg, sim, motor_on):
    """Opt-in (safety:=true) masqiller_safety layer: safety_supervisor.py + teensy_sim.py (board heartbeat stand-in fed
    by the motor model); swerve_driver then gets speed_scale_topic /safety/speed_scale (speed limit + dead man)."""
    if arg('safety') != 'true':
        return []
    cfg = os.path.join(get_package_share_directory('masqiller_safety'), 'config', 'safety.yaml')
    over = {} if motor_on else {'current_source': 'none', 'battery_topic': '', 'require_battery': False}
    # 25 Dec codefix: the board / supervisor channel limits follow the sim's drive motor (safety_core MOTOR_PROFILES;
    # motor_variant '' = the motor_model.yaml variant, as the motor model itself)
    mv = arg('motor_variant')
    if not mv:
        try:
            with open(os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models',
                                   'motor_model.yaml')) as f:
                mv = str(yaml.safe_load(f)['motor_model']['variant'])
        except Exception:  # noqa: BLE001
            mv = ''
    prof = {'motor_variant': mv}
    return [Node(package='masqiller_safety', executable='safety_supervisor.py', name='safety_supervisor',
                 output='screen', parameters=[cfg, sim, over, prof]),
            Node(package='masqiller_safety', executable='teensy_sim.py', name='teensy_sim', output='screen',
                 parameters=[sim, prof])]


def generate_launch_description():
    return LaunchDescription(masq_dds.actions('spawn_masqiller') + [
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
        DeclareLaunchArgument('leveler_profile', default_value='default',
                              description='with leveler: default (10 Dec behaviour) | load_balance (load-space twist, lean to the '
                                          'polygon centre, traction mode, width hint; research/load_balancing/ANALYSIS.md)'),
        DeclareLaunchArgument('leveler_imu', default_value='',
                              description='with leveler: IMU topic, e.g. /imu/data_fused (empty = /imu/data, or /imu/data_filtered with imu_filter)'),
        DeclareLaunchArgument('drop_sensors', default_value='', description='comma list of sensor-name prefixes to leave out, e.g. tof or tof,d435i'),
        DeclareLaunchArgument('payload_kg', default_value='0', description='extra payload box bolted to base_link (kg)'),
        DeclareLaunchArgument('payload_xyz', default_value='0 0 0.08', description='payload CoG in base_link (m)'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='wheel odometry publishes odom -> base_footprint (set false when the EKF runs)'),
        DeclareLaunchArgument('surface', default_value='default',
                              description='A6 wheel-ground preset from config/masqiller_models/grip_presets.yaml (default = mu 1.0, no slip model)'),
        DeclareLaunchArgument('sensor_noise', default_value=os.environ.get('MASQ_SENSOR_NOISE', 'off'),
                              description='A8 sensor noise level: off | datasheet | x2 (config/masqiller_models/sensor_noise.yaml)'),
        DeclareLaunchArgument('imu_accel_source', default_value='kinematic',
                              description='IMU accelerometer source: kinematic (default: d/dt of the true sensor-point velocity '
                                          'every physics step, BMI088 low-pass; KinematicImu plugin, needs '
                                          'GZ_SIM_SYSTEM_PLUGIN_PATH to include swerve_sim_env/lib) | gz (one DART sample per '
                                          'output, the pre-switch behaviour: 0.2x-7.8x aliasing) | diagnose (plugin logs only)'),
        DeclareLaunchArgument('imu_accel_cutoff', default_value='',
                              description='with imu_accel_source:=kinematic: low-pass cutoff in Hz (empty = BMI088 table by ODR, < 0 = none)'),
        DeclareLaunchArgument('imu_covariance', default_value='bmi088',
                              description='bmi088: imu_cov_fill.py fills the all-zero /imu/data covariances (BMI088 datasheet, '
                                          '100 Hz) | off: bridge output as before'),
        DeclareLaunchArgument('imu_accel_debug_csv', default_value='',
                              description='with imu_accel_source:=kinematic|diagnose: per-physics-step log (dart / kinematic / output accel)'),
        DeclareLaunchArgument('tof_output', default_value='cone_min',
                              description='ToF LaserScans: cone_min = min over the 5x5 grid in all 5 ranges (VL53L1X / firmware, '
                                          'tof_cone_min.py) | middle_row = old ros_gz_bridge output (middle row of the grid)'),
        DeclareLaunchArgument('depth_noise', default_value='auto',
                              description='A8 depth_noise.py (k z^2 depth sigma -> /camera/depth/image_noisy): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('sensor_delay', default_value='auto',
                              description='A8 sensor_delay.py (latency copies <topic>/delayed): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('wheel_collision', default_value='cylinder',
                              description='wheel contact shape: cylinder (CAD) | sphere (robust on heightmaps/meshes)'),
        DeclareLaunchArgument('electronics', default_value=os.environ.get('MASQILLER_ELECTRONICS') or 'true',
                              description='xacro electronics: true (default since the m3 fix; env MASQILLER_ELECTRONICS '
                                          'wins when set) = LiPo + Jetson + Teensy + 2 x VNH5019 reserved masses, '
                                          '16.307 kg with drive_motor 555 + large pack | false: 15.68 kg (pre-fix spawn)'),
        DeclareLaunchArgument('width_effort', default_value=os.environ.get('MASQILLER_WIDTH_EFFORT', ''),
                              description="opt-in force limit of each width joint [N] (force-mode drive); empty = "
                                          "position drive, URDF limit 300 N. One belt stepper drives both arms: "
                                          "about 15 N each is the realistic design value"),
        DeclareLaunchArgument('width_assist', default_value='true',
                              description='false (test only): the wheels do not steer / roll with the widening arms'),
        DeclareLaunchArgument('motor_variant', default_value='',
                              description='with motor_model: JGB37 variant from motor_model.yaml (empty = the yaml default)'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='true: masqiller_safety supervisor + teensy_sim (watchdogs, E-stop latch, LiPo '
                                          'cut-off, over-current); swerve_driver gets speed_scale_topic. Use with motor_model:=true'),
        DeclareLaunchArgument('max_wheel_speed', default_value='',
                              description='swerve_driver wheel speed limit, rad/s (empty = its default 15 = 0.60 m/s; the URDF joint limit is 20)'),
        DeclareLaunchArgument('side_drop_guard', default_value=os.environ.get('MASQ_SIDE_DROP') or 'false',
                              description='true: the side ToFs stop motion towards a drop beside the rover'),
        DeclareLaunchArgument('object_safety', default_value=os.environ.get('MASQ_OBJECT_SAFETY') or 'false',
                              description='true: camera object recognition; stop for people / animals, slow / stop for '
                                          'vehicles (needs the model: masqiller_perception tools/fetch_object_model.sh)'),
        DeclareLaunchArgument('chassis_feedback', default_value=os.environ.get('MASQ_CHASSIS_FEEDBACK') or os.environ.get('MASQ_NARROW_GAP') or 'false',
                              description='true: measured width with automatic correction, leg height sensors, '
                                          'stuck / blocked reports on /chassis/report (chassis_supervisor.py)'),
        DeclareLaunchArgument('stability_guard', default_value='false',
                              description='true: stability_guard.py filters /cmd_vel and /track_width_offset by the live tip margin (Stage D1)'),
        DeclareLaunchArgument('attitude_source', default_value=os.environ.get('MASQILLER_ATTITUDE_SOURCE', ''),
                              description='leveler / stability_guard roll-pitch: empty = by imu_filter (as before) | gt | '
                                          'filtered | fused (/imu/attitude_fused from localization.launch.py)'),
        DeclareLaunchArgument('imu_orientation', default_value=os.environ.get('MASQILLER_IMU_ORIENTATION', 'truth'),
                              description='orientation in /imu/data: estimated (attitude filter on the noisy gyro + accel, '
                                          'as the real sensor board) | truth (default: Gazebo attitude)'),
        DeclareLaunchArgument('imu_filter', default_value='auto',
                              description='attitude from imu_complementary.py on /imu/data_filtered (leveler uses it): auto (on with sensor_noise) | true | false'),
        DeclareLaunchArgument('imu_accel_cal', default_value=os.environ.get('MASQ_IMU_ACCEL_CAL', 'true'),
                              description='true (default since the imufix of 11 Dec; env MASQ_IMU_ACCEL_CAL): '
                                          'imu_complementary.py (and imu_fusion via the same env MASQ_IMU_ACCEL_CAL in '
                                          'masqiller_localization) remove the accelerometer offsets, i.e. a calibrated IMU '
                                          'as the real robot after its calibration (04_accel_offset.patch); false = '
                                          'uncalibrated (offsets read as tilt: loc ramp5 roll -2.2 deg)'),
        DeclareLaunchArgument('imu_accel_cal_residual', default_value=os.environ.get('MASQ_IMU_ACCEL_CAL_RESIDUAL', '0.02'),
                              description='with imu_accel_cal: calibration error left per axis (m/s^2, 1 sigma; 0.02 = 2 mg '
                                          '= 0.12 deg tilt; env MASQ_IMU_ACCEL_CAL_RESIDUAL, as imu_fusion uses)'),
        DeclareLaunchArgument('steer_gear', default_value=os.environ.get('MASQ_STEER_GEAR', ''),
                              description='steering reduction: 5 (5:1, 1.4 A, 1.72 N m) | 3 (old 3:1, 1.2 N m); empty = '
                                          'masq_motor_profile.DEFAULT_STEER_GEAR'),
        DeclareLaunchArgument('lift_motor', default_value=os.environ.get('MASQ_LIFT_MOTOR', ''),
                              description="'' = dc (25GA-370 + encoder, 8 mm/s, default since 1 Jan 2027) | dc | stepper (old, 12 mm/s)"),
        DeclareLaunchArgument('motor_profile', default_value=os.environ.get('MASQ_MOTOR_PROFILE', ''),
                              description="'oneleg' = steering NEMA17 5:1, DC-motor lifts, width 3:1, GM37-555 drive "
                                          '(launch/masq_motor_profile.py); empty = unchanged'),
        DeclareLaunchArgument('motor_model', default_value=os.environ.get('MASQ_MOTOR_MODEL') or 'true',   # 1 Jan 2027: was 'false' (change 62)
                              description='A5: true = wheel commands pass through the DC-motor + battery model (motor_model.py)'),
        DeclareLaunchArgument('fault_injection', default_value='false',
                              description='3-wheel study: true = fault_injector.py (drive faults via the motor model, needs '
                                          'motor_model:=true; steering-stuck relay); faults on /fault_injector/command'),
        DeclareLaunchArgument('fault_mode', default_value='off',
                              description='off | aware: swerve_driver / swerve_odometry fault-aware allocation (/fault/failed_wheels)'),
        DeclareLaunchArgument('fault_detector', default_value='false',
                              description='true = fault_detector.py (current / encoder / steering checks -> /fault/failed_wheels)'),
        DeclareLaunchArgument('motor_config', default_value='',
                              description='with motor_model: path of another motor_model.yaml (empty = the package one), e.g. a sysid export'),
        DeclareLaunchArgument('physics_params', default_value='',
                              description='sysid: YAML of measured spring / damper / friction / link inertial overrides (empty = URDF unchanged)'),
        DeclareLaunchArgument('grip_overrides', default_value='',
                              description='sysid: YAML with measured grip presets merged over grip_presets.yaml (empty = none)'),
        DeclareLaunchArgument('sensor_rates', default_value='',
                              description='test configs: comma list prefix:Hz overriding sensor update rates, '
                                          'e.g. tof:10,d435i:15,camera_rear:10 (empty = the URDF rates)'),
        DeclareLaunchArgument('sensor_res', default_value='',
                              description='comma list prefix:WxH overriding camera image sizes, e.g. camera_rear:320x240 '
                                          '(empty = the URDF sizes)'),
        DeclareLaunchArgument('controller_rate', default_value='',
                              description='controller_manager update rate in Hz (empty = ros2_controllers.yaml, 100)'),
        DeclareLaunchArgument('stepper_model', default_value='false',
                              description='true = steering / lift commands pass through the NEMA17 stepper + board model '
                                          '(stepper_model.py: pull-out curve, lost steps; config stepper_model.yaml)'),
        DeclareLaunchArgument('stepper_axes', default_value='',
                              description='with stepper_model: axes it covers (steer, lift or both)'),
        DeclareLaunchArgument('steer_encoders', default_value='false',
                              description='with stepper_model: AS5600 absolute encoders on the steering axes (closed loop, '
                                          'step-loss re-sync, auto-homing; /steer_encoders)'),
        DeclareLaunchArgument('lift_encoders', default_value='false',
                              description='with stepper_model: AS5600 on each lift screw (multi-turn; /lift_encoders)'),
        DeclareLaunchArgument('stepper_slip', default_value='true',
                              description='with stepper_model: false = ideal motor (board logic and encoders only)'),
        DeclareLaunchArgument('initial_steer_deg', default_value='',
                              description='with stepper_model: true module angles at power-up, e.g. 20,-35,60,-10 (homing test)'),
        DeclareLaunchArgument('timing', default_value='off',
                              description='timing layer (config/masqiller_models/timing_model.yaml): off | realistic | '
                                          'passthrough | stress: Teensy link, encoder windows, IMU batching, command '
                                          'latency (teensy_emulator.py), lidar scan skew + camera latency (timing_relay.py)'),
        DeclareLaunchArgument('split_l2_bridge', default_value='false',
                              description='true: the Unitree L2 topics (/lidar/points) go through their own '
                                          'parameter_bridge node bridge_l2 (sensor-freeze tests); false: one bridge as before'),
        DeclareLaunchArgument('timing_overrides', default_value='',
                              description='with timing: JSON merged over the profile, e.g. {"link": {"drop_up": 0.05}}'),
        DeclareLaunchArgument('soil_model', default_value='false',
                              description='true = soil_contact.py: terramechanics (Bekker-Wong / Wong-Reece) in the soil zones '
                                          'of soil_zones; needs ApplyLinkWrench in the world and NO TerrainZones soil rows '
                                          '(the node refuses to run next to TerrainZones). research/terramechanics/SOIL_MODEL.md'),
        DeclareLaunchArgument('soil_zones', default_value='',
                              description='with soil_model: zone YAML, e.g. <share>/worlds/validation/soil_zones.yaml'),
        DeclareLaunchArgument('soil_resistance', default_value='true',
                              description='with soil_model: false = no motion-resistance wrench (ablation)'),
        DeclareLaunchArgument('soil_grip', default_value='true',
                              description='with soil_model: false = no per-zone WheelSlip mu / compliance (ablation)'),
        DeclareLaunchArgument('soil_dig_in', default_value='true',
                              description='with soil_model: false = no multi-pass dig-in of slipping wheels'),
        DeclareLaunchArgument('soil_hold', default_value='false',
                              description='with soil_model: true = a wheel with DP < 0 at every slip holds instead of '
                                          'creeping at ~v0 (cancels its transmitted traction; see SOIL_MODEL.md)'),
        OpaqueFunction(function=setup),
    ])
