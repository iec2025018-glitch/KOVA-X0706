#!/usr/bin/env python3
"""Static sensor rig for the lidar mount study (24 Dec): several frozen copies of the masqiller URDF (spawn_masqiller's own
fix_urdf, control plugins removed, width / lift joints and their mimic followers fixed at chosen offsets), each with
its own gz lidar topic lidar_<name>, in one world. No physics of interest: only what the sensors see.
  make_rig.py OUT.sdf name:kind:w:h[:calib.yaml] ...   kind = lidar xacro arg (l2 | l2_inv | 2d | auto)"""
import importlib.util, os, subprocess, sys, tempfile, xml.etree.ElementTree as ET
import xacro
from ament_index_python.packages import get_package_share_directory as share
spec = importlib.util.spec_from_file_location('spawn', os.path.join(share('swerve_sim_env'), 'launch', 'spawn_masqiller.launch.py'))
sp = importlib.util.module_from_spec(spec); spec.loader.exec_module(sp)
DESC = share('masqiller_description')


def robot(name, kind, w, h, calib, x0):
    m = {'sim': 'true', 'lidar': kind}
    if calib:
        m['calibration'] = calib
    xml = xacro.process_file(os.path.join(DESC, 'urdf', 'masqiller.urdf.xacro'), mappings=m).toxml()
    ctrl = os.path.join(tempfile.gettempdir(), 'rig_ctrl.yaml'); open(ctrl, 'w').write('{}')
    urdf = sp.fix_urdf(xml, DESC, ctrl, sensors=True, cascade=True, drop=('camera_rear', 'imu_a', 'imu_b', 'imu_c', 'tof'))
    urdf = urdf[0] if isinstance(urdf, tuple) else urdf
    r = ET.fromstring(urdf)
    for g in list(r.iter('gazebo')):
        for p in list(g.findall('plugin')):
            g.remove(p)
    val = {'width_left_joint': w, 'width_right_joint': w}
    val.update({f'{a}_{b}_lift_joint': h for a in ('front', 'rear') for b in ('left', 'right')})
    for j in r.findall('joint'):
        mi = j.find('mimic')
        v = val.get(j.get('name'))
        if v is None and mi is not None and mi.get('joint') in val:
            v = val[mi.get('joint')] * float(mi.get('multiplier', 1)) + float(mi.get('offset', 0))
        if v is None or j.get('type') not in ('prismatic', 'revolute', 'continuous'):
            continue
        ax = [float(a) for a in (j.find('axis').get('xyz') if j.find('axis') is not None else '1 0 0').split()]
        o = j.find('origin'); xyz = [float(a) for a in o.get('xyz', '0 0 0').split()]
        if j.get('type') == 'prismatic':
            o.set('xyz', ' '.join(str(a + v * b) for a, b in zip(xyz, ax)))
        j.set('type', 'fixed')
        for t in ('axis', 'limit', 'mimic', 'dynamics'):
            for e in j.findall(t):
                j.remove(e)
    for t in r.iter('topic'):
        if t.text == 'lidar':
            t.text = f'lidar_{name}'
    for t in r.iter('ros2_control'):
        r.remove(t)
    f = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False); f.write(ET.tostring(r, encoding='unicode')); f.close()
    sdf = subprocess.run(['gz', 'sdf', '-p', f.name], capture_output=True, text=True, check=True).stdout
    mdl = ET.fromstring(sdf).find('model')
    mdl.set('name', f'rig_{name}')
    st = ET.SubElement(mdl, 'static'); st.text = 'true'
    pose = mdl.find('pose') or ET.SubElement(mdl, 'pose')
    pose.text = f'{x0} 0 {h + 0.0} 0 0 0'
    return ET.tostring(mdl, encoding='unicode')


OBJ = (('rear_box', -0.8, 0.0, 0.25, 1.0, 0.12, 0.0), ('left_box', 0.0, 0.9, 1.0, 0.25, 0.12, 0.0),
       ('right_box', 0.0, -0.628, 1.0, 0.25, 0.12, 0.0),                 # near face 0.15 m from the right side
       ('bar_front', 1.0, 0.0, 0.10, 1.2, 0.15, 0.70), ('bar_rear', -1.4, 0.0, 0.10, 1.2, 0.15, 0.70))   # overhangs 0.70-0.85 m


def objects(x0, k):
    out = []
    for n, x, y, sx, sy, sz, z0 in OBJ:
        out.append(f'    <model name="{n}_{k}"><static>true</static><pose>{x0 + x} {y} {z0 + sz / 2} 0 0 0</pose><link name="l">'
                   f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
                   f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual></link></model>')
    return '\n'.join(out)


out = sys.argv[1]
models = []
for i, spec_ in enumerate(sys.argv[2:]):
    p = spec_.split(':')
    models.append(robot(p[0], p[1], float(p[2]), float(p[3]), p[4] if len(p) > 4 else '', 12.0 * i))
    if os.environ.get('RIG_OBJECTS', '1') == '1' and not p[0].endswith('n'):     # names ending in n: no objects
        models.append(objects(12.0 * i, i))
head = open(os.path.expanduser('~/swerve_metrics/masqiller_tests/rear_lidar/rear_test.sdf')).read()
head = head[:head.index('    <model name="course">')].replace('<world name="rear_test">', '<world name="rig">')
# the rear_test ground plane is 60 x 30 m at x 5: gpu_lidar sees no floor past x 35 -> cover every robot (24 Dec)
n_ = len(sys.argv) - 2
assert head.count('<size>60 30</size>') == 2 and head.count('<pose>5 0 0 0 0 0</pose>') == 1
head = head.replace('<size>60 30</size>', f'<size>{12.0 * n_ + 60} 40</size>').replace('<pose>5 0 0 0 0 0</pose>', f'<pose>{6.0 * (n_ - 1)} 0 0 0 0 0</pose>')
open(out, 'w').write(head + '\n'.join(models) + '\n  </world>\n</sdf>\n')
print('wrote', out, len(models), 'models')
