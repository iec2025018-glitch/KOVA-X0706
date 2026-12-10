"""Offline check of masq_sensor_noise.apply(): xacro -> apply(level) -> `gz sdf -p` -> noise elements present & parsed.
python3 offline_check.py [level]   (needs the ROS env)"""
import os, subprocess, sys, tempfile, xml.etree.ElementTree as ET
import xacro
from ament_index_python.packages import get_package_share_directory
SE = get_package_share_directory('swerve_sim_env')
sys.path.insert(0, os.path.dirname(os.path.realpath(os.path.join(SE, 'launch', 'spawn_masqiller.launch.py'))))
import masq_sensor_noise as M
share = get_package_share_directory('masqiller_description')
doc = xacro.process_file(os.path.join(share, 'urdf', 'masqiller.urdf.xacro'), mappings={'sim': 'true', 'rigid_suspension': 'false'})
cfg = os.path.join(SE, 'config', 'masqiller_models')
for level in sys.argv[1:] or ['off', 'datasheet', 'x2', 'bogus']:
    root = ET.fromstring(doc.toxml())
    print('==', level, '->', M.apply(root, level, cfg))
    if level == 'datasheet':      # drop camera + 2 ToF to check graceful skip
        r2 = ET.fromstring(doc.toxml())
        for g in list(r2.findall('gazebo')):
            s = g.find('sensor')
            if s is not None and (s.get('name') == 'd435i' or 'cliff' in s.get('name')):
                r2.remove(g)
        print('   (cliff+d435i removed) ->', M.apply(r2, level, cfg))
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(ET.tostring(root, encoding='unicode'))
    out = subprocess.run(['gz', 'sdf', '-p', f.name], capture_output=True, text=True)
    if out.returncode:
        print('gz sdf -p FAILED', out.stderr[-2000:]); continue
    sdf = ET.fromstring(out.stdout)
    for s in sdf.iter('sensor'):
        if s.get('name') in ('imu', 'lidar_l2', 'd435i', 'tof_fl_obstacle', 'tof_br_cliff'):
            ns = [n for n in s.iter('noise')]
            print(f"   SDF {s.get('name'):16s} noise elements: {len(ns)}",
                  (ET.tostring(ns[0], encoding='unicode').replace('\n', '').replace(' ', '') if ns else ''))
