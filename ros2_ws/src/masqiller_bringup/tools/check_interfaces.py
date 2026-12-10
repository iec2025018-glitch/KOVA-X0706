#!/usr/bin/env python3
"""Compare the real-robot ros2_control block (masqiller_hardware) with the Gazebo one (gz_ros2_control).

Every joint and every command/state interface of the gz block must exist in the real block, and the real block
may only ADD state interfaces (effort). Exit code 0 = compatible. Usage:
  python3 check_interfaces.py [--rigid_suspension true]
"""
import sys
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory as share


def block(xml):
    rc = ET.fromstring(xml).find('ros2_control')
    out = {}
    for j in rc.findall('joint'):
        out[j.get('name')] = ({c.get('name') for c in j.findall('command_interface')},
                              {s.get('name') for s in j.findall('state_interface')})
    return rc.find('hardware/plugin').text, out


def main():
    rigid = 'true' if '--rigid_suspension' in sys.argv and sys.argv[-1] == 'true' else 'false'
    sim = xacro.process_file(share('masqiller_description') + '/urdf/masqiller.urdf.xacro',
                             mappings={'sim': 'true', 'rigid_suspension': rigid}).toxml()
    real = xacro.process_file(share('masqiller_bringup') + '/urdf/masqiller_real.urdf.xacro',
                              mappings={'mock': 'true', 'rigid_suspension': rigid}).toxml()
    (ps, s), (pr, r) = block(sim), block(real)
    print(f'sim : {ps}, {len(s)} joints\nreal: {pr}, {len(r)} joints')
    bad = 0
    for name, (cmd, st) in s.items():
        if name not in r:
            print(f'  MISSING joint {name}'); bad += 1; continue
        rc, rs = r[name]
        if rc != cmd:
            print(f'  {name}: command {sorted(rc)} != sim {sorted(cmd)}'); bad += 1
        if not st <= rs:
            print(f'  {name}: missing states {sorted(st - rs)}'); bad += 1
        if rs - st:
            print(f'  {name}: extra states {sorted(rs - st)} (ok)')
    for name in r.keys() - s.keys():
        print(f'  EXTRA joint {name}'); bad += 1
    print('RESULT:', 'compatible' if not bad else f'{bad} differences')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
