#!/usr/bin/env python3
"""Checks the kerb finder (../sensor_climb/climb_core.py) on depth pictures that Gazebo really renders (depth camera sensor, ogre2, no screen needed).
  render_camera.py <kit> <out dir> [kerb heights in mm ...]
Twelve still cameras stand at the rover's own camera height and tilt, 0.7 to 1.4 m from the kerb, turned up to 15 degrees. The finder gets each 640 x 480 picture
thinned to 72 x 54, with the same errors added as in the climbing tests (4 mm x distance squared, 5 % lost points). Distances are measured to the kerb line."""
import base64, json, math, os, subprocess, sys, tempfile, time
import xml.etree.ElementTree as ET
kit, out = map(os.path.abspath, sys.argv[1:3]); HS = [float(v) for v in sys.argv[3:]] or [40., 80., 100.]; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f'{HERE}/../sensor_climb')
import numpy as np, climb_core as C
t = ET.parse(f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf').getroot(); J = {j.find('child').get('link'): j for j in t.findall('joint')}; o = lambda n: [float(v) for v in J[n].find('origin').get('xyz').split()]
c = J['camera_link']; rpy = [float(v) for v in c.find('origin').get('rpy').split()]; z = np.array(o('camera_link')); p = c.find('parent').get('link')
while p in J: z = z + np.array(o(p)); p = J[p].find('parent').get('link')
z0 = .10 + z[2]; Rc = C.rot(rpy[0], rpy[1]); F = 1.5184; rows = []                                # body origin about 10 cm above the ground, as in the climbs
for H in HS:
    rg = np.random.default_rng(int(H)); cams = [(float(-rg.uniform(.7, 1.4)), 1.5 * (k - 5.5), float(rg.uniform(-.26, .26))) for k in range(12)]
    S = ''.join(f'<sensor name="c{k}" type="depth_camera"><pose>{x} {y} {z0} {rpy[0]} {rpy[1]} {a}</pose><topic>c{k}</topic><update_rate>2</update_rate><always_on>1</always_on><camera><horizontal_fov>{F}</horizontal_fov><image><width>640</width><height>480</height><format>R_FLOAT32</format></image><clip><near>0.1</near><far>10</far></clip></camera></sensor>' for k, (x, y, a) in enumerate(cams))
    box = lambda n, x0, x1, top: f'<{n}><pose>{(x0+x1)/2} 0 {(top-.3)/2} 0 0 0</pose><geometry><box><size>{x1-x0} 40 {top+.3}</size></box></geometry></{n}>'.replace(f'<{n}>', f'<{n} name="{n}{top}">', 1)
    d = tempfile.mkdtemp(prefix='gzcam_'); open(f'{d}/w.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="w"><plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/><plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<light type="directional" name="sun"><direction>-.3 .2 -1</direction></light><model name="g"><static>true</static><link name="l">{box("visual", -6, 0, 0.)}{box("visual", 0, 6, H / 1000)}</link></model><model name="cams"><static>true</static><link name="l">{S}</link></model></world></sdf>''')
    env = dict(os.environ, GZ_PARTITION=f'cam{os.getpid()}'); sv = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', f'{d}/w.sdf'], env=env, stdout=open(f'{d}/log', 'w'), stderr=subprocess.STDOUT); time.sleep(6)
    for k, (x, y, a) in enumerate(cams):
        try: q = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', f'/c{k}', '--json-output'], env=env, capture_output=True, text=True, timeout=25).stdout; m = json.loads(q)
        except Exception as e: print(H, k, 'no picture', repr(e)[:100], open(f'{d}/log').read()[-300:]); continue
        D = np.frombuffer(base64.b64decode(m['data']), np.float32).reshape(480, 640).astype(float); r, cc = np.meshgrid(np.linspace(4, 475, 54).astype(int), np.linspace(4, 635, 72).astype(int), indexing='ij'); f = 320 / math.tan(F / 2)
        Z = D[r, cc].ravel(); u = (cc.ravel() + .5 - 320) / f; v = (r.ravel() + .5 - 240) / f; Z = np.where(np.isfinite(Z) & (Z > .2) & (Z < 8), Z, np.nan); Z = Z + rg.normal(0, 1, len(Z)) * .004 * Z ** 2; Z[rg.random(len(Z)) < .05] = np.nan
        P = np.c_[Z, -u * Z, -v * Z] @ Rc.T + [0, 0, z0 - .10]; res = C.find_kerb(P, np.random.default_rng(k)); true = -x * math.cos(a) if False else -x                    # true distance at right angles to the kerb line
        if res is None: rows.append([H, k, round(true, 3), '', '', '']); print(f'kerb {H:.0f} mm camera {k}: not found'); continue
        if k == 0 and os.environ.get('DBG'): print(res)
        rows.append([H, k, round(true, 3), round((res[0] - true) * 1000, 1), round((res[2] - H / 1000) * 1000, 1), round(math.degrees(res[1] + a), 2)])
    sv.kill(); subprocess.run(['pkill', '-9', '-f', f'{d}/w.sdf'])
    g = [r for r in rows if r[0] == H and r[3] != '']; print(f'kerb {H:.0f} mm: found {len(g)}/12, distance error {np.mean([abs(r[3]) for r in g]):.1f} mm mean (worst {max(abs(r[3]) for r in g):.1f}), height error {np.mean([abs(r[4]) for r in g]):.1f} mm, direction error {np.mean([abs(r[5]) for r in g]):.2f} deg' if g else f'kerb {H:.0f} mm: nothing found', flush=True)
import csv; csv.writer(open(f'{out}/render_camera.csv', 'w', newline='')).writerows([['kerb_mm', 'camera', 'true_distance_m', 'distance_error_mm', 'height_error_mm', 'direction_error_deg']] + rows)
