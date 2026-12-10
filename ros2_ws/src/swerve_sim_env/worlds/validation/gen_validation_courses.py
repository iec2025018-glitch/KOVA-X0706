#!/usr/bin/env python3
"""Generate validation_courses.sdf (roadmap gate A10) from the course table below.

All courses are static primitives on a flat ground plane, one lane per course variant, lanes spaced
2.5 m in y, travel direction +x, start pose at x = 0 (except where noted).
Geometry is documented in docs/VALIDATION_COURSES.md; change it here and in the doc together.
Run:  python3 gen_validation_courses.py > validation_courses.sdf && gz sdf -k validation_courses.sdf
"""
import math

# ---- surface friction (CALIBRATE: replace with A6 tilt-board values for the real test site) ----
MU_FLOOR = 1.0   # test-hall floor
MU_PLY = 1.0     # 15/18 mm plywood (slopes, steps, decks, gap walls)
MU_PAVER = 1.0   # concrete pavers (rock garden)
MU_LOW = 0.4     # low-mu / loose patch (placeholder; real sand needs the A6 terrain model)
T = 0.018        # slope-board thickness (18 mm plywood)
SPAWN_DZ = 0.12  # harness convention: spawn z = ground (surface) height + 0.12 m

out = []
starts = []      # (course id, label, x, y, z, yaw) for the markdown table


def box(name, xyz, rpy, size, mu, rgb, comment=None):
    if comment:
        out.append(f'    <!-- {comment} -->')
    x, y, z = xyz; r, p, w = rpy; sx, sy, sz = size
    col = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
    out.append(f'''    <model name="{name}">
      <static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} {r:.6f} {p:.6f} {w:.6f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>
      </link>
    </model>''')


def start(cid, label, x, y, z, yaw=0.0):
    starts.append((cid, label, x, y, z, yaw))
    out.append(f'    <!-- START {cid} {label}: x={x:.3f} y={y:.3f} z={z:.3f} yaw={yaw:.3f} -->')


PLY = (0.80, 0.68, 0.45); PLY2 = (0.70, 0.58, 0.38); RED = (0.75, 0.2, 0.2)
CONC = (0.55, 0.55, 0.52); SAND = (0.86, 0.78, 0.55); MARK = (0.15, 0.15, 0.15)

# ---------------- C0 flat baseline ----------------
y = 0.0
out.append('\n    <!-- ===== C0 flat baseline (y = 0): bare floor, clear 4 m x 3 m; start/finish marks only ===== -->')
start('C0', 'flat', 0.0, y, SPAWN_DZ)
box('c0_mark_start', (0.0, y - 0.9, 0.0005), (0, 0, 0), (0.02, 0.3, 0.001), MU_FLOOR, MARK)
box('c0_mark_2m', (2.0, y - 0.9, 0.0005), (0, 0, 0), (0.02, 0.3, 0.001), MU_FLOOR, MARK)

# ---------------- C1 slope ladder ----------------
L = 1.22; W = 1.22
for i, deg in enumerate([5, 10, 15, 20, 25]):
    y = 2.5 * (i + 1); th = math.radians(deg); x0 = 1.0
    out.append(f'\n    <!-- ===== C1 slope ladder {deg} deg (y = {y}): 1.22 x 1.22 m board, low edge flush at x = {x0}, '
               f'rises {L*math.sin(th)*1000:.0f} mm, top edge is free (drop) ===== -->')
    start('C1', f'slope_{deg}', 0.0, y, SPAWN_DZ)
    tx = x0 + L / 2 * math.cos(th); tz = L / 2 * math.sin(th)
    box(f'c1_slope_{deg:02d}', (tx + T / 2 * math.sin(th), y, tz - T / 2 * math.cos(th)), (0, -th, 0), (L, W, T), MU_PLY, PLY)

# ---------------- C2 side slope ----------------
L = 2.44; W = 1.22
for i, deg in enumerate([10, 15, 20]):
    y = 15.0 + 2.5 * i; th = math.radians(deg); xs = -0.35
    out.append(f'\n    <!-- ===== C2 side slope {deg} deg (y = {y}): 2.44 m (x) x 1.22 m board rolled {deg} deg, rises toward +y; '
               f'surface midline (plan) at y = {y}, height there {0.61*math.sin(th)*1000:.0f} mm; robot starts ON the board ===== -->')
    hmid = W / 2 * math.sin(th)
    start('C2', f'side_{deg}', 0.0, y, hmid + 0.238 * math.tan(th) + SPAWN_DZ)
    ty = y; tz = hmid   # top-surface centre
    box(f'c2_side_{deg:02d}', (xs + L / 2, ty + T / 2 * math.sin(th), tz - T / 2 * math.cos(th)), (th, 0, 0), (L, W, T), MU_PLY, PLY)

# ---------------- C3 steps ----------------
for i, mm in enumerate([30, 45, 60, 75]):
    y = -2.5 * (i + 1); h = mm / 1000
    out.append(f'\n    <!-- ===== C3 step {mm} mm (y = {y}): platform 0.80 m (x) x 1.22 m, h = {mm} mm, '
               f'square up-edge at x = 1.00, square down-edge at x = 1.80 ===== -->')
    start('C3', f'step_{mm}', 0.0, y, SPAWN_DZ)
    box(f'c3_step_{mm:03d}', (1.4, y, h / 2), (0, 0, 0), (0.8, 1.22, h), MU_PLY, PLY)

# ---------------- C4/C5 ditches (between two 60 mm decks; ditch bottom = floor) ----------------
for cid, y, gap in [('C4', -12.5, 0.120), ('C5', -15.0, 0.250)]:
    h = 0.060; xa0, xa1 = -0.6, 1.0; xb0 = xa1 + gap; xb1 = xb0 + 1.2
    out.append(f'\n    <!-- ===== {cid} ditch {gap*1000:.0f} mm wide x 60 mm deep (y = {y}): deck A x {xa0}..{xa1}, '
               f'ditch x {xa1}..{xb0:.3f}, deck B x {xb0:.3f}..{xb1:.3f}; decks 1.22 m wide, 60 mm high ===== -->')
    start(cid, f'ditch_{gap*1000:.0f}', 0.0, y, h + SPAWN_DZ)
    if cid == 'C5':
        # alternative start: front axle over the ditch centre (wheelbase 0.2806 m)
        start(cid, f'ditch_{gap*1000:.0f}_front_axle_in', xa1 + gap / 2 - 0.1403, y, h + SPAWN_DZ)
    box(f'{cid.lower()}_deck_a', ((xa0 + xa1) / 2, y, h / 2), (0, 0, 0), (xa1 - xa0, 1.22, h), MU_PLY, PLY)
    box(f'{cid.lower()}_deck_b', ((xb0 + xb1) / 2, y, h / 2), (0, 0, 0), (xb1 - xb0, 1.22, h), MU_PLY, PLY2)

# ---------------- C6 narrow gaps ----------------
for i, mm in enumerate([450, 500, 560]):
    y = -17.5 - 2.5 * i; g = mm / 1000; tw = 0.2; hw = 0.30
    out.append(f'\n    <!-- ===== C6 narrow gap {mm} mm (y = {y}): two walls 1.00 m (x 1.0..2.0) x 0.20 x 0.30 m high, '
               f'inner faces at y = {y} +/- {g/2:.3f} ===== -->')
    start('C6', f'gap_{mm}', 0.0, y, SPAWN_DZ)
    for side, s in (('l', 1), ('r', -1)):
        box(f'c6_gap_{mm}_{side}', (1.5, y + s * (g / 2 + tw / 2), hw / 2), (0, 0, 0), (1.0, tw, hw), MU_PLY, RED)

# ---------------- C7 low-mu / loose patch ----------------
y = -25.0
out.append(f'\n    <!-- ===== C7 low-mu / loose patch (y = {y}): zone x 1.0..3.0, y +/- 0.60, 10 mm slab with its top 1 mm above '
           f'the floor, mu = {MU_LOW}. Friction surrogate ONLY: no sinkage or bulldozing (real sand needs the A6 terrain model) ===== -->')
start('C7', 'low_mu', 0.0, y, SPAWN_DZ)
start('C7', 'low_mu_centre', 2.0, y, 0.001 + SPAWN_DZ)
box('c7_low_mu_zone', (2.0, y, 0.001 - 0.005), (0, 0, 0), (2.0, 1.2, 0.010), MU_LOW, SAND)

# ---------------- C8 stuck-wheel pit ----------------
y = -27.5; h = 0.075; px0, px1 = 0.9, 1.1; py0, py1 = y + 0.138, y + 0.338; x0, x1 = -0.6, 1.8; yl, yr = y + 0.61, y - 0.61
out.append(f'\n    <!-- ===== C8 stuck-wheel pit (y = {y}): deck 2.40 m (x {x0}..{x1}) x 1.22 m x 75 mm high, with a 200 x 200 mm '
           f'through-hole (bottom = floor, 75 mm deep) at x {px0}..{px1}, y {py0:.3f}..{py1:.3f} (under the front-left wheel '
           f'track at width 0) ===== -->')
start('C8', 'pit_drive_in', 0.0, y, h + SPAWN_DZ)
start('C8', 'pit_wheel_in', (px0 + px1) / 2 - 0.1403, y, h + SPAWN_DZ)
box('c8_deck_back', ((x0 + px0) / 2, y, h / 2), (0, 0, 0), (px0 - x0, 1.22, h), MU_PLY, PLY)
box('c8_deck_front', ((px1 + x1) / 2, y, h / 2), (0, 0, 0), (x1 - px1, 1.22, h), MU_PLY, PLY)
box('c8_deck_left', ((px0 + px1) / 2, (py1 + yl) / 2, h / 2), (0, 0, 0), (px1 - px0, yl - py1, h), MU_PLY, PLY)
box('c8_deck_right', ((px0 + px1) / 2, (yr + py0) / 2, h / 2), (0, 0, 0), (px1 - px0, py0 - yr, h), MU_PLY, PLY)

# ---------------- C9 rock garden (Rubicon surrogate) ----------------
y = -30.0
P = (0.20, 0.10, 0.050)   # concrete paver 200 x 100 x 50 mm (long axis along x at yaw 0)
B = (0.30, 0.30, 0.030)   # plywood pad 300 x 300 x 30 mm (2 x 15 mm)
ITEMS = [  # (id, type, x, dy, yaw deg)
    (1, 'P', 1.20, +0.24, 90), (2, 'P', 1.55, -0.24, 90), (3, 'B', 1.90, +0.20, 0), (4, 'P', 1.90, -0.24, 0),
    (5, 'P', 2.30, 0.00, 90), (6, 'P', 2.65, +0.24, 45), (7, 'B', 2.65, -0.20, 0), (8, 'P', 3.00, +0.24, 90),
    (9, 'P', 3.00, -0.24, 90), (10, 'P', 3.35, -0.24, 90)]
out.append(f'\n    <!-- ===== C9 rock garden (y = {y}): 8 concrete pavers 200x100x50 mm + 2 plywood pads 300x300x30 mm '
           f'on the floor, x 1.1..3.4; layout table in VALIDATION_COURSES.md ===== -->')
start('C9', 'rock_garden', 0.0, y, SPAWN_DZ)
for k, t, x, dy, yaw in ITEMS:
    s = P if t == 'P' else B
    box(f'c9_item_{k:02d}', (x, y + dy, s[2] / 2), (0, 0, math.radians(yaw)), s,
        MU_PAVER if t == 'P' else MU_PLY, CONC if t == 'P' else PLY)

HEAD = '''<?xml version="1.0"?>
<!-- validation_courses: roadmap gate A10. Canonical sim-vs-real courses C0-C9, laid side by side on a flat floor.
     GENERATED by gen_validation_courses.py; edit the generator, not this file. Spec: docs/VALIDATION_COURSES.md.
     Lanes run along +x, 2.5 m apart in y. Each course's start pose is marked with a "START" comment.
     World plugins, physics (1 ms) and light copied from masqiller_description/worlds/masqiller_test.sdf.
     Friction: floor/plywood/pavers mu 1.0 (uncalibrated, replace with A6 values); C7 patch mu 0.4. -->
<sdf version="1.9">
  <world name="validation_courses">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- floor: covers x -38..42, y -45..35 (all lanes) -->
    <model name="ground_plane">
      <static>true</static><pose>2 -5 0 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <surface><friction><ode><mu>''' + str(MU_FLOOR) + '''</mu><mu2>''' + str(MU_FLOOR) + '''</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>
      </link>
    </model>'''

if __name__ == '__main__':
    import sys
    if '--starts' in sys.argv:
        for s in starts:
            print('| {} | `{}` | {:.3f} | {:.3f} | {:.3f} | {:.3f} |'.format(*s))
    else:
        print(HEAD + '\n'.join(out) + '\n  </world>\n</sdf>')
