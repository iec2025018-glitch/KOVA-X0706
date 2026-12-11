#!/usr/bin/env python3
"""Localization test arena (masqiller_tests/loc): textured ground, walled 24 x 18 m area, pillars, a 10 deg ramp.

  python3 make_arena.py            -> worlds/loc_arena_{asphalt,grass,plain}.sdf + textures + ground mesh
Ground textures are procedural and tile every 2 m (2 mm per texel, about the D435i footprint at 1 m):
  asphalt  multi-scale aggregate (good texture for visual odometry)
  grass    dense fine blades, low contrast, strongly repetitive (hard for VO, as real grass)
  plain    smooth concrete, almost no texture (VO must reject)
Layout (world frame): walls 1.8 m high at x = -12 / +12, y = -9 / +9; free square/figure-8 area around (0, 2);
ramp along +x at y = -6: low edge x = -8.5, 5 m at 10 deg (top 0.87 m), then a 2 m platform.
"""
import math
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.join(HERE, 'worlds')
os.makedirs(W, exist_ok=True)
N = 1024
rng = np.random.default_rng(7)


def periodic_noise(beta, seed):
    """tileable 1/f^beta noise in [0, 1]."""
    r = np.random.default_rng(seed)
    f = np.fft.fftfreq(N)
    fx, fy = np.meshgrid(f, f)
    fr = np.sqrt(fx * fx + fy * fy)
    fr[0, 0] = 1
    spec = (r.normal(size=(N, N)) + 1j * r.normal(size=(N, N))) / fr ** beta
    spec[0, 0] = 0
    img = np.real(np.fft.ifft2(spec))
    return (img - img.min()) / (img.max() - img.min())


def asphalt():
    base = 0.55 * periodic_noise(1.6, 1) + 0.45 * periodic_noise(0.6, 2)
    img = 70 + 60 * base
    # aggregate: light and dark stones 2-8 texels
    for k, (n, lo, hi, val) in enumerate(((5000, 1, 4, 175), (4000, 1, 3, 40), (800, 3, 6, 150))):
        xs, ys = rng.integers(0, N, n), rng.integers(0, N, n)
        rs = rng.integers(lo, hi, n)
        for x, y, r in zip(xs, ys, rs):
            for dx in (-N, 0, N):
                for dy in (-N, 0, N):
                    cv2.circle(img, (int(x + dx), int(y + dy)), int(r), float(val + rng.normal(0, 15)), -1)
    img = cv2.GaussianBlur(img, (0, 0), 0.8)
    return np.dstack([img, img, img * 1.02]).clip(0, 255).astype(np.uint8)


def grass():
    base = periodic_noise(1.2, 3)
    g = np.zeros((N, N, 3), np.float32)
    g[..., 1] = 95 + 40 * base
    g[..., 0] = 45 + 25 * base
    g[..., 2] = 55 + 15 * base
    # many short thin blades, random direction, slightly lighter/darker than the base: fine and repetitive
    for _ in range(26000):
        x, y = rng.integers(0, N, 2)
        a = rng.uniform(0, math.pi)
        L = rng.uniform(6, 16)
        c = float(rng.normal(0, 14))
        x2, y2 = int(x + L * math.cos(a)), int(y + L * math.sin(a))
        col = (float(np.clip(45 + c * 0.6, 0, 255)), float(np.clip(110 + c, 0, 255)), float(np.clip(55 + c * 0.4, 0, 255)))
        for dx in (-N, 0, N):
            for dy in (-N, 0, N):
                cv2.line(g, (int(x + dx), int(y + dy)), (x2 + dx, y2 + dy), col, 1, cv2.LINE_AA)
    g = cv2.GaussianBlur(g, (0, 0), 1.0)
    return g.clip(0, 255).astype(np.uint8)[..., ::-1]


def plain():
    img = 128 + 6 * (periodic_noise(2.2, 4) - 0.5)
    img = cv2.GaussianBlur(img, (0, 0), 3)
    return np.dstack([img] * 3).clip(0, 255).astype(np.uint8)


def ground_obj(path, half=20.0, tile=2.0):
    n = half * 2 / tile
    with open(path, 'w') as f:
        f.write(f'# {2 * half} m square, texture repeats every {tile} m\n')
        for x, y in ((-half, -half), (half, -half), (half, half), (-half, half)):
            f.write(f'v {x} {y} 0\n')
        for u, v in ((0, 0), (n, 0), (n, n), (0, n)):
            f.write(f'vt {u} {v}\n')
        f.write('vn 0 0 1\nf 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')


def box(name, x, y, z, sx, sy, sz, color='0.6 0.6 0.6', pitch=0.0, tex=None):
    mat = f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>' if tex is None else \
        f'<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{tex}</albedo_map><roughness>0.9</roughness>' \
        f'<metalness>0</metalness></metal></pbr></material>'
    return f'''    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 {pitch:.6f} 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{mat}</visual>
      </link></model>
'''


def world(kind, tex_path, mesh_path, ramp_deg=10.0):
    m = []
    H = 1.8
    m.append(box('wall_n', 0, 9, H / 2, 24.2, 0.2, H, '0.7 0.7 0.68'))
    m.append(box('wall_s', 0, -9, H / 2, 24.2, 0.2, H, '0.7 0.7 0.68'))
    m.append(box('wall_e', 12, 0, H / 2, 0.2, 18.2, H, '0.65 0.66 0.7'))
    m.append(box('wall_w', -12, 0, H / 2, 0.2, 18.2, H, '0.65 0.66 0.7'))
    for i, (x, y) in enumerate(((5.5, 5.0), (-4.0, 6.5), (7.5, -2.5), (-6.5, 1.5), (3.0, -4.0), (9.0, 6.5))):
        m.append(box(f'pillar_{i}', x, y, H / 2, 0.35, 0.35, H, '0.75 0.45 0.25'))
    for i, (x, y, sx, sy) in enumerate(((-9.5, 6.0, 1.2, 0.8), (10.0, -7.0, 0.8, 1.6), (0.5, 7.8, 2.0, 0.6))):
        m.append(box(f'crate_{i}', x, y, 0.5, sx, sy, 1.0, '0.45 0.55 0.35'))
    # ramp: 5 m at 10 deg, 1.6 m wide, low edge at x = -8.5, y = -6 (board 0.1 m thick, top surface flush at the edge)
    a = math.radians(ramp_deg)   # 11 Dec: parameter (10 deg is beyond the JGB37-520 330 rpm at eta 0.297/0.6)
    L, th = 5.0, 0.1
    cx = -8.5 + L / 2 * math.cos(a) + th / 2 * math.sin(a)
    cz = L / 2 * math.sin(a) - th / 2 * math.cos(a)
    m.append(box(f'ramp_{ramp_deg:g}deg', cx, -6.0, cz, L, 1.6, th, pitch=-a, tex=tex_path))
    top = L * math.sin(a)
    x_top = -8.5 + L * math.cos(a)
    m.append(box('ramp_platform', x_top + 1.0, -6.0, top / 2, 2.0, 1.6, top, tex=tex_path))
    return f'''<?xml version="1.0"?>
<!-- generated by make_arena.py ({kind} ground): masqiller localization test arena -->
<sdf version="1.9">
  <world name="loc_arena">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.45 0.45 0.45 1</ambient><background>0.7 0.8 0.95 1</background></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.88 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.2 -0.9</direction></light>
    <model name="ground"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><mesh><uri>file://{mesh_path}</uri></mesh></geometry>
          <material><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>
            <pbr><metal><albedo_map>{tex_path}</albedo_map><roughness>0.95</roughness><metalness>0</metalness></metal></pbr>
          </material></visual>
      </link></model>
{''.join(m)}  </world>
</sdf>
'''


if __name__ == '__main__':
    mesh = os.path.join(W, 'ground_40m.obj')
    ground_obj(mesh)
    for kind, fn in (('asphalt', asphalt), ('grass', grass), ('plain', plain)):
        tex = os.path.join(W, f'tex_{kind}.png')
        cv2.imwrite(tex, fn())
        open(os.path.join(W, f'loc_arena_{kind}.sdf'), 'w').write(world(kind, tex, mesh))
        print('wrote', kind)
