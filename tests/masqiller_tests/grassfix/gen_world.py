#!/usr/bin/env python3
"""grassfix.sdf: small test world for the vegetation-aware traversability layer (grass fix, 24 Dec).

Lane along +x (robot starts at x 0, y 0, yaw 0):
  open ground      x -2 .. 2.5   plain floor (asphalt class in TerrainZones, crr 0.012)
  meadow patch     x 2.5 .. 8.5, y -1.6 .. 1.6: Yosemite grass tufts (the same tuft generator, card layout and
                   ground_cover.png atlas as models/yosemite_real/yosemite_vegetation: 3 alpha-tested vertical cards per
                   tuft, 0.18-0.85 m tall, ~3.7 tufts/m^2 = the 'closed sward' near the Yosemite spawns), VISUAL ONLY.
                   TerrainZones class dry_meadow under it: crr 0.06, c_visc 2.0, veg drag (f_bend 6, c_visc 10) at
                   density 55 -- the Yosemite meadow values, without the Bekker soil rows.
  hidden rock      ellipsoid 0.32 x 0.26 m, top 0.12 m above ground, at x 6.5 y 0.0 (on the lane), inside the grass
  small rock       ellipsoid 0.20 x 0.16 m, top 0.08 m, at x 5.0 y -0.9 (beside the lane: map-only check)
  open ground      x 8.5 .. 12
Physics: 1 ms DART like the other masqiller test worlds (no physics changes).
Writes: grassfix.sdf, models/grassfix_grass/meshes/grass.obj, zones/{classes.u8,ground_z.f32,veg.u8}
"""
import math
import os
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
VEG = pathlib.Path.home() / 'ros2_ws/src/swerve_sim_env/scripts/yosemite_real'
sys.path.insert(0, str(VEG))
import addon_vegetation as AV  # noqa: E402  (no side effects on import: functions + constants only)

ROCKS = [('rock_hidden', 6.5, 0.0, (0.16, 0.13, 0.09), 0.12), ('rock_small', 5.0, -0.9, (0.10, 0.08, 0.06), 0.08)]
PATCH = (2.5, 8.5, -1.6, 1.6)
# --solids (grassfix2.sdf): more never-drivable things that must stay obstacles (negative tests), all off the lane
# (|y| >= 0.6; the record drive along y 0 passes them): (name, kind, x, y, size, rgb)
#   box size (lx, ly, lz) bottom on the ground; cyl_v (radius, length) upright; cyl_y (radius, length) lying along y
SOLIDS = [
    ('wall_edge', 'box', 2.55, 1.05, (0.10, 0.80, 0.70), (0.45, 0.45, 0.45)),    # at the meadow edge, above the camera
    ('slab_facing', 'box', 3.6, -0.95, (0.08, 0.60, 0.45), (0.45, 0.45, 0.45)),  # inside grass, face toward the camera
    ('post', 'cyl_v', 4.2, 0.65, (0.03, 0.60), (0.40, 0.35, 0.30)),             # thin post in grass
    ('log', 'cyl_y', 7.2, -0.75, (0.08, 0.70), (0.40, 0.30, 0.20)),             # lying log, top 0.16, in grass
    ('green_box', 'box', 7.5, 0.85, (0.30, 0.30, 0.25), (0.45, 0.44, 0.25)),     # grass-coloured box (no colour help)
]
# --tall (grassfix3.sdf): + walls taller than the camera inside the grass (only their lower part is in view, no top
# surface is ever seen: the hardest case for a porosity test), grass-coloured
TALL = [
    ('tall_wall_lane', 'box', 8.1, 0.0, (0.10, 1.00, 1.00), (0.45, 0.44, 0.25)),   # across the lane end, face to camera
    ('tall_wall_side', 'box', 4.7, 1.15, (0.10, 0.70, 1.00), (0.45, 0.44, 0.25)),  # beside the lane, face to camera
]


def grass_obj(path):
    rng = np.random.default_rng(31)
    x0, x1, y0, y1 = PATCH
    area = (x1 - x0) * (y1 - y0)
    green = 0.3                                            # Yosemite meadow near the spawns (NDVI-derived 0..1)
    per = 1.0 * AV.MEADOW_NEAR_BOOST * (0.9 + 1.1 * green)  # lod 1 x boost x density: tufts / m^2 (as build())
    n = rng.poisson(per * area)
    gx, gy = rng.uniform(x0, x1, n), rng.uniform(y0, y1, n)
    ht = np.clip(0.28 + 0.42 * green + rng.normal(0, 0.08, n), 0.18, 0.85)
    w = ht * rng.uniform(1.1, 1.6, n)
    use_green = rng.random(n) < 0.15 + 0.55 * green
    uv = np.where(use_green[:, None], np.array(AV.REG['grass_green']), np.array(AV.REG['grass_dry']))
    v, vt, vn, f = AV.tufts(gx, gy, np.zeros(n), w, ht, rng, uv, 3)
    path.parent.mkdir(parents=True, exist_ok=True)
    AV.write_obj(path, v, f, vt, vn)                      # metres, 1 cm precision (as the Yosemite meshes)
    return n, float(ht.mean()), float(np.percentile(ht, 90))


def zones():
    """1200 x 1200-style rasters, here 0.25 m over x -5..15, y -5..5 (row 0 north = +y)."""
    res, ox, oy, W, H = 0.25, -5.0, 5.0, 81, 41
    cls = np.full((H, W), 6, np.uint8)                   # asphalt (crr 0.012) everywhere ...
    veg = np.zeros((H, W), np.uint8)
    jj, ii = np.meshgrid(np.arange(W), np.arange(H))
    X, Y = ox + jj * res, oy - ii * res
    x0, x1, y0, y1 = PATCH
    m = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    cls[m] = 0                                           # ... dry_meadow under the grass
    veg[m] = 55                                          # Yosemite 40-70: taller, greener meadow grass
    d = HERE / 'zones'
    d.mkdir(exist_ok=True)
    cls.tofile(d / 'classes.u8')
    veg.tofile(d / 'veg.u8')
    np.zeros((H, W), '<f4').tofile(d / 'ground_z.f32')
    return dict(res=res, ox=ox, oy=oy, W=W, H=H, dir=str(d))


def solids_xml():
    import json
    xml, meta = '', []
    for name, kind, x, y, sz, c in SOLIDS + (TALL if '--tall' in sys.argv else []):
        col = f'{c[0]} {c[1]} {c[2]} 1'
        if kind == 'box':
            g = f'<geometry><box><size>{sz[0]} {sz[1]} {sz[2]}</size></box></geometry>'
            pose, top, hx, hy = f'{x} {y} {sz[2] / 2} 0 0 0', sz[2], sz[0] / 2, sz[1] / 2
        elif kind == 'cyl_v':
            g = f'<geometry><cylinder><radius>{sz[0]}</radius><length>{sz[1]}</length></cylinder></geometry>'
            pose, top, hx, hy = f'{x} {y} {sz[1] / 2} 0 0 0', sz[1], sz[0], sz[0]
        else:
            g = f'<geometry><cylinder><radius>{sz[0]}</radius><length>{sz[1]}</length></cylinder></geometry>'
            pose, top, hx, hy = f'{x} {y} {sz[0]} 1.5708 0 0', 2 * sz[0], sz[0], sz[1] / 2
        xml += (f'<model name="{name}"><static>true</static><pose>{pose}</pose><link name="l">'
                f'<collision name="c">{g}</collision><visual name="v">{g}<material><ambient>{col}</ambient>'
                f'<diffuse>{col}</diffuse></material></visual></link></model>\n')
        meta.append(dict(name=name, kind='box', x=x, y=y, hx=hx, hy=hy, top=top))
    for name, x, y, r, top in ROCKS:
        meta.append(dict(name=name, kind='ell', x=x, y=y, hx=r[0], hy=r[1], top=top))
    (HERE / ('solids3.json' if '--tall' in sys.argv else 'solids.json')).write_text(json.dumps(meta, indent=1))
    return xml


def main():
    two = '--solids' in sys.argv or '--tall' in sys.argv
    out = HERE / ('grassfix3.sdf' if '--tall' in sys.argv else 'grassfix2.sdf' if two else 'grassfix.sdf')
    n, hm, h90 = grass_obj(HERE / 'models/grassfix_grass/meshes/grass.obj')
    z = zones()
    mat = AV.material_xml('ground')
    rocks = ''
    for name, x, y, r, top in ROCKS:
        g = f'<geometry><ellipsoid><radii>{r[0]} {r[1]} {r[2]}</radii></ellipsoid></geometry>'
        rocks += (f'<model name="{name}"><static>true</static><pose>{x} {y} {top - r[2]:.3f} 0 0 0.3</pose><link name="l">'
                  f'<collision name="c">{g}<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
                  f'<visual name="v">{g}<material><ambient>0.42 0.40 0.37 1</ambient><diffuse>0.42 0.40 0.37 1</diffuse></material></visual>'
                  '</link></model>\n')
    surf = ('<surface id="0" name="dry_meadow" crr="0.06" c_visc="2.0" c_vert="0.0" sink="0.0" mu="0.6"/>'
            '<surface id="6" name="asphalt" crr="0.012" c_visc="0.0" c_vert="0.0" sink="0.0" mu="0.85"/>')
    sdf = f'''<?xml version="1.0"?>
<!-- grassfix: GENERATED by gen_world.py. {n} grass tufts (mean height {hm:.2f} m, p90 {h90:.2f} m) in x {PATCH[0]}..{PATCH[1]},
     hidden rock (top 0.12 m) at x 6.5 y 0 inside the grass, small rock (top 0.08 m) at x 5.0 y -0.9.
     Start: x 0 y 0 z 0.12 yaw 0. -->
<sdf version="1.9">
  <world name="grassfix">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="swerve-terrain-zones-system" name="swerve_sim_env::TerrainZones">
      <model_name>masqiller</model_name><link_suffix>_wheel</link_suffix><wheel_radius>0.040</wheel_radius>
      <contact_band>0.04</contact_band>
      <class_map>{z['dir']}/classes.u8</class_map><ground_z>{z['dir']}/ground_z.f32</ground_z>
      <veg_map>{z['dir']}/veg.u8</veg_map><veg f_bend="6.0" c_visc="10.0" chassis_share="0.4"/>
      <origin_x>{z['ox']}</origin_x><origin_y>{z['oy']}</origin_y><resolution>{z['res']}</resolution>
      <width>{z['W']}</width><height>{z['H']}</height>
      <topic>/terrain/surface</topic><wheels_topic>/terrain/wheels</wheels_topic><effects_topic>/terrain/effects</effects_topic>
      <wheel_width>0.05</wheel_width><steer_link_suffix>_steer</steer_link_suffix><chassis_link>base_link</chassis_link>
      {surf}
    </plugin>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.8 0.9 1</background><grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction></light>
    <model name="ground_plane"><static>true</static><pose>5 0 0 0 0 0</pose><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 20</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 20</size></plane></geometry>
        <material><ambient>0.50 0.46 0.40 1</ambient><diffuse>0.50 0.46 0.40 1</diffuse></material></visual></link></model>
    <model name="grass_visual_only"><static>true</static><link name="l">
      <visual name="grass"><cast_shadows>false</cast_shadows><geometry><mesh><uri>file://{HERE}/models/grassfix_grass/meshes/grass.obj</uri></mesh></geometry>{mat}</visual></link></model>
{rocks}{solids_xml() if two else ''}  </world>
</sdf>
'''
    out.write_text(sdf)
    print(f'{out}: {n} tufts, mean h {hm:.2f} m, p90 {h90:.2f} m')


if __name__ == '__main__':
    main()
