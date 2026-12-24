#!/usr/bin/env python3
"""rl_slope.sdf: fastsim SlopeClimbEnv boards in Gazebo (3 m long along the slope, 4 m wide, low edge flush at x = 1.0,
top edge a free drop), one lane per angle (LANES), floor / plugins as validation_courses.sdf (mu 1.0)."""
import math, sys
LANES = {10: 0.0, 15: 6.0}
SRC = sys.argv[1]; OUT = sys.argv[2]
head = open(SRC).read().split('<!-- ===== C0')[0].replace('<world name="validation_courses">', '<world name="rl_slope">')
L, W, T = 3.0, 4.0, 0.018
boards = ''
for a, y in LANES.items():
    r = math.radians(a)
    x = 1.0 + L / 2 * math.cos(r) + T / 2 * math.sin(r); z = L / 2 * math.sin(r) - T / 2 * math.cos(r)
    boards += f'''    <model name="rl_board_{a:02d}">  <!-- START x=0 y={y} z=0.12 yaw=0 -->
      <static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 {-r:.6f} 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{L} {W} {T}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>{L} {W} {T}</size></box></geometry>
          <material><ambient>0.8 0.68 0.45 1</ambient><diffuse>0.8 0.68 0.45 1</diffuse></material></visual>
      </link>
    </model>
'''
open(OUT, 'w').write(head + boards + '  </world>\n</sdf>\n')
print(OUT)
