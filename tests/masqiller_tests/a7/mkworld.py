"""Write a7 tilt worlds: flat plane (mu 1) + optional 3 mm lateral stop lip outside the right wheels."""
import sys
w, lip, out = float(sys.argv[1]), sys.argv[2] == '1', sys.argv[3]
inner = 0.238 + w + 0.015 + 0.004          # right wheel outer face + 4 mm gap
lipxml = f'''
    <model name="lip"><static>true</static><pose>0 {-(inner + 0.01):.4f} 0.0015 0 0 0</pose><link name="link">
      <collision name="c"><geometry><box><size>3.0 0.02 0.003</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision></link></model>''' if lip else ''
open(out, 'w').write(f'''<?xml version="1.0"?>
<!-- A7 tilt-test world (gravity is tilted at runtime through /world/a7tilt/set_physics). Width offset {w} m, lip={lip}. -->
<sdf version="1.9">
  <world name="a7tilt">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <gravity>0 0 -9.81</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision></link></model>{lipxml}
  </world>
</sdf>
''')
