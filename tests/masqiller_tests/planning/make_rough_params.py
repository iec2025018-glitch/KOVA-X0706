"""nav2_params.yaml -> rough-terrain variant (Rubicon gate): no SLAM static layer (map = odom via a static TF),
/scan marks only within SCAN_MAX m (a 2D scan plane at 0.42 m hits rising ground on hills; the terrain_layer
grades terrain instead), ToF obstacle layer off (the ToFs see the ground on rocks), optional speed cap."""
import os
import sys
import yaml

src = os.path.expanduser('~/ros2_ws/install/masqiller_navigation/share/masqiller_navigation/config/nav2_params.yaml')
out = sys.argv[1]
scan_max = float(os.environ.get('SCAN_MAX', 1.2))
p = yaml.safe_load(open(src))
for cm in ('local_costmap', 'global_costmap'):
    rp = p[cm][cm]['ros__parameters']
    rp['plugins'] = [x for x in rp['plugins'] if x not in ('static_layer', 'tof_layer')]
    rp['obstacle_layer']['scan']['obstacle_max_range'] = scan_max
    rp['obstacle_layer']['scan']['raytrace_max_range'] = scan_max + 0.5
p['collision_monitor']['ros__parameters']['observation_sources'] = ['tof_cliff']
yaml.safe_dump(p, open(out, 'w'), sort_keys=False)
print('wrote', out)
