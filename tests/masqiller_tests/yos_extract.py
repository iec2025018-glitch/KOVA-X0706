"""Extract Yosemite collision-mesh triangles near test sites into yospen/ground_<site>.npz.
All yosemite_terrain col_*.obj and yosemite_rocks collision meshes are in world coordinates
(the models have no <pose>/<scale> in yosemite.sdf), so vertices are used as-is."""
import glob, os, sys
import numpy as np
M = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/yosemite_real')
FILES = sorted(glob.glob(M + '/yosemite_terrain/meshes/col_*.obj')) + sorted(glob.glob(M + '/yosemite_rocks/meshes/rocks_collision_*.obj'))
SITES = {'meadow': (9.5, -6.5), 'talus': (178.5, 5.5), 'road': (35.5, -30.5), 'trail': (11.5, -20.5), 'granite': (-77.5, 295.5)}
B = 10.0
out = {s: [] for s in SITES}
for f in FILES:
    V, F = [], []
    with open(f) as fh:
        for l in fh:
            if l[:2] == 'v ': V.append(l[2:].split())
            elif l[:2] == 'f ': F.append([int(t.split('/')[0]) for t in l[2:].split()[:3]])
    V = np.array(V, float); F = np.array(F, int) - 1; T = V[F]  # (n,3,3)
    lo, hi = T[:, :, :2].min(1), T[:, :, :2].max(1)
    for s, (x, y) in SITES.items():
        m = (hi[:, 0] > x - B) & (lo[:, 0] < x + B) & (hi[:, 1] > y - B) & (lo[:, 1] < y + B)
        if m.any(): out[s].append((os.path.basename(f), T[m]))
    print(f, len(F), {s: sum(len(t) for n, t in out[s] if n == os.path.basename(f)) for s in SITES}, flush=True)
for s, L in out.items():
    np.savez(os.path.expanduser(f'~/swerve_metrics/masqiller_tests/yospen/ground_{s}.npz'),
             tris=np.concatenate([t for _, t in L]), src=np.concatenate([[n] * len(t) for n, t in L]))
