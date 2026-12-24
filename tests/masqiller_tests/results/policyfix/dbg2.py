import glob, math, os, pickle, sys
import numpy as np
run, xq, u0, u1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
frames = []
for f in sorted(glob.glob(os.path.join(run, 'rec_*.pkl'))):
    frames += pickle.load(open(f, 'rb'))
fr = min((f for f in frames if f['cells'] is not None), key=lambda f: abs(f['pose'][0] - xq))
c = fr['cells']; p = fr['pose']; hd = fr['cmd'].get('heading', p[2]); cs, sn = math.cos(hd), math.sin(hd)
dx, dy = c['x'] - p[0], c['y'] - p[1]; u = dx * cs + dy * sn; v = -dx * sn + dy * cs
sel = (u >= u0) & (u < u1) & (np.abs(v) < float(sys.argv[5]) if len(sys.argv) > 5 else 0.45)
o = np.argsort(v[sel])
print('pose', p)
for i in np.where(sel)[0][np.argsort(v[sel])]:
    print(f"u {u[i]:.3f} v {v[i]:+.3f} z {c['z'][i]:.3f} step {c['step_m'][i]:.3f} rough {c['rough_m'][i]:.3f} var {c['variance'][i]:.5f} gx {c['grad_x'][i]:+.3f} gy {c['grad_y'][i]:+.3f}")
