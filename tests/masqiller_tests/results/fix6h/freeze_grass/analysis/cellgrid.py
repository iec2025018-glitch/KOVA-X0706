#!/usr/bin/env python3
"""cellgrid.py <cells.npz> <x0> <x1> <y0> <y1> [field ...]: read-only. Print the live map fields as an x (rows) by
y (columns) grid; default fields: z (support), top_z - z, veg, step_m."""
import sys
import numpy as np
D = dict(np.load(sys.argv[1])); rob = D.pop('robot')
x0, x1, y0, y1 = map(float, sys.argv[2:6]); fields = sys.argv[6:] or ['z', 'vh', 'veg', 'step_m']
r = 0.05
ix = np.round(D['x'] / r - 0.5).astype(int); iy = np.round(D['y'] / r - 0.5).astype(int)
X = np.arange(int(np.floor(x0 / r)), int(np.ceil(x1 / r)) + 1); Y = np.arange(int(np.floor(y0 / r)), int(np.ceil(y1 / r)) + 1)
lut = {(a, b): k for k, (a, b) in enumerate(zip(ix, iy))}
print(f'robot {np.round(rob, 3)}')
for fn in fields:
    v = D['top_z'] - D['z'] if fn == 'vh' else D[fn]
    print(f'--- {fn}   cols y: ' + ' '.join(f'{(b + .5) * r:+6.2f}' for b in Y))
    for a in X[::-1]:
        print(f'x {(a + .5) * r:6.2f} ' + ' '.join(f'{v[lut[(a, b)]]:6.3f}' if (a, b) in lut else '     .' for b in Y))
