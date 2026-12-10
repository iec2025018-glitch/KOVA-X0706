"""Collision-mesh ground reference for Yosemite (triangles cached by yos_extract.py).
h(x, y) -> top surface z of the collision meshes (max over triangles covering the point), src(x, y) -> mesh name."""
import os
import numpy as np
class Ground:
    def __init__(self, site, cell=0.5):
        d = np.load(os.path.expanduser(f'~/swerve_metrics/masqiller_tests/yospen/ground_{site}.npz'))
        self.T, self.S = d['tris'], d['src']; self.cell = cell; self.grid = {}
        lo, hi = self.T[:, :, :2].min(1), self.T[:, :, :2].max(1)
        for i in range(len(self.T)):
            for gx in range(int(np.floor(lo[i, 0] / cell)), int(np.floor(hi[i, 0] / cell)) + 1):
                for gy in range(int(np.floor(lo[i, 1] / cell)), int(np.floor(hi[i, 1] / cell)) + 1):
                    self.grid.setdefault((gx, gy), []).append(i)
    def query(self, x, y):
        best, src = -np.inf, None
        for i in self.grid.get((int(np.floor(x / self.cell)), int(np.floor(y / self.cell))), []):
            a, b, c = self.T[i]
            d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(d) < 1e-12: continue
            l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / d
            l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / d
            l3 = 1 - l1 - l2
            if min(l1, l2, l3) >= -1e-9:
                z = l1 * a[2] + l2 * b[2] + l3 * c[2]
                if z > best: best, src = z, str(self.S[i])
        return best, src
    def h(self, x, y): return self.query(x, y)[0]
