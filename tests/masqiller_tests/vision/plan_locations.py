#!/usr/bin/env python3
"""Plan the camera capture poses for the terrain dataset (locations.json).

For each surface class, target points of that class are sampled in the near-ground box; the robot is placed
1.2-3.0 m away at a random bearing, facing the target, on a drivable cell (not river, slope < 12 deg, no tree trunk
within 1.3 m, inside the box). The 7 worlds.yaml spawn points are added with 4 yaws each.

Split by LOCATION: the box is cut into 40 m blocks and whole blocks go to test (rarest class first, until every
class has >= ~22 % of its targets in test blocks). Train and test frames never share a block.
"""
import json
import pathlib
import re

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
SW = pathlib.Path.home() / 'ros2_ws/src/swerve_sim_env'
NAMES = ['dry_meadow', 'wet_marsh', 'granite', 'sand_bank', 'forest_duff', 'dirt_trail', 'asphalt', 'riverbed']
PER_CLASS = {0: 45, 1: 50, 2: 55, 3: 55, 4: 45, 5: 50, 6: 50, 7: 45}
BLOCK = 40.0
MARGIN = 8.0


class LabelMap:
    def __init__(self, path=HERE / 'label_map.npz'):
        d = np.load(path)
        self.t0, self.t1, self.z = d['tri0'], d['tri1'], d['z']
        self.x0, self.y0, self.res = float(d['x0']), float(d['y0']), float(d['res'])
        self.rdep = d['river_depth']
        self.n = self.z.shape[0]

    def _ij(self, x, y):
        fj = (np.asarray(x, float) - self.x0) / self.res
        fi = (self.y0 - np.asarray(y, float)) / self.res
        i = np.floor(fi).astype(int)
        j = np.floor(fj).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.n - 1) & (j < self.n - 1)
        ic, jc = np.clip(i, 0, self.n - 2), np.clip(j, 0, self.n - 2)
        return fi - ic, fj - jc, ic, jc, ok

    def cls(self, x, y):
        a, b, i, j, ok = self._ij(x, y)
        c = np.where(a + b > 1.0, self.t1[i, j], self.t0[i, j])
        return np.where(ok, c, 255).astype(np.uint8)

    def ground(self, x, y):
        a, b, i, j, ok = self._ij(x, y)
        z = self.z
        g = (z[i, j] * (1 - a) * (1 - b) + z[i, j + 1] * (1 - a) * b + z[i + 1, j] * a * (1 - b) + z[i + 1, j + 1] * a * b)
        return np.where(ok, g, np.nan)

    def river_depth(self, x, y):
        a, b, i, j, ok = self._ij(x, y)
        return np.where(ok, self.rdep[i, j], 0.0)


def trunks():
    s = (SW / 'worlds/yosemite_real/yosemite_core.sdf').read_text()
    pts = re.findall(r'<collision name="trunk_\d+"><pose>([-\d.]+) ([-\d.]+) ', s)
    return np.array(pts, float)


def main(seed=3):
    rng = np.random.default_rng(seed)
    L = LabelMap()
    T = trunks()
    print(f'{len(T)} trunks')
    lo, hi = L.x0 + MARGIN, L.x0 + (L.n - 1) * L.res - MARGIN
    # all fine-cell centres per class (triangle-0 class)
    cc = L.t0
    jj, ii = np.meshgrid(np.arange(cc.shape[1]), np.arange(cc.shape[0]))
    X = L.x0 + (jj + 0.33) * L.res
    Y = L.y0 - (ii + 0.33) * L.res
    inside = (X > lo) & (X < hi) & (Y > lo) & (Y < hi)

    def drivable(x, y):
        if not (lo < x < hi and lo < y < hi):
            return False
        a = np.linspace(0, 2 * np.pi, 9)[:-1]
        px, py = x + 0.45 * np.cos(a), y + 0.45 * np.sin(a)
        if np.any(L.cls(px, py) == 7) or L.cls(x, y) == 7 or np.any(L.river_depth(px, py) > 0):
            return False
        gz = L.ground(px, py)
        dz = gz[:4] - gz[4:]                       # opposite pairs, 0.9 m apart
        if np.degrees(np.arctan(np.abs(dz).max() / 0.9)) > 12:
            return False
        if len(T) and np.min(np.hypot(T[:, 0] - x, T[:, 1] - y)) < 1.3:
            return False
        return True

    locs = []
    for c, k in PER_CLASS.items():
        sel = np.argwhere((cc == c) & inside)
        got, tries = 0, 0
        while got < k and tries < 20000:
            tries += 1
            i, j = sel[rng.integers(len(sel))]
            tx, ty = L.x0 + (j + 0.5) * L.res, L.y0 - (i + 0.5) * L.res
            # require a little of the class around the target (not a single stray triangle)
            ax, ay = tx + rng.uniform(-0.6, 0.6, 12), ty + rng.uniform(-0.6, 0.6, 12)
            if np.mean(L.cls(ax, ay) == c) < 0.6:
                continue
            b = rng.uniform(-np.pi, np.pi)
            r = rng.uniform(1.2, 3.0) if c != 7 else rng.uniform(1.5, 4.0)
            x, y = tx - r * np.cos(b), ty - r * np.sin(b)
            if not drivable(x, y):
                continue
            # no two robot poses closer than 4 m within a class (diversity)
            if any(l['target_class'] == c and np.hypot(l['x'] - x, l['y'] - y) < 4 for l in locs):
                continue
            yaw = b + rng.uniform(-0.25, 0.25)
            locs.append(dict(x=round(float(x), 3), y=round(float(y), 3), yaw=round(float(yaw), 4),
                             target_class=int(c), tx=float(tx), ty=float(ty), src='sampled'))
            got += 1
        print(f'{NAMES[c]:12s} {got} poses ({tries} tries)')
    wy = yaml.safe_load(open(SW / 'config/yosemite_real/worlds.yaml'))['yosemite']['spawns']
    for nm, s in wy.items():
        for q in range(4):
            locs.append(dict(x=s['x'], y=s['y'], yaw=round(q * np.pi / 2, 4), target_class=NAMES.index(s['surface']),
                             tx=s['x'], ty=s['y'], src=f'spawn_{nm}'))
    # --- location split by 40 m blocks ---
    for l in locs:
        l['block'] = f"{int(np.floor(l['x'] / BLOCK))}_{int(np.floor(l['y'] / BLOCK))}"
    blocks = sorted({l['block'] for l in locs})
    test = set()
    order = sorted(PER_CLASS, key=lambda c: sum(1 for l in locs if l['target_class'] == c))
    for c in order:
        mine = [l for l in locs if l['target_class'] == c]
        cb = sorted({l['block'] for l in mine})
        rng.shuffle(cb)
        for b in cb:
            if sum(l['block'] in test for l in mine) >= 0.22 * len(mine):
                break
            # a block that would put > 45 % of another class into test is skipped
            test.add(b)
            if any(sum(l['block'] in test for l in locs if l['target_class'] == c2) >
                   0.45 * sum(1 for l in locs if l['target_class'] == c2) for c2 in PER_CLASS):
                test.discard(b)
    for k, l in enumerate(locs):
        l['split'] = 'test' if l['block'] in test else 'train'
        l['id'] = k
    rng.shuffle(locs)
    for c in PER_CLASS:
        m = [l for l in locs if l['target_class'] == c]
        print(f'{NAMES[c]:12s} train {sum(l["split"] == "train" for l in m):3d}  test {sum(l["split"] == "test" for l in m):3d}')
    print(f'{len(locs)} poses, {len(blocks)} blocks, {len(test)} test blocks')
    json.dump(dict(names=NAMES, block=BLOCK, test_blocks=sorted(test), locations=locs), open(HERE / 'locations.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
