"""Find rock-collision test sites on yosemite_core: rasterise the rocks_* collision tiles (rock top height on a 0.2 m
grid), subtract the terrain collision ground, label rocks, and pick (a) a meadow boulder > 0.3 m with flat clear
approach, (b) a rock in the riverbed, (c) a granite outcrop (large rock on granite). Writes yospen/rock_sites.json."""
import glob, json, math, os
import cv2, numpy as np
M = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/yosemite_real')
Z = M + '/yosemite_terrain/zones'
H = W = 1200; X0, Y0 = -599.5, 599.5
cls = np.fromfile(Z + '/classes.u8', np.uint8).reshape(H, W)
gz = np.fromfile(Z + '/ground_z.f32', '<f4').reshape(H, W)
depth = np.fromfile(Z + '/river_depth_cm.u8', np.uint8).reshape(H, W)
S = 0.2; N = int(1200 / S)
top = np.full((N, N), -1e9, np.float32); src = np.zeros((N, N), np.uint8)
def rd(p):
    V, F = [], []
    for l in open(p):
        if l[:2] == 'v ': V.append(l.split()[1:4])
        elif l[:2] == 'f ': F.append([int(t.split('/')[0]) for t in l.split()[1:4]])
    return np.array(V, float), np.array(F) - 1
for p in sorted(glob.glob(M + '/yosemite_core/meshes/rocks_*.obj')):
    V, F = rd(p); T = V[F]
    P = np.concatenate([V, T.mean(1), (T[:, 0] + T[:, 1]) / 2, (T[:, 1] + T[:, 2]) / 2, (T[:, 0] + T[:, 2]) / 2])
    c = np.clip(((P[:, 0] - X0 + 0.5) / S).astype(int), 0, N - 1); r = np.clip(((Y0 + 0.5 - P[:, 1]) / S).astype(int), 0, N - 1)
    np.maximum.at(top, (r, c), P[:, 2].astype(np.float32))
    src[r, c] = np.where(top[r, c] == P[:, 2].astype(np.float32), 1 if 'granite' in p else 2, src[r, c])
gi = np.clip((np.arange(N) * S / 1.0).astype(int), 0, H - 1)
ground = gz[np.ix_(gi, gi)]
hgt = top - ground
mask = (hgt > 0.05).astype(np.uint8)
mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
n, lab, st, cen = cv2.connectedComponentsWithStats(mask, 8)
gy, gx = np.gradient(gz.astype(float)); slope = np.degrees(np.arctan(np.hypot(gx, gy)))
# trunk positions (cylinders) from the core world
import re
sdf = open(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/worlds/yosemite_real/yosemite_core.sdf')).read()
tr = np.array([[float(a), float(b)] for a, b in re.findall(r'<collision name="trunk_\d+"><pose>([-\d.]+) ([-\d.]+)', sdf)])
def cell(x, y): return int((Y0 + 0.5 - y)), int((x - X0 + 0.5))
def approach(k, cx, cy, rad):
    """best yaw: 8 directions, spawn 2 m + 0.35 m from the rock edge; corridor clear of other rocks/trunks, flat."""
    best = None
    for a in np.radians(np.arange(0, 360, 45)):
        d = rad + 2.35; sx, sy = cx + d * math.cos(a), cy + d * math.sin(a)
        ok = True; sl = []
        for t in np.linspace(rad + 0.2, d + 0.6, 25):
            for w in (-0.35, 0, 0.35):
                px, py = cx + t * math.cos(a) - w * math.sin(a), cy + t * math.sin(a) + w * math.cos(a)
                rr, cc = int((Y0 + 0.5 - py) / S), int((px - X0 + 0.5) / S)
                if not (0 <= rr < N and 0 <= cc < N) or (lab[rr, cc] not in (0, k)): ok = False
                i, j = cell(px, py); sl.append(slope[i, j])
        if len(tr) and np.min(np.hypot(tr[:, 0] - sx, tr[:, 1] - sy)) < 3.5: ok = False
        if ok and (best is None or max(sl) < best[0]): best = (max(sl), sx, sy, a)
    return best
rows = []
for k in range(1, n):
    x0, y0, w, h, area = st[k]
    if area < 4: continue
    m = lab[y0:y0 + h, x0:x0 + w] == k
    hh = np.where(m, hgt[y0:y0 + h, x0:x0 + w], -1); tmax = float(hh.max())
    cx = X0 - 0.5 + (cen[k][0] + 0.5) * S; cy = Y0 + 0.5 - (cen[k][1] + 0.5) * S
    if abs(cx) > 560 or abs(cy) > 560: continue
    i, j = cell(cx, cy); rad = math.sqrt(area * S * S / math.pi)
    s = np.bincount(src[y0:y0 + h, x0:x0 + w][m], minlength=3)
    rows.append(dict(k=k, x=round(cx, 2), y=round(cy, 2), r=round(rad, 2), h=round(tmax, 2), cls=int(cls[i, j]),
                     depth_cm=int(depth[i, j]), mesh='granite' if s[1] >= s[2] else 'riverbed', ground=float(gz[i, j])))
print(len(rows), 'rocks')
def pick(cond, key):
    for r in sorted([r for r in rows if cond(r)], key=key):
        b = approach(r['k'], r['x'], r['y'], r['r'])
        if b and b[0] < 12:
            yaw = (b[3] + math.pi) % (2 * math.pi)            # face the rock
            i, j = cell(b[1], b[2])
            return dict(r, spawn=[round(b[1], 2), round(b[2], 2), round(float(gz[i, j]) + 0.53, 2), round(yaw, 3)], approach_slope_deg=round(b[0], 1))
sites = {
  'boulder_meadow': pick(lambda r: r['mesh'] == 'granite' and 0.35 <= r['h'] <= 1.5 and r['cls'] in (0, 5, 4) and r['r'] < 1.5, lambda r: (r['cls'] != 0, math.hypot(r['x'], r['y']))),
  'riverbed_rock': pick(lambda r: r['mesh'] == 'riverbed' and 0.25 <= r['h'] <= 1.2 and r['r'] < 1.5 and r['depth_cm'] <= 25, lambda r: math.hypot(r['x'], r['y'])),
  'granite_outcrop': pick(lambda r: r['mesh'] == 'granite' and r['h'] >= 0.8 and r['r'] >= 1.5, lambda r: math.hypot(r['x'], r['y'])),
}
for k, v in sites.items(): print(k, v)
json.dump(sites, open(os.path.expanduser('~/swerve_metrics/masqiller_tests/yospen/rock_sites.json'), 'w'), indent=1)
