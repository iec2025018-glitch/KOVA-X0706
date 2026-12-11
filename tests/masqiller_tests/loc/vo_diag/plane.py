import json, glob, math, cv2, numpy as np
fd = '/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev2_frames'
ci = json.load(open(f'{fd}/camera_info.json')); K = np.array(ci['depth']['k']).reshape(3, 3)
res = []
for f in sorted(glob.glob(f'{fd}/d_*.png'))[::9]:
    d = cv2.imread(f, cv2.IMREAD_UNCHANGED).astype(float) * 1e-3
    v, u = np.mgrid[240:480:4, 0:640:4]; z = d[240:480:4, 0:640:4]   # lower half = ground
    ok = (z > 0.3) & (z < 2.0)
    P = np.column_stack([(u[ok] - K[0, 2]) / K[0, 0] * z[ok], (v[ok] - K[1, 2]) / K[1, 1] * z[ok], z[ok]])
    for _ in range(2):   # least-squares plane, then reject outliers (pillars, crates)
        c = P.mean(0); n = np.linalg.svd(P - c)[2][2]; r = np.abs((P - c) @ n)
        P = P[r < 0.02]
    n = n if n[1] < 0 else -n          # normal pointing up (optical y is down)
    h = abs(c @ n)
    pitch = math.degrees(math.acos(-n[1]))     # angle between optical axis plane and ground: 90 - angle(z, n)
    res.append((h, math.degrees(math.asin(-n[2])) * -1, len(P)))
R = np.array(res)
print('camera height above ground plane: mean %.3f m (sd %.3f); optical-axis depression %.2f deg (sd %.2f), frames %d' %
      (R[:, 0].mean(), R[:, 0].std(), -R[:, 1].mean(), R[:, 1].std(), len(R)))
print('URDF: camera_optical_frame z = 0.12 + 0.3863 = 0.506 m above base_footprint, pitch 30.0 deg')
