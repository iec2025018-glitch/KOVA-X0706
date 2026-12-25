#!/usr/bin/env python3
"""yosemite_reconf.sdf: yosemite_demo.sdf (1:1 Yosemite road) + obstacles ADDED for the width/height view (not in the real valley).
Lane: origin (35, -29), heading 242.5 deg, 24 m of flat road. In lane coordinates (u ahead, v left):
  logs   two fallen logs, u 2.8..4.0, 620 mm apart          rocks  granite, 80-90 mm high, in the belly band, u 8.6..10.0
  bank   earth bank 15 deg, u 17.58..19.08 (twisting 0 -> 15 -> 0 deg over u 12.6..17.58 and 19.08..24.06), hinged at v = -0.36
Opt-in (YR_STEPS=1 or --steps; default off = the world above, byte-identical, in yosemite_reconf.sdf):
  kerbs  25 Dec, RL steps_cross test, AFTER the bank: full-width concrete kerbs rising 40 / 60 / 80 mm (wheel r 40 mm,
         lifts 0..80 mm), each a 1.0 m flat top (> 0.28 m wheelbase + a wheel) stepping up at u 25.6 / 27.8 / 30.0 and
         down at 26.6 / 28.8 / 31.0 (1.2 m road between). Belly 66 mm at lift 0 clears the edge while straddling (rise <
         2 x 66 mm). Written to yosemite_reconf_steps.sdf; kerb rises go to stderr (stdout unchanged for start_demo.sh).
Write (25 Dec codefix): the world is written to a temp file in the same directory and renamed over the old one
(atomic: a gz sim that opens it never sees a half-written file), and it is NOT rewritten when its inputs (this
script, yosemite_demo.sdf, dem_core.npy, the steps flag) and the existing output are unchanged: the SHA-256 of the
inputs and of the output are kept in .<world>.sha256 next to it. YR_FORCE=1 always regenerates."""
import hashlib, math, os, sys, tempfile
import numpy as np
X0, Y0, HD = 35.0, -29.0, math.radians(242.5); CX, SX = math.cos(HD), math.sin(HD)
DEM = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/data/yosemite_real/dem_core.npy')
dem = np.load(DEM).astype(float) - 1203


def w(u, v):
    return X0 + u * CX - v * SX, Y0 + u * SX + v * CX


def gz(u, v):
    x, y = w(u, v); i, j = 599.5 - y, x + 599.5; a, b = int(i), int(j); f, g = i - a, j - b
    return (1 - f) * ((1 - g) * dem[a, b] + g * dem[a, b + 1]) + f * ((1 - g) * dem[a + 1, b] + g * dem[a + 1, b + 1])


def part(n, u, v, z, geo, col, r=0.0, p=0.0, yaw=0.0, mu=0.85):
    x, y = w(u, v); pose = f'<pose>{x:.4f} {y:.4f} {z:.4f} {r:.6f} {p:.6f} {HD + yaw:.6f}</pose>'; c = ' '.join(map(str, col))
    g = f'<geometry>{geo}</geometry>'
    return (f'<collision name="{n}">{pose}{g}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n'
            f'<visual name="{n}_v">{pose}{g}<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.03 0.03 0.03 1</specular></material></visual>\n')


o = []
for s in (1, -1):                                   # cylinder axis (z) laid along the lane: pitch 90 deg
    v = s * (0.31 + 0.15)
    o.append(part(f'log_{"lr"[s < 0]}', 3.4, v, gz(3.4, v) + 0.14, '<cylinder><radius>0.15</radius><length>1.2</length></cylinder>', (0.33, 0.22, 0.13), p=math.pi / 2))
for i, (u, v, h, yaw) in enumerate(((8.7, 0.0, 0.085, .2), (9.1, 0.01, 0.09, -.3), (9.5, -0.01, 0.08, .4), (9.9, 0.0, 0.09, -.1))):
    o.append(part(f'rock_{i}', u, v, gz(u, v) - 0.02, f'<ellipsoid><radii>0.10 0.055 {h + 0.02:.3f}</radii></ellipsoid>', (0.55, 0.54, 0.52), yaw=yaw))
N, L, PHI, VP, WID, T = 83, 0.06, 15.0, -0.36, 1.45, 0.4


def board(n, a, b, deg, k):
    p = math.radians(deg); s = WID / 2 - 0.12; u = (a + b) / 2     # top plane through v = VP at road height
    v = VP + s * math.cos(p) + T / 2 * math.sin(p); z = gz(u, VP) + 0.004 + s * math.sin(p) - T / 2 * math.cos(p)
    t = 0.92 + 0.08 * math.sin(k * 2.1)
    o.append(part(n, u, v, z, f'<box><size>{b - a:.4f} {WID} {T}</size></box>', tuple(round(q * t, 3) for q in (0.47, 0.36, 0.24)), r=p))


for k in range(N):
    board(f'in_{k:02d}', 12.6 + k * L, 12.6 + (k + 1) * L, PHI * (k + 1) / (N + 1), k)          # 12 Dec: 5 m twists (was 3 m): the
    board(f'out_{k:02d}', 19.08 + k * L, 19.08 + (k + 1) * L, PHI * (N - k) / (N + 1), k)      # rise read as a >3 deg grade -> crawl
for k in range(6):
    board(f'bank_{k}', 17.58 + k * .25, 17.58 + (k + 1) * .25, PHI, k)
STEPS = os.environ.get('YR_STEPS') == '1' or '--steps' in sys.argv[1:]
KERBS = ((25.6, 26.6, 0.040), (27.8, 28.8, 0.060), (30.0, 31.0, 0.080))     # (u up, u down, rise at the up edge)
if STEPS:
    for a, b, h in KERBS:                            # flat top at road height + h at the up edge; 0.15 m sunk into the road
        top = gz(a, 0.0) + h; T = h + 0.15
        o.append(part(f'kerb_{round(h * 1000)}', (a + b) / 2, 0.0, top - T / 2, f'<box><size>{b - a:.3f} 1.6 {T:.3f}</size></box>',
                      (0.62, 0.61, 0.58), mu=0.8))
        print(f'kerb {round(h * 1000)} mm: up u {a} (rise {1000 * (top - gz(a, 0)):.0f} mm), down u {b} (drop '
              f'{1000 * (top - gz(b, 0)):.0f} mm), rise across v +-0.4: {1000 * (top - gz(a, .4)):.0f} / {1000 * (top - gz(a, -.4)):.0f} mm',
              file=sys.stderr)
D = os.path.dirname(os.path.abspath(__file__))
OUT = D + ('/yosemite_reconf_steps.sdf' if STEPS else '/yosemite_reconf.sdf')
STAMP = os.path.join(D, '.' + os.path.basename(OUT) + '.sha256')


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.hexdigest()


def atomic_write(path, data):
    fd, tmp = tempfile.mkstemp(prefix='.' + os.path.basename(path) + '.', suffix='.tmp', dir=os.path.dirname(path))
    try:
        with os.fdopen(fd, 'w') as f:
            f.write(data); f.flush(); os.fsync(f.fileno())
        if os.path.exists(path):
            os.chmod(tmp, os.stat(path).st_mode & 0o7777)
        else:
            os.chmod(tmp, 0o664)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


h_in = hashlib.sha256()
for part_ in (sha(os.path.abspath(__file__)), sha(D + '/yosemite_demo.sdf'), sha(DEM), f'steps={int(STEPS)}'):
    h_in.update(part_.encode())
h_in = h_in.hexdigest()
try:
    old_in, old_out = open(STAMP).read().split()[:2]
except (OSError, ValueError):
    old_in = old_out = None
fresh = (os.environ.get('YR_FORCE') != '1' and old_in == h_in and os.path.isfile(OUT) and sha(OUT) == old_out)
if fresh:
    print(f'{os.path.basename(OUT)} unchanged (inputs {h_in[:12]}): not rewritten', file=sys.stderr)
else:
    t = open(D + '/yosemite_demo.sdf').read(); assert t.count('</world>') == 1
    atomic_write(OUT, t.replace('</world>', '<model name="demo_obstacles"><static>true</static><link name="link">\n' + ''.join(o) + '</link></model>\n</world>'))
    atomic_write(STAMP, f'{h_in} {sha(OUT)}\n')
print('spawn z', round(gz(0, 0) + 0.2, 2), 'lane z', [round(gz(u, 0), 2) for u in range(0, 25, 3)])
