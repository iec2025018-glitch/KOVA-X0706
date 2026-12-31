"""Known geometry of the sensor test room. make_world() writes the SDF, cast() is an independent ray caster."""
import numpy as np, re, pathlib

def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])

# name: (centre xyz, size xyz, rpy, rgb). Walls are asymmetric on purpose: a mirrored or rotated reading cannot pass.
T = np.radians(10)
BOXES = {
    'wall_front': ((3.05, -0.75, 1.25), (0.1, 5.7, 2.5), (0, 0, 0), (1, 0, 0)),     # face x=+3.0 red
    'wall_back':  ((-2.55, -0.75, 1.25), (0.1, 5.7, 2.5), (0, 0, 0), (0, 1, 0)),    # face x=-2.5 green
    'wall_left':  ((0.25, 2.05, 1.25), (5.7, 0.1, 2.5), (0, 0, 0), (0, 0, 1)),      # face y=+2.0 blue
    'wall_right': ((0.25, -3.55, 1.25), (5.7, 0.1, 2.5), (0, 0, 0), (1, 1, 0)),     # face y=-3.5 yellow
    'box_magenta': ((1.2, 0.35, 0.2), (0.3, 0.3, 0.4), (0, 0, 0), (1, 0, 1)),
    'box_cyan':    ((-1.0, -0.6, 0.15), (0.3, 0.3, 0.3), (0, 0, 0), (0, 1, 1)),
    'platform':    ((-1.2, 0.9, 0.125), (0.9, 1.0, 0.25), (0, 0, 0), (0.6, 0.6, 0.6)),
    'ramp':        ((1.6, -2.3, 0.11), (1.4, 1.2, 0.04), (0, -T, 0), (0.6, 0.6, 0.6)),  # 10 deg, +x uphill
}

def make_world(src, dst):
    s = pathlib.Path(src).read_text()
    out = ''
    for n, (c, sz, rpy, col) in BOXES.items():
        col4 = ' '.join(str(v) for v in col) + ' 1'
        geo = f'<geometry><box><size>{sz[0]} {sz[1]} {sz[2]}</size></box></geometry>'
        out += (f'<model name="{n}"><static>true</static><pose>{c[0]} {c[1]} {c[2]} {rpy[0]} {rpy[1]} {rpy[2]}</pose>'
                f'<link name="link"><collision name="c">{geo}</collision><visual name="v">{geo}'
                f'<material><ambient>{col4}</ambient><diffuse>{col4}</diffuse></material></visual></link></model>\n')
    pathlib.Path(dst).write_text(s.replace('</world>', out + '</world>'))

def cast(o, d):
    """o (3,), d (N,3) unit, world frame -> distance (N,), object name index (N,) ('' = nothing)."""
    d = np.asarray(d, float); n = len(d)
    best = np.full(n, np.inf); who = np.full(n, '', dtype=object)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = -o[2] / d[:, 2]
    m = (d[:, 2] < 0) & (t > 0); best[m] = t[m]; who[m] = 'ground'
    for name, (c, sz, rpy, _) in BOXES.items():
        R = rot(*rpy); ol = R.T @ (o - np.array(c)); dl = d @ R
        dl = np.where(np.abs(dl) < 1e-12, 1e-12, dl); h = np.array(sz) / 2
        a = (-h - ol) / dl; b = (h - ol) / dl
        tn = np.minimum(a, b).max(1); tf = np.maximum(a, b).min(1)
        m = (tf >= tn) & (tn > 0) & (tn < best); best[m] = tn[m]; who[m] = name
    return best, who
