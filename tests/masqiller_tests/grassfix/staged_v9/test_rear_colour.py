#!/usr/bin/env python3
"""v9 rear-camera colour (vegetation_layer.rear_colour_flags + observe(rear=True)): synthetic L2 scene behind a reversing
robot, rendered into a pinhole 'rear camera' image by painter's algorithm from the same points.
  test_green_tuft_becomes_vegetation      lidar-only tuft (no forward colour): rear green -> vegetation, support at ground
  test_grey_rock_stays_solid              a grey rock seen by the rear camera stays solid (support at its top)
  test_rock_in_grass_stays_solid          a grey rock inside a green tuft ring stays solid (veto / occlusion)
  test_occluded_hits_get_no_colour        hits hidden behind nearer hits in the image get -1
  test_rock_under_blades_stays_solid      a grey rock under green blades keeps its top as support
  test_grey_porous_object_vetoed          an open grey structure (porous to the L2) is vetoed by the rear colour
  test_rear_off_is_v8                     with no rear data the v9 layer equals staged v8 bit for bit
Run: python3 test_rear_colour.py [dir with vegetation_layer.py]"""
import math, os, sys
import numpy as np
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__)))
import vegetation_layer as VL  # noqa: E402

RES, N = 0.05, 100
OX = OY = -2.5
L2 = np.array([0.0, 0.0, 0.62])                       # sensor (lidar) position, base = world here
CAM_T = np.array([-0.212, 0.0, 0.30])                 # rear camera: x -0.212, z 0.30, looking -x, 20 deg down
W, H, HFOV = 320, 240, 1.9548
GROUND, GREEN, GREY = (125, 95, 62), (62, 140, 48), (128, 126, 124)


def cam_R():
    """optical frame axes (x right, y down, z forward) in the base frame for a camera looking -x, pitched 20 deg down."""
    pt = math.radians(20.0)
    fwd = np.array([-math.cos(pt), 0.0, -math.sin(pt)])
    right = np.array([0.0, 1.0, 0.0])                  # looking -x: image right = +y
    down = np.cross(fwd, right)
    return np.stack([right, down, fwd], 1)            # columns = optical axes in base


def K():
    f = (W / 2) / math.tan(HFOV / 2)
    return [f, 0, W / 2, 0, f, H / 2, 0, 0, 1]


def to_cam(pw):
    return (pw - CAM_T) @ cam_R()


def render(pw, cols):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (150, 175, 210)                           # sky
    pc = to_cam(pw); k = K()
    ok = pc[:, 2] > 0.05
    u = np.round(k[0] * pc[ok, 0] / pc[ok, 2] + k[2]).astype(int); v = np.round(k[4] * pc[ok, 1] / pc[ok, 2] + k[5]).astype(int)
    z, c = pc[ok, 2], cols[ok]
    for i in np.argsort(-z):                           # far first, near overwrites (painter)
        img[max(v[i] - 2, 0):v[i] + 3, max(u[i] - 2, 0):u[i] + 3] = c[i]
    return img


def tuft_pts(rng, cx, cy, R, top, n):
    """dense bunchgrass tuft: blades fill the column, the crown is ragged (blade tips over 0.12 m), the core is opaque."""
    a = rng.uniform(0, 2 * np.pi, n); r = R * np.sqrt(rng.uniform(0, 1, n))
    crown = top * np.sqrt(np.clip(1 - (r / R) ** 2, 0.05, 1)) - rng.uniform(0, 0.12, n)
    z = np.where(rng.uniform(0, 1, n) < 0.8, crown, rng.uniform(0.02, 1, n) * crown)   # 20 % blade hits down the column
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a), np.maximum(z, 0.02)], 1)


def visible(pw, solids):
    """drop hits the L2 cannot see: the segment sensor -> hit passes through a solid (cylinder / box) before it."""
    keep = np.ones(len(pw), bool)
    for t in np.linspace(0.05, 0.97, 40):
        q = L2 + t * (pw - L2)
        for kind, cx, cy, a_, b_, top in solids:
            if kind == 'cyl':
                inside = (np.hypot(q[:, 0] - cx, q[:, 1] - cy) < a_ * 0.9) & (q[:, 2] < top * 0.7)
            else:
                inside = (np.abs(q[:, 0] - cx) < a_) & (np.abs(q[:, 1] - cy) < b_) & (q[:, 2] < top - 0.01)
            own = np.hypot(pw[:, 0] - q[:, 0], pw[:, 1] - q[:, 1]) < 0.03
            keep &= ~(inside & ~own)
    return keep


def scene(rng, rock=False, tuft=True, ring=False, cover=False):
    P, C, S = [], [], []
    xs, ys = np.meshgrid(np.arange(-2.4, -0.35, 0.025), np.arange(-1.0, 1.0, 0.025))
    g = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], 1)
    P.append(g); C.append(np.tile(GROUND, (len(g), 1)))
    if tuft:                                           # tuft A: 0.25 m radius, 0.27 m tall, at (-1.2, +0.35)
        t = tuft_pts(rng, -1.2, 0.35, 0.25, 0.27, 6000)
        P.append(t); C.append(np.tile(GREEN, (len(t), 1))); S.append(('cyl', -1.2, 0.35, 0.25, 0, 0.27))
    if ring:                                           # tufts around the rock
        for k in range(6):
            a = k * np.pi / 3
            t = tuft_pts(rng, -1.6 + 0.33 * np.cos(a), -0.45 + 0.33 * np.sin(a), 0.14, 0.24, 2500)
            P.append(t); C.append(np.tile(GREEN, (len(t), 1)))
            S.append(('cyl', -1.6 + 0.33 * np.cos(a), -0.45 + 0.33 * np.sin(a), 0.14, 0, 0.24))
    if rock or ring:                                   # grey rock 0.3 x 0.3 x 0.15 at (-1.6, -0.45)
        n = 2500; rr = np.stack([rng.uniform(-1.75, -1.45, n), rng.uniform(-0.6, -0.3, n), np.full(n, 0.15) + rng.normal(0, 0.003, n)], 1)
        sides = np.stack([np.full(600, -1.45), rng.uniform(-0.6, -0.3, 600), rng.uniform(0, 0.15, 600)], 1)
        P += [rr, sides]; C += [np.tile(GREY, (n, 1)), np.tile(GREY, (600, 1))]
        S.append(('box', -1.6, -0.45, 0.15, 0.15, 0.15))
    if cover:                                          # sparse green blades over the rock top (0.15 .. 0.30 m)
        n = 1500
        t = np.stack([rng.uniform(-1.78, -1.42, n), rng.uniform(-0.63, -0.27, n), rng.uniform(0.16, 0.30, n)], 1)
        P.append(t); C.append(np.tile(GREEN, (n, 1)))
    pw, cols = np.concatenate(P), np.concatenate(C).astype(np.uint8)
    # ground under the solids / tufts is not there
    gi = np.zeros(len(pw), bool); gi[:len(g)] = True
    under = np.zeros(len(pw), bool)
    for kind, cx, cy, a_, b_, top in S:
        if kind == 'cyl':
            under |= gi & (np.hypot(pw[:, 0] - cx, pw[:, 1] - cy) < a_)
        else:
            under |= gi & (np.abs(pw[:, 0] - cx) < a_) & (np.abs(pw[:, 1] - cy) < b_)
    pw, cols = pw[~under], cols[~under]
    k = visible(pw, S)
    return pw[k], cols[k]


def run(pw_all, cols_all, rear=True, frames=20, seed=1, fwd=False):
    """rear: colour from the rear image into the rear counts. fwd: the same colour as if the FORWARD camera had seen
    it (forward counts, plus a ragged texture verdict per hit): the reference the rear path must match."""
    rng = np.random.default_rng(seed)
    v = VL.VegetationLayer(N, RES, {})
    v.sync(OX, OY)
    h = np.full((N, N), np.nan)
    img = render(pw_all, cols_all)
    for f in range(frames):
        m = rng.uniform(0, 1, len(pw_all)) < 0.5
        pw = pw_all[m] + rng.normal(0, 0.005, (m.sum(), 3))
        ix = ((pw[:, 0] - OX) / RES).astype(int); iy = ((pw[:, 1] - OY) / RES).astype(int)
        hf = h.reshape(-1); fl = iy * N + ix
        zmax = np.full(N * N, -np.inf); np.maximum.at(zmax, fl, pw[:, 2])
        k = np.isfinite(zmax) & (zmax > -np.inf)
        hf[k] = np.fmax(hf[k], zmax[k])
        d = np.linalg.norm(pw - L2, axis=1)
        col = v.rear_colour_flags(img, K(), to_cam(pw)) if (rear or fwd) else None
        tex = np.full(len(d), 1.0) if fwd else None
        kw = dict(rear=True) if (rear and not fwd) else {}       # v8's observe() has no rear argument
        v.observe(h, L2, pw, d, np.full(len(d), 0.02 ** 2), np.full(len(d), 0.02), 0.2 * f, col, tex, cloud=True, **kw)
    s, ex = v.support(h)
    return v, h, s, ex


def cells(cx, cy, r):
    iy, ix = np.mgrid[0:N, 0:N]
    x, y = OX + (ix + 0.5) * RES, OY + (iy + 0.5) * RES
    return np.hypot(x - cx, y - cy) < r


def box(cx, cy, hx, hy):
    iy, ix = np.mgrid[0:N, 0:N]
    x, y = OX + (ix + 0.5) * RES, OY + (iy + 0.5) * RES
    return (np.abs(x - cx) < hx) & (np.abs(y - cy) < hy)


def test_green_tuft_becomes_vegetation():
    """a dense tuft the L2 alone reads as solid (no ray through its core, the live Y2b reverse-leg failure) becomes
    vegetation with the rear colour, exactly as if the forward camera had confirmed it (same cells, same support)."""
    pw, c = scene(np.random.default_rng(0))
    m0 = None
    out = {}
    for mode in ('off', 'rear', 'fwd'):
        v, h, s, ex = run(pw, c, rear=(mode == 'rear'), fwd=(mode == 'fwd'))
        m = cells(-1.2, 0.35, 0.2) & np.isfinite(h)
        out[mode] = (v.porous[m].mean(), np.nanmean(s[m]), v.porous.copy(), s.copy(), v.stats.get('rear_cc'))
    po, so = out['off'][:2]; pr, sr = out['rear'][:2]; pf, sf = out['fwd'][:2]
    assert po <= 0.1 and pr >= 0.8 and sr < so - 0.05, (po, pr, so, sr)
    assert np.array_equal(out['rear'][2], out['fwd'][2]), 'rear and forward confirmation differ'
    assert np.allclose(np.nan_to_num(out['rear'][3], nan=-9), np.nan_to_num(out['fwd'][3], nan=-9))
    print(f'PASS test_green_tuft_becomes_vegetation (tuft core porous: L2 only {po:.2f} -> rear colour {pr:.2f}; '
          f'mean support {so:.3f} -> {sr:.3f} m; identical to forward-camera confirmation; rear_cc {out["rear"][4]})')


def test_grey_rock_stays_solid():
    pw, c = scene(np.random.default_rng(0), rock=True, tuft=False)
    v, h, s, ex = run(pw, c, rear=True)
    m = box(-1.6, -0.45, 0.15, 0.15) & np.isfinite(h)
    frac = np.mean(s[m] > 0.10)
    assert frac >= 0.9, frac
    print(f'PASS test_grey_rock_stays_solid (rock cells at their top: {frac:.2f})')


def test_rock_in_grass_stays_solid():
    pw, c = scene(np.random.default_rng(0), ring=True, tuft=False)
    v, h, s, ex = run(pw, c, rear=True)
    m = box(-1.6, -0.45, 0.12, 0.12) & np.isfinite(h)
    frac = np.mean(s[m] > 0.10)
    assert frac >= 0.9, frac
    print(f'PASS test_rock_in_grass_stays_solid (rock cells at their top: {frac:.2f}; vetoes {v.stats.get("colour_veto")})')


def test_rock_under_blades_stays_solid():
    """a grey rock hidden under green blades: the rear camera sees mostly green above it, the rock top is the
    coherent lowest layer -> the hidden-solid test keeps the support at the rock top (not the ground)."""
    pw, c = scene(np.random.default_rng(0), rock=True, tuft=False, cover=True)
    _, h0, s0, _ = run(pw, c, rear=False)
    v, h, s, ex = run(pw, c, rear=True)
    m = box(-1.6, -0.45, 0.12, 0.12) & np.isfinite(h)
    frac = np.mean(s[m] > 0.10)
    assert frac >= 0.9, (frac, v.stats)
    # the rear colour must not lower the support on the rock anywhere (one corner cell drops with geometry alone too:
    # the hidden-solid patch rule, pre-existing v8 behaviour)
    assert np.all(s[m] >= s0[m] - 1e-9), 'rear colour lowered support on a rock cell' 
    print(f'PASS test_rock_under_blades_stays_solid (rock cells kept at >= 0.10 m: {frac:.2f}; porous {v.porous[m].mean():.2f},'
          f' kept_solid {v.stats.get("kept_solid")}, rear_cc {v.stats.get("rear_cc")})')


def test_grey_porous_object_vetoed():
    """an open grey structure the L2 alone reads as porous (rays pass through it): the rear camera sees it is not
    vegetation-coloured -> the colour veto makes it solid again (same veto as the forward camera's)."""
    rng = np.random.default_rng(0)
    xs, ys = np.meshgrid(np.arange(-2.4, -0.35, 0.025), np.arange(-1.0, 1.0, 0.025))
    g = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], 1)
    n = 2500; a = rng.uniform(0, 2 * np.pi, n); r = 0.25 * np.sqrt(rng.uniform(0, 1, n))
    t = np.stack([-1.2 + r * np.cos(a), 0.35 + r * np.sin(a), rng.uniform(0.03, 0.27, n)], 1)
    pw = np.concatenate([g, t]); c = np.concatenate([np.tile(GROUND, (len(g), 1)), np.tile(GREY, (n, 1))]).astype(np.uint8)
    v0, h0, s0, _ = run(pw, c, rear=False)
    v1, h1, s1, _ = run(pw, c, rear=True)
    vf, hf, sf, _ = run(pw, c, rear=False, fwd=True)
    m = cells(-1.2, 0.35, 0.2) & np.isfinite(h1)
    p0, p1, pf = v0.porous[m].mean(), v1.porous[m].mean(), vf.porous[m].mean()
    assert p0 >= 0.5 and p1 <= 0.25 and v1.stats['colour_veto'] > 0, (p0, p1, v1.stats)
    assert p1 <= pf + 1e-9, (p1, pf)            # no weaker than the forward camera's veto on the same hits
    print(f'PASS test_grey_porous_object_vetoed (porous: L2 only {p0:.2f} -> rear colour {p1:.2f} (forward camera '
          f'{pf:.2f}); vetoes {v1.stats["colour_veto"]}; the rest is the far half, hidden from the camera behind the near half: no colour there, same as forward)')


def test_occluded_hits_get_no_colour():
    v = VL.VegetationLayer(N, RES, {})
    img = np.zeros((H, W, 3), np.uint8); img[:] = GREEN
    near = np.array([[0.0, 0.0, 1.0]]); far = np.array([[0.0, 0.0, 1.5]])     # same pixel, 0.5 m apart
    f = v.rear_colour_flags(img, K(), np.concatenate([near, far]))
    assert f[0] == 1 and f[1] == -1, f
    print('PASS test_occluded_hits_get_no_colour')


def test_rear_off_is_v8():
    """no rear data (col=None, rear=False) -> the v9 layer equals the staged v8 layer bit for bit."""
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    spec = importlib.util.spec_from_file_location('vl8', os.path.join(here, '..', 'staged_v8', 'vegetation_layer.py'))
    vl8 = importlib.util.module_from_spec(spec); spec.loader.exec_module(vl8)
    pw, c = scene(np.random.default_rng(0), rock=True)
    global VL
    keep = VL
    _, h9, s9, _ = run(pw, c, rear=False)
    try:
        VL = vl8
        _, h8, s8, _ = run(pw, c, rear=False)
    finally:
        VL = keep
    same = np.array_equal(np.nan_to_num(s9, nan=-9), np.nan_to_num(s8, nan=-9))
    assert same, np.nanmax(np.abs(s9 - s8))
    print('PASS test_rear_off_is_v8 (no rear data: v9 support identical to staged v8)')


if __name__ == '__main__':
    for t in (test_occluded_hits_get_no_colour, test_green_tuft_becomes_vegetation, test_grey_rock_stays_solid,
              test_rock_in_grass_stays_solid, test_rock_under_blades_stays_solid, test_grey_porous_object_vetoed,
              test_rear_off_is_v8):
        t()
    print('ALL OK')
