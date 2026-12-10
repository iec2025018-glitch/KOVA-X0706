#!/usr/bin/env python3
"""Generate the yosemite_effects add-on: dust / mud / water / soil-moisture rasters, puddle
meshes, particle sprites and the TerrainZones parameter block.

    addon_effects.py            # writes models/yosemite_real/yosemite_effects/
    then: fetch_yosemite_terrain.py --stage world

Everything is derived from data/yosemite_real (3DEP lidar DTM, NAIP, classes, HAND) and the
ERA5 / ERA5-Land August-2022 afternoon weather in world_build.json. The physical models and
every constant are documented in models/yosemite_real/yosemite_effects/README.md.
"""
import json
import math
import pathlib
import sys

import cv2
import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fetch_yosemite_terrain as F  # noqa: E402  (no side effects)

OUT = F.MODELS / 'yosemite_effects'
ZONES = OUT / 'zones'
TEX = OUT / 'materials' / 'textures'
MESH = OUT / 'meshes'

# ----------------------------------------------------------------------------------------
# Soil texture per class. Hydraulic constants: Rawls, Brakensiek & Saxton (1982) class means;
# bulk density: typical values for the texture (organic duff / marsh soils are light).
#   pwp, fc, sat: volumetric water content at -1500 kPa, -33 kPa, saturation (m3/m3)
#   rho_b: dry bulk density (g/cm3)       h_c: capillary-fringe height above the water table (m)
#   clay: clay content (%)   -> Fecan et al. (1999) residual (adsorbed) moisture w'
#   erod: fraction of the surface that can give up fines to a wheel (0 = none). Bare trails
#         (AP-42 unpaved-road silt) = 1; grass sod protects most of the meadow; duff is litter;
#         asphalt only carries a thin silt loading.
# ----------------------------------------------------------------------------------------
SOIL = {
    #                 pwp   fc    sat   rho_b  h_c   clay  erod
    'dry_meadow':   (0.10, 0.21, 0.45, 1.30, 0.80, 8.0, 0.35),   # sandy loam under grass
    'wet_marsh':    (0.15, 0.36, 0.60, 0.90, 1.50, 15.0, 0.0),   # organic silt loam
    'granite':      None,
    'sand_bank':    (0.05, 0.10, 0.40, 1.60, 0.25, 2.0, 0.50),   # medium sand, little silt
    'forest_duff':  (0.12, 0.30, 0.55, 0.90, 1.00, 8.0, 0.12),   # loam under needle litter
    'dirt_trail':   (0.12, 0.25, 0.40, 1.55, 0.80, 10.0, 1.00),  # compacted loam, loose fines
    'asphalt':      None,
    'riverbed':     None,
}
ERODE_ASPHALT = 0.05
# ERA5-Land (HTESSEL "medium" soil, Balsamo et al. 2009): wilting point / field capacity
HTESSEL_PWP, HTESSEL_FC = 0.151, 0.347
# Fecan: moisture above w' at which the threshold friction velocity has doubled
#   u*t(w)/u*t(dry) = sqrt(1 + 1.21 (w - w')^0.68) = 2  ->  w - w' = (3/1.21)^(1/0.68) = 3.80 %
FECAN_DW2 = (3 / 1.21) ** (1 / 0.68)
PUDDLE_MAX_DEPTH = 0.15   # August draw-down: water stands only in the lowest 15 cm of a hollow
WT_SIGMA = 5.0            # fen water table follows the marsh surface smoothed over ~5 m (m)
WT_DEPTH = 0.09           # ... and lies 9 cm below it in August
HAND_WET = 0.30           # marsh within 30 cm of the river's water surface is flooded to that level
UPS = 4                   # water / mud meshes are built on a 0.25 m grid
HALO_IN, HALO_OUT = 2, 4  # wet mud: pool bottom + 0-0.5 m shore (opaque), 0.5-1.0 m (translucent); 0.25 m cells
HALO_LIFT = 0.012         # wet mud floats 12 mm (inner) / 8 mm (outer ring) over the rendered terrain
WATER_LIFT = 0.025        # water sheet at least 2.5 cm over the terrain where the raster has water
UV_TILE = 1.5             # texture repeat (m); the water normal map repeats every UV_TILE / 2
POLYHAVEN_MUD = 'https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/brown_mud_03/brown_mud_03_{}_1k.jpg'
Z0_GRASS = 0.03           # aerodynamic roughness of the cut / grazed meadow (m)
USTAR_T_DRY = 0.25        # threshold friction velocity of loose dry loamy fines (m/s), Marticorena 1997

# Bekker / Janosi-Hanamoto soil values, Wong "Theory of Ground Vehicles" (4th ed.) Table 2.3.
# Units as in the table: n [-], kc [kN/m^(n+1)], kphi [kN/m^(n+2)], c [kPa], phi [deg], K [m];
# w = gravimetric moisture (%) the row was measured at.
# Moisture: where a cell is WETTER than the row, kc, kphi, c fall exponentially and phi drops
# linearly with the excess moisture dw (%):  kc*exp(-dkc dw), kphi*exp(-dkphi dw), c*exp(-dc dw),
# phi - dphi*dw. The rates are fitted to Wong's pairs of the same soil at two moistures:
#   sandy loam (Michigan) 11 -> 23 %: dkc 0.127, dkphi 0.028, dc 0.161, dphi 0
#   clayey soil (Thailand) 38 -> 55 %: dc 0.041, dphi 0.18 (kphi rises, so dk = 0)
#   lean clay 22 -> 32 %: dkc 0.114, dkphi 0.013, dc 0.161, dphi 0.9
# Drier than the row: the row is used as is (no extrapolation).
# K: Table 2.3 K values (10-25 mm) come from shear plates / large tyres. This rig's contact patch
# is only L = sqrt(D z) = 1.5-6 cm long, and single-wheel testbed fits for small rover wheels give
# K of roughly 5-15 mm, so K = 10 mm (5 mm on the firm trail, 6 mm for the clay as given).
# visc: share of the class's c_visc mud drag kept on top of Bekker. Rc now carries the soil
# resistance of dry soils (0); only the marsh mud and the riverbed water keep their viscous drag (1).
LOAM = (0.127, 0.028, 0.161, 0.0)
CLAY = (0.0, 0.0, 0.041, 0.18)
LEAN = (0.114, 0.013, 0.161, 0.9)
NONE = (0.0, 0.0, 0.0, 0.0)
BEKKER = [
    # class          w     n     kc      kphi     c      phi   K      visc moisture  source
    ('dry_meadow',  15.0, 0.70,  5.27,  1515.04,  1.72, 29.0, 0.010, 0.0, LOAM, 'sandy loam, 15 %'),
    ('wet_marsh',   38.0, 0.50, 12.70,  1555.0,   4.10, 13.0, 0.006, 1.0, CLAY, 'clayey soil / swamp'),
    ('sand_bank',    0.0, 1.10,  0.99,  1528.43,  1.04, 28.0, 0.010, 0.0, NONE, 'dry sand (LLL)'),
    ('forest_duff', 23.0, 0.40, 11.42,   808.96,  0.69, 20.0, 0.010, 0.0, LOAM, 'sandy loam (Michigan), 23 %'),
    ('dirt_trail',  22.0, 0.20, 16.43,  1724.69, 68.95, 20.0, 0.005, 0.0, LEAN, 'lean clay 22 % (firm, compacted)'),
    ('riverbed',    25.0, 0.60,  5.0,   2500.0,   0.80, 30.0, 0.010, 1.0, NONE, 'wet sand'),
]


def svp_kpa(t_c):
    return 0.6108 * math.exp(17.27 * t_c / (t_c + 237.3))


def fill_depressions(dem, outlet):
    """Priority-flood equivalent by iterated grey erosion (fast enough at 1200x1200)."""
    f = np.full_like(dem, dem.max() + 1.0)
    f[0, :], f[-1, :], f[:, 0], f[:, -1] = dem[0, :], dem[-1, :], dem[:, 0], dem[:, -1]
    f[outlet] = dem[outlet]
    k = np.ones((3, 3), np.uint8)
    for it in range(20000):
        g = np.maximum(dem, cv2.erode(f, k))
        if it % 50 == 0 and np.array_equal(g, f):
            break
        f = g
    return f


def mask_mesh(mask, up):
    """Triangulate a binary mask with smooth outlines: contours (approxPolyDP, densified to 0.5 m)
    plus a 1 m interior grid, Delaunay, then keep triangles that lie inside the mask.
    Returns vertices as (row, col) in mask pixels and faces."""
    import matplotlib.tri as mtri
    cs, _ = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    pts = []
    for c in cs:
        if len(c) < 3:
            continue
        a = cv2.approxPolyDP(c, 0.7, True)[:, 0, :].astype(np.float64)
        b = np.roll(a, -1, axis=0)
        for p0, p1 in zip(a, b):
            k = max(1, int(np.ceil(np.hypot(*(p1 - p0)) / 2.0)))
            t = np.arange(k)[:, None] / k
            pts.append(p0 + t * (p1 - p0))
    inner = cv2.erode(mask, np.ones((7, 7), np.uint8))
    gi, gj = np.mgrid[2:mask.shape[0]:up, 2:mask.shape[1]:up]
    sel = inner[gi, gj] > 0
    pts.append(np.stack([gj[sel], gi[sel]], 1).astype(np.float64))
    P = np.unique(np.round(np.concatenate(pts), 2), axis=0)          # (x=col, y=row)
    tri = mtri.Triangulation(P[:, 0], P[:, 1]).triangles
    T = P[tri]
    test = cv2.dilate(mask, np.ones((3, 3), np.uint8))
    def inside(q, m):
        return m[np.clip(np.round(q[..., 1]).astype(int), 0, m.shape[0] - 1),
                 np.clip(np.round(q[..., 0]).astype(int), 0, m.shape[1] - 1)] > 0
    keep = inside(T.mean(1), mask)
    for a_, b_ in ((0, 1), (1, 2), (2, 0)):
        keep &= inside((T[:, a_] + T[:, b_]) / 2, test)
        keep &= np.hypot(*(T[:, a_] - T[:, b_]).T) < 16
    f = tri[keep]
    # consistent upward winding in world coordinates (x = col, y = -row)
    e1 = P[f[:, 1]] - P[f[:, 0]]
    e2 = P[f[:, 2]] - P[f[:, 0]]
    flip = (e1[:, 0] * -e2[:, 1] - -e1[:, 1] * e2[:, 0]) < 0
    f[flip] = f[flip][:, ::-1]
    used = np.unique(f)
    remap = -np.ones(len(P), np.int64)
    remap[used] = np.arange(len(used))
    return np.stack([P[used, 1], P[used, 0]], 1), remap[f]


def terrain_surface_up(gz_, up):
    """Height of the rendered terrain (the 1 m lattice split along the (i+1,j)-(i,j+1) diagonal,
    exactly as the yosemite_terrain tiles are triangulated) at the centres of a 1/up m grid."""
    H, W = gz_.shape
    r = (np.arange(H * up) + 0.5) / up - 0.5
    c = (np.arange(W * up) + 0.5) / up - 0.5
    i0 = np.clip(np.floor(r).astype(int), 0, H - 2)
    j0 = np.clip(np.floor(c).astype(int), 0, W - 2)
    fr = np.clip(r - i0, 0, 1)[:, None]
    fc = np.clip(c - j0, 0, 1)[None, :]
    z00 = gz_[i0][:, j0]
    z10 = gz_[i0 + 1][:, j0]
    z01 = gz_[i0][:, j0 + 1]
    z11 = gz_[i0 + 1][:, j0 + 1]
    t1 = z00 + fr * (z10 - z00) + fc * (z01 - z00)
    t2 = z11 + (1 - fr) * (z01 - z11) + (1 - fc) * (z10 - z11)
    return np.where(fr + fc <= 1, t1, t2).astype(np.float32)


def ripple_normal(n, seed):
    """Tileable wind-ripple normal map (OpenGL convention): integer-wavenumber swell + FFT noise."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:n, 0:n] / n
    h = np.zeros((n, n))
    for _ in range(14):
        kx, ky = rng.integers(-9, 10, 2)
        if kx == 0 and ky == 0:
            continue
        h += rng.uniform(0.3, 1.0) / np.hypot(kx, ky) * np.sin(2 * np.pi * (kx * xx + ky * yy) + rng.uniform(0, 6.3))
    fk = np.fft.fftfreq(n)[:, None] ** 2 + np.fft.fftfreq(n)[None, :] ** 2
    noise = np.real(np.fft.ifft2(np.fft.fft2(rng.normal(size=(n, n))) * np.exp(-fk * (n / 24) ** 2)))
    h = h / np.abs(h).max() + 0.6 * noise / np.abs(noise).max()
    gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * 5.0
    gy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * 5.0
    nv = np.dstack([-gx, gy, np.ones_like(h)])
    nv /= np.linalg.norm(nv, axis=2, keepdims=True)
    return Image.fromarray(((nv * 0.5 + 0.5) * 255).astype(np.uint8), 'RGB')


def wet_mud_textures():
    """Poly Haven 'Brown Mud 03' (Rob Tuytel, CC0), darkened to saturated mud; cached in data/."""
    import urllib.request
    out = {}
    for kind in ('diff', 'nor_gl'):
        cache = F.RAW / f'polyhaven_brown_mud_03_{kind}_1k.jpg'
        if not cache.exists():
            urllib.request.urlretrieve(POLYHAVEN_MUD.format(kind), cache)
        out[kind] = Image.open(cache).convert('RGB').resize((512, 512), Image.LANCZOS)
    a = np.asarray(out['diff']).astype(np.float32) / 255
    a = np.clip((a ** 1.15) * np.array([0.80, 0.74, 0.64]), 0, 1)            # wet soil: darker, warmer
    Image.fromarray((a * 255).astype(np.uint8)).save(TEX / 'yos_wetmud_albedo.jpg', quality=92)
    out['nor_gl'].save(TEX / 'yos_wetmud_normal.png')


def sprite(size, seed, edge, noise_amp):
    """White RGBA sprite: soft radial falloff broken up by value noise (cloud-like)."""
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    r = np.hypot(xx - size / 2 + 0.5, yy - size / 2 + 0.5) / (size / 2)
    n = F.value_noise((size, size), size // 6, seed, octaves=3)
    n = (n - n.min()) / (np.ptp(n) + 1e-6)
    a = np.clip(1 - r, 0, 1) ** edge * (1 - noise_amp + noise_amp * n)
    a = np.clip(a / a.max(), 0, 1)
    rgba = np.dstack([np.full_like(a, 255), np.full_like(a, 255), np.full_like(a, 255), a * 255])
    return Image.fromarray(rgba.astype(np.uint8), 'RGBA')


def colour_ramp(c0, c1, a_peak, t_peak, decay, n=256):
    t = np.linspace(0, 1, n)
    a = np.where(t < t_peak, t / t_peak, ((1 - t) / (1 - t_peak)) ** decay) * a_peak
    rgb = np.outer(1 - t, c0) + np.outer(t, c1)
    img = np.dstack([rgb[None, :, 0], rgb[None, :, 1], rgb[None, :, 2], a[None, :]])
    img = np.repeat(img, 4, axis=0)
    return Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8), 'RGBA')


def main():
    wb = json.loads((F.RAW / 'world_build.json').read_text())
    zm, wx, z0 = wb['zone_meta'], wb['weather'], wb['z0']
    H, W = zm['height'], zm['width']
    cls = np.load(F.RAW / 'classes.npy')
    dem = np.load(F.RAW / 'dem_core.npy').astype(np.float32)
    hand = np.load(F.RAW / 'hand.npy').astype(np.float32)
    river = np.load(F.RAW / 'water.npy')
    gz_ = np.fromfile(F.MODELS / 'yosemite_terrain' / 'zones' / 'ground_z.f32', '<f4').reshape(H, W)
    names = {m[0]: m[1] for m in F.MATERIALS}
    for d in (ZONES, TEX, MESH):
        d.mkdir(parents=True, exist_ok=True)

    # ---------------- moisture -----------------------------------------------------------
    theta_e = wx['soil_moisture_0_7cm']
    swi = float(np.clip((theta_e - HTESSEL_PWP) / (HTESSEL_FC - HTESSEL_PWP), 0, 1))
    vpd = svp_kpa(wx['temperature_c']) * (1 - wx['relative_humidity'] / 100)
    s_atm = float(np.clip(1 - vpd / 1.5, 0, 1))          # skin stays moist only at low VPD
    hpos = np.clip(hand, 0, None)
    theta = np.zeros((H, W), np.float32)                  # bulk 0-7 cm (m3/m3)
    wgrav = np.zeros((H, W), np.float32)                  # gravimetric %
    dust = np.zeros((H, W), np.float32)                   # 0..1 dust potential
    splash = np.zeros((H, W), np.float32)                 # 0..1 mud / water spray potential
    rows = []
    for cid, nm in names.items():
        m = cls == cid
        p = SOIL.get(nm)
        if nm == 'riverbed':
            theta[m], wgrav[m], splash[m] = 0.40, 25.0, 1.0
            continue
        if p is None:
            if nm == 'asphalt':
                dust[m] = ERODE_ASPHALT
            continue
        pwp, fc, sat, rho, hc, clay, erod = p
        th_c = pwp + swi * (fc - pwp)                       # same wetness index, this texture
        cap = np.exp(-hpos[m] / hc)                          # capillary supply from the water table
        th = th_c + (sat - th_c) * cap
        theta[m] = th
        wgrav[m] = 100 * th / rho
        w_ad = 0.0014 * clay ** 2 + 0.17 * clay              # Fecan w' (%), air-dry adsorbed water
        th_ad = w_ad * rho / 100
        th_t = (w_ad + FECAN_DW2) * rho / 100
        th_skin = th_ad + (th - th_ad) * np.maximum(cap, s_atm)
        dry = np.clip((th_t - th_skin) / (th_t - th_ad), 0, 1)
        dust[m] = erod * dry
        splash[m] = np.clip((th / sat - 0.65) / 0.30, 0, 1)
        rows.append((nm, round(th_c, 3), round(float(np.median(th)), 3), round(float(np.median(wgrav[m])), 1),
                     round(float(np.median(dry)), 2), round(float(np.median(dust[m])), 2),
                     round(float(np.median(splash[m])), 2)))

    # ---------------- standing water in wet_marsh (three sources, one waterline field) ------
    marsh_all = cls == F.MAT['wet_marsh']
    lvl = np.full((H, W), -np.inf, np.float32)          # waterline in lidar metres (NAVD88)
    # (1) closed lidar depressions: filled to their spill level, at most PUDDLE_MAX_DEPTH deep
    fill = fill_depressions(dem, river | (cls == F.MAT['riverbed']))
    dep = fill - dem
    n, lab, st, _ = cv2.connectedComponentsWithStats((marsh_all & (dep > 0.02)).astype(np.uint8), connectivity=8)
    for i in range(1, n):
        if st[i, 4] < 3:
            continue
        x0, y0, w_, h_ = st[i, :4]
        sl = (slice(y0, y0 + h_), slice(x0, x0 + w_))
        sel = lab[sl] == i
        lv = min(float(fill[sl][sel].max()), float(dem[sl][sel].min()) + PUDDLE_MAX_DEPTH)
        lvl[sl][sel] = np.maximum(lvl[sl][sel], lv)
    # (2) fen water table: a wet meadow's water table follows its smoothed surface; in August it
    #     sits WT_DEPTH below it, so micro-hollows deeper than that hold open water
    mf = marsh_all.astype(np.float32)
    ds = cv2.GaussianBlur(dem * mf, (0, 0), WT_SIGMA) / np.maximum(cv2.GaussianBlur(mf, (0, 0), WT_SIGMA), 1e-3)
    lvl = np.where(marsh_all, np.maximum(lvl, ds - WT_DEPTH), lvl)
    # (3) river-connected water table: marsh within HAND_WET of the river's water surface
    lvl = np.where(marsh_all & (hand < HAND_WET), np.maximum(lvl, dem - hand + HAND_WET), lvl)
    water = np.where(marsh_all, np.clip(lvl - dem, 0, PUDDLE_MAX_DEPTH), 0).astype(np.float32)
    wet = water > 0.005
    splash[wet] = 1.0
    dust[wet] = 0.0

    # ---------------- smooth water and wet-mud meshes at 0.25 m ------------------------------
    # waterline in world z (ground_z + depth), carried a few cells past the shore so bilinear
    # samples at the outline stay on the water surface
    wl = np.where(water > 0, gz_ + water, np.nan).astype(np.float32)
    for _ in range(4):
        nb = cv2.dilate(np.nan_to_num(wl, nan=-1e9), np.ones((3, 3), np.uint8))
        wl = np.where(np.isnan(wl) & (nb > -1e8), nb, wl)
    wl = np.where(np.isnan(wl), gz_, wl)
    up = UPS
    dep_up = cv2.GaussianBlur(cv2.resize(water, (W * up, H * up), interpolation=cv2.INTER_LINEAR), (0, 0), 1.0)
    wl_up = cv2.resize(wl, (W * up, H * up), interpolation=cv2.INTER_LINEAR)
    gz_up = terrain_surface_up(gz_, up)
    pool = (dep_up > 0.005).astype(np.uint8)
    nlab, plab, pst, _ = cv2.connectedComponentsWithStats(pool, connectivity=8)
    pool = np.isin(plab, np.nonzero(pst[:, 4] >= up * up)[0][1:]).astype(np.uint8)    # >= 1 m2
    # the physics raster is the area-mean of the drawn water, so drag/buoyancy match what is seen
    water = cv2.resize(dep_up * pool, (W, H), interpolation=cv2.INTER_AREA).astype(np.float32)
    wet = water > 0.005
    splash[wet] = 1.0
    dust[wet] = 0.0
    # ---------------- rasters --------------------------------------------------------------
    np.clip(wgrav * 4, 0, 255).astype(np.uint8).tofile(ZONES / 'moisture.u8')      # % x 4
    np.clip(dust * 255, 0, 255).astype(np.uint8).tofile(ZONES / 'dust.u8')
    np.clip(splash * 255, 0, 255).astype(np.uint8).tofile(ZONES / 'splash.u8')
    np.clip(np.round(water * 1000), 0, 255).astype(np.uint8).tofile(ZONES / 'water_mm.u8')     # mm
    Image.fromarray(np.dstack([np.clip(dust * 255, 0, 255), np.clip(splash * 255, 0, 255),
                               np.clip(water * 1700, 0, 255)]).astype(np.uint8)).save(ZONES / 'effects_preview.png')

    d1 = cv2.dilate(pool, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * HALO_IN * up + 1,) * 2))
    d2 = cv2.dilate(pool, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * HALO_OUT * up + 1,) * 2))
    def fill_holes(m, max_px):          # islands < max_px inside a mask become part of it
        n_, lab_, st_, _ = cv2.connectedComponentsWithStats((m == 0).astype(np.uint8), connectivity=4)
        small = np.nonzero(st_[:, 4] < max_px)[0]
        return np.where(np.isin(lab_, small[small > 0]), 1, m).astype(np.uint8)
    d1 = fill_holes(d1, 6 * up * up)     # mud islands < 6 m2 are mud, not a hole
    d2 = fill_holes(d2, 6 * up * up)
    ring1 = d1 > 0                       # dark saturated mud: the pool bottom and 0.5 m of shore
    ring2 = (d2 > 0) & (cv2.erode(d1, np.ones((3, 3), np.uint8)) == 0)   # overlaps under mud_in: no gap
    to_world = lambda iu, ju: (zm['origin_x'] + (ju + 0.5) / up - 0.5, zm['origin_y'] - ((iu + 0.5) / up - 0.5))
    stats = {}
    mesh_names = {}
    # the pool bottom mud must stay under the water surface; the water sheet itself is lifted
    # WATER_LIFT so the simplified terrain mesh does not poke through shallow sheets
    # everything is draped on the rendered terrain surface (gz_up): mud 12 / 8 mm above it, water
    # at the waterline but never less than WATER_LIFT above the terrain, so islands of the 1 m
    # terrain lattice cannot poke through water that the physics raster says is there
    z_water = np.maximum(wl_up, gz_up + WATER_LIFT)
    for key, mask, zf, dz in (('water', pool > 0, z_water, 0.0), ('mud_in', ring1, gz_up, HALO_LIFT),
                              ('mud_out', ring2, gz_up, HALO_LIFT * 0.66)):
        v, f = mask_mesh(mask.astype(np.uint8), up)
        iu, ju = v[:, 0], v[:, 1]
        x, y = to_world(iu, ju)
        zi = np.clip(np.round(iu).astype(int), 0, H * up - 1)
        zj = np.clip(np.round(ju).astype(int), 0, W * up - 1)
        z = zf[zi, zj] + dz
        V = np.stack([x, y, z], 1).astype(np.float64)
        UV = np.stack([x, y], 1) / (UV_TILE / 2 if key == 'water' else UV_TILE)
        stats[key] = (int(mask.sum()) / up ** 2, len(f))
        cen = V[f].mean(1)
        tiles = {}
        for k, c in enumerate(cen):
            tiles.setdefault(F.tile_of(c[0], c[1], wb['nT']), []).append(k)
        mesh_names[key] = []
        for (ti, tj), ks in sorted(tiles.items()):
            ff = f[ks]
            used = np.unique(ff)
            remap = -np.ones(len(V), np.int64)
            remap[used] = np.arange(len(used))
            nm = f'{key}_{ti}_{tj}'
            F.write_obj(MESH / f'{nm}.obj', V[used], remap[ff], vt=UV[used], vn=np.tile([[0, 0, 1]], (len(used), 1)))
            mesh_names[key].append(nm)
    for old in MESH.glob('puddles_*.obj'):
        old.unlink()
    ripple_normal(512, 7).save(TEX / 'yos_water_normal.png')
    wet_mud_textures()
    npud = nlab - 1

    # ---------------- sprites and colour ramps ---------------------------------------------
    naip = np.load(F.RAW / 'naip_core.npy')[::2, ::2, :3].astype(np.float32) / 255
    soil_rgb = np.median(naip[cls == F.MAT['dirt_trail']], axis=0)
    # lofted fines are paler than the bed, but particles are unlit (they do not darken in shadow and
    # overlapping sprites add up), so the ramp stays at the bed colour x 0.92 with a lower alpha.
    soil_rgb = np.clip(soil_rgb * 0.92, 0, 1)
    sprite(128, 11, 1.6, 0.55).save(TEX / 'yos_dust_sprite.png')
    sprite(64, 23, 0.7, 0.25).save(TEX / 'yos_mud_sprite.png')
    colour_ramp(soil_rgb, np.clip(soil_rgb * 1.10, 0, 1), 0.38, 0.08, 1.6).save(TEX / 'yos_dust_colors.png')
    colour_ramp(soil_rgb, np.clip(soil_rgb * 1.10, 0, 1), 0.16, 0.20, 1.2).save(TEX / 'yos_ambient_colors.png')
    mud = np.array([0.19, 0.15, 0.10])                         # unlit, so wet-soil brown, not lit grey
    colour_ramp(mud, np.array([0.25, 0.21, 0.15]), 0.95, 0.05, 0.6).save(TEX / 'yos_mud_colors.png')

    # ---------------- wind-erosion threshold for ambient dust (meadow) -----------------------
    mm = cls == F.MAT['dry_meadow']
    w_ad = 0.0014 * 8 ** 2 + 0.17 * 8
    fw = 1.0                                              # skin at w' -> Fecan factor 1
    ustar_t = USTAR_T_DRY * fw
    u10_t = ustar_t / 0.4 * math.log(10 / Z0_GRASS)

    # ---------------- TerrainZones parameter block -----------------------------------------
    T = []
    T.append('    <!-- ===== yosemite_effects (scripts/yosemite_real/addon_effects.py): terramechanics,')
    T.append('         moisture, dust, mud/water, puddles, vegetation drag, wind-blown dust ===== -->')
    T.append('    <wheel_width>0.05</wheel_width>')
    T.append('    <steer_link_suffix>_steer</steer_link_suffix>')
    T.append('    <chassis_link>base_link</chassis_link>')
    T.append('    <wheels_topic>/terrain/wheels</wheels_topic>')
    T.append('    <effects_topic>/terrain/effects</effects_topic>')
    T.append(f'    <!-- Bekker pressure-sinkage + Janosi-Hanamoto shear (Wong, Theory of Ground Vehicles, Table 2.3).')
    T.append('         Units as in the table: kc kN/m^(n+1), kphi kN/m^(n+2), c kPa, phi deg, K m;')
    T.append('         w = gravimetric moisture (%) of the row; wetter cells weaken the soil by dkc/dkphi/dc (1/%) and dphi (deg/%). -->')
    for nm, w, n_, kc, kphi, c, phi, K, visc, (dkc, dkp, dc, dph), src in BEKKER:
        T.append(f'    <soil class="{F.MAT[nm]}" w="{w}" n="{n_}" kc="{kc}" kphi="{kphi}" c="{c}" phi="{phi}" K="{K}" visc="{visc}"'
                 f' dkc="{dkc}" dkphi="{dkp}" dc="{dc}" dphi="{dph}"/>  <!-- {nm}: {src} -->')
    T.append('    <!-- per-cell rasters on the class grid (u8): gravimetric moisture % x4, dust potential,')
    T.append('         splash potential, standing water depth (mm) -->')
    T.append('    <moisture_map>model://yosemite_effects/zones/moisture.u8</moisture_map>')
    T.append('    <dust_map>model://yosemite_effects/zones/dust.u8</dust_map>')
    T.append('    <splash_map>model://yosemite_effects/zones/splash.u8</splash_map>')
    T.append('    <water_map>model://yosemite_effects/zones/water_mm.u8</water_map>')
    T.append(f'    <water_class>{F.MAT["riverbed"]}</water_class>')
    T.append('    <!-- vegetation push-through drag (optional map from the yosemite_vegetation add-on) -->')
    T.append('    <veg_map>model://yosemite_vegetation/veg_density.u8</veg_map>')
    T.append('    <veg f_bend="6.0" c_visc="10.0" chassis_share="0.4"/>')
    T.append('    <!-- particles; sprite/colour paths are resolved on GZ_SIM_RESOURCE_PATH -->')
    T.append('    <dust sprite="model://yosemite_effects/materials/textures/yos_dust_sprite.png"'
             ' colors="model://yosemite_effects/materials/textures/yos_dust_colors.png"'
             ' per_m="70" lifetime="2.6" size="0.10" scale_rate="0.30" kick="0.35" lift="0.22"'
             ' lidar_scatter="0.35"/>')
    T.append('    <splash sprite="model://yosemite_effects/materials/textures/yos_mud_sprite.png"'
             ' colors="model://yosemite_effects/materials/textures/yos_mud_colors.png"'
             ' per_m="90" lifetime="0.45" size="0.025" scale_rate="0.02" kick="0.9" lift="0.7"/>')
    T.append('    <ambient_dust sprite="model://yosemite_effects/materials/textures/yos_dust_sprite.png"'
             ' colors="model://yosemite_effects/materials/textures/yos_ambient_colors.png"'
             f' u10_threshold="{u10_t:.2f}" z0="{Z0_GRASS}" rate_max="30" box="14" upwind="7"'
             ' lifetime="6" size="0.5" scale_rate="0.35" lidar_scatter="0.03" gust_window="3"/>')
    (OUT / 'terrainzones_params.xml').write_text('\n'.join(T) + '\n')

    # ---------------- world fragment: puddle surfaces + emitter command system -------------
    Lf = ['  <!-- yosemite_effects: standing water in wet_marsh (lidar depressions, fen water table,',
          '       river-level marsh; 0.25 m smooth outlines at the waterline) and wet-mud shores. Visual only:',
          '       drag / buoyancy come from TerrainZones via zones/water_mm.u8. -->',
          '  <model name="yosemite_puddles"><static>true</static><link name="water">']
    # Ogre2 has no environment reflections: shallow open water is mostly the reflected sky,
    # so the base colour is a dimmed sky blue-grey over murky brown, not near-black.
    wmat = ('<transparency>0.30</transparency><material><ambient>0.13 0.17 0.19 1</ambient>'
            '<diffuse>0.14 0.18 0.20 1</diffuse><specular>1 1 1 1</specular>'
            '<pbr><metal><normal_map>model://yosemite_effects/materials/textures/yos_water_normal.png</normal_map>'
            '<roughness>0.05</roughness><metalness>0.0</metalness></metal></pbr></material>')
    def mmat(tr, rough):
        return (f'<transparency>{tr}</transparency><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
                '<specular>0.3 0.3 0.3 1</specular><pbr><metal>'
                '<albedo_map>model://yosemite_effects/materials/textures/yos_wetmud_albedo.jpg</albedo_map>'
                '<normal_map>model://yosemite_effects/materials/textures/yos_wetmud_normal.png</normal_map>'
                f'<roughness>{rough}</roughness><metalness>0</metalness></metal></pbr></material>')
    for key, mat in (('water', wmat), ('mud_in', mmat(0.0, 0.25)), ('mud_out', mmat(0.45, 0.35))):
        for nm in mesh_names[key]:
            Lf.append(f'    <visual name="{nm}"><cast_shadows>false</cast_shadows>'
                      f'<geometry><mesh><uri>model://yosemite_effects/meshes/{nm}.obj</uri></mesh></geometry>{mat}</visual>')
    Lf.append('  </link></model>')
    Lf.append('  <!-- dust / mud / wind-blown dust emitters are created at run time by TerrainZones; this system')
    Lf.append('       only serves /world/yosemite_real/particle_emitters and per-emitter command topics. -->')
    Lf.append('  <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>')
    (OUT / 'world_fragment.sdf').write_text('\n'.join(Lf) + '\n')
    (OUT / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model><name>yosemite_effects</name><version>1.0</version>'
        '<sdf version="1.11">model.sdf</sdf><description>Dust, mud, standing water, soil moisture and '
        'terramechanics data for the Yosemite world (generated by addon_effects.py).</description></model>\n')
    (OUT / 'ATTRIBUTION.md').write_text(
        '# yosemite_effects: sources\n\n'
        '* Wet-mud halo texture: Poly Haven "Brown Mud 03" by Rob Tuytel, CC0 1.0\n'
        '  (https://polyhaven.com/a/brown_mud_03), 1k diffuse + OpenGL normal, darkened by\n'
        '  addon_effects.py -> yos_wetmud_albedo.jpg / yos_wetmud_normal.png. Original download\n'
        '  cached in data/yosemite_real/polyhaven_brown_mud_03_*.\n'
        '* Water ripple normal map, particle sprites and colour ramps: generated procedurally by\n'
        '  `scripts/yosemite_real/addon_effects.py` (CC0; no CC0 water normal exists on Poly Haven\n'
        '  or ambientCG). Dust colour = median NAIP 2022 colour of the dirt-trail class (USDA NAIP,\n'
        '  public domain).\n'
        '* Puddles: depressions of the USGS 3DEP 1 m lidar DTM (public domain).\n'
        '* Weather: ERA5 / ERA5-Land (Copernicus C3S, via open-meteo), August 2022 afternoons.\n'
        '* Soil constants: J.Y. Wong, *Theory of Ground Vehicles*, Table 2.3; Rawls, Brakensiek &\n'
        '  Saxton (1982); Fecan, Marticorena & Bergametti (1999); Marticorena & Bergametti (1995);\n'
        '  Balsamo et al. (2009, HTESSEL). Numbers only; no text or figures copied.\n')

    # ---------------- report ------------------------------------------------------------------
    print(f'ERA5-Land theta 0-7 cm {theta_e} -> soil wetness index {swi:.2f}; VPD {vpd:.2f} kPa '
          f'(skin moisture factor {s_atm:.2f})')
    print('class          theta_c  theta_med  w%_med  skin_dry  dust  splash')
    for r in rows:
        print(f'{r[0]:<14} {r[1]:7.3f} {r[2]:9.3f} {r[3]:7.1f} {r[4]:9.2f} {r[5]:5.2f} {r[6]:7.2f}')
    ma = cls == F.MAT['wet_marsh']
    print(f'water: {npud} pools, {int(wet.sum())} m2 (>5 mm) = {wet[ma].mean() * 100:.1f} % of {int(ma.sum())} m2 marsh, '
          f'mean depth {water[wet].mean():.3f} m; with 1 m wet-mud shore {((cv2.dilate(wet.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0) & ma).mean() / ma.mean() * 100:.1f} %')
    for key, (area, ntri) in stats.items():
        print(f'  mesh {key}: {area:.0f} m2, {ntri} triangles, {len(mesh_names[key])} visuals')
    for X, Y in ((0.5, -0.5), (-123, -46), (91, -146), (-12, -3), (-72, -114)):
        j, i = int(round(X - zm['origin_x'])), int(round(zm['origin_y'] - Y))
        win = (slice(i - 6, i + 7), slice(j - 6, j + 7))
        print(f'  ({X}, {Y}): water cells within 6 m {int(wet[win].sum())}, max depth {water[win].max():.3f} m')
    print(f'ambient dust: u*t {ustar_t:.2f} m/s -> U10 threshold {u10_t:.2f} m/s (z0 {Z0_GRASS} m); '
          f'dust colour {np.round(soil_rgb, 3)}')
    # Bekker table for a 16.5 kg rig on 4 wheels (b = 0.05 m, D = 0.15 m)
    Wn, b, D = 16.45 * 9.80665 / 4, 0.05, 0.15
    print(f'Bekker at W = {Wn:.1f} N per wheel, median cell moisture: class w%row w%cell z(mm) Rc(N) Hmax(N)')
    for nm, w, n_, kc, kphi, c, phi, K, visc, (dkc, dkp, dc, dph), _ in BEKKER:
        wc = float(np.median(wgrav[cls == F.MAT[nm]]))
        dw = max(0.0, wc - w)
        kc, kphi, c, phi = kc * math.exp(-dkc * dw), kphi * math.exp(-dkp * dw), c * math.exp(-dc * dw), max(3.0, phi - dph * dw)
        k = kc * 1e3 / b + kphi * 1e3
        z = (3 * Wn / (b * math.sqrt(D) * (3 - n_) * k)) ** (2 / (2 * n_ + 1))
        Rc = b * k * z ** (n_ + 1) / (n_ + 1)
        L = math.sqrt(D * z)
        Hm = b * L * c * 1e3 + Wn * math.tan(math.radians(phi))
        print(f'  {nm:<12} {w:5.1f} {wc:6.1f} {z * 1000:6.1f} {Rc:6.1f} {Hm:6.1f}')


if __name__ == '__main__':
    main()
