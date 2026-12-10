#!/usr/bin/env python3
"""Build the 1:1 Yosemite Valley world (Suite A: yosemite_real) from public US data.

Stages (run all, or one with --stage):
  fetch     USGS 3DEP 1 m lidar DTM + USDA NAIP 0.6 m 4-band (R,G,B,NIR) orthoimagery for the
            core box, a coarser DTM/NAIP backdrop, and ERA5-Land weather for the NAIP date.
  classify  per-metre surface classes from NAIP spectra + lidar terrain: granite, wet marsh,
            dry meadow, sand/gravel bar, wet forest duff, dirt trail, asphalt, river.
            Tree crowns and boulders at their real positions.
  build     Gazebo Sim 10 assets: textured terrain tiles, per-material collision meshes,
            merged tree/boulder meshes, the zone rasters for the TerrainZones system,
            and worlds/yosemite_real/yosemite.sdf.
  preview   PNG previews (satellite, classes, hillshade, objects) in media/yosemite_real.

Only numpy, Pillow and OpenCV are needed. Data are US public domain (USGS, USDA) and
Copernicus/ECMWF ERA5 (via Open-Meteo, CC-BY 4.0). See ATTRIBUTION in the README.

  ./fetch_yosemite_terrain.py                 # everything, cached downloads reused
  ./fetch_yosemite_terrain.py --stage build   # rebuild assets only
"""
import argparse
import json
import math
import os
import pathlib
import sys
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None

PKG = pathlib.Path(__file__).resolve().parents[2]          # swerve_sim_env/
RAW = PKG / 'data' / 'yosemite_real'                        # download cache (not installed)
MODELS = PKG / 'models' / 'yosemite_real'
WORLDS = PKG / 'worlds' / 'yosemite_real'
CONFIG = PKG / 'config' / 'yosemite_real'
MEDIA = PKG / 'media' / 'yosemite_real'

# ------------------------------------------------------------------------------------
# Site definition
# ------------------------------------------------------------------------------------
SITE = dict(
    name='Yosemite Valley: Cook\'s / Leidig Meadow, Merced River, Sentinel Rock base',
    lat=37.7430, lon=-119.5930,           # requested centre
    utm_zone=11,                          # EPSG:26911 NAD83 / UTM 11N
    core_size=(1200.0, 1200.0),           # m, E-W x N-S, 1 m lidar
    core_offset=(50.0, -150.0),           # core centre relative to requested centre (m): pulls in Sentinel talus
    core_res=1.0,                         # DTM post spacing (m)
    core_tex_res=0.5,                     # NAIP request resolution (native 0.6 m)
    back_size=(12000.0, 7000.0),          # visual backdrop: El Capitan .. Half Dome
    back_res=10.0,
    back_tex_res=1.5,
    horizon_size=(40000.0, 40000.0),      # visual-only distant Sierra (fills the view to the skyline)
    horizon_res=60.0,
    horizon_tex_res=20.0,
)
DEM_URL = 'https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage'
NAIP_URL = 'https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer'
METEO_URL = 'https://archive-api.open-meteo.com/v1/archive'
UA = {'User-Agent': 'swerve_sim_env-terrain-fetch/2.0'}


def log(*a):
    print('[yosemite]', *a, flush=True)


# ------------------------------------------------------------------------------------
# Geodesy: NAD83 / UTM (GRS80). Accurate to mm, no pyproj needed.
# ------------------------------------------------------------------------------------
_A, _F, _K0 = 6378137.0, 1 / 298.257222101, 0.9996
_E2 = _F * (2 - _F)
_EP2 = _E2 / (1 - _E2)


def ll_to_utm(lat, lon, zone=11):
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    phi, lam = math.radians(lat), math.radians(lon)
    n = _A / math.sqrt(1 - _E2 * math.sin(phi) ** 2)
    t, c = math.tan(phi) ** 2, _EP2 * math.cos(phi) ** 2
    a = math.cos(phi) * (lam - lon0)
    e2 = _E2
    m = _A * ((1 - e2 / 4 - 3 * e2 ** 2 / 64 - 5 * e2 ** 3 / 256) * phi
              - (3 * e2 / 8 + 3 * e2 ** 2 / 32 + 45 * e2 ** 3 / 1024) * math.sin(2 * phi)
              + (15 * e2 ** 2 / 256 + 45 * e2 ** 3 / 1024) * math.sin(4 * phi)
              - (35 * e2 ** 3 / 3072) * math.sin(6 * phi))
    x = _K0 * n * (a + (1 - t + c) * a ** 3 / 6 + (5 - 18 * t + t * t + 72 * c - 58 * _EP2) * a ** 5 / 120) + 500000
    y = _K0 * (m + n * math.tan(phi) * (a * a / 2 + (5 - t + 9 * c + 4 * c * c) * a ** 4 / 24
                                         + (61 - 58 * t + t * t + 600 * c - 330 * _EP2) * a ** 6 / 720))
    return x, y


def utm_to_ll(x, y, zone=11):
    """Inverse by Newton iteration on ll_to_utm (fine for the few points we need)."""
    lat, lon = 37.7, (zone - 1) * 6 - 180 + 3
    for _ in range(30):
        x0, y0 = ll_to_utm(lat, lon, zone)
        d = 1e-6
        xa, ya = ll_to_utm(lat + d, lon, zone)
        xb, yb = ll_to_utm(lat, lon + d, zone)
        j = np.array([[(xa - x0) / d, (xb - x0) / d], [(ya - y0) / d, (yb - y0) / d]])
        dl = np.linalg.solve(j, [x - x0, y - y0])
        lat, lon = lat + dl[0], lon + dl[1]
        if abs(dl[0]) + abs(dl[1]) < 1e-11:
            break
    return lat, lon


def merc_to_ll(mx, my):
    lon = math.degrees(mx / 6378137.0)
    lat = math.degrees(2 * math.atan(math.exp(my / 6378137.0)) - math.pi / 2)
    return lat, lon


def boxes():
    """UTM boxes (xmin, ymin, xmax, ymax) of core and backdrop, and the world origin."""
    cx, cy = ll_to_utm(SITE['lat'], SITE['lon'], SITE['utm_zone'])
    ox, oy = cx + SITE['core_offset'][0], cy + SITE['core_offset'][1]
    w, h = SITE['core_size']
    core = (ox - w / 2, oy - h / 2, ox + w / 2, oy + h / 2)
    bw, bh = SITE['back_size']
    back = (ox - bw / 2, oy - bh / 2, ox + bw / 2, oy + bh / 2)
    return core, back, (ox, oy)


def horizon_box(origin):
    hw, hh = SITE['horizon_size'][0] / 2, SITE['horizon_size'][1] / 2
    return (origin[0] - hw, origin[1] - hh, origin[0] + hw, origin[1] + hh)


# ------------------------------------------------------------------------------------
# Stage: fetch
# ------------------------------------------------------------------------------------
def http_get(url, path, tries=4, timeout=240):
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers=UA)
            with urllib.request.urlopen(req, timeout=timeout) as r, open(str(path) + '.part', 'wb') as f:
                f.write(r.read())
            os.replace(str(path) + '.part', path)
            return path
        except Exception as e:  # network hiccups: retry with back-off
            log(f'  retry {k + 1}/{tries}: {e}')
            time.sleep(3 * (k + 1))
    raise RuntimeError(f'download failed: {url[:120]}')


def export_image(base, box, res, path, extra):
    """ArcGIS ImageServer exportImage in UTM 11N. Pixel (0,0) is the NW corner cell."""
    w = int(round((box[2] - box[0]) / res))
    h = int(round((box[3] - box[1]) / res))
    tiles = []
    step = 2000 if 'NAIP' in base else 4000            # smaller NAIP requests avoid 504s
    full = None
    for r0 in range(0, h, step):
        for c0 in range(0, w, step):
            cw, ch = min(step, w - c0), min(step, h - r0)
            b = (box[0] + c0 * res, box[3] - (r0 + ch) * res, box[0] + (c0 + cw) * res, box[3] - r0 * res)
            q = dict(bbox=','.join(f'{v:.3f}' for v in b), bboxSR=26911, imageSR=26911,
                     size=f'{cw},{ch}', format='tiff', f='image', **extra)
            tp = pathlib.Path(str(path) + f'.{r0}_{c0}.tif')
            if not tp.exists():
                http_get(base + '?' + urllib.parse.urlencode(q), tp)
            a = np.array(Image.open(tp))
            if full is None:
                full = np.zeros((h, w) + a.shape[2:], a.dtype)
            full[r0:r0 + ch, c0:c0 + cw] = a
            tiles.append(tp)
    np.save(path, full)
    for tp in tiles:
        tp.unlink()
    return full


def fetch_naip_footprints(box):
    """Footprints + dates of the NAIP rasters used (for provenance and colour balancing)."""
    geom = json.dumps(dict(xmin=box[0], ymin=box[1], xmax=box[2], ymax=box[3],
                           spatialReference=dict(wkid=26911)))
    q = dict(geometry=geom, geometryType='esriGeometryEnvelope', inSR=26911, outSR=26911,
             spatialRel='esriSpatialRelIntersects', where='Category=1',
             outFields='Name,Year,acquisition_date,resolution_value', returnGeometry='true', f='json')
    p = RAW / 'naip_footprints.json'
    http_get(NAIP_URL + '/query?' + urllib.parse.urlencode(q), p)
    d = json.loads(p.read_text())
    out = []
    for f in d.get('features', []):
        a = f['attributes']
        out.append(dict(name=a['Name'], year=a['Year'],
                        date=time.strftime('%Y-%m-%d', time.gmtime(a['acquisition_date'] / 1000))
                        if a.get('acquisition_date') else None,
                        res=a.get('resolution_value'), rings=f['geometry']['rings']))
    p.write_text(json.dumps(out, indent=1))
    return out


def fetch_weather(date):
    """ERA5-Land hourly weather at the site for the NAIP acquisition month."""
    y, m = date[:4], date[5:7]
    start = f'{y}-{m}-01'
    end = f'{y}-{m}-{[31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31][int(m) - 1]:02d}'
    q = dict(latitude=SITE['lat'], longitude=SITE['lon'], start_date=start, end_date=end,
             hourly='temperature_2m,relative_humidity_2m,surface_pressure,wind_speed_10m,'
                    'wind_direction_10m,wind_gusts_10m,soil_moisture_0_to_7cm,precipitation',
             wind_speed_unit='ms', timezone='America/Los_Angeles', models='era5_land')
    p = RAW / 'era5_month.json'
    http_get(METEO_URL + '?' + urllib.parse.urlencode(q), p)
    land = json.loads(p.read_text())
    # ERA5-Land (9 km) has no wind/pressure/precipitation at this cell: fill from ERA5 (31 km)
    q['models'] = 'era5'
    p2 = RAW / 'era5_month_era5.json'
    http_get(METEO_URL + '?' + urllib.parse.urlencode(q), p2)
    e5 = json.loads(p2.read_text())
    src = {}
    for k, v in land['hourly'].items():
        if k != 'time' and all(x is None for x in v):
            land['hourly'][k] = e5['hourly'][k]
            src[k] = 'ERA5'
        elif k != 'time':
            src[k] = 'ERA5-Land'
    land['sources'] = src
    p.write_text(json.dumps(land))
    return land


def stage_fetch():
    RAW.mkdir(parents=True, exist_ok=True)
    core, back, origin = boxes()
    log('core box UTM', [round(v, 1) for v in core], 'backdrop', [round(v) for v in back])
    jobs = [
        ('dem_core.npy', DEM_URL, core, SITE['core_res'],
         dict(pixelType='F32', interpolation='RSP_BilinearInterpolation')),
        ('dem_back.npy', DEM_URL, back, SITE['back_res'],
         dict(pixelType='F32', interpolation='RSP_BilinearInterpolation')),
        ('naip_core.npy', NAIP_URL + '/exportImage', core, SITE['core_tex_res'],
         dict(interpolation='RSP_CubicConvolution')),
        ('naip_back.npy', NAIP_URL + '/exportImage', back, SITE['back_tex_res'],
         dict(interpolation='RSP_BilinearInterpolation')),
        ('dem_horizon.npy', DEM_URL, horizon_box(origin), SITE['horizon_res'],
         dict(pixelType='F32', interpolation='RSP_BilinearInterpolation')),
        ('naip_horizon.npy', NAIP_URL + '/exportImage', horizon_box(origin), SITE['horizon_tex_res'],
         dict(interpolation='RSP_BilinearInterpolation')),
    ]
    for name, url, box, res, extra in jobs:
        p = RAW / name
        if p.exists():
            log('cached', name)
            continue
        log('downloading', name)
        a = export_image(url, box, res, p, extra)
        log('  ->', a.shape, a.dtype)
    fps = fetch_naip_footprints(back)
    core_fp = [f for f in fps if f['res'] and f['res'] < 1.5]
    dates = sorted({f['date'] for f in core_fp if f['date']})
    log('NAIP rasters:', len(fps), 'dates', dates)
    lat0, lon0 = utm_to_ll(*origin)
    # NAIP date at the core centre decides the weather month (wet/dry state matches the imagery)
    date = dates[-1] if dates else '2022-08-06'
    for f in core_fp:
        if point_in_rings(origin[0], origin[1], f['rings']):
            date = f['date']
    wx = fetch_weather(date)
    meta = dict(site=SITE, core_box=core, back_box=back, origin_utm=origin,
                origin_ll=(lat0, lon0), naip_date=date, naip_dates=dates,
                sources=dict(dem=DEM_URL, naip=NAIP_URL, weather=METEO_URL + ' (ERA5-Land)'),
                fetched=time.strftime('%Y-%m-%d'))
    (RAW / 'meta.json').write_text(json.dumps(meta, indent=1))
    log('origin lat/lon', lat0, lon0, 'NAIP date', date, 'weather hours', len(wx['hourly']['time']))


def point_in_rings(x, y, rings):
    inside = False
    for ring in rings:
        n = len(ring)
        for i in range(n):
            x1, y1 = ring[i]
            x2, y2 = ring[(i + 1) % n]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1:
                inside = not inside
    return inside


# ------------------------------------------------------------------------------------
# Surface materials
# ------------------------------------------------------------------------------------
# mu/mu2/slip1/slip2 are honoured by gz-physics dartsim (effective mu = min of the two
# surfaces; the rig's tyres use mu 1.2 so the ground decides). kp/kd/soft_cfm/soft_erp are
# written as requested but Gazebo 10's DART/Bullet engines ignore them (there is no ODE
# engine in gz-physics), so softness is produced by two things that do work:
#   sink   - the collision surface sits this far below the visual surface (wheels visibly sink)
#   crr    - rolling-resistance coefficient, c_visc - viscous drag (N s/m per wheel),
#            c_vert - vertical sponge damping (N s/m): applied per wheel by the
#            TerrainZones system plugin using the class raster below.
MATERIALS = [
    # id name           mu    slip   kp       kd    cfm    erp   sink   crr    c_visc c_vert  colour (preview)
    (0, 'dry_meadow',   0.60, 0.05, 2.0e5,   200, 0.0005, 0.6, 0.004, 0.06,   2.0,  0.0, (196, 178, 110)),
    (1, 'wet_marsh',    0.20, 0.40, 8.0e3,   600, 0.0100, 0.2, 0.025, 0.25,  18.0, 60.0, (60, 140, 95)),
    (2, 'granite',      0.95, 0.00, 1.0e7,   100, 0.0,    0.8, 0.000, 0.015,  0.0,  0.0, (170, 170, 175)),
    (3, 'sand_bank',    0.45, 0.15, 6.0e4,   150, 0.0020, 0.4, 0.012, 0.15,   6.0, 15.0, (226, 205, 150)),
    (4, 'forest_duff',  0.35, 0.10, 1.0e5,   250, 0.0010, 0.5, 0.008, 0.10,   4.0,  5.0, (70, 95, 50)),
    (5, 'dirt_trail',   0.55, 0.06, 5.0e5,   180, 0.0002, 0.7, 0.002, 0.05,   1.0,  0.0, (160, 120, 80)),
    (6, 'asphalt',      0.85, 0.00, 1.0e7,   100, 0.0,    0.8, 0.000, 0.012,  0.0,  0.0, (80, 80, 85)),
    (7, 'riverbed',     0.30, 0.30, 2.0e4,   500, 0.0050, 0.3, 0.020, 0.30,  40.0, 80.0, (40, 90, 140)),
]
MAT = {m[1]: m[0] for m in MATERIALS}
MAT_KEYS = ['id', 'name', 'mu', 'slip', 'kp', 'kd', 'soft_cfm', 'soft_erp', 'sink', 'crr', 'c_visc', 'c_vert', 'colour']


def mat(i):
    return dict(zip(MAT_KEYS, MATERIALS[i]))


# ------------------------------------------------------------------------------------
# Stage: classify
# ------------------------------------------------------------------------------------
def gblur(a, sigma):
    return cv2.GaussianBlur(a.astype(np.float32), (0, 0), sigma)


def majority(cls, n_cls, r):
    """Mode filter: per class, box-count in a (2r+1)^2 window, pick the most frequent."""
    best = np.zeros(cls.shape, np.float32) - 1
    out = cls.copy()
    for c in range(n_cls):
        cnt = cv2.boxFilter((cls == c).astype(np.float32), -1, (2 * r + 1, 2 * r + 1), normalize=False)
        sel = cnt > best
        out[sel] = c
        best[sel] = cnt[sel]
    return out


def local_maxima(a, mask, win, thr):
    dil = cv2.dilate(a, np.ones((win, win), np.uint8))
    pk = (a >= dil) & mask & (a > thr)
    ys, xs = np.nonzero(pk)
    return ys, xs


def stage_classify():
    meta = json.loads((RAW / 'meta.json').read_text())
    dem = np.load(RAW / 'dem_core.npy').astype(np.float32)
    naip = np.load(RAW / 'naip_core.npy').astype(np.float32)
    H, W = dem.shape
    n1 = cv2.resize(naip, (W, H), interpolation=cv2.INTER_AREA)    # 0.5 m -> 1 m
    r, g, b, nir = (n1[..., i] for i in range(4))
    ndvi = (nir - r) / (nir + r + 1e-3)
    ndwi = (g - nir) / (g + nir + 1e-3)
    br = (r + g + b) / 3
    mx, mn = np.maximum(np.maximum(r, g), b), np.minimum(np.minimum(r, g), b)
    sat = (mx - mn) / (mx + 1e-3)
    tex = gblur(np.abs(br - gblur(br, 2)), 3)
    gy, gx = np.gradient(gblur(dem, 0.7))
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    relmin = dem - cv2.erode(dem, np.ones((61, 61), np.uint8))         # height above 60 m local minimum

    # --- cast shadow of Sentinel Rock & cliffs: very dark, large, smooth regions ---------
    shadow = gblur((br < 42).astype(np.float32), 4) > 0.6
    shadow = cv2.morphologyEx(shadow.astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8)) > 0

    # --- river: hydro-flattened 3DEP water surface + spectra; keep the long low component ---
    cand = (ndvi < 0.12) & (slope < 4) & (relmin < 1.2) & (br < 125) & ~shadow
    cand = cv2.morphologyEx(cand.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    nlab, lab, stats, _ = cv2.connectedComponentsWithStats(cand, 8)
    water = np.zeros((H, W), bool)
    for i in range(1, nlab):
        if stats[i, cv2.CC_STAT_AREA] < 1500:
            continue
        comp = lab == i
        ext = max(stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT])
        if np.median(relmin[comp]) < 0.6 and ext > 300 and np.median(ndwi[comp]) > -0.25:
            water |= comp
    water = cv2.morphologyEx(water.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    log('river pixels', int(water.sum()))

    # height above nearest water (HAND-like) and distance to water
    inv = (~water).astype(np.uint8)
    dist, lbl = cv2.distanceTransformWithLabels(inv, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    wy, wx = np.nonzero(water)
    zl = np.zeros(lbl.max() + 1, np.float32)
    zl[lbl[wy, wx]] = gblur(dem, 2)[wy, wx]
    hand = dem - zl[lbl]

    # --- classes ------------------------------------------------------------------------
    cls = np.full((H, W), MAT['forest_duff'], np.uint8)
    veg = ndvi > 0.18
    canopy = (ndvi > 0.28) & (br < 78)                                  # dark sunlit conifer crowns
    canopy_frac = gblur(canopy.astype(np.float32), 6)
    grey = (sat < 0.16) & (ndvi < 0.1)
    bare = (ndvi < 0.14) & ~shadow
    open_ground = (canopy_frac < 0.35) & ~shadow & (slope < 12)
    # meadows: open, flat, grassy or senescent (August) grass
    meadow = open_ground & ((veg & (tex < 7)) | (bare & (br > 70) & (sat > 0.14)))
    cls[meadow] = MAT['dry_meadow']
    wet = meadow & ((hand < 1.3) | (ndvi > 0.33))                      # lush in August = wet
    cls[wet] = MAT['wet_marsh']
    # trails: thin (< 5 m) bare lines; wide bare open areas stay meadow / dirt
    thin = bare & (slope < 10) & ~(cv2.morphologyEx(bare.astype(np.uint8), cv2.MORPH_OPEN,
                                                   np.ones((5, 5), np.uint8)) > 0)
    cls[thin & ~grey] = MAT['dirt_trail']
    cls[bare & (slope < 10) & ~meadow & (canopy_frac >= 0.35)] = MAT['forest_duff']
    cls[bare & (slope < 10) & ~meadow & (canopy_frac < 0.35) & ~grey] = MAT['dirt_trail']
    cls[bare & grey & (slope < 7) & (hand > 1.0) & (br > 55) & (br < 150)] = MAT['asphalt']
    sand = bare & (dist < 30) & (hand < 1.8) & (br > 110)
    cls[sand] = MAT['sand_bank']
    rock = (slope > 32) | ((bare | (ndvi < 0.2)) & (slope > 16) & (hand > 4)) | (bare & (br > 140) & grey)
    rock |= shadow & (slope > 24)
    cls[rock] = MAT['granite']
    cls[water] = MAT['riverbed']
    cls = majority(cls, len(MATERIALS), 1)
    cls[water] = MAT['riverbed']
    # asphalt must be road-like: drop small asphalt blobs (car roofs, shadows) -> dirt
    a = (cls == MAT['asphalt']).astype(np.uint8)
    nl, al, st, _ = cv2.connectedComponentsWithStats(a, 8)
    small = np.isin(al, [i for i in range(1, nl) if st[i, cv2.CC_STAT_AREA] < 120])
    cls[small] = MAT['dirt_trail']

    # --- trees from 0.5 m NAIP: crown centres = maxima of the canopy distance field --------
    R5, G5, B5, N5 = (naip[..., i] for i in range(4))
    ndvi5 = (N5 - R5) / (N5 + R5 + 1e-3)
    br5 = (R5 + G5 + B5) / 3
    sh5 = cv2.resize(shadow.astype(np.uint8), (naip.shape[1], naip.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
    nd5s, br5s = gblur(ndvi5, 1.0), gblur(br5, 1.0)
    crown = ((nd5s > 0.30) & (br5s < 78)) | (sh5 & (nd5s > 0.22))   # sunlit crowns are dark; meadow grass is bright
    crown &= ~cv2.resize(water.astype(np.uint8), (crown.shape[1], crown.shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)
    crown = cv2.morphologyEx(crown.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    dfield = cv2.distanceTransform(crown, cv2.DIST_L2, 5) * SITE['core_tex_res']   # metres
    dfield_s = gblur(dfield, 1.2)
    ys, xs = local_maxima(dfield_s, crown > 0, 7, 1.1)
    trees = []
    res5 = SITE['core_tex_res']
    for y, x in zip(ys, xs):
        rad = float(dfield[y, x]) + 0.6                      # crown radius (m)
        rad = min(rad, 7.0)
        gi, gj = int(y * res5), int(x * res5)
        if slope[min(gi, H - 1), min(gj, W - 1)] > 55:
            continue
        oak = (ndvi5[y, x] > 0.5) and (br5[y, x] > 60)       # black oak: bright, very green crowns
        h = float(np.clip(8.0 + 6.5 * rad + np.random.default_rng(int(x * 7 + y)).normal(0, 2.5), 8, 52))
        if oak:
            h = float(np.clip(6 + 3.2 * rad, 7, 22))
        trees.append(dict(col=x * res5, row=y * res5, r=round(rad, 2), h=round(h, 1),
                          kind='oak' if oak else ('cedar' if (x + y) % 3 == 0 else 'pine')))
    log('trees', len(trees), 'oaks', sum(t['kind'] == 'oak' for t in trees))

    # --- boulders from lidar: compact bumps above the 3 m-smoothed ground ---------------
    resid = dem - gblur(dem, 3.0)
    bump = (resid > 0.25).astype(np.uint8)
    nl, bl, st, cen = cv2.connectedComponentsWithStats(bump, 8)
    boulders = []
    for i in range(1, nl):
        area = st[i, cv2.CC_STAT_AREA]
        if area < 2 or area > 120:
            continue
        x0, y0, w, h = st[i, :4]
        sub = bl[y0:y0 + h, x0:x0 + w] == i
        if max(w, h) > 3.2 * max(1, min(w, h)):            # linear: road cut / bank edge
            continue
        rv = resid[y0:y0 + h, x0:x0 + w][sub]
        peak = float(rv.max())
        if peak < 0.45:
            continue
        cy, cx = cen[i][1], cen[i][0]
        ci, cj = int(round(cy)), int(round(cx))
        if cls[ci, cj] in (MAT['riverbed'], MAT['asphalt']):
            continue
        rad = math.sqrt(area / math.pi) * 0.9 + 0.3
        boulders.append(dict(col=float(cx), row=float(cy), r=round(rad, 2),
                             h=round(min(peak + 0.25, 2.2 * rad), 2), top=float(dem[ci, cj] + peak * 0.15)))
    log('boulders', len(boulders))

    np.save(RAW / 'classes.npy', cls)
    np.save(RAW / 'hand.npy', hand.astype(np.float32))
    np.save(RAW / 'water.npy', water)
    (RAW / 'objects.json').write_text(json.dumps(dict(trees=trees, boulders=boulders)))
    frac = {MATERIALS[c][1]: round(float((cls == c).mean()), 4) for c in range(len(MATERIALS))}
    log('class fractions', frac)
    meta['class_fractions'] = frac
    (RAW / 'meta.json').write_text(json.dumps(meta, indent=1))


# ------------------------------------------------------------------------------------
# Stage: build — mesh helpers
# ------------------------------------------------------------------------------------
def grid_normals(z, res):
    gy, gx = np.gradient(z, res)                   # rows run south (-Y), cols run east (+X)
    n = np.dstack([-gx, gy, np.ones_like(z)])
    return n / np.linalg.norm(n, axis=2, keepdims=True)


def write_obj(path, v, f, vt=None, vn=None, groups=None, mtllib=None):
    """v (n,3), f (m,3) 0-based. groups: list of (material, face_slice) to split by usemtl."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w') as fh:
        fh.write('# swerve_sim_env yosemite_real (generated)\n')
        if mtllib:
            fh.write(f'mtllib {mtllib}\n')
        np.savetxt(fh, v, fmt='v %.3f %.3f %.3f')
        if vt is not None:
            np.savetxt(fh, vt, fmt='vt %.5f %.5f')
        if vn is not None:
            np.savetxt(fh, vn, fmt='vn %.3f %.3f %.3f')
        f1 = f + 1
        if vt is not None and vn is not None:
            ff = np.repeat(f1, 3, axis=1)
            fmt = 'f %d/%d/%d %d/%d/%d %d/%d/%d'
        elif vn is not None:
            ff = np.repeat(f1, 2, axis=1)
            fmt = 'f %d//%d %d//%d %d//%d'
        else:
            ff, fmt = f1, 'f %d %d %d'
        if groups:
            for name, sl in groups:
                fh.write(f'usemtl {name}\n')
                np.savetxt(fh, ff[sl], fmt=fmt)
        else:
            np.savetxt(fh, ff, fmt=fmt)


def write_mtl(path, mats):
    with open(path, 'w') as fh:
        for name, (kd, tex) in mats.items():
            fh.write(f'newmtl {name}\nKa 0 0 0\nKd {kd[0]:.3f} {kd[1]:.3f} {kd[2]:.3f}\nKs 0.02 0.02 0.02\nNs 4\nd 1\nillum 2\n')
            if tex:
                fh.write(f'map_Kd {tex}\n')
            fh.write('\n')


def compact(v, f, *extra):
    used = np.unique(f)
    remap = -np.ones(len(v), np.int64)
    remap[used] = np.arange(len(used))
    return (v[used], remap[f]) + tuple(e[used] for e in extra)


def lattice_faces(ni, nj, i0=0, j0=0, stride=None):
    """Two CCW (seen from +Z) triangles per cell of an ni x nj post lattice."""
    stride = stride or nj
    ii, jj = np.meshgrid(np.arange(ni - 1), np.arange(nj - 1), indexing='ij')
    a = (ii + i0) * stride + (jj + j0)
    b, c, d = a + 1, a + stride, a + stride + 1
    # rows go south, so (a, c, b) is CCW seen from above
    return np.concatenate([np.stack([a, c, b], -1).reshape(-1, 3), np.stack([b, c, d], -1).reshape(-1, 3)])


def value_noise(shape, cell, seed, octaves=4):
    rng = np.random.default_rng(seed)
    out = np.zeros(shape, np.float32)
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        c = max(1, int(cell / 2 ** o))
        g = rng.standard_normal((shape[0] // c + 2, shape[1] // c + 2)).astype(np.float32)
        out += amp * cv2.resize(g, (shape[1] // c * c + 2 * c, shape[0] // c * c + 2 * c),
                                interpolation=cv2.INTER_CUBIC)[:shape[0], :shape[1]]
        tot += amp
        amp *= 0.55
    return out / tot


def quadtree_mesh(z, cls, tol_flat, tol_steep, slope, smax=16):
    """Adaptive triangulation of the post lattice. Leaves are square blocks whose cells share
    one class and whose posts lie within tol of the block's two triangles. Returns per-class
    face arrays indexing the full lattice."""
    H, W = z.shape
    nb_i, nb_j = (H - 1) // smax, (W - 1) // smax
    bi, bj = np.meshgrid(np.arange(nb_i) * smax, np.arange(nb_j) * smax, indexing='ij')
    pend = np.stack([bi.ravel(), bj.ravel()], 1)
    leaves = []
    s = smax
    while s >= 1 and len(pend):
        if s == 1:
            leaves.append((pend, 1))
            break
        k = np.arange(s + 1)
        I = pend[:, 0, None, None] + k[None, :, None]
        J = pend[:, 1, None, None] + k[None, None, :]
        I, J = np.broadcast_arrays(I, J)
        Z = z[I, J]
        C = cls[I[:, :-1, :-1], J[:, :-1, :-1]]
        uni = (C.min((1, 2)) == C.max((1, 2)))
        # piecewise-planar surface of the two triangles (a,c,b) and (b,c,d)
        u = k[None, :, None] / s                    # row fraction (south)
        w = k[None, None, :] / s                    # col fraction (east)
        za, zb, zc, zd = Z[:, 0, 0, None, None], Z[:, 0, -1, None, None], Z[:, -1, 0, None, None], Z[:, -1, -1, None, None]
        upper = (u + w) <= 1
        plane1 = za + (zb - za) * w + (zc - za) * u
        plane2 = zd + (zc - zd) * (1 - w) + (zb - zd) * (1 - u)
        err = np.abs(Z - np.where(upper, plane1, plane2)).max((1, 2))
        steep = slope[I[:, :-1, :-1], J[:, :-1, :-1]].max((1, 2)) > 35
        ok = uni & (err <= np.where(steep, tol_steep, tol_flat))
        leaves.append((pend[ok], s))
        h = s // 2
        rest = pend[~ok]
        pend = np.concatenate([rest + [0, 0], rest + [0, h], rest + [h, 0], rest + [h, h]])
        s = h
    # strips not covered by whole blocks (south / east remainder) at full resolution
    ci, cj = nb_i * smax, nb_j * smax
    extra = [(i, j) for i in range(H - 1) for j in range(W - 1) if i >= ci or j >= cj]
    if extra:
        leaves.append((np.array(extra), 1))
    faces = {}
    for blk, s in leaves:
        if not len(blk):
            continue
        a = blk[:, 0] * W + blk[:, 1]
        b, c, d = a + s, a + s * W, a + s * W + s
        cc = cls[blk[:, 0], blk[:, 1]]
        tri = np.concatenate([np.stack([a, c, b], 1), np.stack([b, c, d], 1)])
        tc = np.concatenate([cc, cc])
        for k in np.unique(tc):
            faces.setdefault(int(k), []).append(tri[tc == k])
    return {k: np.concatenate(v) for k, v in faces.items()}


def solar_position(lat, lon, utc_dt):
    """Azimuth (deg from north, clockwise) and elevation (deg). NOAA approximation."""
    doy = utc_dt.timetuple().tm_yday
    hr = utc_dt.hour + utc_dt.minute / 60
    g = 2 * math.pi / 365 * (doy - 1 + (hr - 12) / 24)
    eqt = 229.18 * (0.000075 + 0.001868 * math.cos(g) - 0.032077 * math.sin(g)
                    - 0.014615 * math.cos(2 * g) - 0.040849 * math.sin(2 * g))
    decl = (0.006918 - 0.399912 * math.cos(g) + 0.070257 * math.sin(g) - 0.006758 * math.cos(2 * g)
            + 0.000907 * math.sin(2 * g) - 0.002697 * math.cos(3 * g) + 0.00148 * math.sin(3 * g))
    tst = hr * 60 + eqt + 4 * lon
    ha = math.radians(tst / 4 - 180)
    phi = math.radians(lat)
    cz = math.sin(phi) * math.sin(decl) + math.cos(phi) * math.cos(decl) * math.cos(ha)
    zen = math.acos(max(-1, min(1, cz)))
    az = math.degrees(math.atan2(math.sin(ha), math.cos(ha) * math.sin(phi) - math.tan(decl) * math.cos(phi))) + 180
    return az % 360, 90 - math.degrees(zen)


def weather_summary(date):
    wx = json.loads((RAW / 'era5_month.json').read_text())['hourly']
    t = wx['time']
    aft = [i for i, s in enumerate(t) if 12 <= int(s[11:13]) <= 18]
    day = [i for i, s in enumerate(t) if s.startswith(date)]

    def mean(key, idx):
        v = [wx[key][i] for i in idx if wx[key][i] is not None]
        return float(np.mean(v)) if v else float('nan')
    d = np.radians([wx['wind_direction_10m'][i] for i in aft])
    sp = np.array([wx['wind_speed_10m'][i] for i in aft])
    u, v = np.mean(-sp * np.sin(d)), np.mean(-sp * np.cos(d))        # toward-vector, ENU
    return dict(
        period=f'{t[0][:7]} afternoons (12-18 PDT), ERA5-Land + ERA5',
        temperature_c=round(mean('temperature_2m', aft), 1),
        relative_humidity=round(mean('relative_humidity_2m', aft), 1),
        surface_pressure_hpa=round(mean('surface_pressure', aft), 1),
        wind_speed_ms=round(float(np.mean(sp)), 2),
        wind_speed_p90_ms=round(float(np.percentile(sp, 90)), 2),
        wind_gust_ms=round(mean('wind_gusts_10m', aft), 2),
        wind_from_deg=round(float(np.degrees(np.arctan2(-u, -v)) % 360), 1),
        wind_toward_enu=(round(float(u), 3), round(float(v), 3)),
        soil_moisture_0_7cm=round(mean('soil_moisture_0_to_7cm', day), 3),
        precipitation_month_mm=round(float(np.nansum([p or 0 for p in wx['precipitation']])), 1),
    )


# ------------------------------------------------------------------------------------
# Stage: build
# ------------------------------------------------------------------------------------
TILE = 300            # core visual tile (posts per side - 1)
TEX_RES = 0.2         # m/px for the baked core albedo
DETAIL = {            # per class: (albedo detail amplitude, detail cell px, normal-map bump m)
    'dry_meadow': (0.30, 2, 0.025), 'wet_marsh': (0.26, 2, 0.02), 'granite': (0.18, 2, 0.03),
    'sand_bank': (0.10, 1, 0.008), 'forest_duff': (0.32, 2, 0.025), 'dirt_trail': (0.12, 2, 0.01),
    'asphalt': (0.06, 1, 0.003), 'riverbed': (0.14, 2, 0.02)}

# Near ground: the drivable centre is drawn with per-surface meshes that tile real photo-scanned
# ground textures (models/yosemite_ground_detail, Poly Haven CC0) at ~2 mm/px instead of the
# 0.2 m satellite bake. Each surface comes in 3 brightness variants matched to NAIP, so the
# satellite mottling survives. Boundaries follow the class map, softened and noise-broken at 0.5 m.
NEAR = (400, 800)      # post-index range (rows and cols): the central 400 m x 400 m
NEAR_RES = 0.5         # m, mesh lattice of the near ground (bilinear on the lidar posts)
NEAR_SUB = 200         # m per near sub-tile (visuals = sub-tiles x surfaces x variants)
NEAR_TEX = 1024        # px per texture repeat (albedo, normal); roughness at half
FINE_MARGIN = 100      # posts: core tiles within this of the near box keep the 1 m lattice ...
CORE_COARSE = 2        # ... the others use every 2nd post (same texture; collision is separate)
BACK_STRIDE = 2        # backdrop visual uses every 2nd 10 m post (20 m); its collision ring keeps 10 m
HORIZON_STRIDE = 2     # horizon uses every 2nd 60 m post (120 m)


def build_near_ground(zbed, cls, naip, X, Y, tdir):
    """Writes near_<sub>_<class>_<var>.obj + shared textures; returns [(name, class, var)]."""
    gd = MODELS / 'yosemite_ground_detail'
    info_p = gd / 'ground_detail.json'
    if not info_p.exists():
        log('  near ground: no yosemite_ground_detail add-on, skipped')
        return []
    info = json.loads(info_p.read_text())['classes']
    res = SITE['core_res']
    a, b = NEAR
    k = int(round(res / NEAR_RES))
    n = (b - a) * k + 1                                    # fine posts per side
    t = (a + np.arange(n) / k).astype(np.float32)          # fine post -> coarse post index
    mx, my = np.meshgrid(t, t)
    zf = cv2.remap(zbed.astype(np.float32), mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    xf, yf = X[0] + t.astype(np.float64) * res, Y[0] - t.astype(np.float64) * res
    XF, YF = np.meshgrid(xf, yf)
    nrm = grid_normals(zf.astype(np.float64), NEAR_RES)
    # class per fine cell: soft class weights + 0.5-2 m noise -> natural, irregular boundaries
    tc = (a + (np.arange(n - 1) + 0.5) / k).astype(np.float32)
    cx, cy = np.meshgrid(tc, tc)
    present = [c for c in np.unique(cls[a - 2:b + 2, a - 2:b + 2]) if MATERIALS[c][1] in info]
    # the class is decided per TRIANGLE at its centroid (not per cell): boundaries follow the smooth
    # class field in half-cell diagonal steps instead of 0.5 m staircases, at no extra geometry.
    # lattice_faces: first triangle (a, c, b) has its centroid at (+1/3, +1/3) of the cell, the
    # second (b, c, d) at (+2/3, +2/3).
    tri_cls = []
    for off in (1 / 3, 2 / 3):
        tt = (a + (np.arange(n - 1) + off) / k).astype(np.float32)
        tx, ty = np.meshgrid(tt, tt)
        best = np.full(tx.shape, -9.0, np.float32)
        fc = np.zeros(tx.shape, np.uint8)
        for c in present:
            w = gblur((cls == c).astype(np.float32), 0.6)
            ws = cv2.remap(w, tx, ty, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            nz = cv2.remap(value_noise((n + 8, n + 8), 4, 900 + int(c)), (tx - a) * k, (ty - a) * k,
                           cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            sc = ws + 0.15 * nz
            upd = sc > best
            best[upd], fc[upd] = sc[upd], c
        tri_cls.append(fc)
    # per-cell class (for the colour variants): the first triangle's
    fcls = tri_cls[0]
    # NAIP colour per fine cell (2 m smoothing); naip index of coarse post u is 2u + 0.5
    rgb = cv2.GaussianBlur(naip.astype(np.float32), (0, 0), 4)
    rgbs = cv2.remap(rgb, 2 * cx + 0.5, 2 * cy + 0.5, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    lum = rgbs @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    fvar = np.zeros(cx.shape, np.uint8)
    out_t = tdir / 'materials/textures'
    tints = {}
    for c in present:
        nm = MATERIALS[c][1]
        sel = fcls == c
        q1, q2 = np.percentile(lum[sel], [33.3, 66.7])
        fvar[sel] = np.digitize(lum[sel], [q1, q2]).astype(np.uint8)
        ci = info[nm]
        alb = cv2.cvtColor(cv2.imread(str(gd / ci['albedo'])), cv2.COLOR_BGR2RGB)
        alb = cv2.resize(alb, (NEAR_TEX, NEAR_TEX), interpolation=cv2.INTER_AREA).astype(np.float32)
        src = alb.reshape(-1, 3).mean(0, dtype=np.float64)
        lsrc = float(src @ np.array([0.2126, 0.7152, 0.0722]))
        cmean = rgbs[sel].mean(0, dtype=np.float64)
        # mud / wet stones keep the photo's own hue: NAIP sees the sedges and water on top of them
        chroma = 0.0 if nm in ('wet_marsh', 'riverbed') else 0.25
        for v_ in range(3):
            m_ = sel & (fvar == v_)
            tgt = rgbs[m_].mean(0, dtype=np.float64) if m_.any() else cmean
            tgt = cmean + 0.5 * (tgt - cmean)           # half the satellite contrast: subtle mottling
            # the orthophoto sees the dark gaps between standing blades from above; a camera near the
            # ground sees the sunlit blades, so dry meadow is darkened at most 15 % (others 40 %)
            lmin = 0.85 if nm == 'dry_meadow' else 0.6
            L = float(np.clip((tgt @ np.array([0.2126, 0.7152, 0.0722])) / lsrc, lmin, 1.0 if chroma == 0 else 1.6))
            scale = L * ((1 - chroma) + chroma * (tgt / max(1e-3, float(tgt.mean()))) / (src / float(src.mean())))
            img = np.clip(alb * scale, 0, 255).astype(np.uint8)
            Image.fromarray(img).save(out_t / f'near_{nm}_{v_}_albedo.jpg', quality=92)
            tints[(nm, v_)] = [round(float(s_), 3) for s_ in scale]
        nmap = cv2.imread(str(gd / ci['normal']), cv2.IMREAD_COLOR)
        cv2.imwrite(str(out_t / f'near_{nm}_normal.png'),
                    cv2.resize(nmap, (NEAR_TEX, NEAR_TEX), interpolation=cv2.INTER_AREA))
        rough = cv2.imread(str(gd / ci['roughness']), cv2.IMREAD_GRAYSCALE)
        cv2.imwrite(str(out_t / f'near_{nm}_roughness.jpg'),
                    cv2.resize(rough, (NEAR_TEX // 2, NEAR_TEX // 2), interpolation=cv2.INTER_AREA))
    # meshes per sub-tile x class x variant; UV in metres / texture repeat (continuous: no seams)
    sub = int(round(NEAR_SUB / NEAR_RES))
    tiles = []
    ntri = 0
    for si in range(0, n - 1, sub):
        for sj in range(0, n - 1, sub):
            ei, ej = min(n - 1, si + sub), min(n - 1, sj + sub)
            ni_, nj_ = ei - si + 1, ej - sj + 1
            sl = (slice(si, ei + 1), slice(sj, ej + 1))
            v = np.stack([XF[sl], YF[sl], zf[sl]], -1).reshape(-1, 3)
            vn = nrm[sl].reshape(-1, 3)
            f = lattice_faces(ni_, nj_)
            cc = np.concatenate([tri_cls[0][si:ei, sj:ej].ravel(), tri_cls[1][si:ei, sj:ej].ravel()])
            cv_ = np.tile(fvar[si:ei, sj:ej].ravel(), 2)
            for c in present:
                nm = MATERIALS[c][1]
                tm = float(info[nm]['tile_metres'])
                for v_ in range(3):
                    keep = (cc == c) & (cv_ == v_)
                    if not keep.any():
                        continue
                    # each variant gets its own rotation + offset so the 1-4 m repeat does not line up
                    ang = math.radians((37, 151, 263)[v_] + 11 * int(c))
                    ca, sa = math.cos(ang), math.sin(ang)
                    vt = np.stack([(ca * v[:, 0] - sa * v[:, 1]) / tm + 0.31 * v_,
                                   (sa * v[:, 0] + ca * v[:, 1]) / tm + 0.57 * v_], -1)
                    vv, ff, vtt, vnn = compact(v, f[keep], vt, vn)
                    name = f'near_{si // sub}_{sj // sub}_{nm}_{v_}'
                    write_obj(tdir / 'meshes' / f'{name}.obj', vv, ff, vtt, vnn)
                    tiles.append((name, nm, v_))
                    ntri += len(ff)
    log(f'  near ground: {len(tiles)} visuals, {ntri} tris, classes {[MATERIALS[c][1] for c in present]}')
    return tiles


def stage_build():
    meta = json.loads((RAW / 'meta.json').read_text())
    core, back, origin = meta['core_box'], meta['back_box'], meta['origin_utm']
    dem = np.load(RAW / 'dem_core.npy').astype(np.float64)
    cls = np.load(RAW / 'classes.npy')
    water = np.load(RAW / 'water.npy')
    objs = json.loads((RAW / 'objects.json').read_text())
    H, W = dem.shape
    res = SITE['core_res']
    z0 = float(math.floor(dem.min()))
    # post (i, j) world coordinates (origin = core centre, X east, Y north, Z up from z0)
    X = (core[0] + (np.arange(W) + 0.5) * res) - origin[0]
    Y = (core[3] - (np.arange(H) + 0.5) * res) - origin[1]
    XX, YY = np.meshgrid(X, Y)

    # --- river bed: the 3DEP DTM is hydro-flattened (water surface), carve the real bed -----
    inside = cv2.distanceTransform(water.astype(np.uint8), cv2.DIST_L2, 5)        # m from bank
    depth = np.where(water, np.minimum(0.75, 0.10 + 0.045 * inside), 0.0)
    depth = gblur(depth, 1.0) * water
    # calibrate the channel to the measured discharge on the photo date (USGS gauge): with Manning
    # Q ~ h^(5/3), so the bed profile is scaled by (Q_gauge / Q_model)^(3/5)
    flow_x, flow_y, q_model = river_flow(water, dem, depth, res)
    q_gauge = gauge_discharge(meta['naip_date'][:10])
    if q_gauge and q_model > 0:
        k = float(np.clip((q_gauge / q_model) ** 0.6, 0.3, 3.0))
        depth = np.minimum(depth * k, 2.5)
        flow_x, flow_y, q_model = river_flow(water, dem, depth, res)
        log(f'  river calibrated to USGS {RIVER_GAUGE} on {meta["naip_date"][:10]}: {q_gauge:.1f} m3/s '
            f'-> depth x{k:.2f} (max {depth.max():.2f} m), model discharge {q_model:.1f} m3/s')
    zsurf = dem - z0                                   # visual ground (water surface over river)
    zbed = zsurf - depth                               # true ground under the water
    sink = np.array([m[8] for m in MATERIALS])
    zcol = zbed - sink[cls]                            # collision ground: soft soils sit lower

    gy, gx = np.gradient(gblur(dem, 0.7))
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))

    tdir = MODELS / 'yosemite_terrain'
    for sub in ('meshes', 'materials/textures'):
        (tdir / sub).mkdir(parents=True, exist_ok=True)

    # --- visual tiles: geometry = bed elevation, albedo = NAIP 0.5 m + class detail at 0.2 m --
    naip = deshadow(np.load(RAW / 'naip_core.npy')[..., :3], cls)
    up = int(round(SITE['core_tex_res'] / TEX_RES * 2)) / 2                 # 2.5x
    nT = int(math.ceil((H - 1) / TILE))
    vis_tiles = []
    gsize = (int(round(H * res / TEX_RES)) + 8, int(round(W * res / TEX_RES)) + 8)
    gnoise = {c: value_noise(gsize, c, 4242 + c) for c in sorted({d[1] for d in DETAIL.values()})}
    nrm_all = grid_normals(zbed, res)

    def tile_span(t, n):
        a = t * TILE
        return a, min(n - 1, a + TILE)

    def is_fine(ti, tj):
        """Full 1 m geometry only for tiles that touch the near box (+ FINE_MARGIN posts);
        the rest of the core keeps its 0.2 m texture on a CORE_COARSE m lattice (RAM: every
        visual vertex is held by both the sensor scene and the GUI, ~0.7 kB each)."""
        a0, a1 = tile_span(ti, H)
        b0, b1 = tile_span(tj, W)
        lo, hi = NEAR[0] - FINE_MARGIN, NEAR[1] + FINE_MARGIN
        return a0 < hi and a1 > lo and b0 < hi and b1 > lo

    for ti in range(nT):
        for tj in range(nT):
            i0, j0 = ti * TILE, tj * TILE
            i1, j1 = min(H - 1, i0 + TILE), min(W - 1, j0 + TILE)
            fine = is_fine(ti, tj)
            st = 1 if fine else CORE_COARSE
            rows = np.unique(np.r_[np.arange(i0, i1 + 1, st), i1])
            cols = np.unique(np.r_[np.arange(j0, j1 + 1, st), j1])
            ni, nj = len(rows), len(cols)
            sl = np.ix_(rows, cols)
            zt = zbed[sl].copy()
            if fine:
                # edges shared with a coarse neighbour: odd posts on the straight line between their
                # even neighbours, exactly as the coarse tile draws that edge (no T-junction cracks)
                for edge, nb in (('n', (ti - 1, tj)), ('s', (ti + 1, tj)), ('w', (ti, tj - 1)), ('e', (ti, tj + 1))):
                    if not (0 <= nb[0] < nT and 0 <= nb[1] < nT) or is_fine(*nb):
                        continue
                    line = {'n': zt[0], 's': zt[-1], 'w': zt[:, 0], 'e': zt[:, -1]}[edge]
                    k = np.arange(1, len(line) - 1, CORE_COARSE)
                    line[k] = 0.5 * (line[k - 1] + line[k + 1])
            v = np.stack([XX[sl], YY[sl], zt], -1).reshape(-1, 3)
            vn = nrm_all[sl].reshape(-1, 3)
            # posts sit at texel centres of the crop: half-texel inset avoids seams between tiles
            uu, vv = np.meshgrid((cols - j0 + 0.5) / (j1 - j0 + 1), 1 - (rows - i0 + 0.5) / (i1 - i0 + 1))
            vt = np.stack([uu, vv], -1).reshape(-1, 2)
            f = lattice_faces(ni, nj)
            # cells inside the near box are drawn by the photo-textured near ground instead
            ri = rows[:-1, None]
            rj = cols[None, :-1]
            inner = (ri >= NEAR[0]) & (ri < NEAR[1]) & (rj >= NEAR[0]) & (rj < NEAR[1])
            if (MODELS / 'yosemite_ground_detail' / 'ground_detail.json').exists() and inner.any():
                f = f[~np.tile(inner.ravel(), 2)]
            # skirt on the outer edge of the core hides the seam with the backdrop
            extra_v, extra_vt, extra_vn, extra_f = [], [], [], []
            for edge, idx in (('n', ti == 0), ('s', i1 == H - 1), ('w', tj == 0), ('e', j1 == W - 1)):
                if not idx:
                    continue
                if edge in 'ns':
                    loc = np.arange(nj) + (0 if edge == 'n' else (ni - 1) * nj)
                else:
                    loc = np.arange(ni) * nj + (0 if edge == 'w' else nj - 1)
                base = len(v) + sum(len(e) for e in extra_v)
                ev = v[loc].copy()
                ev[:, 2] -= 8.0
                extra_v.append(ev)
                extra_vt.append(vt[loc])
                extra_vn.append(vn[loc])
                a, b = loc[:-1], loc[1:]
                c, d = base + np.arange(len(loc) - 1), base + np.arange(1, len(loc))
                extra_f.append(np.concatenate([np.stack([a, c, b], 1), np.stack([b, c, d], 1),
                                               np.stack([a, b, c], 1), np.stack([b, d, c], 1)]))
            if extra_v:
                v = np.concatenate([v] + extra_v)
                vt = np.concatenate([vt] + extra_vt)
                vn = np.concatenate([vn] + extra_vn)
                f = np.concatenate([f] + extra_f)
            name = f'core_{ti}_{tj}'
            write_obj(tdir / 'meshes' / f'{name}.obj', v, f, vt, vn)
            # texture
            r0, r1 = int(i0 / SITE['core_tex_res'] * res), int((i1 + 1) / SITE['core_tex_res'] * res)
            c0, c1 = int(j0 / SITE['core_tex_res'] * res), int((j1 + 1) / SITE['core_tex_res'] * res)
            crop = naip[r0:r1, c0:c1].astype(np.float32)
            tw, th = int((j1 - j0 + 1) * res / TEX_RES), int((i1 - i0 + 1) * res / TEX_RES)
            tex = cv2.resize(crop, (tw, th), interpolation=cv2.INTER_CUBIC)
            ccls = cv2.resize(cls[i0:i1 + 1, j0:j1 + 1].astype(np.uint8), (tw, th), interpolation=cv2.INTER_NEAREST)
            amp = np.zeros((th, tw), np.float32)
            bump = np.zeros((th, tw), np.float32)
            pr, pc = int(round(i0 * res / TEX_RES)), int(round(j0 * res / TEX_RES))
            for c in np.unique(ccls):
                a_, cell, bm = DETAIL[MATERIALS[c][1]]
                m_ = gblur((ccls == c).astype(np.float32), 2)
                nz = gnoise[cell][pr:pr + th, pc:pc + tw]       # one noise field for the whole core: no seams
                amp += m_ * a_ * nz
                bump += m_ * bm * nz
            tex *= (1 + amp)[..., None]
            # tangent-space normal map from the sub-metre detail relief
            by, bx = np.gradient(bump, TEX_RES)
            nm = np.dstack([-bx, by, np.ones_like(bx)])
            if not fine:                       # far tiles: 0.4 m texels (RAM; >= 300 m from every spawn)
                half = (max(1, tw // 2), max(1, th // 2))
                tex = cv2.resize(tex, half, interpolation=cv2.INTER_AREA)
                nm = cv2.resize(nm.astype(np.float32), half, interpolation=cv2.INTER_AREA)
            nm /= np.linalg.norm(nm, axis=2, keepdims=True)
            Image.fromarray(np.clip(tex, 0, 255).astype(np.uint8)).save(
                tdir / 'materials/textures' / f'{name}_albedo.jpg', quality=90)
            Image.fromarray(((nm * 0.5 + 0.5) * 255).astype(np.uint8)).save(
                tdir / 'materials/textures' / f'{name}_normal.png')
            vis_tiles.append(name)
            log(f'  visual tile {name}: {len(f)} tris, tex {tw}x{th}')
    near_tiles = build_near_ground(zbed, cls, naip, X, Y, tdir)

    # --- collision: adaptive per-material meshes on the collision ground ------------------
    faces = quadtree_mesh(zcol, cls, 0.02, 0.10, slope)
    ncol = grid_normals(zcol, res).reshape(-1, 3)
    vall = np.stack([XX, YY, zcol], -1).reshape(-1, 3)
    col_meshes = []
    full_tris = 2 * (H - 1) * (W - 1)
    tot = 0
    for c, f in sorted(faces.items()):
        v, fc, vn = compact(vall, f, ncol)
        nm = MATERIALS[c][1]
        write_obj(tdir / 'meshes' / f'col_{nm}.obj', v, fc, vn=vn)
        col_meshes.append((nm, c, len(fc)))
        tot += len(fc)
    log(f'  collision: {tot} tris (full lattice {full_tris}, {100 * tot / full_tris:.0f}%)',
        {n: t for n, _, t in col_meshes})

    # --- water surface (visual only) ----------------------------------------------------
    wd = cv2.dilate(water.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    wz = gblur(np.where(wd, zsurf, 0), 1.5) / np.maximum(gblur(wd.astype(np.float32), 1.5), 1e-3)
    vw = np.stack([XX, YY, wz + 0.03], -1).reshape(-1, 3)
    cellw = wd[:-1, :-1] | wd[1:, 1:]
    fw = lattice_faces(H, W)
    half = (H - 1) * (W - 1)
    keep = np.concatenate([cellw.ravel(), cellw.ravel()])
    # texture coordinates carry the local water velocity (m/s, east, north) for the flow shader
    fl = np.stack([gblur(flow_x, 1.0), gblur(flow_y, 1.0)], -1).reshape(-1, 2)
    vwv, fwv, flv = compact(vw, fw[keep], fl)
    write_obj(MODELS / 'yosemite_water' / 'meshes' / 'river.obj', vwv, fwv, vt=flv,
              vn=np.tile([0, 0, 1.0], (len(vwv), 1)))
    log(f'  river surface: {len(fwv)} tris')

    # --- backdrop (visual) + near-ring collision ---------------------------------------
    build_backdrop(meta, dem, z0)
    build_horizon(meta, z0)

    # --- trees and boulders -------------------------------------------------------------
    rng = np.random.default_rng(7)
    zs = gblur(dem, 1.0) - z0
    def ground(col, row):
        i = int(np.clip(round(row), 0, H - 1)); j = int(np.clip(round(col), 0, W - 1))
        return float(XX[i, j] + (col - j) * res), float(YY[i, j] - (row - i) * res), float(zs[i, j])
    build_trees(objs['trees'], ground, rng, nT)
    build_boulders(objs['boulders'], ground, rng, dem, z0, nT)

    # --- zone rasters for the TerrainZones system plugin ---------------------------------
    zdir = MODELS / 'yosemite_terrain' / 'zones'
    zdir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(cls).save(zdir / 'classes.png')          # for people
    cls.astype(np.uint8).tofile(zdir / 'classes.u8')         # for the plugin (row-major, row 0 = north)
    zbed.astype('<f4').tofile(zdir / 'ground_z.f32')
    # river: depth of water over the carved bed (cm) and its velocity (2 cm/s units, east / north)
    np.clip(np.round(depth * 100), 0, 255).astype(np.uint8).tofile(zdir / 'river_depth_cm.u8')
    np.clip(np.round(flow_x * 50), -127, 127).astype(np.int8).tofile(zdir / 'river_u_2cms.i8')   # 2 cm/s units
    np.clip(np.round(flow_y * 50), -127, 127).astype(np.int8).tofile(zdir / 'river_v_2cms.i8')
    zone_meta = dict(origin_x=float(X[0]), origin_y=float(Y[0]), res=res, width=W, height=H,
                     note='row 0 = north edge; X(j)=origin_x+j*res, Y(i)=origin_y-i*res')
    (zdir / 'zones.json').write_text(json.dumps(zone_meta, indent=1))

    wsum = weather_summary(meta['naip_date'])
    lat0, lon0 = meta['origin_ll']
    # grid convergence: angle of true north in the UTM grid frame
    xa, ya = ll_to_utm(lat0 + 0.01, lon0)
    xo, yo = ll_to_utm(lat0, lon0)
    conv = math.degrees(math.atan2(xa - xo, ya - yo))
    spawns = find_spawns(cls, slope, water, XX, YY, zbed)
    world = dict(z0=z0, lat=lat0, lon=lon0, convergence_deg=conv, vis_tiles=vis_tiles, near_tiles=near_tiles,
                 col_meshes=col_meshes, weather=wsum, spawns=spawns, nT=nT,
                 naip_date=meta['naip_date'], zone_meta=zone_meta)
    (RAW / 'world_build.json').write_text(json.dumps(world, indent=1))
    write_world(world)
    write_configs(world)


MANNING_N = 0.035      # Manning roughness of a cobble/gravel bed river (Chow 1959, "clean, winding, some stones")


def river_flow(water, dem, depth, res):
    """Downstream velocity field of the river (m/s, east and north components, 0 off the water).
    Direction: gradient of the geodesic (in-channel) distance from the inflow, i.e. along the real
    course of the channel. Speed: Manning, v = h^(2/3) S^(1/2) / n, with the local depth h of the
    carved bed and the reach slope S measured on the lidar DTM between inflow and outflow."""
    import heapq
    H, W = water.shape
    # bridges (Sentinel Bridge) split the water mask: close gaps up to ~20 m for the channel trace
    chan = cv2.morphologyEx(water.astype(np.uint8), cv2.MORPH_CLOSE,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))) > 0
    chan |= water
    n_lab, lab = cv2.connectedComponents(chan.astype(np.uint8), connectivity=8)
    zs = gblur(dem, 3.0)
    dist = np.full((H, W), np.inf)
    slope_of = {}
    for k in range(1, n_lab):
        comp = lab == k
        if comp.sum() < 2000:                       # ponds / side pools: still water
            continue
        edge = np.zeros_like(comp)
        edge[[0, -1], :] = comp[[0, -1], :]
        edge[:, [0, -1]] |= comp[:, [0, -1]]
        if not edge.any():
            continue
        # contiguous runs of the component along the image border; the highest one is the inflow
        nr, rl = cv2.connectedComponents(cv2.dilate(edge.astype(np.uint8), np.ones((5, 5), np.uint8)) & comp.astype(np.uint8))
        runs = [(float(zs[rl == r].mean()), r) for r in range(1, nr)]
        if len(runs) < 2:
            continue
        z_in, r_in = max(runs)
        z_out = min(runs)[0]
        src = np.argwhere(rl == r_in)
        heap = []
        for i, j in src:
            dist[i, j] = 0.0
            heap.append((0.0, int(i), int(j)))
        heapq.heapify(heap)
        steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        while heap:
            d0, i, j = heapq.heappop(heap)
            if d0 > dist[i, j]:
                continue
            for di, dj, c in steps:
                a, b = i + di, j + dj
                if 0 <= a < H and 0 <= b < W and comp[a, b] and d0 + c < dist[a, b]:
                    dist[a, b] = d0 + c
                    heapq.heappush(heap, (d0 + c, a, b))
        L = float(dist[comp & np.isfinite(dist)].max()) * res
        slope_of[k] = float(np.clip((z_in - z_out) / max(L, 1.0), 2e-4, 5e-3))
        log(f'  river reach {k}: {comp.sum() * res * res:.0f} m2, {L:.0f} m long, '
            f'inflow {z_in:.1f} m -> outflow {z_out:.1f} m, S = {slope_of[k]:.5f}')
    fin = np.isfinite(dist) & water
    if not fin.any():
        return np.zeros((H, W), np.float32), np.zeros((H, W), np.float32), 0.0
    fd = np.isfinite(dist)
    m = fd.astype(np.float32)
    ds = gblur(np.where(fd, dist, 0.0), 2.5) / np.maximum(gblur(m, 2.5), 1e-3)
    gi, gj = np.gradient(ds)                         # rows run south
    ux, uy = gj, -gi
    nrm = np.maximum(np.hypot(ux, uy), 1e-6)
    S = np.zeros((H, W))
    for k, s_ in slope_of.items():
        S[lab == k] = s_
    v = np.where(fin, np.power(np.maximum(depth, 0.0), 2 / 3) * np.sqrt(S) / MANNING_N, 0.0)
    fx = (v * ux / nrm).astype(np.float32)
    fy = (v * uy / nrm).astype(np.float32)
    q = float((v * depth)[fin].sum() * res * res / max(1.0, float(dist[fin].max()) * res))
    log(f'  river flow: Manning n={MANNING_N}, mid-channel {np.percentile(v[fin], 95):.2f} m/s, '
        f'mean {v[fin].mean():.2f} m/s, discharge ~{q:.1f} m3/s')
    return fx, fy, q


RIVER_GAUGE = '11266500'   # USGS Merced R at Pohono Bridge (downstream end of the valley)


def gauge_discharge(day):
    """Daily mean discharge (m3/s) at RIVER_GAUGE on day (YYYY-MM-DD); cached in RAW."""
    cache = RAW / f'usgs_{RIVER_GAUGE}_{day}.json'
    if not cache.exists():
        url = (f'https://waterservices.usgs.gov/nwis/dv/?format=json&sites={RIVER_GAUGE}'
               f'&parameterCd=00060&startDT={day}&endDT={day}')
        try:
            http_get(url, cache, tries=2, timeout=30)
        except Exception as e:                      # offline: keep the geometric channel
            log(f'  USGS gauge not reachable ({e}); river not calibrated')
            return None
    try:
        v = json.loads(cache.read_text())['value']['timeSeries'][0]['values'][0]['value'][0]['value']
        return float(v) * 0.0283168                 # cfs -> m3/s
    except Exception:
        return None


def deshadow(rgb, cls):
    """Lift the cast shadow of Sentinel Rock out of the orthophoto (Gazebo draws its own):
    per surface class, scale shadowed pixels to the sunlit mean colour of that class."""
    f = rgb.astype(np.float32)
    br = f.mean(2)
    sh = gblur((br < 42).astype(np.float32), 8) > 0.6
    sh = cv2.morphologyEx(sh.astype(np.uint8), cv2.MORPH_OPEN, np.ones((15, 15), np.uint8)) > 0
    c5 = cv2.resize(cls, (rgb.shape[1], rgb.shape[0]), interpolation=cv2.INTER_NEAREST)
    gain = np.ones_like(f)
    for c in np.unique(c5):
        m_sun, m_sh = (c5 == c) & ~sh & (br > 30), (c5 == c) & sh
        if m_sun.sum() < 500 or m_sh.sum() < 500:
            continue
        g = np.clip(f[m_sun].mean(0, dtype=np.float64) / (f[m_sh].mean(0, dtype=np.float64) + 1e-3), 1.0, 4.0)
        gain[m_sh] = g
    w = gblur(sh.astype(np.float32), 6)[..., None]
    out = f * (1 + (gain - 1) * w)
    log(f'  deshadow: {100 * sh.mean():.1f}% of the core texture lifted')
    return np.clip(out, 0, 255)


def find_spawns(cls, slope, water, XX, YY, z):
    """A flat, roomy start point on each surface, nearest the centre."""
    H, W = cls.shape
    out = {}
    cy, cx = H // 2, W // 2
    for name, c in [('meadow', MAT['dry_meadow']), ('marsh', MAT['wet_marsh']), ('sand', MAT['sand_bank']),
                    ('forest', MAT['forest_duff']), ('trail', MAT['dirt_trail']), ('road', MAT['asphalt']),
                    ('talus', MAT['granite'])]:
        m = ((cls == c) & (slope < (25 if name == 'talus' else 6))).astype(np.uint8)
        if name == 'talus':
            m &= (slope > 12).astype(np.uint8)
        d = cv2.distanceTransform(m, cv2.DIST_L2, 5)
        need = 2.5 if name in ('marsh', 'sand', 'trail', 'road', 'talus') else 6
        yy, xx = np.nonzero(d >= need)
        if not len(yy):
            yy, xx = np.unravel_index(np.argmax(d), d.shape)
            yy, xx = np.array([yy]), np.array([xx])
        k = np.argmin((yy - cy) ** 2 + (xx - cx) ** 2)
        i, j = int(yy[k]), int(xx[k])
        out[name] = dict(x=round(float(XX[i, j]), 2), y=round(float(YY[i, j]), 2),
                         z=round(float(z[i, j]) + 0.35, 2), yaw=0.0, surface=MATERIALS[c][1])
    return out


def build_backdrop(meta, dem_core, z0):
    core, back, origin = meta['core_box'], meta['back_box'], meta['origin_utm']
    d = np.load(RAW / 'dem_back.npy').astype(np.float64)
    tex = np.load(RAW / 'naip_back.npy')[..., :3].astype(np.float32)
    tex = colour_balance(tex, back, meta)
    H, W = d.shape
    r = SITE['back_res']
    X = back[0] + (np.arange(W) + 0.5) * r - origin[0]
    Y = back[3] - (np.arange(H) + 0.5) * r - origin[1]
    XX, YY = np.meshgrid(X, Y)
    Z = d - z0
    hx, hy = SITE['core_size'][0] / 2, SITE['core_size'][1] / 2
    inside = (np.abs(XX) < hx) & (np.abs(YY) < hy)
    # posts on/inside the core rim are pulled under the core surface so nothing pokes through
    near = (np.abs(XX) < hx + r) & (np.abs(YY) < hy + r)
    Z = np.where(near, Z - 1.5, Z)
    cell_in = inside[:-1, :-1] & inside[1:, 1:] & inside[:-1, 1:] & inside[1:, :-1]
    out = MODELS / 'yosemite_backdrop'
    (out / 'meshes').mkdir(parents=True, exist_ok=True)
    (out / 'materials/textures').mkdir(parents=True, exist_ok=True)
    vn = grid_normals(Z, r).reshape(-1, 3)
    v = np.stack([XX, YY, Z], -1).reshape(-1, 3)
    f = lattice_faces(H, W)
    # visual: every BACK_STRIDE-th post (the 1.5 m texture carries the detail at these distances)
    rows = np.unique(np.r_[np.arange(0, H, BACK_STRIDE), H - 1])
    cols = np.unique(np.r_[np.arange(0, W, BACK_STRIDE), W - 1])
    Hs, Ws = len(rows), len(cols)
    ix = np.ix_(rows, cols)
    ins = inside[ix]
    cell_s = ins[:-1, :-1] & ins[1:, 1:] & ins[:-1, 1:] & ins[1:, :-1]
    vs = np.stack([XX[ix], YY[ix], Z[ix]], -1).reshape(-1, 3)
    vns = grid_normals(Z[ix], r * BACK_STRIDE).reshape(-1, 3)
    # texture pixel coordinates of every post (the 1.5 m NAIP is split into one texture per tile)
    tr = SITE['back_tex_res']
    pxx, pyy = np.meshgrid((cols + 0.5) * r / tr, (rows + 0.5) * r / tr)
    pxy = np.stack([pxx, pyy], -1).reshape(-1, 2)
    fs = lattice_faces(Hs, Ws)
    keep = ~np.concatenate([cell_s.ravel(), cell_s.ravel()])
    # 3 x 2 tiles for culling, each with its own texture crop
    tiles = []
    cj = np.concatenate([np.tile(np.arange(Ws - 1), Hs - 1)] * 2)
    ci = np.concatenate([np.repeat(np.arange(Hs - 1), Ws - 1)] * 2)
    for a in range(2):
        for b in range(3):
            sel = keep & (ci // ((Hs - 1) / 2 + 1e-9) == a) & (cj // ((Ws - 1) / 3 + 1e-9) == b)
            vv, ff, pp, nn = compact(vs, fs[sel], pxy, vns)
            x0, y0 = int(max(0, math.floor(pp[:, 0].min()) - 2)), int(max(0, math.floor(pp[:, 1].min()) - 2))
            x1, y1 = int(min(tex.shape[1], math.ceil(pp[:, 0].max()) + 2)), int(min(tex.shape[0], math.ceil(pp[:, 1].max()) + 2))
            tt = np.stack([(pp[:, 0] - x0) / (x1 - x0), 1 - (pp[:, 1] - y0) / (y1 - y0)], 1)
            name = f'backdrop_{a}_{b}'
            write_obj(out / 'meshes' / f'{name}.obj', vv, ff, tt, nn)
            Image.fromarray(np.clip(tex[y0:y1, x0:x1], 0, 255).astype(np.uint8)).save(
                out / 'materials/textures' / f'{name}_albedo.jpg', quality=88)
            tiles.append(name)
    old_tex = out / 'materials/textures/backdrop_albedo.jpg'
    if old_tex.exists():
        old_tex.unlink()
    # collision ring: backdrop cells within 250 m of the core edge (robot cannot fall off the world)
    ring = (np.abs(XX[:-1, :-1]) < hx + 250) & (np.abs(YY[:-1, :-1]) < hy + 250) & ~cell_in
    ksel = np.concatenate([ring.ravel(), ring.ravel()])
    vv, ff, nn = compact(v, f[ksel], vn)
    write_obj(out / 'meshes' / 'backdrop_collision.obj', vv, ff, vn=nn)
    log(f'  backdrop: {int(keep.sum())} visual tris in 6 tiles, ring collision {len(ff)} tris')


def build_horizon(meta, z0):
    """Visual-only 40 x 40 km ring of the surrounding Sierra (60 m 3DEP, 20 m NAIP) so the view
    reaches a real skyline. Earth curvature is applied (31 m drop at 20 km), the part under the
    backdrop is cut out and the outer rim is turned down so no edge is visible."""
    origin = meta['origin_utm']
    box = horizon_box(origin)
    p = RAW / 'dem_horizon.npy'
    if not p.exists():
        log('  horizon: no data (run --stage fetch)')
        return
    d = np.load(p).astype(np.float64)
    tex = np.load(RAW / 'naip_horizon.npy')[..., :3]
    H0, W0 = d.shape
    r0 = SITE['horizon_res']
    rows = np.unique(np.r_[np.arange(0, H0, HORIZON_STRIDE), H0 - 1])
    cols = np.unique(np.r_[np.arange(0, W0, HORIZON_STRIDE), W0 - 1])
    d = d[np.ix_(rows, cols)]                          # every HORIZON_STRIDE-th 60 m post
    H, W = d.shape
    r = r0 * HORIZON_STRIDE
    X = box[0] + (cols + 0.5) * r0 - origin[0]
    Y = box[3] - (rows + 0.5) * r0 - origin[1]
    XX, YY = np.meshgrid(X, Y)
    bw, bh = SITE['back_size'][0] / 2, SITE['back_size'][1] / 2
    # earth curvature measured from the backdrop edge, so the seam is continuous
    dx, dy = np.maximum(np.abs(XX) - bw, 0), np.maximum(np.abs(YY) - bh, 0)
    Z = d - z0 - (dx ** 2 + dy ** 2) / (2 * 6371000.0)
    inside = (np.abs(XX) < bw - r) & (np.abs(YY) < bh - r)
    under = (np.abs(XX) < bw) & (np.abs(YY) < bh)
    Z = np.where(under, Z - 15.0, Z)                       # tuck under the detailed backdrop
    rim = np.zeros_like(Z, bool)
    rim[[0, -1], :] = True
    rim[:, [0, -1]] = True
    Z = np.where(rim, Z - 800.0, Z)
    cell_in = inside[:-1, :-1] & inside[1:, 1:] & inside[:-1, 1:] & inside[1:, :-1]
    out = MODELS / 'yosemite_horizon'
    (out / 'meshes').mkdir(parents=True, exist_ok=True)
    (out / 'materials/textures').mkdir(parents=True, exist_ok=True)
    for old in (out / 'meshes').glob('horizon_*.obj'):
        old.unlink()
    vn = grid_normals(Z, r).reshape(-1, 3)
    v = np.stack([XX, YY, Z], -1).reshape(-1, 3)
    vt = np.stack(np.meshgrid((cols + 0.5) / W0, 1 - (rows + 0.5) / H0), -1).reshape(-1, 2)
    f = lattice_faces(H, W)
    keep = ~np.concatenate([cell_in.ravel(), cell_in.ravel()])
    cj = np.concatenate([np.tile(np.arange(W - 1), H - 1)] * 2)
    ci = np.concatenate([np.repeat(np.arange(H - 1), W - 1)] * 2)
    n = 0
    for a in range(2):
        for b in range(2):
            sel = keep & (ci // ((H - 1) / 2 + 1e-9) == a) & (cj // ((W - 1) / 2 + 1e-9) == b)
            vv, ff, tt, nn = compact(v, f[sel], vt, vn)
            write_obj(out / 'meshes' / f'horizon_{a}_{b}.obj', vv, ff, tt, nn)
            n += len(ff)
    Image.fromarray(tex).save(out / 'materials/textures/horizon_albedo.jpg', quality=88)
    (out / 'model.config').write_text('<?xml version="1.0"?>\n<model><name>yosemite_horizon</name><version>1.0</version>'
                                     '<sdf version="1.11">model.sdf</sdf><description>Visual-only distant Sierra (3DEP 60 m, NAIP 20 m).</description></model>\n')
    log(f'  horizon: {n} visual tris, 40 x 40 km')


def colour_balance(tex, box, meta):
    """Match each NAIP quarter-quad to the mosaic's mean/std (removes tile seams)."""
    fps = json.loads((RAW / 'naip_footprints.json').read_text())
    H, W = tex.shape[:2]
    r = SITE['back_tex_res']
    region = np.full((H, W), -1, np.int32)
    for k, fp in enumerate(sorted(fps, key=lambda f: f['date'] or '')):
        if not fp['res'] or fp['res'] > 1.5:
            continue
        for ring in fp['rings']:
            pts = np.array([[(x - box[0]) / r, (box[3] - y) / r] for x, y in ring], np.int32)
            m = np.zeros((H, W), np.uint8)
            cv2.fillPoly(m, [pts], 1)
            region[(m > 0) & (region < 0)] = k
    lab = cv2.cvtColor(np.clip(tex, 0, 255).astype(np.uint8), cv2.COLOR_RGB2LAB).astype(np.float32)
    valid = region >= 0
    # float64 accumulation: a float32 mean over ~37 M pixels drifts (it turned the cliffs cyan)
    gm, gs = lab[valid].mean(0, dtype=np.float64), lab[valid].std(0, dtype=np.float64)
    for k in np.unique(region[valid]):
        m = region == k
        mu, sd = lab[m].mean(0, dtype=np.float64), lab[m].std(0, dtype=np.float64) + 1e-3
        lab[m] = (lab[m] - mu) / sd * gs + gm
    # feather the boundaries
    out = cv2.cvtColor(np.clip(lab, 0, 255).astype(np.uint8), cv2.COLOR_LAB2RGB).astype(np.float32)
    edges = cv2.Canny(region.astype(np.uint8) * 40, 1, 1) > 0
    wgt = gblur(edges.astype(np.float32), 6)
    wgt = np.clip(wgt / (wgt.max() + 1e-6) * 3, 0, 1)[..., None]
    out = out * (1 - wgt) + cv2.GaussianBlur(out, (0, 0), 6) * wgt
    return out


# ---- procedural vegetation & rocks (visual merged per tile; collisions merged) ------------
def ring(n, r, z, phase=0.0, jitter=None):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False) + phase
    rr = r if jitter is None else r * (1 + jitter)
    return np.stack([rr * np.cos(a), rr * np.sin(a), np.full(n, z)], 1)


def cone_mesh(n, r, z_bot, z_top, phase, jit):
    v = np.concatenate([ring(n, r, z_bot, phase, jit), [[0, 0, z_top]], [[0, 0, z_bot + 0.15 * (z_top - z_bot)]]])
    k = np.arange(n)
    f = np.concatenate([np.stack([k, (k + 1) % n, np.full(n, n)], 1),
                        np.stack([(k + 1) % n, k, np.full(n, n + 1)], 1)])
    return v, f


def cyl_mesh(n, r_bot, r_top, z_bot, z_top, caps=False):
    v = np.concatenate([ring(n, r_bot, z_bot), ring(n, r_top, z_top)])
    k = np.arange(n)
    f = np.concatenate([np.stack([k, (k + 1) % n, k + n], 1), np.stack([(k + 1) % n, (k + 1) % n + n, k + n], 1)])
    if caps:
        v = np.concatenate([v, [[0, 0, z_bot], [0, 0, z_top]]])
        f = np.concatenate([f, np.stack([(k + 1) % n, k, np.full(n, 2 * n)], 1),
                            np.stack([k + n, (k + 1) % n + n, np.full(n, 2 * n + 1)], 1)])
    return v, f


def icosphere(sub=1):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
         (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2),
         (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5),
         (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, float) / np.linalg.norm(p) for p in v]
    for _ in range(sub):
        mid = {}
        nf = []
        def m(a, b):
            k = (min(a, b), max(a, b))
            if k not in mid:
                p = v[a] + v[b]
                v.append(p / np.linalg.norm(p))
                mid[k] = len(v) - 1
            return mid[k]
        for a, b, c in f:
            ab, bc, ca = m(a, b), m(b, c), m(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    return np.array(v), np.array(f)


def vertex_normals(v, f):
    n = np.zeros_like(v)
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    for k in range(3):
        np.add.at(n, f[:, k], fn)
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)


def soft_normals(v, centre, up=0.35):
    """Canopy normals pointing away from the crown centre (soft, leafy shading)."""
    n = v - centre
    n[:, 2] += up * np.linalg.norm(n[:, :2], axis=1)
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-9)


def blob(centre, size, rng, sub=0, rough=0.28):
    iv, ifc = icosphere(sub)
    v = iv * size * (1 + rough * rng.standard_normal((len(iv), 1)))
    return v + centre, ifc


def tree_parts(kind, h, rad, rng):
    """{material: (v, f, normals)} for one tree at the origin, plus trunk radius.
    Yosemite valley-floor species: ponderosa pine (orange plated bark, clumpy open crown in
    the upper half), incense cedar (dense, narrow, buttressed cone from low down),
    California black oak (broad rounded crown on a short trunk)."""
    parts = {}
    var = int(rng.integers(0, 4))                      # foliage colour variant
    if kind == 'oak':
        trunk_r = 0.05 * h ** 0.9 / 2 + 0.1
        v, f = cyl_mesh(7, trunk_r, trunk_r * 0.6, -0.3, h * 0.5)
        parts['bark_oak'] = (v, f, vertex_normals(v, f))
        vs, fs = [], []
        for k in range(7):
            c = np.array([rng.normal(0, rad * 0.35), rng.normal(0, rad * 0.35), h * rng.uniform(0.55, 0.82)])
            vv, ff = blob(c, np.array([rad * 0.55, rad * 0.55, h * 0.18]) * rng.uniform(0.7, 1.1), rng, 1, 0.12)
            fs.append(ff + sum(len(x) for x in vs))
            vs.append(vv)
        V = np.concatenate(vs)
        parts[f'leaf_oak_{var}'] = (V, np.concatenate(fs), soft_normals(V, np.array([0, 0, h * 0.68])))
        return parts, trunk_r
    trunk_r = float(np.clip(0.011 * h + 0.05, 0.12, 0.65))
    if kind == 'pine':
        v, f = cyl_mesh(8, trunk_r, trunk_r * 0.2, -0.3, h * 0.96)
        parts['bark_pine'] = (v, f, vertex_normals(v, f))
        vs, fs = [], []
        n_cl = int(np.clip(5 + h / 6, 6, 12))
        for k in range(n_cl):                         # branch clumps spiralling up the stem
            fr = k / (n_cl - 1)
            z = h * (0.45 + 0.5 * fr)
            r_here = rad * (1.0 - 0.7 * fr) * rng.uniform(0.75, 1.1)
            ang = k * 2.4 + rng.uniform(-0.4, 0.4)
            off = r_here * 0.55
            c = np.array([off * math.cos(ang), off * math.sin(ang), z])
            vv, ff = blob(c, np.array([r_here * 0.7, r_here * 0.7, h * 0.07 + 0.5]), rng)
            fs.append(ff + sum(len(x) for x in vs))
            vs.append(vv)
        vv, ff = cone_mesh(8, rad * 0.35, h * 0.85, h, 0.0, 0.15 * rng.standard_normal(8))
        fs.append(ff + sum(len(x) for x in vs))
        vs.append(vv)
        V = np.concatenate(vs)
        parts[f'leaf_pine_{var}'] = (V, np.concatenate(fs), soft_normals(V, np.array([0, 0, h * 0.7])))
        return parts, trunk_r
    # incense cedar
    v, f = cyl_mesh(8, trunk_r * 1.3, trunk_r * 0.2, -0.3, h * 0.97)
    parts['bark_cedar'] = (v, f, vertex_normals(v, f))
    vs, fs = [], []
    for k in range(4):
        zb = h * (0.1 + 0.2 * k)
        rr = rad * 0.85 * (1 - 0.22 * k) * rng.uniform(0.85, 1.1)
        vv, ff = cone_mesh(11, rr, zb, h * (0.55 + 0.15 * k), k * 0.9, 0.22 * rng.standard_normal(11))
        fs.append(ff + sum(len(x) for x in vs))
        vs.append(vv)
    V = np.concatenate(vs)
    parts[f'leaf_cedar_{var}'] = (V, np.concatenate(fs), soft_normals(V, np.array([0, 0, h * 0.45]), 0.2))
    return parts, trunk_r


def _variants(base, name):
    out = {}
    for k, (fb, fg) in enumerate([(1.0, 1.0), (0.85, 0.95), (1.12, 1.05), (0.92, 1.1)]):
        r, g, b = base
        out[f'{name}_{k}'] = ((r * fb, g * fb * fg, b * fb), None)
    return out


# linear-light colours sampled from NAIP sunlit crowns and field photos of the valley floor
TREE_MATS = {'bark_pine': ((0.30, 0.17, 0.10), None), 'bark_cedar': ((0.28, 0.13, 0.08), None),
             'bark_oak': ((0.16, 0.14, 0.12), None),
             **_variants((0.075, 0.13, 0.06), 'leaf_pine'),
             **_variants((0.06, 0.12, 0.05), 'leaf_cedar'),
             **_variants((0.13, 0.20, 0.07), 'leaf_oak')}


def tile_of(x, y, nT):
    hx, hy = SITE['core_size'][0] / 2, SITE['core_size'][1] / 2
    tj = int(np.clip((x + hx) / (2 * hx) * nT, 0, nT - 1))
    ti = int(np.clip((hy - y) / (2 * hy) * nT, 0, nT - 1))
    return ti, tj


def build_trees(trees, ground, rng, nT):
    out = MODELS / 'yosemite_trees' / 'meshes'
    out.mkdir(parents=True, exist_ok=True)
    per_tile = {}
    trunks_v, trunks_f, nv = [], [], 0
    for t in trees:
        x, y, z = ground(t['col'], t['row'])
        parts, tr = tree_parts(t['kind'], t['h'], t['r'], rng)
        rot = rng.uniform(0, 2 * np.pi)
        c, s = math.cos(rot), math.sin(rot)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        tile = per_tile.setdefault(tile_of(x, y, nT), {})
        for m_, (v, f, n) in parts.items():
            tile.setdefault(m_, []).append((v @ R.T + [x, y, z], f, n @ R.T))
        # trunk collision: hexagonal prism, ground -0.5 m .. +3 m
        v, f = cyl_mesh(6, tr, tr, -0.5, 3.0, caps=True)
        trunks_v.append(v + [x, y, z])
        trunks_f.append(f + nv)
        nv += len(v)
    write_mtl(out / 'trees.mtl', TREE_MATS)
    names = []
    for (ti, tj), mats in sorted(per_tile.items()):
        V, F, N, groups, nv2, nf = [], [], [], [], 0, 0
        for m_, lst in sorted(mats.items()):
            f0 = nf
            for v, f, n in lst:
                V.append(v)
                N.append(n)
                F.append(f + nv2)
                nv2 += len(v)
                nf += len(f)
            groups.append((m_, slice(f0, nf)))
        V, F, N = np.concatenate(V), np.concatenate(F), np.concatenate(N)
        name = f'trees_{ti}_{tj}'
        write_obj(out / f'{name}.obj', V, F, vn=N, groups=groups, mtllib='trees.mtl')
        names.append(name)
    V, F = np.concatenate(trunks_v), np.concatenate(trunks_f)
    write_obj(out / 'trunks_collision.obj', V, F, vn=vertex_normals(V, F))
    log(f'  trees: {len(trees)} in {len(names)} tiles; trunk collision {len(F)} tris')
    (MODELS / 'yosemite_trees' / 'tiles.json').write_text(json.dumps(names))


def build_boulders(boulders, ground, rng, dem, z0, nT):
    out = MODELS / 'yosemite_boulders'
    (out / 'meshes').mkdir(parents=True, exist_ok=True)
    (out / 'materials/textures').mkdir(parents=True, exist_ok=True)
    # Sierra granodiorite: light grey groundmass, white feldspar, black biotite/hornblende flecks
    n = 1024
    base = 168 + 18 * value_noise((n, n), 64, 3, 5)
    img = np.dstack([base, base, base * 1.02])
    fl = np.random.default_rng(5).random((n, n))
    img[fl > 0.985] *= 0.35
    img[(fl > 0.93) & (fl < 0.95)] = 230
    lich = value_noise((n, n), 40, 9, 3) > 1.1                       # lichen / desert-varnish streaks
    img[lich] *= np.array([0.85, 0.83, 0.7])
    img = cv2.GaussianBlur(img.astype(np.float32), (0, 0), 0.7)
    Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(out / 'materials/textures/granite_albedo.jpg', quality=92)
    iv, ifc = icosphere(1)
    per_tile, allv, allf, nv = {}, [], [], 0
    for b in boulders:
        x, y, zg = ground(b['col'], b['row'])
        r, h = b['r'], b['h']
        noise = 1 + 0.22 * rng.standard_normal((len(iv), 1))
        v = iv * noise * [r, r * rng.uniform(0.7, 1.0), h * 0.6]
        v[:, 2] = np.maximum(v[:, 2], -h * 0.5)                         # flat-ish buried base
        rot = rng.uniform(0, 2 * np.pi)
        c, s = math.cos(rot), math.sin(rot)
        v = v @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T + [x, y, zg + h * 0.25]
        per_tile.setdefault(tile_of(x, y, nT), []).append(v)
        allv.append(v)
        allf.append(ifc + nv)
        nv += len(v)
    names = []
    for (ti, tj), lst in sorted(per_tile.items()):
        V = np.concatenate(lst)
        F = np.concatenate([ifc + k * len(iv) for k in range(len(lst))])
        # tri-planar-ish UV: project on the dominant horizontal plane
        vt = np.stack([V[:, 0] * 0.35 + V[:, 2] * 0.2, V[:, 1] * 0.35 + V[:, 2] * 0.2], 1)
        name = f'boulders_{ti}_{tj}'
        write_obj(out / 'meshes' / f'{name}.obj', V, F, vt, vertex_normals(V, F))
        names.append(name)
    V, F = np.concatenate(allv), np.concatenate(allf)
    write_obj(out / 'meshes' / 'boulders_collision.obj', V, F, vn=vertex_normals(V, F))
    (out / 'tiles.json').write_text(json.dumps(names))
    log(f'  boulders: {len(boulders)} in {len(names)} tiles; collision {len(F)} tris')


# ------------------------------------------------------------------------------------
# SDF writer
# ------------------------------------------------------------------------------------
def surface_xml(m):
    return (f'<surface><friction><ode><mu>{m["mu"]}</mu><mu2>{m["mu"]}</mu2>'
            f'<slip1>{m["slip"]}</slip1><slip2>{m["slip"]}</slip2></ode>'
            f'<bullet><friction>{m["mu"]}</friction><friction2>{m["mu"]}</friction2></bullet></friction>'
            f'<contact><ode><kp>{m["kp"]:g}</kp><kd>{m["kd"]:g}</kd><soft_cfm>{m["soft_cfm"]}</soft_cfm>'
            f'<soft_erp>{m["soft_erp"]}</soft_erp><max_vel>0.1</max_vel><min_depth>0.001</min_depth></ode></contact>'
            f'</surface>')


def pbr(albedo, normal=None, rough=0.95):
    n = f'<normal_map>{normal}</normal_map>' if normal else ''
    return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
            f'<pbr><metal><albedo_map>{albedo}</albedo_map>{n}<roughness>{rough}</roughness>'
            f'<metalness>0</metalness></metal></pbr></material>')


def mesh(uri):
    return f'<geometry><mesh><uri>{uri}</uri></mesh></geometry>'


def gui_xml(w):
    """Gazebo GUI for this world: 40 km view distance (the default far clip cuts the valley
    off a few hundred metres away) and a start camera just behind the robot."""
    sp = w['spawns']['meadow']
    cx, cy, cz = sp['x'] - 7.0, sp['y'] - 7.0, sp['z'] + 3.0
    yaw, pitch = math.atan2(7.0, 7.0), math.atan2(3.2, math.hypot(7.0, 7.0))

    def small(fn, name, extra=''):
        return (f'    <plugin filename="{fn}" name="{name}"><gz-gui>'
                '<property key="resizable" type="bool">false</property><property key="width" type="double">5</property>'
                '<property key="height" type="double">5</property><property key="state" type="string">floating</property>'
                f'<property key="showTitleBar" type="bool">false</property></gz-gui>{extra}</plugin>')
    return '\n'.join([
        '  <gui fullscreen="false">',
        '    <plugin filename="MinimalScene" name="3D View"><gz-gui><title>3D View</title>'
        '<property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>',
        '      <engine>ogre2</engine><scene>scene</scene>',
        '      <ambient_light>0.42 0.44 0.48</ambient_light><background_color>0.58 0.72 0.90</background_color>',
        f'      <camera_pose>{cx:.2f} {cy:.2f} {cz:.2f} 0 {pitch:.3f} {yaw:.3f}</camera_pose>',
        '      <camera_clip><near>0.05</near><far>40000</far></camera_clip>',
        '      <sky>true</sky>',
        '    </plugin>',
        small('EntityContextMenuPlugin', 'Entity context menu'),
        small('GzSceneManager', 'Scene Manager'),
        small('InteractiveViewControl', 'Interactive view control'),
        small('CameraTracking', 'Camera Tracking'),
        small('MarkerManager', 'Marker manager'),
        small('SelectEntities', 'Select Entities'),
        small('Spawn', 'Spawn Entities'),
        small('VisualizationCapabilities', 'Visualization Capabilities'),
        '    <plugin filename="WorldControl" name="World control"><gz-gui><title>World control</title>'
        '<property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property>'
        '<property type="double" key="height">72</property><property type="double" key="z">1</property>'
        '<property type="string" key="state">floating</property><anchors target="3D View">'
        '<line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></gz-gui>'
        '<play_pause>true</play_pause><step>true</step><start_paused>false</start_paused><use_event>true</use_event></plugin>',
        '    <plugin filename="WorldStats" name="World stats"><gz-gui><title>World stats</title>'
        '<property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property>'
        '<property type="double" key="height">110</property><property type="double" key="width">290</property>'
        '<property type="double" key="z">1</property><property type="string" key="state">floating</property>'
        '<anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors></gz-gui>'
        '<sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor><iterations>true</iterations></plugin>',
        '    <plugin filename="TransformControl" name="Transform control"><gz-gui><property key="resizable" type="bool">false</property>'
        '<property key="x" type="double">0</property><property key="y" type="double">0</property><property key="width" type="double">250</property>'
        '<property key="height" type="double">50</property><property key="state" type="string">floating</property>'
        '<property key="showTitleBar" type="bool">false</property><property key="cardBackground" type="string">#777777</property></gz-gui></plugin>',
        '    <plugin filename="Screenshot" name="Screenshot"><gz-gui><property key="resizable" type="bool">false</property>'
        '<property key="x" type="double">250</property><property key="y" type="double">0</property><property key="width" type="double">50</property>'
        '<property key="height" type="double">50</property><property key="state" type="string">floating</property>'
        '<property key="showTitleBar" type="bool">false</property><property key="cardBackground" type="string">#777777</property></gz-gui></plugin>',
        '    <plugin filename="ComponentInspector" name="Component inspector"><gz-gui><property type="bool" key="showTitleBar">false</property>'
        '<property type="string" key="state">docked</property></gz-gui></plugin>',
        '    <plugin filename="EntityTree" name="Entity tree"><gz-gui><property type="bool" key="showTitleBar">false</property>'
        '<property type="string" key="state">docked</property></gz-gui></plugin>',
        '  </gui>'])


def river_shader(sx, sy, sz):
    """ShaderParam block for the flowing river (shaders in models/yosemite_real/yosemite_water).
    The mesh texture coordinates hold the local current in m/s (see river_flow)."""
    def prm(shader, name, value=None, typ=None):
        x = f'<param><shader>{shader}</shader><name>{name}</name>'
        if typ:
            x += f'<type>{typ}</type>'
        if value is not None:
            x += f'<value>{value}</value>'
        return x + '</param>'
    prog = 'model://yosemite_water/materials/programs'
    return ('<plugin filename="gz-sim-shader-param-system" name="gz::sim::systems::ShaderParam">'
            f'<shader language="glsl"><vertex>{prog}/river_vs_330.glsl</vertex>'
            f'<fragment>{prog}/river_fs_330.glsl</fragment></shader>'
            + prm('vertex', 'worldviewproj_matrix') + prm('vertex', 'camera_position_object_space')
            + prm('vertex', 'vflip', '1.0', 'float')
            + prm('fragment', 't', 'TIME')
            + prm('fragment', 'scale', '4.0', 'float') + prm('fragment', 'period', '2.5', 'float')
            + prm('fragment', 'sunDir', f'{sx:.4f} {sy:.4f} {sz:.4f}', 'float_array')
            + prm('fragment', 'shallowColor', '0.075 0.085 0.060 1', 'float_array')
            + prm('fragment', 'deepColor', '0.022 0.050 0.048 1', 'float_array')
            + prm('fragment', 'skyHorizon', '0.26 0.34 0.42 1', 'float_array')
            + prm('fragment', 'skyZenith', '0.08 0.16 0.32 1', 'float_array')
            + prm('fragment', 'bumpMap', 'model://yosemite_water/materials/textures/river_normal.png', 'texture')
            + '</plugin>')


def write_world(w):
    wx = w['weather']
    elev = w['z0']
    # ERA5 is site temperature/pressure; SDF <atmosphere> wants sea-level reference values
    t_site = wx['temperature_c'] + 273.15
    t_sea = t_site + 0.0065 * elev
    p_site = wx['surface_pressure_hpa'] * 100
    p_sea = p_site * (t_sea / t_site) ** (9.80665 / (287.053 * 0.0065))
    rho = p_site / (287.053 * t_site)
    # wind: ERA5 afternoon mean, toward-vector rotated from ENU into the UTM-grid world frame
    ue, vn_ = wx['wind_toward_enu']
    a = math.radians(-w['convergence_deg'])
    wxw, wyw = ue * math.cos(a) - vn_ * math.sin(a), ue * math.sin(a) + vn_ * math.cos(a)
    # WindEffects: F = k * m_link * (v_wind - v_link). Calibrate k so the rig chassis feels the
    # quadratic drag 0.5 rho Cd A v^2 at the ERA5 gust speed (Cd 1.05, frontal area 0.04 m^2).
    vg = max(wx['wind_gust_ms'], 1.0)
    k_wind = 0.5 * rho * 1.05 * 0.04 * vg ** 2 / (9.0 * vg)
    gust_pct = max(0.05, min(0.6, (wx['wind_gust_ms'] - wx['wind_speed_ms']) / max(wx['wind_speed_ms'], 0.5)))
    # sun for the NAIP acquisition day at 15:00 PDT (22:00 UTC)
    import datetime
    d = datetime.datetime.strptime(w['naip_date'] + ' 22:00', '%Y-%m-%d %H:%M')
    az, el = solar_position(w['lat'], w['lon'], d)
    az_w = math.radians(az + w['convergence_deg'])          # grid azimuth
    sx, sy, sz = math.sin(az_w) * math.cos(math.radians(el)), math.cos(az_w) * math.cos(math.radians(el)), math.sin(math.radians(el))
    L = []
    L.append('<?xml version="1.0"?>')
    L.append('<!-- GENERATED by scripts/yosemite_real/fetch_yosemite_terrain.py: do not edit by hand.\n'
             f'     1:1 Yosemite Valley, origin {w["lat"]:.6f}, {w["lon"]:.6f} (NAD83 UTM 11N grid, X east, Y north),\n'
             f'     world z = 0 at {elev:.0f} m NAVD88. USGS 3DEP 1 m lidar DTM, USDA NAIP {w["naip_date"]},\n'
             f'     ERA5-Land weather {wx["period"]}. -->')
    L.append('<sdf version="1.11">')
    L.append('<world name="yosemite_real">')
    L.append(gui_xml(w))
    L.append('''  <!-- 2 ms step at 500 Hz. DART is the gz-sim 10 default; the <ode> block documents the
       quickstep settings requested but no ODE engine exists in gz-physics 9 (it is ignored). -->
  <physics name="yosemite_2ms" type="dart">
    <max_step_size>0.002</max_step_size>
    <real_time_factor>1.0</real_time_factor>
    <real_time_update_rate>500</real_time_update_rate>
    <dart>
      <collision_detector>ode</collision_detector>
      <solver><solver_type>pgs</solver_type></solver>
    </dart>
    <ode><solver><type>quick</type><iters>30</iters><sor>1.3</sor></solver>
      <constraints><cfm>0</cfm><erp>0.2</erp><contact_max_correcting_vel>10</contact_max_correcting_vel>
      <contact_surface_layer>0.001</contact_surface_layer></constraints></ode>
  </physics>
  <gravity>0 0 -9.80665</gravity>''')
    L.append(f'''  <spherical_coordinates>
    <surface_model>EARTH_WGS84</surface_model>
    <world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>{w["lat"]:.8f}</latitude_deg>
    <longitude_deg>{w["lon"]:.8f}</longitude_deg>
    <elevation>{elev:.1f}</elevation>
    <!-- world X/Y follow the UTM grid; grid north is {w["convergence_deg"]:.3f} deg from true north here -->
    <heading_deg>{-w["convergence_deg"]:.4f}</heading_deg>
  </spherical_coordinates>
  <!-- ERA5-Land {wx["period"]}: {wx["temperature_c"]} C, {wx["relative_humidity"]} % RH,
       {wx["surface_pressure_hpa"]} hPa at the site (sea-level equivalents below). -->
  <atmosphere type="adiabatic">
    <temperature>{t_sea:.2f}</temperature>
    <pressure>{p_sea:.0f}</pressure>
    <temperature_gradient>-0.0065</temperature_gradient>
  </atmosphere>
  <!-- afternoon valley wind: mean {wx["wind_speed_ms"]} m/s from {wx["wind_from_deg"]} deg, gusts {wx["wind_gust_ms"]} m/s -->
  <wind><linear_velocity>{wxw:.3f} {wyw:.3f} 0</linear_velocity></wind>''')
    L.append('''  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
  <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
  <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>''')
    L.append(f'''  <!-- Valley gusts. Acts on links with <enable_wind> (the launch file enables the rig chassis).
       k = {k_wind:.4f} 1/s matches quadratic drag at the ERA5 gust speed. -->
  <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
    <force_approximation_scaling_factor>{k_wind:.5f}</force_approximation_scaling_factor>
    <horizontal>
      <magnitude>
        <time_for_rise>8</time_for_rise>
        <sin><amplitude_percent>{gust_pct:.3f}</amplitude_percent><period>45</period></sin>
        <noise type="gaussian"><mean>0</mean><stddev>{0.15 * wx["wind_gust_ms"]:.3f}</stddev></noise>
      </magnitude>
      <direction>
        <time_for_rise>20</time_for_rise>
        <sin><amplitude>12</amplitude><period>90</period></sin>
        <noise type="gaussian"><mean>0</mean><stddev>4</stddev></noise>
      </direction>
    </horizontal>
    <vertical><noise type="gaussian"><mean>0</mean><stddev>0.15</stddev></noise></vertical>
  </plugin>''')
    zm = w['zone_meta']
    # add-ons may extend the TerrainZones plugin: models/yosemite_real/<name>/terrainzones_params.xml
    extra_tz = '\n'.join(fp.read_text().rstrip() for fp in sorted(MODELS.glob('*/terrainzones_params.xml')))
    mats = '\n'.join(f'    <surface id="{m[0]}" name="{m[1]}" crr="{m[9]}" c_visc="{m[10]}" c_vert="{m[11]}" sink="{m[8]}" mu="{m[2]}"/>'
                     for m in MATERIALS)
    L.append(f'''  <!-- Per-wheel soft-soil forces (rolling resistance, mud drag, sponge damping) from the
       1 m surface-class raster; publishes the surface under each wheel on /terrain/surface. -->
  <plugin filename="swerve-terrain-zones-system" name="swerve_sim_env::TerrainZones">
    <model_name>swerve_rig</model_name>
    <link_suffix>_wheel</link_suffix>
    <wheel_radius>0.075</wheel_radius>
    <contact_band>0.04</contact_band>
    <class_map>model://yosemite_terrain/zones/classes.u8</class_map>
    <ground_z>model://yosemite_terrain/zones/ground_z.f32</ground_z>
    <river_depth_map>model://yosemite_terrain/zones/river_depth_cm.u8</river_depth_map>
    <river_u_map>model://yosemite_terrain/zones/river_u_2cms.i8</river_u_map>
    <river_v_map>model://yosemite_terrain/zones/river_v_2cms.i8</river_v_map>
    <origin_x>{zm["origin_x"]}</origin_x>
    <origin_y>{zm["origin_y"]}</origin_y>
    <resolution>{zm["res"]}</resolution>
    <width>{zm["width"]}</width>
    <height>{zm["height"]}</height>
    <topic>/terrain/surface</topic>
{mats}
{extra_tz}
  </plugin>''')
    L.append(f'''  <scene>
    <ambient>0.42 0.44 0.48 1</ambient>
    <background>0.58 0.72 0.90 1</background>
    <sky></sky>
    <shadows>true</shadows>
    <grid>false</grid>
  </scene>
  <!-- sun on {w["naip_date"]} 15:00 PDT: azimuth {az:.1f}, elevation {el:.1f} deg -->
  <light type="directional" name="sun">
    <cast_shadows>true</cast_shadows>
    <pose>0 0 500 0 0 0</pose>
    <diffuse>1.0 0.96 0.88 1</diffuse>
    <specular>0.25 0.25 0.25 1</specular>
    <intensity>1.2</intensity>
    <direction>{-sx:.4f} {-sy:.4f} {-sz:.4f}</direction>
  </light>''')
    # terrain: visual tiles + per-material collisions
    L.append('  <model name="yosemite_terrain"><static>true</static><link name="ground">')
    for t in w['vis_tiles']:
        L.append(f'    <visual name="{t}"><cast_shadows>false</cast_shadows>{mesh(f"model://yosemite_terrain/meshes/{t}.obj")}'
                 f'{pbr(f"model://yosemite_terrain/materials/textures/{t}_albedo.jpg", f"model://yosemite_terrain/materials/textures/{t}_normal.png")}</visual>')
    tx = 'model://yosemite_terrain/materials/textures/'
    for t, nm, v_ in w.get('near_tiles', []):
        L.append(f'    <visual name="{t}"><cast_shadows>false</cast_shadows>{mesh(f"model://yosemite_terrain/meshes/{t}.obj")}'
                 '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
                 f'<pbr><metal><albedo_map>{tx}near_{nm}_{v_}_albedo.jpg</albedo_map>'
                 f'<normal_map>{tx}near_{nm}_normal.png</normal_map>'
                 f'<roughness_map>{tx}near_{nm}_roughness.jpg</roughness_map><roughness>1.0</roughness>'
                 '<metalness>0</metalness></metal></pbr></material></visual>')
    for nm, c, ntri in w['col_meshes']:
        L.append(f'    <collision name="{nm}"><!-- {ntri} tris -->{mesh(f"model://yosemite_terrain/meshes/col_{nm}.obj")}{surface_xml(mat(c))}</collision>')
    L.append('  </link></model>')
    # river surface
    L.append('  <model name="merced_river_surface"><static>true</static><link name="water">'
             f'<visual name="surface"><cast_shadows>false</cast_shadows>{mesh("model://yosemite_water/meshes/river.obj")}'
             '<material><ambient>0.10 0.20 0.22 1</ambient><diffuse>0.12 0.26 0.28 1</diffuse></material>'
             + river_shader(sx, sy, sz) +
             '</visual></link></model>')
    # backdrop
    gm = dict(zip(MAT_KEYS, (99, 'backdrop', 0.6, 0.05, 1e6, 200, 0.0, 0.8, 0.0, 0.05, 0, 0, None)))
    L.append('  <model name="yosemite_backdrop"><static>true</static><link name="valley">')
    for a_ in range(2):
        for b_ in range(3):
            L.append(f'    <visual name="backdrop_{a_}_{b_}">{mesh(f"model://yosemite_backdrop/meshes/backdrop_{a_}_{b_}.obj")}'
                     f'{pbr(f"model://yosemite_backdrop/materials/textures/backdrop_{a_}_{b_}_albedo.jpg", rough=0.98)}</visual>')
    L.append(f'    <collision name="rim">{mesh("model://yosemite_backdrop/meshes/backdrop_collision.obj")}{surface_xml(gm)}</collision>')
    L.append('  </link></model>')
    # optional add-on assets: every models/yosemite_real/<name>/world_fragment.sdf is spliced in.
    # A fragment whose first line is  <!-- replaces: yosemite_trees, yosemite_boulders -->
    # switches the named built-in models off.
    frags, replaced = [], set()
    for fp in sorted(MODELS.glob('*/world_fragment.sdf')):
        txt = fp.read_text()
        first = txt.lstrip().splitlines()[0] if txt.strip() else ''
        if first.startswith('<!-- replaces:'):
            replaced |= {x.strip() for x in first[len('<!-- replaces:'):].rstrip('->').split(',') if x.strip()}
        frags.append((fp.parent.name, txt))
    if (MODELS / 'yosemite_horizon' / 'meshes').is_dir():
        L.append('  <model name="yosemite_horizon"><static>true</static><link name="sierra">')
        for t in sorted(p_.stem for p_ in (MODELS / 'yosemite_horizon' / 'meshes').glob('horizon_*.obj')):
            L.append(f'    <visual name="{t}"><cast_shadows>false</cast_shadows>{mesh(f"model://yosemite_horizon/meshes/{t}.obj")}'
                     f'{pbr("model://yosemite_horizon/materials/textures/horizon_albedo.jpg", rough=0.98)}</visual>')
        L.append('  </link></model>')
    # trees: foliage has NO collision; trunks merged into one collision mesh
    if 'yosemite_trees' not in replaced:
        tiles = json.loads((MODELS / 'yosemite_trees' / 'tiles.json').read_text())
        bark = dict(zip(MAT_KEYS, (98, 'bark', 0.8, 0.0, 1e7, 100, 0.0, 0.8, 0.0, 0, 0, 0, None)))
        L.append('  <model name="yosemite_trees"><static>true</static><link name="trees">')
        for t in tiles:
            L.append(f'    <visual name="{t}">{mesh(f"model://yosemite_trees/meshes/{t}.obj")}</visual>')
        L.append(f'    <collision name="trunks">{mesh("model://yosemite_trees/meshes/trunks_collision.obj")}{surface_xml(bark)}</collision>')
        L.append('  </link></model>')
    if 'yosemite_boulders' not in replaced:
        tiles = json.loads((MODELS / 'yosemite_boulders' / 'tiles.json').read_text())
        L.append('  <model name="yosemite_boulders"><static>true</static><link name="rocks">')
        for t in tiles:
            L.append(f'    <visual name="{t}">{mesh(f"model://yosemite_boulders/meshes/{t}.obj")}'
                     f'{pbr("model://yosemite_boulders/materials/textures/granite_albedo.jpg", rough=0.85)}</visual>')
        L.append(f'    <collision name="boulders">{mesh("model://yosemite_boulders/meshes/boulders_collision.obj")}{surface_xml(mat(MAT["granite"]))}</collision>')
        L.append('  </link></model>')
    for name, txt in frags:
        L.append(f'  <!-- ===== add-on: models/yosemite_real/{name}/world_fragment.sdf ===== -->')
        L.append(txt.rstrip())
    L.append('</world>')
    L.append('</sdf>')
    WORLDS.mkdir(parents=True, exist_ok=True)
    (WORLDS / 'yosemite.sdf').write_text('\n'.join(L) + '\n')
    for m_ in ('yosemite_terrain', 'yosemite_water', 'yosemite_backdrop', 'yosemite_trees', 'yosemite_boulders'):
        (MODELS / m_ / 'model.config').write_text(
            f'<?xml version="1.0"?>\n<model><name>{m_}</name><version>1.0</version><sdf version="1.11">model.sdf</sdf>'
            f'<description>Generated asset of the 1:1 Yosemite Valley world (see fetch_yosemite_terrain.py).</description></model>\n')
    log('  wrote', WORLDS / 'yosemite.sdf', f'(sun az {az:.0f} el {el:.0f}, wind {wx["wind_speed_ms"]} m/s, k {k_wind:.4f})')


def write_configs(w):
    import yaml
    CONFIG.mkdir(parents=True, exist_ok=True)
    spawns = w['spawns']
    worlds = {'yosemite': dict(
        sdf='worlds/yosemite_real/yosemite.sdf', world_name='yosemite_real',
        spawn=dict(spawns['meadow']), spawns=spawns,
        bridge='config/yosemite_real/bridge.yaml',
        description="1:1 Yosemite Valley (Cook's/Leidig Meadow, Merced River, Sentinel Rock talus), "
                    "USGS 3DEP 1 m lidar + NAIP; per-material contact physics, ERA5 wind",
        wind_links=['base_link'],
        extra_nodes=[])}
    (CONFIG / 'worlds.yaml').write_text(
        '# Suite A registry read by launch/sim.launch.py. GENERATED by fetch_yosemite_terrain.py.\n'
        '# spawn:=<name> picks one of "spawns" (a roomy flat spot on each surface).\n'
        + yaml.safe_dump(worlds, sort_keys=False))
    surf = {'materials': [{k: (list(v) if isinstance(v, tuple) else v) for k, v in mat(i).items() if k != 'colour'}
                          for i in range(len(MATERIALS))],
            'notes': ['mu/mu2/slip are applied by gz-physics dartsim (effective mu = min of both surfaces).',
                      'kp/kd/soft_cfm/soft_erp are written to SDF but ignored by Gazebo 10 DART/Bullet.',
                      'sink: collision surface offset below the visual surface (m).',
                      'crr/c_visc/c_vert: per-wheel forces applied by the TerrainZones system.'],
            'weather': w['weather'],
            'class_fractions': json.loads((RAW / 'meta.json').read_text()).get('class_fractions')}
    (CONFIG / 'surfaces.yaml').write_text('# GENERATED by fetch_yosemite_terrain.py\n' + yaml.safe_dump(surf, sort_keys=False))
    common = [
        ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
        ('/imu', '/imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', 'GZ_TO_ROS'),
        ('/ground_truth/odom', '/ground_truth/odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
        ('/camera/image_raw', '/camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image', 'GZ_TO_ROS'),
        ('/camera/camera_info', '/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', 'GZ_TO_ROS'),
        ('/terrain/surface', '/terrain/surface', 'std_msgs/msg/String', 'gz.msgs.StringMsg', 'GZ_TO_ROS'),
        ('/terrain/wheels', '/terrain/wheels', 'std_msgs/msg/String', 'gz.msgs.StringMsg', 'GZ_TO_ROS'),
        ('/terrain/effects', '/terrain/effects', 'std_msgs/msg/String', 'gz.msgs.StringMsg', 'GZ_TO_ROS'),
    ] + [(f'/contact/{p}', f'/contact/{p}', 'ros_gz_interfaces/msg/Contacts', 'gz.msgs.Contacts', 'GZ_TO_ROS')
         for p in ('body', 'fl', 'fr', 'rl', 'rr')]
    lines = ['# ros_gz_bridge for Suite A (yosemite_real). GENERATED by fetch_yosemite_terrain.py']
    for r, g, rt, gt, dr in common:
        lazy = ', lazy: true' if 'camera' in r else ''
        lines.append(f'- {{ros_topic_name: {r}, gz_topic_name: {g}, ros_type_name: {rt}, gz_type_name: {gt}, direction: {dr}{lazy}}}')
    (CONFIG / 'bridge.yaml').write_text('\n'.join(lines) + '\n')
    log('  wrote configs: worlds.yaml (spawns ' + ', '.join(spawns) + '), surfaces.yaml, bridge.yaml')


# ------------------------------------------------------------------------------------
# Stage: preview
# ------------------------------------------------------------------------------------
def stage_preview():
    from PIL import ImageDraw, ImageFont
    MEDIA.mkdir(parents=True, exist_ok=True)
    meta = json.loads((RAW / 'meta.json').read_text())
    naip = np.load(RAW / 'naip_core.npy')
    cls = np.load(RAW / 'classes.npy')
    dem = np.load(RAW / 'dem_core.npy').astype(np.float32)
    objs = json.loads((RAW / 'objects.json').read_text())
    H, W = cls.shape
    rgb = cv2.resize(naip[..., :3], (W, H), interpolation=cv2.INTER_AREA)
    cir = cv2.resize(naip[..., [3, 0, 1]], (W, H), interpolation=cv2.INTER_AREA)
    gy, gx = np.gradient(dem)
    slope = np.arctan(np.hypot(gx, gy))
    aspect = np.arctan2(-gx, gy)
    hs = np.sin(np.radians(40)) * np.cos(slope) + np.cos(np.radians(40)) * np.sin(slope) * np.cos(np.radians(315) - aspect)
    hs = np.clip(hs * 255, 0, 255).astype(np.uint8)
    pal = np.array([m[-1] for m in MATERIALS], np.uint8)
    cimg = (0.75 * pal[cls] + 0.25 * hs[..., None]).astype(np.uint8)
    obj = rgb.copy()
    for t in objs['trees']:
        cv2.circle(obj, (int(t['col']), int(t['row'])), max(1, int(t['r'])), (255, 60, 60) if t['kind'] == 'oak' else (255, 230, 0), 1)
    for b in objs['boulders']:
        cv2.circle(obj, (int(b['col']), int(b['row'])), max(1, int(b['r'])), (255, 0, 255), 1)
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 26)
        small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 19)
    except OSError:
        font = small = ImageFont.load_default()
    panels = [('NAIP true colour (' + meta['naip_date'] + ')', rgb), ('NAIP colour-infrared', cir),
              ('3DEP 1 m lidar hillshade', np.dstack([hs] * 3)), ('Surface classes', cimg),
              ('Trees (yellow/red) & lidar boulders (magenta)', obj)]
    S = 600
    canvas = Image.new('RGB', (3 * S + 40, 2 * S + 150), (250, 250, 248))
    dr = ImageDraw.Draw(canvas)
    dr.text((20, 12), f'Yosemite Valley 1:1 core, {SITE["core_size"][0]:.0f} x {SITE["core_size"][1]:.0f} m, '
                      f'centre {meta["origin_ll"][0]:.5f}, {meta["origin_ll"][1]:.5f}', fill=(20, 20, 20), font=font)
    for k, (title, im) in enumerate(panels):
        x, y = 10 + (k % 3) * (S + 10), 60 + (k // 3) * (S + 40)
        canvas.paste(Image.fromarray(im).resize((S, S), Image.LANCZOS), (x, y + 26))
        dr.text((x, y), title, fill=(30, 30, 30), font=small)
    # legend in the 6th slot
    x, y = 10 + 2 * (S + 10), 60 + S + 40
    fr = meta.get('class_fractions', {})
    dr.text((x, y), 'Surface        mu   slip  sink  area', fill=(30, 30, 30), font=small)
    for k, m in enumerate(MATERIALS):
        yy = y + 34 + k * 30
        dr.rectangle([x, yy, x + 22, yy + 22], fill=tuple(m[-1]))
        dr.text((x + 30, yy), f'{m[1]:<12} {m[2]:.2f} {m[3]:.2f} {m[8] * 100:.1f}cm {100 * fr.get(m[1], 0):4.1f}%',
                fill=(30, 30, 30), font=small)
    dr.text((x, y + 34 + 8 * 30 + 10), f'{len(objs["trees"])} trees, {len(objs["boulders"])} boulders',
            fill=(30, 30, 30), font=small)
    dr.text((20, 2 * S + 120), 'Sources: USGS 3DEP (public domain), USDA NAIP via USGS TNM (public domain), '
                               'ERA5-Land via Open-Meteo (CC-BY 4.0)', fill=(90, 90, 90), font=small)
    canvas.save(MEDIA / 'yosemite_data_panels.png')
    back = np.load(RAW / 'naip_back.npy')[..., :3]
    bimg = Image.fromarray(back).resize((1600, int(1600 * back.shape[0] / back.shape[1])), Image.LANCZOS)
    d2 = ImageDraw.Draw(bimg)
    sx = 1600 / SITE['back_size'][0]
    cx, cy = bimg.size[0] / 2, bimg.size[1] / 2
    hw, hh = SITE['core_size'][0] / 2 * sx, SITE['core_size'][1] / 2 * sx
    d2.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], outline=(255, 220, 0), width=3)
    d2.text((cx + hw + 6, cy - hh), '1:1 drivable core', fill=(255, 230, 0), font=small)
    bimg.save(MEDIA / 'yosemite_backdrop_satellite.jpg', quality=90)
    log('  previews in', MEDIA)


# ------------------------------------------------------------------------------------
# main
# ------------------------------------------------------------------------------------
def stage_world():
    """Rewrite yosemite.sdf + configs only (fast): splices add-on fragments, no mesh rebuild."""
    w = json.loads((RAW / 'world_build.json').read_text())
    write_world(w)
    write_configs(w)


STAGES = {'classify': stage_classify, 'build': stage_build, 'preview': stage_preview, 'world': stage_world}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', default='all', choices=['all', 'fetch', 'classify', 'build', 'world', 'preview'])
    args = ap.parse_args()
    order = ['fetch', 'classify', 'build', 'preview'] if args.stage == 'all' else [args.stage]
    for s in order:
        t = time.time()
        log(f'=== {s} ===')
        STAGES[s]()
        log(f'=== {s} done in {time.time() - t:.0f} s ===')


STAGES['fetch'] = stage_fetch

if __name__ == '__main__':
    main()
