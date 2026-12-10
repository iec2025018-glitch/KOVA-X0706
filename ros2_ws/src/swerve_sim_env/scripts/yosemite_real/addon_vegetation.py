#!/usr/bin/env python3
"""Yosemite add-on: real vegetation (trees, shrubs, grass, sedges, bracken) from photo atlases.

  python3 -I addon_vegetation.py [--fetch-only] [--offline]

Writes models/yosemite_real/yosemite_vegetation/ (see ADDON_GUIDE.md, section "yosemite_vegetation").

* Downloads CC0 photo-scanned plant sprites (Poly Haven, ambientCG) into a fresh cache directory
  ($YOS_VEG_DL or ~/.cache/swerve_sim_env/yosemite_veg_dl). Downloads are treated as data only:
  images are decoded with PIL, zip members are read into memory; nothing from them is executed.
* Composes four alpha-tested atlases from the real leaf/needle/blade photos (trees, shrubs,
  ground cover) plus three bark textures.
* Replaces the built-in flat-coloured trees (same positions, kinds, heights and crown radii from
  objects.json, same trunk collision mesh) with textured trunks and branch-spray cards.
* Places shrubs where NAIP 0.5 m imagery shows small green non-crown patches; grass, sedge and
  bracken by surface class with density modulated by NDVI and distance from the drivable centre.
* Writes veg_density.u8 (1 m, row 0 north, 0..255 stems/brush to push through) + veg_density.json.
Foliage has no collision; only the trunks collide.
"""
import io
import json
import math
import os
import pathlib
import sys
import urllib.request
import zipfile

import cv2
import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fetch_yosemite_terrain as F  # noqa: E402  (no side effects on import)

NAME = 'yosemite_vegetation'
OUT = F.MODELS / NAME
TEX = OUT / 'materials' / 'textures'
MESH = OUT / 'meshes'
DL = pathlib.Path(os.environ.get('YOS_VEG_DL', pathlib.Path.home() / '.cache' / 'swerve_sim_env' / 'yosemite_veg_dl'))
UA = {'User-Agent': 'swerve_sim_env-veg-fetch/1.0'}

# ------------------------------------------------------------------------------------------
# assets (all CC0)
# ------------------------------------------------------------------------------------------
PH_MODELS = {   # Poly Haven model -> (diffuse key, alpha key)
    'shrub_02': ('Diffuse', 'Alpha'),          # lanceolate leaves  -> willow
    'shrub_03': ('Diffuse', 'Alpha'),          # ovate leaves       -> deer brush
    'shrub_04': ('Diffuse', 'Alpha'),          # elliptic leaves    -> manzanita, western azalea
    'fern_02': ('Diffuse', 'Alpha'),           # fern fronds        -> bracken
    'grass_medium_02': ('Diffuse', 'Alpha'),   # single grass blades (green + straw)
}
PH_TEXTURES = {  # Poly Haven texture -> use
    'pine_bark': 'ponderosa pine bark (orange plates)',
    'japanese_cedar_bark': 'incense cedar bark (fibrous, red-brown)',
    'jolcham_oak_bark_01': 'California black oak bark (dark, furrowed)',
}
ACG = {  # ambientCG atlas -> use
    'PineNeedles001': 'pine needle fascicles -> ponderosa needle tufts',
    'LeafSet019': 'flat scale-leaf sprays -> incense cedar',
    'LeafSet016': 'lobed oak leaves -> California black oak',
    'Foliage001': 'long blades -> sedge / grass',
    'Foliage002': 'grass panicles (seed heads) -> dry meadow grass',
    'Foliage006': 'grass blades -> meadow grass',
}


def http(url, path):
    if path.exists() and path.stat().st_size > 0:
        return path
    req = urllib.request.Request(url, headers=UA)
    data = urllib.request.urlopen(req, timeout=180).read()
    path.write_bytes(data)
    return path


def ph_json(kind, asset):
    p = DL / 'polyhaven' / f'{kind}_{asset}.json'
    p.parent.mkdir(parents=True, exist_ok=True)
    http(f'https://api.polyhaven.com/{kind}/{asset}', p)
    return json.loads(p.read_text())


def fetch():
    DL.mkdir(parents=True, exist_ok=True)
    meta = {}
    for a, (kd, ka) in PH_MODELS.items():
        info, files = ph_json('info', a), ph_json('files', a)
        d = DL / 'polyhaven' / a
        d.mkdir(parents=True, exist_ok=True)
        http(files[kd]['2k']['jpg']['url'], d / 'diff.jpg')
        http(files[ka]['2k']['jpg']['url'], d / 'alpha.jpg')
        meta[a] = dict(src='Poly Haven', url=f'https://polyhaven.com/a/{a}', name=info.get('name', a),
                       authors=info.get('authors', {}), license='CC0 1.0')
    for t in PH_TEXTURES:
        info, files = ph_json('info', t), ph_json('files', t)
        d = DL / 'polyhaven' / t
        d.mkdir(parents=True, exist_ok=True)
        http(files['Diffuse']['1k']['jpg']['url'], d / 'diff.jpg')
        http(files['nor_gl']['1k']['jpg']['url'], d / 'nor_gl.jpg')
        meta[t] = dict(src='Poly Haven', url=f'https://polyhaven.com/a/{t}', name=info.get('name', t),
                       authors=info.get('authors', {}), license='CC0 1.0')
    for a in ACG:
        d = DL / 'ambientcg' / a
        d.mkdir(parents=True, exist_ok=True)
        if not (d / 'color.png').exists():
            z = zipfile.ZipFile(io.BytesIO(urllib.request.urlopen(urllib.request.Request(
                f'https://ambientcg.com/get?file={a}_2K-PNG.zip', headers=UA), timeout=300).read()))
            for n in z.namelist():                       # read members into memory; no extraction
                base = pathlib.PurePosixPath(n).name.lower()
                if base.endswith('_color.png'):
                    (d / 'color.png').write_bytes(z.read(n))
                elif base.endswith('_opacity.png'):
                    (d / 'opacity.png').write_bytes(z.read(n))
        meta[a] = dict(src='ambientCG', url=f'https://ambientcg.com/view?id={a}', name=a,
                       authors={'Lennart Demes (ambientCG)': 'All'}, license='CC0 1.0')
    (DL / 'assets.json').write_text(json.dumps(meta, indent=1))
    return meta


# ------------------------------------------------------------------------------------------
# sprite handling (all float32 RGBA in 0..1, straight alpha)
# ------------------------------------------------------------------------------------------
def load_rgba(color, alpha):
    c = np.asarray(Image.open(color).convert('RGB'), np.float32) / 255
    a = np.asarray(Image.open(alpha).convert('L'), np.float32) / 255
    if a.shape != c.shape[:2]:
        a = cv2.resize(a, (c.shape[1], c.shape[0]), interpolation=cv2.INTER_LINEAR)
    return np.dstack([c, a])


def sprites(rgba, min_px=400, max_frac=0.2, max_fill=0.8):
    """Cut an atlas into its separate plant parts (leaves, blades, fronds...).
    Rectangular fully-opaque regions (bark/trunk texture islands) are rejected."""
    a = (rgba[..., 3] > 0.25).astype(np.uint8)
    a = cv2.dilate(a, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(a, 8)
    H, W = a.shape
    out = []
    for i in range(1, n):
        x, y, w, h, area = st[i]
        if area < min_px or w * h > max_frac * H * W:
            continue
        sub = rgba[y:y + h, x:x + w].copy()
        sub[..., 3] *= (lab[y:y + h, x:x + w] == i)
        fill = (sub[..., 3] > 0.5).mean()
        if fill > max_fill:
            continue
        out.append(sub)
    return out


def orient(sp, base):
    """Rotate a sprite so that its base points down (base in 'bottom','top','left','right')."""
    k = {'bottom': 0, 'right': 3, 'top': 2, 'left': 1}[base]   # np.rot90 counter-clockwise turns
    return np.rot90(sp, k).copy()


def paste(canvas, sp, base_xy, angle_deg, length_px, width_scale=1.0, tint=None, shade=1.0):
    """Paste sprite (base at bottom-centre, tip at top) so its base lands at base_xy and it
    points in direction angle_deg (0 = up, +90 = right), scaled to length_px."""
    h, w = sp.shape[:2]
    s = length_px / h
    img = sp.copy()
    if tint is not None:
        lum = (img[..., :3] @ np.array([0.3, 0.55, 0.15], np.float32))[..., None]
        t = np.asarray(tint[0], np.float32)
        img[..., :3] = img[..., :3] * (1 - tint[1]) + lum * t * 2.2 * tint[1]
    img[..., :3] *= shade
    pm = img.copy()
    pm[..., :3] *= pm[..., 3:4]                                  # premultiply
    th = math.radians(angle_deg)
    c, sn = math.cos(th), math.sin(th)
    # sprite coords (u right, v down) -> canvas: base (w/2, h) -> base_xy; up (-v) -> dir
    sx, sy = s * width_scale, s
    M = np.array([[c * sx, -sn * sy, 0.0], [sn * sx, c * sy, 0.0]], np.float32)
    M[:, 2] = np.array(base_xy, np.float32) - M[:, :2] @ np.array([w / 2, h], np.float32)
    Hc, Wc = canvas.shape[:2]
    corners = np.array([[0, 0, 1], [w, 0, 1], [0, h, 1], [w, h, 1]], np.float32) @ M.T
    bx0, by0 = (max(0, int(math.floor(v))) for v in corners.min(0))
    bx1, by1 = min(Wc, int(math.ceil(corners[:, 0].max())) + 1), min(Hc, int(math.ceil(corners[:, 1].max())) + 1)
    if bx1 <= bx0 or by1 <= by0:
        return
    M[:, 2] -= (bx0, by0)
    warped = cv2.warpAffine(pm, M, (bx1 - bx0, by1 - by0), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                            borderValue=0)
    a = warped[..., 3:4]
    dst = canvas[by0:by1, bx0:bx1]
    dst[..., :3] = warped[..., :3] + dst[..., :3] * (1 - a)
    dst[..., 3:4] = a + dst[..., 3:4] * (1 - a)


def stem(canvas, pts, width, colour, rng):
    """Draw a woody stem/twig polyline (premultiplied canvas)."""
    Hc, Wc = canvas.shape[:2]
    layer = np.zeros((Hc, Wc), np.float32)
    col = np.zeros((Hc, Wc, 3), np.float32)
    pts = np.asarray(pts, np.float32)
    for k in range(len(pts) - 1):
        wk = max(1, int(round(width * (1 - 0.6 * k / max(1, len(pts) - 1)))))
        p0, p1 = tuple(int(v) for v in pts[k]), tuple(int(v) for v in pts[k + 1])
        cv2.line(layer, p0, p1, 1.0, wk, cv2.LINE_AA)
        shade = np.asarray(colour, np.float32) * rng.uniform(0.85, 1.1)
        cv2.line(col, p0, p1, tuple(float(x) for x in shade), wk, cv2.LINE_AA)
    a = layer[..., None]
    canvas[..., :3] = col * a + canvas[..., :3] * (1 - a)
    canvas[..., 3:4] = a + canvas[..., 3:4] * (1 - a)


def finish(canvas):
    """Premultiplied canvas -> straight RGBA uint8 with colour bled into transparent texels
    (no dark fringes when mip-mapped / alpha-tested)."""
    a = canvas[..., 3]
    rgb = canvas[..., :3] / np.maximum(a[..., None], 1e-4)
    fill = rgb * (a[..., None] > 0.02)
    w = (a > 0.02).astype(np.float32)
    acc, wacc = np.zeros_like(fill), np.zeros_like(w)
    for s in (2, 6, 18, 60):
        acc += cv2.GaussianBlur(fill * w[..., None], (0, 0), s)
        wacc += cv2.GaussianBlur(w, (0, 0), s)
    bled = acc / np.maximum(wacc[..., None], 1e-5)
    out = np.where(a[..., None] > 0.02, rgb, bled)
    # thin parts vanish in the mip chain of an alpha-tested texture: sharpen coverage a little
    a2 = np.clip((a - 0.5) * 1.4 + 0.5, 0, 1)
    return (np.clip(np.dstack([out, a2]), 0, 1) * 255 + 0.5).astype(np.uint8)


def taper(sub, m=10):
    """Fade alpha to zero at a region border (no hard clipped edges, no bleeding into neighbours)."""
    H, W = sub.shape[:2]
    ry = np.clip(np.minimum(np.arange(H), H - 1 - np.arange(H)) / m, 0, 1)
    rx = np.clip(np.minimum(np.arange(W), W - 1 - np.arange(W)) / m, 0, 1)
    sub *= (ry[:, None] * rx[None, :])[..., None]


def srgb(c):
    return np.asarray(c, np.float32) / 255


# ------------------------------------------------------------------------------------------
# atlases
# ------------------------------------------------------------------------------------------
REG = {  # atlas regions in UV (u0, v0, u1, v1), v up (OBJ convention)
    'pine': (0.0, 0.5, 1.0, 1.0), 'cedar': (0.0, 0.0, 0.5, 0.5), 'oak': (0.5, 0.0, 1.0, 0.5),
    'manzanita': (0.0, 0.5, 0.5, 1.0), 'deerbrush': (0.5, 0.5, 1.0, 1.0),
    'willow': (0.0, 0.0, 0.5, 0.5), 'azalea': (0.5, 0.0, 1.0, 0.5),
    'grass_dry': (0.0, 0.5, 0.5, 1.0), 'grass_green': (0.5, 0.5, 1.0, 1.0),
    'sedge': (0.0, 0.0, 0.5, 0.5), 'fern0': (0.5, 0.0, 2 / 3, 0.5), 'fern1': (2 / 3, 0.0, 5 / 6, 0.5),
    'fern2': (5 / 6, 0.0, 1.0, 0.5),
    # wetland atlas (1024 x 2048): tall narrow cards, width = height / 2
    'cattail': (0.0, 0.0, 0.5, 1.0), 'rush': (0.5, 0.0, 1.0, 1.0),
}


def region_px(key, N=2048, Hpx=None):
    u0, v0, u1, v1 = REG[key]
    Hpx = Hpx or N
    return int(u0 * N), int((1 - v1) * Hpx), int(u1 * N), int((1 - v0) * Hpx)   # x0, y0, x1, y1


def build_atlases(rng):
    TEX.mkdir(parents=True, exist_ok=True)
    acg = lambda a: load_rgba(DL / 'ambientcg' / a / 'color.png', DL / 'ambientcg' / a / 'opacity.png')
    ph = lambda a: load_rgba(DL / 'polyhaven' / a / 'diff.jpg', DL / 'polyhaven' / a / 'alpha.jpg')
    needles = [orient(s, 'left') for s in sprites(acg('PineNeedles001'))]
    sprays = [orient(s, 'right') for s in sprites(acg('LeafSet019'), max_frac=0.45)]
    oakl = [orient(s, 'bottom') for s in sprites(acg('LeafSet016'))]
    thin = lambda ss: [orient(s, 'bottom') for s in ss if s.shape[0] > 4 * s.shape[1]]
    blades = thin(sprites(acg('Foliage001')))
    blades6 = thin(sprites(acg('Foliage006')))
    panicles = thin(sprites(acg('Foliage002')))
    straw = thin(sprites(ph('grass_medium_02')))
    willow = [orient(s, 'bottom') for s in sprites(ph('shrub_02'))]
    leafy = lambda ss, lo, hi: [orient(s, 'bottom') for s in ss if lo < s.shape[0] / s.shape[1] < hi]
    ovate = leafy(sprites(ph('shrub_03')), 0.6, 2.2)
    ellip = leafy(sprites(ph('shrub_04')), 0.8, 3.5)
    willow = leafy(willow, 2.0, 30)
    fronds = sorted((orient(s, 'bottom') for s in sprites(ph('fern_02'), min_px=3000)),
                    key=lambda s: -s.shape[0])
    print(f'  sprites: needles {len(needles)} sprays {len(sprays)} oak {len(oakl)} blades {len(blades)}+{len(blades6)}'
          f' panicles {len(panicles)} straw {len(straw)} willow {len(willow)} ovate {len(ovate)} elliptic {len(ellip)}'
          f' fronds {len(fronds)}')
    N = 2048

    # ---------------- trees ----------------
    T = np.zeros((N, N, 4), np.float32)
    # ponderosa branch card: base at left, tip right; long needles in bottle-brush tufts at twig ends
    x0, y0, x1, y1 = region_px('pine')
    sub = T[y0:y1, x0:x1]
    Hh, Ww = sub.shape[:2]
    bark_twig = srgb((92, 62, 42))
    needle_tints = [srgb((70, 105, 45)), srgb((88, 118, 52)), srgb((60, 92, 42))]
    main = [(10, Hh * 0.52)]
    for k in range(1, 9):
        main.append((10 + k * (Ww - 330) / 8, Hh * 0.52 + rng.normal(0, 10) - (k / 8) ** 2 * Hh * 0.06))
    tufts = []
    for k, (px, py) in enumerate(main[2:], 2):
        for side in (-1, 1):
            if rng.random() < 0.1:
                continue
            L = rng.uniform(0.10, 0.2) * Hh
            ang = math.radians(rng.uniform(35, 65))
            tx, ty = px + L * math.cos(ang) * 1.3, py + side * L * math.sin(ang)
            stem(sub, [(px, py), (tx, ty)], 6, bark_twig, rng)
            tufts.append((tx, ty, math.degrees(math.atan2(tx - px, -(ty - py))), rng.uniform(0.85, 1.05)))
        if k >= 4:
            tufts.append((px + rng.normal(0, 20), py + rng.normal(0, 10), 90 + rng.normal(0, 30), 0.8))
    stem(sub, main, 16, bark_twig, rng)
    tufts.append((main[-1][0], main[-1][1], 90.0, 1.2))
    for tx, ty, dirn, sc in tufts:
        for j in range(75):
            sp = needles[rng.integers(len(needles))]
            a = dirn + rng.normal(0, 60)
            L = rng.uniform(0.15, 0.24) * Hh * sc
            paste(sub, sp, (tx + rng.normal(0, 7), ty + rng.normal(0, 7)), a, L, 1.7,
                  tint=(needle_tints[rng.integers(3)], 0.92), shade=rng.uniform(0.7, 1.15))
    taper(sub)
    # incense cedar branch card: flat drooping sprays along a twig, base at left
    x0, y0, x1, y1 = region_px('cedar')
    sub = T[y0:y1, x0:x1]
    Hh, Ww = sub.shape[:2]
    main = [(6 + k * (Ww * 0.6) / 6, Hh * 0.4 + (k / 6) ** 2 * Hh * 0.1) for k in range(7)]
    cedar_t = (srgb((62, 96, 44)), 0.5)
    for k in range(90):
        f = rng.uniform(0.0, 1.0)
        i = min(int(f * 6), 5)
        px = main[i][0] + (f * 6 - i) * (main[i + 1][0] - main[i][0])
        py = main[i][1] + (f * 6 - i) * (main[i + 1][1] - main[i][1])
        L = rng.uniform(0.2, 0.36) * Ww * (1.05 - 0.3 * f)
        paste(sub, sprays[rng.integers(len(sprays))], (px, py), 90 + 18 + rng.normal(0, 32), L, 1.0, tint=cedar_t,
              shade=rng.uniform(0.7, 1.1))
    stem(sub, main, 10, srgb((105, 62, 40)), rng)
    for k in range(30):
        f = rng.uniform(0.3, 1.0)
        px, py = main[min(int(f * 6), 6)]
        paste(sub, sprays[rng.integers(len(sprays))], (px + rng.normal(0, 15), py + rng.normal(0, 15)),
              90 + 10 + rng.normal(0, 40), rng.uniform(0.18, 0.3) * Ww, 1.0, tint=cedar_t, shade=rng.uniform(0.8, 1.15))
    taper(sub)
    # black oak leaf cluster: twigs radiating from the centre, lobed leaves (August: deep green)
    x0, y0, x1, y1 = region_px('oak')
    sub = T[y0:y1, x0:x1]
    Hh, Ww = sub.shape[:2]
    cx, cy = Ww / 2, Hh / 2
    ends = []
    for k in range(9):
        a = math.radians(k * 40 + rng.normal(0, 10))
        L = rng.uniform(0.28, 0.42) * Ww
        ex, ey = cx + L * math.sin(a), cy - L * math.cos(a)
        stem(sub, [(cx, cy), ((cx + ex) / 2 + rng.normal(0, 10), (cy + ey) / 2 + rng.normal(0, 10)), (ex, ey)], 6,
             srgb((70, 60, 50)), rng)
        ends.append((cx, cy, ex, ey, math.degrees(a)))
    for k in range(150):
        sx, sy, ex, ey, a = ends[rng.integers(len(ends))]
        f = rng.uniform(0.3, 1.0)
        px, py = sx + f * (ex - sx), sy + f * (ey - sy)
        paste(sub, oakl[rng.integers(len(oakl))], (px, py), a + rng.normal(0, 50), rng.uniform(0.09, 0.15) * Ww, 1.0,
              tint=(srgb((44, 74, 30)), 0.65), shade=rng.uniform(0.7, 1.1))
    taper(sub)
    Image.fromarray(finish(T)).save(TEX / 'foliage_trees.png', optimize=True)

    # ---------------- shrubs (fan of stems from bottom-centre, leaves along them) ----------------
    S = np.zeros((N, N, 4), np.float32)

    def shrub(key, leaves, n_stems, n_leaves, leaf_len, tint, stem_col, stem_w, spread=62, upright=False):
        x0, y0, x1, y1 = region_px(key)
        sub = S[y0:y1, x0:x1]
        Hh, Ww = sub.shape[:2]
        bx, by = Ww / 2, Hh - 6
        paths = []
        for k in range(n_stems):
            a = rng.uniform(-spread, spread) * (0.5 if upright else 1.0)
            L = rng.uniform(0.6, 0.92) * Hh * (1 - 0.35 * abs(a) / 90)
            pts = [(bx + rng.normal(0, 8), by)]
            for j in range(1, 5):
                f = j / 4
                aa = math.radians(a * (0.6 + 0.6 * f) + rng.normal(0, 8))
                pts.append((pts[-1][0] + L / 4 * math.sin(aa), pts[-1][1] - L / 4 * math.cos(aa)))
            paths.append((pts, a))
            stem(sub, pts, stem_w, stem_col, rng)
        for k in range(n_leaves):
            pts, a = paths[rng.integers(len(paths))]
            f = rng.uniform(0.25, 1.0) ** 0.7
            i = min(int(f * 4), 3)
            t = f * 4 - i
            px = pts[i][0] + t * (pts[i + 1][0] - pts[i][0])
            py = pts[i][1] + t * (pts[i + 1][1] - pts[i][1])
            paste(sub, leaves[rng.integers(len(leaves))], (px, py), a + rng.normal(0, 55),
                  rng.uniform(*leaf_len) * Hh, 1.0, tint=tint, shade=rng.uniform(0.7, 1.12))
        taper(sub)
    # greenleaf manzanita: bright yellow-green leathery leaves held upright, crooked red-mahogany stems
    shrub('manzanita', ellip, 14, 520, (0.05, 0.08), (srgb((110, 140, 70)), 0.75), srgb((120, 40, 26)), 9)
    # deer brush (Ceanothus integerrimus): light green ovate leaves, pale-green to tan twigs
    shrub('deerbrush', ovate, 18, 600, (0.045, 0.07), (srgb((96, 130, 64)), 0.6), srgb((120, 112, 78)), 6)
    # willow (Salix): lanceolate leaves on upright yellow-brown wands
    shrub('willow', willow, 16, 480, (0.07, 0.12), (srgb((88, 118, 64)), 0.4), srgb((130, 100, 58)), 6,
          upright=True)
    # western azalea: elliptic bright green leaves, grey-brown stems
    shrub('azalea', ellip, 12, 420, (0.06, 0.09), (srgb((74, 120, 50)), 0.55), srgb((96, 82, 68)), 7)
    Image.fromarray(finish(S)).save(TEX / 'shrubs.png', optimize=True)

    # ---------------- ground cover ----------------
    G = np.zeros((N, N, 4), np.float32)

    def tuft(key, parts, n, height, tints, spread=40, mix=0.0):
        x0, y0, x1, y1 = region_px(key)
        sub = G[y0:y1, x0:x1]
        Hh, Ww = sub.shape[:2]
        for k in range(n):
            group = parts[rng.choice(len(parts), p=mix)] if isinstance(mix, list) else parts[0]
            sp = group[rng.integers(len(group))]
            a = rng.normal(0, spread)
            tint = tints[rng.integers(len(tints))]
            paste(sub, sp, (Ww / 2 + rng.normal(0, Ww * 0.08) + a * 0.8, Hh - 4), a,
                  rng.uniform(*height) * Hh, rng.uniform(0.35, 0.6), tint=tint, shade=rng.uniform(0.75, 1.15))
        taper(sub)
    # August dry meadow: golden-straw blades with a few green bases and seed heads
    straw_t = [(srgb((196, 168, 108)), 0.9), (srgb((178, 150, 96)), 0.9), (srgb((160, 150, 90)), 0.75),
               (srgb((140, 140, 80)), 0.6)]
    tuft('grass_dry', [blades + blades6, straw, panicles], 320, (0.45, 0.95), straw_t, 24, mix=[0.55, 0.3, 0.15])
    green_t = [(srgb((120, 140, 70)), 0.6), (srgb((150, 150, 85)), 0.7), (srgb((100, 125, 60)), 0.5),
               (srgb((185, 160, 100)), 0.85)]
    tuft('grass_green', [blades + blades6, straw, panicles], 360, (0.5, 1.0), green_t, 22, mix=[0.6, 0.25, 0.15])
    # sedges / rushes (Carex, Juncus) in wet meadow: tall upright dark-olive blades, some brown tips
    sedge_t = [(srgb((84, 108, 52)), 0.55), (srgb((96, 116, 58)), 0.55), (srgb((150, 132, 84)), 0.7)]
    tuft('sedge', [blades, blades6], 300, (0.65, 1.0), sedge_t, 13, mix=[0.75, 0.25])
    # bracken fronds (one per sub-region)
    for k, key in enumerate(('fern0', 'fern1', 'fern2')):
        x0, y0, x1, y1 = region_px(key)
        sub = G[y0:y1, x0:x1]
        Hh, Ww = sub.shape[:2]
        fr = fronds[k % len(fronds)]
        tint = (srgb((96, 124, 52)), 0.35) if k < 2 else (srgb((150, 140, 70)), 0.6)   # one yellowing
        paste(sub, fr, (Ww / 2, Hh - 2), 0, Hh * 0.98, min(1.0, (Ww * 0.95) / (fr.shape[1] * Hh * 0.98 / fr.shape[0])),
              tint=tint)
    Image.fromarray(finish(G)).save(TEX / 'ground_cover.png', optimize=True)

    # ---------------- wetland: cattail (Typha latifolia) and soft rush (Juncus effusus) ----------------
    # No CC0 cattail/rush atlas exists; both are assembled from real photo parts: long strap blades
    # (ambientCG Foliage001), seed spikes cut from a real fibrous bark photo, panicles (Foliage002).
    Wt = np.zeros((2048, 1024, 4), np.float32)
    spike_src = np.asarray(Image.open(DL / 'polyhaven' / 'japanese_cedar_bark' / 'diff.jpg').convert('RGB'), np.float32) / 255
    straps = [b for b in blades if b.shape[0] > 8 * b.shape[1]] or blades
    x0, y0, x1, y1 = region_px('cattail', 1024, 2048)
    sub = Wt[y0:y1, x0:x1]
    Hh, Ww = sub.shape[:2]
    leaf_t = [(srgb((96, 116, 66)), 0.6), (srgb((110, 124, 72)), 0.6), (srgb((128, 122, 78)), 0.7)]
    for k in range(70):                                       # strap leaves, mostly erect, some arching
        a = rng.normal(0, 9)
        paste(sub, straps[rng.integers(len(straps))], (Ww / 2 + rng.normal(0, Ww * 0.07) + a * 1.5, Hh - 3), a,
              rng.uniform(0.55, 0.97) * Hh, rng.uniform(0.45, 0.75), tint=leaf_t[rng.integers(3)],
              shade=rng.uniform(0.75, 1.12))
    for k in range(7):                                        # flowering stalks with brown seed spikes
        a = rng.normal(0, 4)
        top = rng.uniform(0.80, 0.97) * Hh
        bx = Ww / 2 + rng.normal(0, Ww * 0.08)
        th = math.radians(a)
        tip = (bx + top * math.sin(th), Hh - 3 - top * math.cos(th))
        stem(sub, [(bx, Hh - 3), tip], 4, srgb((98, 108, 60)), rng)
        sl, sw = int(rng.uniform(0.07, 0.09) * Hh), int(rng.uniform(15, 19))
        r0, c0 = rng.integers(0, spike_src.shape[0] - sl), rng.integers(0, spike_src.shape[1] - sw)
        spike = np.zeros((sl, sw, 4), np.float32)
        spike[..., :3] = spike_src[r0:r0 + sl, c0:c0 + sw] * np.array([0.78, 0.6, 0.48], np.float32)
        yy, xx = np.mgrid[0:sl, 0:sw]
        rr = (xx - (sw - 1) / 2) / (sw / 2)
        cap = np.clip(np.minimum(yy, sl - 1 - yy) / (sw / 2), 0, 1)
        spike[..., 3] = ((rr ** 2 + (1 - cap) ** 2) < 1).astype(np.float32)
        spike[..., :3] *= (1 - 0.35 * np.abs(rr))[..., None]   # round shading
        f = 0.1 * top / Hh + 0.04                              # spike sits just below the bare staminate tip
        dd = f * Hh + sl
        base = (tip[0] - dd * math.sin(th), tip[1] + dd * math.cos(th))
        paste(sub, spike, base, a, sl, 1.0)
    taper(sub)
    x0, y0, x1, y1 = region_px('rush', 1024, 2048)
    sub = Wt[y0:y1, x0:x1]
    Hh, Ww = sub.shape[:2]
    rush_t = [(srgb((58, 84, 38)), 0.85), (srgb((70, 94, 44)), 0.85), (srgb((52, 76, 34)), 0.85)]
    flowers = []
    for k in range(320):                                      # round stems, upright fan
        a = rng.normal(0, 11)
        L = rng.uniform(0.6, 0.98) * Hh
        bx = Ww / 2 + rng.normal(0, Ww * 0.05)
        paste(sub, blades6[rng.integers(len(blades6))], (bx, Hh - 3), a, L, rng.uniform(0.11, 0.18),
              tint=rush_t[rng.integers(3)], shade=rng.uniform(0.7, 1.1))
        if rng.random() < 0.18:
            fr = rng.uniform(0.7, 0.85) * L
            flowers.append((bx + fr * math.sin(math.radians(a)), Hh - 3 - fr * math.cos(math.radians(a)), a))
    for fx_, fy_, a in flowers:                               # lateral brown flower clusters
        for j in range(3):
            paste(sub, panicles[rng.integers(len(panicles))], (fx_, fy_), a + rng.choice([-1, 1]) * rng.uniform(25, 60),
                  rng.uniform(0.05, 0.08) * Hh, 0.6, tint=(srgb((150, 118, 70)), 0.85), shade=rng.uniform(0.8, 1.1))
    taper(sub)
    Image.fromarray(finish(Wt)).save(TEX / 'wetland.png', optimize=True)

    # ---------------- crown core: opaque dense needle mass seen through gaps / from far ----------------
    C = np.zeros((1024, 1024, 4), np.float32)
    C[..., :3] = srgb((22, 34, 16))
    C[..., 3] = 1.0
    for k in range(2600):
        paste(C, needles[rng.integers(len(needles))], (rng.uniform(0, 1024), rng.uniform(0, 1024)), rng.uniform(0, 360),
              rng.uniform(90, 200), 1.7, tint=(needle_tints[rng.integers(3)], 0.92), shade=rng.uniform(0.45, 0.9))
    for k in range(500):
        paste(C, sprays[rng.integers(len(sprays))], (rng.uniform(0, 1024), rng.uniform(0, 1024)), rng.uniform(0, 360),
              rng.uniform(120, 240), 1.0, tint=(srgb((56, 88, 40)), 0.5), shade=rng.uniform(0.45, 0.85))
    Image.fromarray((np.clip(C[..., :3], 0, 1) * 255).astype(np.uint8)).save(TEX / 'crown_core.jpg', quality=90)

    # ---------------- barks ----------------
    for key, src, gain in (('bark_pine', 'pine_bark', 1.05), ('bark_cedar', 'japanese_cedar_bark', 1.1),
                           ('bark_oak', 'jolcham_oak_bark_01', 0.7)):
        im = np.asarray(Image.open(DL / 'polyhaven' / src / 'diff.jpg').convert('RGB'), np.float32) * gain
        Image.fromarray(np.clip(im, 0, 255).astype(np.uint8)).save(TEX / f'{key}.jpg', quality=90)
        Image.open(DL / 'polyhaven' / src / 'nor_gl.jpg').convert('RGB').save(TEX / f'{key}_nor.jpg', quality=90)


# ------------------------------------------------------------------------------------------
# geometry
# ------------------------------------------------------------------------------------------
class Batch:
    """Accumulates cards/meshes per (tile, material)."""

    def __init__(self):
        self.d = {}

    def add(self, tile, mat, v, vt, vn, f):
        lst = self.d.setdefault((tile, mat), [[], [], [], [], 0])
        lst[0].append(v)
        lst[1].append(vt)
        lst[2].append(vn)
        lst[3].append(f + lst[4])
        lst[4] += len(v)

    def write(self):
        MESH.mkdir(parents=True, exist_ok=True)
        stats = {}
        for (tile, mat), (V, VT, VN, Fc, _) in sorted(self.d.items()):
            V, VT, VN, Fc = (np.concatenate(x) for x in (V, VT, VN, Fc))
            name = f'{mat}_{tile[0]}_{tile[1]}'
            write_obj(MESH / f'{name}.obj', V, Fc, VT, VN)
            stats[name] = int(len(Fc))
        return stats


def write_obj(path, v, f, vt, vn):
    """Compact OBJ (cm positions, 1e-4 UVs, 2-digit normals) with v/vt/vn sharing one index."""
    with open(path, 'w') as fh:
        fh.write('# yosemite_vegetation (generated by addon_vegetation.py)\n')
        np.savetxt(fh, v, fmt='v %.2f %.2f %.2f')
        np.savetxt(fh, vt, fmt='vt %.4f %.4f')
        np.savetxt(fh, vn, fmt='vn %.2f %.2f %.2f')
        np.savetxt(fh, np.repeat(f + 1, 3, axis=1), fmt='f %d/%d/%d %d/%d/%d %d/%d/%d')


def nrm(a):
    return a / (np.linalg.norm(a, axis=-1, keepdims=True) + 1e-9)


def cards(O, A, B, uv, n, both=False):
    """Quads with corners O, O+A, O+A+B, O+B (arrays (k,3)); uv rect (u0,v0,u1,v1) maps A->u, B->v.
    n: (k,3) normals or (k,4,3). Winding is chosen so the front face agrees with the normal;
    both=True adds the reversed faces (for one-sided materials with up-facing normals)."""
    k = len(O)
    v = np.stack([O, O + A, O + A + B, O + B], 1).reshape(-1, 3)
    u0, v0, u1, v1 = np.broadcast_to(np.asarray(uv, np.float64), (k, 4)).T
    vt = np.stack([np.stack([u0, v0], -1), np.stack([u1, v0], -1), np.stack([u1, v1], -1), np.stack([u0, v1], -1)], 1).reshape(-1, 2)
    nn = n if np.ndim(n) == 3 else np.repeat(n[:, None, :], 4, 1)
    vn = nn.reshape(-1, 3)
    base = np.arange(k)[:, None] * 4
    geo = np.cross(A, B)
    flip = (np.einsum('ij,ij->i', geo, nn.mean(1)) < 0)[:, None]
    fa = np.where(flip, base + [0, 2, 1], base + [0, 1, 2])
    fb = np.where(flip, base + [0, 3, 2], base + [0, 2, 3])
    f = np.concatenate([fa, fb])
    if both:
        f = np.concatenate([f, f[:, ::-1]])
    return v, vt, vn, f


def frustum(n, r0, r1, z0, z1, u_rep, v_len):
    a = np.linspace(0, 2 * np.pi, n + 1)
    ring = np.stack([np.cos(a), np.sin(a)], 1)
    v = np.concatenate([np.c_[ring * r0, np.full(n + 1, z0)], np.c_[ring * r1, np.full(n + 1, z1)]])
    vt = np.concatenate([np.c_[np.linspace(0, u_rep, n + 1), np.full(n + 1, z0 / v_len)],
                         np.c_[np.linspace(0, u_rep, n + 1), np.full(n + 1, z1 / v_len)]])
    vn = np.concatenate([np.c_[ring, np.full(n + 1, 0.15)]] * 2)
    k = np.arange(n)
    f = np.concatenate([np.stack([k, k + 1, k + n + 2], 1), np.stack([k, k + n + 2, k + n + 1], 1)])
    return v, vt, nrm(vn), f


def rotz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def branch_cards(z, az, pitch, L, W, roll, start, uvk, centre):
    """Branch-spray cards: card plane contains the branch axis, rolled by `roll` about it."""
    d = np.stack([np.cos(az) * np.cos(pitch), np.sin(az) * np.cos(pitch), np.sin(pitch)], 1)
    hp = np.stack([-np.sin(az), np.cos(az), np.zeros_like(az)], 1)          # horizontal, perpendicular
    up = nrm(np.cross(d, hp))
    s = hp * np.cos(roll)[:, None] + up * np.sin(roll)[:, None]
    O = np.stack([start * np.cos(az), start * np.sin(az), z], 1) - s * (W / 2)[:, None]
    A = d * L[:, None]
    B = s * W[:, None]
    mid = O + A * 0.6 + B * 0.5
    nn = nrm(nrm(mid - centre) + np.array([0, 0, 0.6]))
    return cards(O, A, B, REG[uvk], nn)


def crown_core(z0, z1, zmax, rmax, n=7):
    """Spindle hull (z0 -> widest rmax at zmax -> z1) textured with the dense needle mass."""
    a = np.linspace(0, 2 * np.pi, n + 1)
    ring = np.stack([np.cos(a), np.sin(a)], 1)
    v = np.concatenate([[[0, 0, z0]], np.c_[ring * rmax, np.full(n + 1, zmax)], [[0, 0, z1]]])
    vt = np.concatenate([[[0.5, 0]], np.c_[np.linspace(0, 3, n + 1), np.full(n + 1, (zmax - z0) / 4)], [[0.5, (z1 - z0) / 4]]])
    vn = nrm(np.concatenate([[[0, 0, -1.0]], np.c_[ring, np.full(n + 1, 0.4)], [[0, 0, 1.0]]]))
    k = np.arange(n)
    f = np.concatenate([np.stack([np.zeros(n, int), k + 2, k + 1], 1), np.stack([np.full(n, n + 2), k + 1, k + 2], 1)])
    return v, vt, vn, f


def tree_geom(t, rng, lod):
    """(material -> (v, vt, vn, f)) for one tree at the origin."""
    kind, h, r = t['kind'], float(t['h']), float(t['r'])
    out = {}
    if kind == 'oak':
        tr = 0.05 * h ** 0.9 / 2 + 0.1
        out['bark_oak'] = [frustum(8, tr, tr * 0.6, -0.3, h * 0.5, 2, 1.5)]
        for k in range(4):                                   # main limbs
            a = k * 1.6 + rng.uniform(-0.3, 0.3)
            v, vt, vn, f = frustum(6, tr * 0.55, tr * 0.2, 0, h * 0.35, 1, 1.5)
            tilt = 0.7
            R = rotz(a) @ np.array([[math.cos(tilt), 0, math.sin(tilt)], [0, 1, 0], [-math.sin(tilt), 0, math.cos(tilt)]])
            out['bark_oak'].append((v @ R.T + [0, 0, h * 0.42], vt, vn @ R.T, f))
        n = int(70 * lod)
        c = np.array([0, 0, h * 0.66])
        dirs = nrm(rng.normal(size=(n, 3)) * [1, 1, 0.8])
        dirs[:, 2] = np.abs(dirs[:, 2]) * 0.8 - 0.2
        rad = rng.uniform(0.55, 1.0, n)[:, None]
        P = c + dirs * rad * np.array([r, r, h * 0.28])
        sz = rng.uniform(0.45, 0.65, n) * max(r, 2.0)
        e1 = nrm(np.cross(dirs, rng.normal(size=(n, 3))))
        e2 = np.cross(dirs, e1)
        O = P - (e1 + e2) * (sz / 2)[:, None]
        out['foliage'] = [cards(O, e1 * sz[:, None], e2 * sz[:, None], REG['oak'], nrm(dirs + [0, 0, 0.5]))]
        return out
    tr = float(np.clip(0.011 * h + 0.05, 0.12, 0.65))
    if kind == 'pine':
        out['bark_pine'] = [frustum(8, tr, tr * 0.18, -0.3, h * 0.97, max(1, round(2 * math.pi * tr / 1.2)), 1.4)]
        zb = h * rng.uniform(0.42, 0.55)
        nw = max(4, int(np.clip(h / 3.0, 6, 13) * lod))
        per = 5 if lod >= 0.99 else 4
        f = np.repeat(np.linspace(0, 1, nw), per)
        z = zb + f * (h * 0.95 - zb) + rng.normal(0, 0.3, len(f))
        prof = np.clip(1.05 - f ** 1.5, 0.18, 1.0) * rng.uniform(0.75, 1.1, len(f))
        L = np.maximum(r * prof * 1.05, 0.8)
        az = np.repeat(np.arange(nw) * 2.39996, per) + np.tile(np.arange(per) * (2 * np.pi / per), nw) + rng.uniform(-0.4, 0.4, len(f))
        pitch = np.radians(-8 + 30 * f + rng.normal(0, 8, len(f)))
        W = np.clip(L * 0.85, 1.2, 4.5)
        roll = np.radians(rng.uniform(-50, 50, len(f)))
        centre = np.array([0, 0, zb + 0.45 * (h - zb)])
        out['foliage'] = [branch_cards(z, az, pitch, L, W, roll, tr * 0.5, 'pine', centre)]
        out['crown'] = [crown_core(zb + 0.1 * (h - zb), h * 0.95, zb + 0.35 * (h - zb), r * 0.5)]
        if lod >= 0.99:                                      # crossed (vertical) cards for volume
            out['foliage'].append(branch_cards(z, az, pitch, L * 0.95, W * 0.9, roll + np.pi / 2, tr * 0.5, 'pine', centre))
        # leader: two crossed near-vertical cards above the last whorl
        az2 = np.array([0.0, np.pi / 2]) + rng.uniform(0, np.pi)
        out['foliage'].append(branch_cards(np.full(2, h * 0.86), az2, np.full(2, np.radians(88)),
                                           np.full(2, h * 0.14 + 0.5), np.full(2, 1.8), np.zeros(2), 0.0, 'pine', centre))
        return out
    # incense cedar: dense narrow cone from low down, buttressed, drooping flat sprays
    out['bark_cedar'] = [frustum(8, tr * 1.3, tr * 0.18, -0.3, h * 0.97, max(1, round(2 * math.pi * tr * 1.3 / 1.0)), 1.2)]
    zb = h * rng.uniform(0.08, 0.16)
    nw = max(5, int(np.clip(h / 2.2, 8, 15) * lod))
    per = 5 if lod >= 0.99 else 4
    f = np.repeat(np.linspace(0, 1, nw), per)
    z = zb + f * (h * 0.96 - zb) + rng.normal(0, 0.25, len(f))
    prof = np.clip((1.0 - f) ** 0.95 * 1.05, 0.1, 1.0) * rng.uniform(0.8, 1.1, len(f))
    L = np.maximum(r * prof * 1.1, 0.6)
    az = np.repeat(np.arange(nw) * 2.39996, per) + np.tile(np.arange(per) * (2 * np.pi / per), nw) + rng.uniform(-0.4, 0.4, len(f))
    pitch = np.radians(-22 + 35 * f + rng.normal(0, 6, len(f)))
    W = np.clip(L * 1.1, 1.0, 4.0)
    roll = np.radians(rng.uniform(-45, 45, len(f)) + 20)
    centre = np.array([0, 0, zb + 0.35 * (h - zb)])
    out['foliage'] = [branch_cards(z, az, pitch, L, W, roll, tr * 0.6, 'cedar', centre)]
    out['crown'] = [crown_core(zb + 0.3, h * 0.95, zb + 0.15 * (h - zb), r * 0.6)]
    if lod >= 0.99:
        out['foliage'].append(branch_cards(z, az, pitch, L * 0.95, W * 0.9, roll - np.pi / 2, tr * 0.6, 'cedar', centre))
    az2 = np.array([0.0, np.pi / 2]) + rng.uniform(0, np.pi)
    out['foliage'].append(branch_cards(np.full(2, h * 0.84), az2, np.full(2, np.radians(88)),
                                       np.full(2, h * 0.14 + 0.8), np.full(2, 1.2), np.zeros(2), 0.0, 'cedar', centre))
    return out


def ground_sampler(zg, meta):
    H, W = zg.shape

    def at(x, y):
        fx = (np.asarray(x) - meta['origin_x']) / meta['res']
        fy = (meta['origin_y'] - np.asarray(y)) / meta['res']
        j0 = np.clip(np.floor(fx).astype(int), 0, W - 2)
        i0 = np.clip(np.floor(fy).astype(int), 0, H - 2)
        tx, ty = np.clip(fx - j0, 0, 1), np.clip(fy - i0, 0, 1)
        return (zg[i0, j0] * (1 - tx) * (1 - ty) + zg[i0, j0 + 1] * tx * (1 - ty)
                + zg[i0 + 1, j0] * (1 - tx) * ty + zg[i0 + 1, j0 + 1] * tx * ty)
    return at


def tiles_of(x, y, nT):
    hx, hy = F.SITE['core_size'][0] / 2, F.SITE['core_size'][1] / 2
    tj = np.clip(((x + hx) / (2 * hx) * nT).astype(int), 0, nT - 1)
    ti = np.clip(((hy - y) / (2 * hy) * nT).astype(int), 0, nT - 1)
    return ti, tj


def add_grouped(batch, mat, nT, x, y, geom_fn):
    """geom_fn(idx) -> (v, vt, vn, f) for the subset idx; split per tile."""
    ti, tj = tiles_of(x, y, nT)
    for a in range(nT):
        for b in range(nT):
            idx = np.nonzero((ti == a) & (tj == b))[0]
            if len(idx):
                v, vt, vn, f = geom_fn(idx)
                batch.add((a, b), mat, v, vt, vn, f)


MEADOW_NEAR_BOOST = 3.0  # grass tuft density multiplier within ~90 m of the spawns
OPEN_WATER_MM = 12      # standing water deeper than this stays open (no plants): keeps the pools visible


def scatter_fn(mask, per_m2, seed, ox, oy):
    """Poisson-scatter points over 1 m cells (row 0 north) with per-cell rate per_m2."""
    r_ = np.random.default_rng(seed)
    n = r_.poisson(np.where(mask, per_m2, 0.0))
    ii_, jj_ = np.nonzero(n)
    rep = n[ii_, jj_]
    ii_, jj_ = np.repeat(ii_, rep), np.repeat(jj_, rep)
    x = ox + jj_ + r_.uniform(-0.5, 0.5, len(jj_))
    y = oy - ii_ - r_.uniform(-0.5, 0.5, len(ii_))
    return x, y, ii_, jj_, r_


def tufts(x, y, z, w, ht, rng, uvs, nq, lean=0.12):
    """Star tufts of nq vertical cards (both windings, up-facing normals)."""
    k = len(x)
    phi = rng.uniform(0, np.pi, k)
    O, A, B, U, N = [], [], [], [], []
    ln = rng.normal(0, lean, (k, 2)) * ht[:, None]
    for q in range(nq):
        a = phi + q * np.pi / nq
        e = np.stack([np.cos(a), np.sin(a), np.zeros(k)], 1)
        O.append(np.stack([x, y, z - 0.06], 1) - e * (w / 2)[:, None])
        A.append(e * w[:, None])
        B.append(np.c_[ln, ht + 0.06])
        U.append(uvs)
        N.append(nrm(np.c_[rng.normal(0, 0.25, (k, 2)), np.ones(k)]))
    O, A, B, U, N = (np.concatenate(x_) for x_ in (O, A, B, U, N))
    return cards(O, A, B, U, N, both=True)


# ------------------------------------------------------------------------------------------
# placement
# ------------------------------------------------------------------------------------------
def build(rng):
    wb = json.loads((F.RAW / 'world_build.json').read_text())
    meta = wb['zone_meta']
    nT = int(wb.get('nT', 4))
    cls = np.load(F.RAW / 'classes.npy')
    H, W = cls.shape
    zg = np.fromfile(F.MODELS / 'yosemite_terrain' / 'zones' / 'ground_z.f32', '<f4').reshape(H, W)
    gz = ground_sampler(zg, meta)
    water = np.load(F.RAW / 'water.npy')
    hand = np.load(F.RAW / 'hand.npy')
    naip = np.load(F.RAW / 'naip_core.npy').astype(np.float32)
    objs = json.loads((F.RAW / 'objects.json').read_text())
    M = F.MAT
    ox, oy = meta['origin_x'], meta['origin_y']
    jj, ii = np.meshgrid(np.arange(W), np.arange(H))
    XX, YY = ox + jj, oy - ii
    # LOD: dense near the drivable centre / spawns, sparse further out
    dist = np.hypot(XX, YY)
    for sp in wb['spawns'].values():
        dist = np.minimum(dist, np.hypot(XX - sp['x'], YY - sp['y']) + 60)
    # (tightened for RAM: every card vertex is held twice, by the sensor scene and by the GUI)
    lod = np.interp(dist, [0, 90, 180, 240], [1.0, 0.75, 0.25, 0.03])

    # ---- spectral layers ----
    R5, G5, B5, N5 = (naip[..., i] for i in range(4))
    nd5 = (N5 - R5) / (N5 + R5 + 1e-3)
    br5 = (R5 + G5 + B5) / 3
    nd5s, br5s = F.gblur(nd5, 1.0), F.gblur(br5, 1.0)
    ndvi = cv2.resize(nd5, (W, H), interpolation=cv2.INTER_AREA)
    green = np.clip((ndvi - 0.05) / 0.28, 0, 1)
    crown5 = (nd5s > 0.30) & (br5s < 78)
    crown5 = cv2.morphologyEx(crown5.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    canopy = cv2.resize(crown5.astype(np.float32), (W, H), interpolation=cv2.INTER_AREA)
    canopy_frac = F.gblur(canopy, 6)

    # obstacles: trunks, boulders, water, roads
    blk = (water | (cls == M['asphalt']) | (cls == M['riverbed'])).astype(np.uint8)
    tmask5 = np.zeros(nd5.shape, np.uint8)
    for t in objs['trees']:
        tr = float(np.clip(0.011 * t['h'] + 0.05, 0.12, 0.65)) * (1.3 if t['kind'] == 'cedar' else 1.0)
        cv2.circle(blk, (int(round(t['col'])), int(round(t['row']))), max(0, int(round(tr))), 1, -1)
        cv2.circle(tmask5, (int(t['col'] * 2), int(t['row'] * 2)), int(t['r'] * 2 * 1.05) + 1, 1, -1)
    for b in objs['boulders']:
        cv2.circle(blk, (int(round(b['col'])), int(round(b['row']))), int(math.ceil(b['r'])), 1, -1)
    block = blk > 0

    batch = Batch()
    dens = np.zeros((H, W), np.float32)          # 0..255 stem/brush density

    # ---------------- trees ----------------
    counts = {'pine': 0, 'cedar': 0, 'oak': 0}
    trng = np.random.default_rng(11)
    for t in objs['trees']:
        x, y = ox + t['col'], oy - t['row']
        z = float(gz(x, y))
        d = math.hypot(x, y)
        lodt = 1.0 if d < 150 else (0.75 if d < 380 else 0.5)   # crossed cards only within 150 m
        parts = tree_geom(t, trng, lodt)
        R = rotz(trng.uniform(0, 2 * np.pi))
        tile = F.tile_of(x, y, nT)
        for mat_, lst in parts.items():
            for v, vt, vn, f in lst:
                batch.add(tile, mat_, v @ R.T + [x, y, z], vt, vn @ R.T, f)
        counts[t['kind']] += 1

    # ---------------- shrubs from NAIP ----------------
    tex5 = F.gblur(np.abs(br5 - F.gblur(br5, 1.5)), 2)
    bg5 = F.gblur(nd5, 10)
    c2 = cv2.resize(cls, (2 * W, 2 * H), interpolation=cv2.INTER_NEAREST)
    allowed = np.isin(c2, [M['dry_meadow'], M['wet_marsh'], M['granite'], M['sand_bank'], M['forest_duff'], M['dirt_trail']])
    cand = ((nd5s > 0.24) & (nd5s - bg5 > 0.05) & ~crown5 & (tmask5 == 0) & (br5s > 45) & (br5s < 92)
            & (tex5 > 3.2) & allowed)
    cand = cv2.morphologyEx(cand.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    nl, lab, st, cen = cv2.connectedComponentsWithStats(cand, 8)
    gy, gx = np.gradient(F.gblur(zg, 1.0))
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    dwater = cv2.distanceTransform((~water).astype(np.uint8), cv2.DIST_L2, 5)
    sx, sy, sr, sh, sk = [], [], [], [], []
    srng = np.random.default_rng(23)
    kinds = ['manzanita', 'deerbrush', 'willow', 'azalea']
    for i in range(1, nl):
        area = st[i, 4] * 0.25                                  # m^2
        if area < 0.75:
            continue
        if area <= 14:
            pts = [(cen[i][0], cen[i][1], math.sqrt(area / math.pi) + 0.35)]
        else:                                                   # thicket: several shrubs ~2.5 m apart
            x0, y0, w0, h0 = st[i, :4]
            ys_, xs_ = np.nonzero(lab[y0:y0 + h0, x0:x0 + w0] == i)
            pick = srng.choice(len(xs_), size=max(2, int(area / 5.5)), replace=False)
            pts = [(x0 + xs_[p], y0 + ys_[p], srng.uniform(1.0, 1.6)) for p in pick]
        for px, py, rr in pts:
            col, row = px * 0.5, py * 0.5
            ci, cj = int(min(row, H - 1)), int(min(col, W - 1))
            c_ = cls[ci, cj]
            riparian = (dwater[ci, cj] < 25 and hand[ci, cj] < 2.0) or c_ == M['wet_marsh']
            if riparian:
                k = 2 if (dwater[ci, cj] < 8 or hand[ci, cj] < 1.0) and srng.random() < 0.75 else 3
            elif c_ == M['granite'] or slope[ci, cj] > 14:
                k = 0
            elif c_ == M['forest_duff']:
                k = 1 if srng.random() < 0.7 else 0
            else:
                k = 1 if srng.random() < 0.5 else 0
            hmax = (2.2, 2.6, 4.0, 2.4)[k]
            hs = float(np.clip(0.7 + 0.55 * rr + srng.normal(0, 0.25), 0.6, hmax))
            sx.append(ox + col)
            sy.append(oy - row)
            sr.append(float(min(rr, 2.2)))
            sh.append(hs)
            sk.append(k)
    sx, sy, sr, sh, sk = (np.array(a) for a in (sx, sy, sr, sh, sk))
    _wp = F.MODELS / 'yosemite_effects' / 'zones' / 'water_mm.u8'
    _wet = (np.fromfile(_wp, np.uint8).reshape(H, W) > 0) if _wp.exists() else np.zeros((H, W), bool)
    _si, _sj = np.clip((oy - sy).round().astype(int), 0, H - 1), np.clip((sx - ox).round().astype(int), 0, W - 1)
    keep = ~block[_si, _sj] & ~_wet[_si, _sj]
    sx, sy, sr, sh, sk = sx[keep], sy[keep], sr[keep], sh[keep], sk[keep]
    sz = gz(sx, sy)
    shrub_counts = {kinds[k]: int((sk == k).sum()) for k in range(4)}

    def shrub_geom(idx):
        n = len(idx)
        nc = 6
        rep = np.repeat(idx, nc)
        a = np.tile(np.arange(nc) * np.pi / nc, n) + np.repeat(srng.uniform(0, np.pi, n), nc) + srng.normal(0, 0.15, n * nc)
        e = np.stack([np.cos(a), np.sin(a), np.zeros(n * nc)], 1)
        tilt = srng.normal(0, 0.18, n * nc)
        perp = np.stack([-np.sin(a), np.cos(a), np.zeros(n * nc)], 1)
        w = 2 * sr[rep] * srng.uniform(0.8, 1.1, n * nc)
        ht = sh[rep] * srng.uniform(0.85, 1.05, n * nc)
        up = nrm(np.c_[perp[:, :2] * tilt[:, None], np.ones(n * nc)])
        O = np.stack([sx[rep], sy[rep], sz[rep] - 0.1], 1) - e * (w / 2)[:, None]
        A = e * w[:, None]
        B = up * (ht + 0.1)[:, None]
        uv = np.array([REG[kinds[k]] for k in sk[rep]])
        nn = nrm(perp * np.sign(srng.normal(size=n * nc))[:, None] * 0.5 + [0, 0, 1.0])
        # cap: a near-horizontal card on top (fills the dome when seen from above / far)
        cO = np.stack([sx[idx], sy[idx], sz[idx] + sh[idx] * 0.72], 1) - np.stack([sr[idx], sr[idx], np.zeros(n)], 1) * 0.8
        cA = np.stack([sr[idx] * 1.6, np.zeros(n), np.zeros(n)], 1)
        cB = np.stack([np.zeros(n), sr[idx] * 1.6, sr[idx] * 0.25], 1)
        cuv = np.array([REG[kinds[k]] for k in sk[idx]])
        g1 = cards(O, A, B, uv, nn)
        g2 = cards(cO, cA, cB, cuv, np.tile([0, 0, 1.0], (n, 1)))
        return (np.concatenate([g1[0], g2[0]]), np.concatenate([g1[1], g2[1]]), np.concatenate([g1[2], g2[2]]),
                np.concatenate([g1[3], g2[3] + len(g1[0])]))
    add_grouped(batch, 'shrubs', nT, sx, sy, shrub_geom)
    # density: woody shrubs (stiff stems) 170..255 inside the footprint
    stiff = np.array([255, 210, 225, 175])
    for x_, y_, r_, k in zip(sx, sy, sr, sk):
        c_, r_px = (int(round(x_ - ox)), int(round(oy - y_))), max(1, int(round(r_)))
        layer = np.zeros((2 * r_px + 3, 2 * r_px + 3), np.uint8)
        cv2.circle(layer, (r_px + 1, r_px + 1), r_px, int(stiff[k]), -1)
        y0_, x0_ = c_[1] - r_px - 1, c_[0] - r_px - 1
        ys_, xs_ = slice(max(0, y0_), min(H, y0_ + layer.shape[0])), slice(max(0, x0_), min(W, x0_ + layer.shape[1]))
        sub = layer[ys_.start - y0_:ys_.stop - y0_, xs_.start - x0_:xs_.stop - x0_]
        dens[ys_, xs_] = np.maximum(dens[ys_, xs_], sub)

    # ---------------- grass / sedge / bracken ----------------
    gmask = np.zeros((H, W), bool)
    sm = np.zeros((H, W), bool)
    near_shrub = dens > 0
    free = ~block & ~near_shrub
    # ---------------- wetland: cattails at pool edges, soft rush on wet margins ----------------
    # standing-water depth from the effects add-on (read at build time, pools may grow)
    wpath = F.MODELS / 'yosemite_effects' / 'zones' / 'water_mm.u8'
    water_mm = np.fromfile(wpath, np.uint8).reshape(H, W) if wpath.exists() else np.zeros((H, W), np.uint8)
    pool = (water_mm > 0) & ~block
    open_water = water_mm >= OPEN_WATER_MM                     # kept clear so pools stay visible
    dpool = cv2.distanceTransform((~pool).astype(np.uint8), cv2.DIST_L2, 5)
    cattail_zone = ((pool & ~open_water) | (~pool & (dpool <= 2.0))) & ~block & (cls != M['granite'])
    rush_zone = ~pool & (dpool > 2.0) & (dpool <= 6.0) & ~block & np.isin(cls, [M['wet_marsh'], M['dry_meadow'], M['sand_bank']])
    lodw = np.maximum(lod, 0.35)                               # pools are few: keep them lush everywhere
    # cattails are densest right at the open-water edge and thin out away from it
    d_open = cv2.distanceTransform((~open_water).astype(np.uint8), cv2.DIST_L2, 5) if open_water.any() \
        else np.full((H, W), 99.0, np.float32)
    c_rate = lodw * (0.45 + 2.0 * np.exp(-d_open / 2.0))
    r_rate = lodw * 0.9
    # keep the wetland within its triangle budget (~25 k cattail + 20 k rush clumps) however big the pools get
    c_rate *= min(1.0, 25000 / max(1.0, float((c_rate * cattail_zone).sum())))
    r_rate *= min(1.0, 20000 / max(1.0, float((r_rate * rush_zone).sum())))
    cx_, cy_, ci_, cj_, r4 = scatter_fn(cattail_zone, c_rate, 43, ox, oy)
    chh = np.clip(r4.normal(2.0, 0.3, len(cx_)), 1.5, 2.5)
    rx_, ry_, ri_, rj_, r5 = scatter_fn(rush_zone, r_rate, 47, ox, oy)
    rhh = np.clip(r5.normal(0.8, 0.12, len(rx_)), 0.6, 1.0)
    wx_, wy_ = np.concatenate([cx_, rx_]), np.concatenate([cy_, ry_])
    whh = np.concatenate([chh, rhh])
    wuv = np.concatenate([np.tile(REG['cattail'], (len(cx_), 1)), np.tile(REG['rush'], (len(rx_), 1))])
    wzz = gz(wx_, wy_)
    wq = np.where(lod[np.concatenate([ci_, ri_]), np.concatenate([cj_, rj_])] > 0.5, 3, 2)
    for q in (2, 3):
        sel = np.nonzero(wq == q)[0]
        add_grouped(batch, 'wetland', nT, wx_[sel], wy_[sel],
                    lambda idx, sel=sel, q=q: tufts(wx_[sel][idx], wy_[sel][idx], wzz[sel][idx], whh[sel][idx] * 0.5,
                                                     whh[sel][idx], r4, wuv[sel][idx], q, 0.04))
    n_cattail, n_rush = len(cx_), len(rx_)
    free &= ~(pool | cattail_zone)                             # no grass/sedge/fern in pools and cattail beds

    def scatter(mask, per_m2, seed):
        return scatter_fn(mask, per_m2, seed, ox, oy)

    meadow = (cls == M['dry_meadow']) & free & ~rush_zone
    open_forest = (cls == M['forest_duff']) & free & (canopy_frac < 0.3) & (ndvi < 0.3)
    marsh = (cls == M['wet_marsh']) & free
    sand = (cls == M['sand_bank']) & free
    # dry grass: 0.9..2.0 tufts/m2 near, NDVI makes it denser and taller
    # near the drivable centre / spawns the meadow is a closed sward (August Cook's Meadow: ~100 %
    # cover of dry grass); MEADOW_NEAR_BOOST x the tufts there, the usual thinning further out
    boost = np.where(lod > 0.7, MEADOW_NEAR_BOOST, 1.0)
    per = (lod * boost * (0.9 + 1.1 * green)) * meadow + (lod * 0.35) * open_forest + (lod * 0.06) * sand
    gx_, gy_, gi, gj, r_ = scatter(per > 0, per, 31)
    gg = green[gi, gj]
    ht = np.clip(0.28 + 0.42 * gg + r_.normal(0, 0.08, len(gx_)), 0.18, 0.85)
    w = ht * r_.uniform(1.1, 1.6, len(gx_))
    use_green = r_.random(len(gx_)) < 0.15 + 0.55 * gg
    uv = np.where(use_green[:, None], np.array(REG['grass_green']), np.array(REG['grass_dry']))
    gz_ = gz(gx_, gy_)
    nq = np.where(lod[gi, gj] > 0.5, 3, 2)
    n_grass = len(gx_)
    for q in (2, 3):
        sel = nq == q
        add_grouped(batch, 'ground', nT, gx_[sel], gy_[sel],
                    lambda idx, sel=sel, q=q: tufts(gx_[sel][idx], gy_[sel][idx], gz_[sel][idx], w[sel][idx],
                                                     ht[sel][idx], r_, uv[sel][idx], q))
    gmask[meadow | open_forest] = True
    # sedges/rushes in wet meadow: dense, tall
    per = lod * (1.6 + 1.0 * green) * marsh * np.where(rush_zone, 0.5, 1.0)
    sx_, sy_, si, sj, r2 = scatter(per > 0, per, 37)
    sht = np.clip(0.55 + 0.45 * green[si, sj] + r2.normal(0, 0.1, len(sx_)), 0.4, 1.1)
    sw = sht * r2.uniform(0.7, 1.0, len(sx_))
    szz = gz(sx_, sy_)
    snq = np.where(lod[si, sj] > 0.5, 3, 2)
    n_sedge = len(sx_)
    for q in (2, 3):
        sel = snq == q
        add_grouped(batch, 'ground', nT, sx_[sel], sy_[sel],
                    lambda idx, sel=sel, q=q: tufts(sx_[sel][idx], sy_[sel][idx], szz[sel][idx], sw[sel][idx],
                                                     sht[sel][idx], r2, np.tile(REG['sedge'], (len(idx), 1)), q, 0.06))
    sm[marsh] = True
    # bracken: patches in the forest understorey (moist, semi-open), from noise x NDVI x canopy
    noise = F.value_noise((H, W), 40, 5, 4)
    fern_zone = ((cls == M['forest_duff']) & free & (canopy_frac > 0.08) & (ndvi > 0.22)
                 & (noise > np.percentile(noise, 60)))
    per = lod * 0.55 * fern_zone
    fx, fy, fi, fj, r3 = scatter(per > 0, per, 41)
    fz = gz(fx, fy)
    n_fern = len(fx)

    def fern_geom(idx):
        n = len(idx)
        nf = 4
        rep = np.repeat(idx, nf)
        a = np.tile(np.arange(nf) * 2 * np.pi / nf, n) + np.repeat(r3.uniform(0, 2 * np.pi, n), nf) + r3.normal(0, 0.25, n * nf)
        elev = np.radians(r3.uniform(22, 50, n * nf))
        L = np.repeat(r3.uniform(0.6, 1.2, n), nf) * r3.uniform(0.8, 1.1, n * nf)
        d = np.stack([np.cos(a) * np.cos(elev), np.sin(a) * np.cos(elev), np.sin(elev)], 1)
        s = np.stack([-np.sin(a), np.cos(a), np.zeros(n * nf)], 1)
        k = r3.integers(0, 3, n * nf)
        k = np.where(r3.random(n * nf) < 0.2, 2, np.minimum(k, 1))
        uv = np.array([REG[f'fern{x}'] for x in k])
        wid = L * 0.45
        O = np.stack([fx[rep], fy[rep], fz[rep] - 0.05], 1) - s * (wid / 2)[:, None]
        return cards(O, s * wid[:, None], d * L[:, None], uv, np.tile([0, 0, 1.0], (n * nf, 1)), both=True)
    add_grouped(batch, 'ground', nT, fx, fy, fern_geom)

    # ---------------- density raster (physical, independent of the visual LOD) ----------------
    dg = (20 + 45 * green) * (cls == M['dry_meadow'])
    dg += (12 + 20 * green) * ((cls == M['forest_duff']) & (canopy_frac < 0.3))
    dg += (85 + 60 * green) * (cls == M['wet_marsh'])
    dg += 6 * (cls == M['sand_bank'])
    dg = np.where(fern_zone, np.maximum(dg, 70 + 30 * green), dg)
    dg[block | (cls == M['dirt_trail']) | (cls == M['granite'])] = 0
    dg = np.where(rush_zone, np.maximum(dg, 135), dg)          # soft rush: dense round stems
    dg = np.where(cattail_zone, 195, dg)                       # cattail beds: tall, tough, interlaced
    dg[open_water] = 0                                         # open pools: water drag is the effects add-on's
    dens = np.maximum(dens, dg)
    dens_u8 = np.clip(np.round(dens), 0, 255).astype(np.uint8)
    dens_u8.tofile(OUT / 'veg_density.u8')
    Image.fromarray(dens_u8).save(OUT / 'veg_density.png')
    stats = batch.write()
    info = dict(trees=counts, shrubs=shrub_counts, grass_tufts=int(n_grass), sedge_tufts=int(n_sedge),
                bracken_clumps=int(n_fern), cattail_clumps=int(n_cattail), rush_clumps=int(n_rush))
    return stats, info, meta, nT


# ------------------------------------------------------------------------------------------
# SDF etc.
# ------------------------------------------------------------------------------------------
MATS = {   # material -> (albedo, normal, roughness, double_sided, cast_shadows)
    'foliage': ('foliage_trees.png', None, 0.8, True, True),
    'crown': ('crown_core.jpg', None, 0.9, False, True),
    'shrubs': ('shrubs.png', None, 0.8, True, True),
    'ground': ('ground_cover.png', None, 0.9, False, False),
    'wetland': ('wetland.png', None, 0.85, False, True),
    'bark_pine': ('bark_pine.jpg', 'bark_pine_nor.jpg', 0.9, False, True),
    'bark_cedar': ('bark_cedar.jpg', 'bark_cedar_nor.jpg', 0.9, False, True),
    'bark_oak': ('bark_oak.jpg', 'bark_oak_nor.jpg', 0.9, False, True),
}


def material_xml(m):
    alb, nor, rough, ds, _ = MATS[m]
    uri = f'model://{NAME}/materials/textures/'
    n = f'<normal_map>{uri}{nor}</normal_map>' if nor else ''
    return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.04 0.04 0.04 1</specular>'
            f'{"<double_sided>true</double_sided>" if ds else ""}'
            f'<pbr><metal><albedo_map>{uri}{alb}</albedo_map>{n}<roughness>{rough}</roughness>'
            f'<metalness>0</metalness></metal></pbr></material>')


def write_sdf(stats, info):
    bark = dict(zip(F.MAT_KEYS, (98, 'bark', 0.8, 0.0, 1e7, 100, 0.0, 0.8, 0.0, 0, 0, 0, None)))
    L = ['<!-- replaces: yosemite_trees -->',
         f'  <!-- yosemite_vegetation (scripts/yosemite_real/addon_vegetation.py): {json.dumps(info)} -->',
         '  <!-- Foliage, shrubs, grass: visual only (no collision). Push-through density: veg_density.u8 -->',
         f'  <model name="{NAME}"><static>true</static><link name="veg">']
    for name in sorted(stats):
        m = name.rsplit('_', 2)[0]
        cs = '' if MATS[m][4] else '<cast_shadows>false</cast_shadows>'
        L.append(f'    <visual name="{name}">{cs}{F.mesh(f"model://{NAME}/meshes/{name}.obj")}{material_xml(m)}</visual>')
    L.append(f'    <collision name="trunks">{F.mesh("model://yosemite_trees/meshes/trunks_collision.obj")}{F.surface_xml(bark)}</collision>')
    L.append('  </link></model>')
    (OUT / 'world_fragment.sdf').write_text('\n'.join(L) + '\n')
    (OUT / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model><name>{NAME}</name><version>1.0</version><sdf version="1.11">world_fragment.sdf</sdf>'
        '<description>Yosemite valley-floor vegetation from CC0 photo atlases: ponderosa pine, incense cedar, '
        'California black oak, greenleaf manzanita, deer brush, willow, western azalea, bracken, sedges, dry grass '
        '(generated by addon_vegetation.py).</description></model>\n')


def write_density_json(meta):
    (OUT / 'veg_density.json').write_text(json.dumps(dict(
        file='veg_density.u8', dtype='uint8', width=meta['width'], height=meta['height'], res=meta['res'],
        origin_x=meta['origin_x'], origin_y=meta['origin_y'],
        note='row-major, row 0 = north edge; X(j)=origin_x+j*res, Y(i)=origin_y-i*res (same grid as classes.u8)',
        scale=('0..255 = density of stems/brush the robot must push through at wheel/chassis height '
               '(0 bare, 255 = densest woody shrub). Linear: d/255 ~ fraction of the frontal area blocked by '
               'stems within ~0.5 m ahead, weighted by stem stiffness.'),
        bands={'0': 'bare: trail, road, river, granite, sand, trunks/boulders (trunks collide physically)',
               '6-40': 'short dry August grass (0.2-0.5 m, flexible) in dry meadow / open forest floor',
               '40-70': 'taller, greener meadow grass (NDVI-modulated)',
               '70-100': 'bracken fern patches (0.6-1.2 m, soft stalks)',
               '85-145': 'sedges in wet meadow (0.5-1.1 m, dense, flexible); 135 soft rush (Juncus) on pool margins 2-6 m from water',
               '195': 'cattail beds (Typha, 1.5-2.5 m) in shallow water < 25 mm and within 2 m of pools; deeper open water = 0',
               '170-255': 'woody shrubs: 175 western azalea, 210 deer brush, 225 willow, 255 greenleaf manzanita '
                          '(stiff, interlaced stems)'},
        suggested_use='drag F = -c_max * (d/255) * v  with c_max ~ 40-80 N s/m per robot (rig is ~20 kg); '
                      'plus optional extra rolling resistance crr += 0.05 * (d/255)',
        source='NAIP 2022-08-06 0.5 m NDVI/texture (shrubs), surface classes + NDVI (grass/sedge), noise x canopy (bracken)'),
        indent=1))


def write_attribution(assets):
    lines = ['# yosemite_vegetation: asset attribution', '',
             'All textures in `materials/textures/` are derived (cut out, recoloured, re-arranged into atlases by '
             '`scripts/yosemite_real/addon_vegetation.py`) from the following photographic assets. '
             'All are **CC0 1.0** (public domain dedication); attribution is given as a courtesy.', '',
             '| Asset | Source | Authors | Licence | Used for |', '|---|---|---|---|---|']
    use = {**{k: v for k, v in PH_TEXTURES.items()}, **ACG,
           'shrub_02': 'willow leaves', 'shrub_03': 'deer brush leaves', 'shrub_04': 'manzanita / western azalea leaves',
           'fern_02': 'bracken fronds', 'grass_medium_02': 'straw-coloured grass blades'}
    use['japanese_cedar_bark'] += '; cattail seed spikes (cut, browned)'
    use['Foliage001'] += '; cattail strap leaves'
    use['Foliage006'] += '; soft-rush stems'
    use['Foliage002'] += '; soft-rush flower clusters'
    for k, a in assets.items():
        au = ', '.join(f'{n} ({r})' for n, r in a['authors'].items())
        lines.append(f'| {a["name"]} (`{k}`) | [{a["src"]}]({a["url"]}) | {au} | {a["license"]} | {use.get(k, "")} |')
    lines += ['', 'Geometry (card layout, placement, trunks) is generated; tree positions/heights/crown radii come from '
              'USGS NAIP 2022 imagery (public domain) via `objects.json`, ground heights from USGS 3DEP lidar (public domain).', '']
    (OUT / 'ATTRIBUTION.md').write_text('\n'.join(lines))


def main():
    offline = '--offline' in sys.argv
    if offline:
        assets = json.loads((DL / 'assets.json').read_text())
    else:
        print('fetching assets into', DL)
        assets = fetch()
    if '--fetch-only' in sys.argv:
        return
    OUT.mkdir(parents=True, exist_ok=True)
    for p in list(MESH.glob('*.obj')) if MESH.exists() else []:
        p.unlink()
    rng = np.random.default_rng(2022)
    print('composing atlases')
    build_atlases(rng)
    print('placing vegetation')
    stats, info, meta, nT = build(rng)
    write_sdf(stats, info)
    write_density_json(meta)
    write_attribution(assets)
    per_tile = {}
    for name, n in stats.items():
        t = '_'.join(name.rsplit('_', 2)[1:])
        per_tile[t] = per_tile.get(t, 0) + n
    per_mat = {}
    for name, n in stats.items():
        m = name.rsplit('_', 2)[0]
        per_mat[m] = per_mat.get(m, 0) + n
    info.update(triangles_total=int(sum(stats.values())), triangles_per_material=per_mat, triangles_per_tile=per_tile,
                visuals=len(stats))
    (OUT / 'build_info.json').write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))


if __name__ == '__main__':
    main()
