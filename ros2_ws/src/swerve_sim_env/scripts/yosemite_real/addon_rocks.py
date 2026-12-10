#!/usr/bin/env python3
"""Yosemite add-on: real photogrammetry rocks + photographic ground-surface textures.

Writes two folders under models/yosemite_real/:

  yosemite_rocks/         world_fragment.sdf (replaces the built-in icosphere boulders), merged
                          per-tile rock visuals (decimated photogrammetry scans with their own
                          photo textures packed into two atlases) and merged collision meshes.
  yosemite_ground_detail/ tileable photographic PBR textures (albedo, normal, roughness) for each
                          surface class + ground_detail.json, for the terrain texture bake.

Rocks are placed where the real ones are:
  * the 1,353 lidar boulders of objects.json, each a scan scaled to its measured footprint radius
    and height and seated 20-30 % into the ground;
  * talus fragments 0.1-0.8 m (power law) on granite cells with 15-40 deg slope, density modulated
    by bright NAIP speckle (exposed rock);
  * cobbles 5-25 cm on the riverbed and the river edge of the sand bars;
  * sparse gravel 2-6 cm on dirt trails.
Small rocks thin out with distance from the drivable centre (the spawn points); visual LOD
(2000/400/80/24/12 triangles per scan) is chosen from the rock's angular size seen from there.

Sources (CC0, Poly Haven) are downloaded once into data/yosemite_real/addon_rocks_src/ and are
treated as data only (JSON / binary buffers / JPEGs parsed here, nothing executed).

  ./addon_rocks.py            # fetch (cached) + build both folders
  ./addon_rocks.py --stats    # placement statistics only, writes nothing
Then: ./fetch_yosemite_terrain.py --stage world
"""
import argparse
import heapq
import json
import math
import pathlib
import sys
import time
import urllib.request

import cv2
import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fetch_yosemite_terrain as F  # noqa: E402  (no side effects on import)

SRC = F.RAW / 'addon_rocks_src'
OUT = F.MODELS / 'yosemite_rocks'
GD = F.MODELS / 'yosemite_ground_detail'
API = 'https://api.polyhaven.com'
DL_HOST = 'https://dl.polyhaven.org/'
UA = {'User-Agent': 'swerve_sim_env-asset-fetch/1.0'}

# --- sources ------------------------------------------------------------------------------
# rock scans: id -> atlas ('big': 4096 atlas of 2048 cells, 'small': 2048 atlas of 1024 cells)
ROCK_SCANS = {
    'namaqualand_boulder_03': 'big',     # blocky, jointed block (talus block)
    'namaqualand_boulder_04': 'big',     # rounded, exfoliated
    'namaqualand_boulder_05': 'big',     # granular, rounded (grus-weathered)
    'namaqualand_boulder_06': 'big',     # rounded, coarse-grained
    'rock_moss_set_02': 'small',         # six angular stones
    'namaqualand_boulders_01': 'small',  # two rough stones
    'namaqualand_stones_01': 'small',    # eight rounded stones
    'namaqualand_rocks_01': 'small',     # quartz-rich rounded rocks
}
ATLAS = {'big': (2048, 1024), 'small': (2048, 1024)}       # atlas size, cell size (big was 4096: RAM)
# ground textures: class -> Poly Haven texture id
GROUND = {
    'dry_meadow': 'withered_grass',          # dry, bleached August grass over soil
    'wet_marsh': 'brown_mud_leaves_01',      # wet mud with green sedge/moss
    'granite': 'rock_2',                     # light speckled weathered granite surface
    'sand_bank': 'coast_sand_03',            # coarse grey-tan sand with pebbles
    'forest_duff': 'forrest_ground_03',      # fallen pine needles over soil
    'dirt_trail': 'dry_ground_rocks',        # packed dry dirt with small stones
    'asphalt': 'asphalt_02',                 # weathered road asphalt
    'riverbed': 'ganges_river_pebbles',      # rounded river cobbles and pebbles
}
LOD_TRIS = (2000, 400, 80, 24, 12)
LOD_BIAS = 1.5                               # visual LOD picked as if rocks were 1.5x farther (RAM)
PAD = 16                                     # atlas cell padding (px, wrapped content)


def log(*a):
    print(f'[{time.strftime("%H:%M:%S")}]', *a, flush=True)


# ------------------------------------------------------------------------------------------
# fetch
# ------------------------------------------------------------------------------------------
def get(url, path=None, limit=200 << 20):
    assert url.startswith(API) or url.startswith(DL_HOST) or url.startswith('https://cdn.polyhaven.com/'), url
    for k in range(4):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=300) as r:
                data = r.read(limit + 1)
            if len(data) > limit:
                raise RuntimeError(f'{url}: larger than {limit} bytes')
            if path is None:
                return data
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix(path.suffix + '.part')
            tmp.write_bytes(data)
            tmp.replace(path)
            return path
        except Exception as e:  # network hiccups
            log(f'  retry {k + 1}/4 {url[-60:]}: {e}')
            time.sleep(3 * (k + 1))
    raise RuntimeError(f'download failed: {url}')


def safe_name(rel):
    """Only a plain file name survives (no directories, no '..')."""
    name = pathlib.PurePosixPath(rel).name
    assert name and name not in ('.', '..') and '/' not in name and '\\' not in name, rel
    return name


def fetch():
    for aid, atlas in ROCK_SCANS.items():
        d = SRC / aid
        res = '2k' if atlas == 'big' else '1k'
        if (d / 'files.json').exists() and (d / 'model.gltf').exists():
            continue
        log('fetch model', aid, res)
        info = json.loads(get(f'{API}/info/{aid}'))
        files = json.loads(get(f'{API}/files/{aid}'))
        g = files['gltf'][res]['gltf']
        get(g['url'], d / 'model.gltf.tmp')
        for rel, inc in g['include'].items():
            get(inc['url'], d / safe_name(rel))
        # the arm map (AO, roughness, metal) is not referenced by every gltf: fetch explicitly
        if 'arm' in files and not list(d.glob('*_arm_*')):
            get(files['arm'][res]['jpg']['url'], d / safe_name(files['arm'][res]['jpg']['url']))
        (d / 'info.json').write_text(json.dumps(info, indent=1))
        (d / 'files.json').write_text(json.dumps(files['gltf'][res], indent=1))
        (d / 'model.gltf.tmp').replace(d / 'model.gltf')
    for cls, tid in GROUND.items():
        d = SRC / 'tex' / tid
        if (d / 'info.json').exists():
            continue
        log('fetch texture', tid, 'for', cls)
        info = json.loads(get(f'{API}/info/{tid}'))
        files = json.loads(get(f'{API}/files/{tid}'))
        for key, out in (('Diffuse', 'diff.jpg'), ('nor_gl', 'nor_gl.jpg'), ('Rough', 'rough.jpg')):
            get(files[key]['2k']['jpg']['url'], d / out)
        (d / 'info.json').write_text(json.dumps(info, indent=1))


# ------------------------------------------------------------------------------------------
# glTF (parsed as data: JSON + little-endian buffers)
# ------------------------------------------------------------------------------------------
def quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load_gltf(d):
    """-> positions (n,3) Z-up metres, uv (n,2) glTF convention (v down), faces (m,3)."""
    g = json.loads((d / 'model.gltf').read_text())
    bufs = {}

    def buf(i):
        if i not in bufs:
            uri = g['buffers'][i]['uri']
            assert not uri.startswith('data:'), 'embedded buffers not expected'
            bufs[i] = (d / safe_name(uri)).read_bytes()
        return bufs[i]

    def acc(i):
        a = g['accessors'][i]
        bv = g['bufferViews'][a['bufferView']]
        dt = np.dtype({5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}[a['componentType']])
        nc = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]
        off = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride') or dt.itemsize * nc
        raw = np.frombuffer(buf(bv['buffer']), np.uint8)
        rows = raw[off: off + stride * (a['count'] - 1) + dt.itemsize * nc]
        if stride == dt.itemsize * nc:
            return rows.view(dt).reshape(a['count'], nc).copy()
        return np.lib.stride_tricks.as_strided(rows, (a['count'], dt.itemsize * nc), (stride, 1)).copy().view(dt).reshape(a['count'], nc)

    P, U, Fc, n0 = [], [], [], 0

    def walk(ni, M):
        node = g['nodes'][ni]
        L = np.eye(4)
        if 'matrix' in node:
            L = np.array(node['matrix'], float).reshape(4, 4).T
        else:
            if 'scale' in node:
                L = np.diag(list(node['scale']) + [1.0])
            if 'rotation' in node:
                R = np.eye(4)
                R[:3, :3] = quat_mat(node['rotation'])
                L = R @ L
            if 'translation' in node:
                T = np.eye(4)
                T[:3, 3] = node['translation']
                L = T @ L
        M = M @ L
        nonlocal n0
        if 'mesh' in node:
            for p in g['meshes'][node['mesh']]['primitives']:
                if p.get('mode', 4) != 4:
                    continue
                v = acc(p['attributes']['POSITION']).astype(np.float64)
                uv = acc(p['attributes']['TEXCOORD_0']).astype(np.float64)
                f = acc(p['indices']).reshape(-1, 3).astype(np.int64)
                v = v @ M[:3, :3].T + M[:3, 3]
                P.append(v)
                U.append(uv)
                Fc.append(f + n0)
                n0 += len(v)
        for c in node.get('children', []):
            walk(c, M)
    for ni in g['scenes'][g.get('scene', 0)]['nodes']:
        walk(ni, np.eye(4))
    P = np.concatenate(P)
    P = np.stack([P[:, 0], -P[:, 2], P[:, 1]], 1)            # glTF Y-up -> Z-up
    return P, np.concatenate(U), np.concatenate(Fc)


def texture_files(d):
    names = {p.name for p in d.iterdir()}
    pick = lambda key: d / next(n for n in sorted(names) if key in n and n.endswith('.jpg'))  # noqa: E731
    return pick('_diff_'), pick('_nor_gl_'), pick('_arm_')


# ------------------------------------------------------------------------------------------
# quadric half-edge-collapse decimation that keeps UV charts intact
# ------------------------------------------------------------------------------------------
def weld(P, UV, Fc):
    """Split (per-uv) vertices -> welded positions + per-corner wedge (uv) ids."""
    key = np.round(P / 1e-5).astype(np.int64)
    _, pid, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    Fv = inv[Fc]
    ok = (Fv[:, 0] != Fv[:, 1]) & (Fv[:, 1] != Fv[:, 2]) & (Fv[:, 0] != Fv[:, 2])
    return P[pid], Fv[ok], Fc[ok]


def components(nv, Fv):
    parent = np.arange(nv)

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    for a, b, c in Fv:
        ra, rb, rc = find(a), find(b), find(c)
        parent[rb] = ra
        parent[rc] = ra
    roots = np.array([find(x) for x in range(nv)])
    return roots


def decimate(P, Fv, Fw, UV, targets):
    """P (n,3) positions; Fv (m,3) vertex ids; Fw (m,3) wedge ids into UV; targets: descending
    face counts. Returns [(Fv, Fw)] per target. Half-edge collapses ordered by quadric error;
    a collapse is allowed only if every UV wedge of the removed vertex maps to a wedge of the
    kept vertex (so charts and seams survive), the link condition holds and neither the
    geometry nor the UV triangle flips."""
    n, m = len(P), len(Fv)
    Ph = np.c_[P, np.ones(n)]
    v0, v1, v2 = P[Fv[:, 0]], P[Fv[:, 1]], P[Fv[:, 2]]
    nr = np.cross(v1 - v0, v2 - v0)
    ar = np.linalg.norm(nr, axis=1)
    nn = nr / np.maximum(ar, 1e-15)[:, None]
    pl = np.c_[nn, -(nn * v0).sum(1)]
    Kf = pl[:, :, None] * pl[:, None, :] * ar[:, None, None]
    Q = np.zeros((n, 4, 4))
    for k in range(3):
        np.add.at(Q, Fv[:, k], Kf)
    # edges: boundary edges and UV seams get perpendicular constraint planes
    edges = {}
    Fl, Wl = Fv.tolist(), Fw.tolist()
    for fi, (f, w) in enumerate(zip(Fl, Wl)):
        for k in range(3):
            a, b = f[k], f[(k + 1) % 3]
            edges.setdefault((min(a, b), max(a, b)), []).append((fi, w[k] if a < b else w[(k + 1) % 3],
                                                                  w[(k + 1) % 3] if a < b else w[k]))
    scale = ar.mean() * 4
    isb = np.zeros(n, bool)
    for (a, b), lst in edges.items():
        seam = len(lst) == 2 and (lst[0][1] != lst[1][1] or lst[0][2] != lst[1][2])
        if len(lst) == 1 or seam:
            if len(lst) == 1:
                isb[a] = isb[b] = True
            e = P[b] - P[a]
            for fi, _, _ in lst:
                pn = np.cross(e, nn[fi])
                ln = np.linalg.norm(pn)
                if ln < 1e-15:
                    continue
                pn /= ln
                p4 = np.r_[pn, -pn @ P[a]]
                K = np.outer(p4, p4) * scale * (10.0 if len(lst) == 1 else 1.0)
                Q[a] += K
                Q[b] += K
    isb = isb.tolist()
    vf = [set() for _ in range(n)]
    for fi, f in enumerate(Fl):
        for v in f:
            vf[v].add(fi)
    alive_f = [True] * m
    alive_v = [True] * n
    ver = [0] * n
    UVl = UV.tolist()
    Pl = P.tolist()
    heap = []

    def cost(a, b):
        q = Q[a] + Q[b]
        p = Ph[b]
        return (float(p @ q @ p), a, b, ver[a], ver[b])

    def push(a, b):
        heapq.heappush(heap, cost(a, b))

    def nbrs(v):
        s = set()
        for fi in vf[v]:
            s.update(Fl[fi])
        s.discard(v)
        return s

    def fnormal(p0, p1, p2):
        ax, ay, az = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        bx, by, bz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        return (ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx)

    def uvarea(u0, u1, u2):
        return (u1[0] - u0[0]) * (u2[1] - u0[1]) - (u2[0] - u0[0]) * (u1[1] - u0[1])

    def try_collapse(a, b):
        fa, fb = vf[a], vf[b]
        shared = fa & fb
        ns = len(shared)
        if ns == 0 or ns > 2:
            return 0
        if isb[a]:
            if not (isb[b] and ns == 1):
                return 0
        elif ns != 2:
            return 0
        opp = set()
        mp = {}
        for fi in shared:
            f, w = Fl[fi], Wl[fi]
            ia, ib = f.index(a), f.index(b)
            opp.add(f[3 - ia - ib])
            wa, wb = w[ia], w[ib]
            if mp.get(wa, wb) != wb:
                return 0
            mp[wa] = wb
        if (nbrs(a) & nbrs(b)) != opp:
            return 0
        pb = Pl[b]
        for fi in fa - shared:
            f, w = Fl[fi], Wl[fi]
            ia = f.index(a)
            if w[ia] not in mp:
                return 0
            ps = [Pl[x] for x in f]
            n0 = fnormal(*ps)
            ps[ia] = pb
            n1 = fnormal(*ps)
            l0 = math.sqrt(n0[0] ** 2 + n0[1] ** 2 + n0[2] ** 2)
            l1 = math.sqrt(n1[0] ** 2 + n1[1] ** 2 + n1[2] ** 2)
            if l1 < 1e-14 or (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]) < 0.25 * l0 * l1:
                return 0
            us = [UVl[x] for x in w]
            s0 = uvarea(*us)
            us[ia] = UVl[mp[w[ia]]]
            s1 = uvarea(*us)
            if s0 * s1 <= 0:
                return 0
        for fi in shared:
            alive_f[fi] = False
            for v in Fl[fi]:
                vf[v].discard(fi)
        for fi in fa - shared:
            f, w = Fl[fi], Wl[fi]
            ia = f.index(a)
            f[ia] = b
            w[ia] = mp[w[ia]]
            vf[b].add(fi)
        vf[a] = set()
        alive_v[a] = False
        Q[b] += Q[a]
        ver[b] += 1
        for x in nbrs(b):
            push(x, b)
            push(b, x)
        return ns

    def rebuild():
        heap[:] = [cost(v, x) for v in range(n) if alive_v[v] for x in nbrs(v)]
        heapq.heapify(heap)

    nf = m
    out = []
    rebuild()
    since = False
    for target in targets:
        while nf > target:
            while nf > target and heap:
                c, a, b, va, vb = heapq.heappop(heap)
                if not (alive_v[a] and alive_v[b]) or ver[a] != va or ver[b] != vb:
                    continue
                k = try_collapse(a, b)
                if k:
                    nf -= k
                    since = True
            if nf <= target or not since:
                break                      # done, or a full pass after a rebuild found nothing
            since = False
            rebuild()
        keep = [i for i in range(m) if alive_f[i]]
        out.append((np.array([Fl[i] for i in keep], np.int64), np.array([Wl[i] for i in keep], np.int64)))
    return out


# ------------------------------------------------------------------------------------------
# prototypes: one per scanned rock (multi-rock scans are split into their stones)
# ------------------------------------------------------------------------------------------
def smooth_normals(P, Fv):
    n = np.cross(P[Fv[:, 1]] - P[Fv[:, 0]], P[Fv[:, 2]] - P[Fv[:, 0]])
    vn = np.zeros_like(P)
    for k in range(3):
        np.add.at(vn, Fv[:, k], n)
    return vn / np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)


def atlas_uv(uv, atlas, cell):
    A, cs = ATLAS[atlas]
    cx, cy = cell
    u = (cx * cs + PAD + np.clip(uv[:, 0], 0, 1) * (cs - 2 * PAD)) / A
    v = (cy * cs + PAD + np.clip(uv[:, 1], 0, 1) * (cs - 2 * PAD)) / A
    return np.stack([u, 1 - v], 1)                               # OBJ: v up


def build_protos(cache):
    """-> list of dict(name, scan, atlas, ext (3,), lods=[(V, VT, VN, F) or None] x 4), the
    texture-space masks per scan. Cached in cache (npz) because decimation takes ~1 min."""
    if cache.exists():
        z = np.load(cache, allow_pickle=True)
        return list(z['protos']), dict(z['masks'].item())
    protos, masks, cells = [], {}, {'big': 0, 'small': 0}
    for scan, atlas in ROCK_SCANS.items():
        k = cells[atlas]
        cells[atlas] += 1
        cell = (k % 2, k // 2)
        P, UV, Fc = load_gltf(SRC / scan)
        Pw, Fv, Fw = weld(P, UV, Fc)
        # texture coverage mask (for colour statistics): rasterise the uv triangles
        res = ATLAS[atlas][1]
        msk = np.zeros((res, res), np.uint8)
        tri = (UV[Fw] * res).astype(np.int32)
        cv2.fillPoly(msk, list(tri), 1)
        masks[scan] = msk
        roots = components(len(Pw), Fv)
        fr = roots[Fv[:, 0]]
        ids, cnt = np.unique(fr, return_counts=True)
        for ci, (rid, c) in enumerate(sorted(zip(ids, cnt), key=lambda t: -t[1])):
            if c < 2500:
                continue
            sel = fr == rid
            fv, fw = Fv[sel], Fw[sel]
            used = np.unique(fv)
            remap = -np.ones(len(Pw), np.int64)
            remap[used] = np.arange(len(used))
            p = Pw[used]
            fv = remap[fv]
            lo, hi = p.min(0), p.max(0)
            p = p - [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]
            t0 = time.time()
            levels = decimate(p, fv, fw, UV, [x for x in LOD_TRIS if x < len(fv)])
            lods = []
            li = 0
            for target in LOD_TRIS:
                if target >= len(fv):
                    lods.append(None)
                    continue
                f2, w2 = levels[li]
                li += 1
                # unify (vertex, wedge) pairs into output vertices
                pair = np.stack([f2.ravel(), w2.ravel()], 1)
                up, inv = np.unique(pair, axis=0, return_inverse=True)
                vn = smooth_normals(p, f2)
                lods.append((p[up[:, 0]].astype(np.float32), atlas_uv(UV[up[:, 1]], atlas, cell).astype(np.float32),
                             vn[up[:, 0]].astype(np.float32), inv.reshape(-1, 3).astype(np.int32)))
            name = f'{scan}#{ci}'
            protos.append(dict(name=name, scan=scan, atlas=atlas, ext=(hi - lo), lods=lods, src_tris=int(len(fv))))
            log(f'  proto {name}: {len(fv)} tris, ext {np.round(hi - lo, 2)}, lods',
                [None if x is None else len(x[3]) for x in lods], f'{time.time() - t0:.1f}s')
    cache.parent.mkdir(parents=True, exist_ok=True)
    np.savez(cache, protos=np.array(protos, dtype=object), masks=np.array(masks, dtype=object))
    return protos, masks


# ------------------------------------------------------------------------------------------
# textures: colour-graded photo albedo (+ baked AO) and normal maps packed into atlases
# ------------------------------------------------------------------------------------------
def granite_target():
    """Chroma of sunlit bare granite in the NAIP 2022 core (bright 20 %, NDVI < 0.08); the
    luminance is that of Sierra granodiorite faces (albedo ~0.3, sRGB ~150)."""
    n = np.load(F.RAW / 'naip_core.npy')
    cls = np.load(F.RAW / 'classes.npy')
    c2 = np.repeat(np.repeat(cls, 2, 0), 2, 1) == F.MAT['granite']
    nf = n.astype(np.float32)
    ndvi = (nf[..., 3] - nf[..., 0]) / (nf[..., 3] + nf[..., 0] + 1)
    b = nf[..., :3].mean(-1)
    m = c2 & (ndvi < 0.08)
    sel = m & (b > np.percentile(b[m], 80))
    rgb = n[sel][:, :3].astype(np.float32).mean(0)
    lab = cv2.cvtColor(np.uint8([[np.clip(rgb, 0, 255)]]), cv2.COLOR_RGB2LAB)[0, 0].astype(np.float32)
    lab[0] = cv2.cvtColor(np.uint8([[[150, 150, 150]]]), cv2.COLOR_RGB2LAB)[0, 0, 0]
    # NAIP's colour balance tints everything yellow-green; granite faces are warm grey
    lab[1] = max(lab[1], 129.0)
    lab[2] = min(lab[2], 135.0)
    return rgb, lab


def build_atlases(masks, tex_dir):
    rgb_t, lab_t = granite_target()
    log(f'  granite target: NAIP sunlit bare granite RGB {np.round(rgb_t)}, Lab(8-bit) {np.round(lab_t)}')
    imgs = {a: (np.zeros((ATLAS[a][0], ATLAS[a][0], 3), np.uint8), np.zeros((ATLAS[a][0], ATLAS[a][0], 3), np.uint8))
            for a in ATLAS}
    stats = {}
    for scan, atlas in ROCK_SCANS.items():
        fd, fn, fa = texture_files(SRC / scan)
        res = ATLAS[atlas][1]
        dif = np.array(Image.open(fd).convert('RGB').resize((res, res), Image.LANCZOS))
        arm = np.array(Image.open(fa).convert('RGB').resize((res, res), Image.LANCZOS))
        nor = np.array(Image.open(fn).convert('RGB').resize((res, res), Image.LANCZOS))
        ao = arm[..., 0].astype(np.float32) / 255
        dif = np.clip(dif.astype(np.float32) * (0.55 + 0.45 * ao[..., None]), 0, 255).astype(np.uint8)
        lab = cv2.cvtColor(dif, cv2.COLOR_RGB2LAB).astype(np.float32)
        m = masks[scan] > 0
        mu, sd = lab[m].mean(0), lab[m].std(0)
        stats[scan] = (mu, sd)
    mL = np.mean([s[0][0] for s in stats.values()])
    for k, (scan, atlas) in enumerate(ROCK_SCANS.items()):
        fd, fn, fa = texture_files(SRC / scan)
        A, cs = ATLAS[atlas]
        idx = list(s for s, a in ROCK_SCANS.items() if a == atlas).index(scan)
        cx, cy = idx % 2, idx // 2
        inner = cs - 2 * PAD
        dif = np.array(Image.open(fd).convert('RGB').resize((inner, inner), Image.LANCZOS))
        arm = np.array(Image.open(fa).convert('RGB').resize((inner, inner), Image.LANCZOS))
        nor = np.array(Image.open(fn).convert('RGB').resize((inner, inner), Image.LANCZOS))
        ao = arm[..., 0].astype(np.float32) / 255
        dif = np.clip(dif.astype(np.float32) * (0.55 + 0.45 * ao[..., None]), 0, 255).astype(np.uint8)
        lab = cv2.cvtColor(dif, cv2.COLOR_RGB2LAB).astype(np.float32)
        mu, sd = stats[scan]
        # keep the photographed structure (grains, cracks, lichen), move the colour to Sierra granite
        kL = float(np.clip(20.0 / max(sd[0], 1e-3), 0.75, 1.35))
        lab[..., 0] = (lab[..., 0] - mu[0]) * kL + lab_t[0] + 0.35 * (mu[0] - mL)
        lab[..., 1] = (lab[..., 1] - mu[1]) * 0.45 + lab_t[1]
        lab[..., 2] = (lab[..., 2] - mu[2]) * 0.45 + lab_t[2]
        dif = cv2.cvtColor(np.clip(lab, 0, 255).astype(np.uint8), cv2.COLOR_LAB2RGB)
        for img, src in ((imgs[atlas][0], dif), (imgs[atlas][1], nor)):
            img[cy * cs:(cy + 1) * cs, cx * cs:(cx + 1) * cs] = cv2.copyMakeBorder(src, PAD, PAD, PAD, PAD, cv2.BORDER_WRAP)
    tex_dir.mkdir(parents=True, exist_ok=True)
    for a, (alb, nor) in imgs.items():
        Image.fromarray(alb).save(tex_dir / f'rocks_{a}_albedo.jpg', quality=92)
        Image.fromarray(nor).save(tex_dir / f'rocks_{a}_normal.png', optimize=False)
    return rgb_t


# ------------------------------------------------------------------------------------------
# placement
# ------------------------------------------------------------------------------------------
class Site:
    def __init__(self):
        zd = F.MODELS / 'yosemite_terrain' / 'zones'
        self.zm = json.loads((zd / 'zones.json').read_text())
        H, W = self.zm['height'], self.zm['width']
        self.H, self.W = H, W
        self.gz = np.fromfile(zd / 'ground_z.f32', '<f4').reshape(H, W).astype(np.float64)
        self.gzs = F.gblur(self.gz, 1.0).astype(np.float64)
        gy, gx = np.gradient(self.gzs)
        self.gx, self.gy = gx, -gy                 # d z / d X (east), d z / d Y (north)
        self.cls = np.load(F.RAW / 'classes.npy')
        self.water = np.load(F.RAW / 'water.npy')
        dem = np.load(F.RAW / 'dem_core.npy').astype(np.float64)
        sy, sx = np.gradient(F.gblur(dem, 0.7))
        self.slope = np.degrees(np.arctan(np.hypot(sx, sy)))
        self.wb = json.loads((F.RAW / 'world_build.json').read_text())
        self.spawns = np.array([[s['x'], s['y']] for s in self.wb['spawns'].values()])
        self.nT = self.wb['nT']
        self.ox, self.oy = self.zm['origin_x'], self.zm['origin_y']
        jj, ii = np.meshgrid(np.arange(W), np.arange(H))
        self.X, self.Y = self.ox + jj, self.oy - ii

    def _bil(self, a, x, y):
        j = np.clip(np.asarray(x, float) - self.ox, 0, self.W - 1.001)
        i = np.clip(self.oy - np.asarray(y, float), 0, self.H - 1.001)
        j0, i0 = np.floor(j).astype(int), np.floor(i).astype(int)
        fj, fi = j - j0, i - i0
        return (a[i0, j0] * (1 - fj) * (1 - fi) + a[i0, j0 + 1] * fj * (1 - fi) +
                a[i0 + 1, j0] * (1 - fj) * fi + a[i0 + 1, j0 + 1] * fj * fi)

    def z(self, x, y):
        return self._bil(self.gz, x, y)

    def normal(self, x, y):
        gx, gy = self._bil(self.gx, x, y), self._bil(self.gy, x, y)
        n = np.stack([-gx, -gy, np.ones_like(gx)], -1)
        return n / np.linalg.norm(n, axis=-1, keepdims=True)

    def dist(self, x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        d = np.full(np.shape(x), 1e9)
        for sx, sy in self.spawns:
            d = np.minimum(d, np.hypot(x - sx, y - sy))
        return d


def rot_align(n):
    """(k,3) unit normals -> (k,3,3) rotations taking +Z onto n (Rodrigues)."""
    n = np.asarray(n, float)
    z = np.array([0, 0, 1.0])
    v = np.cross(np.broadcast_to(z, n.shape), n)
    c = n[:, 2]
    K = np.zeros((len(n), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0] = -v[:, 2], v[:, 1], v[:, 2]
    K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -v[:, 0], -v[:, 1], v[:, 0]
    return np.eye(3) + K + K @ K * (1 / (1 + c))[:, None, None]


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    R = np.zeros((len(a), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1
    return R


def tilt(n, deg, rng):
    """perturb unit normals by a random tilt of up to deg degrees."""
    t = np.radians(deg) * np.sqrt(rng.random(len(n)))
    a = rng.uniform(0, 2 * np.pi, len(n))
    p = np.stack([np.cos(a) * np.sin(t), np.sin(a) * np.sin(t), np.cos(t)], 1)
    return np.einsum('kij,kj->ki', rot_align(n), p)


def powerlaw(rng, k, lo, hi, alpha):
    u = rng.random(k)
    return (lo ** -alpha - u * (lo ** -alpha - hi ** -alpha)) ** (-1 / alpha)


def frac_above(cut, lo, hi, alpha):
    cut = np.clip(cut, lo, hi)
    return (cut ** -alpha - hi ** -alpha) / (lo ** -alpha - hi ** -alpha)


def scatter(site, rng, mask, n0, lo, hi, alpha, dcut, weight=None):
    """Poisson scatter of power-law rocks over the 1 m cells of mask. dcut(d) = smallest size
    kept at distance d from the nearest spawn (sub-pixel rocks far away are not generated)."""
    ii, jj = np.nonzero(mask)
    x, y = site.X[ii, jj].astype(float), site.Y[ii, jj].astype(float)
    cut = np.maximum(dcut(site.dist(x, y)), lo)
    lam = n0 * frac_above(cut, lo, hi, alpha) * (1.0 if weight is None else weight[ii, jj])
    lam[cut >= hi] = 0
    k = rng.poisson(lam)
    cell = np.repeat(np.arange(len(k)), k)
    px = x[cell] + rng.uniform(-0.5, 0.5, len(cell))
    py = y[cell] + rng.uniform(-0.5, 0.5, len(cell))
    D = powerlaw(rng, len(cell), cut[cell], hi, alpha)
    return px, py, D


def footprint_mask(site, boulders, shrink=0.8):
    m = np.zeros((site.H, site.W), np.uint8)
    for b in boulders:
        cv2.circle(m, (int(round(b['col'])), int(round(b['row']))), max(1, int(round(b['r'] * shrink))), 1, -1)
    return m > 0


def place(site, protos, rng, stats_only=False):
    """-> list of instance dicts (arrays) per family."""
    objs = json.loads((F.RAW / 'objects.json').read_text())
    big = [i for i, p in enumerate(protos) if p['atlas'] == 'big']
    angular = [i for i, p in enumerate(protos) if p['scan'] in ('rock_moss_set_02', 'namaqualand_boulders_01')]
    rounded = [i for i, p in enumerate(protos) if p['scan'] in ('namaqualand_stones_01', 'namaqualand_rocks_01')]
    ext = np.array([p['ext'] for p in protos])
    fams = {}

    # --- 1. lidar boulders ---------------------------------------------------------------
    # A wide, low lidar bump (footprint radius > 1.8 m, height < ~half of it) is a pile of
    # blocks, not one pancake-shaped rock: it is filled with 2-6 scans of matching size.
    B = objs['boulders']
    sub = []                                    # (parent, x, y, r, h)
    for pi_, b in enumerate(B):
        x0, y0, r0, h0 = site.ox + b['col'], site.oy - b['row'], b['r'], b['h']
        if r0 > 1.8 and h0 / r0 < 0.55:
            n = int(np.clip(round((r0 / 1.7) ** 2), 2, 6))
            rs = r0 / math.sqrt(n) * 1.15
            pts = []
            for _ in range(200):
                if len(pts) == n:
                    break
                a_, rr = rng.uniform(0, 2 * np.pi), (r0 - rs) * math.sqrt(rng.random())
                px, py = x0 + rr * math.cos(a_), y0 + rr * math.sin(a_)
                if all(math.hypot(px - qx, py - qy) > 1.1 * rs for qx, qy in pts):
                    pts.append((px, py))
            for k_, (px, py) in enumerate(pts):
                fall = 1 - 0.35 * math.hypot(px - x0, py - y0) / max(r0, 1e-3)
                sub.append((pi_, px, py, rs * rng.uniform(0.85, 1.1), h0 * fall * rng.uniform(0.8, 1.05)))
        else:
            sub.append((pi_, x0, y0, r0, h0))
    k0 = len(B)
    pz_c = np.zeros(k0)
    pn = np.zeros((k0, 3))
    pg = np.zeros((k0, 2))
    for i, b in enumerate(B):                   # ground plane from a ring around the lidar bump
        x0, y0, r0 = site.ox + b['col'], site.oy - b['row'], b['r']
        ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        rr = np.r_[np.full(12, r0 + 1.0), np.full(12, r0 + 2.0)]
        px, py = x0 + rr * np.cos(ang), y0 + rr * np.sin(ang)
        pz = site.z(px, py)
        A_ = np.c_[np.ones(24), px - x0, py - y0]
        sol = np.linalg.lstsq(A_, pz, rcond=None)[0]
        res = pz - A_ @ sol
        keep = np.abs(res) < max(0.15, 2 * res.std())
        if keep.sum() >= 6:
            sol = np.linalg.lstsq(A_[keep], pz[keep], rcond=None)[0]
        pz_c[i], pg[i] = sol[0], sol[1:]
        pn[i] = np.array([-sol[1], -sol[2], 1]) / np.linalg.norm([-sol[1], -sol[2], 1])
    par = np.array([s_[0] for s_ in sub])
    bx = np.array([s_[1] for s_ in sub])
    by = np.array([s_[2] for s_ in sub])
    r = np.array([s_[3] for s_ in sub])
    h = np.array([s_[4] for s_ in sub])
    k = len(sub)
    px0 = np.array([site.ox + B[i]['col'] for i in par])
    py0 = np.array([site.oy - B[i]['row'] for i in par])
    zc = pz_c[par] + pg[par, 0] * (bx - px0) + pg[par, 1] * (by - py0)
    nrm = pn[par]
    # where the real ground under the rim drops below the fitted plane (lidar bump edges, steep
    # toe) the rock sinks by that much, so no rim is left floating over an air gap
    ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    rr = np.r_[np.full(16, 0.75), np.full(16, 1.0)][None] * r[:, None]
    rx, ry = bx[:, None] + rr * np.cos(np.r_[ang, ang]), by[:, None] + rr * np.sin(np.r_[ang, ang])
    plane = zc[:, None] + pg[par, 0][:, None] * (rx - bx[:, None]) + pg[par, 1][:, None] * (ry - by[:, None])
    zc = zc - np.clip((plane - site.z(rx, ry)).max(1), 0, 0.6 * h)
    bury = rng.uniform(0.2, 0.3, k)
    Hf = h / (1 - bury)
    asp_p = ext[big, 2] / (np.sqrt(ext[big, 0] * ext[big, 1]) / 2)
    asp = Hf / r
    w = np.exp(-np.log(asp[:, None] / asp_p[None]) ** 2 / (2 * 0.45 ** 2)) + 0.05
    w /= w.sum(1, keepdims=True)
    pid = np.array([big[rng.choice(len(big), p=wi)] for wi in w])
    sxy = 2 * r / np.sqrt(ext[pid, 0] * ext[pid, 1])
    S = np.stack([sxy * rng.uniform(0.9, 1.1, k), sxy * rng.uniform(0.9, 1.1, k), Hf / ext[pid, 2]], 1)
    lean = nrm * 0.5 + [0, 0, 0.5]
    lean = tilt(lean / np.linalg.norm(lean, axis=1, keepdims=True), 6, rng)
    d = site.dist(bx, by)
    theta = np.maximum(2 * r, Hf) / np.maximum(d, 3)
    lod = np.where(theta / LOD_BIAS > 0.08, 0, np.where(theta / LOD_BIAS > 0.025, 1, 2))
    fams['boulders'] = dict(pid=pid, S=S, n=lean, yaw=rng.uniform(0, 2 * np.pi, k), bury=bury * Hf,
                            x=bx, y=by, z=zc, lod=lod, col_lod=np.full(k, 2), vis='big', col='granite', D=2 * r)
    log(f'  lidar boulders: {k0} -> {k} scans ({int((np.bincount(par) > 1).sum())} bumps filled as piles)')
    bfoot = footprint_mask(site, B)

    # --- 2. talus fragments on granite slopes 15-40 deg --------------------------------
    naip = np.load(F.RAW / 'naip_core.npy').astype(np.float32)
    br = naip[..., :3].mean(-1)
    hp = br - F.gblur(br, 6.0)                                   # bright speckle vs 3 m surroundings
    ndvi = (naip[..., 3] - naip[..., 0]) / (naip[..., 3] + naip[..., 0] + 1)
    hp1 = cv2.resize(cv2.dilate(hp, np.ones((2, 2), np.uint8)), (site.W, site.H), interpolation=cv2.INTER_AREA)
    nd1 = cv2.resize(ndvi, (site.W, site.H), interpolation=cv2.INTER_AREA)
    wt = np.clip(1 + hp1 / 12, 0.25, 2.5) * np.where(nd1 > 0.25, 0.35, 1.0)
    gran = (site.cls == F.MAT['granite']) & ~bfoot
    tal = gran & (site.slope >= 15) & (site.slope <= 40)
    # the flatter toe of the apron (8-15 deg) next to talus gets a thinner spread of fragments
    toe = gran & (site.slope >= 8) & (site.slope < 15) & (cv2.dilate(tal.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0)
    wt = np.where(toe, 0.35 * wt, wt)
    tx, ty, tD = scatter(site, rng, tal | toe, TALUS_N0, 0.10, 0.8, TALUS_ALPHA,
                         lambda d: np.where(d < 40, 0.10, np.where(d < 450, np.minimum(0.70, 0.10 * (d / 40) ** 0.9), 1.0)), wt)
    k = len(tx)
    d = site.dist(tx, ty)
    th = tD / np.maximum(d, 3)
    use_big = (tD > 0.3) & (th > 0.006) & (rng.random(k) < 0.35)     # scans with 2k textures only up close
    pid = np.where(use_big, np.array(big)[rng.integers(0, len(big), k)], np.array(angular)[rng.integers(0, len(angular), k)])
    s = tD / np.sqrt(ext[pid, 0] * ext[pid, 1])
    S = np.stack([s * rng.uniform(0.85, 1.15, k), s * rng.uniform(0.85, 1.15, k), s * rng.uniform(0.7, 1.1, k)], 1)
    d = site.dist(tx, ty)
    th = tD / np.maximum(d, 3)
    thb = th / LOD_BIAS
    lod = np.where(thb > 0.03, 1, np.where(thb > 0.006, 2, np.where(thb > 0.004, 3, 4)))
    fams['talus'] = dict(pid=pid, S=S, n=tilt(site.normal(tx, ty), 12, rng), yaw=rng.uniform(0, 2 * np.pi, k),
                         bury=rng.uniform(0.2, 0.3, k) * S[:, 2] * ext[pid, 2], x=tx, y=ty, z=site.z(tx, ty),
                         lod=lod, col_lod=np.where(tD >= 0.25, 3, 4), vis=np.where(use_big, 'big', 'small'),
                         col='granite', D=tD)

    # --- 3. cobbles: riverbed (wet) and the river edge of the sand bars (dry) ------------
    rb = site.cls == F.MAT['riverbed']
    near_river = cv2.dilate((rb | site.water).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))) > 0
    sedge = (site.cls == F.MAT['sand_bank']) & near_river
    cdcut = lambda d: np.where(d < 30, 0.05, np.where(d < 150, np.minimum(0.2, 0.05 * (d / 30) ** 1.2), 1.0))  # noqa: E731
    for name, msk, n0, col, vis in (('cobbles_river', rb, COBBLE_N0[0], 'riverbed', 'wet'),
                                     ('cobbles_bank', sedge, COBBLE_N0[1], 'granite', 'small')):
        cx, cy, cD = scatter(site, rng, msk, n0, 0.05, 0.25, 1.5, cdcut)
        k = len(cx)
        pid = np.array(rounded)[rng.integers(0, len(rounded), k)]
        s = cD / np.sqrt(ext[pid, 0] * ext[pid, 1])
        S = np.stack([s * rng.uniform(0.85, 1.15, k), s * rng.uniform(0.85, 1.15, k), s * rng.uniform(0.5, 0.85, k)], 1)
        th = cD / np.maximum(site.dist(cx, cy), 3)
        fams[name] = dict(pid=pid, S=S, n=tilt(site.normal(cx, cy), 15, rng), yaw=rng.uniform(0, 2 * np.pi, k),
                          bury=rng.uniform(0.3, 0.45, k) * S[:, 2] * ext[pid, 2], x=cx, y=cy, z=site.z(cx, cy),
                          lod=np.where(th / LOD_BIAS > 0.02, 2, np.where(th / LOD_BIAS > 0.004, 3, 4)), col_lod=np.full(k, 4), vis=vis, col=col, D=cD)

    # --- 4. sparse gravel on dirt trails -------------------------------------------------
    tr = site.cls == F.MAT['dirt_trail']
    gx_, gy_, gD = scatter(site, rng, tr, GRAVEL_N0, 0.02, 0.06, 1.5,
                           lambda d: np.where(d < 40, 0.02, np.where(d < 250, 0.04, 1.0)))
    k = len(gx_)
    pid = np.array(rounded + angular)[rng.integers(0, len(rounded) + len(angular), k)]
    s = gD / np.sqrt(ext[pid, 0] * ext[pid, 1])
    S = np.stack([s * rng.uniform(0.8, 1.2, k), s * rng.uniform(0.8, 1.2, k), s * rng.uniform(0.5, 0.9, k)], 1)
    fams['gravel'] = dict(pid=pid, S=S, n=tilt(site.normal(gx_, gy_), 20, rng), yaw=rng.uniform(0, 2 * np.pi, k),
                          bury=rng.uniform(0.25, 0.4, k) * S[:, 2] * ext[pid, 2], x=gx_, y=gy_, z=site.z(gx_, gy_),
                          lod=np.where(gD / np.maximum(site.dist(gx_, gy_), 3) / LOD_BIAS > 0.004, 3, 4),
                          col_lod=np.where(gD >= 0.04, 4, -1), vis='small_ns', col='granite', D=gD)

    # far-away rocks (lowest level) only use stones whose coarsest mesh really is ~12 triangles
    cheap = [i for i in angular + rounded if protos[i]['lods'][4] is not None and len(protos[i]['lods'][4][3]) <= 16]
    for name in ('talus', 'gravel', 'cobbles_river', 'cobbles_bank'):
        f = fams[name]
        swap = (f['lod'] == 4) & np.array([protos[p]['lods'][4] is None or len(protos[p]['lods'][4][3]) > 16 for p in f['pid']])
        if swap.any():
            newp = np.array(cheap)[rng.integers(0, len(cheap), int(swap.sum()))]
            f['S'][swap] *= (np.sqrt(ext[f['pid'][swap], 0] * ext[f['pid'][swap], 1]) / np.sqrt(ext[newp, 0] * ext[newp, 1]))[:, None]
            f['bury'][swap] *= ext[newp, 2] / ext[f['pid'][swap], 2]
            f['pid'][swap] = newp
            if isinstance(f['vis'], np.ndarray):
                f['vis'][swap] = 'small'

    # spawn points stay clear of anything with collision (the robot is dropped there)
    for name, f in fams.items():
        dd = site.dist(f['x'], f['y'])
        rad = f['D'] / 2 if name == 'boulders' else 0
        keep = (dd - rad > SPAWN_CLEAR) | (f['col_lod'] < 0)
        for key, val in list(f.items()):
            if isinstance(val, np.ndarray) and len(val) == len(keep):
                f[key] = val[keep]
        if not np.all(keep):
            log(f'  {name}: {np.sum(~keep)} removed from spawn clearance')
    return fams


TALUS_N0 = 7.0           # talus fragments per m^2 (0.1-0.8 m) at unit NAIP weight, near the centre
COBBLE_N0 = (6.0, 3.0)   # cobbles per m^2: riverbed, sand-bar river edge
TALUS_ALPHA = 1.8       # power-law exponent of the talus size distribution N(>D) ~ D^-alpha
GRAVEL_N0 = 1.5          # gravel per m^2 on trails (2-6 cm)
SPAWN_CLEAR = 2.0        # m around every spawn point without colliding rocks


# ------------------------------------------------------------------------------------------
# meshes + world fragment
# ------------------------------------------------------------------------------------------
def instance_rot(f):
    return rot_align(f['n']) @ rot_z(f['yaw'])


def emit(protos, idx, f, R, lodkey, with_attr=True):
    """Transform instances idx of family f with their per-instance lod (array) -> V, VT, VN, F."""
    Vs, VTs, VNs, Fs, nv = [], [], [], [], 0
    lods = f[lodkey][idx]
    pids = f['pid'][idx]
    for (p, l) in sorted(set(zip(pids.tolist(), lods.tolist()))):
        sel = idx[(pids == p) & (lods == l)]
        lod = protos[p]['lods'][l]
        li = l
        while lod is None:                       # proto too small for that level: next coarser
            li += 1
            lod = protos[p]['lods'][li]
        V0, VT0, VN0, F0 = lod
        S = f['S'][sel][:, None, :]
        Rs = R[sel]
        t = np.stack([f['x'][sel], f['y'][sel], f['z'][sel]], 1) - Rs[:, :, 2] * f['bury'][sel][:, None]
        V = np.einsum('kij,knj->kni', Rs, V0[None] * S) + t[:, None, :]
        k = len(sel)
        Vs.append(V.reshape(-1, 3))
        Fs.append((F0[None] + (nv + np.arange(k) * len(V0))[:, None, None]).reshape(-1, 3))
        nv += k * len(V0)
        if with_attr:
            N = np.einsum('kij,knj->kni', Rs, VN0[None] / S)
            N /= np.linalg.norm(N, axis=2, keepdims=True)
            VNs.append(N.reshape(-1, 3))
            VTs.append(np.broadcast_to(VT0, (k,) + VT0.shape).reshape(-1, 2))
    if not Vs:
        return None
    cat = np.concatenate
    return cat(Vs), (cat(VTs) if with_attr else None), (cat(VNs) if with_attr else None), cat(Fs)


def write_obj(path, V, VT, VN, Fc):
    with open(path, 'w') as fh:
        fh.write('# swerve_sim_env yosemite_rocks (generated by addon_rocks.py)\n')
        np.savetxt(fh, V, fmt='v %.4f %.4f %.4f')
        if VT is not None:
            np.savetxt(fh, VT, fmt='vt %.5f %.5f')
            np.savetxt(fh, VN, fmt='vn %.3f %.3f %.3f')
            np.savetxt(fh, np.repeat(Fc + 1, 3, axis=1), fmt='f %d/%d/%d %d/%d/%d %d/%d/%d')
        else:                       # collision: gz-physics (dartsim) needs one normal per vertex
            np.savetxt(fh, VN, fmt='vn %.3f %.3f %.3f')
            np.savetxt(fh, np.repeat(Fc + 1, 2, axis=1), fmt='f %d//%d %d//%d %d//%d')


def material(atlas, rough=0.85, diffuse=1.0):
    a = f'model://yosemite_rocks/materials/textures/rocks_{atlas}_albedo.jpg'
    n = f'model://yosemite_rocks/materials/textures/rocks_{atlas}_normal.png'
    return (f'<material><ambient>{diffuse} {diffuse} {diffuse} 1</ambient><diffuse>{diffuse} {diffuse} {diffuse} 1</diffuse>'
            f'<specular>0.08 0.08 0.08 1</specular><pbr><metal><albedo_map>{a}</albedo_map><normal_map>{n}</normal_map>'
            f'<roughness>{rough}</roughness><metalness>0</metalness></metal></pbr></material>')


VIS = {   # visual key -> (atlas, cast shadows, material xml)
    'big': ('big', True, lambda: material('big')),
    'small': ('small', True, lambda: material('small')),
    'small_ns': ('small', False, lambda: material('small')),
    'wet': ('small', False, lambda: material('small', rough=0.3, diffuse=0.6)),   # wet cobbles under water
}


def build_rocks(protos, fams, site):
    mdir = OUT / 'meshes'
    mdir.mkdir(parents=True, exist_ok=True)
    for old in mdir.glob('*.obj'):
        old.unlink()
    for f in fams.values():
        f['R'] = instance_rot(f)
        if isinstance(f['vis'], str):
            f['vis'] = np.full(len(f['x']), f['vis'])
        f['tile'] = np.array([F.tile_of(x, y, site.nT) for x, y in zip(f['x'], f['y'])]).reshape(-1, 2)
    visuals, tri_tile, tri_lod = [], {}, {}
    for ti in range(site.nT):
        for tj in range(site.nT):
            for vk, (atlas, shadow, _) in VIS.items():
                parts = []
                for name, f in fams.items():
                    idx = np.nonzero((f['tile'][:, 0] == ti) & (f['tile'][:, 1] == tj) & (f['vis'] == vk))[0]
                    if len(idx):
                        e = emit(protos, idx, f, f['R'], 'lod')
                        if e:
                            parts.append(e)
                        for l in range(len(LOD_TRIS)):
                            sel = idx[f['lod'][idx] == l]
                            if len(sel):
                                tri_lod[l] = tri_lod.get(l, 0) + sum(len(protos[p]['lods'][l][3]) if protos[p]['lods'][l] is not None else 0 for p in f['pid'][sel])
                if not parts:
                    continue
                V = np.concatenate([p[0] for p in parts])
                VT = np.concatenate([p[1] for p in parts])
                VN = np.concatenate([p[2] for p in parts])
                offs = np.cumsum([0] + [len(p[0]) for p in parts[:-1]])
                Fc = np.concatenate([p[3] + o for p, o in zip(parts, offs)])
                name = f'rocks_{vk}_{ti}_{tj}'
                write_obj(mdir / f'{name}.obj', V, VT, VN, Fc)
                visuals.append((name, vk, len(Fc)))
                tri_tile[(ti, tj)] = tri_tile.get((ti, tj), 0) + len(Fc)
    cols = []
    for ck in ('granite', 'riverbed'):
        parts = []
        for name, f in fams.items():
            if f['col'] != ck:
                continue
            idx = np.nonzero(f['col_lod'] >= 0)[0]
            if len(idx):
                e = emit(protos, idx, f, f['R'], 'col_lod', with_attr=False)
                if e:
                    parts.append(e)
        if not parts:
            continue
        V = np.concatenate([p[0] for p in parts])
        offs = np.cumsum([0] + [len(p[0]) for p in parts[:-1]])
        Fc = np.concatenate([p[3] + o for p, o in zip(parts, offs)])
        write_obj(mdir / f'rocks_collision_{ck}.obj', V, None, smooth_normals(V, Fc), Fc)
        cols.append((ck, len(Fc)))
    return visuals, cols, tri_tile, tri_lod


def write_fragment(visuals, cols):
    g = F.mat(F.MAT['granite'])
    rb = dict(F.mat(F.MAT['granite']), name='riverbed_rock', mu=F.mat(F.MAT['riverbed'])['mu'], slip=0.0)
    L = ['<!-- replaces: yosemite_boulders -->',
         '  <!-- yosemite_rocks: photogrammetry rocks (Poly Haven, CC0) at the lidar boulders, talus,',
         '       river cobbles and trail gravel; generated by scripts/yosemite_real/addon_rocks.py -->',
         '  <model name="yosemite_rocks"><static>true</static><link name="rocks">']
    for name, vk, _ in visuals:
        atlas, shadow, mat = VIS[vk]
        L.append(f'    <visual name="{name}"><cast_shadows>{"true" if shadow else "false"}</cast_shadows>'
                 f'{F.mesh(f"model://yosemite_rocks/meshes/{name}.obj")}{mat()}</visual>')
    for ck, _ in cols:
        L.append(f'    <collision name="rocks_{ck}">{F.mesh(f"model://yosemite_rocks/meshes/rocks_collision_{ck}.obj")}'
                 f'{F.surface_xml(g if ck == "granite" else rb)}</collision>')
    L.append('  </link></model>')
    (OUT / 'world_fragment.sdf').write_text('\n'.join(L) + '\n')
    (OUT / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model><name>yosemite_rocks</name><version>1.0</version>'
        '<sdf version="1.11">model.sdf</sdf><description>Photogrammetry rocks (boulders, talus, cobbles, gravel) '
        'for the 1:1 Yosemite world; generated by scripts/yosemite_real/addon_rocks.py</description></model>\n')


# ------------------------------------------------------------------------------------------
# ground detail textures
# ------------------------------------------------------------------------------------------
def build_ground_detail():
    td = GD / 'materials' / 'textures'
    td.mkdir(parents=True, exist_ok=True)
    out = {}
    for cls, tid in GROUND.items():
        d = SRC / 'tex' / tid
        info = json.loads((d / 'info.json').read_text())
        ent = {}
        for src, key, ext in (('diff.jpg', 'albedo', 'jpg'), ('nor_gl.jpg', 'normal', 'png'), ('rough.jpg', 'roughness', 'jpg')):
            im = Image.open(d / src)
            im = im.convert('L') if key == 'roughness' else im.convert('RGB')
            if im.size != (2048, 2048):
                im = im.resize((2048, 2048), Image.LANCZOS)
            fn = f'{cls}_{key}.{ext}'
            if ext == 'jpg':
                im.save(td / fn, quality=93)
            else:
                im.save(td / fn)
            ent[key] = f'materials/textures/{fn}'
            if key == 'albedo':
                a = np.asarray(im, np.float32)
                ent['mean_srgb'] = [round(float(x), 1) for x in a.reshape(-1, 3).mean(0)]
        dims = info.get('dimensions') or [2000, 2000]
        ent.update(tile_metres=round(float(dims[0]) / 1000, 3), source=f'https://polyhaven.com/a/{tid}',
                   authors=list(info.get('authors', {})), licence='CC0 1.0', normal_convention='OpenGL (+Y up)')
        out[cls] = ent
    (GD / 'ground_detail.json').write_text(json.dumps(dict(
        note='Tileable photographic PBR textures per surface class (Poly Haven, CC0). Paths are relative '
             'to this folder; tile_metres = real-world size of one texture repeat. Generated by '
             'scripts/yosemite_real/addon_rocks.py', classes=out), indent=1))
    (GD / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model><name>yosemite_ground_detail</name><version>1.0</version>'
        '<sdf version="1.11">model.sdf</sdf><description>Photographic tileable ground textures per surface class '
        '(texture source for the terrain bake; no world fragment)</description></model>\n')
    L = ['# yosemite_ground_detail: sources', '',
         'All textures are from [Poly Haven](https://polyhaven.com) and licensed **CC0 1.0** (public domain).',
         'Re-encoded to 2048 px (albedo JPEG, OpenGL normal PNG, roughness JPEG), otherwise unchanged.', '',
         '| Class | Poly Haven asset | Author(s) | Real size of one tile |', '|---|---|---|---|']
    for cls, e in out.items():
        L.append(f'| {cls} | [{GROUND[cls]}]({e["source"]}) | {", ".join(e["authors"])} | {e["tile_metres"]} m |')
    (GD / 'ATTRIBUTION.md').write_text('\n'.join(L) + '\n')
    return out


def write_attribution(protos, counts):
    L = ['# yosemite_rocks: sources', '',
         'Rock geometry and photo textures are photogrammetry scans from [Poly Haven](https://polyhaven.com),',
         'licensed **CC0 1.0** (public domain). Processing (scripts/yosemite_real/addon_rocks.py):',
         'multi-rock scans split into single stones, decimated (quadric edge collapse, UV charts kept) to',
         '2000/400/80/24/12 triangles, ambient occlusion baked into the albedo, albedo colour moved to the',
         'colour of sunlit bare granite measured in the NAIP 2022-08-06 imagery of the site (photographed',
         'grain, cracks and lichen kept), textures packed into two atlases.', '',
         'Placement data: USGS 3DEP 1 m lidar (public domain) boulders, USDA NAIP 2022 (public domain).', '',
         '| Scan | Author(s) | Stones used | Source triangles |', '|---|---|---|---|']
    for scan in ROCK_SCANS:
        info = json.loads((SRC / scan / 'info.json').read_text())
        ps = [p for p in protos if p['scan'] == scan]
        L.append(f'| [{info.get("name", scan)}](https://polyhaven.com/a/{scan}) | {", ".join(info.get("authors", {}))} | '
                 f'{len(ps)} | {sum(p["src_tris"] for p in ps)} |')
    L += ['', 'Counts: ' + ', '.join(f'{k} {v}' for k, v in counts.items())]
    (OUT / 'ATTRIBUTION.md').write_text('\n'.join(L) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stats', action='store_true', help='placement statistics only')
    ap.add_argument('--no-fetch', action='store_true')
    ap.add_argument('--rebuild-protos', action='store_true', help='redo the decimation (else cached)')
    a = ap.parse_args()
    if not a.no_fetch:
        fetch()
    cache = SRC / 'protos_cache.npz'
    if a.rebuild_protos and cache.exists():
        cache.unlink()
    log('prototypes (decimation)')
    protos, masks = build_protos(cache)
    site = Site()
    rng = np.random.default_rng(20220806)
    log('placement')
    fams = place(site, protos, rng)
    counts = {k: int(len(f['x'])) for k, f in fams.items()}
    log('  counts', counts)
    for k, f in fams.items():
        col = f['col_lod'] >= 0
        log(f'  {k}: lod histogram {np.bincount(f["lod"], minlength=len(LOD_TRIS)).tolist()}, with collision {int(col.sum())},'
            f' size {np.round(np.percentile(f["D"], [0, 50, 100]), 3).tolist()} m')
    if a.stats:
        est = 0
        for k, f in fams.items():
            est += sum(len(protos[p]['lods'][l][3]) if protos[p]['lods'][l] is not None else LOD_TRIS[l]
                       for p, l in zip(f['pid'], f['lod']))
        log(f'  estimated visual triangles {est}')
        return
    log('atlases')
    build_atlases(masks, OUT / 'materials' / 'textures')
    log('meshes')
    visuals, cols, tri_tile, tri_lod = build_rocks(protos, fams, site)
    write_fragment(visuals, cols)
    write_attribution(protos, counts)
    log('  visuals', len(visuals), 'total tris', sum(v[2] for v in visuals))
    log('  tris per tile', {f'{k[0]}_{k[1]}': v for k, v in sorted(tri_tile.items())})
    log('  tris per LOD level (instances x level)', {LOD_TRIS[k]: v for k, v in sorted(tri_lod.items())})
    log('  collision', cols)
    log('ground detail textures')
    gd = build_ground_detail()
    log('  ', {k: v['tile_metres'] for k, v in gd.items()})
    log('done; now run ./fetch_yosemite_terrain.py --stage world')


if __name__ == '__main__':
    main()
