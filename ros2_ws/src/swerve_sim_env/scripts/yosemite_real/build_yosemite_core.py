#!/usr/bin/env python3
"""Build worlds/yosemite_real/yosemite_core.sdf: the yosemite_terrain bounding box (the 1.2 x 1.2 km
lidar core: meadows, forest, Merced river) of yosemite.sdf, cut down for a high real-time factor.

Derived from the generated yosemite.sdf (run fetch_yosemite_terrain.py / addon_*.py first); nothing is
downloaded. What changes against yosemite.sdf:
  * removed: yosemite_backdrop (far valley walls + its collision rim) and yosemite_horizon (Sierra);
    replaced by four invisible collision walls on the box edges so a robot cannot fall off the core;
  * terrain collision: the per-material meshes are rebuilt from the installed zone rasters with an
    adaptive quadtree that keeps the full 1 m lidar detail inside DRIVE (the central 600 x 600 m,
    every spawn) and a coarser tolerance outside, and split into TILE m tiles so the broadphase only
    hands the few tiles under the robot to the narrowphase;
  * rock collision: the photogrammetry rock collision meshes split into the same tiles;
  * tree trunks: one <cylinder> per trunk instead of the 180k-triangle prism mesh, only inside the box;
  * the GUI far clip drops from 40 km to 3 km (nothing beyond the box any more).
Everything else (visual tiles, vegetation, rocks, puddles, river, TerrainZones, wind) is kept as is:
all of it already lies inside the box.

  ./build_yosemite_core.py                       # world + model yosemite_core + worlds.yaml entry
  ./build_yosemite_core.py --out /tmp/x.sdf --col orig --trees mesh     # measurement variants
  ./build_yosemite_core.py --fast --no-assets    # opt-in yosemite_core_fast (visual LOD outside the drive square)

Fast variant (--fast = --world-name yosemite_core_fast --out worlds/yosemite_real/yosemite_core_fast.sdf
--veg-density 0.3 --tex-scale 0.5 --visual-radius 300): same collision, physics, materials and spawns; inside
|x|,|y| <= --visual-radius every visual is unchanged; outside it the ground-cover / wetland tufts are thinned to
--veg-density and the textures used only out there are scaled by --tex-scale (see yosemite_lod.py). The default
yosemite_core is not affected by any of these flags.
"""
import argparse
import json
import pathlib
import re
import sys

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fetch_yosemite_terrain as F  # noqa: E402  (helpers + MATERIALS; main() is guarded)
import yosemite_lod  # noqa: E402  (opt-in visual LOD for the fast variant)

SRC = F.WORLDS / 'yosemite.sdf'
OUT = F.WORLDS / 'yosemite_core.sdf'
OUT_FAST = F.WORLDS / 'yosemite_core_fast.sdf'
CORE = F.MODELS / 'yosemite_core'
BOX = 599.5                 # yosemite_terrain bounding box: |x|, |y| <= 599.5 m (lidar posts)
TILE = 200.0                # collision tile edge (m)
DRIVE = 300.0               # |x|, |y| <= DRIVE keeps the 1 m collision detail
TOL_FAR = (0.10, 0.30)      # quadtree tolerance (flat, steep) outside DRIVE (inside: 0.02, 0.10 as in the build)


def read_obj(path):
    V, Fc = [], []
    with open(path) as fh:
        for ln in fh:
            if ln[:2] == 'v ':
                V.append(ln[2:].split()[:3])
            elif ln[:2] == 'f ':
                Fc.append([int(t.split('/')[0]) for t in ln[2:].split()[:3]])
    return np.array(V, float), np.array(Fc, np.int64) - 1


def tile_index(xy):
    n = int(np.ceil(2 * BOX / TILE))
    t = np.clip(np.floor((xy + BOX) / TILE).astype(int), 0, n - 1)
    return t[:, 0] * n + t[:, 1], n


def write_tiles(prefix, V, Fc, vn=None):
    """Split a mesh by triangle centroid into TILE x TILE m tiles; returns [(name, ntri)]."""
    cen = V[Fc].mean(1)
    keep = (np.abs(cen[:, 0]) <= BOX + 0.5) & (np.abs(cen[:, 1]) <= BOX + 0.5)
    Fc, cen = Fc[keep], cen[keep]
    tid, n = tile_index(cen[:, :2])
    out = []
    for t in np.unique(tid):
        sel = Fc[tid == t]
        extra = (vn,) if vn is not None else ()
        r = F.compact(V, sel, *extra)
        # dartsim drops any OBJ submesh without one normal per vertex (and ODE then aborts on the
        # empty trimesh), so meshes read without normals get computed ones
        nrm = r[2] if vn is not None else F.vertex_normals(r[0], r[1])
        name = f'{prefix}_{t // n}_{t % n}'
        F.write_obj(CORE / 'meshes' / f'{name}.obj', r[0], r[1], vn=nrm)
        out.append((name, len(sel)))
    return out


def quadtree_split_tol(z, cls, slope, drive_mask_fn):
    """fetch_yosemite_terrain.quadtree_mesh with the tolerance chosen per block: build tolerance
    inside the drive area, TOL_FAR outside."""
    fine = F.quadtree_mesh(z, cls, 0.02, 0.10, slope)
    coarse = F.quadtree_mesh(z, cls, TOL_FAR[0], TOL_FAR[1], slope)
    H, W = z.shape
    out = {}
    for src, want_fine in ((fine, True), (coarse, False)):
        for c, f in src.items():
            # decide per 16-post root block (every quadtree leaf lies inside one), so the fine and
            # coarse leaves tile the lattice without gaps or overlaps
            i0, j0 = (f // W).min(1), (f % W).min(1)          # leaf corner (row, col)
            i, j = np.minimum(i0 // 16 * 16 + 8, H - 1), np.minimum(j0 // 16 * 16 + 8, W - 1)
            m = drive_mask_fn(i, j) == want_fine
            out.setdefault(c, []).append(f[m])
    return {c: np.concatenate(v) for c, v in out.items()}


def build_terrain_collision(col_mode):
    zdir = F.MODELS / 'yosemite_terrain' / 'zones'
    zm = json.loads((zdir / 'zones.json').read_text())
    H, W = zm['height'], zm['width']
    cls = np.fromfile(zdir / 'classes.u8', np.uint8).reshape(H, W)
    zbed = np.fromfile(zdir / 'ground_z.f32', '<f4').reshape(H, W).astype(np.float64)
    sink = np.array([m[8] for m in F.MATERIALS])
    zcol = zbed - sink[cls]
    dem = np.load(F.RAW / 'dem_core.npy').astype(np.float64)
    gy, gx = np.gradient(F.gblur(dem, 0.7))
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    X = zm['origin_x'] + np.arange(W) * zm['res']
    Y = zm['origin_y'] - np.arange(H) * zm['res']
    XX, YY = np.meshgrid(X, Y)
    if col_mode == 'tiled':
        faces = F.quadtree_mesh(zcol, cls, 0.02, 0.10, slope)
    else:   # 'coarse': full detail inside DRIVE only
        faces = quadtree_split_tol(zcol, cls, slope,
                                   lambda i, j: (np.abs(X[j]) <= DRIVE) & (np.abs(Y[i]) <= DRIVE))
    ncol = F.grid_normals(zcol, zm['res']).reshape(-1, 3)
    vall = np.stack([XX, YY, zcol], -1).reshape(-1, 3)
    out = []
    for c, f in sorted(faces.items()):
        nm = F.MATERIALS[c][1]
        pre = 'col' if col_mode == 'coarse' else 'colt'     # colt_*: full-detail variant (measurements only)
        out += [(nm, c, name, nt) for name, nt in write_tiles(f'{pre}_{nm}', vall, f, ncol)]
    return out


def trunk_cylinders():
    """The trunk collision mesh is 7533 hexagonal prisms of 14 vertices (2 rings of 6 + 2 cap centres)."""
    V, _ = read_obj(F.MODELS / 'yosemite_trees' / 'meshes' / 'trunks_collision.obj')
    assert len(V) % 14 == 0, 'unexpected trunk mesh layout'
    P = V.reshape(-1, 14, 3)
    c = P[:, :12, :2].mean(1)
    r = np.linalg.norm(P[:, :6, :2] - c[:, None], axis=2).max(1)
    zb, zt = P[:, :12, 2].min(1), P[:, :12, 2].max(1)
    keep = (np.abs(c[:, 0]) <= BOX) & (np.abs(c[:, 1]) <= BOX)
    return [(x, y, (a + b) / 2, rr, b - a) for (x, y), rr, a, b in zip(c[keep], r[keep], zb[keep], zt[keep])], int((~keep).sum())


def cut_model(s, name):
    m = re.search(rf'\n  <model name="{name}">.*?</model>\n', s, re.S)
    assert m, name
    return s[:m.start()] + '\n' + s[m.end():]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--col', default='coarse', choices=['orig', 'tiled', 'coarse'])
    ap.add_argument('--trees', default='cyl', choices=['mesh', 'cyl'])
    ap.add_argument('--rocks', default='tiled', choices=['orig', 'tiled'])
    ap.add_argument('--detector', default=None, help='override <collision_detector> (ode | bullet)')
    ap.add_argument('--shadows', default='true', choices=['true', 'false'])
    ap.add_argument('--world-name', default='yosemite_core')
    ap.add_argument('--no-assets', action='store_true', help='reuse meshes already in models/yosemite_core')
    ap.add_argument('--no-config', action='store_true', help='do not touch worlds.yaml')
    ap.add_argument('--fast', action='store_true',
                    help='opt-in fast variant: yosemite_core_fast with the LOD defaults below (drive area unchanged)')
    ap.add_argument('--veg-density', type=float, default=None,
                    help='keep this fraction of the ground/wetland tufts OUTSIDE --visual-radius (fast default 0.3)')
    ap.add_argument('--tex-scale', type=float, default=None,
                    help='scale textures used only OUTSIDE --visual-radius (fast default 0.5)')
    ap.add_argument('--visual-radius', type=float, default=None,
                    help='half side (m) of the square where every visual stays as built (fast default 300 = DRIVE)')
    a = ap.parse_args()
    if a.fast:
        if a.world_name == 'yosemite_core':
            a.world_name = 'yosemite_core_fast'
        if a.out == str(OUT):
            a.out = str(OUT_FAST)
        a.veg_density = 0.3 if a.veg_density is None else a.veg_density
        a.tex_scale = 0.5 if a.tex_scale is None else a.tex_scale
    a.veg_density = 1.0 if a.veg_density is None else a.veg_density
    a.tex_scale = 1.0 if a.tex_scale is None else a.tex_scale
    a.visual_radius = DRIVE if a.visual_radius is None else a.visual_radius

    s = SRC.read_text()
    s = s.replace('<world name="yosemite_real">', f'<world name="{a.world_name}">', 1)
    s = s.replace('<!-- GENERATED by scripts/yosemite_real/fetch_yosemite_terrain.py: do not edit by hand.',
                  '<!-- GENERATED by scripts/yosemite_real/build_yosemite_core.py from yosemite.sdf: do not edit by hand.\n'
                  f'     yosemite_core: only the yosemite_terrain box (|x|,|y| <= {BOX} m), built for speed '
                  f'(col={a.col}, trees={a.trees}, rocks={a.rocks}).', 1)
    for name in ('yosemite_backdrop', 'yosemite_horizon'):
        s = cut_model(s, name)
    s = s.replace('<far>40000</far>', '<far>3000</far>')
    if a.detector:
        s, k = re.subn(r'<collision_detector>\w+</collision_detector>', f'<collision_detector>{a.detector}</collision_detector>', s)
        assert k == 1
    if a.shadows == 'false':
        s = s.replace('<shadows>true</shadows>', '<shadows>false</shadows>')
        s = re.sub(r'(<light type="directional" name="sun">\s*)<cast_shadows>true</cast_shadows>', r'\1<cast_shadows>false</cast_shadows>', s)

    (CORE / 'meshes').mkdir(parents=True, exist_ok=True)
    (CORE / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model><name>yosemite_core</name><version>1.0</version><sdf version="1.11">model.sdf</sdf>'
        '<description>Collision assets of worlds/yosemite_real/yosemite_core.sdf (build_yosemite_core.py): tiled '
        'per-material terrain collision and tiled rock collision.</description></model>\n')
    info = {}
    surf = {m[1]: F.surface_xml(F.mat(m[0])) for m in F.MATERIALS}

    # --- terrain collision ---------------------------------------------------------------
    if a.col != 'orig':
        cache = CORE / f'col_{a.col}.json'
        if a.no_assets and cache.exists():
            tiles = json.loads(cache.read_text())
        else:
            for p in (CORE / 'meshes').glob(('col' if a.col == 'coarse' else 'colt') + '_*.obj'):
                p.unlink()
            tiles = build_terrain_collision(a.col)
            cache.write_text(json.dumps(tiles))
        cols = '\n'.join(f'    <collision name="{name}"><!-- {nt} tris -->{F.mesh(f"model://yosemite_core/meshes/{name}.obj")}{surf[nm]}</collision>'
                         for nm, c, name, nt in tiles)
        s, k = re.subn(r'(    <collision name="\w+"><!-- \d+ tris --><geometry><mesh><uri>model://yosemite_terrain/meshes/col_\w+\.obj</uri>.*?</collision>\n)+',
                       lambda _: cols + '\n', s, flags=re.S)
        assert k == 1
        info['terrain_col'] = dict(tiles=len(tiles), tris=sum(t[3] for t in tiles))

    # --- rock collision --------------------------------------------------------------------
    if a.rocks == 'tiled':
        for kind in ('granite', 'riverbed'):
            m = re.search(rf'    <collision name="rocks_{kind}"><geometry><mesh><uri>model://yosemite_rocks/meshes/rocks_collision_{kind}\.obj</uri></mesh></geometry>(<surface>.*?</surface>)</collision>\n', s, re.S)
            assert m, kind
            cache = CORE / f'rocks_{kind}.json'
            if a.no_assets and cache.exists():
                tl = json.loads(cache.read_text())
            else:
                V, Fc = read_obj(F.MODELS / 'yosemite_rocks' / 'meshes' / f'rocks_collision_{kind}.obj')
                tl = write_tiles(f'rocks_{kind}', V, Fc)
                cache.write_text(json.dumps(tl))
            rep = ''.join(f'    <collision name="{name}"><!-- {nt} tris -->{F.mesh(f"model://yosemite_core/meshes/{name}.obj")}{m.group(1)}</collision>\n'
                          for name, nt in tl)
            s = s[:m.start()] + rep + s[m.end():]
            info[f'rocks_{kind}'] = dict(tiles=len(tl), tris=sum(t[1] for t in tl))

    # --- tree trunks -------------------------------------------------------------------------
    if a.trees == 'cyl':
        m = re.search(r'    <collision name="trunks"><geometry><mesh><uri>model://yosemite_trees/meshes/trunks_collision\.obj</uri></mesh></geometry>(<surface>.*?</surface>)</collision>\n', s, re.S)
        assert m
        cyl, dropped = trunk_cylinders()
        rep = ''.join(f'    <collision name="trunk_{i}"><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose><geometry><cylinder>'
                      f'<radius>{r:.3f}</radius><length>{h:.2f}</length></cylinder></geometry>{m.group(1)}</collision>\n'
                      for i, (x, y, z, r, h) in enumerate(cyl))
        s = s[:m.start()] + rep + s[m.end():]
        info['trunks'] = dict(cylinders=len(cyl), dropped_outside_box=dropped)

    # --- box walls (replace the backdrop collision rim) -------------------------------------
    walls = []
    for nm, (x, y, sx, sy) in dict(n=(0, BOX + 1, 2 * BOX + 4, 2), s=(0, -BOX - 1, 2 * BOX + 4, 2),
                                   e=(BOX + 1, 0, 2, 2 * BOX + 4), w=(-BOX - 1, 0, 2, 2 * BOX + 4)).items():
        walls.append(f'<collision name="wall_{nm}"><pose>{x} {y} 300 0 0 0</pose><geometry><box><size>{sx} {sy} 700</size></box></geometry></collision>')
    s = s.replace('  <model name="merced_river_surface">',
                  '  <!-- invisible walls on the box edges (the core has no ground beyond them) -->\n'
                  '  <model name="yosemite_core_walls"><static>true</static><link name="walls">' + ''.join(walls) + '</link></model>\n'
                  '  <model name="merced_river_surface">', 1)

    # --- opt-in visual LOD outside the drive square (fast variant) ---------------------------
    if a.veg_density < 1.0 or a.tex_scale < 1.0:
        s, info['lod'] = yosemite_lod.apply(s, F.MODELS, CORE, a.visual_radius, a.veg_density, a.tex_scale)
        s = s.replace(f'built for speed (col={a.col}', f'built for speed (visual LOD outside +-{a.visual_radius:g} m: '
                      f'veg {a.veg_density:g}, tex {a.tex_scale:g}; col={a.col}', 1)

    pathlib.Path(a.out).write_text(s)
    print(json.dumps(dict(out=a.out, col=a.col, trees=a.trees, rocks=a.rocks, **info)))

    # --- registry ------------------------------------------------------------------------------
    fast = pathlib.Path(a.out).resolve() == OUT_FAST.resolve()
    if not a.no_config and (pathlib.Path(a.out).resolve() == OUT.resolve() or fast):
        cfg = F.CONFIG / 'worlds.yaml'
        txt = cfg.read_text()
        reg = yaml.safe_load(txt)
        y = reg['yosemite']
        spawns = {k: v for k, v in y['spawns'].items() if abs(v['x']) <= BOX and abs(v['y']) <= BOX}
        entry = dict(sdf=f'worlds/yosemite_real/{pathlib.Path(a.out).name}', world_name=a.world_name,
                     spawn=dict(y['spawn']), spawns=spawns, bridge=y['bridge'],
                     description='Yosemite core: the 1.2 x 1.2 km yosemite_terrain box of the yosemite world '
                                 'without backdrop/horizon, tiled collision, cylinder trunks (build_yosemite_core.py)',
                     wind_links=y.get('wind_links', ['base_link']), extra_nodes=[])
        key = 'yosemite_core_fast' if fast else 'yosemite_core'
        if fast:
            entry['description'] = ('Yosemite core, fast visuals: yosemite_core with ground-cover/wetland tufts thinned and '
                                    'textures scaled OUTSIDE the +-300 m drive square only (build_yosemite_core.py --fast)')
        marker = f'\n# {key}: appended by build_yosemite_core.py (re-run it after fetch_yosemite_terrain.py)\n'
        parts = txt.split(marker)
        rest = parts[1].split('\n# yosemite_core', 1) if len(parts) > 1 else ['']
        tail = ('\n# yosemite_core' + rest[1]) if len(rest) > 1 else ''      # keep the other appended entry
        txt = parts[0].rstrip('\n') + '\n' + marker + yaml.safe_dump({key: entry}, sort_keys=False) + tail
        cfg.write_text(txt)
        print(f'worlds.yaml: {key} with spawns', ', '.join(spawns))


if __name__ == '__main__':
    main()
