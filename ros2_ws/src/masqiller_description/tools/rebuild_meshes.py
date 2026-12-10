#!/usr/bin/env python3
"""Rebuild masqiller's missing visual meshes (meshes/visual/<occ>_1.stl, millimetres, Fusion local frame).

The Fusion export that generated this package was shipped without its STL files. This script rebuilds them:

1. A part from the earlier gigglesaurus export (rover_description/meshes/<name>.stl, metres) is used when its
   bounding box, after placement, matches this design's bounding box from massprops.json within TOL_MM.
   The old export mixes frames (some parts in CAD world, some in part-local), so both are tried.
2. Every other part (new in v4, or changed since) gets a stand-in with the exact world bounding box from
   massprops.json: a cylinder when two sides are equal and the part is long (lead screws, pins, axles),
   a bevelled box otherwise.

Output: one binary STL per occurrence plus mesh_sources.json saying which parts are real CAD and which
are stand-ins. Usage: rebuild_meshes.py [old_mesh_dir]
"""
import json, struct, sys, pathlib
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parent / 'meshes' / 'visual'
OLD = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else \
    pathlib.Path.home() / 'Documents/swerve_sim/gigglesaurus/src/rover_description/meshes'
TOL_MM = 2.5


def _rots():
    import itertools
    out = []
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product((1, -1), repeat=3):
            M = np.zeros((3, 3))
            for i, (j, g) in enumerate(zip(perm, sg)):
                M[i, j] = g
            if np.linalg.det(M) > 0:
                out.append(M)
    out.sort(key=lambda M: -np.trace(M))        # identity first
    return out


ROTS = _rots()

MP = json.load(open(HERE / 'massprops.json'))['occ']
TR = json.load(open(HERE / 'transforms.json'))


def load_stl(p):
    b = p.read_bytes()
    if b[:5] == b'solid' and b'facet' in b[:400]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode(errors='ignore').splitlines()
             if l.strip().startswith('vertex')]
        return np.array(v, float).reshape(-1, 3, 3)
    n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].astype(float).reshape(-1, 3, 3)


def save_stl(p, tris):
    tris = np.asarray(tris, np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    rec['n'], rec['v'] = n, tris.reshape(-1, 9)
    with open(p, 'wb') as f:
        f.write(b'masqiller rebuilt mesh'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


def transform(occ):
    T = np.array(TR[occ]) if occ in TR else np.hstack([np.eye(3), np.zeros((3, 1))])
    return T[:, :3], T[:, 3]


def bbox(v):
    v = v.reshape(-1, 3)
    return np.r_[v.min(0), v.max(0)]


def box_tris(lo, hi, bevel):
    """Closed box lo..hi with its 12 edges bevelled by `bevel` (reads as a machined part, not a debug box)."""
    b = np.minimum(bevel, 0.3 * (hi - lo))
    pts, tris = [], []
    # vertices of a bevelled box: for every corner sign, 3 points pulled in along two axes
    def P(s, ax):                      # corner s (signs), point on face `ax`
        p = np.where(np.array(s) > 0, hi, lo).astype(float)
        for k in range(3):
            if k != ax:
                p[k] -= s[k] * b[k]
        return p
    corners = [(sx, sy, sz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    # 6 faces (octagon-less: inset rectangles)
    for ax in range(3):
        for sgn in (-1, 1):
            cs = [c for c in corners if c[ax] == sgn]
            o = [k for k in range(3) if k != ax]
            cs.sort(key=lambda c: np.arctan2(c[o[1]], c[o[0]]))
            q = [P(c, ax) for c in cs]
            nrm = np.zeros(3); nrm[ax] = sgn
            if np.dot(np.cross(q[1] - q[0], q[2] - q[0]), nrm) < 0:
                q = q[::-1]
            tris += [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
    # 12 bevel strips + 8 corner triangles
    for c in corners:
        q = [P(c, ax) for ax in range(3)]
        if np.dot(np.cross(q[1] - q[0], q[2] - q[0]), np.array(c, float)) < 0:
            q = q[::-1]
        tris.append(q)
    for ax in range(3):                # edge parallel to axis `ax`
        o = [k for k in range(3) if k != ax]
        for s1 in (-1, 1):
            for s2 in (-1, 1):
                ca = [0, 0, 0]; ca[o[0]] = s1; ca[o[1]] = s2
                c0 = list(ca); c0[ax] = -1
                c1 = list(ca); c1[ax] = 1
                q = [P(c0, o[0]), P(c0, o[1]), P(c1, o[1]), P(c1, o[0])]
                out = np.zeros(3); out[o[0]] = s1; out[o[1]] = s2
                if np.dot(np.cross(q[1] - q[0], q[2] - q[0]), out) < 0:
                    q = q[::-1]
                tris += [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
    return np.array(tris)


def cyl_tris(lo, hi, axis, seg=32):
    c = 0.5 * (lo + hi)
    o = [k for k in range(3) if k != axis]
    r = 0.25 * ((hi - lo)[o[0]] + (hi - lo)[o[1]])
    a = np.linspace(0, 2 * np.pi, seg, endpoint=False)
    ring = np.zeros((seg, 3)); ring[:, o[0]] = c[o[0]] + r * np.cos(a); ring[:, o[1]] = c[o[1]] + r * np.sin(a)
    bot, top = ring.copy(), ring.copy()
    bot[:, axis], top[:, axis] = lo[axis], hi[axis]
    cb, ct = c.copy(), c.copy(); cb[axis], ct[axis] = lo[axis], hi[axis]
    tris = []
    for i in range(seg):
        j = (i + 1) % seg
        tris += [[bot[i], bot[j], top[j]], [bot[i], top[j], top[i]], [cb, bot[j], bot[i]], [ct, top[i], top[j]]]
    tris = np.array(tris)
    # orient outward
    for t in tris:
        n = np.cross(t[1] - t[0], t[2] - t[0])
        m = t.mean(0) - c
        m[axis] = 0 if abs(np.dot(n / max(np.linalg.norm(n), 1e-12), np.eye(3)[axis])) < 0.5 else m[axis]
        if np.dot(n, m) < 0:
            t[[1, 2]] = t[[2, 1]]
    return tris


def standin(occ):
    """Stand-in in world mm with the part's exact bbox, then moved to its local frame."""
    bb = np.array(MP[occ][3], float)
    lo, hi = bb[:3], bb[3:]
    d = hi - lo
    srt = np.argsort(d)
    if d[srt[2]] > 2.2 * d[srt[1]] and d[srt[1]] < 1.35 * d[srt[0]]:
        tris = cyl_tris(lo, hi, int(srt[2]))
        kind = 'cylinder'
    else:
        tris = box_tris(lo, hi, np.full(3, min(2.0, 0.15 * d.min())))
        kind = 'box'
    return tris, kind


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = {}
    for occ in sorted(MP):
        R, t = transform(occ)
        want = np.array(MP[occ][3], float)
        name = occ.split(':')[0]
        # a fresh Fusion export (ExportMasqillerMeshes) is named like the URDF (armBL_1.stl); the old one armBL.stl
        src = OLD / f"{occ.replace(':', '_')}.stl"
        if not src.exists():
            src = OLD / f'{name}.stl'
        local = None
        if src.exists():
            v = load_stl(src).reshape(-1, 3)
            v = v * (1.0 if np.abs(v).max() > 5.0 else 1000.0)    # metres -> mm when exported in metres
            # The old export saved parts in mixed frames (CAD world, part-local, or relative to their joint),
            # so position is not comparable. A part is the same part when its size along each axis matches
            # the v4 bounding box under some orientation: try the 24 axis-aligned rotations, alone and
            # composed with the part's own Fusion rotation; then centre it in the v4 bounding box.
            want_size = want[3:] - want[:3]
            best = None
            for Q in ROTS:
                for frame, M in (('world', Q), ('local', R @ Q)):
                    w = v @ M.T
                    bb = bbox(w)
                    err = float(np.abs((bb[3:] - bb[:3]) - want_size).max())
                    pen = err + (0.0 if np.allclose(Q, np.eye(3)) else 0.05)   # prefer no re-orientation
                    if best is None or pen < best[0]:
                        best = (pen, err, w, bb, frame, Q)
            _, err, w, bb, frame, Q = best
            if err <= max(TOL_MM, 0.015 * want_size.max()):
                w = w + (0.5 * (want[:3] + want[3:]) - 0.5 * (bb[:3] + bb[3:]))
                local = ((w - t) @ R).reshape(-1, 3, 3)
                report[occ] = {'source': 'cad', 'old_frame': frame, 'reoriented': not np.allclose(Q, np.eye(3)),
                               'size_err_mm': round(err, 2), 'tris': len(v) // 3}
            else:
                # v4 scaled the body group along its length (every such part by exactly 400/770 = 0.5195 in
                # y, from the 770 mm chassis down to 34 mm guides) while the leg modules are unchanged; so a
                # part whose size matches on at least one axis is the old CAD scaled per axis to its v4 size
                warped = None
                for frame, M in (('world', np.eye(3)), ('local', R)):
                    w = v @ M.T
                    bb = bbox(w)
                    so = bb[3:] - bb[:3]
                    d = np.abs(so - want_size)
                    ok = d <= max(TOL_MM, 0.015 * want_size.max())
                    sc = want_size / np.maximum(so, 1e-6)
                    if ok.sum() >= 1 and np.all((sc > 0.4) & (sc < 2.5)):
                        sc = np.where(ok, 1.0, sc)
                        c = 0.5 * (bb[:3] + bb[3:])
                        w = c + (w - c) * sc
                        k = int(np.argmax(np.abs(np.log(sc))))
                        warped = (w + (0.5 * (want[:3] + want[3:]) - c), frame, k, so[k], want_size[k])
                        break
                if warped is not None:
                    w, frame, k, so, sn = warped
                    local = ((w - t) @ R).reshape(-1, 3, 3)
                    report[occ] = {'source': 'cad_resized', 'old_frame': frame, 'axis': 'xyz'[k],
                                   'old_len_mm': round(float(so), 1), 'new_len_mm': round(float(sn), 1),
                                   'tris': len(v) // 3}
                else:
                    report[occ] = {'source': 'standin',
                                   'why': f'old CAD part has a different size in v4 (best size err {err:.1f} mm)'}
        else:
            report[occ] = {'source': 'standin', 'why': 'part not in the old export'}
        if local is None:
            tris, kind = standin(occ)
            local = (tris - t) @ R
            report[occ]['shape'] = kind
        save_stl(OUT / f"{occ.replace(':', '_')}.stl", local)
    (HERE.parent / 'meshes' / 'mesh_sources.json').write_text(json.dumps(report, indent=1))
    tot = sum(MP[o][0] for o in MP)
    for src in ('cad', 'cad_resized', 'standin'):
        oo = [o for o, r in report.items() if r['source'] == src]
        print(f'{src:12s} {len(oo):3d} parts  {100 * sum(MP[o][0] for o in oo) / tot:5.1f} % of the mass')
    for o, r in sorted(report.items()):
        if r['source'] == 'cad_resized':
            print(f'  resized  {o:34s} {r["axis"]}: {r["old_len_mm"]} -> {r["new_len_mm"]} mm')
    for o, r in sorted(report.items()):
        if r['source'] == 'standin':
            print(f'  stand-in {o:34s} {MP[o][0] * 1000:7.1f} g  {r["why"]}')


if __name__ == '__main__':
    main()
