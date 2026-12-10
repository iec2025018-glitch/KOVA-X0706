#!/usr/bin/env python3
"""Assess the built Yosemite world: is the ground real 3-D terrain with per-surface contact physics,
or 'a picture on the floor'?  Read-only - safe to run beside a live simulation.

  assess_yosemite.py                 # static checks + attach to a running sim (default partition)
  assess_yosemite.py --no-live       # files only
  GZ_PARTITION=x assess_yosemite.py  # attach to a sim in another partition

Writes ~/swerve_metrics/yosemite_tests/assessment_<time>.md and prints the same report.
"""
import argparse, json, math, os, re, subprocess, sys, time, pathlib
import numpy as np

PKG = pathlib.Path(__file__).resolve().parents[2]
if not (PKG / 'models').is_dir():                      # installed (symlink) layout
    PKG = pathlib.Path(os.path.realpath(__file__)).parents[2]
MODELS = PKG / 'models/yosemite_real'
DATA = PKG / 'data/yosemite_real'
WORLD = PKG / 'worlds/yosemite_real/yosemite.sdf'
OUT = pathlib.Path.home() / 'swerve_metrics/yosemite_tests'
CLASSES = ['dry_meadow', 'wet_marsh', 'granite', 'sand_bank', 'forest_duff', 'dirt_trail', 'asphalt', 'riverbed']
REAL = {  # what each class is in the field (for the report)
    'dry_meadow': 'grass sod on sandy loam (Leidig/Cook meadow)',
    'wet_marsh': 'saturated sedge meadow / swamp, peaty clay',
    'granite': 'exfoliated granite slab and talus',
    'sand_bank': 'Merced point-bar sand',
    'forest_duff': 'pine-needle duff over loam',
    'dirt_trail': 'compacted trail dirt',
    'asphalt': 'Northside/Southside Drive pavement',
    'riverbed': 'wet sand & cobbles in the river channel',
}
lines = []


def out(s=''):
    print(s)
    lines.append(s)


def blur(a, k):
    """box blur, k odd, edges replicated (numpy only)"""
    p = k // 2
    b = np.pad(a, p, mode='edge')
    c = b.cumsum(0).cumsum(1)
    c = np.pad(c, ((1, 0), (1, 0)))
    return (c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]) / (k * k)


def sample_obj_vertices(path, every=40):
    vs = []
    with open(path, 'rb') as fh:
        n = 0
        for ln in fh:
            if ln[:2] == b'v ':
                if n % every == 0:
                    vs.append(ln[2:].split())
                n += 1
            elif ln[:1] == b'f':
                break
    return np.array(vs, dtype=np.float64), n


def static_checks():
    zinfo = json.loads((MODELS / 'yosemite_terrain/zones/zones.json').read_text())
    W, H, res = zinfo['width'], zinfo['height'], zinfo['res']
    gz = np.fromfile(MODELS / 'yosemite_terrain/zones/ground_z.f32', np.float32).reshape(H, W).astype(np.float64)
    cl = np.fromfile(MODELS / 'yosemite_terrain/zones/classes.u8', np.uint8).reshape(H, W)
    sdf = WORLD.read_text()
    meta = json.loads((DATA / 'meta.json').read_text()) if (DATA / 'meta.json').exists() else {}

    out('## 1. Is the ground real terrain?')
    out(f'- Collision ground = USGS 3DEP **1 m lidar DEM**, {W} x {H} m, {res:g} m posts '
        f'({W * H / 1e6:.2f} M samples).')
    out(f'- Relief inside the drivable core: {gz.min():.1f} .. {gz.max():.1f} m '
        f'(**{gz.max() - gz.min():.0f} m** of real elevation change: valley floor up the talus of the north wall).')
    gy, gx = np.gradient(gz, res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    pct = np.percentile(slope, [50, 90, 99])
    out(f'- Slope: median {pct[0]:.1f} deg, 90 % {pct[1]:.1f} deg, 99 % {pct[2]:.1f} deg, max {slope.max():.0f} deg; '
        f'{(slope > 15).mean() * 100:.1f} % of the area is steeper than 15 deg, {(slope > 30).mean() * 100:.1f} % steeper than 30 deg.')
    rough = gz - blur(gz, 9)
    drv = slope < 25
    out(f'- Drivable area (slope < 25 deg): {drv.mean() * 100:.0f} %. Its micro-relief (height minus 9 m mean) has '
        f'RMS {rough[drv].std() * 100:.1f} cm, 99th percentile {np.percentile(np.abs(rough[drv]), 99) * 100:.0f} cm: '
        'hummocks, banks, ruts and boulders as measured by the lidar, not a flat plane.')
    dem_p = DATA / 'dem_core.npy'
    if dem_p.exists():
        dem = np.load(dem_p).astype(np.float64)
        if dem.shape == gz.shape:
            z0 = float(np.median(dem - gz))
            d = (dem - z0) - gz
            out(f'- Collision height vs raw USGS lidar: median offset {z0:.1f} m (world origin), '
                f'differences RMS {np.sqrt((d ** 2).mean()) * 100:.1f} cm; the only intended change is the river carve '
                f'(up to {d.max():.2f} m deep) where the lidar saw the water surface.')
    # per material collision meshes
    out()
    out('## 2. Surfaces: separate collision geometry + physics per material')
    out('| surface | real-world material | area (core) | collision tris | mu | slip | collision sits below lidar |')
    out('|---|---|---|---|---|---|---|')
    for i, name in enumerate(CLASSES):
        m = re.search(rf'<collision name="{name}"><!-- (\d+) tris -->.*?<mu>([\d.e+-]+)</mu>.*?<slip1>([\d.e+-]+)</slip1>', sdf)
        area = (cl == i).mean() * 100
        if not m:
            out(f'| {name} | {REAL[name]} | {area:.1f} % | (missing) | | | |')
            continue
        objp = MODELS / f'yosemite_terrain/meshes/col_{name}.obj'
        sink = ''
        if objp.exists():
            v, _ = sample_obj_vertices(objp)
            if len(v):
                jj = np.clip(np.round((v[:, 0] - zinfo['origin_x']) / res).astype(int), 0, W - 1)
                ii = np.clip(np.round((zinfo['origin_y'] - v[:, 1]) / res).astype(int), 0, H - 1)
                own = cl[ii, jj] == i
                dz = (gz[ii, jj] - v[:, 2])[own]
                if len(dz):
                    sink = f'{np.median(dz) * 100:.1f} cm'
        out(f'| {name} | {REAL[name]} | {area:.1f} % | {int(m.group(1)):,} | {float(m.group(2)):.2f} | '
            f'{float(m.group(3)):.2f} | {sink} |')
    out('- The lidar surface is split by the classified land cover. Each piece is its own <collision> with its own '
        'friction/slip, so the physics engine reports *which* soil a wheel touches (see section 4).')
    out('- "Sits below lidar" is the static sinkage: soft soils carry the robot lower, like a wheel rut in real ground.')
    # rolling resistance etc from the TerrainZones block
    tz = re.search(r'<plugin filename="swerve-terrain-zones-system".*?</plugin>', sdf, re.S)
    if tz:
        out()
        out('Soil forces applied by the TerrainZones system plugin (per wheel, every 2 ms physics step):')
        out('| surface | rolling-resistance coeff | viscous drag N/(m/s) | vertical damping N/(m/s) |')
        out('|---|---|---|---|')
        for m in re.finditer(r'<surface [^>]*?name="(\w+)"[^>]*?crr="([\d.]+)"[^>]*?c_visc="([\d.]+)"[^>]*?c_vert="([\d.]+)"', tz.group(0)):
            out(f'| {m.group(1)} | {m.group(2)} | {m.group(3)} | {m.group(4)} |')
        if not re.search(r'crr=', tz.group(0)):
            out('(parameters in a format this report does not parse; see the world SDF)')
    out()
    out('## 3. Real objects with geometry (not painted)')
    objs = json.loads((DATA / 'objects.json').read_text()) if (DATA / 'objects.json').exists() else {}
    tr, bo = objs.get('trees', []), objs.get('boulders', [])
    if tr:
        kinds = {}
        for t in tr:
            kinds[t['kind']] = kinds.get(t['kind'], 0) + 1
        hs = np.array([t['h'] for t in tr])
        out(f'- **{len(tr)} trees** at the positions their crowns occupy in the 0.6 m NAIP photo '
            f'({", ".join(f"{k} {v}" for k, v in sorted(kinds.items()))}), heights {hs.min():.0f}-{hs.max():.0f} m '
            f'(median {np.median(hs):.0f} m). Trunks have collision (the robot hits them); foliage does not.')
    if bo:
        rs = np.array([b['r'] for b in bo])
        hb = np.array([b['h'] for b in bo])
        out(f'- **{len(bo)} boulders** detected as lidar bumps above the local ground, radius {rs.min():.1f}-{rs.max():.1f} m, '
            f'height {hb.min():.1f}-{hb.max():.1f} m, each with collision.')
    frags = sorted(MODELS.glob('*/world_fragment.sdf'))
    if frags:
        out(f'- Add-on layers in this build: {", ".join(f.parent.name for f in frags)}.')
    out()
    out('## 4. Weather and air')
    m = re.search(r'<wind><linear_velocity>([^<]+)</linear_velocity>', sdf)
    if m:
        v = np.array(m.group(1).split(), float)
        out(f'- Mean wind (ERA5, same month): {np.hypot(*v[:2]):.1f} m/s from {(math.degrees(math.atan2(-v[0], -v[1])) % 360):.0f} deg; '
            'gusts added by WindEffects and applied to the robot body as drag.')
    m = re.search(r'<atmosphere type="adiabatic">(.*?)</atmosphere>', sdf, re.S)
    if m:
        out('- Atmosphere: adiabatic model ' + ' '.join(re.sub(r'\s+', ' ', m.group(1)).split())[:160])
    w = DATA / 'world_build.json'
    if w.exists():
        wb = json.loads(w.read_text())
        ws = wb.get('weather') or {}
        if ws:
            out('- Weather summary: ' + ', '.join(f'{k}={v}' for k, v in list(ws.items())[:8]))
    return cl, gz, zinfo


def gz_echo(topic, timeout=4.0):
    try:
        r = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', topic], capture_output=True, text=True, timeout=timeout)
        return r.stdout
    except Exception:
        return ''


def live_checks(cl, gz, zinfo):
    out()
    out('## 5. Live check of the running simulation')
    try:
        tl = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=6).stdout.split()
    except Exception:
        tl = []
    if '/world/yosemite_real/stats' not in tl:
        out('- No Yosemite simulation found in this partition (start one with `ros2 launch swerve_sim_env sim.launch.py`).')
        return
    st = gz_echo('/world/yosemite_real/stats')
    m = re.search(r'real_time_factor: ([\d.e+-]+)', st)
    out(f'- Real-time factor right now: **{float(m.group(1)):.3f}**' if m else '- RTF: n/a')
    od = gz_echo('/ground_truth/odom')
    pos = re.search(r'position \{\s*x: ([-\d.e+]+)\s*y: ([-\d.e+]+)\s*z: ([-\d.e+]+)', od)
    if pos:
        x, y, z = map(float, pos.groups())
        j = int(round((x - zinfo['origin_x']) / zinfo['res']))
        i = int(round((zinfo['origin_y'] - y) / zinfo['res']))
        here = CLASSES[cl[i, j]] if 0 <= i < cl.shape[0] and 0 <= j < cl.shape[1] else 'outside core'
        out(f'- Robot at x={x:.1f} y={y:.1f} z={z:.2f}, land-cover map says **{here}**.')
    out('| wheel | touching collision | contact depth | contact normal (tilt) |')
    out('|---|---|---|---|')
    for w in ('fl', 'fr', 'rl', 'rr'):
        c = gz_echo(f'/contact/{w}', 3.0)
        names = re.findall(r'name: "([^"]+)"', c)
        other = [n for n in names if 'swerve_rig' not in n]
        dep = re.findall(r'depth: ([-\d.e+]+)', c)
        nrm = re.search(r'normal \{\s*(?:x: ([-\d.e+]+))?\s*(?:y: ([-\d.e+]+))?\s*(?:z: ([-\d.e+]+))?', c)
        tilt = ''
        if nrm:
            nx, ny, nz = (float(g) if g else 0.0 for g in nrm.groups())
            tilt = f'{math.degrees(math.acos(max(-1, min(1, nz / max(1e-9, math.sqrt(nx*nx+ny*ny+nz*nz)))))):.1f} deg'
        if other:
            out(f'| {w} | `{other[0]}` | {float(dep[0]) * 1000:.2f} mm | {tilt} |' if dep else f'| {w} | `{other[0]}` | | {tilt} |')
        else:
            out(f'| {w} | (airborne / no contact this sample) | | |')
    s = gz_echo('/terrain/surface', 3.0)
    m = re.search(r'data: "([^"]*)"', s)
    if m:
        out(f'- TerrainZones per-wheel report: `{m.group(1)}` (number = soil resistance force in N; 0 when stationary).')


def drive_results():
    out()
    out('## 6. Measured drive tests (10 s at 0.6 m/s, latest log per surface)')
    best = {}
    for p in sorted(OUT.glob('drive_*.json')):
        try:
            best[p.stem[6:]] = json.loads(p.read_text())
        except Exception:
            pass
    if not best:
        out('- none yet: run `ros2 run swerve_sim_env test_yosemite.sh marsh 0.6 10.0`')
        return
    out('| spawn | main surface | distance m | mean speed m/s | slip | soil resistance N/wheel | max roll / pitch deg | climb m | RTF |')
    out('|---|---|---|---|---|---|---|---|---|')
    for sp, d in sorted(best.items()):
        surf = d.get('surfaces') or {}
        main_s = max(surf, key=surf.get) if surf else ''
        rn = (d.get('resistance_N_per_wheel') or {}).get(main_s, '')
        out(f'| {sp} | {main_s} ({surf.get(main_s, 0) * 100:.0f} %) | {d.get("distance_m", 0):.2f} | '
            f'{d.get("mean_speed_ms", 0):.2f} | {d.get("slip_ratio", 0):.3f} | {rn} | '
            f'{d.get("max_abs_roll_deg", 0):.1f} / {d.get("max_abs_pitch_deg", 0):.1f} | {d.get("dz_m", 0):+.2f} | '
            f'{d.get("rtf_during_drive", 0):.2f} |')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--no-live', action='store_true')
    a = ap.parse_args()
    out(f'# Yosemite world assessment - {time.strftime("%Y-%m-%d %H:%M")}')
    out(f'World: `{WORLD}`')
    out()
    cl, gz, zinfo = static_checks()
    if not a.no_live:
        live_checks(cl, gz, zinfo)
    drive_results()
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / f'assessment_{time.strftime("%Y%m%d_%H%M%S")}.md'
    p.write_text('\n'.join(lines) + '\n')
    print(f'\n[report saved to {p}]')


if __name__ == '__main__':
    main()
