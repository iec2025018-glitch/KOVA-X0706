#!/usr/bin/env python3
"""Offline tier of the masqiller regression suite (no sim). Prints REGRESS lines (see rlib.py).

  python3 offline.py [section ...]      sections: motor imu slope slip lint xacro mesh compile (default: all)

motor    motor_model.py math against the hand formula (stall torque, holdable slope asin(4 tau / (m g r)), driver
         presets, static load seen in full = the effort_scale 2.0 bug)
imu      imu_fusion.py --selftest
slope    slope_test.classify() on synthetic traces (steady climb, stall, rocking in place, success, slide)
slip     slip/analyze.py replay of slip/data/*.jsonl through the live detector core: detection and latency
lint     get_logger().warn( anywhere in ~/ros2_ws/src (rclpy here only has .warning())
xacro    xacro of the URDF for sensor_mount v1 / v2 and electronics:=true, with parse and tree checks
mesh     every collision .obj under swerve_sim_env/models: vn count == v count and > 0 faces
compile  compile() of every .py under ~/ros2_ws/src and masqiller_tests (no .pyc written)
"""
import glob
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rlib import HOME, TESTS, WS_SRC, emit  # noqa: E402

MM_YAML = os.path.join(WS_SRC, 'swerve_sim_env', 'config', 'masqiller_models', 'motor_model.yaml')
G, M_ROBOT, R_WHEEL = 9.81, 14.96, 0.040        # hand formula constants (PROGRESS_LOG: m g r / 4 = 1.467 N m)


def skip(prefix, reason):
    print('REGRESS_SKIP ' + json.dumps(dict(prefix=prefix, reason=reason)), flush=True)


# ------------------------------------------------------------------------------------------------ motor model
def sec_motor():
    import yaml
    sys.path.insert(0, os.path.join(WS_SRC, 'swerve_sim_env', 'scripts', 'roboterrain'))
    import motor_model as MM
    cfg = yaml.safe_load(open(MM_YAML))
    c0 = cfg['motor_model']
    # configuration guards (bug 1: effort_scale 2.0 doubled every static load)
    emit('offline.motor.cfg.effort_scale', c0.get('effort_scale'), 'motor_model.yaml effort_scale')
    emit('offline.motor.cfg.inertial_effort_ratio', c0.get('inertial_effort_ratio'), 'motor_model.yaml')
    emit('offline.motor.cfg.default_variant', c0.get('variant'), 'motor_model.yaml variant')
    emit('offline.motor.cfg.default_driver', c0.get('driver'), 'motor_model.yaml driver')
    for d in ('vnh5019', 'l298n'):
        p = cfg['drivers'][d]
        emit(f'offline.motor.preset.{d}', f"drop {p['driver_drop_v']} V, R {p['driver_resistance_ohm']} ohm, "
             f"I_lim {p['current_limit_a']} A", 'drivers: preset in motor_model.yaml')

    def motor(variant, driver):
        c = dict(c0)
        c.update(cfg['drivers'][driver] if driver else dict(driver_drop_v=0.0, driver_resistance_ohm=0.0))
        c['vehicle_mass_kg'] = M_ROBOT
        return MM.Motor(cfg['variants'][variant], c, 0.01)

    def model_stall(variant, driver, V=12.0):
        """Load torque at which the model's steady motoring line w_line reaches 0 (bisection on Motor.step)."""
        lo, hi = 0.0, 2.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            m = motor(variant, driver)
            m.step(0.01, 10.0, 0.0, V, eff_dir=mid)
            if m.w_line > 1e-9:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    for variant, driver in [('jgb37_520_12v_330rpm', None), ('jgb37_520_12v_330rpm', 'vnh5019'),
                            ('jgb37_520_12v_330rpm', 'l298n'), ('jgb37_520_12v_330rpm_eta06', 'vnh5019'),
                            ('jgb37_520_12v_107rpm', 'vnh5019'), ('jgb37_520_12v_107rpm_enc', 'vnh5019')]:
        ts = model_stall(variant, driver)
        tag = f"{variant.replace('jgb37_520_12v_', '')}.{driver or 'nodriver'}"
        emit(f'offline.motor.stall_torque.{tag}', ts, 'model steady line w_line = 0 at this load (Motor.step)', 'N m')
        hold = math.degrees(math.asin(min(1.0, 4 * ts / (M_ROBOT * G * R_WHEEL))))
        emit(f'offline.motor.hold_slope.{tag}', hold, 'asin(4 tau_stall / (m g r)) from the model stall torque', 'deg')

    # bug 1 directly: a static per-wheel effort (robot held on a slope, no acceleration) must become the full load
    for a in (5, 10):
        e = M_ROBOT * G * R_WHEEL / 4 * math.sin(math.radians(a))
        m = motor(c0['variant'], c0.get('driver'))
        for _ in range(400):                                  # 4 s at 100 Hz: the 0.3 s effort filter has settled
            m.filt(0.01, e)
            m.step(0.01, 0.0, 0.0, 12.0, eff_dir=m.eff_f)
        emit(f'offline.motor.static_load.{a}deg', abs(m.tau_L), f'model tau_load for a held per-wheel effort {e:.4f} N m',
             'N m')


# ------------------------------------------------------------------------------------------------ IMU fusion
def sec_imu():
    t0 = time.time()
    p = subprocess.run([sys.executable, os.path.join(WS_SRC, 'masqiller_description', 'scripts', 'imu_fusion.py'),
                        '--selftest'], capture_output=True, text=True, timeout=600)
    txt = p.stdout + p.stderr
    ok = p.returncode == 0 and 'SELFTEST PASS' in txt
    emit('offline.imu_fusion.selftest', 'PASS' if ok else 'FAIL', f'rc {p.returncode}, {time.time() - t0:.0f} s')
    try:
        d = json.loads(txt[txt.index('{'):txt.rindex('}') + 1])
        emit('offline.imu_fusion.fused_gyro_err_dps_rms', d.get('fused_gyro_err_dps_rms'), 'seeded selftest', 'deg/s')
        emit('offline.imu_fusion.b_fault_flagged_fraction', d.get('b_fault_flagged_fraction'), 'seeded selftest')
    except ValueError:
        emit('offline.imu_fusion.fused_gyro_err_dps_rms', None, 'no JSON in selftest output')


# ------------------------------------------------------------------------------------------------ slope classifier
def sec_slope():
    sys.path.insert(0, TESTS)
    import slope_test

    def trace(xs, pitch_deg=5.0):
        return [[x, 0.0, 0.0, 0.0, -math.radians(pitch_deg), 0.0] for x in xs]

    a = 10
    ca = math.cos(math.radians(a))
    cases = {
        # steady climb at 0.1 m/s along the board, still climbing at the end of the 6 s window
        'steady_climb': trace([0.10 + 0.15 * k if k < 6 else 1.0 + 0.05 * ca * (k - 6) for k in range(12)]),
        # stalled at the bottom of the board
        'stall': trace([0.10 + 0.15 * k if k < 6 else 1.20 for k in range(12)]),
        # rocking in place (107 rpm at 25 deg, PROGRESS_LOG 11 Dec): +v_end over 2 s but not every step gains ground
        # (v_end over 2 s = 0.07 m/s > 0.03, which the old 2-sample rule called 'slow')
        'rocking': trace([0.10 + 0.15 * k for k in range(6)] + [1.15, 1.25, 1.22, 1.32, 1.29, 1.39]),
        'success': trace([0.10 + 0.15 * k for k in range(12)]),
    }
    for name, up in cases.items():
        p1 = up[-1]
        hold_log = [p1] * 10
        r = slope_test.classify(a, up, p1, p1, hold_log)
        emit(f'offline.slope_classifier.{name}', r['outcome'], f"v_end {r['v_end_mps']} progress {r['progress_m']}")
    up = cases['stall']
    p2 = list(up[-1]); p2[0] -= 0.05                         # slid 50 mm back down during the hold
    r = slope_test.classify(a, up, up[-1], p2, [up[-1]] * 10)
    emit('offline.slope_classifier.slide', r['outcome'], f"creep {r['creep_mm']} mm")


# ------------------------------------------------------------------------------------------------ slip replay
def sec_slip(min_age_s=300):
    d = os.path.join(TESTS, 'slip')
    sys.path.insert(0, d)
    import analyze
    files = sorted(f for f in glob.glob(os.path.join(d, 'data', '*.jsonl')) if not f.endswith('_gt.jsonl'))
    if not files:
        skip('offline.slip.', 'no slip/data/*.jsonl')
        return
    for f in files:
        stem = os.path.basename(f)[:-6]
        pre = f'offline.slip.{stem}.'
        gtf = f.replace('.jsonl', '_gt.jsonl')
        age = time.time() - max(os.path.getmtime(f), os.path.getmtime(gtf) if os.path.exists(gtf) else 0)
        if age < min_age_s:
            skip(pre, f'{os.path.basename(f)} modified {age:.0f} s ago (recording in progress?)')
            continue
        h = hashlib.sha1()
        for p in (f, gtf):
            if os.path.exists(p):
                h.update(str(os.path.getsize(p)).encode())
                with open(p, 'rb') as fh:
                    h.update(fh.read(1 << 20))
        emit(pre + 'data_fingerprint', h.hexdigest()[:12], 'size + first MB of the jsonl (+ _gt); changes when re-recorded',
             warn_only=True, source=f'slip/data/{os.path.basename(f)} as recorded by the slip agent')
        t0 = time.time()
        rows = analyze.load(f)
        outs, _ = analyze.replay(rows, {})
        names = [dd['name'] for t, k, dd, sc in rows if k == 'scenario']
        # recording quality: scenarios without any Gazebo ground truth cannot be scored (v330: the gt logger's first
        # sample came at 30.9 s sim, after pit_drive_in had ended and after pit_wheel_in's drive start)
        has_gt = {sc for t, k, dd, sc in rows if k == 'gt'}
        nogt = [nm for nm in names if nm not in has_gt]
        emit(pre + 'scenarios_without_gt', len(nogt), ', '.join(nogt) or 'every scenario has ground truth', mode='eq',
             warn_only=True, source='recording quality of the slip data file')
        lat = []
        for nm in names:
            r = analyze.scenario_metrics(nm, rows, outs)
            if r['expect'] == 'none':
                emit(pre + f'{nm}.false_alarms', r['false_alarms'], f"normal driving {r.get('drive_s')} s", mode='eq')
            else:
                emit(pre + f'{nm}.detected', r.get('detect') is not None, f"expect {r['expect']}, first {r.get('first')}")
                if r.get('detect') is not None:
                    emit(pre + f'{nm}.detect_s', r['detect'], f"first {r['expect']} after the drive start", 's', tol=0.15)
                if r.get('latency') is not None:         # undefined without a ground-truth event
                    emit(pre + f'{nm}.latency_s', r['latency'], f"gt_event {r.get('gt_event')} s, detect {r.get('detect')} s", 's', tol=0.1)
                if r.get('latency') is not None:
                    lat.append(r['latency'])
        emit(pre + 'max_latency_s', max(lat) if lat else None, f'over {len(lat)} scenarios with a gt event; gate < 0.5 s', 's')
        emit(pre + 'replay_wall_s', time.time() - t0, 'replay time (info)', 's', mode='info')


# ------------------------------------------------------------------------------------------------ lint
def sec_lint():
    pat = re.compile(r'get_logger\(\)\s*\.\s*warn\s*\(')
    hits = []
    for dp, dn, fn in os.walk(WS_SRC):
        dn[:] = [x for x in dn if x not in ('.git', '__pycache__')]
        for f in fn:
            p = os.path.join(dp, f)
            try:
                if os.path.getsize(p) > 5_000_000:
                    continue
                with open(p, 'rb') as fh:
                    head = fh.read()
                if b'\0' in head[:4096]:
                    continue
                for i, line in enumerate(head.decode('utf-8', 'replace').splitlines(), 1):
                    if pat.search(line):
                        hits.append(f'{os.path.relpath(p, WS_SRC)}:{i}')
            except OSError:
                pass
    emit('offline.lint.get_logger_warn', len(hits), '; '.join(hits[:10]) or 'none in ~/ros2_ws/src')


# ------------------------------------------------------------------------------------------------ xacro
def sec_xacro():
    share = os.path.join(WS_SRC, 'masqiller_description')
    xa = os.path.join(share, 'urdf', 'masqiller.urdf.xacro')
    configs = {'v1': ['sensor_mount:=v1'], 'v2': ['sensor_mount:=v2'],
               'v2_electronics': ['sensor_mount:=v2', 'electronics:=true']}
    for name, args in configs.items():
        pre = f'offline.xacro.{name}.'
        p = subprocess.run(['xacro', xa, 'sim:=true'] + args, capture_output=True, text=True, timeout=120)
        if p.returncode != 0:
            emit(pre + 'ok', False, p.stderr[-300:])
            continue
        try:
            root = ET.fromstring(p.stdout)
        except ET.ParseError as e:
            emit(pre + 'ok', False, f'XML parse error {e}')
            continue
        links = [l.get('name') for l in root.findall('link')]
        joints = root.findall('joint')
        problems = []
        if len(set(links)) != len(links):
            problems.append('duplicate link names')
        children = set()
        for j in joints:
            pa, ch = j.find('parent'), j.find('child')
            if pa is None or ch is None or pa.get('link') not in links or ch.get('link') not in links:
                problems.append(f"joint {j.get('name')} has a missing parent/child link")
                continue
            if ch.get('link') in children:
                problems.append(f"link {ch.get('link')} has two parents")
            children.add(ch.get('link'))
        roots = [l for l in links if l not in children]
        if len(roots) != 1:
            problems.append(f'{len(roots)} root links {roots[:4]}')
        mass = sum(float(i.find('mass').get('value')) for i in root.iter('inertial') if i.find('mass') is not None)
        emit(pre + 'ok', not problems and root.get('name') == 'masqiller', '; '.join(problems) or f'root {roots[0]}')
        emit(pre + 'links', len(links), 'link count')
        emit(pre + 'joints', len(joints), 'joint count')
        emit(pre + 'mass_kg', mass, 'sum of link masses', 'kg')
        emit(pre + 'sensors', len(list(root.iter('sensor'))), 'gazebo <sensor> count (sim:=true)')
    # sensor_mount:=v1 must reproduce the checked-in URDF (apart from xacro's header comment)
    p = subprocess.run(['xacro', xa, 'sensor_mount:=v1'], capture_output=True, text=True, timeout=120)
    ref = open(os.path.join(share, 'urdf', 'masqiller.urdf')).read()
    strip = lambda s: re.sub(r'<!--.*?autogenerated by xacro.*?-->', '', s, flags=re.S)  # noqa: E731
    emit('offline.xacro.v1_matches_masqiller_urdf', strip(p.stdout) == strip(ref),
         'xacro sensor_mount:=v1 vs urdf/masqiller.urdf (header comment ignored)')


# ------------------------------------------------------------------------------------------------ meshes
def sec_mesh():
    base = os.path.join(WS_SRC, 'swerve_sim_env')
    models = os.path.join(base, 'models')
    refs = set()
    for f in glob.glob(os.path.join(base, 'worlds', '**', '*.sdf'), recursive=True) + \
            glob.glob(os.path.join(models, '**', '*.sdf'), recursive=True):
        s = open(f, errors='replace').read()
        for col in re.findall(r'<collision.*?</collision>', s, re.S):
            refs.update(u for u in re.findall(r'<uri>\s*(.*?)\s*</uri>', col) if u.endswith('.obj'))
    paths, missing = set(), []
    for u in refs:
        rel = u[len('model://'):] if u.startswith('model://') else u
        hit = [p for p in glob.glob(os.path.join(models, '*', rel)) + glob.glob(os.path.join(models, rel))
               if os.path.exists(p)]
        if not hit and u.startswith('model://'):
            missing.append(u)
        paths.update(hit)
    for p in glob.glob(os.path.join(models, '**', '*.obj'), recursive=True):
        if os.path.basename(p).startswith(('col_', 'colt_', 'rocks_collision')):
            paths.add(p)
    bad = []
    for p in sorted(paths):
        b = open(p, 'rb').read()
        v = b.count(b'\nv ') + b.startswith(b'v ')
        vn = b.count(b'\nvn ') + b.startswith(b'vn ')
        f = b.count(b'\nf ') + b.startswith(b'f ')
        if v != vn or f == 0:
            bad.append(f'{os.path.relpath(p, models)} v {v} vn {vn} f {f}')
    emit('offline.mesh.collision_obj_bad', len(bad), '; '.join(bad[:8]) or f'{len(paths)} collision .obj checked')
    emit('offline.mesh.collision_obj_missing', len(missing), '; '.join(sorted(missing)[:8]) or 'all referenced meshes exist')
    emit('offline.mesh.collision_obj_count', len(paths), 'collision .obj files checked (info)', mode='info')


# ------------------------------------------------------------------------------------------------ compile
def sec_compile():
    bad, n = [], 0
    for r in (WS_SRC, TESTS):
        for dp, dn, fn in os.walk(r):
            dn[:] = [x for x in dn if x not in ('.git', '__pycache__', 'build', 'install', 'log')]
            for f in fn:
                if f.endswith('.py'):
                    p = os.path.join(dp, f)
                    n += 1
                    try:
                        compile(open(p, 'rb').read(), p, 'exec')
                    except Exception as e:  # noqa: BLE001
                        bad.append(f'{p.replace(HOME, "~")}: {type(e).__name__} {e}'[:160])
    emit('offline.compile.failures', len(bad), '; '.join(bad[:6]) or f'{n} files compile')
    emit('offline.compile.files', n, 'python files compiled (info)', mode='info')


SECTIONS = dict(motor=sec_motor, imu=sec_imu, slope=sec_slope, slip=sec_slip, lint=sec_lint, xacro=sec_xacro,
                mesh=sec_mesh, compile=sec_compile)

if __name__ == '__main__':
    want = sys.argv[1:] or list(SECTIONS)
    for s in want:
        t0 = time.time()
        try:
            SECTIONS[s]()
        except Exception as e:  # noqa: BLE001  a crashed section must show up as a failure, not stop the others
            import traceback
            traceback.print_exc()
            emit(f'offline.{s}.section_error', f'{type(e).__name__}: {e}', 'section raised')
        print(f'section {s}: {time.time() - t0:.1f} s', flush=True)
