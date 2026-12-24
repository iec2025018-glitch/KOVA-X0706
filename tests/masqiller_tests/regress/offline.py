#!/usr/bin/env python3
"""Offline tier of the masqiller regression suite (no sim). Prints REGRESS lines (see rlib.py).

  python3 offline.py [section ...]      sections: motor imu slope slip lint cmdlint xacro mesh compile (default: all)

motor    motor_model.py math against the hand formula (stall torque, holdable slope asin(4 tau / (m g r)), driver
         presets, static load seen in full = the effort_scale 2.0 bug)
imu      imu_fusion.py --selftest
slope    slope_test.classify() on synthetic traces (steady climb, stall, rocking in place, success, slide)
slip     slip/analyze.py replay of slip/data/*.jsonl through the live detector core: detection and latency
lint     get_logger().warn( anywhere in ~/ros2_ws/src (rclpy here only has .warning())
cmdlint  test loops that publish /cmd_vel and block on a `gz` subprocess (swerve_driver cmd_timeout 0.5 s)
xacro    xacro of the URDF for sensor_mount v1 / v2 and electronics:=true, with parse and tree checks
mesh     every collision .obj under swerve_sim_env/models: vn count == v count and > 0 faces
compile  compile() of every .py under ~/ros2_ws/src and masqiller_tests (no .pyc written)
"""
import ast
import glob
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
import types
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
        # gt that starts after a scenario's drive start gives a wrong gt_event reference (v330 pit_wheel_in: -0.499 s);
        # such latencies are invalid and not emitted
        gt0, drive0 = {}, {}
        for t, k, dd, sc in rows:
            if k == 'gt':
                gt0.setdefault(sc, t)
            elif k == 'mark' and isinstance(dd, dict) and dd.get('ev') == 'drive':
                drive0.setdefault(sc, t)
        late = [nm for nm in names if nm in gt0 and nm in drive0 and gt0[nm] > drive0[nm] + 0.05]
        emit(pre + 'scenarios_gt_late', len(late), ', '.join(f'{nm} (gt from {gt0[nm] - drive0[nm]:+.2f} s)' for nm in late) or
             'gt covers every drive start', mode='eq', warn_only=True, source='recording quality of the slip data file')
        lat = []
        for nm in names:
            if nm in nogt or nm in late:                 # cannot be scored against ground truth: not baselined
                skip(pre + f'{nm}.', f'{nm}: gt {"missing" if nm in nogt else "starts after the drive start"} in {stem}; '
                                     're-record it with the gt wait')
                continue
            r = analyze.scenario_metrics(nm, rows, outs)
            if r['expect'] == 'none':
                emit(pre + f'{nm}.false_alarms', r['false_alarms'], f"normal driving {r.get('drive_s')} s", mode='eq')
            else:
                emit(pre + f'{nm}.detected', r.get('detect') is not None, f"expect {r['expect']}, first {r.get('first')}")
                if r.get('detect') is not None:
                    emit(pre + f'{nm}.detect_s', r['detect'], f"first {r['expect']} after the drive start", 's', tol=0.15)
                # undefined without a ground-truth event; invalid when gt started after the drive start
                if r.get('latency') is not None and nm not in late:
                    emit(pre + f'{nm}.latency_s', r['latency'], f"gt_event {r.get('gt_event')} s, detect {r.get('detect')} s", 's', tol=0.1)
                    lat.append(r['latency'])
        # a dataset without stuck scenarios (e.g. v06: slopes / flat / low-mu only) has no latency to judge: report the
        # count instead of a None that would read as a failure (11 Dec)
        emit(pre + 'gt_event_scenarios', len(lat), 'scenarios with a ground-truth stuck event', mode='info')
        if lat:
            emit(pre + 'max_latency_s', max(lat), f'over {len(lat)} scenarios with a gt event; gate < 0.5 s', 's',
                 mode='max', limit=0.5, pinned=True, source='slip/stuck gate (PROGRESS_LOG): flag a stuck wheel in < 0.5 s')
        emit(pre + 'replay_wall_s', time.time() - t0, 'replay time (info)', 's', mode='info')


# ------------------------------------------------------------------------------------------------ motor ratio limit
PRE_RATIO = os.path.join(TESTS, 'results', 'motor_model.py.pre_ratio')
MM_PY = os.path.join(WS_SRC, 'swerve_sim_env', 'scripts', 'roboterrain', 'motor_model.py')


def _load_src(name, path):
    import importlib.machinery
    import importlib.util
    sp = importlib.util.spec_from_file_location(name, path, loader=importlib.machinery.SourceFileLoader(name, path))
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    return m


def sec_ratio():
    """Ratio-preserving limit (coordinator, 11 Dec ~03:10: MotorModel.ratio_caps + Motor.step(cap)). Drives four
    Motor objects without ROS the way MotorModel.step does (filt, common load, ratio_caps, step with the cap).
    (a) equal requests: bit-identical to results/motor_model.py.pre_ratio for a seeded random effort / request run;
    (b) arc [3.3, 6.9, 3.3, 6.9] rad/s under a fixed common load: every wheel reaches the same fraction of its request,
        and that fraction equals the old code's slowest wheel (the cap must not over-limit)."""
    import random
    import yaml
    cur = _load_src('mm_cur', MM_PY)
    cfg = yaml.safe_load(open(MM_YAML))
    emit('offline.motor.cfg.ratio_preserving_limit', cfg['motor_model'].get('ratio_preserving_limit'), 'motor_model.yaml',
         source='coordinator fix 11 Dec (flat-arc stall found by the slip agent)')

    RATIO_VARIANT = 'jgb37_520_12v_330rpm'

    def run(mod, reqs, effs, load=None, dt=0.01, V=12.0):
        c = dict(cfg['motor_model'])
        c.update(cfg['drivers'][c['driver']])
        # Pinned to the 520 (24 Dec 2026, 555 switch): at 0.085/0.095 N m the 555 never saturates, so the
        # fraction would be a trivial 1.0 and the ratio-preserving limiter would go untested.
        M = [mod.Motor(cfg['variants'][RATIO_VARIANT], c, dt) for _ in range(4)]
        n = types.SimpleNamespace(m=M, W=list('abcd'), faults={}, c=c, req=None)
        w = [0.0] * 4
        n.g = lambda x: (w[n.W.index(x)], 0.0)
        caps_fn = getattr(getattr(mod, 'MotorModel', None), 'ratio_caps', None)
        hist = []
        for req, eff in zip(reqs, effs):
            n.req = req
            for m, e in zip(M, eff):
                m.filt(dt, e)
            cm = load if load is not None else sum(m.direction(r) * m.eff_f for m, r in zip(M, req)) / 4.0
            if caps_fn:
                caps = caps_fn(n, dt, V, cm)
                out = [m.step(dt, r, w[k], V, cm, caps[k]) for k, (m, r) in enumerate(zip(M, req))]
            else:
                out = [m.step(dt, r, w[k], V, cm) for k, (m, r) in enumerate(zip(M, req))]
            w[:] = out
            hist.append(tuple(out))
        return hist, M

    # (a) equal requests
    if os.path.exists(PRE_RATIO):
        pre = _load_src('mm_pre', PRE_RATIO)
        rng = random.Random(20261211)
        reqs, effs, r = [], [], 0.0
        for k in range(1500):
            if k % 150 == 0:
                r = rng.choice([-1, 1]) * rng.uniform(0.5, 9.0)
            reqs.append([r] * 4)
            effs.append([rng.gauss(0.04, 0.05) for _ in range(4)])
        a, _ = run(cur, reqs, effs)
        b, _ = run(pre, reqs, effs)
        diff = max(abs(x - y) for p_, q_ in zip(a, b) for x, y in zip(p_, q_))
        emit('offline.motor.ratio.equal_requests_identical', a == b,
             f'{len(a)} steps x 4 wheels, 10 random equal requests, seeded random efforts; max |diff| {diff:.3g} rad/s',
             pinned=True, source='straight driving must be bit-identical to results/motor_model.py.pre_ratio')
        pre_ok = True
    else:
        skip('offline.motor.ratio.equal_requests', f'{PRE_RATIO} missing')
        pre_ok = False
    # (b) arc under a common load
    arc = [3.3, 6.9, 3.3, 6.9]
    for load in (0.085, 0.095):
        tag = f'arc_{int(round(load * 1000)):03d}'
        h, M = run(cur, [arc] * 300, [[load] * 4] * 300, load=load)
        fr = [o / q for o, q in zip(h[-1], arc)]
        spread = max(fr) - min(fr)
        det = f'fractions {[round(x, 3) for x in fr]} after 3 s at {load} N m common load'
        if pre_ok:
            ho, _ = run(pre, [arc] * 300, [[load] * 4] * 300, load=load)
            fo = [o / q for o, q in zip(ho[-1], arc)]
            det += f'; old code {[round(x, 3) for x in fo]}'
            emit(f'offline.motor.ratio.{tag}.vs_old_slowest', abs(min(fr) - min(fo)),
                 'common fraction minus the old code\'s slowest-wheel fraction (cap must not over-limit)', mode='max',
                 limit=0.005, pinned=True, source='coordinator spec 11 Dec')
        emit(f'offline.motor.ratio.{tag}.spread', spread, det, mode='max', limit=0.005, pinned=True,
             source='coordinator spec 11 Dec: every wheel the same fraction of its request (+-0.005)')
        emit(f'offline.motor.ratio.{tag}.fraction', min(fr), 'common fraction of the request reached', tol=0.01,
             source='motor_model.py 03:10 (ratio_caps), hand-checked against the old code\'s slowest wheel')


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
               # battery pinned: the 15.377 kg baseline is the 2200 mAh pack; the bundle makes large (15.587) the
               # default, which bundle/checks/check_battery.py covers. Both xacros accept battery:=small.
               'v2_electronics': ['sensor_mount:=v2', 'electronics:=true', 'battery:=small']}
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


# ------------------------------------------------------------------------------------------------ /cmd_vel starvation
def _callee(call):
    f = call.func
    return f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else '')


def _is_gz_subproc(call):
    if _callee(call) not in ('run', 'Popen', 'check_output', 'call', 'check_call'):
        return False
    a = call.args[0] if call.args else None
    return isinstance(a, (ast.List, ast.Tuple)) and bool(a.elts) and isinstance(a.elts[0], ast.Constant) and a.elts[0].value == 'gz'


def _walk(node, into_loops=True):
    """ast.walk without nested function / lambda / class bodies (and, optionally, without nested loops)."""
    todo = list(ast.iter_child_nodes(node))
    while todo:
        x = todo.pop()
        yield x
        if isinstance(x, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda, ast.ClassDef)):
            continue
        if not into_loops and isinstance(x, (ast.For, ast.While)):
            continue
        todo.extend(ast.iter_child_nodes(x))


def cmdvel_starvation(path, with_allowed=False):
    """Loop lines in `path` that publish /cmd_vel and, at the same loop level, shell out to `gz` (directly or through a
    function of the file that does, or rlib.gz_pose / set_pose). Each such call blocks ~0.5 s wall on a loaded machine
    and swerve_driver stops after cmd_timeout 0.5 s. Files using CmdKeepAlive, or publishing /cmd_vel from a
    threading.Thread target, pass. A loop carrying a `# keepalive-ok: <reason>` comment is allowed (reported, not counted);
    with_allowed=True returns (line, reason or None) for every flagged loop."""
    src = open(path, errors='replace').read()
    if 'CmdKeepAlive' in src or '/cmd_vel' not in src:
        return []
    try:
        tree = ast.parse(src)
    except SyntaxError:
        return []
    pubs = set()
    for nd in ast.walk(tree):
        if isinstance(nd, ast.Assign) and isinstance(nd.value, ast.Call) and _callee(nd.value) == 'create_publisher' and \
                any(isinstance(a, ast.Constant) and a.value == '/cmd_vel' for a in nd.value.args):
            pubs.update(t.attr if isinstance(t, ast.Attribute) else getattr(t, 'id', '') for t in nd.targets)
    if not pubs:
        return []
    funcs = {f.name: f for f in ast.walk(tree) if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))}

    def publishes(node, into_loops=True):
        # a bare `pub.publish(Twist())` (zero, a deliberate stop before a teleport) does not count
        return any(isinstance(c, ast.Call) and _callee(c) == 'publish' and isinstance(c.func, ast.Attribute) and
                   (getattr(c.func.value, 'attr', None) in pubs or getattr(c.func.value, 'id', None) in pubs) and
                   not (c.args and isinstance(c.args[0], ast.Call) and not c.args[0].args and not c.args[0].keywords)
                   for c in _walk(node, into_loops))
    for nd in ast.walk(tree):                               # threaded publisher
        if isinstance(nd, ast.Call) and _callee(nd) == 'Thread':
            for kw in nd.keywords:
                if kw.arg == 'target' and isinstance(kw.value, ast.Name) and kw.value.id in funcs and publishes(funcs[kw.value.id]):
                    return []
    gzf, changed = {'gz_pose', 'set_pose'}, True
    while changed:
        changed = False
        for nm, f in funcs.items():
            if nm not in gzf and any(isinstance(c, ast.Call) and (_is_gz_subproc(c) or _callee(c) in gzf) for c in _walk(f)):
                gzf.add(nm)
                changed = True
    lines = src.splitlines()
    out = []
    for nd in ast.walk(tree):
        if isinstance(nd, (ast.For, ast.While)) and publishes(nd, False) and \
                any(isinstance(c, ast.Call) and (_is_gz_subproc(c) or _callee(c) in gzf) for c in _walk(nd, False)):
            # allow marker: a `# keepalive-ok: <reason>` comment (non-empty reason) on any line of the loop
            ok = [m.group(1).strip() for ln in lines[nd.lineno - 1:nd.end_lineno]
                  for m in [KEEPALIVE_OK.search(ln)] if m and m.group(1).strip()]
            out.append((nd.lineno, ok[0] if ok else None))
    return out if with_allowed else [ln for ln, why in out if why is None]


KEEPALIVE_OK = re.compile(r'#\s*keepalive-ok:\s*(.*)$')


def sec_cmdlint():
    hits, allowed = [], []
    for dp, dn, fn in os.walk(TESTS):
        dn[:] = [x for x in dn if x not in ('__pycache__', 'work', 'logs')]
        for f in fn:
            if f.endswith('.py'):
                p = os.path.join(dp, f)
                for ln, why in cmdvel_starvation(p, with_allowed=True):
                    (allowed if why else hits).append(f'{os.path.relpath(p, TESTS)}:{ln}' + (f' ({why})' if why else ''))
    det = '; '.join(sorted(hits)) or 'no test loop blocks on gz while publishing /cmd_vel'
    if allowed:
        det += ' | allowed by keepalive-ok: ' + '; '.join(sorted(allowed))
    emit('offline.lint.cmd_vel_starvation', len(hits), det)


SECTIONS = dict(motor=sec_motor, ratio=sec_ratio, imu=sec_imu, slope=sec_slope, slip=sec_slip, lint=sec_lint, cmdlint=sec_cmdlint, xacro=sec_xacro,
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
