#!/usr/bin/env python3
"""The sensor-only kerb climb (../sensor_climb/climb_core.py) in Gazebo Sim 10, DART, 1 ms steps, one robot per process.
  climb_gz.py <kit> <out dir> <kerb mm> <seed> [steps] [params.json] [slope deg] [mode]
The robot is the project's own expanded URDF (joints, masses, contacts, spring plugins). Left out: ROS and meshes.
Lifts, steering and width as in ../gazebo/climb_gz.py. New here: (1) the depth pictures are rendered live by Gazebo's depth camera on the moving rover (640 x 480, 4 Hz,
read through one open `gz topic --json-output` pipe, thinned to 72 x 54, used 50 ms after they are taken, same noise added); (2) wheel torque comes from the GM37-555 motor, driver
and battery model (motor555.py); (3) payload, mass, motor and battery charge vary per robot. LIVECAM=0 or MOTOR=0 switches one of them back.
Modes: climb | drive (just drive at the kerb at 0.12 m/s with 60 mm lift, for comparison)."""
import atexit, base64, json, math, os, queue, re, subprocess, sys, tempfile, threading, time
kit, out, HMM, SEED = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]); NS = int((sys.argv[5:6] or ['1'])[0]); HERE = os.path.dirname(os.path.abspath(__file__))
CORE = os.environ.get('CORE') or f'{HERE}/../sensor_climb'      # CORE=<folder>: another version of climb_core.py + params.json
PF = sys.argv[6] if len(sys.argv) > 6 and sys.argv[6] else f'{CORE}/params.json'; MODE = sys.argv[8] if len(sys.argv) > 8 else 'climb'
os.nice(10); sys.path.insert(0, HERE); sys.path.insert(0, CORE)
import numpy as np, climb_core as C, motor555
LIVE, MOT = os.environ.get('LIVECAM', '1') == '1', os.environ.get('MOTOR', '1') == '1'
import gz.math as gm
from gz.sim import TestFixture, World, Model, Link, Joint, world_entity
LMAX = float(os.environ.get('LIFT_MM', 80)) / 1000; LV = float(os.environ.get('LIFT_SPEED', 12)) / 1000      # LIFT_MM=160 LIFT_SPEED=20: long-lift design
CN = ('front_left', 'front_right', 'rear_left', 'rear_right'); H = HMM / 1000; TREAD = 1.3; rg = np.random.default_rng([SEED, 77]); mu = float(rg.uniform(.6, 1.0)); pay = float(rg.uniform(0, 2)); X0 = 1.05 + .2 * float(rg.random()); YAW0 = float(rg.uniform(-.2, .2))
MO = motor555.Motor(np.random.default_rng([SEED, 555])); mount = C.rot(*np.radians(rg.uniform(-.5, .5, 2))); ds = 1 + rg.normal(0, .01)
BOX = [(-4., X0, 0.)] + [(X0 + q * TREAD, X0 + (q + 1) * TREAD if q + 1 < NS else X0 + q * TREAD + 5, H * (q + 1)) for q in range(NS)]


def cam():
    import xml.etree.ElementTree as ET                       # camera pose from the URDF: base_footprint -> base_link -> camera_link
    t = ET.parse(f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf').getroot(); J = {j.find('child').get('link'): j for j in t.findall('joint')}; o = lambda n: [float(v) for v in J[n].find('origin').get('xyz').split()]
    c = J['camera_link']; r = [float(v) for v in c.find('origin').get('rpy').split()]; z = np.array(o('camera_link')); p = c.find('parent').get('link')
    while p in J: z = z + np.array(o(p)); p = J[p].find('parent').get('link')
    return C.rot(r[0], r[1]), z
Rc, tc = cam(); BASE = 'base_link'
import xml.etree.ElementTree as ET
tb = tc - np.array([float(v) for v in next(j for j in ET.parse(f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf').getroot().findall('joint') if j.find('child').get('link') == 'base_link').find('origin').get('xyz').split()])
def world():
    u = open(f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf').read()
    u = re.sub(r'<visual.*?</visual>', '', u, flags=re.S); u = re.sub(r'<sensor.*?</sensor>', '', u, flags=re.S); u = re.sub(r'<ros2_control.*?</ros2_control>', '', u, flags=re.S)
    u = re.sub(r'<gazebo>\s*<plugin filename="gz_ros2_control.*?</gazebo>', '', u, flags=re.S)
    if LMAX > .081:
        u = re.sub(r'(<limit effort="400" lower="0" upper=")0.08(" velocity=")0.012', rf'\g<1>{LMAX}\g<2>{LV * 1.25}', u)
    else: u = u.replace('upper="0.08" velocity="0.012"', 'upper="0.08" velocity="0.015"')      # the set point keeps the real 12 mm/s
    if MOT: u = motor555.urdf_motor(u, MO.mass_extra)
    if LIVE:
        a = Rc @ mount; e = (math.atan2(a[2, 1], a[2, 2]), math.asin(-a[2, 0]), math.atan2(a[1, 0], a[0, 0]))       # camera with its mounting error, in the base_footprint frame
        u = u.replace('</robot>', f'''<link name="live_cam"><inertial><mass value="0.001"/><inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" ixz="0" iyz="0"/></inertial></link><joint name="live_cam_joint" type="fixed"><parent link="{BASE}"/><child link="live_cam"/><origin xyz="{tb[0]} {tb[1]} {tb[2]}" rpy="{e[0]} {e[1]} {e[2]}"/></joint>
<gazebo reference="live_cam"><sensor name="live" type="depth_camera"><topic>live</topic><update_rate>4</update_rate><always_on>1</always_on><camera><horizontal_fov>1.5184</horizontal_fov><image><width>640</width><height>480</height><format>R_FLOAT32</format></image><clip><near>0.1</near><far>10</far></clip></camera></sensor></gazebo></robot>''')
    d = tempfile.mkdtemp(prefix='gzclimb_'); open(f'{d}/robot.urdf', 'w').write(u); B = ''
    for k, (a, b, z) in enumerate(BOX): B += f'<collision name="b{k}"><pose>{(a+b)/2} 0 {(z-.3)/2} 0 0 0</pose><geometry><box><size>{b-a} 8 {z+.3}</size></box></geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision><visual name="v{k}"><pose>{(a+b)/2} 0 {(z-.3)/2} 0 0 0</pose><geometry><box><size>{b-a} 8 {z+.3}</size></box></geometry></visual>'
    P = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>' for f, n in (('physics', 'Physics'),))
    if LIVE: P += '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin><light type="directional" name="sun"><direction>-.3 .2 -1</direction></light>'
    open(f'{d}/w.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="w"><physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>{P}
<model name="ground"><static>true</static><link name="l">{B}</link></model><include><uri>file://{d}/robot.urdf</uri><name>masqiller</name><pose>0 0 0.12 0 0 {YAW0}</pose></include></world></sdf>'''); return f'{d}/w.sdf'


U, V = np.meshgrid(np.linspace(-1, 1, 72), np.linspace(-1, 1, 54)); f_ = math.tan(1.5184 / 2); RAY = np.c_[np.ones(U.size), -U.ravel() * f_, -V.ravel() * f_ * .75]; RN = np.linalg.norm(RAY, axis=1); RAY /= RN[:, None]
def depth(Rb, pb, Rm, tm, sc):
    o = pb + Rb @ tm; W = RAY @ (Rb @ Rm).T; W = np.where(np.abs(W) < 1e-9, 1e-9, W); D = np.full(len(W), np.inf)
    for a, b, z in BOX: p, q = (np.array([a, -4, -1.]) - o) / W, (np.array([b, 4, z]) - o) / W; lo, hi = np.minimum(p, q).max(1), np.maximum(p, q).min(1); D = np.where((hi >= lo) & (lo > 0), np.minimum(D, lo), D)
    z = D / RN; z = np.where(np.isfinite(z) & (z > .2) & (z < 8), z, np.nan) * sc; z = z + rg.normal(0, 1, len(z)) * .004 * z ** 2; z[rg.random(len(z)) < .05] = np.nan; return RAY * (z * RN)[:, None]


J = json.load(open(PF)); key = min((k for k in J if k.isdigit()), key=lambda k: abs(int(k) - HMM)); odo = float(rg.uniform(.95, 1.05)); gb = rg.normal(0, .001); ib = rg.normal(0, math.radians(1), 2)
class LiveCam:
    """One `gz topic` process stays open and prints every picture as one JSON line; a thread turns the lines into arrays."""
    def __init__(s):
        s.q = queue.Queue(); s.p = subprocess.Popen(['gz', 'topic', '-e', '-t', '/live', '--json-output'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=1 << 22); s.last = (-1., None); s.n = 0; s.late = 0; atexit.register(s.p.kill); threading.Thread(target=s.run, daemon=True).start()
    def run(s):
        for l in s.p.stdout:
            try: m = json.loads(l)
            except ValueError: continue
            h = m['header']['stamp']; s.q.put((float(h.get('sec', 0)) + float(h.get('nsec', 0)) * 1e-9, np.frombuffer(base64.b64decode(m['data']), np.float32).reshape(480, 640)))
    def get(s, tmin, wait=3.):
        end = time.time() + wait
        while s.last[0] < tmin and time.time() < end:
            try: s.last = s.q.get(timeout=.05); s.n += 1
            except queue.Empty: pass
        if s.last[0] < tmin: s.late += 1; return None
        return s.last
ri, ci = np.meshgrid(np.linspace(4, 475, 54).astype(int), np.linspace(4, 635, 72).astype(int), indexing='ij'); fpx = 320 / math.tan(1.5184 / 2); uu, vv = (ci.ravel() + .5 - 320) / fpx, (ri.ravel() + .5 - 240) / fpx
def live(fr):
    Z = fr[1][ri, ci].ravel().astype(float); Z = np.where(np.isfinite(Z) & (Z > .2) & (Z < 8), Z, np.nan) * ds; Z = Z + rg.normal(0, 1, len(Z)) * .004 * Z ** 2; Z[rg.random(len(Z)) < .05] = np.nan; return np.c_[Z, -uu * Z, -vv * Z]
CAM = None
R = C.Climber(J[key], cam=(Rc, tc), steps=NS, seed=SEED, lift_max=LMAX); st = dict(n=0, cmd=None, peak=0., done=False, log=[], err=None, t0=time.time()); E = {}
def pre(info, ecm):
    n = st['n']; st['n'] += 1
    if not E:
        m = Model(World(world_entity(ecm)).model_by_name(ecm, 'masqiller')); E['m'] = m; b = Link(m.link_by_name(ecm, 'base_footprint')); b.enable_velocity_checks(ecm, True); E['b'] = b; E['w'] = [Link(m.link_by_name(ecm, c + '_wheel')) for c in CN]
        E['j'] = {k: [Joint(m.joint_by_name(ecm, c + f'_{k}_joint')) for c in CN] for k in ('steer', 'lift', 'suspension', 'wheel')}; E['j']['width'] = [Joint(m.joint_by_name(ecm, f'width_{s}_joint')) for s in ('left', 'right')]
        import xml.etree.ElementTree as ET                    # linked joints (width stages, 4-bar arms): this engine has no mimic constraint, so they follow their master, as gz_ros2_control does
        E['mim'] = [(Joint(m.joint_by_name(ecm, q.get('name'))), Joint(m.joint_by_name(ecm, q.find('mimic').get('joint'))), float(q.find('mimic').get('multiplier') or 1), float(q.find('mimic').get('offset') or 0)) for q in ET.parse(f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf').getroot().findall('joint') if q.find('mimic') is not None]
        for q in E['mim']:
            for z in q[:2]: z.enable_position_check(ecm, True); z.enable_velocity_check(ecm, True)
        for L in E['j'].values():
            for j in L: j.enable_position_check(ecm, True); j.enable_velocity_check(ecm, True)
        return
    for f, g, a, b in E['mim']: f.set_velocity(ecm, [float(a * (g.velocity(ecm) or [0.])[0] + 50 * (a * (g.position(ecm) or [0.])[0] + b - (f.position(ecm) or [0.])[0]))])
    pos = {k: np.array([(j.position(ecm) or [0.])[0] for j in L]) for k, L in E['j'].items()}
    if n < 5: return
    if n % 50 == 0 or st['cmd'] is None:
        P = E['b'].world_pose(ecm); q = P.rot(); rp = (q.roll(), q.pitch()); yaw = q.yaw(); av = E['b'].world_angular_velocity(ecm); Rb = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]) @ C.rot(*rp); pb = np.array([P.pos().x(), P.pos().y(), P.pos().z()])
        gzb = float(Rb[:, 2] @ np.array([av.x(), av.y(), av.z()])) if av else 0.; wv = np.array([(j.velocity(ecm) or [0.])[0] for j in E['j']['wheel']]); xw = np.array([[*(lambda p: (p.x(), p.y(), p.z()))(w.world_pose(ecm).pos())] for w in E['w']]); st['xw'] = xw; t = n * .001; st['t'] = t
        nz = rg.normal(0, 1, 16); st['peak'] = max(st['peak'], *map(abs, rp)) if t > 1.5 else 0.
        s = dict(steer=pos['steer'] + .003 * nz[:4], w=wv * odo, lift=pos['lift'] + .001 * nz[4:8], susp=pos['suspension'] + .0005 * nz[8:12], width=pos['width'], roll=rp[0] + ib[0] + .003 * nz[12], pitch=rp[1] + ib[1] + .003 * nz[13], gyro_z=gzb + gb + .002 * nz[14], depth=None)
        if MODE == 'drive':
            c = dict(vx=.12, vy=0., wz=float(np.clip(-1.5 * yaw, -.4, .4)), lift=np.full(4, .06), width=0., drive=t > 7); 
            if (xw[:, 0].min() > BOX[NS][0] + .05) or t > 45: R.res = 'CLIMBED' if xw[:, 0].min() > BOX[NS][0] + .05 else 'stopped at the kerb'
        elif t < 1.5: c = dict(vx=1e-3, vy=0, wz=0, lift=np.full(4, .04), width=0., drive=False)
        else:
            if LIVE and (n // 50) % 5 == 1:                  # the picture taken 50 ms ago
                fr = CAM.get(t - .06)
                if fr and R.want_depth: s['depth'] = live(fr); st['used'] = st.get('used', 0) + 1
            elif not LIVE and R.want_depth and (n // 50) % 5 == 0: s['depth'] = depth(Rb, pb, Rc @ mount, tc, ds)
            c = R.step(t, s)
            if R.ph == 'turn' and st['err'] is None: st['err'] = (R._front(0) - (xw[0, 0] - X0), R.H - H)
        a, w = C.modules(c['vx'], c['vy'], c['wz'], pos['width'], .1403, .238, .04); st['cmd'] = (a, w if c['drive'] else np.zeros(4), c['lift'], np.full(2, c['width']))
        if st['peak'] > .8 and not R.res: R.res = 'fell over'
        if n % 5000 == 0: st['log'].append((round(t, 1), R.ph, R.k, [round(float(v), 3) for v in xw[:, 0]], [round(float(v), 3) for v in xw[:, 2]], dict(wanted=np.round(st.get('ws', np.zeros(4)), 2).tolist(), turning=np.round(wv, 2).tolist(), amps=np.round(MO.I, 1).tolist(), steer_error=np.round(st['cmd'][0] - pos['steer'], 2).tolist(), volts=round(MO.v, 1))))
        if R.res: st['hold'] = st.get('hold', 0) + 1
        if st.get('hold', 0) > 10: st['done'] = True
    a, w, L, W = st['cmd']; sj, lj, wj = E['j']['steer'], E['j']['lift'], E['j']['wheel']; al = np.abs(a - pos['steer']).max() < .25; tgt = w if al else np.zeros(4); st['ws'] = st.get('ws', np.zeros(4)) + np.clip(tgt - st.get('ws', np.zeros(4)), -.02, .02)
    for k in range(4): sj[k].set_velocity(ecm, [float(np.clip(10 * (a[k] - pos['steer'][k]), -3, 3))]); None if MOT else wj[k].set_velocity(ecm, [float(st['ws'][k])])
    if MOT:
        w_now = np.array([(j.velocity(ecm) or [0.])[0] for j in wj]); mv = int((np.abs(np.clip(L, 0, LMAX) - st.get('sp_lift', pos['lift'])) > 1e-4).sum()); tq = MO.step(st['ws'], w_now, lifts_moving=mv, steer_rate=float(np.clip(np.abs(10 * (a - pos['steer'])) / 3, 0, 1).sum()))
        for k in range(4): wj[k].set_force(ecm, [float(tq[k])])
    # lifts and width: rate-limited set point + stiff servo force, as in masq_mj.py (a velocity command locks up on joints whose velocity limit is this low)
    for nm, tg, rate, kp, kd, fm in (('lift', np.clip(L, 0, LMAX), LV, 4e4, 400., 400.), ('width', W, .05, 2e4, 300., 300.)):
        sp = st.setdefault('sp_' + nm, pos[nm].copy()); sp += np.clip(tg - sp, -rate * .001, rate * .001)
        for k, j in enumerate(E['j'][nm]): j.set_force(ecm, [float(np.clip(kp * (sp[k] - pos[nm][k]) - kd * (j.velocity(ecm) or [0.])[0], -fm, fm))])


fx = TestFixture(world()); fx.on_pre_update(pre); fx.finalize(); sv = fx.server(); CAM = LiveCam() if LIVE else None; LIM = 600 * NS * 1000 if MODE == 'climb' else 50000
while not st['done'] and st['n'] < LIM: sv.run(True, 1000, False)
xw = st['xw']; ok = bool(xw[:, 0].min() > BOX[NS][0] and xw[:, 2].min() - .04 > H * NS - .02); r = dict(touch_corrections=getattr(R, 'touched', 0), lift_mm=round(LMAX * 1000), kerb_mm=HMM, steps=NS, seed=SEED, mode=MODE, really_on_top=ok, result=R.res or 'time up', time_s=round(st['t'], 1), retries=R.retried, peak_tilt_deg=round(math.degrees(st['peak']), 1), grip=round(mu, 2), distance_error_mm=None if not st['err'] else round(st['err'][0] * 1000, 1), height_error_mm=None if not st['err'] else round(st['err'][1] * 1000, 1), motor_model=MOT, live_camera=LIVE, pictures=CAM.n if LIVE else 0, pictures_used=st.get('used', 0), pictures_late=CAM.late if LIVE else 0, peak_current_a=round(MO.Ipk, 1), lowest_battery_v=round(MO.vmin, 2), battery_cut=MO.cut, extra_mass_kg=round(MO.mass_extra, 2), wall_s=round(time.time() - st['t0']))
print(json.dumps(r), flush=True); open(f'{out}/gz_{MODE}{'' if LMAX < .081 else f'_lift{LMAX*1000:.0f}'}_{HMM:.0f}x{NS}_s{SEED}.json', 'w').write(json.dumps(dict(r, log=st['log'])))
if '-v' in sys.argv or os.environ.get('GZV'): [print(l) for l in st['log']]
CAM and CAM.p.kill(); os._exit(0)
