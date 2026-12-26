#!/usr/bin/env python3
"""The RL policies at a kerb in Gazebo Sim 10 (DART, 1 ms), one robot per process. Robot = the project's expanded URDF; no ROS stack.
  gz_kerb.py <kit> <out dir> <policy> <kerb mm> <seed> <servo|m555> <slab|wide|slab_close|wide_close>
Drive: servo = each wheel is a velocity servo with the URDF limit 1.5 N m (how the full Gazebo runs drive the wheels);
       m555 = wheel torque from the 555 motor, driver and battery model (motor555.py, copied from ../gazebo_real).
Scene: slab = 1.6 m wide, 1.0 m deep block on flat ground, as in the partner's world; wide = 8 m wide, stays high. Grip 0.8, start at rest
0.45-0.70 m before the edge (_close: wheels 5 mm from it), goal line x = 1.9 m, 30 s. Observation = tasks_env 'deployable-v1' with the same noise and delays."""
import json, math, os, re, sys, tempfile, time
kit, out, POL, HMM, SEED, DRV, SHAPE = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), sys.argv[6], sys.argv[7]
name = f'{out}/gz_{DRV}_{SHAPE}_{POL}_{HMM}_s{SEED}.json'
if os.path.exists(name): sys.exit(0)
os.nice(10); HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np, motor555, xml.etree.ElementTree as ET
import gz.math  # noqa: F401  (type conversions)
from gz.sim import TestFixture, World, Model, Link, Joint, world_entity
H = HMM / 1000; rg = np.random.default_rng([SEED, 77]); MU = 0.8; X0 = float(rg.uniform(.45, .7)); YAW0 = float(rg.uniform(-.2, .2)); LIFT0 = float(rg.uniform(.02, .06)); W0 = float(rg.uniform(-.05, .05)); T0 = 1.5
if SHAPE.endswith('_close'): ay = abs(YAW0); X0 = .1403 * math.cos(ay) + (.238 + max(W0, 0)) * math.sin(ay) + .04 * math.cos(ay) + .015 * math.sin(ay) + .005      # 5 mm in front of the nearest wheel
half, X1 = (.8, X0 + 1.) if SHAPE.startswith('slab') else (4., 6.); r, Lh, Th = .04, .1403, .238; CN = ('front_left', 'front_right', 'rear_left', 'rear_right')
SX = np.array([1., 1, -1, -1]); SY = np.array([1., -1, 1, -1]); GX, GY = np.meshgrid(np.round(np.arange(-.35, .7501, .05), 3), np.array([-.3, -.15, 0, .15, .3])); SC = np.c_[GX.ravel(), GY.ravel()]
MO = motor555.Motor(np.random.default_rng([SEED, 555])); bias = rg.normal(0, math.radians(1), 2); odo = float(rg.uniform(.95, 1.05)); moff = rg.normal(0, .01); od, ad = int(rg.integers(1, 3)), int(rg.integers(0, 3)); URDF = f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf'
Z = np.load(f'{kit}/rl_runs/{POL}/best_policy.npz', allow_pickle=False); LAY = sorted({int(k.split('_')[1]) for k in Z.files if k.startswith('pi_') and k.endswith('_weight')}); Zm, Zs = Z['obs_mean'], np.sqrt(Z['obs_var'] + 1e-8); WB = [(Z[f'pi_{l}_weight'].T, Z[f'pi_{l}_bias']) for l in LAY]
def policy(x):
    h = np.clip((x - Zm) / Zs, -10, 10)
    for k, (w, b) in enumerate(WB): h = h @ w + b; h = np.tanh(h) if k < len(WB) - 1 else h
    return np.clip(h, -1, 1)
def height(x, y): return np.where((x >= X0) & (x <= X1) & (np.abs(y) <= half), H, 0.)


def world():
    u = open(URDF).read()
    for p in (r'<visual.*?</visual>', r'<sensor.*?</sensor>', r'<ros2_control.*?</ros2_control>', r'<gazebo>\s*<plugin filename="gz_ros2_control.*?</gazebo>'): u = re.sub(p, '', u, flags=re.S)
    u = u.replace('upper="0.08" velocity="0.012"', 'upper="0.08" velocity="0.015"'); u = motor555.urdf_motor(u, MO.mass_extra); d = tempfile.mkdtemp(prefix='gzkerb_'); open(f'{d}/robot.urdf', 'w').write(u); B = ''
    for k, (a, b, hw, z) in enumerate([(-4., 8., 5., 0.), (X0, X1, half, H)]):
        B += f'<collision name="b{k}"><pose>{(a+b)/2} 0 {(z-.3)/2} 0 0 0</pose><geometry><box><size>{b-a} {2*hw} {z+.3}</size></box></geometry><surface><friction><ode><mu>{MU}</mu><mu2>{MU}</mu2></ode></friction></surface></collision>'
    open(f'{d}/w.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="w"><physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics><plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<model name="ground"><static>true</static><link name="l">{B}</link></model><include><uri>file://{d}/robot.urdf</uri><name>masqiller</name><pose>0 0 0.12 0 0 {YAW0}</pose></include></world></sdf>'''); return f'{d}/w.sdf'


st = dict(n=0, done=False, a=np.zeros(14), res='timeout', ever=np.zeros(4, bool), top=0, ymax=0., xmax=-9., log=[], ws=np.zeros(4)); E = {}; obuf, sbuf, abuf = [], [], []
def pre(info, ecm):
    if st['done']: return
    n = st['n']; st['n'] += 1
    if not E:
        m = Model(World(world_entity(ecm)).model_by_name(ecm, 'masqiller')); E['m'] = m; b = Link(m.link_by_name(ecm, 'base_footprint')); b.enable_velocity_checks(ecm, True); E['b'] = b; E['w'] = [Link(m.link_by_name(ecm, c + '_wheel')) for c in CN]
        E['j'] = {k: [Joint(m.joint_by_name(ecm, f'{c}_{k}_joint')) for c in CN] for k in ('steer', 'lift', 'wheel')}; E['j']['width'] = [Joint(m.joint_by_name(ecm, f'width_{s}_joint')) for s in ('left', 'right')]
        E['mim'] = [(Joint(m.joint_by_name(ecm, q.get('name'))), Joint(m.joint_by_name(ecm, q.find('mimic').get('joint'))), float(q.find('mimic').get('multiplier') or 1), float(q.find('mimic').get('offset') or 0)) for q in ET.parse(URDF).getroot().findall('joint') if q.find('mimic') is not None]
        for j in [z for q in E['mim'] for z in q[:2]] + sum(E['j'].values(), []): j.enable_position_check(ecm, True); j.enable_velocity_check(ecm, True)
        return
    P1 = lambda j: (j.position(ecm) or [0.])[0]; V1 = lambda j: (j.velocity(ecm) or [0.])[0]
    for f, g, a, b in E['mim']: f.set_velocity(ecm, [float(a * V1(g) + 50 * (a * P1(g) + b - P1(f)))])          # linked joints follow their master
    if n < 5: return
    J = E['j']; delta = np.array([P1(j) for j in J['steer']]); lift = np.array([P1(j) for j in J['lift']]); wid = np.array([P1(j) for j in J['width']]); t = n * .001 - T0
    if t >= 0 and n % 50 == 0:
        P = E['b'].world_pose(ecm); q = P.rot(); ro, pi, yaw = q.roll(), q.pitch(), q.yaw(); av = E['b'].world_angular_velocity(ecm); av = np.array([av.x(), av.y(), av.z()]); cr, sr, cp, sp, cy, sy = math.cos(ro), math.sin(ro), math.cos(pi), math.sin(pi), math.cos(yaw), math.sin(yaw)
        Rb = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]); px, py = P.pos().x(), P.pos().y(); w = np.array([V1(j) for j in J['wheel']])
        xw = np.array([[p.x(), p.y(), p.z()] for p in (k.world_pose(ecm).pos() for k in E['w'])]); on = (xw[:, 0] > X0) & (xw[:, 0] < X1) & (np.abs(xw[:, 1]) < half) & (xw[:, 2] > r + H - .012)
        st['ever'] |= on; st['top'] = max(st['top'], int(on.sum())); st['ymax'] = max(st['ymax'], abs(py)); st['xmax'] = max(st['xmax'], px); st['t'] = t
        if n % 1000 == 0: st['log'].append([round(t, 1), round(px, 2), round(py, 2), round(yaw, 2), int(on.sum())])
        if px >= 1.9: st['res'] = 'passed'
        elif max(abs(ro), abs(pi)) > math.radians(35): st['res'] = 'tipped'
        elif abs(px) > 3.8 or abs(py) > 3.8: st['res'] = 'left_area'
        if st['res'] != 'timeout' or t >= 30: st['done'] = True; return
        cx, cyw = SX * Lh, SY * (Th + wid[[0, 1, 0, 1]]); v = w * r * odo; vx, vy = v * np.cos(delta), v * np.sin(delta); o3 = np.array([vx.mean(), vy.mean(), (cx * vy - cyw * vx).sum() / (cx ** 2 + cyw ** 2).sum()])
        if 'dr' not in st: st['dr'] = np.array([px, py, yaw]); st['I'] = np.zeros(4)
        else: e = o3 + rg.normal(0, .02, 3); d = st['dr']; c, s = math.cos(d[2]), math.sin(d[2]); st['dr'] = d + .05 * np.array([c * e[0] - s * e[1], s * e[0] + c * e[1], e[2]])
        if (n // 50) % 2 == 0: st['I'] = np.abs(MO.I) * MO.gain
        d = st['dr']; c, s = math.cos(d[2]), math.sin(d[2]); dx, dy = 2. - d[0], -d[1]
        prop = np.concatenate([np.array([ro, pi]) + bias + rg.normal(0, math.radians(.5), 2), Rb.T @ av + rg.normal(0, .02, 3), o3 + rg.normal(0, .02, 3), delta + rg.normal(0, .01, 4), (w + rg.normal(0, .2, 4)) / 15, (st['I'] + rg.normal(0, .1, 4)) / 8.5,
                               (lift + rg.normal(0, .001, 4)) / .08, (wid + rg.normal(0, .001, 2)) / .108, [(MO.v + rg.normal(0, .05)) / 12.6, t / 30.]])
        gx = px + cy * SC[:, 0] - sy * SC[:, 1] + rg.uniform(-.025, .025, 115); gy = py + sy * SC[:, 0] + cy * SC[:, 1] + rg.uniform(-.025, .025, 115)
        sc = np.clip(height(gx, gy) - np.median(height(xw[:, 0], xw[:, 1])) + moff + rg.normal(0, .02, 115), -.15, .3) / .1; sc = np.where(rg.random(115) < np.where(SC[:, 0] < .15, .5, .1), 0., sc)
        sbuf.insert(0, sc); del sbuf[5:]; oh = np.zeros(8); oh[4] = 1.
        obuf.insert(0, np.concatenate([prop, oh, [(c * dx + s * dy) / 2, (-s * dx + c * dy) / 2, min(math.hypot(dx, dy), 4.) / 2, math.sin(d[2]), math.cos(d[2])], np.zeros(4), sbuf[-1]])); del obuf[3:]
        o = obuf[min(od, len(obuf) - 1)]; a = policy(np.concatenate([o, st.get('o', o), st['a']])); st['o'] = o; st['a'] = a; abuf.insert(0, a); del abuf[3:]
        A = abuf[ad] if len(abuf) > ad else np.zeros(14); st['cmd'] = (A[:4] * math.pi / 2, A[4:8] * 10, .04 + .04 * A[8:12], np.full(2, .006 + .114 * A[12:14].mean()))
    a, w, L, W = st.get('cmd', (np.zeros(4), np.zeros(4), np.full(4, LIFT0), np.full(2, W0)))
    w_now = np.array([V1(j) for j in J['wheel']]); st['ws'] += np.clip(w - st['ws'], -.1, .1); tq = MO.step(st['ws'], w_now)
    for k in range(4):
        J['steer'][k].set_velocity(ecm, [float(np.clip(10 * (a[k] - delta[k]), -3, 3))])
        J['wheel'][k].set_velocity(ecm, [float(st['ws'][k])]) if DRV == 'servo' or t < 0 else J['wheel'][k].set_force(ecm, [float(tq[k])])
    for nm, now, tg, rate, kp, kd, fm in (('lift', lift, np.clip(L, 0, .08), .012, 4e4, 400., 400.), ('width', wid, W, .05, 2e4, 300., 300.)):
        sp = st.setdefault('sp_' + nm, now.copy()); sp += np.clip(tg - sp, -rate * .001, rate * .001)
        for k, j in enumerate(J[nm]): j.set_force(ecm, [float(np.clip(kp * (sp[k] - now[k]) - kd * V1(j), -fm, fm))])


t0 = time.time(); fx = TestFixture(world()); fx.on_pre_update(pre); fx.finalize(); sv = fx.server()
while not st['done'] and st['n'] < 33000: sv.run(True, 500, False)
k = int(st['ever'].sum()); R = dict(drive=DRV, shape=SHAPE, policy=POL, kerb_mm=HMM, seed=SEED, outcome=st['res'], route='' if st['res'] != 'passed' else 'over' if k == 4 else 'part' if k else 'around', wheels_ever_on_top=k, top_max=st['top'],
    max_x=round(st['xmax'], 2), edge=round(X0, 2), max_abs_y=round(st['ymax'], 2), time_s=round(st.get('t', 0), 1), wall_s=round(time.time() - t0), log=st['log'])
os.makedirs(out, exist_ok=True); open(name, 'w').write(json.dumps(R)); R.pop('log'); print(json.dumps(R), flush=True); os._exit(0)
