#!/usr/bin/env python3
"""Broken wheel in Gazebo Sim 10 with the GM37-555 motor, driver and battery limits (motor555.py). One robot per process.
  fault_real.py <kit> <out dir> fault <seed> <slope deg> <none|jammed|dead> <normal|auto>     goal 3 m up the slope within 45 s
Copied from ../gazebo/fault_grip_gz.py. New: wheel torque comes from the motor and battery model, and mass, payload, motor and battery charge vary per robot. MOTOR=0 gives the old
wheels (PI torque up to 1.5 N m at any speed, nominal mass). SPEED = driving speed in m/s (0.2). LOWGRIP=1: grip 0.4 to 0.6, where most MuJoCo robots are, instead of 0.6 to 1.0. Detection rules unchanged. Heading and goal use the true pose."""
import json, math, os, re, sys, tempfile, time
import xml.etree.ElementTree as ET
kit, out, MODE, SEED = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), sys.argv[3], int(sys.argv[4]); SL, FAULT, CTRL = (float(sys.argv[5]), sys.argv[6], sys.argv[7]) if MODE == 'fault' else (0., 'none', 'normal'); os.nice(10); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sensor_climb')); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, climb_core as C, motor555
MOT = os.environ.get('MOTOR', '1') == '1'; VX = float(os.environ.get('SPEED', .2))
import gz.math
from gz.sim import TestFixture, World, Model, Link, Joint, world_entity
CN = ('front_left', 'front_right', 'rear_left', 'rear_right'); LAT, LON = [1, 0, 3, 2], [2, 3, 0, 1]; KT, I0, W4 = 19 * .023415 * .51568, .25, 16.31 * 9.81 / 4; FIT = (.928, -.015)      # FIT from grip_sense.py
rg = np.random.default_rng([SEED, 5]); mu = float(rg.uniform(.2, 1.)) if MODE == 'grip' else float(rg.uniform(.6, 1.)); mu = .4 + (mu - .6) / 2 if os.environ.get('LOWGRIP') == '1' else mu; bad = SEED % 4; t_f = 1.5 + float(rg.uniform(1, 4)); gain = float(rg.uniform(.95, 1.05)); MO = motor555.Motor(np.random.default_rng([SEED, 555])); U = f'{kit}/fastsim/mujoco/cache/masqiller_mj.urdf'
u = open(U).read()
for p in (r'<visual.*?</visual>', r'<sensor.*?</sensor>', r'<ros2_control.*?</ros2_control>', r'<gazebo>\s*<plugin filename="gz_ros2_control.*?</gazebo>'): u = re.sub(p, '', u, flags=re.S)
u = u.replace('upper="0.08" velocity="0.012"', 'upper="0.08" velocity="0.015"'); u = motor555.urdf_motor(u, MO.mass_extra) if MOT else u; u, n_ = re.subn(r'(<joint name="\w+_wheel_joint".*?<limit effort=")[^"]+', r'\g<1>20', u, flags=re.S); assert n_ == 4      # else the joint limit (1.5 N m) also caps the 5 N m lock of a jammed wheel, and on high grip the "jammed" wheel turns
d = tempfile.mkdtemp(prefix='gzfg_'); open(f'{d}/robot.urdf', 'w').write(u); a = math.radians(SL)
open(f'{d}/w.sdf', 'w').write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="w"><gravity>{-9.81*math.sin(a)} 0 {-9.81*math.cos(a)}</gravity><physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics><plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<model name="ground"><static>true</static><link name="l"><collision name="c"><pose>0 0 -.15 0 0 0</pose><geometry><box><size>30 30 .3</size></box></geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision></link></model><include><uri>file://{d}/robot.urdf</uri><name>masqiller</name><pose>0 0 0.12 0 0 0</pose></include></world></sdf>''')
E, S = {}, dict(n=0, done=False, res='time up', L=np.full(4, .04), sp=np.full(4, .04), ws=np.zeros(4), it=np.zeros(4), I=np.zeros(4), cj=np.zeros(4), cd=np.zeros(4), found=-1, kind='', tf=None, hist=[], F=[], peak=0., cmd=(np.zeros(4), np.zeros(4)), wsp=np.zeros(2)); wall = time.time()
g0 = lambda j, ecm, f='position': (getattr(j, f)(ecm) or [0.])[0]
def pre(info, ecm):
    n = S['n']; S['n'] += 1; t = n * .001
    if not E:
        m = Model(World(world_entity(ecm)).model_by_name(ecm, 'masqiller')); E['b'] = Link(m.link_by_name(ecm, 'base_footprint')); J = lambda s: Joint(m.joint_by_name(ecm, s)); E['j'] = {k: [J(f'{c}_{k}_joint') for c in CN] for k in ('steer', 'lift', 'wheel')}; E['j']['width'] = [J(f'width_{s}_joint') for s in ('left', 'right')]
        E['mim'] = [(J(q.get('name')), J(q.find('mimic').get('joint')), float(q.find('mimic').get('multiplier') or 1), float(q.find('mimic').get('offset') or 0)) for q in ET.parse(U).getroot().findall('joint') if q.find('mimic') is not None]
        for j in [z for q in E['mim'] for z in q[:2]] + [z for L in E['j'].values() for z in L]: j.enable_position_check(ecm, True); j.enable_velocity_check(ecm, True)
        return
    for f, g, k, b in E['mim']: f.set_velocity(ecm, [float(k * g0(g, ecm, 'velocity') + 50 * (k * g0(g, ecm) + b - g0(f, ecm)))])
    if n < 5: return
    pos = {k: np.array([g0(j, ecm) for j in L]) for k, L in E['j'].items()}; w = np.array([g0(j, ecm, 'velocity') for j in E['j']['wheel']]); on = FAULT != 'none' and t >= t_f
    if n % 50 == 0:
        P = E['b'].world_pose(ecm); q = P.rot(); x, y, yaw = P.pos().x(), P.pos().y(), q.yaw(); S['x'], S['t'] = x, t; S['wb'] = float(w[bad]) if on else None; S.setdefault('p0', (x, y)) if t > 2 else None; S['peak'] = max(S['peak'], abs(q.roll()), abs(q.pitch())) if t > 1.5 else 0.; Im = np.maximum(S['I'] * gain + rg.normal(0, .03 if MODE == 'grip' else .01, 4), 0); wm = w + rg.normal(0, .05, 4)
        if MODE == 'grip':
            k = min(.4, max(0., .08 * (t - 2))); S['cmd'] = (np.zeros(4), np.array([1, 1, -1, -1]) * k)
            if t > 3: S['F'].append(KT * np.maximum(Im - I0, 0) / .04)
            if t > 10: S['done'] = True; S['res'] = 'measured'; S['moved'] = math.hypot(x - S['p0'][0], y - S['p0'][1])
        else:
            rq = S['ws'].copy(); drv = np.abs(rq) > 2.; ratio = np.where(drv, wm / np.where(drv, rq, 1), 1.); S['hist'].append(np.abs(rq)); slow = np.abs(rq) < S['hist'][max(0, len(S['hist']) - 11)] - .05
            S['cj'] = np.where(drv & (ratio < .25) & (np.median(ratio) > .3) & (Im > .3), S['cj'] + 1, 0); S['cd'] = np.where(drv & (Im < .03) & (np.abs(rq) > np.abs(wm) - .3) & ~slow, S['cd'] + 1, 0); h = np.maximum(S['cj'], S['cd'])
            if h.max() >= 12 and S['found'] < 0: S['found'] = int(np.argmax(h)); S['kind'] = 'jammed' if S['cj'][S['found']] >= 12 else 'dead'; S['tf'] = t
            v = VX if t > 1.5 else 0.
            if CTRL == 'auto' and S['found'] >= 0:
                S['L'] = np.zeros(4); S['L'][[LAT[S['found']], LON[S['found']]]] = .05
                if t - S['tf'] < 4.5: v = 0.
            wz = float(np.clip(-1.5 * yaw, -.4, .4)) if v else 0.; vy = float(np.clip(-.8 * y, -.08, .08)) if v else 0.; S['cmd'] = C.modules(v + 1e-3, vy, wz, pos['width'], .1403, .238, .04); S['cmd'] = (S['cmd'][0], S['cmd'][1] if v else np.zeros(4))
            if x > 3 - .1: S['res'] = 'reached'; S['done'] = True
            elif S['peak'] > math.radians(28): S['res'] = 'over the tilt limit'; S['done'] = True
            elif t > 46.5: S['done'] = True
    a_, tg = S['cmd']; S['ws'] += np.clip(tg - S['ws'], -.02, .02); e = S['ws'] - w; TM = 1.9 if MODE == 'grip' else 1.5; S['it'] = np.clip(S['it'] + (3. if MODE == 'grip' else 8.) * e * .001, -TM, TM); T = np.clip(.15 * e + S['it'], -TM, TM); ok_ = np.array([not (on and k == bad) for k in range(4)])
    if MOT: T = MO.step(S['ws'], w, on=ok_, lifts_moving=int((np.abs(S['L'] - S['sp']) > 1e-4).sum())); S['I'] = .9 * S['I'] + .1 * np.abs(MO.I)
    else: S['I'] = .98 * S['I'] + .02 * (np.abs(T) / KT + I0 * (np.abs(S['ws']) > .05))
    if on: S['I'][bad] = 0. if FAULT == 'dead' else 3.
    for k in range(4):
        E['j']['steer'][k].set_velocity(ecm, [float(np.clip(10 * (a_[k] - pos['steer'][k]), -3, 3))]); j = E['j']['wheel'][k]
        if on and k == bad and FAULT == 'jammed': S.setdefault('lock', pos['wheel'][k]); j.set_force(ecm, [float(np.clip(-60 * (pos['wheel'][k] - S['lock']) - .15 * w[k], -5, 5))])      # locked gearbox: holds up to 5 N m
        else: j.set_force(ecm, [0. if on and k == bad and not MOT else float(T[k])])
    for nm, goal, sp, rate, kp, kd, fm in (('lift', S['L'], S['sp'], .012, 4e4, 400., 400.), ('width', np.zeros(2), S['wsp'], .05, 2e4, 300., 300.)):
        sp += np.clip(goal - sp, -rate * .001, rate * .001)
        for k, j in enumerate(E['j'][nm]): j.set_force(ecm, [float(np.clip(kp * (sp[k] - pos[nm][k]) - kd * g0(j, ecm, 'velocity'), -fm, fm))])
fx = TestFixture(f'{d}/w.sdf'); fx.on_pre_update(pre); fx.finalize(); sv = fx.server()
while not S['done'] and S['n'] < 50000: sv.run(True, 500, False)
r = dict(mode=MODE, motor_model=MOT, speed=VX, peak_current_a=round(MO.Ipk, 1), lowest_battery_v=round(MO.vmin, 2), battery_cut=bool(MO.cut), extra_mass_kg=round(MO.mass_extra, 2), seed=SEED, grip=round(mu, 3), result=S['res'], time_s=round(S['t'], 1), peak_tilt_deg=round(math.degrees(S['peak']), 1), x_m=round(S['x'], 2), bad_wheel_speed_end=S.get('wb'), wall_s=round(time.time() - wall))
if MODE == 'grip':
    F = np.array(S['F']); F = np.stack([np.convolve(F[:, k], np.ones(8) / 8, 'same') for k in range(4)], 1); pk = min(F[4:, :2].mean(1).max(), F[4:, 2:].mean(1).max()) / W4; r.update(estimate=round(float(np.clip(FIT[0] * pk + FIT[1], .1, 1.1)), 3), moved_mm=round(S['moved'] * 1000, 1)); name = f'grip_s{SEED}'
else: r.update(slope_deg=SL, fault=FAULT, controller=CTRL, bad_wheel=bad if FAULT != 'none' else None, found_wheel=S['found'] if S['found'] >= 0 else None, found_type=S['kind'], delay_s=None if S['tf'] is None or FAULT == 'none' else round(S['tf'] - t_f, 2), found_right=bool(FAULT != 'none' and S['found'] == bad and S['kind'] == FAULT and S['tf'] >= t_f)); name = f'fault{'' if MOT else 'old'}{'low' if os.environ.get('LOWGRIP') == '1' else ''}_v{VX*100:.0f}_{SL:.0f}_{FAULT}_{CTRL}_s{SEED}'
print(json.dumps(r), flush=True); open(f'{out}/{name}.json', 'w').write(json.dumps(r)); os._exit(0)
