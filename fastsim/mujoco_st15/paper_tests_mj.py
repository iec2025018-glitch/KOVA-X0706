#!/usr/bin/env python3
"""Paper tests R3 (~/swerve_metrics/research/papers/PLAN.md section 5), MuJoCo realistic model (25 Dec 2026).

(b) CLIMB LADDER: does the motor-limited climb model hold?
    4 motors (GM37-555 1:19 250 rpm, GM37-555 1:30 160 rpm, JGB37-520 330 rpm, JGB37-520 107 rpm enc) x 3 speeds
    (0.1 / 0.3 / 0.5 m/s) x 3 reps (battery SoC 1.0 / 0.8 / 0.6). Infinite incline (gravity tilted about y), asphalt
    (mu 0.8), wheels straight at the requested speed through the full control stack (duty PI, VNH5019, the GM37-555
    with the firmware 6.5 A limit, 1.5 N m gearbox cap). Max grade by bisection (0-45 deg, 8 steps): "climbs" = mean
    up-slope speed over the last 2 s of 6 s >= 0.8 x the request, robot upright. Compared with
    climb_limit_from_motor (masqiller_reconfig/scripts/reconfig_core.py, same formula re-implemented here, margin 0.9
    and 1.0; battery 11.1 V as its default and the pack's actual voltage at the start).
(c) POTHOLE CELLS (Gazebo cross-check): one corner wheel in a 30 / 45 / 60 mm deep pothole (vertical walls, length
    0.16-0.26 m, width 0.14-0.20 m, random corner, robot at rest), n episodes per cell (default 200), GM37-555,
    tasks_env domain randomisation (mass, payload, grip, SoC, gear efficiency, latency, sensor noise), 45 s budget.
    Motors: GM37-555 (all four controllers) and JGB37-520 330 rpm (escape + rolling, the Gazebo agent's earlier motor).
    Controllers:
      escape   scripted lift escape (stuck_escape.py EscapeCore, the Gazebo agent's logic, vendored read-only)
      rolling  rolling-only chain, lifts held at 40 mm and width fixed: repeat [drive out of the hole 3 s, reverse
               2 s, crab sideways out 3 s, rock +-0.25 m/s at 1 Hz 4 s] until the budget ends
      ppo_cpu  the CPU multi-task policy (rl_runs/mt/best_policy.npz)
      ppo_gpu  the GPU (MuJoCo Warp) policy (rl_runs/gpu/best_policy.npz), same contract v2 observations
    Success = tasks_env's stuck success (all wheels on the deck, level, held 0.5 s).

Outputs (fastsim/rl/): paper_climb_ladder.csv, paper_pothole_episodes.csv (per episode), paper_tests_summary.json
(Wilson 95 % CIs), every row stamped with the code version (sha1 of masq_mj.py + tasks_env.py + ppo_mt.py +
paper_tests_mj.py).
    python paper_tests_mj.py [--procs 2] [--n 200] [--only climb|pothole]
"""
import argparse
import csv
import hashlib
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); FS = os.path.dirname(HERE); ROOT = os.path.dirname(FS)
sys.path.insert(0, HERE)
CLIMB_MOTORS = ['gm37_555pm_12v_250rpm_enc', 'gm37_555pm_12v_160rpm_enc', 'jgb37_520_12v_330rpm', 'jgb37_520_12v_107rpm_enc']
SPEEDS = [0.1, 0.3, 0.5]; SOCS = [1.0, 0.8, 0.6]; DEPTHS = [0.030, 0.045, 0.060]


def code_hash():
    return hashlib.sha1(b''.join(open(os.path.join(HERE, f), 'rb').read()
                                 for f in ('masq_mj.py', 'tasks_env.py', 'ppo_mt.py', 'paper_tests_mj.py'))).hexdigest()[:10]


def wilson(k, n, z=1.96):
    if n == 0: return (float('nan'), float('nan'))
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (round(c - h, 4), round(c + h, 4))


def below_normal():
    if os.name == 'nt':
        try:
            import ctypes; ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)
        except Exception:
            pass


def policy_paths():
    c = {'ppo_cpu': [os.path.join(ROOT, 'rl_runs', 'mt', 'best_policy.npz')],
         'ppo_gpu': [os.path.join(ROOT, 'rl_runs', 'gpu', 'best_policy.npz'), os.path.expanduser('~/rl_runs/gpu/best_policy.npz')]}
    return {k: next((p for p in v if os.path.exists(p)), None) for k, v in c.items()}


# ------------------------------------------------------------------------------------------------ (b) climb ladder
def climb_formula(ymot, variant, mass, r, v, margin, v_batt, ilim):
    """reconfig_core.climb_limit_from_motor (VNH5019: drop 0, 0.05 Ohm; current limit = ilim)."""
    import masq_params as MP
    N, R, kt, i0, eta, vn = MP.motor_constants(ymot['variants'][variant]); Rt = R + 0.05; Ko = kt * N
    i = min((v_batt - Ko * v / r) / Rt, ilim); tau = max(0.0, Ko * eta * (i - i0))
    return math.degrees(math.asin(min(1.0, 4 * margin * tau / (r * mass * 9.81))))


def climb_job(arg):
    variant, = arg
    below_normal()
    import masq_mj as M
    s = M.MasqMJ(1, surface='asphalt', variant=variant, driver='vnh5019', nsub=2)
    mass = float(sum(s.m0.body_mass)); m = s.models[0]; rows = []
    for v in SPEEDS:
        for rep, soc in enumerate(SOCS):
            def climbs(deg):
                a = math.radians(deg); m.opt.gravity[:] = (-M.G * math.sin(a), 0.0, -M.G * math.cos(a))
                s.reset(soc=soc, settle=0.4); s.set_modules(np.zeros((1, 4)), np.full((1, 4), v / s.r)); vs = []
                for k in range(600):
                    s.step(1)
                    if k >= 400: vs.append(s.V[0, 0])
                return float(np.mean(vs)) >= 0.8 * v and not s.tipped[0] and s.R[0, 2, 2] > 0.9
            lo, hi = 0.0, 45.0
            if not climbs(0.25): best = 0.0
            elif climbs(hi): best = hi
            else:
                for _ in range(8):
                    mid = 0.5 * (lo + hi)
                    if climbs(mid): lo = mid
                    else: hi = mid
                best = 0.5 * (lo + hi)
            s.reset(soc=soc, settle=0.1); vb = float(s.vbat[0, 0]); il = float(s.ilim[0, 0])
            rows.append(dict(test='climb_ladder', motor=variant, speed_mps=v, rep=rep, soc=soc, pack_v=round(vb, 2),
                             i_limit_a=il, max_grade_deg=round(best, 2),
                             model_deg_m09_11v1=round(climb_formula(s.ymot, variant, mass, s.r, v, 0.9, 11.1, il), 2),
                             model_deg_m10_11v1=round(climb_formula(s.ymot, variant, mass, s.r, v, 1.0, 11.1, il), 2),
                             model_deg_m10_pack=round(climb_formula(s.ymot, variant, mass, s.r, v, 1.0, vb, il), 2),
                             grip_limit_deg=round(math.degrees(math.atan(0.8)), 1), mass_kg=round(mass, 2)))
            print('%s climb %-26s v %.1f soc %.1f -> %.1f deg (model m1.0 pack %.1f)' % (
                time.strftime('%H:%M:%S'), variant, v, soc, best, rows[-1]['model_deg_m10_pack']), flush=True)
    return rows


# ------------------------------------------------------------------------------------------------ (c) potholes
class Rolling:
    """rolling-only chain (no lifts, no width): out 3 s, reverse 2 s, crab out 3 s, rock 4 s at 1 Hz, repeat."""
    def __init__(self, env):
        self.env = env

    def __call__(self, o):
        import tasks_env as T
        e = self.env; s = e.sim; N = e.N; ar = np.arange(N); c = np.maximum(e.corner, 0)
        x0, x1, y0, y1 = (e.hole[:, k] for k in range(4)); wx, wy = s.xw[ar, c, 0], s.xw[ar, c, 1]
        # world direction out of the hole for the stuck wheel: towards the nearest wall, plus away from the centre
        d = np.stack([wx - x0, x1 - wx, wy - y0, y1 - wy], 1); k = d.argmin(1)
        ox = np.select([k == 0, k == 1], [-1.0, 1.0], 0.0); oy = np.select([k == 2, k == 3], [-1.0, 1.0], 0.0)
        cy, sy = np.cos(s.yaw), np.sin(s.yaw); bx, by = cy * ox + sy * oy, -sy * ox + cy * oy     # body frame
        t = np.mod(s.t, 12.0); v = 0.25
        vx = np.select([t < 3, t < 5, t < 8], [v * bx, -v * bx, 0.0], v * bx * np.sign(np.sin(2 * math.pi * t)))
        vy = np.select([t < 3, t < 5, t < 8], [v * by, -v * by, v * by], v * by * np.sign(np.sin(2 * math.pi * t)))
        steer, wheel = T.twist_to_modules(s, vx, vy, np.zeros(N))
        a = np.zeros((N, T.ACT_DIM)); a[:, 0:4] = steer; a[:, 4:8] = wheel; a[:, 8:12] = 0.0; a[:, 12:14] = 0.0
        return a


def pothole_job(arg):
    ctrl, depth, n, seed, ppath, motor = arg
    below_normal()
    import tasks_env as T
    import masq_mj as M
    env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motor, auto_reset=False, fixed=['stuck'])
    env.force_depth = depth; env.allow_soft = False
    obs = env.reset(seed=seed)
    if ctrl == 'escape':
        bl = T.Baseline(env); pol = lambda o: bl(o)
    elif ctrl == 'rolling':
        pol = Rolling(env)
    else:
        P = M.NpzPolicy(ppath); st = {'prev': obs.copy(), 'a': np.zeros((n, T.ACT_DIM))}
        def pol(o):
            a = P(np.concatenate([o, st['prev'], st['a']], 1)); st['prev'] = o; st['a'] = a
            return a
    alive = np.ones(n, bool); res = np.array(['timeout'] * n, dtype=object); tend = np.zeros(n)
    for _ in range(int(T.MAX_T['stuck'] / env.control_dt) + 3):
        obs, r, d, info = env.step(pol(obs)); new = d & alive
        res[new & info['success']] = 'success'; res[new & info['tipped']] = 'tipped'; tend[new] = env.sim.t[new]; alive &= ~d
        if not alive.any(): break
    tend[alive] = env.sim.t[alive]
    rows = [dict(test='pothole', controller=ctrl, motor=motor, depth_mm=round(depth * 1000), episode=i, seed=seed,
                 corner=T.CORNERS[env.corner[i]], hole_l_mm=round(1000 * (env.hole[i, 1] - env.hole[i, 0])),
                 hole_w_mm=round(1000 * (env.hole[i, 3] - env.hole[i, 2])), outcome=res[i], success=int(res[i] == 'success'),
                 time_s=round(float(tend[i]), 2), policy=os.path.basename(os.path.dirname(ppath)) + '/' + os.path.basename(ppath) if ppath else '')
            for i in range(n)]
    k = sum(r_['success'] for r_ in rows)
    print('%s pothole %-8s %-5s %2d mm: %d/%d success  CI %s' % (time.strftime('%H:%M:%S'), ctrl, motor, round(depth * 1000), k, n, wilson(k, n)), flush=True)
    return rows


def main():
    below_normal()
    ap = argparse.ArgumentParser(); ap.add_argument('--procs', type=int, default=2); ap.add_argument('--n', type=int, default=200)
    ap.add_argument('--seed', type=int, default=4242); ap.add_argument('--only', default='')
    ap.add_argument('--out', default=os.path.join(FS, 'rl'))
    ap.add_argument('--ctrls', default='', help='comma list of pothole controllers to run (default all), e.g. ppo_cpu,ppo_gpu')
    a = ap.parse_args(); code = code_hash(); pp = policy_paths()
    jobs = []
    if a.only in ('', 'climb'): jobs += [('climb', (v,)) for v in CLIMB_MOTORS]
    if a.only in ('', 'pothole'):
        for motor, ctrls in (('m555', ('escape', 'rolling', 'ppo_cpu', 'ppo_gpu')), ('m330', ('escape', 'rolling'))):
            for dep in DEPTHS:
                for ctrl in ctrls:
                    if ctrl.startswith('ppo') and not pp[ctrl]: continue
                    if a.ctrls and ctrl not in a.ctrls.split(','): continue
                    jobs.append(('pothole', (ctrl, dep, a.n, a.seed, pp.get(ctrl), motor)))
    print('paper tests: %d jobs on %d processes, code %s, policies %s' % (len(jobs), a.procs, code, pp), flush=True)
    t0 = time.time(); climb, pot = [], []
    with mp.get_context('spawn').Pool(a.procs) as pool:
        its = [pool.apply_async(climb_job if k == 'climb' else pothole_job, (arg,)) for k, arg in jobs]
        for (k, arg), it in zip(jobs, its):
            rows = it.get()
            for r in rows: r['code'] = code
            (climb if k == 'climb' else pot).extend(rows)
    os.makedirs(a.out, exist_ok=True); summ = dict(code=code, created=time.strftime('%Y-%m-%d %H:%M:%S'), n=a.n, seed=a.seed,
                                                   policies=pp, wall_s=round(time.time() - t0))
    if climb:
        with open(os.path.join(a.out, 'paper_climb_ladder.csv'), 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(climb[0].keys())); w.writeheader(); w.writerows(climb)
        summ['climb'] = {}
        for mo in CLIMB_MOTORS:
            for v in SPEEDS:
                R = [r for r in climb if r['motor'] == mo and r['speed_mps'] == v]
                if R:
                    g = [r['max_grade_deg'] for r in R]
                    summ['climb']['%s@%.1f' % (mo, v)] = dict(mean_deg=round(float(np.mean(g)), 2), min_deg=min(g), max_deg=max(g),
                                                             model_m09_11v1=R[0]['model_deg_m09_11v1'], model_m10_11v1=R[0]['model_deg_m10_11v1'],
                                                             model_m10_pack_mean=round(float(np.mean([r['model_deg_m10_pack'] for r in R])), 2))
    if pot:
        with open(os.path.join(a.out, 'paper_pothole_episodes.csv'), 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(pot[0].keys())); w.writeheader(); w.writerows(pot)
        summ['pothole'] = {}
        for motor in ('m555', 'm330'):
          for dep in DEPTHS:
            for ctrl in ('escape', 'rolling', 'ppo_cpu', 'ppo_gpu'):
                R = [r for r in pot if r['controller'] == ctrl and r['depth_mm'] == round(dep * 1000) and r['motor'] == motor]
                if R:
                    k = sum(r['success'] for r in R); ok_t = [r['time_s'] for r in R if r['success']]
                    summ['pothole']['%s_%s_%dmm' % (ctrl, motor, round(dep * 1000))] = dict(
                        success=round(k / len(R), 4), n=len(R), wilson95=wilson(k, len(R)),
                        tipped=round(float(np.mean([r['outcome'] == 'tipped' for r in R])), 4),
                        median_time_s=round(float(np.median(ok_t)), 2) if ok_t else None)
    json.dump(summ, open(os.path.join(a.out, 'paper_tests_summary.json'), 'w'), indent=1)
    print(json.dumps(summ, indent=1), flush=True)


if __name__ == '__main__':
    main()
