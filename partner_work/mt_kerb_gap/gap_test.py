#!/usr/bin/env python3
"""Why does `mt` get past the 40 / 60 mm kerbs in the full Gazebo runs but not in the MuJoCo kerb test?
One change at a time, same policies, MuJoCo only. Nothing in the kit is changed; the scene is overridden here.
  gap_test.py --kit <dev_kit> --out results --seed 777 --n 100 --arms A,B --procs 2
Arms (each differs from A in ONE thing, except X and Y):
  A  our kerb: 8 m wide, stays high behind the edge; start at rest 0.45-0.70 m before it; 555 motor; one 30 s try
  B  slab as in the Gazebo world: 1.6 m wide, 1.0 m deep, flat ground around it
  W  slab 1.0 m deep but 7.6 m wide (depth of B, cannot be passed at the side)
  C  start with the front wheels against the kerb (edge 0.245 m from the centre: 0-6 cm gap, never overlapping)
  F  friction 0.8 everywhere
  M  wheels as in the Gazebo model: lossless velocity servo, 1.5 N m limit (A: 555 DC motor with gear losses, 1.1-1.5 N m)
  N  no height map (scan part of the observation 0, as the robot runner sends when the map is missing)
  T  150 s in place of 30 s (the time of five skill calls)
  Y  B + C + F + M together, 30 s (nearest to the Gazebo situation)
  Y_B, Y_C, Y_F, Y_M   Y with that one change taken out again
  X  B + C + F + T together
Scored from the true wheel positions, not from the policy's own success flag:
  passed      robot centre crossed x = 1.9 m (the skill's own rule, here and on the robot; 0.2 m or more past the slab's far
              edge), any sideways position
  over        passed, and all four wheels were on top of the slab at some moment (not necessarily together)
  part        passed, 1-3 of the wheels were on top at some moment (corner cut)
  around      passed, no wheel was ever on top
  top_max     most wheels on top at the same moment"""
import argparse, csv, multiprocessing as mp, os, sys, time

ARMS = dict(A={}, M=dict(servo=1), N=dict(noscan=1), Y=dict(slab=0.8, close=1, mu=0.8, servo=1), B=dict(slab=0.8), W=dict(slab=3.8), C=dict(close=1), F=dict(mu=0.8), T=dict(tmax=150.0),
            Y_B=dict(close=1, mu=0.8, servo=1), Y_C=dict(slab=0.8, mu=0.8, servo=1), Y_F=dict(slab=0.8, close=1, servo=1), Y_M=dict(slab=0.8, close=1, mu=0.8),
            X=dict(slab=0.8, close=1, mu=0.8, tmax=150.0))


def job(a):
    arm, ctrl, h, n, seed, kit, out = a; f = os.path.join(out, f'{arm}_{ctrl}_{h}_s{seed}_n{n}.csv')
    if os.path.exists(f): return f, 0.0
    os.nice(10); t0 = time.time(); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
    import numpy as np, tasks_env as T, masq_mj as M
    o_ = ARMS[arm]; z = h / 1000.0; T.YOS_TASKS = {k: v for k, v in T.YOS_TASKS.items() if k != 'steps'}
    if 'tmax' in o_: T.MAX_T['steps'] = o_['tmax']
    edge = np.zeros(n); far = np.zeros(n); half = o_.get('slab', 4.0)

    class Env(T.MultiTaskEnv):
        def _setup_steps(self, i, hard, mu):
            xk = self.rng.uniform(0.45, 0.7)
            if 'close' in o_: xk = 0.245      # just clear of the front wheels at the largest start yaw (0.2 rad) and width
            edge[i] = xk
            if 'mu' in o_: self.sim.set_mu(i, o_['mu'])
            if 'servo' in o_: self.sim.set_motor_raw(i, 1.5 / 7.0, 0.3, 1.0, 0.0, 0.0, 7.0, float(self.sim.arm[i, 0]))
            if 'slab' in o_: self._floor(i); far[i] = xk + 1.0
            else: self._floor(i, x1=xk); far[i] = xk + 1.0
            self._box(i, 1, xk, xk + 1.0 if 'slab' in o_ else 6.0, -half, half, z, col='kerb'); self.goal[i] = (2.0, 0.0, 0.0)

    e = Env(n, seed=seed, randomize=True, motor_class='m555', auto_reset=False, fixed=['steps'], tilt_fail_deg=0.0, tilt_redraw=False)
    def see(o):
        if 'noscan' in o_: o = o.copy(); o[:, 45:] = 0.0
        return o
    o = see(e.reset(seed=seed)); s = e.sim; s0 = s.xw.copy(); lap0 = ((s0[..., 0] + s.r * np.cos(s.yaw)[:, None] + 0.015 * np.abs(np.sin(s.yaw))[:, None]) > edge[:, None]).any(1); print(f'{arm} {ctrl} {h}: wheels overlapping the kerb after the settle: {int(lap0.sum())}/{n}, smallest gap {1000 * float((edge - (s0[..., 0].max(1) + s.r)).min()):.0f} mm', flush=True); st = [o.copy(), np.zeros((n, T.ACT_DIM))]
    P = M.NpzPolicy(os.path.join(kit, 'rl_runs', ctrl, 'best_policy.npz'))
    alive = np.ones(n, bool); passed = np.zeros(n, bool); why = np.array(['timeout'] * n, object); tend = np.zeros(n)
    ever = np.zeros((n, 4), bool); top = np.zeros(n, int); xmax = np.full(n, -9.0); yabs = np.zeros(n); yawm = np.zeros(n)
    for _ in range(int(T.MAX_T['steps'] / e.control_dt) + 3):
        act = P(np.concatenate([o, st[0], st[1]], 1)); st[0] = o; st[1] = act; o, r, d, info = e.step(act); o = see(o)
        w = s.xw; on = (w[..., 0] > edge[:, None]) & (w[..., 0] < (far[:, None] if 'slab' in o_ else 6.0)) & (np.abs(w[..., 1]) < half) & \
            (w[..., 2] > s.r + z - 0.012)
        on &= alive[:, None]; ever |= on; top = np.maximum(top, on.sum(1))
        x = s.pos[:, 0]; xmax[alive] = np.maximum(xmax, x)[alive]; yabs[alive] = np.maximum(yabs, np.abs(s.pos[:, 1]))[alive]
        yawm[alive] = np.maximum(yawm, np.abs(np.degrees(s.yaw)))[alive]
        p = alive & (x >= 1.9) & ~info['tipped']; passed |= p; why[p] = 'passed'
        t = alive & info['tipped']; oob = (np.abs(s.pos[:, 0]) > 3.8) | (np.abs(s.pos[:, 1]) > 3.8)
        why[t & oob] = 'left_area'; why[t & ~oob] = 'tipped'; new = alive & (p | d); tend[new] = s.t[new]; alive &= ~new
        if not alive.any(): break
    tend[alive] = s.t[alive]; R = []
    for i in range(n):
        k = int(ever[i].sum()); route = '' if not passed[i] else 'over' if k == 4 else 'part' if k else 'around'
        R.append(dict(arm=arm, controller=ctrl, kerb_mm=h, seed=seed, episode=i, outcome=why[i], route=route, wheels_ever_on_top=k,
                      top_max=int(top[i]), max_x_past_edge_m=round(float(xmax[i] - edge[i]), 3), max_abs_y_m=round(float(yabs[i]), 2),
                      max_abs_yaw_deg=round(float(yawm[i]), 0), time_s=round(float(tend[i]), 1)))
    with open(f + '.tmp', 'w', newline='') as g: wr = csv.DictWriter(g, list(R[0])); wr.writeheader(); wr.writerows(R)
    os.replace(f + '.tmp', f); return f, time.time() - t0


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--kit', required=True); p.add_argument('--out', default='results')
    p.add_argument('--n', type=int, default=100); p.add_argument('--seed', type=int, default=777); p.add_argument('--arms', default='A,B')
    p.add_argument('--ctrl', default='mt,mt_fixtip'); p.add_argument('--h', default='40,60'); p.add_argument('--procs', type=int, default=2)
    a = p.parse_args(); os.makedirs(a.out, exist_ok=True); t0 = time.time()
    J = [(r, c, int(h), a.n, a.seed, os.path.abspath(a.kit), os.path.abspath(a.out)) for r in a.arms.split(',') for h in a.h.split(',') for c in a.ctrl.split(',')]
    with mp.get_context('spawn').Pool(a.procs, maxtasksperchild=1) as pool:
        for k, (f, s) in enumerate(pool.imap_unordered(job, J), 1): print(time.strftime('%H:%M:%S'), f'{k}/{len(J)}', os.path.basename(f), f'{s:.0f} s', flush=True)
    print('ALL DONE %.0f s' % (time.time() - t0), flush=True)
