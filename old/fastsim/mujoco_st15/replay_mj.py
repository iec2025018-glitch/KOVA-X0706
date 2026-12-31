#!/usr/bin/env python3
"""Replay the lite-trained PPO policies (slope climb, slip recovery) in MuJoCo: 3-D viewer loop or headless score.

    python replay_mj.py --view                     # on-screen loop (mujoco.viewer.launch_passive), runs until closed
    python replay_mj.py --headless 24              # success rates in MuJoCo AND lite on the same scenario list

Policies: rl_runs/<task>/best_policy.npz (numpy actor; layout string in the npz). Observation = lite's
envs.MasqEnv._obs rebuilt from the MuJoCo state (masq_mj.lite_base_obs) + the task part:
  slope: [angle, x - 1, y, height]       slip: [y, sin yaw, cos yaw, x]
stacked as [obs_t, obs_t-1, a_t-1]; action = body twist (vx 0.5, vy 0.5, wz 2.0) through lite's swerve driver.
Every term exists in MuJoCo, but four are measured differently (said in the report):
  * pitch / roll: the real body attitude (springs, contact) instead of lite's quasi-static plane fit;
  * tip margin: the same pressure-point formula, from the MuJoCo wheel contact forces (lite: from its load model);
  * mean |slip|: from the wheel-centre velocities (lite: its tyre state). MuJoCo has no slip compliance, so this
    reads smaller (validate_mj launch test: 0.01-0.03 vs 0.04-0.08);
  * the board is a real 3 m x 4 m box (lite: height function), the slip patch a 0.5 mm proud box.
Scenarios follow lite's SlopeClimbEnv / SlipRecoveryDR resets (no observation noise, no latency, deterministic).
"""
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import masq_mj as M                                          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))                # masq_rl bundle root on the 2nd laptop (fastsim/..)
RUNS = [os.path.join(ROOT, 'rl_runs'), os.path.expanduser('~/rl_runs')]
SLIP_Y = -10.0
# motor shown per episode: the robot's 330 rpm, the 107 rpm encoder motor, and the middle of the RL 555 class
MOTORS = {'m330': 'jgb37_520_12v_330rpm', 'm107enc': 'jgb37_520_12v_107rpm_enc',
          'm555': 'gm37_555pm_12v_250rpm_enc'}     # the REAL GM37-555PM 1:19 (datasheet), firmware 6.5 A, cap 1.5 N m
# (before 24 Dec ~23:00 this was the old fastsim "555 class" 185 rpm / 5.65 kg.cm / 3.75 A, which was too weak)
LABEL = {'m330': '330 rpm (robot motor)', 'm107enc': '107 rpm encoder', 'm555': 'GM37-555 250 rpm (real)'}


def find_policy(task):
    for r in RUNS:
        p = os.path.join(r, task, 'best_policy.npz')
        if os.path.exists(p): return p
    return None


class Course:
    def __init__(self):
        self.s = M.MasqMJ(1, xml=M.build_xml(M.terrain_course, mu=0.8), surface='asphalt')
        self.patch = self.s.gid('patch'); self.board = self.s.gid('board')

    def setup(self, task, motor, mu_floor, mu_patch=0.22, deg=6.0):
        s = self.s; s.set_motor(MOTORS[motor], 'vnh5019'); s.set_mu(0, mu_floor)
        s.models[0].geom_friction[self.patch, 0] = mu_patch
        M.set_board(s.models[0], deg if task == 'slope' else 0.0)
        if task != 'slope':      # park the board out of the way (flat, below the floor)
            M.set_box(s.models[0], self.board, [2.5, 0, -0.2], [1.5, 2, 0.025])

    def episode(self, task, pol, motor, rng, deg=6.0, view=None, label=''):
        s = self.s
        if task == 'slope':
            self.setup(task, motor, mu_floor=0.8, deg=deg)
            y0, yaw0 = rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3)
            s.reset(x=0.0, y=y0, yaw=yaw0, soc=rng.uniform(0.7, 1.0), settle=0.4)
            max_t = 40.0; ang = math.radians(deg)
        else:
            self.setup(task, motor, mu_floor=0.8)
            vx, vy, wz = rng.uniform(0.15, 0.5), rng.uniform(-0.4, 0.4), rng.uniform(-2.5, 2.5)
            yaw0, y0 = rng.uniform(-1.0, 1.0), rng.uniform(-0.4, 0.4)
            c, sn = math.cos(yaw0), math.sin(yaw0)
            s.reset(x=0.0, y=SLIP_Y + y0, yaw=yaw0, soc=rng.uniform(0.7, 1.0), settle=0.4,
                    vel=np.array([[c * vx - sn * vy, sn * vx + c * vy, wz]]))
            s.drv.v_ramp[0] = (vx, vy, wz)
            max_t = 20.0
        obs = self.obs(task); prev = obs.copy(); a = np.zeros(3); res = 'timeout'
        t_wall = time.time(); k = 0
        # real-time pacing: wall clock (perf_counter) locked to sim time; RTF measured over the last ~2 s of wall time
        tw0 = time.perf_counter(); ts0 = float(s.t[0]); hist = [(tw0, ts0)]; busy = 0.0
        while s.t[0] < max_t - 1e-9:
            x = np.concatenate([obs, prev, a]); a = pol(x[None])[0]
            s.set_twist(a[0] * 0.5, a[1] * 0.5, a[2] * 2.0); s.step(5); k += 1
            prev = obs; obs = self.obs(task)
            if task == 'slope':
                up = (s.pos[0, 0] - 1.0) / math.cos(ang)
                if up >= 2.5: res = 'success'; break
                if abs(s.pos[0, 1]) > 1.9 or up > 2.95: res = 'left the board'; break
            else:
                yy = s.pos[0, 1] - SLIP_Y
                if s.pos[0, 0] >= 4.0 and abs(yy) < 0.15 and abs(s.yaw[0]) < 0.15: res = 'success'; break
                if abs(yy) > 2.0: res = 'left the lane'; break
            if s.tipped[0]: res = 'tipped'; break
            if view is not None:
                if not view.is_running(): return None
                info = ('slope %.0f deg, up the board %.2f / 2.50 m' % (deg, (s.pos[0, 0] - 1.0) / math.cos(ang)) if task == 'slope'
                        else 'slip patch (wet grass mu 0.22): x %.2f / 4.00 m, off line %.2f m, heading %.0f deg' % (
                            s.pos[0, 0], s.pos[0, 1] - SLIP_Y, math.degrees(s.yaw[0])))
                now = time.perf_counter(); hist.append((now, float(s.t[0])))
                while len(hist) > 2 and now - hist[0][0] > 2.0: hist.pop(0)
                rtf = (hist[-1][1] - hist[0][1]) / max(hist[-1][0] - hist[0][0], 1e-6)
                warn = '' if rtf > 0.97 or now - tw0 < 1.0 else '   !! SLOWER THAN REAL TIME: this laptop cannot keep up'
                view.set_texts([(None, None, label, ''), (None, M.mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                                 'sim time %.2f s   real-time factor %.2fx%s\nspeed %.2f m/s   motor: %s   battery %.1f V' % (
                                     s.t[0], rtf, warn, math.hypot(*s.V[0, :2]), LABEL[motor], s.vbat[0, 0]), info)])
                view.sync()
                target = tw0 + (float(s.t[0]) - ts0); busy += time.perf_counter() - now
                dt = target - time.perf_counter()
                if dt > 0: time.sleep(dt)
        if view is not None:
            wall = time.perf_counter() - tw0; simt = float(s.t[0]) - ts0
            with open(os.path.join(HERE, 'results', 'replay_view.log'), 'a') as fh:
                fh.write('%s %s %s deg %.1f: sim %.2f s in wall %.2f s -> RTF %.3f\n' % (time.strftime('%H:%M:%S'), task, motor, deg, simt, wall, simt / max(wall, 1e-6)))
        return res, float(s.t[0])

    def obs(self, task):
        s = self.s; b = M.lite_base_obs(s)[0]
        if task == 'slope':
            g = self.board; m = s.models[0]
            q = m.geom_quat[g]; ang = 2 * math.atan2(-q[2], q[0])    # board pitch (rad)
            t_ = np.array([ang, s.pos[0, 0] - 1.0, s.pos[0, 1], max(s.pos[0, 0] - 1.0, 0.0) * math.tan(ang)])
        else:
            t_ = np.array([s.pos[0, 1] - SLIP_Y, math.sin(s.yaw[0]), math.cos(s.yaw[0]), s.pos[0, 0]])
        return np.concatenate([b, t_]).astype(np.float64)


PLAYLIST = [('slope', 'm330', 5.0), ('slope', 'm555', 10.0), ('slope', 'm107enc', 8.0), ('slip', 'm330', 0),
            ('slip', 'm555', 0), ('slope', 'm330', 9.0), ('slip', 'm107enc', 0)]


def view_loop():
    import mujoco.viewer
    pols = {t: find_policy(t) for t in ('slope', 'slip')}
    print('policies:', pols, flush=True)
    P = {t: M.NpzPolicy(p) for t, p in pols.items() if p}
    co = Course(); rng = np.random.default_rng(int(time.time()))
    v = mujoco.viewer.launch_passive(co.s.models[0], co.s.datas[0], show_left_ui=False, show_right_ui=False)
    v.cam.type = M.mujoco.mjtCamera.mjCAMERA_TRACKING; v.cam.trackbodyid = co.s.b_base
    v.cam.distance = 1.4; v.cam.elevation = -20; v.cam.azimuth = 135
    if os.name == 'nt':          # bring the 3-D window up full screen, tuck the console away
        try:
            import ctypes; time.sleep(1.5); u32 = ctypes.windll.user32
            hw = u32.FindWindowW(None, 'MuJoCo : masqiller')
            if hw: u32.ShowWindow(hw, 3); u32.SetForegroundWindow(hw)
            con = ctypes.windll.kernel32.GetConsoleWindow()
            if con: u32.ShowWindow(con, 6)
        except Exception as e:
            print('window placement failed:', e)
    n = 0; tally = {}
    while v.is_running():
        P = {t: M.NpzPolicy(p) for t, p in ((t, find_policy(t)) for t in ('slope', 'slip')) if p}   # latest best
        for task, motor, deg in PLAYLIST:
            if task not in P: continue
            n += 1
            lab = ('Episode %d: trained policy, %s' % (n, 'SLOPE CLIMB' if task == 'slope' else 'SLIP RECOVERY')) + \
                  '   (MuJoCo 3-D physics; policy trained in the fast 2-D sim)'
            r = co.episode(task, P[task], motor, rng, deg=deg, view=v, label=lab)
            if r is None: return
            key = '%s %s' % (task, motor); ok, tot = tally.get(key, (0, 0)); tally[key] = (ok + (r[0] == 'success'), tot + 1)
            print('%-6s %-8s %4.1f deg -> %-15s %.1f s   tally %s' % (task, motor, deg, r[0], r[1], tally), flush=True)
            t_end = time.time() + 2.0
            while time.time() < t_end and v.is_running():
                v.set_texts([(None, None, 'Result: %s after %.1f s' % (r[0].upper(), r[1]), ''),
                             (None, M.mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, 'so far: ' + ', '.join(
                                 '%s %d/%d' % (k_, a_, b_) for k_, (a_, b_) in tally.items()), '')])
                v.sync(); time.sleep(0.05)
            if not v.is_running(): return


def headless(n, seed=7):
    """success per task x motor in MuJoCo, and in lite on the same reset ranges (lite numbers from rl_envs eval)."""
    co = Course(); rng = np.random.default_rng(seed); out = {}
    for task in ('slope', 'slip'):
        p = find_policy(task)
        if not p: continue
        pol = M.NpzPolicy(p)
        for motor in MOTORS:
            res = []
            for k in range(n):
                deg = rng.uniform(3.0, 12.0) if task == 'slope' else 0.0
                r = co.episode(task, pol, motor, rng, deg=deg); res.append((r[0], deg))
            ok = [d for r_, d in res if r_ == 'success']
            out['%s_%s' % (task, motor)] = dict(success=len(ok) / n, lite_success=lite_score(task, pol, motor, n, seed), outcomes={o: sum(r_ == o for r_, _ in res) for o in set(r_ for r_, _ in res)},
                                                 succ_deg=[round(d, 1) for d in ok] if task == 'slope' else None)
            print(task, motor, out['%s_%s' % (task, motor)], flush=True)
    return out


def lite_score(task, pol, motor, n, seed):
    """the same policy in lite (rl_envs task env, randomize=False: no grip / payload / noise DR; the motor class
    still draws its per-unit spread), n episodes, deterministic."""
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'rl'))
    import rl_envs
    saved = (rl_envs.motor_spec, dict(rl_envs.DRIVERS))
    if motor == 'm555':   # the REAL GM37-555 (rl_envs' own 'm555' class is the old, too-weak range): datasheet constants,
        ms0 = rl_envs.motor_spec   # VNH5019 with the firmware 6.5 A limit (monkeypatched in this process only)
        rl_envs.motor_spec = lambda rng, cls, ymot: ((dict(ymot['variants']['gm37_555pm_12v_250rpm_enc']), 4e-6)
                                                     if cls == 'm555' else ms0(rng, cls, ymot))
        d0 = rl_envs.DRIVERS['vnh5019']; rl_envs.DRIVERS.update(l298n=(d0[0], d0[1], 6.5), vnh5019=(d0[0], d0[1], 6.5))
    try:
        env = rl_envs.TASKS[task](n_envs=n, randomize=False, seed=seed, motor_class=motor, auto_reset=False)
        obs = env.reset(seed=seed)
    finally:
        rl_envs.motor_spec = saved[0]; rl_envs.DRIVERS.clear(); rl_envs.DRIVERS.update(saved[1])
    prev = obs.copy(); a = np.zeros((n, 3)); alive = np.ones(n, bool); succ = np.zeros(n, bool)
    for _ in range(int(round(env.max_time / env.control_dt)) + 2):
        a = pol(np.concatenate([obs, prev, a], 1)); prev = obs
        obs, r, d, info = env.step(a)
        new = d & alive; succ[new] = info['success'][new]; alive &= ~d
        if not alive.any(): break
    return float(succ.mean())


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--view', action='store_true'); ap.add_argument('--headless', type=int, default=0)
    a = ap.parse_args()
    if a.view: view_loop()
    if a.headless:
        import json
        r = headless(a.headless); os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
        json.dump(r, open(os.path.join(HERE, 'results', 'replay_headless.json'), 'w'), indent=1)
