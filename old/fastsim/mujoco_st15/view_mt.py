#!/usr/bin/env python3
"""On-screen MuJoCo viewer for the multi-task RL (24 Dec 2026): the realistic CAD masqiller (16.31 kg, real GM37-555
1:19 motors) plays every task of tasks_env.py in a loop, in TRUE real time (wall clock locked to sim time).

Policy: the newest multi-task checkpoint rl_runs/mt/latest_policy.npz (reloaded every episode, so the robot gets
better during the night). Before the first checkpoint exists it shows the SCRIPTED BASELINE, labelled as such.
Overlay: task, episode, policy, sim time, real-time factor (warns if the laptop cannot keep up), speed, lifts, width.

    python view_mt.py            (Windows: VIEWER_MT.bat via schtasks /it, window "MuJoCo viewer")
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import masq_mj as M            # noqa: E402
import tasks_env as T          # noqa: E402
import mujoco                  # noqa: E402
import mujoco.viewer           # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
CK = os.path.join(ROOT, 'rl_runs', 'mt')
PLAYLIST = [('stuck', 'm555'), ('ditch', 'm555'), ('steps', 'm555'), ('slope', 'm555'), ('stuck', 'm555'), ('ditch', 'm555'),
            ('side', 'm555'), ('stuck', 'm330'), ('steps', 'm555'), ('ditch', 'm555')]
MOTOR_TXT = {'m555': 'GM37-555 1:19 250 rpm (real, 6.5 A limit)', 'm330': 'JGB37-520 330 rpm', 'm107enc': 'JGB37-520 107 rpm'}
NAME = {'stuck': 'STUCK WHEEL: one wheel in a 30-60 mm hole, get it out', 'ditch': 'DITCH CROSSING: trench 80-250 mm wide',
        'slope': 'SLOPE CLIMB 3-25 deg', 'side': 'SIDE-SLOPE TRAVERSE', 'steps': 'ROCKS / STEPS 20-60 mm',
        'narrow': 'NARROW PASSAGE (use the width)', 'slip': 'LOW-GRIP PATCH / SOFT GROUND', 'omni': 'REVERSE / SIDEWAYS TO A GOAL'}


def load_policy():
    p = os.path.join(CK, 'latest_policy.npz')
    if os.path.exists(p):
        try:
            return M.NpzPolicy(p), 'RL policy (checkpoint %s)' % time.strftime('%H:%M', time.localtime(os.path.getmtime(p)))
        except Exception as e:     # file being replaced right now: retry next episode
            print('policy load failed:', e, flush=True)
    return None, 'SCRIPTED BASELINE (no RL checkpoint yet)'


def main():
    env = T.MultiTaskEnv(1, seed=int(time.time()) % 100000, randomize=True, visual=True, auto_reset=False, motor_class='m555')
    s = env.sim; m = s.models[0]; d = s.datas[0]
    v = mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False)
    v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING; v.cam.trackbodyid = s.b_base
    v.cam.distance = 1.6; v.cam.elevation = -22; v.cam.azimuth = 135
    if os.name == 'nt':
        try:
            import ctypes; time.sleep(1.5); u32 = ctypes.windll.user32
            hw = u32.FindWindowW(None, 'MuJoCo : masqiller')
            if hw: u32.ShowWindow(hw, 3); u32.SetForegroundWindow(hw)
        except Exception as e:
            print('window placement failed:', e)
    n = 0; tally = {}
    while v.is_running():
        for task, motor in PLAYLIST:
            if not v.is_running(): return
            pol, ptxt = load_policy(); n += 1
            env.tasks = [task]; env.task_p = np.array([1.0]); env.levels[task] = 1.0; env.motor_class = motor
            obs = env.reset(); prev = obs.copy(); a = np.zeros((1, T.ACT_DIM)); bl = T.Baseline(env)
            if env.on_yos[0]: v.update_hfield(0)          # new Yosemite patch: re-upload the heightfield to the GPU
            ytxt = '  [real Yosemite ground: %s, %.0f deg]' % (T.YOS['cls'][env.yos_k[0]], T.YOS['grade'][env.yos_k[0]]) if env.on_yos[0] else ''
            extra = (' width %.0f mm, depth %.0f mm' % (1000 * env.ditch_w[0], 1000 * env.depth[0])) if task == 'ditch' else \
                    (' hole depth %.0f mm' % (1000 * env.depth[0])) if task == 'stuck' else ''
            tw0 = time.perf_counter(); ts0 = float(s.t[0]); hist = [(tw0, ts0)]; res = 'timeout'
            while True:
                act = pol(np.concatenate([obs, prev, a], 1)) if pol is not None else bl(obs)
                prev = obs; a = act
                obs, r, dn, info = env.step(act)
                if dn[0]:
                    res = 'SUCCESS' if info['success'][0] else 'TIPPED' if info['tipped'][0] else 'TIMEOUT / FAILED'; break
                if not v.is_running(): return
                now = time.perf_counter(); hist.append((now, float(s.t[0])))
                while len(hist) > 2 and now - hist[0][0] > 2.0: hist.pop(0)
                rtf = (hist[-1][1] - hist[0][1]) / max(hist[-1][0] - hist[0][0], 1e-6)
                warn = '' if rtf > 0.97 or now - tw0 < 1.0 else '   !! SLOWER THAN REAL TIME: this laptop cannot keep up'
                dist = float(np.hypot(*(env.goal[0, :2] - s.pos[0, :2])))
                v.set_texts([(None, None, 'Episode %d: %s%s%s   [%s]' % (n, NAME[task], extra, ytxt, ptxt), ''),
                             (None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                              'sim time %.2f s   real-time factor %.2fx%s\nspeed %.2f m/s   motor: %s' % (
                                  float(s.t[0]) - ts0, rtf, warn, math.hypot(*s.V[0, :2]), MOTOR_TXT[motor]),
                              'lifts %s mm   width %.0f mm   to goal %.2f m' % (
                                  ' '.join('%.0f' % (1000 * x) for x in s.lift[0]), 1000 * float(np.mean(s.width[0])), dist))])
                v.sync()
                dt = tw0 + (float(s.t[0]) - ts0) - time.perf_counter()
                if dt > 0: time.sleep(dt)
            key = task; ok, tot = tally.get(key, (0, 0)); tally[key] = (ok + (res == 'SUCCESS'), tot + 1)
            wall = time.perf_counter() - tw0; simt = float(s.t[0]) - ts0
            line = '%s ep %d %-7s %-5s %s -> %-16s sim %.1f s wall %.1f s RTF %.2f  [%s]' % (
                time.strftime('%H:%M:%S'), n, task, motor, extra, res, simt, wall, simt / max(wall, 1e-6), ptxt)
            print(line, flush=True)
            try:
                os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
                with open(os.path.join(HERE, 'results', 'view_mt.log'), 'a') as fh: fh.write(line + '\n')
            except OSError:
                pass
            t_end = time.time() + 2.5
            while time.time() < t_end and v.is_running():
                v.set_texts([(None, None, 'Result: %s after %.1f s   [%s]' % (res, simt, ptxt), ''),
                             (None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, 'so far: ' + ', '.join(
                                 '%s %d/%d' % (k_, a_, b_) for k_, (a_, b_) in tally.items()), '')])
                v.sync(); time.sleep(0.05)


if __name__ == '__main__':
    if os.name == 'nt':
        try:
            import ctypes; ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)
        except Exception:
            pass
    main()
