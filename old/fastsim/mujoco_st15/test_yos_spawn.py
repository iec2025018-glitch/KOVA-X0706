#!/usr/bin/env python3
"""Tests for the Yosemite-patch spawn fix (25 Dec 2026, change_reasons/22_mujoco_false_tip_at_start.md).

    ~/.venvs/masq_rl/bin/python test_yos_spawn.py          (about 1 min, 1 process; exit code 0 = all pass)

1. false tips gone: every (task, seed) that tipped by t = 0.1 s under the old spawn (video-helper episodes: n = 2, env
   slot 1 on a Yosemite patch, seeds 0-99) now starts upright, at most 35 deg, and is not tipped at t = 0.05 / 0.1 s.
2. real tips still count, no grace period: (a) robot turned upside down right after reset -> tipped at the first
   step (t = 0.05 s); (b) robot kicked into a roll right after reset -> tipped within the first second.
3. synthetic terrain unchanged: flat / tilted-gravity / box episodes are bit-identical to the pre-fix env (same
   qpos after reset and after 1 s), and the random draws of every episode (task hardness, motors, patch choice,
   rng state) are identical.
"""
import math
import os
import sys
import types

os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np                                            # noqa: E402
import tasks_env as T                                         # noqa: E402

OLD = os.path.expanduser('~/swerve_metrics/masqiller_tests/results/tasks_env.py.pre_falsetip')
# tipped at t <= 0.1 s with the old spawn, scripted controller, seeds 0-99 (scan 25 Dec 05:00)
AFFECTED = {'slope': [2, 4, 6, 7, 8, 9, 10, 11, 12, 13, 15, 18, 19, 22, 23, 24, 26, 29, 30, 31, 33, 36, 38, 42, 43, 48, 50,
                      51, 53, 56, 57, 62, 63, 65, 68, 76, 78, 79, 81, 82, 83, 84, 86, 92, 95, 96],
            'side': [0, 1, 26, 29, 30, 54, 75, 78, 79, 83, 85], 'steps': [41]}
MOTORS2 = ['m555', 'm555']
FAIL = []


def check(ok, msg):
    print(('PASS ' if ok else 'FAIL ') + msg, flush=True)
    if not ok: FAIL.append(msg)


def episode(mod, task, seed, n=2):
    env = mod.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=(['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n],
                           auto_reset=False, fixed=[task])
    return env, env.reset(seed=seed)


def tilt_deg(env, i):
    return math.degrees(math.acos(min(1.0, float(env.sim.upg[i]))))


def test_false_tips_gone():
    bad = []
    for task, seeds in AFFECTED.items():
        for seed in seeds:
            env, obs = episode(T, task, seed); bl = T.Baseline(env); i = 1
            t0 = tilt_deg(env, i); tips = []
            for _ in range(2):
                obs, r, d, info = env.step(bl(obs)); tips.append(bool(info['tipped'][i]))
            if not (env.on_yos[i] and t0 < 35.0 and not any(tips) and env.spawn_diag[i]['start_ok']):
                bad.append((task, seed, round(t0, 1), tips))
    n = sum(len(v) for v in AFFECTED.values())
    check(not bad, 'false tips gone on %d previously affected Yosemite starts %s' % (n, bad if bad else ''))


def test_real_tips_count():
    M = T.M; mj = M.mujoco
    # (a) upside down right after a valid Yosemite reset -> tipped at the first control step
    env, obs = episode(T, 'slope', 0); i = 1; s = env.sim; d = s.datas[i]
    q = d.qpos[3:7].copy(); flip = np.zeros(4); mj.mju_mulQuat(flip, q, np.array([0.0, 1.0, 0.0, 0.0])); d.qpos[3:7] = flip
    d.qpos[2] += 0.3; mj.mj_forward(s.models[i], d); s._read(i); s._state()
    obs, r, dn, info = env.step(np.zeros((env.N, T.ACT_DIM)))
    check(bool(info['tipped'][i]) and abs(float(s.t[i]) - 0.05) < 1e-6,
          'upside-down robot counted as tipped at the first step t = %.2f s (no grace period)' % s.t[i])
    # (b) kicked into a roll at t = 0 -> really tips within the first second, and it is counted
    for task, seed in (('side', 2), ('slope', 0), ('steps', 0)):
        env, obs = episode(T, task, seed); s = env.sim; d = s.datas[i]
        d.qvel[3] = 8.0     # rad/s about the body x axis (free joint: body frame); 6 rad/s does not tip it, 8 does (0.2 s)
        mj.mj_forward(s.models[i], d); s._read(i); s._state()
        t_tip = None
        for _ in range(20):
            obs, r, dn, info = env.step(np.zeros((env.N, T.ACT_DIM)))
            if info['tipped'][i]: t_tip = float(s.t[i]); break
        check(t_tip is not None and 0.05 < t_tip <= 1.0 + 1e-9, 'roll-kicked robot (%s seed %d) counted as tipped at t = %s s' % (task, seed, t_tip))


def load_old():
    mod = types.ModuleType('tasks_env_prefix'); mod.__file__ = os.path.join(HERE, 'tasks_env.py')
    sys.modules['tasks_env_prefix'] = mod
    exec(compile(open(OLD).read(), OLD, 'exec'), mod.__dict__)
    return mod


def test_synthetic_unchanged():
    if not os.path.exists(OLD):
        print('SKIP synthetic-unchanged test: %s missing' % OLD); return
    O = load_old()
    for task, seed, n in (('slope', 3, 4), ('side', 5, 4), ('steps', 7, 4), ('stuck', 11, 3), ('ditch', 13, 3)):
        eo, _ = episode(O, task, seed, n); en, _ = episode(T, task, seed, n)
        flat = ~en.on_yos
        same_draws = (np.array_equal(eo.hard, en.hard) and np.array_equal(eo.motor_id, en.motor_id)
                      and np.array_equal(eo.on_yos, en.on_yos) and eo.rng.bit_generator.state == en.rng.bit_generator.state)
        same0 = np.array_equal(eo.sim.qpos[flat], en.sim.qpos[flat])
        a = np.zeros((n, T.ACT_DIM)); a[:, 4:8] = 0.3
        for _ in range(20):
            eo.step(a); en.step(a)
        same1 = np.array_equal(eo.sim.qpos[flat], en.sim.qpos[flat])
        check(same_draws and same0 and same1, '%s seed %d: synthetic slots bit-identical to the pre-fix env (draws %s, reset %s, 1 s %s)'
              % (task, seed, same_draws, same0, same1))


if __name__ == '__main__':
    test_false_tips_gone()
    test_real_tips_count()
    test_synthetic_unchanged()
    print('ALL PASS' if not FAIL else '%d FAILED' % len(FAIL))
    sys.exit(1 if FAIL else 0)
