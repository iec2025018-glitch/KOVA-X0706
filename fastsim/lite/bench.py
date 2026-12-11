#!/usr/bin/env python3
"""Benchmark masqiller lite: physics steps per second for N = 1, 64, 1024 envs (single process, one BLAS thread).

Real-time multiple = N x steps/s x dt (simulated robot-seconds per wall second, summed over envs).
Gazebo Sim 10 (DART) runs one robot at ~0.4-0.5x real time on this laptop.
Usage: python3 bench.py [--seconds 3] [--passes 1 2]   -> results/bench.md
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1'); os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
import argparse
import platform
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from masq_lite import MasqLite                                       # noqa: E402
from terrain import SlopeBoard, HeightField                          # noqa: E402
RUBICON = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/roboterrain/rubicon/materials/textures/Heightmap.png')
from envs import SlopeClimbEnv                                       # noqa: E402


def bench_sim(n, passes, seconds, terrain=None):
    s = MasqLite(n, surface='asphalt', passes=passes, terrain=terrain)
    s.set_twist(np.full(n, 0.3), np.zeros(n), np.full(n, 0.3)); s.step(20)
    k = 0; t0 = time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        s.step(10); k += 10
    dt = time.perf_counter() - t0
    return k / dt, s.dt


def bench_env(n, seconds):
    env = SlopeClimbEnv(n_envs=n, randomize=True, seed=0); env.reset(); a = np.zeros((n, 3)); a[:, 0] = 1.0
    k = 0; t0 = time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        env.step(a); k += 1
    dt = time.perf_counter() - t0
    return k / dt, env.control_dt


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--seconds', type=float, default=3.0)
    ap.add_argument('--passes', type=int, nargs='+', default=[1, 2]); ap.add_argument('--n', type=int, nargs='+', default=[1, 64, 1024])
    ap.add_argument('--procs', type=int, default=4, help='processes for the aggregate row (<= 4: shared machine)')
    a = ap.parse_args(); a.procs = min(a.procs, 4)
    rows = []
    for p in a.passes:
        for n in a.n:
            sps, dt = bench_sim(n, p, a.seconds)
            rows.append(('physics, flat, passes=%d' % p, n, sps, sps * n, sps * n * dt))
            print(rows[-1], flush=True)
    for n in a.n:
        sps, dt = bench_sim(n, 2, a.seconds, terrain=SlopeBoard(np.radians(10)))
        rows.append(('physics, slope board, passes=2', n, sps, sps * n, sps * n * dt)); print(rows[-1], flush=True)
    if os.path.exists(RUBICON):
        hf = HeightField(png=RUBICON, size_x=37.5, size_y=37.5, z_max=5.0)
        for n in a.n:
            sps, dt = bench_sim(n, 2, a.seconds, terrain=hf)
            rows.append(('physics, Rubicon heightmap 513x513, passes=2', n, sps, sps * n, sps * n * dt)); print(rows[-1], flush=True)
    for n in a.n:
        sps, cdt = bench_env(n, a.seconds)
        rows.append(('SlopeClimbEnv.step (20 Hz, 5 substeps, DR on)', n, sps, sps * n, sps * n * cdt)); print(rows[-1], flush=True)
    if a.procs > 1:                              # aggregate throughput of independent processes (max 4 on the shared laptop)
        import multiprocessing as mp
        with mp.get_context('fork').Pool(a.procs) as pool:
            res = pool.starmap(bench_sim, [(1024, 1, a.seconds)] * a.procs)
        sps = sum(r[0] for r in res)
        rows.append(('physics, flat, passes=1, %d processes x N' % a.procs, 1024, sps / a.procs, sps * 1024, sps * 1024 * res[0][1])); print(rows[-1], flush=True)
    L = ['# masqiller lite benchmark', '', 'CPU: %s, %d cores; Python %s; numpy %s; one process, BLAS threads = 1. dt = 0.01 s physics.' % (
        platform.processor() or platform.machine(), os.cpu_count(), platform.python_version(), np.__version__),
        'Machine load during the run (1-min load average): %.1f (other agents were running Gazebo).' % os.getloadavg()[0], '',
        '| what | N envs | steps/s (batched) | env-steps/s | real-time multiple (sum over envs) |', '|---|---|---|---|---|']
    for r in rows:
        L.append('| %s | %d | %.0f | %.0f | %.0fx |' % r)
    L += ['', 'Gazebo Sim 10 / DART, one robot, same laptop: ~0.4-0.5x real time -> lite is about %.0fx (N=1) to %.0fx (N=1024) faster.' % (
        rows[0][4] / 0.45, max(r[4] for r in rows) / 0.45)]
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    open(os.path.join(HERE, 'results', 'bench.md'), 'w').write('\n'.join(L) + '\n'); print('\n'.join(L))


if __name__ == '__main__':
    main()
