#!/usr/bin/env python3
"""Generate replay vectors for test_stepper_encoder.cpp from the Python reference (swerve_sim_env stepper_axis.py).

Each case runs AxisController against the StepperPlant + AS5600Model (load spikes -> real lost steps) and writes
  case <name> <closed> <multiturn> <enc_zero> <saved_pos> <init_counter_units|nan>
  <dt> <target> <raw> <valid> | <n> <counter> <emitted> <flags> <position> <loss_events>
so the C++ AxisController must reproduce every output bit for bit (positions as %.17g).
Run: python3 gen_vectors.py > vectors.txt
"""
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '../../../../../swerve_sim_env/scripts/roboterrain')))
from stepper_axis import AS5600Model, AxisConfig, AxisController, StepperPlant  # noqa: E402

CURVE_S = [0, 200, 400, 600, 1000, 1500, 2000, 3000, 4000]
CURVE_N = [0.34, 0.33, 0.31, 0.29, 0.24, 0.18, 0.14, 0.09, 0.06]


def run(name, closed, lift, seed, n_steps=1500, dropout=0.0, init=0.0):
    rng = random.Random(seed)
    if lift:
        cpu, upr = 200 * 16 / 0.002, 0.002
        kw = dict(min_pos=0.0, max_pos=0.080, max_vel=0.012, max_acc=0.1, deadband=0.00002,
                  loss_threshold=0.00006, home_tol=0.00001)
        k_load = 0.002 / (2 * math.pi * 0.3)
    else:
        cpu, upr = 200 * 16 * 5 / (2 * math.pi), 2 * math.pi        # 5:1 since 1 Jan 2027
        kw = {}
        k_load = 1 / (5 * 0.9)
    off = rng.uniform(0, 4096)
    zero = int(round(off)) % 4096
    enc = AS5600Model(rng, upr, 1, off, 0.3, 0.1, 0.05, 500.0, dropout)
    cfg = AxisConfig(counts_per_unit=cpu, units_per_enc_rev=upr, enc_zero=zero, multiturn=lift, closed_loop=closed, **kw)
    ctl = AxisController(cfg, saved_pos=init + (0.0003 if lift else 0.0))
    if not closed:
        ctl.set_counter_units(init)
    plant = StepperPlant(cpu, 16, CURVE_S, CURVE_N, 0.40, 0.8, 0.5, k_load, 5.4e-6, initial=init)
    print(f'case {name} {int(closed)} {int(lift)} {zero} {ctl.saved_pos!r} {repr(init) if not closed else "nan"}')
    dt = 0.002
    pos = init
    for k in range(n_steps):
        t = k * dt
        if lift:
            tgt = 0.04 + 0.03 * math.sin(2 * math.pi * t / 2.0)
            load = 40.0 + (300.0 if (t % 1.0) < 0.05 else 0.0)
        else:
            tgt = 1.3 * math.sin(2 * math.pi * t / 1.2)
            load = 0.5 * math.tanh(ctl.vel / 0.2) + (1.3 if (t % 0.7) < 0.08 else 0.0)
        raw, valid = enc.read(dt, pos) if closed else (0, False)
        n = ctl.update(dt, tgt, raw, valid)
        pos = plant.step(dt, ctl.emitted, load)
        print(f'{dt!r} {tgt!r} {raw} {int(valid)} | {n} {ctl.counter} {ctl.emitted} {ctl.flags} '
              f'{ctl.position()!r} {ctl.loss_events}')
    print('end')


if __name__ == '__main__':
    run('steer_closed', True, False, 1, init=0.35)
    run('steer_closed_dropout', True, False, 2, dropout=0.02, init=-0.6)
    run('steer_open', False, False, 3, init=0.1)
    run('lift_closed_multiturn', True, True, 4, init=0.0213)
