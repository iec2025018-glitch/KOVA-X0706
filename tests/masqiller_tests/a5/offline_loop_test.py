"""Offline closed-loop check of motor_model.Motor against a stiff velocity-servo plant (no Gazebo).

Plant per wheel: the sim's velocity servo makes the wheel follow the command (force bound 1.5 N m), the vehicle
share J_true and a load torque tau_L(w, t) act on it; the measured effort reaches the model DELAY steps late, divided by effort_scale (as the sim reports it).
Checks: speed step response, no oscillation (sign changes of d(cmd)/dt in steady state), stall behaviour.
Run: python3 offline_loop_test.py   (exit 1 on failure)
"""
import importlib.util, math, os, random, sys, yaml
HOME = os.path.expanduser('~')
SRC = f'{HOME}/ros2_ws/src/swerve_sim_env'
spec = importlib.util.spec_from_file_location('mm', f'{SRC}/scripts/roboterrain/motor_model.py')
mm = importlib.util.module_from_spec(spec); spec.loader.exec_module(mm)
cfg = yaml.safe_load(open(f'{SRC}/config/masqiller_models/motor_model.yaml'))


def run(name, J_scale=1.0, load=lambda w, t: 0.03 * math.tanh(w), delay=3, noise=0.01, req_fn=None, T=8.0,
        variant=None, V=11.8, block=None):
    c = dict(cfg['motor_model']); var = cfg['variants'][variant or c['variant']]
    if c.get('driver'):          # 24 Dec 2026: the driver preset, as the node applies it (was the bare 2.0 A L298N limit)
        c.update(cfg.get('drivers', {}).get(c['driver'], {}))
    dt = 0.01; m = mm.Motor(var, c, dt)
    Jt = m.Jveh * J_scale
    w = 0.0; cmd_q = [0.0] * 2; eff_q = [0.0] * delay
    log = []
    for k in range(int(T / dt)):
        t = k * dt
        req = req_fn(t) if req_fn else min(15.0, 15.0 * t)   # driver ramp 15 rad/s^2
        m.filt(dt, eff_q[0]); cmd = m.step(dt, req, w, V)
        cmd_q.append(cmd); target = cmd_q.pop(0)
        tl = load(w, t)
        if block and block[0] <= t < block[1]:
            need = 99.0                                     # wheel against an obstacle: cannot turn forward
        else:
            need = Jt * (target - w) / dt + tl
        tau = max(-1.5, min(1.5, need))
        if block and block[0] <= t < block[1]:
            w = min(w + (tau - 1.5) / Jt * dt, 0.0) if w > 0 else 0.0; tau = 1.5 if target > 0 else tau
        else:
            w += (tau - tl) / Jt * dt
        eff_q.append(tau / c.get("effort_scale", 1.0) + random.gauss(0, noise)); eff_q.pop(0)   # sim reports ~half
        log.append((t, req, cmd, w, tau, m.i, m.tau_L))
    ws = [r[3] for r in log]; cs = [r[2] for r in log]
    fin = sum(ws[-200:]) / 200
    t90 = next((r[0] for r in log if r[3] >= 0.9 * fin), None) if fin > 0.5 else None
    # oscillation: sign changes of the command slope in the last 3 s, ignoring tiny wiggles
    d = [cs[i + 1] - cs[i] for i in range(len(cs) - 300, len(cs) - 1)]
    flips = sum(1 for i in range(1, len(d)) if d[i] * d[i - 1] < 0 and abs(d[i]) > 2e-3)
    p2p = max(ws[-300:]) - min(ws[-300:])
    res = dict(name=name, final=round(fin, 3), t90=t90, p2p_last3s=round(p2p, 4), flips=flips,
               i_final=round(log[-1][5], 3), i_max=round(max(r[5] for r in log), 3), tauL_final=round(log[-1][6], 4))
    print(res)
    return res


random.seed(1)
ok = True
# noise-free: any residual swing would be a limit cycle of the loop itself
for d in (2, 4, 6, 8):
    for js in (0.5, 1.0, 1.4, 2.0):
        r = run(f'nonoise_delay{d}_J{js}', J_scale=js, delay=d, noise=0.0, load=lambda w, t: 0.04 * math.tanh(w))
        ok &= r['p2p_last3s'] < 0.05 or r['flips'] == 0     # still creeping to the end value is fine
r = run('nonoise_heavy_0.12_delay6', delay=6, noise=0.0, load=lambda w, t: 0.12 * math.tanh(w)); ok &= r['flips'] == 0
# with effort noise (raw sim std per wheel 0.004-0.013 N m in steady state; the 4-wheel mean is ~0.0025)
r = run('flat', load=lambda w, t: 0.03 * math.tanh(w)); ok &= r['final'] > 14.5 and r['p2p_last3s'] < 0.3
r = run('flat_bigdelay', delay=6, noise=0.03); ok &= r['p2p_last3s'] < 1.0
r = run('payload6', J_scale=21 / 15, load=lambda w, t: 0.045 * math.tanh(w)); ok &= r['p2p_last3s'] < 0.5
r = run('payload6_delay6_noise', J_scale=21 / 15, delay=6, noise=0.03, load=lambda w, t: 0.045 * math.tanh(w)); ok &= r['p2p_last3s'] < 1.0
# 24 Dec 2026 (default = 555 gm37_555pm_12v_250rpm_enc): the stall-behaviour checks below test the model's stall /
# no-backdrive logic, which needs a load above the motor's stall torque but inside the plant's 1.5 N m bound. The 555
# stalls at ~1.8 N m (> 1.5), so these two stay on the JGB37-520 330 rpm (stall ~0.11 N m); the 555 gets a below-stall
# heavy-load check instead (1.0 N m: steady state ~11.4 rad/s, must settle below the 15 rad/s request without swinging).
r = run('heavy_load_0.12_520', load=lambda w, t: 0.12 * math.tanh(w), variant='jgb37_520_12v_330rpm'); ok &= r['final'] < 15 and r['p2p_last3s'] < 0.5
r = run('over_stall_slope_520', load=lambda w, t: 0.25, variant='jgb37_520_12v_330rpm'); ok &= abs(r['final']) < 0.5     # no backdrive: held
# (4.75 A heats the winding ~2 K/s with the 520-can thermal placeholder: R rises and the speed creeps down monotonically,
#  so a creep without direction flips passes, as in the noise-free checks above)
r = run('heavy_load_1.0_default', load=lambda w, t: 1.0 * math.tanh(w)); ok &= r['final'] < 15 and (r['p2p_last3s'] < 0.5 or r['flips'] == 0)
r = run('blocked_2to5s', block=(2.0, 5.0), T=13.0); ok &= r['p2p_last3s'] < 0.5 and r['final'] > 14.5
r = run('reverse', req_fn=lambda t: 15.0 if t < 3 else -15.0); ok &= abs(r['final'] + 15) < 1.0
r = run('eta06_flat', variant='jgb37_520_12v_200rpm_eta06'); ok &= r['final'] > 14.5
print('OFFLINE', 'PASS' if ok else 'FAIL'); sys.exit(0 if ok else 1)
