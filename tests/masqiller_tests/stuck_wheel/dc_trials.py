#!/usr/bin/env python3
"""Ditch-crossing trials (24 Dec 2026). Run inside sw_harness.sh with SW_WORLD=ditch_cross (worlds/ditch_cross.sdf).
Same rig as sw_trials.py (lift_arbiter base 40 mm, /cmd_vel through swerve_driver, ground truth from gz pose/info).
TRIALS=lane:strategy,...  lanes D80 D150 D200 D250 (ditch x 0.60 .. 0.60 + w, 50 mm deep, transverse).
  straight  what the current stack does when it attempts a ditch: all lifts 80 mm ("raise" rule), drive straight
            across at 0.10 m/s (the policy flags >= 200 mm ditch_wide; the Impassable leaf then makes exactly this
            one cautious attempt at v_attempt 0.10 m/s).
  walk      scripted wheel-walking: body yawed 39 deg to the ditch, both arms at +108 mm (the yaw and width that space
            the four wheels' crossing points evenly, 218 mm apart along the crossing), crab along +x at 0.05 m/s and
            take the wheels across ONE AT A TIME, front-most first: stop when that wheel is 50 mm before the near edge,
            lift it (it 0 / adjacent 80 / diagonal 0 mm: the stuck-escape posture), carry it until it is 50 mm past the
            far edge, set it down (all 40 mm), next wheel. The ditch edges are given (stand-in for the elevation-map
            ditch feature of reconfig_core, which already measures near and far edge).
Success: all four wheel centres past the far edge + 45 mm and on the deck (|z - R| < 12 mm), |roll|,|pitch| < 6 deg,
for 1 s. Failure: no progress for 8 s while driving, tilt > 30 deg, or 100 s.
"""
import csv, json, math, os, signal, subprocess, sys, time
import rclpy
from std_msgs.msg import Float64

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import sw_trials as sw  # noqa: E402
se = sw.se
HERE = sw.HERE
OUT = os.environ.get('OUT', os.path.join(HERE, 'results', 'ditch.csv'))
MOTOR = os.environ.get('MOTOR', 'm555')
X0, DEPTH = 0.60, 0.05
LANES = {'D80': (0.0, 0.080), 'D150': (3.0, 0.150), 'D200': (6.0, 0.200), 'D250': (9.0, 0.250)}
YAW_WALK, W_WALK = math.radians(39.0), 0.108
C = se.CORNERS


def trial(rig, pub_w, lane, strat, rep=0):
    ly, g = LANES[lane]; x1 = X0 + g
    import random
    seed = (sum(map(ord, f'{lane}:{strat}')) * 1000 + rep) if rep else 0
    rnd = random.Random(seed)
    dx, dy, dyaw = (rnd.uniform(-0.01, 0.01), rnd.uniform(-0.01, 0.01), math.radians(rnd.uniform(-1, 1))) if rep else (0, 0, 0)
    walk = strat == 'walk'
    yaw0 = YAW_WALK if walk else 0.0
    width = W_WALK if walk else 0.0
    nom = 0.04 if walk else 0.08
    V = 0.05 if walk else 0.10
    w0 = time.time()

    def hold(sec, lifts, tw=(0.0, 0.0, 0.0)):
        rig.spin_for(sec, lambda _: (rig.cmd(*tw), rig.override(lifts), pub_w.publish(Float64(data=width))))
    hold(1.0, None)
    hold(7.0, [nom] * 4)
    for _ in range(2):
        rig.set_pose(-0.05 + dx, ly + dy, 0.20, yaw0 + dyaw); hold(1.5, [nom] * 4)
    hold(2.0, [nom] * 4)
    rig.e_bat = 0.0
    p = rig.pose; wh0 = rig.wheels()
    order = sorted(range(4), key=lambda k: -wh0[k][0]) if walk else []
    k_i = 0; st = 'APPROACH'; t_st = rig.now(); t0 = rig.now(); tl = t0
    prog = []; t_ok = None; peak = dict(roll=0.0, pitch=0.0)
    row = dict(seed=seed, rep=rep, **sw.STAMP, motor=MOTOR, variant=os.environ.get('MOTOR_VARIANT_USED'), lane=lane, width_m=g, strategy=strat, success=0,
               t_cross=None, reason=None, peak_roll=None, peak_pitch=None, energy_j=None, wheels_lifted=0, log='')
    events = []
    while True:
        rclpy.spin_once(rig, timeout_sec=0.005)
        t = rig.now()
        if t - tl < 0.05:
            continue
        tl = t; rel = t - t0
        p = rig.pose; wh = rig.wheels()
        if p is None or wh is None:
            continue
        roll, pitch, yaw = p['rpy']
        peak['roll'] = max(peak['roll'], abs(math.degrees(roll))); peak['pitch'] = max(peak['pitch'], abs(math.degrees(pitch)))
        a = -yaw                                         # world +x in the body frame
        wz = -1.0 * se.wrap(yaw - yaw0)
        drive = (V * math.cos(a), V * math.sin(a), wz)
        stop = (0.0, 0.0, wz * 0.5)
        lifts = [nom] * 4; tw = drive
        if walk and k_i < len(order):
            k = order[k_i]; xk = wh[k][0]
            if st == 'APPROACH':
                if xk >= X0 - 0.05:
                    st, t_st = 'POSTURE', t; events.append(f'{rel:.1f}:lift_{C[k]}')
                    tw = stop
            elif st == 'POSTURE':
                tw = stop
                lifts = [0.0] * 4; lifts[k] = 0.0
                for j in se.adj_of(k):
                    lifts[j] = 0.08
                lifts[se.diag_of(k)] = 0.0
                at = all(abs(rig.js.get(f'{C[j]}_lift_joint', 0) - lifts[j]) < 0.005 for j in range(4))
                z = [-sx * se.HX * math.sin(pitch) + sy * se.HY0 * math.sin(roll) for sx, sy in se.SIGNS]
                lean_ok = z[k] - z[se.diag_of(k)] > -0.012
                if (at and lean_ok) or t - t_st > 9.0:
                    st, t_st = 'CARRY', t; row['wheels_lifted'] += 1
                    events.append(f'{rel:.1f}:carry(lean_ok={lean_ok},h={se.h_rel(rig.js, k):.3f})')
            elif st == 'CARRY':
                lifts = [0.0] * 4
                for j in se.adj_of(k):
                    lifts[j] = 0.08
                if xk >= x1 + 0.05:
                    st, t_st = 'LOWER', t; tw = stop; events.append(f'{rel:.1f}:lower_{C[k]}')
            elif st == 'LOWER':
                tw = stop
                if all(abs(rig.js.get(f'{C[j]}_lift_joint', 0) - nom) < 0.005 for j in range(4)) or t - t_st > 9.0:
                    k_i += 1; st, t_st = 'APPROACH', t
        rig.cmd(*tw); rig.override(lifts); pub_w.publish(Float64(data=width))
        moving = math.hypot(tw[0], tw[1]) > 0.01
        prog.append((t, p['x'], moving))
        prog = [q for q in prog if t - q[0] < 8.5]
        if all(q[2] for q in prog) and t - prog[0][0] > 8.0 and abs(p['x'] - prog[0][1]) < 0.02:
            row['reason'] = f'no progress at x={p["x"]:.2f} ({st})'; break
        if peak['roll'] > 30 or peak['pitch'] > 30:
            row['reason'] = 'tilt > 30 deg'; break
        ok = (all(w[0] > x1 + 0.045 and abs(w[2] - sw.R) < 0.012 for w in wh)
              and abs(math.degrees(roll)) < 6 and abs(math.degrees(pitch)) < 6)
        t_ok = (t_ok or t) if ok else None
        if t_ok and t - t_ok > 1.0:
            row.update(success=1, t_cross=round(t_ok - t0, 1), reason='crossed'); break
        if rel > 100:
            row['reason'] = f'timeout at x={p["x"]:.2f}'; break
    hold(0.5, None)
    row.update(peak_roll=round(peak['roll'], 1), peak_pitch=round(peak['pitch'], 1), energy_j=round(rig.e_bat, 1),
               log='|'.join(events), wall_s=round(time.time() - w0, 1))
    print('ROW ' + json.dumps(row), flush=True)
    new = not os.path.exists(OUT)
    with open(OUT, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    rclpy.init()
    rig = sw.Rig()
    pub_w = rig.create_publisher(Float64, '/track_width_offset', 10)
    w0 = time.time()
    while (rig.now() < 1 or rig.pose is None or not rig.js) and time.time() - w0 < 180:
        rclpy.spin_once(rig, timeout_sec=0.1)
    arb = subprocess.Popen(['ros2', 'run', 'masqiller_reconfig', 'lift_arbiter.py', '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', 'base_height:=0.04'], stdout=open(os.path.join(HERE, 'logs', f'arbiter_dc_{MOTOR}.log'), 'w'),
                           stderr=subprocess.STDOUT, start_new_session=True)
    try:
        rig.spin_for(8.0, lambda _: rig.cmd())
        for tr in [s for s in os.environ.get('TRIALS', '').split(',') if s]:
            f = tr.split(':')
            trial(rig, pub_w, f[0], f[1], int(f[2]) if len(f) > 2 else 0)
        return 0
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            for pid in [arb.pid] + [int(d) for d in os.listdir('/proc') if d.isdigit() and sw._ppid(int(d)) == arb.pid]:
                if sw.ours(pid):
                    try:
                        os.kill(pid, sig)
                    except OSError:
                        pass
            time.sleep(2)


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush(); os._exit(rc or 0)
