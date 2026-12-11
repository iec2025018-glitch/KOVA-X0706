#!/usr/bin/env python3
"""Mixed-course evaluation of the reconfiguration stack (D2 / E3 / D5). Runs inside harness2.sh with
world reconfig_mixed (worlds/gen_mixed_course.py); spawn with motor_model:=true stability_guard:=true odom_tf:=false.

Per run: park, set the start configuration (policy in fixed mode), teleport to the start, then start the elevation
mapper (D435i depth, ground-truth planar odometry), the slip/stuck detector and the reconfig stack (policy mode,
corner_leveler + lift_arbiter, mission_bt with waypoints to the finish) and record at 10 Hz until the BT reports
the goal, the mission fails, the robot tips / falls, or the budget runs out.
Modes: anticipatory | reactive | fixed_home (w 0, h 0) | fixed_narrow_high (w -0.10, h 0.08). In fixed modes the
BT still runs (navigation, margin-critical stop-and-lower, recovery): "fixed configuration + safety layer".
Env: RUNS "mode:rep,mode:rep,..." (default one of each), BUDGET (sim s, 300), OUT (csv), FRESH_BATTERY (1)

11 Dec (mix2 INVALID): the drive died 8.7 s into the first run and stayed dead for the whole campaign. Cause: the
motor model's battery BMS cut (latched for the node's life; V = 0 to every motor) after a phantom wheel load
(motor_model.py current not bounded by the supply voltage, fixed there). Now (1) every run starts on a fresh motor
model (FRESH_BATTERY=1: same SoC for every mode, no latch carried over), (2) battery voltage / SoC / BMS cut are in
the trace, (3) a BMS cut ends the run with outcome 'bms_cut' (invalid, never a success), (4) the process ends with
os._exit after the CSV is flushed (the gz.transport pybind callback aborted the interpreter at exit: rc 134).

11 Dec (mix3 reactive / fixed_home INVALID: zero drive commands for 300 s, a stale BT 'failed' branch and stale
battery state in the trace, lifts left at 0.08 m from the previous run). Every process started for those runs
(restarted motor model, start-configuration stack, mapper, detector, reconfig stack) got no /clock and no
/robot_description, so nothing ran, while the harness carried on. Now each run is checked and aborted as INVALID
(outcome 'invalid', valid 0, invalid_reason; never a success) when: the restarted motor model is not healthy after 3
attempts (rig.restart_motor_model_healthy), the start configuration is not reached, the reconfig stack publishes no
fresh /reconfig/status of the expected mode within 120 s wall, or the run ends with no drive command at all.
Stale latched state (reconf / bt / wheel_states) is cleared before every run.
"""
import csv
import json
import math
import os
import random
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rig import Rig, spin_bg, start, stop, qrot, restart_motor_model_healthy  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
OUT = os.environ.get('OUT', os.path.join(HERE, 'results', 'mixed.csv'))
BUDGET = float(os.environ.get('BUDGET', '300'))
DECK = 0.25
FINISH = 11.5
START_CFG = {'anticipatory': (0.0, 0.0), 'reactive': (0.0, 0.0), 'fixed_home': (0.0, 0.0),
             'fixed_narrow_high': (-0.10, 0.08)}
WINDOWS = {'gap': (1.5, 2.5), 'rock': (3.65, 3.95), 'slope_in': (5.4, 6.36), 'slope': (6.36, 7.86),
           'slope_out': (7.86, 8.82), 'ditch': (10.0, 10.12)}
ROCK = dict(x0=3.65, x1=3.95, y0=-0.08, y1=0.08, top=DECK + 0.06)
GAP = dict(x0=1.5, x1=2.5, half=0.28)
SH = os.path.expanduser('~/ros2_ws/install')


def nav_cfg():
    return os.path.join(SH, 'masqiller_navigation', 'share', 'masqiller_navigation', 'config', 'sensors.yaml')


def det_cfg():
    return os.path.join(SH, 'masqiller_recovery', 'share', 'masqiller_recovery', 'config', 'terrain_proprioception.yaml')


class Watch:
    """extra topics for the evaluation (the rig records margin / guard / reconfig / bt / wheel states)."""
    def __init__(self, rig):
        self.cmd = (0.0, 0.0, 0.0)
        self.arb = None
        rig.create_subscription(Twist, '/cmd_vel_safe', lambda m: setattr(self, 'cmd', (m.linear.x, m.linear.y, m.angular.z)), 10)
        rig.create_subscription(String, '/lift_arbiter/state', lambda m: setattr(self, 'arb', m.data), 10)
        self.pub_ovr = rig.create_publisher(Float64MultiArray, '/reconfig/corner_override', 10)


def stack(mode, tag, bt=True):
    """reconfig stack for a run (policy + leveler + arbiter [+ BT])."""
    w, h = START_CFG.get(mode, (0.0, 0.0))
    pm = {'anticipatory': 'anticipatory', 'reactive': 'reactive'}.get(mode, 'fixed')
    cmd = ['ros2', 'launch', 'masqiller_reconfig', 'reconfig.launch.py', f'mode:={pm}', f'fixed_width:={w}',
           f'fixed_height:={h}', 'sim:=true', f'bt:={"true" if bt else "false"}',
           f'waypoints:=0.0,0.0;{FINISH + 0.1},0.0']
    return start(cmd, f'stack_{tag}')


def body_point_world(g, p):
    v = qrot(g['q'], p)
    return (g['x'] + v[0], g['y'] + v[1], g['z'] + v[2])


def world_to_body(g, p):
    w, x, y, z = g['q']
    qi = (w, -x, -y, -z)
    return qrot(qi, (p[0] - g['x'], p[1] - g['y'], p[2] - g['z']))


def run(rig, watch, mode, rep, writer, tracedir):
    tag = f'{mode}_{rep}'
    rnd = random.Random(hash(tag) & 0xffff)
    dx, dy, dyaw = rnd.uniform(-0.01, 0.01), rnd.uniform(-0.01, 0.01), math.radians(rnd.uniform(-1, 1))
    w0, h0 = START_CFG[mode]
    w_wall = time.time()
    rig.cmd()
    invalid = None                                     # reason string: the run is INVALID (harness / stack start)
    rig.reconf = rig.bt = rig.wheel_states = None      # no latched state of the previous run in this one
    if os.environ.get('FRESH_BATTERY', '1') == '1':
        mp, info = restart_motor_model_healthy(rig, f'{tag}_{os.environ.get("TAG", "x")}')
        if mp is None:
            invalid = f'motor_model not healthy: {info}'
        print('motor model restarted healthy' if mp is not None else 'MOTOR MODEL RESTART FAILED (run INVALID)',
              info, rig.battery(), flush=True)
    if invalid is None:
        rig._procs = []
        try:
            invalid = drive_run(rig, watch, mode, tag, w0, h0, dx, dy, dyaw, tracedir)
        except Exception as e:  # noqa: BLE001  harness error: the run is INVALID, its processes are stopped
            invalid = f'harness exception: {e!r}'
            rig.recording = False
            for q in reversed(rig._procs):
                stop(q)
    return finish_run(rig, mode, rep, tag, writer, tracedir, w_wall, invalid)


def drive_run(rig, watch, mode, tag, w0, h0, dx, dy, dyaw, tracedir):
    """steps 1-3 + the recorded run; returns None (valid) or the reason the run is INVALID. Leaves rig._S / trace."""
    # 1) park behind the start and set the start configuration (fixed policy, no BT)
    rig.cmd()
    rig.set_pose(-0.9, 0.0, DECK + 0.14 + max(rig.lifts()), 0.0)
    rig.sleep(1.5, lambda _: rig.cmd())
    p = stack('fixed_' + ('narrow_high' if w0 < 0 else 'home'), f'{tag}_cfg', bt=False)
    rig._procs = [p]
    def cfg_ok(_):
        rig.cmd()
        wl, wr = rig.width()
        return not (abs(wl - w0) < 0.004 and abs(wr - w0) < 0.004 and all(abs(l - h0) < 0.004 for l in rig.lifts()))
    reached = rig.sleep(40.0, cfg_ok) is False                 # cfg_ok returns False once the configuration is reached
    stop(p)
    if not reached:
        wl, wr = rig.width()
        return (f'start configuration not reached (w {w0}, h {h0}): width {wl:.3f}/{wr:.3f}, '
                f'lifts {[round(v, 3) for v in rig.lifts()]}')
    # 2) start pose (perturbed like hand placement), settle
    rig.set_pose(0.0 + dx, dy, DECK + 0.14 + h0, dyaw)
    rig.sleep(3.0, lambda _: rig.cmd())
    # 3) perception + detector + stack
    procs = [start(['ros2', 'run', 'masqiller_navigation', 'elevation_mapper.py', '--ros-args', '--params-file', nav_cfg(),
                    '-p', 'use_sim_time:=true', '-p', 'odom_topic:=/odom_gt'], f'mapper_{tag}'),
             start(['ros2', 'run', 'masqiller_recovery', 'terrain_proprioception.py', '--ros-args', '--params-file',
                    det_cfg(), '-p', 'use_sim_time:=true', '-r', '/odometry/filtered:=/odom'], f'detector_{tag}')]
    rig._procs = procs
    rig.sleep(4.0, lambda _: rig.cmd())                 # mapper sees the first frames before the robot moves
    rig.reconf = rig.bt = None
    procs.append(stack(mode, tag, bt=True))
    pm = {'anticipatory': 'anticipatory', 'reactive': 'reactive'}.get(mode, 'fixed')
    t_w = time.time()
    while time.time() - t_w < 120 and not (isinstance(rig.reconf, dict) and rig.reconf.get('mode') == pm):
        rig.cmd(); time.sleep(0.25)
    if not (isinstance(rig.reconf, dict) and rig.reconf.get('mode') == pm):
        for q in reversed(procs):
            stop(q)
        return f'reconfig stack ({pm}) published no /reconfig/status in 120 s wall'
    rig.events = []
    rig.recording = True
    t0 = rig.now()
    tr = open(os.path.join(tracedir, f'{tag}.csv'), 'w', newline='')
    tw = csv.writer(tr)
    tw.writerow(['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'wl', 'wr', 'l_fl', 'l_fr', 'l_rl', 'l_rr', 'margin', 'guard',
                 'tgt_w', 'tgt_h', 'v_lim', 'flags', 'caps', 'branch', 'states', 'slip_max', 'vx_cmd', 'vy_cmd',
                 'belly_rock', 'gap_clear', 'v_batt', 'soc', 'bms_cut'])
    S = dict(done=None, branch=None, min_belly=9.0, min_gap=9.0, last_x=0.0, t_finish=None, vmin=None,
             soc0=rig.battery()[1], bms=0, max_cmd=0.0)
    rig._S = S

    def cb(_):
        t = rig.now() - t0
        g = rig.gt()
        if g is None:
            return True
        r, pch, yaw = g['rpy']
        wl, wr = rig.width()
        L = rig.lifts()
        rs = rig.reconf or {}
        bts = rig.bt or {}
        if 'branch' in bts:
            S['branch'] = bts['branch']
        ws = rig.wheel_states or {}
        slips = [abs(w.get('slip') or 0.0) for w in ws.get('wheels', [])]
        # belly clearance over the rock: rock top corners in the body frame (belly plane z = +0.066, |x|<0.2, |y|<0.15)
        belly = None
        for cx in (ROCK['x0'], ROCK['x1'], 0.5 * (ROCK['x0'] + ROCK['x1'])):
            for cy in (ROCK['y0'], ROCK['y1'], 0.0):
                b = world_to_body(g, (cx, cy, ROCK['top']))
                if abs(b[0]) < 0.20 and abs(b[1]) < 0.15:
                    c = 0.066 - b[2]
                    belly = c if belly is None else min(belly, c)
        if belly is not None:
            S['min_belly'] = min(S['min_belly'], belly)
        # wall clearance in the gap: outer corners of the lift carriages (half width 0.353 + w, x +-0.20)
        gapc = None
        for sx in (-0.2, 0.2):
            for side, wv in ((1, wl), (-1, wr)):
                pw = body_point_world(g, (sx, side * (0.353 + wv), 0.10))
                if GAP['x0'] - 0.05 <= pw[0] <= GAP['x1'] + 0.05:
                    c = GAP['half'] - abs(pw[1])
                    gapc = c if gapc is None else min(gapc, c)
        if gapc is not None:
            S['min_gap'] = min(S['min_gap'], gapc)
        tw.writerow([round(t, 2), round(g['x'], 4), round(g['y'], 4), round(g['z'], 4), round(math.degrees(r), 2),
                     round(math.degrees(pch), 2), round(math.degrees(yaw), 2), round(wl, 4), round(wr, 4)]
                    + [round(v, 4) for v in L]
                    + [None if rig.margin is None else round(rig.margin, 2), rig.guard_state, rs.get('width'),
                       rs.get('height'), rs.get('speed_limit'), '|'.join(rs.get('flags') or []),
                       '|'.join(rs.get('caps') or []), S['branch'], '|'.join(ws.get('states') or []),
                       round(max(slips), 3) if slips else None, round(watch.cmd[0], 3), round(watch.cmd[1], 3),
                       None if belly is None else round(belly, 4), None if gapc is None else round(gapc, 4)]
                    + list(rig.battery()))
        S['max_cmd'] = max(S['max_cmd'], abs(watch.cmd[0]), abs(watch.cmd[1]), abs(watch.cmd[2]))
        vb, _, cut = rig.battery()
        if vb is not None:
            S['vmin'] = vb if S['vmin'] is None else min(S['vmin'], vb)
        if cut:
            S['bms'] = 1; S['done'] = 'bms_cut'; return False      # drive has no power: the run is invalid
        if abs(math.degrees(r)) > 50 or abs(math.degrees(pch)) > 50:
            S['done'] = 'tip'; return False
        if g['z'] < 0.12:
            S['done'] = 'fell'; return False
        if g['x'] >= FINISH - 0.15 and S['t_finish'] is None:
            S['t_finish'] = t
        for e in [e for (_, k, e) in rig.events if k == 'bt' and isinstance(e, dict) and 'event' in e]:
            if e['event'].get('e') == 'goal_reached':
                S['done'] = 'goal'
            elif e['event'].get('e') == 'mission_failed':
                S['done'] = 'failed'
        if S['done']:
            return False
        if t > BUDGET:
            S['done'] = 'timeout'; return False
        return True
    rig.sleep(BUDGET + 5, cb, period=0.1)
    rig.recording = False
    tr.close()
    for q in reversed(procs):
        stop(q)
    rig.cmd()
    if S['max_cmd'] < 1e-3:
        return 'no drive command (/cmd_vel_safe all zero) for the whole run'
    return None


def finish_run(rig, mode, rep, tag, writer, tracedir, w_wall, invalid):
    S = getattr(rig, '_S', None) or {}
    rig._S = None
    if invalid is not None:
        print('RUN INVALID', mode, rep, invalid, flush=True)
    recorded = bool(S)
    if not S:                                         # aborted before the recording: empty trace
        S = dict(done='invalid', min_belly=9.0, min_gap=9.0, t_finish=None, vmin=None, soc0=None, bms=0)
        open(os.path.join(tracedir, f'{tag}.csv'), 'w').write('t,x,y,z,roll,pitch,yaw,margin,guard,slip_max,states\n')
    elif invalid is not None:
        S['done'] = 'invalid'
    ev = list(rig.events) if recorded else []
    # metrics
    rows = list(csv.DictReader(open(os.path.join(tracedir, f'{tag}.csv'))))
    f = lambda v: float(v) if v not in (None, '', 'None') else None  # noqa: E731
    def peak(key, sel=lambda r: True):
        vals = [abs(f(r[key])) for r in rows if sel(r) and f(r[key]) is not None]
        return round(max(vals), 2) if vals else None
    def rate_peak(key, sel):
        pts = [(f(r['t']), f(r[key])) for r in rows if sel(r)]
        rr = [abs((b[1] - a[1]) / (b[0] - a[0])) for a, b in zip(pts, pts[1:]) if b[0] - a[0] > 0.02]
        return round(max(rr), 1) if rr else None
    margins = [f(r['margin']) for r in rows if f(r['margin']) is not None]
    states_seq = [r['states'].split('|') if r['states'] else [] for r in rows]
    onsets = {'SLIPPING': 0, 'STUCK': 0, 'BLOCKED': 0, 'HANGING': 0}
    prev = ['OK'] * 4
    for st in states_seq:
        for i, s in enumerate(st[:4]):
            if s != prev[i] and s in onsets:
                onsets[s] += 1
        if len(st) >= 4:
            prev = st[:4]
    bt_events = [e['event'] for (_, k, e) in ev if k == 'bt' and isinstance(e, dict) and 'event' in e]
    n = lambda kind: sum(1 for e in bt_events if e.get('e') == kind)  # noqa: E731
    wait_total = sum((e.get('d') or {}).get('waited', 0) for e in bt_events if e.get('e') == 'config_done')
    row = dict(mode=mode, rep=rep, outcome=S['done'],
               success=int(S['done'] == 'goal' or (S['t_finish'] is not None and S['done'] not in ('tip', 'fell', 'bms_cut', 'invalid'))),
               t_finish=None if S['t_finish'] is None else round(S['t_finish'], 1),
               x_end=round(f(rows[-1]['x']), 2) if rows else None,
               min_margin=round(min(margins), 1) if margins else None,
               peak_roll=peak('roll'), peak_pitch=peak('pitch'),
               min_belly_mm=None if S['min_belly'] > 8 else round(1000 * S['min_belly'], 1),
               min_gap_clear_mm=None if S['min_gap'] > 8 else round(1000 * S['min_gap'], 1),
               slip_onsets=onsets['SLIPPING'], stuck_onsets=onsets['STUCK'], blocked_onsets=onsets['BLOCKED'],
               hanging_onsets=onsets['HANGING'], peak_slip=peak('slip_max'),
               bt_stuck=n('stuck'), extract_ok=n('extract_ok'), waits=n('wait_config'), wait_s=round(wait_total, 1),
               margin_crit=n('margin_critical'), impassable=n('impassable'),
               guard_slow_s=round(0.1 * sum(1 for r in rows if r['guard'] in ('slow', 'no_swing', 'no_spin')), 1),
               guard_stop_s=round(0.1 * sum(1 for r in rows if r['guard'] in ('stop', 'back_out')), 1),
               wall_s=round(time.time() - w_wall, 1),
               bms_cut=S['bms'], v_batt_min=None if S['vmin'] is None else round(S['vmin'], 3),
               soc_start=None if S['soc0'] is None else round(S['soc0'], 4),
               valid=int(invalid is None and S['done'] != 'bms_cut'), invalid_reason=invalid or '')
    for k, (a, b) in WINDOWS.items():
        sel = lambda r, a=a, b=b: f(r['x']) is not None and a - 0.35 <= f(r['x']) <= b + 0.35
        row[f'{k}_roll'] = peak('roll', sel)
        row[f'{k}_pitch'] = peak('pitch', sel)
        row[f'{k}_rollrate'] = rate_peak('roll', sel)
        row[f'{k}_pitchrate'] = rate_peak('pitch', sel)
        row[f'{k}_slip'] = peak('slip_max', sel)
    writer(row)
    json.dump(bt_events, open(os.path.join(tracedir, f'{tag}_events.json'), 'w'), indent=0)
    print('ROW', json.dumps(row), flush=True)
    return row


def main():
    runs = [tuple(r.split(':')) for r in os.environ.get(
        'RUNS', 'anticipatory:1,reactive:1,fixed_home:1,fixed_narrow_high:1').split(',') if r]
    tracedir = os.path.join(HERE, 'traces')
    os.makedirs(tracedir, exist_ok=True)
    rclpy.init()
    rig = Rig('reconf_eval', gt_odom=True)
    watch = Watch(rig)
    spin_bg(rig)
    t_end = time.time() + 180
    while (rig.gt() is None or not rig.js) and time.time() < t_end:
        time.sleep(0.5)
    print('rig up', rig.gt() is not None, len(rig.js), flush=True)
    hdr = [None]
    fh = open(OUT, 'a', newline='')

    def writer(row):
        w = csv.DictWriter(fh, fieldnames=list(row.keys()))
        if os.path.getsize(OUT) == 0:
            w.writeheader()
        w.writerow(row); fh.flush()
    failed = 0
    for mode, rep in runs:
        try:
            run(rig, watch, mode, rep, writer, tracedir)
        except Exception as e:  # noqa: BLE001
            failed += 1
            print('RUN FAILED', mode, rep, repr(e), flush=True)
    rig.cmd()
    fh.close()
    sys.stdout.flush(); sys.stderr.flush()
    # no interpreter teardown: the gz.transport pose callback raised inside pybind11 during it and aborted (rc 134)
    os._exit(1 if failed else 0)                   # a run that crashed the harness (no row) is a real failure


if __name__ == '__main__':
    main()
