"""A5 sim validation: drive masqiller with /cmd_vel, log wheels / motor model / battery, print one REPORT line.

Env:
  PLAN   step  : 0 -> V forward (driver ramps 0.6 m/s^2), hold HOLD s, stop 3 s
         full  : step, then a 60 s drive (+-V alternating every 6 s) for battery sag / SoC drop
         kerb  : V forward for HOLD s (spawn the robot in front of kerb_60mm), then stop 3 s
         rawstep: a true wheel-speed step. swerve_driver (which ramps at 0.6 m/s^2 and republishes every 20 ms)
                  is stopped first - only the one whose /proc environ carries this run's ROS_DOMAIN_ID (110-119)
                  - then [W]*4 rad/s (default 15) is published on /wheel_controller/commands for HOLD s, then 0.
  V      body speed m/s (default 0.6 = 15 rad/s wheel cap), HOLD (default 8 s)
  TAG    file tag; raw samples go to a5/results/<TAG>.csv
Wheel speed convention: + = forward when the steering angle is 0 (ros2_controllers.yaml).
"""
import csv, json, math, os, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, BatteryState
from std_msgs.msg import Float64MultiArray, String

L = ['front_left', 'front_right', 'rear_left', 'rear_right']
W = [f'{l}_wheel_joint' for l in L]
PLAN = os.environ.get('PLAN', 'step'); V = float(os.environ.get('V', '0.6')); HOLD = float(os.environ.get('HOLD', '8'))
TAG = os.environ.get('TAG', 'a5'); OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


def pose():
    try:
        out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
        nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        return [round(v, 3) for v in nums[-2]]
    except Exception:
        return None


rclpy.init(); n = Node('a5_drive_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
now = lambda: n.get_clock().now().nanoseconds * 1e-9
S = dict(js=None, req=None, cmd=None, bat=None, mm=None)
rows = []


def on_js(m):
    if not all(w in m.name for w in W): return
    i = [m.name.index(w) for w in W]
    eff = list(m.effort) if len(m.effort) == len(m.name) else [float('nan')] * len(m.name)
    S['js'] = ([m.velocity[k] for k in i], [eff[k] for k in i])
    t = now(); ph = S.get('phase', '')
    req = S['req'] or [0.0] * 4; cmd = S['cmd'] or [float('nan')] * 4
    b = S['bat']; mm = S['mm'] or {}
    rows.append([round(t, 4), ph] + [round(v, 4) for v in S['js'][0]] + [round(v, 4) for v in S['js'][1]]
                + [round(v, 4) for v in req] + [round(v, 4) for v in cmd]
                + ([round(b.voltage, 4), round(-b.current, 4), round(b.percentage, 5)] if b else [float('nan')] * 3)
                + [round(v, 4) for v in mm.get('i_motor', [float('nan')] * 4)]
                + [round(v, 3) for v in mm.get('temp_c', [float('nan')] * 4)]
                + [round(v, 4) for v in mm.get('tau_load', [float('nan')] * 4)])


def on_mm(m):
    try: S['mm'] = json.loads(m.data)
    except Exception: pass


n.create_subscription(JointState, '/joint_states', on_js, 50)
n.create_subscription(Float64MultiArray, '/wheel_controller/commands', lambda m: S.update(req=list(m.data)), 20)
n.create_subscription(Float64MultiArray, '/wheel_controller/motor', lambda m: S.update(cmd=list(m.data)), 20)
n.create_subscription(BatteryState, '/battery_state', lambda m: S.update(bat=m), 10)
n.create_subscription(String, '/motor_model/state', on_mm, 10)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
end = time.time() + 60
while (S['js'] is None or n.count_subscribers('/cmd_vel') == 0) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
t0w = time.time()
while now() < 2.0 and time.time() - t0w < 30: rclpy.spin_once(n, timeout_sec=0.05)

WSTEP = float(os.environ.get('W', '15.0'))


def stop_own_driver():
    import signal
    dom = os.environ.get('ROS_DOMAIN_ID', '')
    if not dom.isdigit() or not 110 <= int(dom) <= 119: raise SystemExit(f'refusing: ROS_DOMAIN_ID={dom}')
    killed = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit(): continue
        try:
            cmd = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
            if not any(c.endswith(b'/swerve_driver.py') for c in cmd): continue
            env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
        except OSError:
            continue
        if f'ROS_DOMAIN_ID={dom}'.encode() in env:
            os.kill(int(pid), signal.SIGINT); killed.append(int(pid))
    return killed


wpub = n.create_publisher(Float64MultiArray, '/wheel_controller/commands', 10)
phases = []
if PLAN in ('step', 'full'): phases += [('rest', 2.0, 0.0), ('step', HOLD, V), ('stop', 3.0, 0.0)]
if PLAN == 'full': phases += [(f'drive{k}', 6.0, V if k % 2 == 0 else -V) for k in range(10)] + [('stop2', 3.0, 0.0)]
if PLAN == 'kerb': phases += [('rest', 2.0, 0.0), ('step', HOLD, V), ('stop', 3.0, 0.0)]
if PLAN == 'rawstep': phases += [('rest', 2.0, None), ('step', HOLD, WSTEP), ('stop', 3.0, 0.0)]
rep = dict(plan=PLAN, v=V, hold=HOLD, pose_start=pose(), phase_t={})
if PLAN == 'rawstep':
    rep['stopped_driver_pids'] = stop_own_driver()
for name, dur, vx in phases:
    S['phase'] = name; ts = now(); rep['phase_t'][name] = round(ts, 3)
    while now() - ts < dur:
        if PLAN == 'rawstep':
            if vx is not None: wpub.publish(Float64MultiArray(data=[vx] * 4))
            else: wpub.publish(Float64MultiArray(data=[0.0] * 4))
        else:
            tw = Twist(); tw.linear.x = vx; pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
    if name in ('step', 'stop2'): rep[f'pose_after_{name}'] = pose()
rep['pose_end'] = pose()

os.makedirs(OUT, exist_ok=True)
hdr = (['t', 'phase'] + [f'w_{l}' for l in L] + [f'eff_{l}' for l in L] + [f'req_{l}' for l in L] + [f'cmd_{l}' for l in L]
       + ['bat_v', 'bat_i', 'soc'] + [f'imot_{l}' for l in L] + [f'temp_{l}' for l in L] + [f'tauL_{l}' for l in L])
with open(os.path.join(OUT, f'{TAG}.csv'), 'w', newline='') as f:
    w = csv.writer(f); w.writerow(hdr); w.writerows(rows)

# ---- metrics
import numpy as np
A = np.array([[r[0]] + r[2:] for r in rows], float); ph = np.array([r[1] for r in rows])
t = A[:, 0]; wsp = A[:, 1:5]; eff = A[:, 5:9]; req = A[:, 9:13]; cmd = A[:, 13:17]
bat = A[:, 17:20]; imot = A[:, 20:24]; temp = A[:, 24:28]; taul = A[:, 28:32]
wm = wsp.mean(1)
ts = rep['phase_t']['step']; step = ph == 'step'
rep['samples'] = len(rows)
if step.any():
    tt = t[step] - ts; ww = wm[step]
    fin = ww[tt > tt[-1] - 3.0].mean() if PLAN != 'kerb' else ww.max()
    def first(th):
        k = np.nonzero(ww >= th)[0]; return round(float(tt[k[0]]), 3) if len(k) else None
    rep['step'] = dict(final_mean_rad_s=round(float(fin), 3), top_rad_s=round(float(ww.max()), 3),
                       t10=first(0.1 * fin), t90=first(0.9 * fin), t_to_14=first(14.0),
                       rise_10_90=(round(first(0.9 * fin) - first(0.1 * fin), 3) if first(0.9 * fin) is not None and first(0.1 * fin) is not None else None),
                       overshoot_pct=round(100 * float(ww.max() / fin - 1), 2) if fin > 0.1 else None)
    ss = tt > tt[-1] - 3.0
    rep['step']['steady'] = dict(
        wheel_mean=[round(float(v), 3) for v in wsp[step][ss].mean(0)],
        wheel_std=[round(float(v), 4) for v in wsp[step][ss].std(0)],
        wheel_p2p=[round(float(v), 4) for v in np.ptp(wsp[step][ss], 0)],
        effort_mean=[round(float(v), 4) for v in eff[step][ss].mean(0)],
        effort_std=[round(float(v), 4) for v in eff[step][ss].std(0)],
        cmd_mean=[round(float(v), 3) for v in np.nanmean(cmd[step][ss], 0)] if np.isfinite(cmd[step]).any() else None,
        cmd_std=[round(float(v), 4) for v in np.nanstd(cmd[step][ss], 0)] if np.isfinite(cmd[step]).any() else None,
        imot_mean=[round(float(v), 3) for v in np.nanmean(imot[step][ss], 0)] if np.isfinite(imot[step]).any() else None)
    acc = (tt > 0.2) & (tt < 1.0)
    rep['step']['accel_phase_effort_mean'] = [round(float(v), 4) for v in eff[step][acc].mean(0)]
    rep['step']['accel_phase_effort_x_speed_sign'] = [round(float(v), 4) for v in (eff[step][acc] * np.sign(wsp[step][acc] + 1e-9)).mean(0)]
    # smoothness: high-pass residual of wheel speed (minus a 0.2 s moving average) over the whole step phase
    k = 20; ker = np.ones(k) / k
    hp = [float(np.std((wsp[step][:, j] - np.convolve(wsp[step][:, j], ker, 'same'))[k:-k])) for j in range(4)]
    rep['step']['hf_residual_std'] = [round(v, 4) for v in hp]
    if np.isfinite(imot[step]).any():
        rep['step']['imot_max'] = [round(float(v), 3) for v in np.nanmax(imot[step], 0)]
        rep['step']['taul_mean_steady'] = [round(float(v), 4) for v in np.nanmean(taul[step][ss], 0)]
    # series of mean wheel speed every 0.25 s for plotting in the report
    grid = np.arange(0, tt[-1], 0.25)
    rep['step']['series_mean_w'] = [round(float(np.interp(g, tt, ww)), 2) for g in grid]
    if np.isfinite(cmd[step]).any():
        rep['step']['series_mean_cmd'] = [round(float(np.interp(g, tt, np.nanmean(cmd[step], 1))), 2) for g in grid]
    rep['step']['series_mean_req'] = [round(float(np.interp(g, tt, req[step].mean(1))), 2) for g in grid]
    if np.isfinite(imot[step]).any():
        rep['step']['series_mean_imot'] = [round(float(np.interp(g, tt, np.nanmean(imot[step], 1))), 3) for g in grid]
    rep['step']['series_mean_eff'] = [round(float(np.interp(g, tt, eff[step].mean(1))), 3) for g in grid]
if np.isfinite(bat[:, 0]).any():
    ok = np.isfinite(bat[:, 0]); dr = np.char.startswith(ph.astype(str), 'drive') & ok
    rep['battery'] = dict(v_first=round(float(bat[ok][0, 0]), 3), v_min=round(float(bat[ok][:, 0].min()), 3),
                          v_last=round(float(bat[ok][-1, 0]), 3), i_max=round(float(bat[ok][:, 1].max()), 3),
                          i_mean=round(float(bat[ok][:, 1].mean()), 3),
                          soc_first=round(float(bat[ok][0, 2]), 5), soc_last=round(float(bat[ok][-1, 2]), 5),
                          temp_max=[round(float(v), 2) for v in np.nanmax(temp, 0)])
    if dr.any():
        td = t[dr]
        rep['battery']['drive60'] = dict(duration_s=round(float(td[-1] - td[0]), 2),
                                         v_start=round(float(bat[dr][0, 0]), 3), v_end=round(float(bat[dr][-1, 0]), 3),
                                         v_min=round(float(bat[dr][:, 0].min()), 3), v_max=round(float(bat[dr][:, 0].max()), 3),
                                         i_mean=round(float(bat[dr][:, 1].mean()), 3), i_max=round(float(bat[dr][:, 1].max()), 3),
                                         soc_start=round(float(bat[dr][0, 2]), 5), soc_end=round(float(bat[dr][-1, 2]), 5),
                                         imot_max=[round(float(v), 3) for v in np.nanmax(imot[dr], 0)])
        # tracking during the reversing drive: wheel speed vs motor-model command
        if np.isfinite(cmd[dr]).any():
            rep['battery']['drive60']['track_err_rms'] = round(float(np.sqrt(np.nanmean((wsp[dr] - cmd[dr]) ** 2))), 4)
print('REPORT ' + json.dumps(rep))
