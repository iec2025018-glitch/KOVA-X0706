"""masqiller safety layer sim tests (run by safety_sim.sh inside one headless masqiller_test world).

Robot spawned at (-0.6, 0) yaw pi (body +x = world -x, the 250 mm platform face 0.9 m ahead), motor_model:=true
safety:=true. Ground truth pose: gz dynamic_pose/info read with gz-transport (11 Dec fix: the ROS Pose_V->TFMessage bridge drops
the pose names, so matching child_frame_id 'masqiller' never fired -> 'no data (pose False)'). Times are sim time.

  T1  cmd watchdog      drive sideways 0.3 m/s, stop publishing /cmd_vel -> time to hard stop / zero wheel speed
  T1b heartbeat loss    drive, mute teensy_sim -> time to zero wheel speed
  T2  E-stop            drive 0.3 m/s, /estop true -> stopping time and distance; reset refused / accepted
  T2b HW E-stop button  drive, sim mushroom pressed (teensy_sim) -> stop; reset refused while pressed
  T5  VNH DIAG fault    drive, inject DIAG on rear_left -> latched FAULT, stop
  T4  over-current      drive into the platform face -> stall -> I2t trip time, currents
  T3  battery           motor_model restarted with a 0.6 Ah pack at 7 % SoC -> staged warn / limit / stop
Output: results/safety_tests.json, results/battery_trace.csv, one REPORT line.
"""
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import Trigger
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']
R = {}

rclpy.init()
n = Node('safety_tests', parameter_overrides=[Parameter('use_sim_time', value=True)])
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
S = dict(w=None, pose=None, hs=None, scale=None, state=None, mm=None, t_hs_true=None)
pc = n.create_publisher(Twist, '/cmd_vel', 10)
pe = n.create_publisher(Bool, '/estop', rel)
pr = n.create_publisher(Empty, '/safety/reset', rel)
pmute = n.create_publisher(Bool, '/sim/teensy/mute', rel)
pbtn = n.create_publisher(Bool, '/sim/teensy/estop_button', rel)
pinj = n.create_publisher(String, '/sim/teensy/inject', rel)
cli_reset = n.create_client(Trigger, '/safety/reset')
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731


def on_js(m):
    if all(w in m.name for w in WHEELS) and len(m.velocity) == len(m.name):
        S['w'] = [m.velocity[m.name.index(w)] for w in WHEELS]
        if len(m.effort) == len(m.name):
            S['eff'] = [m.effort[m.name.index(w)] for w in WHEELS]


def on_pose(m):          # gz.msgs.Pose_V (gz-transport thread)
    for p in m.pose:
        if p.name == 'masqiller':
            S['pose'] = (p.position.x, p.position.y, now())
            return


def on_hs(m):
    if m.data and not S['hs']:
        S['t_hs_true'] = now()
    S['hs'] = m.data


n.create_subscription(JointState, '/joint_states', on_js, 20)
GZN = GzNode()   # kept for the process lifetime
GZN.subscribe(Pose_V, f"/world/{os.environ.get('WORLD', 'masqiller_test')}/dynamic_pose/info", on_pose)
n.create_subscription(Bool, '/hard_stop', on_hs, 20)
n.create_subscription(Float64, '/safety/speed_scale', lambda m: S.__setitem__('scale', m.data), 20)
n.create_subscription(String, '/safety/state', lambda m: S.__setitem__('state', json.loads(m.data)), 10)
n.create_subscription(String, '/motor_model/state', lambda m: S.__setitem__('mm', json.loads(m.data)), 10)


def spin(dur, cmd=None, every=0.05, hook=None):
    """spin for dur sim-seconds, publishing cmd (vx, vy, wz) every `every` s if given; hook(t) each loop."""
    t0 = now(); tn = t0
    while now() - t0 < dur:
        if cmd is not None and now() >= tn:
            t = Twist(); t.linear.x, t.linear.y, t.angular.z = cmd; pc.publish(t); tn = now() + every
        rclpy.spin_once(n, timeout_sec=0.005)
        if hook and hook(now()):
            return True
    return False


def wmax():
    return max(abs(v) for v in S['w']) if S['w'] else float('nan')


def speed_gt(window=0.2):
    """ground-truth speed from two pose samples window apart (blocking, spins)."""
    p0 = S['pose']; spin(window); p1 = S['pose']
    return math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / max(p1[2] - p0[2], 1e-6)


def stop_measure(t_event, label, dur=3.0, cmd=None):
    """after an event at t_event: time to hard stop, to max |wheel| < 0.05 rad/s, distance to rest (ground truth)."""
    p_ev = S['pose']
    out = dict(t_event=round(t_event, 3))
    t_zero = [None]

    def hook(t):
        if t_zero[0] is None and wmax() < 0.05:
            t_zero[0] = t
        return False
    spin(dur, cmd=cmd, hook=hook)
    p_end = S['pose']
    out['hard_stop_latency_s'] = round(S['t_hs_true'] - t_event, 3) if S['t_hs_true'] and S['t_hs_true'] >= t_event - 0.05 else None
    out['time_to_zero_wheel_s'] = round(t_zero[0] - t_event, 3) if t_zero[0] else None
    out['distance_after_event_m'] = round(math.hypot(p_end[0] - p_ev[0], p_end[1] - p_ev[1]), 4)
    out['state_after'] = S['state']['state'] if S['state'] else None
    out['reasons'] = S['state']['reasons'] if S['state'] else None
    n.get_logger().info(f'{label}: {out}')
    return out


def reset_service():
    if not cli_reset.wait_for_service(timeout_sec=5.0):
        return None
    fut = cli_reset.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
    r = fut.result()
    return (r.success, r.message) if r else None


def drive_steady(cmd, dur):
    spin(dur, cmd=cmd)
    return round(speed_gt(), 3), round(wmax(), 2)


def main():
    t_start = time.time()
    # wait for inputs
    while S['w'] is None or S['pose'] is None or S['state'] is None:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - t_start > 120:
            print('REPORT safety_tests: no data (w %s pose %s state %s)' % (S['w'] is not None, S['pose'] is not None, S['state'] is not None))
            return
    spin(2.0, cmd=(0.0, 0.0, 0.0))
    R['initial_state'] = S['state']['state']

    # ---------------- T1 cmd watchdog
    v, w = drive_steady((0.0, 0.3, 0.0), 6.0)
    S['t_hs_true'] = None
    t_last = now()           # last publish was within 0.05 s; record the exact one below
    tw = Twist(); tw.linear.y = 0.3; pc.publish(tw); t_last = now()
    R['T1_cmd_watchdog'] = dict(speed_before_mps=v, wheel_before_rads=w, timeout_s=0.25, **stop_measure(t_last, 'T1'))

    # ---------------- T1b heartbeat loss
    v, w = drive_steady((0.0, -0.3, 0.0), 6.0)
    S['t_hs_true'] = None
    pmute.publish(Bool(data=True)); t_m = now()
    R['T1b_heartbeat_loss'] = dict(speed_before_mps=v, wheel_before_rads=w, timeout_s=0.1,
                                   **stop_measure(t_m, 'T1b', cmd=(0.0, -0.3, 0.0)))
    spin(0.5, cmd=(0.0, 0.0, 0.0))
    pmute.publish(Bool(data=False))
    spin(1.0, cmd=(0.0, 0.0, 0.0))

    # ---------------- T2 E-stop while driving at 0.3 m/s
    v, w = drive_steady((0.0, 0.3, 0.0), 6.0)
    S['t_hs_true'] = None
    pe.publish(Bool(data=True)); t_e = now()
    m = stop_measure(t_e, 'T2', cmd=(0.0, 0.3, 0.0))
    still = S['state']['state']
    pr.publish(Empty())                          # reset with the joystick still deflected: refused
    spin(0.5, cmd=(0.0, 0.3, 0.0))
    refused = S['state']['state'] == 'ESTOP'
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    ok = reset_service()
    spin(0.5, cmd=(0.0, 0.0, 0.0))
    R['T2_estop'] = dict(speed_before_mps=v, wheel_before_rads=w, **m, latched_while_cmd=still,
                         reset_refused_with_nonzero_cmd=refused, reset_from_zero=ok, state_after_reset=S['state']['state'])

    # ---------------- T2b hardware E-stop button (teensy_sim)
    v, w = drive_steady((0.0, -0.3, 0.0), 5.0)
    S['t_hs_true'] = None
    pbtn.publish(Bool(data=True)); t_b = now()
    m = stop_measure(t_b, 'T2b', cmd=(0.0, -0.3, 0.0))
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    ok_pressed = reset_service()
    pbtn.publish(Bool(data=False))
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    ok_released = reset_service()
    spin(0.5, cmd=(0.0, 0.0, 0.0))
    R['T2b_hw_estop_button'] = dict(speed_before_mps=v, **m, reset_while_pressed=ok_pressed,
                                    reset_after_release=ok_released, state_after_reset=S['state']['state'])

    # ---------------- T5 VNH DIAG fault
    v, w = drive_steady((0.0, 0.3, 0.0), 5.0)
    S['t_hs_true'] = None
    pinj.publish(String(data='diag:2')); t_d = now()
    m = stop_measure(t_d, 'T5', cmd=(0.0, 0.3, 0.0))
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    ok = reset_service()
    spin(0.5, cmd=(0.0, 0.0, 0.0))
    R['T5_diag_fault'] = dict(speed_before_mps=v, **m, reset=ok, state_after_reset=S['state']['state'])

    # ---------------- T4 over-current: drive into the platform face (body +x = world -x)
    # 11 Dec fix: T1-T5 all drive sideways, so by now the robot is metres off in y and drove PAST the platform
    # (travel 7.2 m, no contact). Put it back at the spawn pose (platform face 0.9 m ahead) and let it settle.
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    yaw0 = math.pi
    subprocess.run(['gz', 'service', '-s', f"/world/{os.environ.get('WORLD', 'masqiller_test')}/set_pose",
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req',
                    f'name: "masqiller", position: {{x: -0.6, y: 0.0, z: 0.15}}, '
                    f'orientation: {{w: {math.cos(yaw0 / 2)}, x: 0, y: 0, z: {math.sin(yaw0 / 2)}}}'],
                   capture_output=True, timeout=10)
    spin(3.0, cmd=(0.0, 0.0, 0.0))
    trace = []
    t0 = now(); p0 = S['pose']
    S['t_hs_true'] = None
    info = dict(t_contact=None, t_trip=None)

    def hook(t):
        st = S['state']; mm = S['mm']
        if st and mm:
            trace.append(dict(t=round(t - t0, 3), x=round(S['pose'][0], 4), i=mm['i_motor'], i2t=[c['i2t'] for c in st['channels']],
                              state=st['state']))
        if info['t_contact'] is None and t - t0 > 2.0 and len(trace) > 20:
            # contact: the body stopped moving (< 2 cm in 0.5 s) while commanded
            old = [r for r in trace if r['t'] <= t - t0 - 0.5]
            if old and abs(S['pose'][0] - old[-1]['x']) < 0.01:
                info['t_contact'] = t
        if st and 'overcurrent' in st['latched']:
            info['t_trip'] = t
            return True
        return False
    spin(25.0, cmd=(0.3, 0.0, 0.0), hook=hook)
    st = S['state']
    peak_i = max((max(r['i']) for r in trace), default=None)
    R['T4_overcurrent'] = dict(
        start_pose_xy=[round(p0[0], 3), round(p0[1], 3)],
        travel_to_wall_m=round(abs(S['pose'][0] - p0[0]), 3),
        contact_s=round(info['t_contact'] - t0, 2) if info['t_contact'] else None,
        trip_s=round(info['t_trip'] - t0, 2) if info['t_trip'] else None,
        trip_after_contact_s=round(info['t_trip'] - info['t_contact'], 2) if info['t_trip'] and info['t_contact'] else None,
        expected_i2t_trip_at_stall_s=round(2.0 / (1.25 ** 2 - 0.8 ** 2), 2),     # nominal 12 V stall 1.25 A
        expected_i2t_trip_at_measured_stall_s=(round(2.0 / (peak_i ** 2 - 0.8 ** 2), 2) if peak_i and peak_i > 0.8 else None),
        peak_motor_current_a=peak_i,
        currents_at_trip_a=trace[-1]['i'] if trace else None, i2t_at_trip=trace[-1]['i2t'] if trace else None,
        latched=st['latched'].get('overcurrent') if st else None, hard_stop_after=S['hs'])
    t_trip_wall = now()
    # 11 Dec: post-trip trace (wheel speed / effort from /joint_states each loop, model command / load / board mode from
    # /motor_model/state) - the braked wheels were at 11.9 rad/s 1 s after the trip (stale filtered wall preload)
    post, mm_last = [], [None]

    def post_hook(t):
        mm = S['mm'] or {}
        row = dict(t=round(t - t_trip_wall, 3), x=round(S['pose'][0], 4), w=[round(v, 3) for v in S['w'] or []],
                   eff=[round(v, 3) for v in S.get('eff') or []])
        if mm.get('t') != mm_last[0]:
            mm_last[0] = mm.get('t')
            row.update(mm_t=mm.get('t'), cmd=mm.get('cmd'), tau_load=mm.get('tau_load'), board_mode=mm.get('board_mode'))
        if not post or row['t'] - post[-1]['t'] >= 0.02 or 'mm_t' in row:
            post.append(row)
        return False
    spin(1.0, cmd=(0.0, 0.0, 0.0), hook=post_hook)
    R['T4_overcurrent']['wheel_after_trip_rads'] = round(wmax(), 3)
    R['T4_overcurrent']['wheel_after_trip_peak_rads'] = round(max((max(abs(v) for v in r['w']) for r in post if r['w']),
                                                                   default=float('nan')), 3)
    R['T4_overcurrent']['rebound_after_trip_m'] = round(abs(post[-1]['x'] - post[0]['x']), 4) if post else None
    with open(os.path.join(RES, 'overcurrent_post_trip.json'), 'w') as f:
        json.dump(post, f)
    R['T4_overcurrent']['reset_immediately'] = reset_service()
    # cool down until every channel's I2t is at/below the re-arm level (0.5 * i2t_max = 1.0), bounded at 15 sim-s,
    # tracing current + I2t so a non-decaying I2t is visible (11 Dec: a fixed 2.5 s wait left it latched)
    cool, t_c = [], now()
    while now() - t_c < 15.0:
        spin(0.25, cmd=(0.0, 0.0, 0.0))
        st = S['state']
        if st:
            cool.append(dict(t=round(now() - t_c, 2), i=[ch['i'] for ch in st['channels']],
                             i2t=[ch['i2t'] for ch in st['channels']]))
            if all(ch['i2t'] <= 1.0 for ch in st['channels']):
                break
    R['T4_overcurrent']['cooldown_trace'] = cool[::4] + cool[-1:]
    R['T4_overcurrent']['reset_after_cooldown'] = reset_service()
    R['T4_overcurrent']['cooldown_s'] = round(now() - t_trip_wall, 2)
    with open(os.path.join(RES, 'overcurrent_trace.json'), 'w') as f:
        json.dump(trace, f)
    spin(2.5, cmd=(-0.3, 0.0, 0.0))             # back off the wall
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    # T3 must start from a clean supervisor: retry the reset (bounded) and record the state it starts from
    for _ in range(20):
        if S['state'] and not S['state']['latched']:
            break
        reset_service(); spin(0.5, cmd=(0.0, 0.0, 0.0))
    R['T3_start_state'] = dict(state=S['state']['state'] if S['state'] else None,
                               latched=dict(S['state']['latched']) if S['state'] else None)

    # ---------------- T3 battery: restart motor_model with a tiny, nearly empty pack
    base = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'install', 'swerve_sim_env', 'share', 'swerve_sim_env',
                        'config', 'masqiller_models', 'motor_model.yaml')
    cfg = yaml.safe_load(open(base))
    cfg['battery'].update(capacity_ah=0.6, initial_soc=0.07, cutoff_v_per_cell=2.9)
    tiny = os.path.join(RES, 'motor_model_tiny_pack.yaml')
    yaml.safe_dump(cfg, open(tiny, 'w'))
    dom, part = os.environ.get('ROS_DOMAIN_ID'), os.environ.get('GZ_PARTITION')
    killed = []
    for p in os.listdir('/proc'):
        if not p.isdigit() or int(p) == os.getpid():
            continue
        try:
            env = open(f'/proc/{p}/environ', 'rb').read().split(b'\0')
            cmdl = open(f'/proc/{p}/cmdline', 'rb').read()
        except OSError:
            continue
        if f'ROS_DOMAIN_ID={dom}'.encode() in env and f'GZ_PARTITION={part}'.encode() in env and b'motor_model.py' in cmdl \
                and b'motor_model_tiny_pack' not in cmdl and b'ros2' not in cmdl.split(b'\0')[0]:
            os.kill(int(p), signal.SIGINT); killed.append(int(p))
    spin(1.0, cmd=(0.0, 0.0, 0.0))
    mm = subprocess.Popen(['ros2', 'run', 'swerve_sim_env', 'motor_model.py', '--ros-args', '-p', 'use_sim_time:=true',
                           '-p', f'config:={tiny}', '-r', '__node:=motor_model'],
                          stdout=open(os.path.join(HERE, 'logs', 'motor_model_tiny.log'), 'w'), stderr=subprocess.STDOUT)
    spin(3.0, cmd=(0.0, 0.0, 0.0))
    reset_service()                              # input_stale during the swap is not latched; nothing should be
    rows = []
    marks = {}
    t0 = now(); k = 0
    dirn = 1.0

    def bhook(t):
        st, mmx = S['state'], S['mm']
        if not st or not mmx:
            return False
        b = st['battery']
        rows.append([round(t - t0, 2), mmx['v_batt'], round(mmx['v_batt'] / 3, 4), b['v_cell_filtered'], round(mmx['i_batt'], 3),
                     mmx['soc'], b['stage'], st['state'], st['speed_scale'], st['hard_stop'], round(wmax(), 3)])
        for name in ('WARN', 'LIMITED', 'FAULT'):
            if st['state'] == name and name not in marks:
                marks[name] = dict(t=round(t - t0, 2), v_pack=mmx['v_batt'], v_cell=round(mmx['v_batt'] / 3, 3),
                                   v_cell_filtered=b['v_cell_filtered'], i_batt=mmx['i_batt'], soc=mmx['soc'])
        return 'FAULT' in marks and t - t0 - marks['FAULT']['t'] > 3.0
    speeds = {}
    done = False
    while not done and now() - t0 < 240:
        done = spin(4.0, cmd=(0.0, 0.3 * dirn, 0.0), hook=bhook)
        stname = S['state']['state'] if S['state'] else '?'
        if not done:
            sp = speed_gt(0.3)
            speeds.setdefault(stname, []).append(round(sp, 3))
        dirn = -dirn
    with open(os.path.join(RES, 'battery_trace.csv'), 'w') as f:
        wr = csv.writer(f)
        wr.writerow(['t', 'v_pack', 'v_cell', 'v_cell_filtered', 'i_batt', 'soc', 'stage', 'state', 'speed_scale', 'hard_stop', 'wheel_max'])
        wr.writerows(rows)
    R['T3_battery'] = dict(pack='0.6 Ah, 7 % SoC, motor_model BMS cut moved to 2.9 V/cell', killed_motor_model=killed,
                           transitions=marks, gt_speed_by_state=speeds,
                           final_state=S['state']['state'] if S['state'] else None,
                           final_reasons=S['state']['reasons'] if S['state'] else None,
                           wheel_after_s=round(wmax(), 3), hard_stop=S['hs'])
    mm.send_signal(signal.SIGINT)
    with open(os.path.join(RES, 'safety_tests.json'), 'w') as f:
        json.dump(R, f, indent=1)
    print('REPORT ' + json.dumps(R), flush=True)


main()
# gz-transport (python) + rclpy can segfault at interpreter teardown; the REPORT is written, so leave cleanly.
sys.stdout.flush(); sys.stderr.flush()
os._exit(0)
