#!/usr/bin/env python3
"""Command-tracking test: drives the high-level command topics, logs commands and achieved joint states.
args: out_prefix suite(full|short) [graph]"""
import json, math, os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, BatteryState
from std_msgs.msg import Float64, Float64MultiArray, String

W = os.environ['WORLD']
OUT, SUITE = sys.argv[1], sys.argv[2]

# (name, seconds, vx, vy, wz, lift, width, ramp_s)  ramp_s: ramp vx/vy/wz from 0 over that time
FULL = [
 ('settle',3,0,0,0,0.0,0.0,0),
 ('lift_up80',10,0,0,0,0.08,0.0,0), ('lift_down0',10,0,0,0,0.0,0.0,0), ('lift_40',6,0,0,0,0.04,0.0,0), ('lift_0',6,0,0,0,0.0,0.0,0),
 ('width_max',6,0,0,0,0.0,0.108,0), ('width_min',8,0,0,0,0.0,-0.12,0), ('width_home',6,0,0,0,0.0,0.0,0),
 ('drive_0.2',6,0.2,0,0,0.0,0.0,0), ('stop1',3,0,0,0,0.0,0.0,0),
 ('drive_0.6',7,0.6,0,0,0.0,0.0,0), ('drive_back',7,-0.6,0,0,0.0,0.0,0), ('stop2',3,0,0,0,0.0,0.0,0),
 ('over_1.0',6,1.0,0,0,0.0,0.0,0), ('over_back',6,-1.0,0,0,0.0,0.0,0), ('stop3',3,0,0,0,0.0,0.0,0),
 ('ramp_0.6',8,0.6,0,0,0.0,0.0,6), ('ramp_back',8,-0.6,0,0,0.0,0.0,6),
 ('strafe_0.3',7,0,0.3,0,0.0,0.0,0), ('strafe_back',7,0,-0.3,0,0.0,0.0,0), ('stop4',3,0,0,0,0.0,0.0,0),
 ('spin_1.0',7,0,0,1.0,0.0,0.0,0), ('spin_back',7,0,0,-1.0,0.0,0.0,0), ('stop5',3,0,0,0,0.0,0.0,0),
 ('diag',6,0.25,0.25,0,0.0,0.0,0), ('arc',8,0.3,0,0.8,0.0,0.0,0), ('stop6',3,0,0,0,0.0,0.0,0),
 ('high_wide_drive',10,0.3,0,0,0.08,0.108,0), ('narrow_drive',10,0.3,0,0,0.0,-0.12,0),
 ('width_while_drive',8,0.3,0,0,0.0,0.108,0), ('end',5,0,0,0,0.0,0.0,0),
]
SLOPE = [
 ('settle',3,0,0,0,0.0,0.0,0), ('lift_up80',10,0,0,0,0.08,0.0,0), ('lift_down0',10,0,0,0,0.0,0.0,0),
 ('width_max',6,0,0,0,0.0,0.108,0), ('width_min',8,0,0,0,0.0,-0.12,0), ('width_home',6,0,0,0,0.0,0.0,0),
 ('up_0.1',6,0.1,0,0,0.0,0.0,0), ('up_0.3',6,0.3,0,0,0.0,0.0,0), ('up_0.6',5,0.6,0,0,0.0,0.0,0), ('hold',5,0,0,0,0.0,0.0,0),
 ('down_0.3',8,-0.3,0,0,0.0,0.0,0), ('hold2',3,0,0,0,0.0,0.0,0), ('cross_0.3',8,0,0.3,0,0.0,0.0,0),
 ('cross_back',8,0,-0.3,0,0.0,0.0,0), ('spin',7,0,0,1.0,0.0,0.0,0), ('end',4,0,0,0,0.0,0.0,0),
]
COMBO = [('settle',3,0,0,0,0.0,0.0,0)] + [x for x in FULL if x[0] in ('high_wide_drive','narrow_drive','width_while_drive','end')]
# steering test (5:1 vs 3:1): module turns at standstill (strafe / spin from straight), also with wide track
STEER = [('settle',3,0,0,0,0.0,0.0,0)] + [x for x in FULL if x[0] in ('strafe_0.3','strafe_back','stop4','spin_1.0',
  'spin_back','stop5','drive_0.6','drive_back','stop2','diag','arc','stop6')] + [
  ('w_wide',6,0,0,0,0.0,0.108,0), ('wide_strafe',6,0,0.2,0,0.0,0.108,0), ('wide_stop',3,0,0,0,0.0,0.108,0),
  ('wide_spin',6,0,0,0.8,0.0,0.108,0), ('end',4,0,0,0,0.0,0.0,0)]
LIFT = [('settle',3,0,0,0,0.0,0.0,0), ('lift_up80',14,0,0,0,0.08,0.0,0), ('lift_down0',14,0,0,0,0.0,0.0,0),
  ('lift_40',8,0,0,0,0.04,0.0,0), ('drive_up',6,0.3,0,0,0.04,0.0,0), ('lift_0',8,0,0,0,0.0,0.0,0)]
SEQ = {'full': FULL, 'slope': SLOPE, 'combo': COMBO, 'steer': STEER, 'lift': LIFT}[SUITE]

class T(Node):
    def __init__(s):
        super().__init__('cmd_track_test', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        s.cmd = {}; s.rows = []; s.names = None; s.batt = None; s.stp = None
        s.pv = s.create_publisher(Twist, '/cmd_vel', 10)
        s.pl = s.create_publisher(Float64, '/ride_height', 10)
        s.pw = s.create_publisher(Float64, '/track_width_offset', 10)
        for k, t in (('steer','/steering_controller/commands'), ('wheel','/wheel_controller/commands'),
                     ('wmot','/wheel_controller/motor'), ('lift','/lift_controller/commands'),
                     ('slew','/lift_controller/slewed'), ('width','/width_controller/commands')):
            s.create_subscription(Float64MultiArray, t, lambda m, k=k: s.cmd.__setitem__(k, list(m.data)), 10)
        s.create_subscription(JointState, '/joint_states', s.js, 50)
        s.create_subscription(BatteryState, '/battery_state', lambda m: setattr(s, 'batt', (m.voltage, m.current)), 10)
        s.create_subscription(String, '/stepper_model/state', lambda m: setattr(s, 'stp', m.data), 10)
        s.ldc = None
        s.create_subscription(String, '/lift_dc/state', lambda m: setattr(s, 'ldc', m.data), 10)
        s.seg = 'init'; s.req = [0, 0, 0, 0, 0]
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def js(s, m):
        j = {n: (m.position[i], m.velocity[i] if i < len(m.velocity) else 0.0,
                 m.effort[i] if i < len(m.effort) else float('nan')) for i, n in enumerate(m.name)}
        s.rows.append({'t': m.header.stamp.sec + m.header.stamp.nanosec*1e-9, 'seg': s.seg, 'req': list(s.req),
                       'j': {n: v for n, v in j.items() if n.endswith(('_steer_joint','_wheel_joint','_lift_joint'))
                             or n in ('width_left_joint','width_right_joint')},
                       'cmd': dict(s.cmd), 'batt': s.batt})

def graph(node, path):
    out = []
    def run(*a):
        try: return subprocess.run(a, capture_output=True, text=True, timeout=30).stdout
        except subprocess.TimeoutExpired: return 'TIMEOUT'
    out.append('# nodes\n' + run('ros2','node','list','--no-daemon','--spin-time','8'))
    for t in ('/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed','/track_width_offset','/ride_height','/reconfig/speed_limit',
              '/steering_controller/commands','/wheel_controller/commands','/wheel_controller/motor',
              '/lift_controller/commands','/lift_controller/slewed','/width_controller/commands','/joint_states'):
        out.append(f'## {t}\n' + run('ros2','topic','info','-v',t,'--no-daemon','--spin-time','5'))
    out.append('# controllers\n' + run('ros2','control','list_controllers'))
    open(path,'w').write('\n'.join(out))

rclpy.init(); n = T()
pose = open(OUT + '.pose', 'w')
gp = subprocess.Popen(['gz','topic','-e','-t',f'/world/{W}/dynamic_pose/info','--json-output'], stdout=pose)
t_wall = time.time()
while n.now() <= 0 or not n.rows:
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t_wall > 90: sys.exit('no clock / joint states')
segs = []
for name, dur, vx, vy, wz, lift, width, ramp in SEQ:
    t0 = n.now(); n.seg = name; last = 0.0; wall = time.time()
    while n.now() - t0 < dur:
        if time.time() - wall > 20 * dur + 30: break
        a = min(1.0, (n.now() - t0) / ramp) if ramp else 1.0
        if n.now() - last >= 0.05:
            last = n.now(); m = Twist(); m.linear.x = vx*a; m.linear.y = vy*a; m.angular.z = wz*a
            n.req = [vx*a, vy*a, wz*a, lift, width]
            n.pv.publish(m); n.pl.publish(Float64(data=float(lift))); n.pw.publish(Float64(data=float(width)))
        rclpy.spin_once(n, timeout_sec=0.01)
    segs.append((name, t0, n.now()))
    print(name, 'done', round(n.now(),1), flush=True)
gp.terminate(); gp.wait(); pose.close()
json.dump({'segs': segs, 'rows': n.rows, 'stepper': n.stp, 'lift_dc': n.ldc}, open(OUT + '.json', 'w'))
if len(sys.argv) > 3:
    nav = subprocess.Popen(['ros2','launch','masqiller_navigation','nav.launch.py','sim:=true'], stdout=open(OUT+'.nav.log','w'), stderr=subprocess.STDOUT)
    rec = subprocess.Popen(['ros2','launch','masqiller_reconfig','reconfig.launch.py'], stdout=open(OUT+'.reconf.log','w'), stderr=subprocess.STDOUT)
    time.sleep(45); graph(n, OUT + '.graph.txt')
    import signal
    for p in (rec, nav): p.send_signal(signal.SIGINT)
    time.sleep(8)
    for p in (rec, nav):
        if p.poll() is None: p.kill()
print('TRACK OK', len(n.rows))
