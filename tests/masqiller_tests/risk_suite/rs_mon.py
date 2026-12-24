#!/usr/bin/env python3
"""risk_suite monitor: watches one reconf-demo run (no influence on the robot), injects scheduled faults, stops the run.

Writes (OUT dir):
  mon.csv   one row per 0.5 sim s: sim/wall time, lane pose (/odom_gt from demo_reconf), commanded + actual speed,
            BT branch, reconfig speed limit / flags / reasons, motor currents, battery, stability margin, lap leg
  mem.csv   every 15 wall s: pid, name, RSS (kB), CPU ticks of every process of this run (env ROS_DOMAIN_ID+GZ_PARTITION)
  events.jsonl  injections, BT branch changes, BMS cut, end reason
Env: OUT, T_SIM (sim s to run, default 300), T_WALL (wall s cap, default 3600), LEGS (stop after this many legs, 0 = off),
     ENDS ("x0,x1" lane ends, default 0,24.5), INJECT ("t:action[;t:action]": fault=<spec> -> /fault_injector/command,
     sigstop=<name> / sigcont=<name> -> SIGSTOP/SIGCONT of this run's processes whose cmdline contains <name>)
"""
import csv, json, math, os, signal, threading, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, String

OUT = os.environ.get('OUT', '.'); T_SIM = float(os.environ.get('T_SIM', 300)); T_WALL = float(os.environ.get('T_WALL', 3600))
LEGS = int(os.environ.get('LEGS', 0)); ENDS = [float(v) for v in os.environ.get('ENDS', '0,24.5').split(',')]
DOM, PART = os.environ['ROS_DOMAIN_ID'], os.environ['GZ_PARTITION']
INJ = sorted([(float(a.split(':', 1)[0]), a.split(':', 1)[1]) for a in os.environ.get('INJECT', '').split(';') if a.strip()])
ME = os.getpid()


def run_pids():
    """pid -> short name of every process with this run's ROS_DOMAIN_ID and GZ_PARTITION (except this monitor)"""
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == ME:
            continue
        try:
            env = open(f'/proc/{d}/environ', 'rb').read().split(b'\0')
            if f'ROS_DOMAIN_ID={DOM}'.encode() not in env or f'GZ_PARTITION={PART}'.encode() not in env:
                continue
            cl = open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0')
            cl = [c.decode(errors='replace') for c in cl if c]
            if not cl:
                continue
            nm = os.path.basename(cl[0])
            if nm.startswith('python') and len(cl) > 1:
                nm = os.path.basename(next((c for c in cl[1:] if not c.startswith('-')), cl[1]))
            if nm in ('ros2',) and len(cl) > 2:
                nm = 'ros2_' + '_'.join(os.path.basename(c) for c in cl[2:4])
            if nm == 'gz' and len(cl) > 1:
                nm = 'gz_' + ('gui' if '-g' in cl else 'server' if '-s' in cl else cl[1])
            out[int(d)] = nm[:48]
        except (OSError, IndexError):
            continue
    return out


def rss_ticks(pid):
    try:
        st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
        rss = int(open(f'/proc/{pid}/statm').read().split()[1]) * (os.sysconf('SC_PAGE_SIZE') // 1024)
        return rss, int(st[11]) + int(st[12])
    except (OSError, IndexError, ValueError):
        return None, None


class Mon(Node):
    def __init__(s):
        super().__init__('rs_monitor')
        s.lock = threading.Lock(); s.odom = None; s.cmd = (0.0, 0.0, 0.0); s.bt = {}; s.rc = {}; s.mm = {}; s.mar = None
        s.ds = ''; s.leg = 0; s.t0w = time.time(); s.last_row = -1.0; s.inj = list(INJ); s.done = None; s.branch = None
        s.ev = open(os.path.join(OUT, 'events.jsonl'), 'a'); s.cut_seen = False
        s.f = open(os.path.join(OUT, 'mon.csv'), 'w', newline=''); s.w = csv.writer(s.f)
        s.w.writerow('t_sim t_wall x y yaw v yaw_rate cmd_vx cmd_vy cmd_wz branch speed_limit width height flags reasons '
                     'i_max i_sum soc v_batt bms_cut limited margin leg demo'.split())
        s.create_subscription(Odometry, '/odom_gt', s.on_odom, 20)
        s.create_subscription(Twist, '/cmd_vel', lambda m: setattr(s, 'cmd', (m.linear.x, m.linear.y, m.angular.z)), 20)
        s.create_subscription(String, '/bt/status', s.on_bt, 10)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'rc', s.js(m.data)), 5)
        s.create_subscription(String, '/motor_model/state', lambda m: setattr(s, 'mm', s.js(m.data)), 5)
        s.create_subscription(Float64, '/stability/margin_deg', lambda m: setattr(s, 'mar', m.data), 5)
        s.create_subscription(String, '/demo/status', lambda m: setattr(s, 'ds', m.data), 5)
        s.pf = s.create_publisher(String, '/fault_injector/command', 5)
        s.create_timer(0.1, s.tick)
        s.event('start', inject=INJ, t_sim_target=T_SIM, legs_target=LEGS)

    @staticmethod
    def js(d):
        try:
            return json.loads(d)
        except ValueError:
            return {}

    def event(s, kind, **kw):
        kw.update(kind=kind, t_sim=round(s.now(), 2), t_wall=round(time.time() - s.t0w, 1))
        s.ev.write(json.dumps(kw) + '\n'); s.ev.flush()

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_odom(s, m):
        p = m.pose.pose; yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        s.odom = (p.position.x, p.position.y, yaw, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), m.twist.twist.angular.z)

    def on_bt(s, m):
        s.bt = s.js(m.data); b = s.bt.get('branch')
        if b != s.branch:
            s.branch = b; s.event('branch', branch=b, x=s.odom and round(s.odom[0], 2))

    def inject(s, t, a):
        k, _, v = a.partition('=')
        if k == 'fault':
            s.pf.publish(String(data=v)); s.event('inject', action=a)
        elif k in ('sigstop', 'sigcont'):
            hit = [p for p, n in run_pids().items() if v in n or v in open(f'/proc/{p}/cmdline', 'rb').read().decode(errors='replace')]
            for p in hit:
                try:
                    os.kill(p, signal.SIGSTOP if k == 'sigstop' else signal.SIGCONT)
                except OSError:
                    pass
            s.event('inject', action=a, pids=hit)
        else:
            s.event('inject_unknown', action=a)

    def tick(s):
        t = s.now()
        if t <= 0:
            if time.time() - s.t0w > T_WALL:
                s.finish('wall_timeout_no_clock')
            return
        while s.inj and t >= s.inj[0][0]:
            s.inject(*s.inj.pop(0))
        if s.odom:                                            # lap legs: reaching the far end of the current leg
            end = ENDS[1] if s.leg % 2 == 0 else ENDS[0]
            if abs(s.odom[0] - end) < 0.35:
                s.leg += 1; s.event('leg', leg=s.leg, x=round(s.odom[0], 2))
        mm = s.mm
        if mm.get('bms_cut') and not s.cut_seen:
            s.cut_seen = True; s.event('bms_cut', soc=mm.get('soc'), v=mm.get('v_batt'))
        if t - s.last_row >= 0.5:
            s.last_row = t; o = s.odom or (math.nan,) * 5; im = [abs(v) for v in mm.get('i_motor', [])]
            s.w.writerow([round(t, 2), round(time.time() - s.t0w, 1)] + [round(v, 3) for v in o] + [round(v, 3) for v in s.cmd]
                         + [s.bt.get('branch'), s.rc.get('speed_limit'), s.rc.get('width'), s.rc.get('height'),
                            '|'.join(s.rc.get('flags', [])), '|'.join(s.rc.get('reasons', [])),
                            round(max(im), 3) if im else None, round(sum(im), 3) if im else None, mm.get('soc'), mm.get('v_batt'),
                            mm.get('bms_cut'), sum(1 for v in mm.get('limited', []) if v), s.mar and round(s.mar, 2), s.leg, s.ds[:80]])
            s.f.flush()
        if t >= T_SIM:
            s.finish('t_sim')
        elif LEGS and s.leg >= LEGS:
            s.finish('legs')
        elif time.time() - s.t0w > T_WALL:
            s.finish('wall_timeout')

    def finish(s, why):
        if s.done is None:
            s.done = why; s.event('end', reason=why, leg=s.leg)


def mem_loop(stop):
    f = open(os.path.join(OUT, 'mem.csv'), 'w', newline=''); w = csv.writer(f); w.writerow(['t_wall', 'pid', 'name', 'rss_kb', 'cpu_ticks'])
    t0 = time.time()
    while not stop.is_set():
        for p, n in run_pids().items():
            r, c = rss_ticks(p)
            if r is not None:
                w.writerow([round(time.time() - t0, 1), p, n, r, c])
        f.flush(); stop.wait(15)


def main():
    rclpy.init(); n = Mon(); stop = threading.Event()
    th = threading.Thread(target=mem_loop, args=(stop,), daemon=True); th.start()
    try:
        while rclpy.ok() and n.done is None:
            rclpy.spin_once(n, timeout_sec=0.5)
            if n.done is None and time.time() - n.t0w > T_WALL + 60:
                n.finish('wall_timeout_hard')
    except KeyboardInterrupt:
        n.finish('interrupted')
    stop.set(); th.join(timeout=5)
    print(f'rs_mon end: {n.done} leg {n.leg}', flush=True)


if __name__ == '__main__':
    main()
