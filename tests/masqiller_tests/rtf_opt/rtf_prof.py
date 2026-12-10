#!/usr/bin/env python3
"""RTF profiler (run by harness_rtf.sh, needs WPID / WORLD / DOM / PART).

Phases (wall seconds): settle, rest, straight (vx 0.3), arc (vx 0.3, wz 0.4), slalom (vx 0.3, vy +-0.15 every 2 s).
Per phase:
  rtf          = d(sim_time) / d(real_time) from the server's own /world/<w>/stats messages (exact, not our clock)
  cpu          = CPU-seconds per SIM-second of every process of this run (by /proc environ DOM + PART), grouped by
                 node name; the gz server is split into its main thread (physics + systems), its hottest other
                 thread (sensor rendering) and the rest. On a loaded machine cpu/sim-s is far more stable than RTF.
  hz           = message rate of key topics per SIM-second (do the async Python nodes keep up in sim time?)
Env: PHASES="rest:20,straight:15,arc:15,slalom:15" (name:wall_s), CASE (label), TOPICS (extra, comma list).
"""
import json, os, re, subprocess, threading, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

WN, DOM, PART, WPID = os.environ['WORLD'], os.environ['DOM'], os.environ['PART'], int(os.environ['WPID'])
TCK = os.sysconf('SC_CLK_TCK')
ME = os.getpid()


def stats():
    """(sim_s, real_s) from one /world/<w>/stats message (5 Hz)."""
    for _ in range(5):
        out = subprocess.run(['gz', 'topic', '-e', '-t', f'/world/{WN}/stats', '-n', '1'],
                             capture_output=True, text=True, timeout=20).stdout
        def tm(k):
            m = re.search(k + r'\s*\{\s*(?:sec:\s*(\d+))?\s*(?:nsec:\s*(\d+))?\s*\}', out)
            return (int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9) if m else None
        s, r = tm('sim_time'), tm('real_time')
        if s is not None and r is not None:
            return s, r
    return None, None


def procs():
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == ME:
            continue
        try:
            env = open(f'/proc/{d}/environ', 'rb').read().split(b'\0')
            if f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env:
                out[int(d)] = name_of(int(d))
        except Exception:
            pass
    return out


def name_of(pid):
    try:
        a = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
        a = [x.decode() for x in a if x]
    except Exception:
        return '?'
    if not a:
        return '?'
    if 'gz-sim-main' in a[0]:
        return 'gz-server'
    for x in a:
        if x.endswith('.py'):
            return os.path.basename(x)
    for x in a:
        if x.startswith('__node:='):
            return x[8:]
    b = os.path.basename(a[0])
    if b.startswith('python') and len(a) > 1:
        return os.path.basename(a[1])
    if b == 'parameter_bridge':
        return 'bridge_clock' if any('/clock@' in x for x in a) else 'bridge_robot'
    return b


def cpu_snapshot(pmap):
    """{group: ticks}; gz server split into main / top-other thread / rest."""
    snap, threads = {}, {}
    for pid, nm in pmap.items():
        try:
            if nm == 'gz-server':
                for t in os.listdir(f'/proc/{pid}/task'):
                    st = open(f'/proc/{pid}/task/{t}/stat').read().rsplit(')', 1)[1].split()
                    threads[int(t)] = int(st[11]) + int(st[12])
                snap['gz-server.main'] = threads.get(pid, 0)
            else:
                st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                snap[nm] = snap.get(nm, 0) + int(st[11]) + int(st[12])
        except Exception:
            pass
    return snap, threads


def main():
    rclpy.init()
    n = Node('rtf_prof')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    counts = {}
    def counter(topic):
        counts[topic] = 0
        def cb(_m):
            counts[topic] += 1
        return cb
    topics = [('/joint_states', JointState), ('/odom', Odometry), ('/wheel_controller/commands', Float64MultiArray),
              ('/steering_controller/commands', Float64MultiArray), ('/follower_controller/commands', Float64MultiArray),
              ('/lift_controller/slewed', Float64MultiArray), ('/wheel_controller/motor', Float64MultiArray),
              ('/clock', Clock)]
    for t, ty in topics:
        n.create_subscription(ty, t, counter(t), 50)
    lock = threading.Lock()
    stop = threading.Event()
    def spin():
        while not stop.is_set():
            with lock:
                rclpy.spin_once(n, timeout_sec=0.01)
    th = threading.Thread(target=spin, daemon=True); th.start()
    cmd = {'t': Twist()}
    def pubber():
        while not stop.is_set():
            pub.publish(cmd['t']); time.sleep(0.02)
    threading.Thread(target=pubber, daemon=True).start()
    end = time.time() + 60
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < end:
        time.sleep(0.2)
    pmap = procs()
    phases = [(p.split(':')[0], float(p.split(':')[1])) for p in
              os.environ.get('PHASES', 'settle:6,rest:20,straight:15,arc:15,slalom:15').split(',')]
    rep = {'case': os.environ.get('CASE'), 'load_start': open('/proc/loadavg').read().split()[0], 'phases': {}}
    for name, wall in phases:
        def tw(vx=0.0, vy=0.0, wz=0.0):
            t = Twist(); t.linear.x = float(vx); t.linear.y = float(vy); t.angular.z = float(wz); return t
        cmd['t'] = {'straight': tw(0.3), 'arc': tw(0.3, 0, 0.4), 'slalom': tw(0.3, 0.15)}.get(name, tw())
        pmap.update(procs())
        s0, r0 = stats(); c0, th0 = cpu_snapshot(pmap); w0 = time.time()
        with lock:
            k0 = dict(counts)
        while time.time() - w0 < wall:
            if name == 'slalom':
                cmd['t'] = tw(0.3, 0.15 if int((time.time() - w0) / 2) % 2 == 0 else -0.15)
            time.sleep(0.05)
        cmd['t'] = cmd['t'] if name != 'slalom' else tw(0.3)
        s1, r1 = stats(); c1, th1 = cpu_snapshot(pmap); w1 = time.time()
        with lock:
            k1 = dict(counts)
        if name == 'settle' or s0 is None or s1 is None:
            continue
        ds, dr = s1 - s0, r1 - r0
        cpu = {k: round((c1[k] - c0.get(k, 0)) / TCK / ds, 3) for k in c1}
        dth = sorted(((th1[t] - th0.get(t, 0), t) for t in th1 if t not in pmap), reverse=True)
        cpu['gz-server.thread2'] = round(dth[0][0] / TCK / ds, 3) if dth else 0
        cpu['gz-server.rest'] = round(sum(d for d, _ in dth[1:]) / TCK / ds, 3)
        cpu = dict(sorted(cpu.items(), key=lambda kv: -kv[1]))
        hz = {t: round((k1[t] - k0[t]) / ds, 1) for t in k1 if k1[t] - k0[t] > 0}
        rep['phases'][name] = {'rtf': round(ds / dr, 3), 'sim_s': round(ds, 2), 'wall_s': round(w1 - w0, 1),
                               'cpu_per_sim_s': cpu, 'hz_sim': hz}
        print(f"{name}: rtf {ds / dr:.3f}  main {cpu.get('gz-server.main')}  thr2 {cpu.get('gz-server.thread2')}  "
              f"hz {hz}", flush=True)
    cmd['t'] = Twist(); time.sleep(0.5)
    rep['load_end'] = open('/proc/loadavg').read().split()[0]
    for pid, nm in pmap.items():
        if nm == 'gz-server':
            try:
                st = {l.split(':')[0]: int(l.split()[1]) for l in open(f'/proc/{pid}/status') if l.startswith(('VmRSS', 'VmHWM'))}
                rep['server_rss_mb'], rep['server_hwm_mb'] = st['VmRSS'] // 1024, st['VmHWM'] // 1024
            except Exception:
                pass
    rep['mem_avail_mb'] = int(next(l for l in open('/proc/meminfo') if l.startswith('MemAvailable')).split()[1]) // 1024
    stop.set()
    print('REPORT ' + json.dumps(rep), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
