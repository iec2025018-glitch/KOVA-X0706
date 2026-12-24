#!/usr/bin/env python3
"""Measure a running demo_bench.sh stack (no ROS node of its own, so it adds no /clock subscriber).

After WARM wall seconds, over WIN wall seconds:
  rtf          d(sim) / d(real) from the server's own /world/<w>/stats (both from the server)
  cpu_per_sim  CPU-seconds per SIM-second of every process with ROS_DOMAIN_ID=45 + GZ_PARTITION=rtfwork, grouped by
               node / script name; the gz server is split by thread name (main loop thread vs. the others).
               On a shared machine this is far more stable than RTF: it is the work the stack needs per sim second.
  machine      whole-machine busy cores during the window (how loaded the laptop was)
  progress     robot path length along the lane per sim second (rtf_work/demo/logs/reconf_trace.csv), a sanity check
               that the robot actually drove in both runs
Env: WORLD_NAME, WARM, WIN, TAG.
"""
import csv, json, math, os, re, subprocess, time

WN = os.environ['WORLD_NAME']
DOMV = os.environ.get('BENCH_DOM', '45').encode(); PARTV = os.environ.get('BENCH_PART', 'rtfwork').encode()   # observe another run read-only
TCK = os.sysconf('SC_CLK_TCK')
ME = os.getpid()
TRACE = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'demo', 'logs', 'reconf_trace.csv')


def stats():
    for _ in range(6):
        try:
            out = subprocess.run(['gz', 'topic', '-e', '-t', f'/world/{WN}/stats', '-n', '1'],
                                 capture_output=True, text=True, timeout=30).stdout
        except subprocess.TimeoutExpired:
            continue
        def tm(k):
            m = re.search(k + r'\s*\{\s*(?:sec:\s*(\d+))?\s*(?:nsec:\s*(\d+))?\s*\}', out)
            return (int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9) if m else None
        s, r = tm('sim_time'), tm('real_time')
        if s is not None and r is not None:
            return s, r
    return None, None


def name_of(pid):
    try:
        a = [x.decode() for x in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0') if x]
    except Exception:
        return None
    if not a:
        return None
    if 'gz-sim-main' in os.path.basename(a[0]) or open(f'/proc/{pid}/comm').read().strip() == 'gz-sim-main':
        return 'gz-server'
    b = os.path.basename(a[0])
    if b in ('ros2', 'sleep', 'bash', 'timeout', 'gz', 'ruby') or b.startswith('ruby'):
        return 'launch/cli'
    for x in a:
        if x.endswith('.py') and not x.endswith('launch.py'):
            return os.path.basename(x)
    if any(x.endswith('launch.py') for x in a):
        return 'launch/cli'
    for x in a:
        if x.startswith('__node:='):
            return x[8:]
    if b == 'parameter_bridge':
        return 'bridge_clock' if any('/clock@' in x for x in a) else 'bridge_robot'
    if b.startswith('python') and len(a) > 1:
        return os.path.basename(a[1])
    return b


def procs():
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == ME:
            continue
        try:
            env = open(f'/proc/{d}/environ', 'rb').read().split(b'\0')
        except Exception:
            continue
        if b'ROS_DOMAIN_ID=' + DOMV in env and b'GZ_PARTITION=' + PARTV in env:
            n = name_of(int(d))
            if n:
                out[int(d)] = n
    return out


def ticks(st):
    f = st.rsplit(')', 1)[1].split()
    return int(f[11]) + int(f[12])


def snap(pmap):
    s = {}
    for pid, nm in pmap.items():
        try:
            if nm == 'gz-server':
                for t in os.listdir(f'/proc/{pid}/task'):
                    k = 'gz:main' if int(t) == pid else 'gz:' + re.sub(r'\d+$', '#', open(f'/proc/{pid}/task/{t}/comm').read().strip())
                    s[('t', t, k)] = ticks(open(f'/proc/{pid}/task/{t}/stat').read())
            else:
                s[('p', pid, nm)] = ticks(open(f'/proc/{pid}/stat').read())
        except Exception:
            pass
    return s


def machine():
    f = open('/proc/stat').readline().split()[1:]
    v = list(map(int, f))
    return sum(v), v[3] + v[4]


def trace_pos():
    try:
        rows = list(csv.DictReader(open(TRACE)))
        return [(float(r['t']), float(r['x']), float(r['y'])) for r in rows if r.get('x') not in (None, '', 'nan')]
    except Exception:
        return []


def main():
    warm, win = float(os.environ.get('WARM', 40)), float(os.environ.get('WIN', 90))
    time.sleep(warm)
    pmap = procs()
    s0, r0 = stats(); c0 = snap(pmap); m0 = machine(); w0 = time.time(); load0 = open('/proc/loadavg').read().split()[0]
    t_mid = w0
    until = os.environ.get('UNTIL_FILE')        # validation runs: the window ends when val_wait.sh creates it
    while time.time() - w0 < win and not (until and os.path.exists(until)):
        time.sleep(5)
        new = {p: n for p, n in procs().items() if p not in pmap}
        if new:
            pmap.update(new)
            c0.update({k: 0 for k in snap(new)})   # started inside the window: count all its ticks (small)
    s1, r1 = stats(); c1 = snap(pmap); m1 = machine(); load1 = open('/proc/loadavg').read().split()[0]
    ds, dr = s1 - s0, r1 - r0
    grp = {}
    for k, v in c1.items():
        grp[k[2]] = grp.get(k[2], 0) + (v - c0.get(k, v)) / TCK / ds
    thr = sorted((((v - c0.get(k, v)) / TCK / ds, k[1]) for k, v in c1.items() if k[0] == 't' and k[2] != 'gz:main'), reverse=True)
    grp = dict(sorted(((k, round(v, 3)) for k, v in grp.items() if v > 0.0005), key=lambda kv: -kv[1]))
    gz_threads = [round(v, 3) for v, _ in thr[:4]]
    gz_total = round(sum(v for k, v in grp.items() if k.startswith('gz:')), 3)
    py_total = round(sum(v for k, v in grp.items() if k.endswith('.py') or k == 'merged'), 3)
    total = round(sum(grp.values()), 3)
    tot, idle = m1[0] - m0[0], m1[1] - m0[1]
    busy_cores = round((tot - idle) / tot * os.cpu_count(), 1) if tot else None
    tr = [p for p in trace_pos() if s0 - 1 <= p[0] <= s1 + 1]
    path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(tr, tr[1:]))
    nproc = {}
    for nm in pmap.values():
        nproc[nm] = nproc.get(nm, 0) + 1
    rep = dict(tag=os.environ.get('TAG'), rtf=round(ds / dr, 4), sim_s=round(ds, 2), wall_s=round(dr, 1),
               cpu_s_per_sim_s=total, gz_server=gz_total, python=py_total, machine_busy_cores=busy_cores,
               load=[load0, load1], progress_m_per_sim_s=round(path / ds, 3) if ds > 0 else None,
               n_procs=len(pmap), gz_top_threads=gz_threads, cpu=grp)
    print(f"rtf {rep['rtf']}  cpu/sim-s {total} (gz {gz_total}, python {py_total})  machine busy {busy_cores} cores  "
          f"progress {rep['progress_m_per_sim_s']} m/sim-s  gz threads main {grp.get('gz:main')} others {gz_threads}")
    for k, v in grp.items():
        print(f'  {k:34s} {v:7.3f}  {nproc.get(k, "")}')
    print('REPORT ' + json.dumps(rep), flush=True)


if __name__ == '__main__':
    main()
