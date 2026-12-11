#!/usr/bin/env python3
"""Apply the 4 pending ROS-domain remaps (DOMAINS.md) once each script is no longer executing. Atomic, mode kept, backup."""
import os, re, shutil, time, glob
H = os.path.expanduser('~')
JOBS = [
 (f'{H}/swerve_metrics/masqiller_tests/stab101/harness.sh', [('ROS_DOMAIN_ID=101', 'ROS_DOMAIN_ID=21'), ('ROS_DOMAIN_ID 101', 'ROS_DOMAIN_ID 21')]),
 (f'{H}/swerve_metrics/fastsim/gz/run_rough_set2.sh', [('DOM=103', 'DOM=23')]),
 (f'{H}/swerve_metrics/research/load_balancing/sim/lb_harness.sh', [('${LB_DOMAIN:-108}', '${LB_DOMAIN:-29}')]),
 (f'{H}/swerve_metrics/research/reconfig_bt/harness2.sh', [('${RECONF_DOMAIN:-111}', '${RECONF_DOMAIN:-34}')]),
]
def running(path):
    for p in glob.glob('/proc/[0-9]*'):
        try:
            args = open(p + '/cmdline', 'rb').read().split(b'\0')
            cwd = os.readlink(p + '/cwd')
        except OSError:
            continue
        for a in args[:3]:
            a = a.decode(errors='ignore')
            if not a.endswith(os.path.basename(path)): continue
            full = a if a.startswith('/') else os.path.join(cwd, a)
            if os.path.realpath(full) == os.path.realpath(path): return True
    return False
log = open(f'{H}/swerve_metrics/masqiller_tests/logs/domain_pending.log', 'a')
todo = list(JOBS); end = time.time() + 86400
while todo and time.time() < end:
    for job in list(todo):
        path, subs = job
        if running(path): continue
        s = open(path).read(); n = s
        for a, b in subs: n = n.replace(a, b)
        if n != s:
            shutil.copy2(path, f'{H}/swerve_metrics/masqiller_tests/results/{os.path.basename(path)}.pre_domain_pending')
            tmp = path + '.domtmp'; open(tmp, 'w').write(n); shutil.copymode(path, tmp); os.replace(tmp, path)
            print(time.strftime('%H:%M:%S'), 'applied', path, subs, file=log, flush=True)
        else:
            print(time.strftime('%H:%M:%S'), 'no match (already done?)', path, file=log, flush=True)
        todo.remove(job)
    time.sleep(20)
print(time.strftime('%H:%M:%S'), 'DONE, left:', [j[0] for j in todo], file=log, flush=True)
