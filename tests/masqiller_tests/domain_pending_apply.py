#!/usr/bin/env python3
"""Apply the 4 pending ROS-domain remaps (DOMAINS.md) once each script is no longer executing. Atomic, mode kept, backup."""
import os, re, shutil, time, glob
H = os.path.expanduser('~')
JOBS = [
 (f'{H}/swerve_metrics/masqiller_tests/stab101/harness.sh', [('ROS_DOMAIN_ID=101', 'ROS_DOMAIN_ID=21'), ('ROS_DOMAIN_ID 101', 'ROS_DOMAIN_ID 21')]),
 (f'{H}/swerve_metrics/research/load_balancing/sim/lb_harness.sh', [('${LB_DOMAIN:-108}', '${LB_DOMAIN:-29}')]),
 (f'{H}/swerve_metrics/research/reconfig_bt/harness2.sh', [('${RECONF_DOMAIN:-111}', '${RECONF_DOMAIN:-34}')]),
]
def running(path):
    """True if any bash has this script open (fd 255 = the script bash is executing) or names it in its cmdline."""
    rp = os.path.realpath(path)
    for p in glob.glob('/proc/[0-9]*'):
        try:
            for fd in os.listdir(p + '/fd'):
                t = os.readlink(f'{p}/fd/{fd}')
                if t == rp or t == rp + ' (deleted)': return True
        except OSError:
            continue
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
