"""Shared helpers for the masqiller regression suite (regress/).

Every check script prints one line per measurement:
    REGRESS {"id": "<group.name>", "value": <number | str | bool | null>, "detail": "...", "unit": "...",
             "suggest": {"mode": ..., "tol": ..., "source": ...}}
compare.py collects these lines from the stage logs and judges them against baselines.yaml.
"suggest" is only used when a check has no baseline yet (it seeds the entry that --accept writes).
"""
import json
import math
import os
import re
import subprocess
import sys

HOME = os.path.expanduser('~')
TESTS = os.path.join(HOME, 'swerve_metrics', 'masqiller_tests')
REGRESS = os.path.join(TESTS, 'regress')
WS_SRC = os.path.join(HOME, 'ros2_ws', 'src')
DOMAIN = '100'


def emit(cid, value, detail='', unit='', **suggest):
    """Print one measurement line. value None = could not be measured (judged as a failure)."""
    if isinstance(value, float):
        if math.isnan(value) or math.isinf(value):
            value = None
        else:
            value = round(value, 6)
    rec = dict(id=cid, value=value, detail=str(detail)[:400], unit=unit)
    if suggest:
        rec['suggest'] = suggest
    print('REGRESS ' + json.dumps(rec), flush=True)


def guard_env(prefix='regress_'):
    """Sim scripts must only ever talk to their own ROS domain / gz partition."""
    dom = os.environ.get('ROS_DOMAIN_ID', '')
    part = os.environ.get('GZ_PARTITION', '')
    if dom != DOMAIN or not part.startswith(prefix):
        sys.exit(f'refusing to run: ROS_DOMAIN_ID={dom!r} GZ_PARTITION={part!r} (need {DOMAIN} / {prefix}*)')
    return dom, part


def gz_pose(name='masqiller', timeout=20):
    """[x, y, z, roll, pitch, yaw] of a model from `gz model -p` (same parsing as slope_test.py / wind.py)."""
    try:
        out = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return None
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return rows[-2] + rows[-1] if len(rows) >= 2 else None


def set_pose(world, x, y, z, roll=0.0, pitch=0.0, yaw=0.0, name='masqiller'):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}')
    try:
        out = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                              '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                             capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired:
        return False
    return 'true' in out.stdout


def count_in_file(path, patterns, max_bytes=None):
    """{pattern: count} of regex matches in a text file (first max_bytes only, if given)."""
    try:
        with open(path, 'rb') as f:
            data = f.read() if max_bytes is None else f.read(max_bytes)
    except OSError:
        return {p: None for p in patterns}
    txt = data.decode('utf-8', 'replace')
    return {p: len(re.findall(p, txt)) for p in patterns}


def run_script(argv, env=None, timeout=1200, cwd=None):
    """Run a reused test script; returns (rc, stdout+stderr text, REPORT dict or None)."""
    e = dict(os.environ)
    if env:
        e.update(env)
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, env=e, cwd=cwd)
        txt = p.stdout + p.stderr
        rc = p.returncode
    except subprocess.TimeoutExpired as ex:
        txt = (ex.stdout or b'').decode('utf-8', 'replace') if isinstance(ex.stdout, bytes) else (ex.stdout or '')
        rc = -999
    rep = None
    for line in txt.splitlines():
        if line.startswith('REPORT '):
            try:
                rep = json.loads(line[7:])
            except ValueError:
                pass
    return rc, txt, rep


def ours(pid, dom=None, part=None):
    """True if /proc/<pid>/environ has exactly our ROS_DOMAIN_ID and GZ_PARTITION."""
    dom = dom or os.environ.get('ROS_DOMAIN_ID')
    part = part or os.environ.get('GZ_PARTITION')
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return f'ROS_DOMAIN_ID={dom}'.encode() in env and f'GZ_PARTITION={part}'.encode() in env


def kill_group_checked(pgid, grace=8.0):
    """SIGINT, then SIGKILL, every process of process group pgid whose environ is ours (domain + partition)."""
    import signal
    import time
    pids = []
    for d in os.listdir('/proc'):
        if d.isdigit() and int(d) != os.getpid():
            try:
                if os.getpgid(int(d)) == pgid and ours(int(d)):
                    pids.append(int(d))
            except OSError:
                pass
    for p in pids:
        try:
            os.kill(p, signal.SIGINT)
        except OSError:
            pass
    end = time.time() + grace
    while time.time() < end and any(os.path.exists(f'/proc/{p}') for p in pids):
        time.sleep(0.3)
    for p in pids:
        if os.path.exists(f'/proc/{p}') and ours(p):
            try:
                os.kill(p, signal.SIGKILL)
            except OSError:
                pass
    return pids
