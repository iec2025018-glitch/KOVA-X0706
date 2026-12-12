"""Shared helpers for the masqiller navigation tests (run inside harness.sh, ROS_DOMAIN_ID 88)."""
import math
import os
import re
import signal
import subprocess
import time

DOM = os.environ.get('ROS_DOMAIN_ID', '')
PD = os.environ.get('PLAN_DOMAIN', '88')   # 12 Dec (rt gates): harness.sh PLAN_DOMAIN campaigns (DOMAINS.md); unset = 88 as before
assert DOM == PD, f'ROS_DOMAIN_ID {DOM} != {PD}'
assert os.environ.get('GZ_PARTITION', '').startswith('plan'), 'GZ_PARTITION must start with plan'
HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(HERE, 'logs')
os.makedirs(LOGS, exist_ok=True)
TAG = os.environ.get('TAG', 'nav')


def gt():
    """Gazebo ground truth of the model frame: dict x, y, z, roll, pitch, yaw."""
    # 12 Dec: `gz model -p` occasionally returns no pose (transient gz transport miss) -> IndexError killed 2 gates
    # at goal 10; retry up to 5 times before failing (same result when the first call works)
    for attempt in range(5):
        out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout
        nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        if len(nums) >= 2:
            break
        time.sleep(1.0)
    else:
        raise RuntimeError(f'gz model -p gave no pose after 5 tries: {out[-200:]!r}')
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# ---------------------------------------------------------------- process control (PID + domain checked)
def _children(pid):
    kids = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                ppid = int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, IndexError, ValueError):
            continue
        if ppid == pid:
            kids.append(int(d))
    return kids


def _tree(pid):
    out, todo = [], [pid]
    while todo:
        p = todo.pop()
        out.append(p)
        todo += _children(p)
    return out


def _ours(pid):
    try:
        with open(f'/proc/{pid}/environ', 'rb') as f:
            env = f.read().split(b'\0')
        return (f'ROS_DOMAIN_ID={DOM}'.encode() in env and
                f'GZ_PARTITION={os.environ.get("GZ_PARTITION", "")}'.encode() in env)
    except OSError:
        return False


def start(cmd, name):
    """Start a command (list) in its own session; output to logs/<name>_<TAG>.log."""
    log = open(os.path.join(LOGS, f'{name}_{TAG}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def stop(p, grace=8.0):
    """SIGINT the process tree of p (each PID checked for our ROS domain), then SIGKILL survivors."""
    pids = [q for q in _tree(p.pid) if _ours(q)]
    for q in pids:
        try:
            os.kill(q, signal.SIGINT)
        except OSError:
            pass
    end = time.time() + grace
    while time.time() < end and any(os.path.exists(f'/proc/{q}') and _ours(q) for q in pids):
        time.sleep(0.3)
        try:
            p.poll()
        except Exception:
            pass
    for q in pids + [q for q in _tree(p.pid) if _ours(q)]:
        if os.path.exists(f'/proc/{q}') and _ours(q):
            try:
                os.kill(q, signal.SIGKILL)
            except OSError:
                pass
    try:
        p.wait(timeout=3)
    except Exception:
        pass
    p._log.close()
