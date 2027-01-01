"""Height-map feed for the RL skill tests, with a guard: a trial is void (test aborts) if the policy gets no scan.
MAP=1 (default) starts gt_odom.py + elevation_mapper; MAP=0 is the blind control (the policy sees an all-zero terrain)."""
import os, signal, subprocess, sys, time, atexit, json
HERE = os.path.dirname(os.path.realpath(__file__))
MAP = os.environ.get('MAP', '1') == '1'
# stale_s 1.5 (runner default 0.5): the sensor-enabled sim delivers the IMU late at times; same in MAP=1 and MAP=0
RUNNER_ARGS = ['-p', 'stale_s:=1.5'] + (['-p', 'filtered_odom_topic:=/odom_gt'] if MAP else [])
procs = {}
def _start(name, cmd):
    procs[name] = subprocess.Popen(cmd, stdout=open(f'{name}_{os.environ["TAG"]}.log', 'a'), stderr=subprocess.STDOUT, start_new_session=True)
def _stop(name):
    p = procs.pop(name, None)
    if p and p.poll() is None:
        try: os.killpg(p.pid, signal.SIGINT); p.wait(10)
        except Exception: os.killpg(p.pid, signal.SIGKILL)
atexit.register(lambda: [_stop(k) for k in list(procs)])
def start_map():
    """(re)start the mapper after a teleport: its height datum does not survive a jump."""
    if not MAP: return
    if 'gt' not in procs: _start('gt', [sys.executable, os.path.join(HERE, 'gt_odom.py')])
    _stop('mapper')
    sh = os.path.expanduser('~/ros2_ws/install/masqiller_navigation/share/masqiller_navigation/config/sensors.yaml')
    _start('mapper', ['ros2', 'run', 'masqiller_navigation', 'elevation_mapper.py', '--ros-args', '--params-file', sh,
                      '-p', 'use_sim_time:=true', '-p', 'odom_topic:=/odom_gt'])
count = dict(n=0, blind=0, maps=0)
def wait_ready(node, spin):
    """block until the (re)started mapper has published 8 non-empty maps; abort if it never does."""
    if not MAP: return
    from sensor_msgs.msg import PointCloud2
    got = []
    sub = node.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: got.append(m.width * m.height), 5)
    t0 = time.time()
    while sum(w > 100 for w in got) < 8 and time.time() - t0 < 240: spin(0.5)
    node.destroy_subscription(sub)
    ok = sum(w > 100 for w in got); count['maps'] += ok
    print(f'MAP ready: {ok} maps, {got[-1] if got else 0} cells, {time.time() - t0:.0f} s wall', flush=True)
    if ok < 8:
        print('REPORT ABORT the mapper published no usable height map', flush=True); sys.exit(4)
def check(status):
    """call with every /rl_skill/status dict of a running skill."""
    if not status or 'flags' not in status: return
    count['n'] += 1; count['blind'] += 'no_scan' in status['flags']
    if MAP and 'no_scan' in status['flags'] and status.get('elapsed', 0) < 1.0:
        print('REPORT ABORT no_scan: the policy got no height map ' + json.dumps(count), flush=True); sys.exit(4)
