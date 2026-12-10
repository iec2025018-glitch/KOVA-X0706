#!/usr/bin/env python3
"""World-load check (yosemite_core in quick, rt_rubicon in full), run inside ../harness_yos.sh.
  loads      controllers active (the world came up and the robot spawned: harness_yos.sh got this far)
  settles    after 6 s sim at rest: base height change < 5 mm over 2 s sim, tilt reported
  sinking    with SITE set: ../yos_pen_test.py as is (wheel penetration into the collision mesh after rest / fwd /
             crab / spin / back; ground reference yospen/ground_<SITE>.npz)
  logs       world log: CustomMeshShape / "submesh will be ignored" (rock meshes without normals), process has died
Env: REGRESS_PREFIX (check id prefix, e.g. yos | rubicon), SITE (optional), TAG, WORLD, WPID (from the harness)."""
import json
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rlib import TESTS, count_in_file, emit, guard_env, gz_pose, run_script  # noqa: E402

guard_env()
P = os.environ.get('REGRESS_PREFIX', 'load')
signal.signal(signal.SIGALRM, lambda *a: (print('REGRESS ' + json.dumps(dict(id=f'{P}.stage_error', value='watchdog: 1800 s wall')),
                                                flush=True), os._exit(3)))
signal.alarm(1800)
import rclpy  # noqa: E402
from controller_manager_msgs.srv import ListControllers  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

TAG = os.environ.get('TAG', '')
LOGS = os.path.join(TESTS, 'logs')
rclpy.init()
n = Node('regress_load', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)


def hold(s):
    t0 = now()
    while now() - t0 < s:
        pub.publish(Twist())
        rclpy.spin_once(n, timeout_sec=0.02)


cli = n.create_client(ListControllers, '/controller_manager/list_controllers')
act = []
if cli.wait_for_service(timeout_sec=30):
    fut = cli.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=30)
    if fut.result():
        act = sorted(c.name for c in fut.result().controller if c.state == 'active')
emit(f'{P}.controllers_active', len(act), ', '.join(act) or 'list_controllers failed')
w0, s0 = time.time(), now()
hold(6.0)
a = gz_pose()
hold(2.0)
b = gz_pose()
emit(f'{P}.rtf_settle', (now() - s0) / (time.time() - w0), 'RTF while settling, no sensors (info)', mode='info')
if a and b:
    emit(f'{P}.settle_dz_mm', abs(b[2] - a[2]) * 1e3, 'base height change over 2 s sim after 6 s at rest', 'mm', mode='max', limit=5.0)
    emit(f'{P}.settle_tilt_deg', math.degrees(math.hypot(b[3], b[4])), 'roll/pitch magnitude at rest on the spawn', 'deg', tol=1.0)
    emit(f'{P}.settle_z_m', b[2], 'base_footprint z at rest (sinking / spawn height)', 'm', tol=0.01)
else:
    emit(f'{P}.settle_dz_mm', None, 'gz model pose failed')
if os.environ.get('SITE'):
    rc, txt, rep = run_script([sys.executable, os.path.join(TESTS, 'yos_pen_test.py')], timeout=1200)
    if rep:
        st = {s['after']: s for s in rep['stops']}
        emit(f'{P}.sink.rest_max_mm', max(st['rest']['pen_mm']), f"per wheel {st['rest']['pen_mm']} at {st['rest']['pos']} ({st['rest']['surf']})",
             'mm', tol=3.0)
        emit(f'{P}.sink.drive_max_mm', rep['max_mm'], 'max penetration after fwd / crab / spin / back stops', 'mm', tol=5.0)
        emit(f'{P}.sink.mean_mm', rep['mean_mm'], 'mean over all stops and wheels', 'mm', tol=3.0)
        emit(f'{P}.rtf_rest', rep['rtf_rest'], 'yos_pen_test RTF at rest, 20 s wall (info)', mode='info')
        emit(f'{P}.rtf_drive', rep['rtf_drive'], 'yos_pen_test RTF while driving (info)', mode='info')
        emit(f'{P}.server_mem_mb', rep['mem_end_mb'][0] if rep.get('mem_end_mb') else None, 'gz server RSS (info)', 'MB', mode='info')
    else:
        emit(f'{P}.sink.rest_max_mm', None, f'yos_pen_test.py rc {rc}: {txt[-300:]}')
pats = [r'CustomMeshShape', r'submesh will be ignored', r'process has died', r'Traceback']
wd = count_in_file(os.path.join(LOGS, f'world_{TAG}.log'), pats)
sp = count_in_file(os.path.join(LOGS, f'spawn_{TAG}.log'), pats)
emit(f'{P}.log.world_custommeshshape', wd[pats[0]], 'world log "CustomMeshShape" (meshes without normals)')
emit(f'{P}.log.world_submesh_ignored', wd[pats[1]], 'world log "submesh will be ignored"')
emit(f'{P}.log.process_died', (wd[pats[2]] or 0) + (sp[pats[2]] or 0), 'world + spawn logs, before shutdown')
emit(f'{P}.log.traceback', sp[pats[3]], 'spawn log, before shutdown')
os._exit(0)
