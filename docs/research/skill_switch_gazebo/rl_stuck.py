# Gazebo stuck-wheel test of an RL stuck_escape policy: drive into the pit until the StuckDetector fires, hand over to
# rl_skill_runner; success = sw_trials.deck_ok (all wheels out, level) for 1 s. env NPZ, TAG; pits P30/P45/P60 x 3.
import json, math, os, random, subprocess, sys, time
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/stuck_wheel'))
import rclpy
import sw_trials as sw
from std_msgs.msg import String, Float64MultiArray
sk = json.dumps({'stuck_escape': {'npz': os.environ['NPZ']}})
run = subprocess.Popen(['ros2', 'run', 'masqiller_reconfig', 'rl_skill_runner.py', '--ros-args', '-p', 'use_sim_time:=true', '-p', f"skills_json:='{sk}'"],
                       stdout=open(f'runner_{os.environ["TAG"]}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(); rig = sw.Rig(); st = [None]
req = rig.create_publisher(String, '/rl_skill/request', 10); lift = rig.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
rig.create_subscription(String, '/rl_skill/status', lambda m: st.__setitem__(0, json.loads(m.data)), 10)
w0 = time.time()
while (rig.now() < 1 or rig.pose is None or not rig.js or req.get_subscription_count() == 0) and time.time() - w0 < 120: rclpy.spin_once(rig, timeout_sec=0.1)
rnd = random.Random(11); res = []
for course in ('P60', 'P80'):
    ly = sw.COURSES[course]['y']
    for k in range(8):
        x, y = -0.05 + rnd.uniform(-0.01, 0.01), ly + rnd.uniform(-0.01, 0.01)
        for _ in range(2):
            rig.set_pose(x, y, 0.17, 0.0); rig.spin_for(2.0, lambda _: (rig.cmd(), lift.publish(Float64MultiArray(data=[0.04] * 4))))
        st[0] = None; det = sw.se.StuckDetector(); t0 = rig.now(); found = None
        while rig.now() - t0 < 14 and not found:
            rig.spin_for(0.05); p = rig.pose; r, pi, yaw = p['rpy']; rig.cmd(0.12, 0, -sw.se.wrap(yaw))
            found = det.update(rig.now(), (0.12, 0.0), (p['x'], p['y']), yaw, r, pi, rig.js)
        for _ in range(5): rig.cmd(); rig.spin_for(0.1)
        row = dict(pit=course, trial=k, trapped=bool(found))
        if found:
            req.publish(String(data=json.dumps({'skill': 'stuck_escape', 'params': {}}))); ts = rig.now(); ok_t = None; out = None
            while rig.now() - ts < 30:
                rig.spin_for(0.1); wh = rig.wheels()
                ok = wh is not None and sw.deck_ok(course, wh, rig.pose['rpy'])
                ok_t = (ok_t or rig.now()) if ok else None
                if ok_t and rig.now() - ok_t >= 1.0: break
                s = st[0]
                if s and s.get('skill') == 'stuck_escape' and s.get('state') in ('succeeded', 'failed') and rig.now() - ts > 0.6:
                    out = f"{s['state']}: {s.get('reason')}"; rig.spin_for(1.5); wh = rig.wheels(); ok_t = 0 if sw.deck_ok(course, wh, rig.pose['rpy']) else None; break
            req.publish(String(data=json.dumps({'cancel': True}))); rig.spin_for(1.0)
            row.update(escaped=ok_t is not None, time_s=round(rig.now() - ts, 1), skill=out)
        res.append(row); print('RESULT ' + json.dumps(row), flush=True)
print('REPORT ' + json.dumps({c: f"{sum(bool(r.get('escaped')) for r in res if r['pit'] == c)}/{sum(r['trapped'] for r in res if r['pit'] == c)}" for c in ('P60', 'P80')}))
os.killpg(run.pid, 2)
