# Gazebo ditch test of an RL ditch_cross policy through the real rl_skill_runner + swerve_driver passthrough.
# env NPZ, TAG; lanes D80 (y=0, 80 mm) and D150 (y=3, 150 mm), ditch starts x=0.60. Success = rear wheels past far edge.
import json, math, os, re, subprocess, time, random
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
W = 'ditch_cross'
def gz_pose():
    o = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout
    n = [list(map(float, l.strip(' []').split())) for l in o.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return n[-2] + n[-1] if len(n) >= 2 else (time.sleep(1), gz_pose())[1]
def teleport(x, y):
    subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                    '--req', f'name: "masqiller" position {{x: {x} y: {y} z: 0.17}} orientation {{w: 1}}'], capture_output=True)
sk = json.dumps({'ditch_cross': {'npz': os.environ['NPZ']}})
run = subprocess.Popen(['ros2', 'run', 'masqiller_reconfig', 'rl_skill_runner.py', '--ros-args', '-p', 'use_sim_time:=true', '-p', f"skills_json:='{sk}'"],
                       stdout=open(f'runner_{os.environ["TAG"]}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(); n = rclpy.create_node('rl_ditch', parameter_overrides=[Parameter('use_sim_time', value=True)])
req = n.create_publisher(String, '/rl_skill/request', 10); st = [None]
n.create_subscription(String, '/rl_skill/status', lambda m: st.__setitem__(0, json.loads(m.data)), 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def spin(dt):
    t0 = now(); w0 = time.time()
    while now() - t0 < dt and time.time() - w0 < 20 * dt + 30: rclpy.spin_once(n, timeout_sec=0.05)
end = time.time() + 60
while (now() == 0 or req.get_subscription_count() == 0) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
rnd = random.Random(7); res = []
for lane, y, w in (('D80', 0.0, 0.08), ('D150', 3.0, 0.15)):
    for k in range(3):
        teleport(-0.05 + rnd.uniform(-0.05, 0.05), y + rnd.uniform(-0.05, 0.05)); st[0] = None; spin(4)
        req.publish(String(data=json.dumps({'skill': 'ditch_cross', 'params': {}}))); t0 = now(); out = None; xmax = -9; tilt = 0
        while now() - t0 < 35:
            spin(0.5); p = gz_pose(); xmax = max(xmax, p[0]); tilt = max(tilt, abs(p[3]), abs(p[4]))
            s = st[0]
            if s and s.get('skill') == 'ditch_cross' and s.get('state') in ('succeeded', 'failed') and now() - t0 > 0.6:
                out = f"{s['state']}: {s.get('reason')}"; break
        req.publish(String(data=json.dumps({'cancel': True}))); spin(2); p = gz_pose(); xmax = max(xmax, p[0])
        ok = p[0] - 0.14 > 0.60 + w and abs(p[3]) < 0.3 and abs(p[4]) < 0.3
        r = dict(lane=lane, trial=k, crossed=ok, final_x=round(p[0], 2), x_max=round(xmax, 2), tilt_deg=round(math.degrees(tilt), 1), skill=out)
        res.append(r); print('RESULT ' + json.dumps(r), flush=True)
print('REPORT ' + json.dumps({l: f"{sum(r['crossed'] for r in res if r['lane'] == l)}/3" for l in ('D80', 'D150')}))
os.killpg(run.pid, 2)
