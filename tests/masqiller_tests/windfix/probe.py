"""windfix debug probe (11 Dec): which ApplyLinkWrench request moves masqiller, and do `gz model -p` and the
/world/<w>/pose/info stream agree?  Each variant: apply, wait 3 s sim, read pose, clear, wait 2 s sim."""
import math, os, re, subprocess, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gz_wrench import LinkWrench
from gz.msgs.entity_pb2 import Entity
from gz.msgs.entity_wrench_pb2 import EntityWrench
from gz.msgs.pose_v_pb2 import Pose_V
W = os.environ['WORLD']
ST = {}; lock = threading.Lock()
def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            with lock: ST.update(x=p.position.x, y=p.position.y, z=p.position.z, roll=math.degrees(roll))
def cli():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=math.degrees(r))
def stream():
    with lock: return dict(ST)
out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-l', 'base_footprint'], capture_output=True, text=True, timeout=30).stdout
lid = int(re.search(r'Link \[(\d+)\]', out).group(1))
print('base_footprint link id', lid, flush=True)
wr = LinkWrench(W); print('connected after', round(wr.connect_s, 2), 's', flush=True)
wr.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
t0 = time.time()
while not ST and time.time() - t0 < 30: time.sleep(0.1)
def fmt(a, b):
    return f"dy {1e3*(b['y']-a['y']):.2f} mm, dz {1e3*(b['z']-a['z']):.2f} mm, roll {a['roll']:.3f}->{b['roll']:.3f} deg"
def variant(label, ent, fy=0.0, fz=0.0, oneshot=False):
    a, sa = cli(), stream()
    m = EntityWrench(); m.entity.CopyFrom(ent); m.wrench.force.y = fy; m.wrench.force.z = fz
    if not oneshot:
        wr.pub_set.publish(m)
    else:
        p = wr.node.advertise(f'/world/{W}/wrench', EntityWrench); t = time.time()
        while not p.has_connections() and time.time() - t < 30: time.sleep(0.05)
        time.sleep(0.5)
        for _ in range(200): p.publish(m); time.sleep(0.005)
    wr._wait_sim(3.0); b, sb = cli(), stream()
    wr.pub_clr.publish(ent); wr._wait_sim(2.0); c = cli()
    print(f'{label}: CLI {fmt(a, b)} | STREAM {fmt(sa, sb)} | after clear roll {c["roll"]:.3f}', flush=True)
L = lambda n: Entity(name=n, type=Entity.LINK)
variant('name LINK fy83', L('masqiller::base_footprint'), fy=83.2)
variant('id LINK fy83', Entity(id=lid, type=Entity.LINK), fy=83.2)
variant('name MODEL fy83', Entity(name='masqiller', type=Entity.MODEL), fy=83.2)
variant('name LINK fz+80', L('masqiller::base_footprint'), fz=80.0)
variant('wheel LINK fy40', L('masqiller::front_left_wheel'), fy=40.0)
variant('oneshot name LINK fy400 x200', L('masqiller::base_footprint'), fy=400.0, oneshot=True)
wr.clear()
print('PROBE_DONE', flush=True)
