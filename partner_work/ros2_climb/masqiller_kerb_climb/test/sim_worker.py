"""Runs SimRobot in the simulator's own Python; talks pickles over stdin/stdout to ros_fake_robot.py (ROS and MuJoCo need not share an environment)."""
import os, pickle, struct, sys
out = os.fdopen(os.dup(1), 'wb'); os.dup2(2, 1)               # keep stray prints out of the pipe
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_robot import SimRobot
def send(x): b = pickle.dumps(x, 4); out.write(struct.pack('<I', len(b)) + b); out.flush()
r = SimRobot(os.path.abspath(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])); i = sys.stdin.buffer; send((r.urdf, r.K))
while True:
    h = i.read(4)
    if len(h) < 4: break
    c, pic = pickle.loads(i.read(struct.unpack('<I', h)[0])); r.step(*c)
    send(dict(t=r.time(), joints=r.joints(), imu=r.imu(), depth=r.depth().tobytes() if pic else None, on_top=r.on_top(), tilt=r.tilt(), x=float(r.s.xw[0, :, 0].mean())))
