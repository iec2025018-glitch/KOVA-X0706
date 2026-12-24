#!/usr/bin/env python3
"""rec_true.py <out.mp4>: true-speed video of the live view. Grabs the Gazebo window + the vision/sensor panel every 1/15 s of
SIM time, so playback shows the robot at its real speed however slowly the simulator runs. Ctrl-C / SIGINT closes the file."""
import sys, os
out = sys.argv[1]; sys.argv = ['win.py', 'none', '/dev/null', '-none-']
D = os.path.dirname(os.path.realpath(__file__)); src = open(D + '/win.py').read().split("if sys.argv[1] == 'place'")[0]; exec(src)  # noqa: S102  window helpers
import cv2, rclpy, signal
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
X.XGetImage.restype = C.POINTER(XImage); X.XGetImage.argtypes = [P, U, C.c_int, C.c_int, C.c_uint, C.c_uint, U, C.c_int]
X.XDestroyImage.argtypes = [C.POINTER(XImage)]
FPS = 15


def grab(part):
    w = WIN.get(part) or WIN.setdefault(part, client(part))
    if not w:
        return None
    W, H, _ = geo(w); im = X.XGetImage(d, w, 0, 0, W, H, 0xffffffff, 2)
    if not im:
        WIN.pop(part, None); return None
    i = im.contents; a = np.ctypeslib.as_array(C.cast(i.data, C.POINTER(C.c_ubyte)), (i.height, i.bpl)).reshape(i.height, -1, 4)[:, :i.width, :3].copy()
    libc.free(i.data); i.data = None; X.XFree(im)
    return a


WIN = {}; libc = C.CDLL(None); libc.free.argtypes = [P]; X.XFree.argtypes = [P]
rclpy.init(); n = Node('rec_true'); st = dict(next=None, t0=None, n=0, vw=None)


def on_clock(m):
    t = m.clock.sec + 1e-9 * m.clock.nanosec
    if st['next'] is None:
        st['next'] = st['t0'] = t
    if t < st['next']:
        return
    g, p = grab('Gazebo Sim'), grab('Masqiller: vision')
    if g is None or p is None:
        return
    g = g[50:, :] if g.shape[0] > 100 else g
    k = 1120 / g.shape[1]; g = cv2.resize(g, (1120, int(g.shape[0] * k) // 2 * 2)); p = cv2.resize(p, (1120, 560))
    if st['vw'] is None:
        st['size'] = g.shape[0]; st['vw'] = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (1120, g.shape[0] + 560))
    if g.shape[0] != st['size']:
        g = cv2.resize(g, (1120, st['size']))
    cv2.putText(g, f'real speed   t {t - st["t0"]:5.1f} s', (820, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 40, 40), 2, cv2.LINE_AA)
    f = np.vstack([g, p])
    while st['next'] <= t:                                    # a late grab repeats the frame, so the time scale stays true
        st['vw'].write(f); st['n'] += 1; st['next'] += 1 / FPS


n.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
if st['vw']:
    st['vw'].release()
print('frames', st['n'])
