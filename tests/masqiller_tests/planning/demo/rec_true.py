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
FPS = int(os.environ.get('REC_FPS', 10)); SCALE = float(os.environ.get('REC_SCALE', 0.75))   # smaller files (GitHub warns at 50 MB)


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
    e = grab('Masqiller: shortcoming now')
    if e is None:
        e = grab('Masqiller: feature now')
    if e is not None:                                          # Gazebo | explain window on top, the panel below (padded)
        g = np.hstack([cv2.resize(g, (960, 470)), cv2.resize(e, (960, 470))])
        q = np.zeros((560, 1920, 3), np.uint8); q[:, 400:1520] = cv2.resize(p, (1120, 560)); p = q
        f = np.vstack([g, p]); f = cv2.resize(f, (int(1920 * SCALE * 0.75) // 2 * 2, int(1030 * SCALE * 0.75) // 2 * 2), interpolation=cv2.INTER_AREA)
        if st['vw'] is None:
            st['vw'] = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (f.shape[1], f.shape[0]))
        cv2.putText(f, f'real speed  t {t - st["t0"]:5.1f} s', (f.shape[1] - 230, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        while st['next'] <= t:
            st['vw'].write(f); st['n'] += 1; st['next'] += 1 / FPS
        return
    k = 1120 / g.shape[1]; g = cv2.resize(g, (1120, int(g.shape[0] * k) // 2 * 2)); p = cv2.resize(p, (1120, 560))
    if st['vw'] is None:
        st['size'] = g.shape[0]; h0 = g.shape[0] + 560; st['vw'] = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (int(1120 * SCALE) // 2 * 2, int(h0 * SCALE) // 2 * 2) if SCALE != 1.0 else (1120, h0))
    if g.shape[0] != st['size']:
        g = cv2.resize(g, (1120, st['size']))
    cv2.putText(g, f'real speed   t {t - st["t0"]:5.1f} s', (820, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 40, 40), 2, cv2.LINE_AA)
    f = np.vstack([g, p])
    if SCALE != 1.0:
        f = cv2.resize(f, (int(f.shape[1] * SCALE) // 2 * 2, int(f.shape[0] * SCALE) // 2 * 2), interpolation=cv2.INTER_AREA)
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
