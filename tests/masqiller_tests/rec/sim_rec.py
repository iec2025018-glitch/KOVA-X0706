#!/usr/bin/python3
"""sim_rec.py: headless MP4 recorder for a running gz sim (25 Dec). No GUI, no screen grab, no ROS.

Reads the two camera sensors rec_world.py added to the world copy, straight from gz-transport (same GZ_PARTITION /
GZ_IP as the sim), and writes one H.264 MP4 (cv2 4.10 FFMPEG, 'avc1'):
  main  = /rec/follow (camera moved behind/above the robot with /world/<w>/set_pose, smoothed)
  inset = /rec/fixed  (world-fixed camera aimed at the section), bottom right
  text  = run tag, sim time, lane u (from the lap driver trace), live RTF (/world/<w>/stats), status file line
Pacing on SIM time: one video frame per camera frame (update_rate 10 Hz sim) at 10 fps playback, so the video plays
at real (sim) speed whatever the RTF; a gap in the camera stamps is filled by repeating the last frame.
Stop: SIGINT / SIGTERM (or --max-sim sim seconds) -> 2 s end card with the final status line, file closed, then
<out>.json stats. Files > --max-mb are re-encoded smaller (640x360, then 5 fps).
Usage: sim_rec.py --world W --out video.mp4 [--tag T] [--robot masqiller] [--trace reconf_trace.csv] [--status f]
"""
import argparse, json, math, os, signal, sys, threading, time, collections
import numpy as np, cv2
from gz.transport import Node
from gz.msgs.image_pb2 import Image
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.world_stats_pb2 import WorldStatistics

ap = argparse.ArgumentParser()
ap.add_argument('--world', required=True); ap.add_argument('--out', required=True); ap.add_argument('--tag', default='')
ap.add_argument('--robot', default='masqiller'); ap.add_argument('--trace'); ap.add_argument('--status')
ap.add_argument('--fps', type=float, default=10.0); ap.add_argument('--max-sim', type=float, default=900.0)
ap.add_argument('--max-mb', type=float, default=38.0); ap.add_argument('--no-follow', action='store_true')
ap.add_argument('--offset', default='-2.0,-0.7,1.0', help='follow cam offset in the robot yaw frame (back, left, up) m')
ap.add_argument('--wait', type=float, default=120.0, help='wall s to wait for the first camera frame')
a = ap.parse_args()
DT = 1.0 / a.fps
stop = threading.Event()
signal.signal(signal.SIGINT, lambda *_: stop.set()); signal.signal(signal.SIGTERM, lambda *_: stop.set())
log = lambda *m: print(time.strftime('%T'), 'sim_rec:', *m, flush=True)
noise = {'n': 0}


def _stderr_filter():
    """gz-transport prints 'NodeShare::RecvSrvResponse(): Error removing request handler' for every set_pose reply that
    lands after the Python request() returned (harmless race in the binding). Count it instead of filling the log."""
    r, w = os.pipe(); os.dup2(w, 2); os.close(w)
    def pump():
        with os.fdopen(r, 'r', errors='ignore') as f:
            for ln in f:
                if 'Error removing request handler' in ln:
                    noise['n'] += 1
                else:
                    sys.stdout.write(ln); sys.stdout.flush()
    threading.Thread(target=pump, daemon=True).start()


_stderr_filter()

lock = threading.Lock()
qmain = collections.deque(maxlen=400)       # (stamp, bgr)
last = {'fixed': None, 'robot': None, 'rtf': None, 'sim': None}
rtf_hist = []


def to_bgr(m):
    if m.width == 0 or len(m.data) < m.width * m.height * 3:
        return None
    a_ = np.frombuffer(m.data, np.uint8)
    step = m.step or m.width * 3
    a_ = a_[:step * m.height].reshape(m.height, step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return cv2.cvtColor(a_, cv2.COLOR_RGB2BGR)


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nsec * 1e-9


def on_follow(m):
    f = to_bgr(m)
    if f is not None:
        with lock:
            qmain.append((stamp(m), f))


def on_fixed(m):
    f = to_bgr(m)
    if f is not None:
        with lock:
            last['fixed'] = (stamp(m), f)


def on_pose(m):
    for p in m.pose:
        if p.name == a.robot:
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            last['robot'] = (p.position.x, p.position.y, p.position.z, yaw)
            return


def on_stats(m):
    last['rtf'] = m.real_time_factor
    last['sim'] = m.sim_time.sec + m.sim_time.nsec * 1e-9
    rtf_hist.append(m.real_time_factor)
    if len(rtf_hist) > 100000:
        del rtf_hist[:50000]


node = Node()
W = a.world
main_topic = '/rec/fixed' if a.no_follow else '/rec/follow'
node.subscribe(Image, main_topic, on_follow)
if not a.no_follow:
    node.subscribe(Image, '/rec/fixed', on_fixed)
    node.subscribe(Pose_V, f'/world/{W}/dynamic_pose/info', on_pose)
node.subscribe(WorldStatistics, f'/world/{W}/stats', on_stats)


def follower():
    """Moves rec_cam_follow behind/above the robot (~15 Hz wall). Low-pass on position and yaw: no shake on rocks."""
    bx, by, bz = (float(s) for s in a.offset.split(',')); cp = None; cyaw = None; fails = 0
    global n_pose_ok, n_pose_fail
    while not stop.is_set():
        time.sleep(0.066)
        r = last['robot']
        if r is None:
            continue
        x, y, z, yaw = r
        if cyaw is None:
            cyaw = yaw
        cyaw += math.atan2(math.sin(yaw - cyaw), math.cos(yaw - cyaw)) * 0.12
        c, s = math.cos(cyaw), math.sin(cyaw)
        tgt = np.array([x + bx * c - by * s, y + bx * s + by * c, z + bz])
        cp = tgt if cp is None else cp + (tgt - cp) * 0.25
        dx, dy, dz = x - cp[0], y - cp[1], (z + 0.05) - cp[2]
        pitch = math.atan2(-dz, math.hypot(dx, dy)); cyw = math.atan2(dy, dx)
        cr, sr = math.cos(pitch / 2), math.sin(pitch / 2); cyh, syh = math.cos(cyw / 2), math.sin(cyw / 2)
        req = Pose(); req.name = 'rec_cam_follow'
        req.position.x, req.position.y, req.position.z = (float(v) for v in cp)
        req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = cr * cyh, -sr * syh, sr * cyh, cr * syh
        try:
            ok, rep = node.request(f'/world/{W}/set_pose', req, Pose, Boolean, 200)
            fails = 0 if ok else fails + 1
            n_pose_ok += bool(ok); n_pose_fail += not ok
        except Exception as e:      # never let the camera kill the recording
            fails += 1; n_pose_fail += 1
        if fails == 50:
            log('warning: set_pose keeps failing (follow camera frozen)')


n_pose_ok = n_pose_fail = 0
if not a.no_follow:
    threading.Thread(target=follower, daemon=True).start()


def read_u():
    if not a.trace:
        return None
    try:
        with open(a.trace, 'rb') as f:
            f.seek(0, 2); n = f.tell(); f.seek(max(0, n - 600))
            ln = f.read().decode(errors='ignore').strip().splitlines()[-1].split(',')
        return float(ln[2])
    except Exception:
        return None


def read_status():
    try:
        return open(a.status).read().strip().splitlines()[-1][:90] if a.status else ''
    except Exception:
        return ''


def text(img, s, org, sc=0.6, col=(255, 255, 255), th=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)


def status_col(st):
    s = st.upper()
    return (80, 230, 80) if 'PASS' in s and 'FAIL' not in s else (80, 80, 255) if 'FAIL' in s else (255, 255, 255)


info = {'u': None, 'st': '', 't_read': 0.0}


def compose(f, t, card=False):
    img = f.copy(); H, Wd = img.shape[:2]
    fx = last['fixed']
    if fx is not None and not a.no_follow:
        ins = fx[1]; ih, iw = ins.shape[:2]
        if iw > Wd * 0.45:
            ins = cv2.resize(ins, (int(Wd * 0.4), int(Wd * 0.4 * ih / iw))); ih, iw = ins.shape[:2]
        y0, x0 = H - ih - 8, Wd - iw - 8
        cv2.rectangle(img, (x0 - 2, y0 - 2), (x0 + iw + 1, y0 + ih + 1), (255, 255, 255), 2)
        img[y0:y0 + ih, x0:x0 + iw] = ins
        text(img, 'section view', (x0 + 4, y0 + 16), 0.45)
    if time.time() - info['t_read'] > 0.5:
        info['u'], info['st'], info['t_read'] = read_u(), read_status(), time.time()
    cv2.rectangle(img, (0, 0), (Wd, 30), (0, 0, 0), -1)
    u = info['u']; r = last['rtf']
    text(img, f"{a.tag}   sim t {t:7.1f} s" + (f"   u {u:5.2f} m" if u is not None else '') +
         (f"   RTF {r:.2f}" if r is not None else ''), (8, 21), 0.6)
    st = info['st']
    if st:
        if card:
            cv2.rectangle(img, (0, H // 2 - 40), (Wd, H // 2 + 40), (0, 0, 0), -1)
            sc = 1.0                    # shrink until the verdict line fits the frame width
            while sc > 0.45 and cv2.getTextSize(st, cv2.FONT_HERSHEY_SIMPLEX, sc, 2)[0][0] > Wd - 40:
                sc -= 0.05
            text(img, st, (20, H // 2 + 12), sc, status_col(st), 2)
        else:
            text(img, st, (8, 56), 0.6, status_col(st))
    return img


log(f'world {W}, main {main_topic}, out {a.out}')
t0w = time.time()
while not stop.is_set() and not qmain and time.time() - t0w < a.wait:
    time.sleep(0.2)
if not qmain:
    log(f'error: no frame on {main_topic} after {time.time() - t0w:.0f} s (cameras not in the world?)'); sys.exit(1)
with lock:
    s0, f0 = qmain[0]
Hh, Ww = f0.shape[:2]
tmp = a.out + '.part.mp4'
wr = cv2.VideoWriter(tmp, cv2.CAP_FFMPEG, cv2.VideoWriter_fourcc(*'avc1'), a.fps, (Ww, Hh))
if not wr.isOpened():
    log('error: cv2 VideoWriter (avc1) did not open'); sys.exit(1)
n_frames = n_fill = n_drop = 0; prev_t = None; prev_img = prev_f = None; first_t = s0; w_first = time.time()
last_t = s0
while True:
    with lock:
        item = qmain.popleft() if qmain else None
    if item is None:
        if stop.is_set():
            break
        time.sleep(0.01); continue
    t, f = item
    if prev_t is not None and t <= prev_t + 1e-6:
        n_drop += 1; continue
    if f.shape[:2] != (Hh, Ww):
        f = cv2.resize(f, (Ww, Hh))
    if prev_t is not None:
        gap = int(round((t - prev_t) / DT)) - 1
        for _ in range(min(max(gap, 0), 100)):
            wr.write(prev_img); n_fill += 1; n_frames += 1
    img = compose(f, t); wr.write(img); n_frames += 1
    prev_t, prev_img, prev_f, last_t = t, img, f, t
    if t - first_t >= a.max_sim:
        log(f'max-sim {a.max_sim} s reached: recording stopped'); break
w_last = time.time()
info['t_read'] = 0
if prev_img is not None:                    # end card: last camera frame + the final status line, 2 s
    time.sleep(0.6)                         # the harness writes PASS/FAIL just before it stops us
    info['u'], info['st'], info['t_read'] = read_u(), read_status(), time.time()
    card = compose(prev_f, last_t, card=True)
    for _ in range(int(2 * a.fps)):
        wr.write(card); n_frames += 1
wr.release()


def reencode(src, dst, scale, step):
    c = cv2.VideoCapture(src); fps = a.fps / step; ww = hh = None; out = None; i = 0
    while True:
        ok, fr = c.read()
        if not ok:
            break
        if i % step == 0:
            if scale != 1.0:
                fr = cv2.resize(fr, (int(fr.shape[1] * scale) // 2 * 2, int(fr.shape[0] * scale) // 2 * 2), interpolation=cv2.INTER_AREA)
            if out is None:
                out = cv2.VideoWriter(dst, cv2.CAP_FFMPEG, cv2.VideoWriter_fourcc(*'avc1'), fps, (fr.shape[1], fr.shape[0]))
            out.write(fr)
        i += 1
    c.release(); out and out.release()


mb = os.path.getsize(tmp) / 1e6; note = ''
for scale, step in ((640 / Ww, 1), (640 / Ww, 2), (480 / Ww, 2)):
    if mb <= a.max_mb:
        break
    log(f'{mb:.1f} MB > {a.max_mb} MB: re-encode scale {scale:.2f} every {step} frame(s)')
    reencode(a.out + '.part.mp4', a.out + '.re.mp4', scale, step)
    os.replace(a.out + '.re.mp4', tmp); mb = os.path.getsize(tmp) / 1e6; note = f'reencoded scale {scale:.2f} step {step}'
os.replace(tmp, a.out)
sim_span = last_t - first_t; wall_span = max(w_last - w_first, 1e-3)
rh = [r for r in rtf_hist if r > 0]
st = dict(out=a.out, tag=a.tag, frames=n_frames, filled=n_fill, dropped=n_drop, size_mb=round(mb, 2), size=[Ww, Hh],
          fps=a.fps, sim_s=round(sim_span, 2), wall_s=round(wall_span, 1), rtf_frames=round(sim_span / wall_span, 3),
          rtf_stats_mean=round(float(np.mean(rh)), 3) if rh else None, status=read_status(), note=note,
          set_pose_ok=n_pose_ok, set_pose_fail=n_pose_fail, gz_reply_race_msgs=noise['n'])
json.dump(st, open(a.out + '.json', 'w'), indent=1)
log('done', json.dumps(st))
