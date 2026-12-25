#!/usr/bin/env python3
"""Record labelled MP4 clips of the scripted baseline and the trained RL policies in the MuJoCo fast sim (25 Dec 2026).

Runs in the masq_rl venv (mujoco); frames are piped to encode_frames_cv2.py under /usr/bin/python3 (cv2 + FFMPEG).
Episodes are exactly the eval episodes of final_eval_mt.py: tasks_env.MultiTaskEnv(n, seed, randomize=True,
motor_class 555-weighted, auto_reset=False, fixed=[task]), env.reset(seed), policy input [obs_t, obs_t-1, a_t-1].
visual=True only adds the CAD meshes (no mass, no collision): the physics and the outcome are the same as without.

  search: python record_rl_videos.py search --task steps --ctrl baseline --seeds 0-9 [--yos]
  render: python record_rl_videos.py render --task steps --ctrl ~/rl_runs/gpu/best_policy.npz --seed 3 --out x.mp4 [--yos]
--yos: n = 2 and env 1 is shown (eval rule: odd env slots of slope / side / steps run on a real Yosemite ground patch).
Inclines without --yos are tilted gravity on a flat floor: the frame is rotated so the true 'down' is down in the video.
"""
import argparse
import hashlib
import json
import math
import os
import struct
import subprocess
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')
for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np                                            # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tasks_env as T                                         # noqa: E402
import masq_mj as M                                           # noqa: E402

ENC = os.path.join(HERE, 'encode_frames_cv2.py')
MOTOR_NAME = {'m555': '555 motor', 'm330': '330rpm motor', 'm107enc': '107rpm motor'}
CORNER_NAME = ('front-left', 'front-right', 'rear-left', 'rear-right')
CAM = {'stuck': (135, -35, 1.9), 'ditch': (125, -18, 1.9), 'steps': (125, -20, 1.9), 'slope': (90, -8, 2.2),
       'side': (0, -8, 2.0), 'narrow': (150, -30, 2.0), 'slip': (150, -25, 2.2), 'omni': (150, -30, 2.2)}


def md5(path):
    return hashlib.md5(open(path, 'rb').read()).hexdigest()


def make_ctrl(ctrl, env, obs):
    if ctrl == 'baseline':
        bl = T.Baseline(env); return lambda o: bl(o)
    P = M.NpzPolicy(os.path.expanduser(ctrl)); assert P.od == 2 * T.OBS_DIM + T.ACT_DIM, 'obs contract mismatch'
    st = {'prev': obs.copy(), 'a': np.zeros((env.N, T.ACT_DIM))}

    def pol(o):
        a = P(np.concatenate([o, st['prev'], st['a']], 1)); st['prev'] = o; st['a'] = a
        return a
    return pol


def scenario(env, i, task):
    """human-readable description of env i's episode (after reset)"""
    hard = float(env.hard[i]); yos = bool(env.on_yos[i]); txt = []
    if yos:
        k = int(env.yos_k[i]); txt.append('Yosemite ground patch #%d (%s, %.1f deg grade)' % (k, T.YOS['cls'][k], T.YOS['grade'][k]))
    if task == 'stuck':
        txt.append('%s wheel in a %.0f mm %s' % (CORNER_NAME[int(env.corner[i])], 1000 * env.depth[i],
                                                  'soft pocket' if env.depth[i] < 0.0251 else 'pothole'))
    elif task == 'ditch':
        txt.append('ditch %.0f mm wide, %.0f mm deep' % (1000 * env.ditch_w[i], 1000 * env.depth[i]))
    elif task == 'slope' and not yos:
        txt.append('%.1f deg uphill grade' % (3 + 22 * hard))
    elif task == 'side' and not yos:
        g = env.sim.ghat[i]; txt.append('%.1f deg side slope' % math.degrees(math.asin(min(1.0, abs(g[1])))))
    elif task == 'steps' and not yos:
        b = env.boxes[i]; used = b[:, 4] > -8
        kerb = any(abs(b[k, 3] - 4.0) < 1e-6 and b[k, 4] > 0 for k in range(1, T.NBOX) if used[k])
        h = max(b[k, 4] for k in range(T.NBOX) if used[k])
        txt.append(('kerb %.0f mm high' % (1000 * h)) if kerb else ('%d rocks up to %.0f mm' % (int(used.sum()) - 1, 1000 * h)))
    return ', '.join(txt)


def run(task, ctrl, seed, yos=False, frame_cb=None, n=1, idx=0):
    if yos: n, idx = max(n, 2), (idx if idx % 2 == 1 else 1)
    motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]
    env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task],
                         visual=frame_cb is not None)
    obs = env.reset(seed=seed)
    if yos: assert env.on_yos[idx], 'env slot %d is not on a Yosemite patch' % idx
    pol = make_ctrl(ctrl, env, obs)
    info0 = dict(task=task, seed=seed, n=n, idx=idx, yos=yos, motor=T.MOTOR_CLASSES[int(env.motor_id[idx])], scenario=scenario(env, idx, task),
                 hard=round(float(env.hard[idx]), 3), max_t=float(T.MAX_T[task]))
    if frame_cb is not None:
        frame_cb('start', env, idx, info0)
        s = env.sim; tick = s._tick

        def tick_cb():
            tick(); frame_cb('tick', env, idx, None)
        s._tick = tick_cb
    res = 'timeout'; tend = None
    for _ in range(int(T.MAX_T[task] / env.control_dt) + 3):
        obs, r, d, info = env.step(pol(obs))
        if d[idx]:
            res = 'success' if info['success'][idx] else 'tipped' if info['tipped'][idx] else 'timeout'
            tend = float(env.sim.t[idx]); break
    if tend is None: tend = float(env.sim.t[idx])
    info0.update(outcome=res, time_s=round(tend, 2), final_x=round(float(env.sim.pos[idx, 0]), 3))
    if frame_cb is not None: frame_cb('end', env, idx, info0)
    return info0


class Recorder:
    def __init__(self, out, ctrl_label, ctrl_line, task, speed, W=960, H=540, fps=25, title_col=(80, 200, 255)):
        self.out, self.W, self.H, self.fps, self.speed = out, W, H, fps, speed
        self.ctrl_label, self.ctrl_line, self.task, self.col = ctrl_label, ctrl_line, task, title_col
        self.next_t = 0.0; self.nframes = 0; self.r = None

    def __call__(self, ev, env, i, info):
        import mujoco
        if ev == 'start':
            self.info = info; m = env.sim.models[i]
            tilt = (not info['yos']) and self.task in ('slope', 'side')
            self.RW, self.RH = (1152, 960) if tilt else (self.W, self.H)
            m.vis.global_.offwidth = max(self.RW, 1280); m.vis.global_.offheight = max(self.RH, 960)
            self.r = mujoco.Renderer(m, self.RH, self.RW)
            self.cam = cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam.trackbodyid = env.sim.b_base
            az, el, dist = CAM.get(self.task, (135, -20, 1.8))
            if self.task == 'stuck':     # camera behind the stuck corner, looking across the robot
                c = int(env.corner[i]); az = math.degrees(math.atan2(-T.SY[c], -T.SX[c]) + env.sim.yaw[i]) + 20.0
            if tilt: dist *= self.RH / float(self.H)     # the bigger render is cropped: keep the same framing
            cam.azimuth, cam.elevation, cam.distance = az, el, dist
            self.rot = 0.0
            if tilt:   # rotate the frame so the projected gravity points straight down
                g = env.sim.ghat[i]; a, e = math.radians(az), math.radians(el)
                f = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
                u = np.array([-math.sin(e) * math.cos(a), -math.sin(e) * math.sin(a), math.cos(e)]); rr = np.cross(f, u)
                self.rot = -90.0 - math.degrees(math.atan2(float(g @ u), float(g @ rr)))
            self.p = subprocess.Popen(['/usr/bin/python3', ENC, self.out, str(self.W), str(self.H), str(self.fps)],
                                      stdin=subprocess.PIPE)
            self._frame(env, i, 'running', None)
            self.next_t = self.speed / self.fps
        elif ev == 'tick':
            if env.sim.t[i] + 1e-6 >= self.next_t:
                self.next_t += self.speed / self.fps; self._frame(env, i, 'running', None)
        elif ev == 'end':
            o = info['outcome']; col = (60, 230, 60) if o == 'success' else (60, 60, 255)
            ban = {'success': 'SUCCESS at %.1f s' % info['time_s'], 'tipped': 'FAIL: tipped / fell at %.1f s' % info['time_s'],
                   'timeout': 'FAIL: time limit %.0f s reached' % info['max_t']}[o]
            for _ in range(int(2.5 * self.fps)):
                self._frame(env, i, o.upper(), (ban, col), redraw=False)
            self.p.stdin.close(); self.p.wait(); self.r.close()

    def _frame(self, env, i, status, banner, redraw=True):
        import mujoco
        if redraw or not hasattr(self, 'img'):
            self.r.update_scene(env.sim.datas[i], self.cam)
            if self.task != 'stuck':                       # goal marker: green post at the goal point
                gx, gy = env.goal[i, 0], env.goal[i, 1]
                gz = float(env.heights(np.full((env.N, 1), gx), np.full((env.N, 1), gy))[i, 0])
                scn = self.r.scene
                if scn.ngeom < scn.maxgeom:
                    mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([0.03, 0.2, 0.0]),
                                        np.array([gx, gy, max(gz, -0.3) + 0.2]), np.eye(3).ravel(),
                                        np.array([0.1, 0.9, 0.2, 0.8], np.float32)); scn.ngeom += 1
            self.img = self.r.render()
        t = float(env.sim.t[i]); inf = self.info
        scol = (220, 220, 220) if status == 'running' else ((60, 230, 60) if status == 'SUCCESS' else (60, 60, 255))
        lines = [['%s  |  %s' % (self.ctrl_label, T.TASK_LABEL.get(self.task, self.task)), self.col],
                 ['this run: %s' % inf['scenario'], (235, 235, 235)],
                 [self.ctrl_line, (235, 235, 235)],
                 ['seed %d | %s | sim t = %5.2f s / %.0f s | playback %.2gx | %s'
                  % (inf['seed'], MOTOR_NAME.get(inf['motor'], inf['motor']), t, inf['max_t'], self.speed, status), scol]]
        foot = 'MuJoCo fast sim (RL training sim, not Gazebo)'
        if self.rot: foot = 'MuJoCo fast sim (not Gazebo) | incline = tilted gravity; frame turned %.0f deg so down is down' % self.rot
        elif inf['yos']: foot += ' | real Yosemite terrain patch'
        if self.task != 'stuck': foot += ' | green post = goal'
        ov = json.dumps(dict(lines=lines, footer=foot, banner=banner, rot=self.rot, shape=[self.RH, self.RW])).encode()
        self.p.stdin.write(struct.pack('<I', len(ov)) + ov + struct.pack('<I', self.img.nbytes) + self.img.tobytes())
        self.nframes += 1


def pick_speed(T_s):
    for sp in (0.25, 0.5, 0.75, 1.0, 1.5, 2.0):          # slowest playback that keeps the clip under ~30 s
        if T_s / sp <= 16.0 or (sp >= 0.75 and T_s / sp <= 27.5): return sp
    return 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['search', 'render'])
    ap.add_argument('--task', required=True); ap.add_argument('--ctrl', default='baseline')
    ap.add_argument('--seeds', default='0-7'); ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--yos', action='store_true'); ap.add_argument('--out')
    ap.add_argument('--n', type=int, default=1); ap.add_argument('--idx', type=int, default=0)
    ap.add_argument('--label', default=None); ap.add_argument('--line', default=None)
    ap.add_argument('--speed', type=float, default=None); ap.add_argument('--expect_t', type=float, default=None)
    a = ap.parse_args()
    if a.mode == 'search':
        lo, hi = (int(x) for x in a.seeds.split('-'))
        for sd in range(lo, hi + 1):
            print(json.dumps(dict(run(a.task, a.ctrl, sd, a.yos, n=a.n, idx=a.idx), ctrl=a.ctrl)), flush=True)
        return
    speed = a.speed or pick_speed(a.expect_t or T.MAX_T[a.task])
    rl = a.ctrl != 'baseline'
    label = a.label or ('RL POLICY' if rl else 'SCRIPTED BASELINE')
    short = os.path.expanduser(a.ctrl).replace(os.path.expanduser('~/swerve_metrics/'), '').replace(os.path.expanduser('~/'), '~/')
    line = a.line or ('controller: PPO policy %s (md5 %s)' % (short, md5(os.path.expanduser(a.ctrl))[:8]) if rl else
                      'controller: scripted baseline (tasks_env.Baseline; uses the true pose, not the sensors)')
    rec = Recorder(a.out, label, line, a.task, speed, title_col=(40, 170, 255) if rl else (255, 210, 80))
    info = run(a.task, a.ctrl, a.seed, a.yos, frame_cb=rec, n=a.n, idx=a.idx)
    info.update(label=T.TASK_LABEL.get(a.task, a.task) + (' - Yosemite terrain patch' if a.yos else ''),
                policy_short=short if rl else 'scripted', ctrl_line=line,
                ctrl=a.ctrl, file=os.path.basename(a.out), speed=speed, frames=rec.nframes,
                video_s=round(rec.nframes / rec.fps, 1), md5=md5(os.path.expanduser(a.ctrl)) if rl else '')
    json.dump(info, open(os.path.splitext(a.out)[0] + '.json', 'w'), indent=1)
    print(json.dumps(info), flush=True)


if __name__ == '__main__':
    main()
