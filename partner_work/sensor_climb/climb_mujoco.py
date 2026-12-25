#!/usr/bin/env python3
"""Runs climb_core.Climber in MuJoCo with simulated sensors. climb_mujoco.py <kit> <out dir> <kerb mm> <robots> <seed> [steps] [params.json] [tag]
Sensor errors per robot: camera mount +-0.5 deg, depth noise 0.4 % of range squared + 1 % scale, 5 % dropped pixels, encoder scale +-5 %, IMU tilt bias 1 deg
(1 sigma), gyro bias 0.06 deg/s before zeroing, lift reading 1 mm. Start: 1.05 to 1.25 m away, up to 11 deg off square. 555 motor class."""
import csv, json, math, os, sys
kit, out, HMM, NR, SEED = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]); NS = int((sys.argv[6:7] or ['1'])[0]); HERE = os.path.dirname(os.path.abspath(__file__))
PF = sys.argv[7] if len(sys.argv) > 7 and sys.argv[7] else f'{HERE}/params.json'; TAG = sys.argv[8] if len(sys.argv) > 8 else 'sensor'; LIFT = float(os.environ.get('LIFT_MM', 80)) / 1000; LV = float(os.environ.get('LIFT_SPEED', 12)) / 1000      # LIFT_MM=160 LIFT_SPEED=20: the long-lift design in ../long_lift_cad
os.environ['HOME'] = kit; os.nice(12); sys.path[:0] = [os.path.join(kit, 'fastsim', 'mujoco'), HERE]
import numpy as np, mujoco, tasks_env as T, climb_core as C, masq_mj as M
H = HMM / 1000; T.YOS_TASKS = {}; TREAD = 1.3
def params(h):
    J = json.load(open(PF)); ks = sorted(int(k) for k in J if k.isdigit()); k = min(ks, key=lambda q: (abs(q - h * 1000), q)); return np.array(J[str(k)])
class Steps(T.MultiTaskEnv):
    def _setup_steps(self, i, hard, mu):
        x0 = 1.05 + .2 * np.random.default_rng(1000 * SEED + i).random(); self._floor(i, x0=-3, x1=x0)
        for q in range(NS): self._box(i, 1 + q, x0 + q * TREAD, x0 + (q + 1) * TREAD if q + 1 < NS else 7., -4., 4., H * (q + 1), zbot=-.2, col='kerb')
        self.goal[i] = (9, 0, 0)
def cam_pose():
    u = M.MP.Urdf(M.mj_urdf_text()); F = u.fk(M.MP.config_q(0., 0., 0., 0.)); A = np.linalg.inv(F['base_footprint']) @ F['camera_link']; return A[:3, :3], A[:3, 3]
U, V = np.meshgrid(np.linspace(-1, 1, 72), np.linspace(-1, 1, 54)); f = math.tan(1.5184 / 2); RAY = np.c_[np.ones(U.size), -U.ravel() * f, -V.ravel() * f * .75]; RN = np.linalg.norm(RAY, axis=1); RAY /= RN[:, None]
def depth(e, i, Rm, tm, rng, scale):
    """simulated depth camera: rays against the ground boxes (MuJoCo's own ray cast misses boxes resized at run time)"""
    d = e.sim.datas[i]; b = e.sim.b_base; Rb = d.xmat[b].reshape(3, 3); o = d.xpos[b] + Rb @ tm; W = RAY @ (Rb @ Rm).T; W = np.where(np.abs(W) < 1e-9, 1e-9, W); dist = np.full(len(W), np.inf)
    for x0, x1, y0, y1, zt in e.boxes[i][e.boxes[i, :, 4] > -5]:
        a, c = (np.array([x0, y0, -1.]) - o) / W, (np.array([x1, y1, zt]) - o) / W; lo, hi = np.minimum(a, c).max(1), np.maximum(a, c).min(1); dist = np.where((hi >= lo) & (lo > 0), np.minimum(dist, lo), dist)
    z = dist / RN; z = np.where(np.isfinite(z) & (z > .2) & (z < 8), z, np.nan) * scale; z = z + rng.normal(0, 1, len(z)) * .004 * z ** 2; z[rng.random(len(z)) < .05] = np.nan; return RAY * (z * RN)[:, None]
def pictures(s, Q, x0, folder):
    import struct, zlib
    m, d = s.models[0], mujoco.MjData(s.models[0]); m.vis.global_.offwidth, m.vis.global_.offheight = 640, 480; g = mujoco.Renderer(m, 480, 640); c = mujoco.MjvCamera(); c.lookat[:] = (x0, 0, .16); c.distance, c.azimuth, c.elevation = 1.35, 72, -10; o = mujoco.MjvOption(); o.geomgroup[:] = 1; g.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
    for k in range(m.ngeom):
        if m.geom_bodyid[k] in s.b_wheel: m.geom_rgba[k] = (.95, .45, .1, 1)
        elif m.geom_bodyid[k] > 0: m.geom_rgba[k] = (.35, .5, .75, .55)
    os.makedirs(folder, exist_ok=True); ch = lambda t, b: struct.pack('>I', len(b)) + t + b + struct.pack('>I', zlib.crc32(t + b))
    for n, t, q in Q:
        d.qpos[:] = q; mujoco.mj_forward(m, d); c.lookat[0] = d.xpos[s.b_base][0]; g.update_scene(d, c, o); g.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0; im = g.render(); raw = b''.join(b'\0' + r.tobytes() for r in im)
        open(f'{folder}/{n}.png', 'wb').write(b'\x89PNG\r\n\x1a\n' + ch(b'IHDR', struct.pack('>IIBBBBB', 640, 480, 8, 2, 0, 0, 0)) + ch(b'IDAT', zlib.compress(raw, 9)) + ch(b'IEND', b'')); print(n, round(t, 1))
def main():
    e = Steps(NR, seed=SEED, randomize=True, motor_class='m555', auto_reset=False, fixed=['steps']); s = e.sim; Rc, tc = cam_pose(); tgt = np.full((NR, 4), .04)
    if LIFT > .081:
        s.rp['lift_hi'] = LIFT; s.lift_rate = LV; add = .10 + 1.2 * (LIFT - .08)                       # kg per corner: longer screw, rails and leg (from the CAD)
        for m in s.models:
            for a in s.a_lift: m.actuator_ctrlrange[a] = (0, LIFT); j = m.actuator_trnid[a, 0]; m.jnt_range[j] = (0, LIFT); m.body_mass[m.jnt_bodyid[j]] += add
        s.set_lift = lambda h: s.lift_t.__setitem__(slice(None), np.clip(tgt, 0, LIFT))
    BD = json.loads(os.environ.get('BODY', '{}'))                                # other bodies for ../body_design: {"r": wheel radius, "wb": wheelbase}
    if BD:
        q, dx = BD['r'] / s.r, BD['wb'] / 2 - s.Lh; jb = lambda m, c: m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, c + '_lift_joint')]
        for m in s.models:
            for g in range(m.ngeom):
                if m.geom_bodyid[g] in s.b_wheel and m.geom_contype[g] > 0: m.geom_size[g, 0] *= q; m.geom_rbound[g] = math.hypot(*m.geom_size[g, :2]) * 1.01; m.geom_aabb[g, 3:] = m.geom_rbound[g]
            for b in s.b_wheel: m.body_mass[b] *= q ** 2; m.body_inertia[b] *= q ** 4
            for j, c in enumerate(M.C): m.body_pos[jb(m, c), 0] += dx if j < 2 else -dx
            for k in range(m.nsite):
                if m.site_bodyid[k] in s.b_wheel: m.site_size[k, 0] = BD['r'] + .012
        s.r = BD['r']; s.Lh = BD['wb'] / 2
    e.reset(seed=SEED)
    rg = [np.random.default_rng([SEED, i, 5]) for i in range(NR)]; mount = [C.rot(*np.radians(r.uniform(-.5, .5, 2))) for r in rg]; ds = [1 + r.normal(0, .01) for r in rg]; gb = [r.normal(0, .001) for r in rg]; p = params(H); TU = json.loads(os.environ.get('TUNE', '{}'))
    if 'W' in TU: p[12] = TU['W']
    if 'yaw' in TU: p[13] = TU['yaw']
    if 'ov' in TU: p[14] = TU['ov']
    R = [C.Climber(p, r=s.r, Lh=s.Lh, Th0=s.Th0, cam=(Rc, tc), steps=NS, seed=i, lift_max=LIFT) for i in range(NR)]; cmd = np.zeros((NR, T.ACT_DIM)); tend = np.zeros(NR); peak = np.zeros(NR); err = {}; k = 0
    for r in R: r.lean = tuple(TU.get('lean', r.lean))
    SNAP, snap = os.environ.get('SNAP'), dict(last=None, q=[])                       # SNAP=<dir>: pictures of robot 0 at every change of phase (needs MUJOCO_GL=egl)
    while s.t[0] < 480 * NS and not all(r.res for r in R):
        nz = e.rng.normal(0, 1, (NR, 16)); peak = np.where([not r.res for r in R], np.maximum(peak, e._tilt()), peak); st = np.zeros((NR, 4)); sp = np.zeros((NR, 4)); L = np.zeros((NR, 4)); Wd = np.zeros(NR)
        for i, r in enumerate(R):
            if r.res and tend[i]: st[i], L[i], Wd[i] = s.delta[i], r.L, r.W; continue
            q = dict(steer=s.delta[i] + .003 * nz[i, :4], w=s.w[i] * e.odo_scale[i], lift=s.lift[i] + .001 * nz[i, 4:8], susp=s.susp[i] + .0005 * nz[i, 8:12], width=s.width[i], roll=s.roll[i] + e.imu_bias[i, 0] + .003 * nz[i, 12],
                     pitch=s.pitch[i] + e.imu_bias[i, 1] + .003 * nz[i, 13], gyro_z=s.sens[i, 6] + gb[i] + .002 * nz[i, 14], depth=None)
            if r.want_depth and k % 5 == 0: q['depth'] = depth(e, i, Rc @ mount[i], tc, rg[i], ds[i])
            c = r.step(float(s.t[i]), q); a, w = C.modules(c['vx'], c['vy'], c['wz'], s.width[i], s.Lh, s.Th0, s.r); st[i], sp[i], L[i], Wd[i] = a, w if c['drive'] else 0, c['lift'], c['width']
            if r.ph == 'turn' and i not in err: x0 = e.boxes[i, 1, 0]; err[i] = (r._front(0) - (s.xw[i, 0, 0] - x0), r.H - H)
            if r.res and not tend[i]: tend[i] = s.t[i]
            if SNAP and i == 0 and (r.ph, r.k) != snap['last']: snap['last'] = (r.ph, r.k); snap['q'].append((f'{len(snap["q"]):02d}_{r.ph}{r.k + 1}', float(s.t[0]), s.datas[0].qpos.copy()))
        cmd[:, :4] = st / (math.pi / 2); cmd[:, 4:8] = sp / 10; tgt[:] = L; cmd[:, 8:12] = (L - .04) / .04; cmd[:, 12:14] = ((Wd - .006) / .114)[:, None]; e.step(cmd); k += 1
    if SNAP: pictures(s, snap['q'], e.boxes[0, 1, 0], SNAP)
    res = np.array([r.res or 'time up' for r in R]); x = s.xw[..., 0].min(1); top = e.boxes[np.arange(NR), NS, 0]; true_ok = (x > top) & ((s.xw[..., 2].min(1) - s.r) > H * NS - .02); ok = (res == 'CLIMBED') & true_ok; u, c = np.unique([a if a == 'CLIMBED' or not r.fail_at else f'{a} ({r.fail_at})' for a, r in zip(res, R)], return_counts=True); E = np.array(list(err.values()) or [(np.nan, np.nan)])
    print(f'{TAG} {HMM:.0f} mm x{NS} seed {SEED}: really on top {ok.sum()}/{NR} (rover believes {(res=="CLIMBED").sum()}), median time {np.median(tend[ok]) if ok.any() else float("nan"):.0f} s | first-step distance error {np.abs(E[:,0]).mean()*1000:.0f} mm mean, height error {np.abs(E[:,1]).mean()*1000:.1f} mm |', dict(zip(u.tolist(), c.tolist())), flush=True)
    csv.writer(open(f'{out}/{TAG}_{HMM:.0f}x{NS}_s{SEED}.csv', 'w', newline='')).writerows([['episode', 'really_on_top', 'result', 'steps_done', 'retries', 'peak_tilt_deg', 'time_s', 'distance_error_m', 'height_error_m']] + [[i, int(ok[i]), res[i], R[i].done_steps, R[i].retried, round(float(np.degrees(peak[i])), 1), round(float(tend[i]), 1)] + [round(float(v), 4) for v in err.get(i, (np.nan, np.nan))] for i in range(NR)])
if __name__ == '__main__': main()
