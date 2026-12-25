"""closed loop in MuJoCo with the obs built by the RUNNER's own ROS callbacks (on_imu / on_odom / on_js, rclpy stubbed)
+ MTObsV2.start()/integrate() exactly as rl_skill_runner.step: the Gazebo bridge path minus Gazebo."""
import sys, os, math, types
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco'))
SCRIPTS = sys.argv[3] if len(sys.argv) > 3 else os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts')
sys.path.insert(0, SCRIPTS)
# ---- rclpy / msg stubs
NS = types.SimpleNamespace
def mod(name, **kw):
    m = types.ModuleType(name); m.__dict__.update(kw); sys.modules[name] = m; return m
class _Any:
    def __init__(self, *a, **k): pass
mod('rclpy'); mod('rclpy.node', Node=_Any); mod('rclpy.executors', ExternalShutdownException=Exception)
mod('geometry_msgs'); mod('geometry_msgs.msg', Twist=_Any); mod('nav_msgs'); mod('nav_msgs.msg', Odometry=_Any)
mod('sensor_msgs'); mod('sensor_msgs.msg', BatteryState=_Any, Imu=_Any, JointState=_Any, PointCloud2=_Any)
mod('std_msgs'); mod('std_msgs.msg', Float64=_Any, Float64MultiArray=_Any, String=_Any)
import tasks_env as T, rl_skill_core as C, rl_skill_runner as RR
npz = os.path.expanduser(sys.argv[1]); mode = sys.argv[2]
N = 6; dt = 0.05
pol = C.Policy(npz)
env = T.MultiTaskEnv(n_envs=N, seed=11, randomize=True, fixed=['steps'] * N, auto_reset=False)
env.reset(seed=11); s = env.sim
clock = [0.0]
nodes = []
for i in range(N):
    n = NS(st=C.RobotState(), imu_gravity=True, acc_lp=np.zeros(2), t_filtered=-1e9, t=lambda: clock[0])
    n.mark = lambda k, n=n: n.st.stamp.__setitem__(k, clock[0]); nodes.append(n)
def feed(i):
    n = nodes[i]; q = s.qpos[i, 3:7]          # MuJoCo wxyz -> ROS xyzw
    quat = NS(x=q[1], y=q[2], z=q[3], w=q[0])
    if mode == 'swap_quat':                   # the classic bug: wxyz read as xyzw
        quat = NS(x=q[0], y=q[1], z=q[2], w=q[3])
    g = s.sens[i, 4:7]; od = env._odom()[i]
    if mode == 'flip_yaw':                    # a yaw-sign bridge bug: CW reported as CCW
        g = g * np.array([1, 1, -1]); od = od * np.array([1, -1, -1])
    imu = NS(orientation=quat, angular_velocity=NS(x=g[0], y=g[1], z=g[2]), linear_acceleration=NS(x=0.0, y=0.0, z=9.81))
    RR.RLSkillRunner.on_imu(n, imu)
    yaw = s.yaw[i]; odq = NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    if mode == 'flip_yaw': odq.z = -odq.z
    odom = NS(twist=NS(twist=NS(linear=NS(x=od[0], y=od[1]), angular=NS(z=od[2]))),
              pose=NS(pose=NS(orientation=odq, position=NS(x=s.pos[i, 0], y=s.pos[i, 1] * (-1 if mode == 'flip_yaw' else 1)))))
    RR.RLSkillRunner.on_odom(n, odom, False)
    names = [c + j for j in ('_steer_joint', '_wheel_joint', '_lift_joint') for c in C.CORNERS] + ['width_left_joint', 'width_right_joint']
    st_ = s.delta[i] * (-1 if mode == 'flip_yaw' else 1)
    pos = list(st_) + [0.0] * 4 + list(s.lift[i]) + list(s.width[i]); vel = [0.0] * 4 + list(s.w[i]) + [0.0] * 6
    RR.RLSkillRunner.on_js(n, NS(name=names, position=pos, velocity=vel))
    n.st.i_motor = env.i_hold[i].copy(); n.st.vbat = float(s.vbat[i, 0])
def scan_fn_for(i):
    def f(pts):
        st = nodes[i].st; c, sn = math.cos(st.yaw), math.sin(st.yaw)
        px = st.odom_xy[0] + c * pts[:, 0] - sn * pts[:, 1]; py = st.odom_xy[1] + sn * pts[:, 0] + c * pts[:, 1]
        if mode == 'flip_yaw': py = -py
        P = len(px); A = np.zeros((N, P)); B = np.zeros((N, P)); A[i] = px; B[i] = py
        return env.heights(A, B)[i]
    return f
spec = dict(C.SKILLS['steps_cross']); obs_b = []; stacks = []
for i in range(N):
    feed(i); b = C.MTObsV2(spec, {'axis_yaw': float(nodes[i].st.yaw)}, scan_fn=scan_fn_for(i))   # the BT's request
    b.start(nodes[i].st, axis_yaw=float(nodes[i].st.yaw)); obs_b.append(b); stacks.append(C.Stack(14))
alive = np.ones(N, bool); res = ['run'] * N; a_last = np.zeros((N, 14)); yacc = np.zeros(N); yl = s.yaw.copy()
for k in range(int(30 / dt) + 2):
    acts = np.zeros((N, 14))
    for i in range(N):
        if not alive[i]: continue
        if k > 0: feed(i); obs_b[i].integrate(nodes[i].st, dt)
        o = obs_b[i].obs_t(nodes[i].st, k * dt)
        r_, why = obs_b[i].outcome()
        if r_: res[i] = 'succ(runner)'; alive[i] = False; continue
        x = stacks[i].first(o) if k == 0 else stacks[i].step(o, a_last[i])
        acts[i] = pol(x)
    a_last = acts.copy(); clock[0] += dt
    if mode == 'flip_yaw': acts[:, 0:4] *= -1          # the same bug on the command side (steer sign)
    _, _, d, info = env.step(acts)
    dy = np.arctan2(np.sin(s.yaw - yl), np.cos(s.yaw - yl)); yl = s.yaw.copy(); yacc += dy * alive
    for i in np.flatnonzero(d & alive):
        res[i] = 'succ' if info['success'][i] else 'tip' if info['tipped'][i] else 'timeout'
    alive &= ~d
    if k % 20 == 0 and k <= 120: print(f' t {k*dt:.1f} true yaw0 {yacc[0]:+.2f} runner yaw_rel0 {obs_b[0].yaw_rel:+.2f} x0 {obs_b[0].pos[0]:.2f} w0 {np.round(acts[0,4:8],2).tolist()}')
    if not alive.any(): break
print(mode, 'results', res, 'net true yaw', np.round(yacc, 2).tolist(), 'runner x', [round(float(b.pos[0]), 2) for b in obs_b])
