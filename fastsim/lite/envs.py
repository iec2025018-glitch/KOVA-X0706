#!/usr/bin/env python3
"""Gym-like vectorised RL environments on masqiller lite (no gymnasium dependency).

    env = SlopeClimbEnv(n_envs=256, randomize=True, seed=0)
    obs = env.reset()                                  # (N, obs_dim) float32
    obs, reward, done, info = env.step(actions)        # actions (N, 3) in [-1, 1]
    # done envs are reset automatically; info['final_obs'][i] holds the last obs of env i when done[i]

Action (default 'twist'): normalised body twist (vx, vy, wz) -> 0.5 m/s, 0.5 m/s, 2.0 rad/s through the real
swerve driver (accel ramp, steering slew / gate, 15 rad/s cap), like /cmd_vel. action_mode='modules' gives 8
values: 4 steering angles (x pi/2) and 4 wheel speeds (x 15 rad/s), straight to the module controllers.

Common observation (18, BASE_OBS): body velocity (3), roll, pitch, steering angles (4), wheel speeds / 15 (4),
battery V / 12.6, tip margin, mean |slip|, lift / 0.08, width / 0.108 ... followed by the task part.

Tasks
  GoalEnv          drive to a random goal 1-3 m away on flat ground (optionally bumpy heightfield) and stop there.
  SlopeClimbEnv    climb a wide board (3-12 deg, random grip). With the real 330 rpm motors the steep boards
                   cannot be climbed straight (stall at ~4-8 deg): the policy has to traverse / zig-zag.
  SlipRecoveryEnv  start with a lateral / yaw disturbance on a wet-grass patch; get back on the line y = 0,
                   heading +x at 0.3 m/s, without spinning the wheels.
Domain randomisation (randomize=True): payload 0-3 kg, grip preset + mu x0.8-1.2, gearbox efficiency x0.8-1.2,
battery SoC 0.55-1.0, action latency 0-2 control steps, observation noise.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from masq_lite import MasqLite                                       # noqa: E402
from terrain import Flat, SlopeBoard, HeightField, MuPatches          # noqa: E402


BASE_OBS = 18


class Box:
    def __init__(self, low, high, shape):
        self.low = np.full(shape, low, np.float32); self.high = np.full(shape, high, np.float32); self.shape = shape
    def sample(self, rng, n):
        return rng.uniform(self.low, self.high, (n,) + self.shape).astype(np.float32)


class MasqEnv:
    VMAX, WMAX = 0.5, 2.0
    task_obs_dim = 0

    def __init__(self, n_envs=1, control_dt=0.05, physics_dt=0.01, surface='asphalt', variant=None, driver=None,
                 terrain=None, randomize=False, seed=0, max_time=20.0, action_mode='twist', passes=1, auto_reset=True,
                 load_filter_tau=0.0):
        self.N = n_envs; self.rng = np.random.default_rng(seed); self.randomize = randomize
        self.substeps = max(1, int(round(control_dt / physics_dt))); self.control_dt = self.substeps * physics_dt
        self.max_time = max_time; self.action_mode = action_mode; self.auto_reset = auto_reset
        self.surface0 = surface
        self.sim = MasqLite(n_envs, dt=physics_dt, terrain=terrain or self._make_terrain(), surface=surface,
                            variant=variant, driver=driver, passes=passes, load_filter_tau=load_filter_tau, seed=seed)
        na = 3 if action_mode == 'twist' else 8
        self.action_space = Box(-1.0, 1.0, (na,))
        self.observation_space = Box(-np.inf, np.inf, (BASE_OBS + self.task_obs_dim,))
        self.delay = np.zeros(n_envs, int); self.abuf = np.zeros((3, n_envs, na)); self.obs_noise = 0.0
        self.ep_ret = np.zeros(n_envs); self.ep_len = np.zeros(n_envs, int)

    # -------------------------------------------------------------------------------- to override
    def _make_terrain(self):
        return Flat()
    def _task_reset(self, m):
        pass
    def _task_obs(self):
        return np.zeros((self.N, 0))
    def _task_reward(self):
        """-> reward (N,), success (N,) bool, failure (N,) bool"""
        raise NotImplementedError

    # -------------------------------------------------------------------------------- API
    def seed(self, s):
        self.rng = np.random.default_rng(s)

    def reset(self, seed=None):
        if seed is not None: self.seed(seed)
        self._reset(np.ones(self.N, bool)); return self._obs()

    def _reset(self, m):
        s = self.sim; n = int(m.sum())
        if self.randomize:
            presets = ['asphalt', 'packed_dirt', 'grass', 'gravel', 'wet_concrete', 'granite']
            pick = [presets[i] for i in self.rng.integers(0, len(presets), self.N)]
            surf = [dict(s.presets[p]) for p in pick]
            for d in surf: d['mu'] *= self.rng.uniform(0.8, 1.2)
            s.set_surface(surf, mask=m)
            s.payload[m, 0] = self.rng.uniform(0, 3.0, n); s.m = s.m_robot + s.payload
            s.Izz = s.rp['inertia'][2, 2] + s.payload * 0.05 ** 2
            s.eta_scale[m, 0] = self.rng.uniform(0.8, 1.2, n)
            self.delay[m] = self.rng.integers(0, 3, n); self.obs_noise = 0.01
            soc = np.where(m, self.rng.uniform(0.55, 1.0, self.N), s.soc[:, 0])
        else:
            soc = None
        s.reset(mask=m, soc=soc)
        self.abuf[:, m] = 0.0; self.ep_ret[m] = 0; self.ep_len[m] = 0
        self._task_reset(m)

    def _apply(self, a):
        a = np.clip(np.asarray(a, float), -1, 1)
        self.abuf = np.roll(self.abuf, 1, axis=0); self.abuf[0] = a
        a = self.abuf[self.delay, np.arange(self.N)]
        if self.action_mode == 'twist':
            self.sim.set_twist(a[:, 0] * self.VMAX, a[:, 1] * self.VMAX, a[:, 2] * self.WMAX)
        else:
            self.sim.set_modules(a[:, :4] * math.pi / 2, a[:, 4:] * 15.0)
        return a

    def step(self, actions):
        a = self._apply(actions)
        e0 = self.sim.energy_j.copy()
        self.sim.step(self.substeps)
        self.d_energy = self.sim.energy_j - e0; self.last_action = a
        rew, succ, fail = self._task_reward()
        rew = np.where(self.sim.tipped, rew - 10.0, rew)
        timeout = self.sim.t >= self.max_time
        done = succ | fail | self.sim.tipped | timeout
        self.ep_ret += rew; self.ep_len += 1
        obs = self._obs()
        info = dict(success=succ, tipped=self.sim.tipped.copy(), timeout=timeout & ~(succ | fail), energy_j=self.sim.energy_j.copy(),
                    episode_return=self.ep_ret.copy(), episode_length=self.ep_len.copy())
        if self.auto_reset and done.any():
            info['final_obs'] = obs.copy(); self._reset(done); obs = self._obs()
        return obs, rew.astype(np.float32), done, info

    def _obs(self):
        s = self.sim
        base = np.concatenate([s.V, s.roll[:, None], s.pitch[:, None], s.delta, s.w / 15.0, s.vbat / 12.6,
                               s.margin_tip[:, None], np.abs(s.slip).mean(1, keepdims=True),
                               s.lift.mean(1, keepdims=True) / 0.08, s.width.mean(1, keepdims=True) / 0.108], 1)
        o = np.concatenate([base, self._task_obs()], 1)
        if self.obs_noise: o = o + self.rng.normal(0, self.obs_noise, o.shape)
        return o.astype(np.float32)

    def _body(self, dxw, dyw):
        c, s = np.cos(self.sim.yaw), np.sin(self.sim.yaw)
        return c * dxw + s * dyw, -s * dxw + c * dyw


class GoalEnv(MasqEnv):
    """Drive to a goal 1-3 m away (random direction) and stop within 0.1 m. bumpy=True: random 0-4 cm heightfield."""
    task_obs_dim = 5

    def __init__(self, n_envs=1, bumpy=False, **kw):
        self.bumpy = bumpy; super().__init__(n_envs, **kw)
        self.goal = np.zeros((n_envs, 2)); self.prev_d = np.zeros(n_envs)

    def _make_terrain(self):
        if not self.bumpy: return Flat()
        rng = np.random.default_rng(1); z = rng.uniform(0, 0.04, (81, 81))
        z = (z + np.roll(z, 1, 0) + np.roll(z, 1, 1) + np.roll(z, -1, 0) + np.roll(z, -1, 1)) / 5
        return HeightField(z, size_x=16.0, size_y=16.0)

    def _task_reset(self, m):
        n = int(m.sum()); r = self.rng.uniform(1.0, 3.0, n); a = self.rng.uniform(-math.pi, math.pi, n)
        self.goal[m, 0] = self.sim.pos[m, 0] + r * np.cos(a); self.goal[m, 1] = self.sim.pos[m, 1] + r * np.sin(a)
        self.sim.yaw[m] = self.rng.uniform(-math.pi, math.pi, n)
        self.prev_d[m] = np.hypot(*(self.goal[m] - self.sim.pos[m]).T)

    def _task_obs(self):
        dx, dy = self._body(self.goal[:, 0] - self.sim.pos[:, 0], self.goal[:, 1] - self.sim.pos[:, 1])
        d = np.hypot(dx, dy)
        return np.stack([dx, dy, d, np.cos(self.sim.yaw), np.sin(self.sim.yaw)], 1)

    def _task_reward(self):
        d = np.hypot(*(self.goal - self.sim.pos).T)
        rew = 10.0 * (self.prev_d - d) - 0.002 * self.d_energy - 0.01; self.prev_d = d
        succ = (d < 0.10) & (np.hypot(self.sim.V[:, 0], self.sim.V[:, 1]) < 0.05)
        return rew + 10.0 * succ, succ, np.zeros(self.N, bool)


class SlopeClimbEnv(MasqEnv):
    """Climb a 4 m wide, 3 m long board at 3-12 deg (per env) from 1 m before its foot; success = centre 2.5 m up.
    Reward: height gained (x 50), small energy and slip penalties."""
    task_obs_dim = 4

    def __init__(self, n_envs=1, deg=(3.0, 12.0), **kw):
        self.deg = deg; self.N = n_envs
        self.angle = np.radians(np.random.default_rng(kw.get('seed', 0)).uniform(*deg, n_envs))
        super().__init__(n_envs, max_time=kw.pop('max_time', 40.0), **kw)
        self.prev_h = np.zeros(n_envs)

    def _make_terrain(self):
        self.board = SlopeBoard(self.angle, x0=1.0, length=3.0, half_width=2.0); return self.board

    def _task_reset(self, m):
        n = int(m.sum())
        self.angle[m] = np.radians(self.rng.uniform(*self.deg, n)); self.sim.terrain.angle = self.angle
        self.sim.terrain.bind(self.N)
        self.sim.reset(mask=m, x=0.0, y=self.rng.uniform(-0.3, 0.3, self.N), yaw=self.rng.uniform(-0.3, 0.3, self.N),
                       soc=self.sim.soc[:, 0])
        self.prev_h[m] = self._height()[m]

    def _height(self):
        return np.clip(self.sim.pos[:, 0] - 1.0, 0, None) * np.tan(self.angle)

    def _task_obs(self):
        return np.stack([self.angle, self.sim.pos[:, 0] - 1.0, self.sim.pos[:, 1], self._height()], 1)

    def _task_reward(self):
        h = self._height(); rew = 50.0 * (h - self.prev_h) - 0.001 * self.d_energy - 0.05 * np.abs(self.sim.slip).mean(1)
        self.prev_h = h
        up = (self.sim.pos[:, 0] - 1.0) / np.cos(self.angle)
        succ = up >= 2.5; fail = (np.abs(self.sim.pos[:, 1]) > 1.9) | (up > 2.95)
        return rew + 10.0 * succ, succ, fail


class SlipRecoveryEnv(MasqEnv):
    """Wet-grass patch (mu 0.22) on asphalt. Start at 0.3-0.5 m/s with a lateral velocity and yaw-rate disturbance;
    goal: track y = 0, heading 0 at 0.3 m/s to x = 4 m. Reward: progress - lateral / heading error - wheel slip."""
    task_obs_dim = 4

    def _make_terrain(self):
        return MuPatches(Flat(), [(0.0, 2.5, -3.0, 3.0, 'wet_grass')], default='asphalt')

    def _task_reset(self, m):
        n = int(m.sum()); s = self.sim
        s.V[m, 0] = self.rng.uniform(0.3, 0.5, n); s.V[m, 1] = self.rng.uniform(-0.25, 0.25, n)
        s.V[m, 2] = self.rng.uniform(-1.5, 1.5, n); s.yaw[m] = self.rng.uniform(-0.5, 0.5, n)
        s.v_ramp[m, 0] = s.V[m, 0]; s.w[m] = (s.V[m, 0] / s.r)[:, None]
        self.prev_x = np.minimum(s.pos[:, 0], 4.0)

    def _task_obs(self):
        s = self.sim
        return np.stack([s.pos[:, 1], np.sin(s.yaw), np.cos(s.yaw), s.pos[:, 0]], 1)

    def _task_reward(self):
        # progress is capped at the x = 4 m goal line (24 Dec, RL): uncapped, driving on past x = 4 while staying off
        # the line (so the success test never ends the episode) paid 5 per m more than succeeding
        s = self.sim; xc = np.minimum(s.pos[:, 0], 4.0); dx = xc - self.prev_x; self.prev_x = xc
        rew = 5.0 * dx - 0.5 * np.abs(s.pos[:, 1]) * self.control_dt - 0.5 * np.abs(np.sin(s.yaw)) * self.control_dt \
            - 0.2 * np.clip(np.abs(s.slip).mean(1) - 0.1, 0, None)
        succ = (s.pos[:, 0] >= 4.0) & (np.abs(s.pos[:, 1]) < 0.15) & (np.abs(s.yaw) < 0.15)
        fail = np.abs(s.pos[:, 1]) > 2.0
        return rew + 10.0 * succ, succ, fail


def heuristic(env, obs):
    """Simple scripted policies (for smoke tests / baselines)."""
    if isinstance(env, GoalEnv):
        dx, dy = obs[:, 18], obs[:, 19]; d = np.maximum(obs[:, 20], 1e-6); sp = np.minimum(1.0, d / 0.5) * 0.6
        return np.stack([sp * dx / d, sp * dy / d, np.zeros_like(d)], 1)
    if isinstance(env, SlopeClimbEnv):
        ang = obs[:, 18]; y = obs[:, 20]
        # traverse steep boards: heading component up the slope sized for ~4 deg effective grade
        frac = np.clip(np.tan(math.radians(4.0)) / np.maximum(np.tan(ang), 1e-6), 0.2, 1.0)
        side = np.where(y > 1.2, -1.0, np.where(y < -1.2, 1.0, np.sign(np.sin(env.sim.t / 6.0) + 1e-9)))
        vx = 0.6 * frac; vy = 0.6 * np.sqrt(1 - frac ** 2) * side
        return np.stack([vx, vy, -2.0 * np.sin(env.sim.yaw)], 1)
    if isinstance(env, SlipRecoveryEnv):
        y, sy = obs[:, 18], obs[:, 19]
        return np.stack([np.full(len(y), 0.6), np.clip(-2.0 * y, -0.6, 0.6), np.clip(-2.0 * sy, -1, 1)], 1)
    return np.zeros((env.N, 3))


if __name__ == '__main__':
    for cls in (GoalEnv, SlopeClimbEnv, SlipRecoveryEnv):
        for rnd in (False, True):
            env = cls(n_envs=64, randomize=rnd, seed=3); obs = env.reset(); succ = tip = eps = 0; ret = []
            for k in range(int(40 / env.control_dt)):
                obs, r, d, info = env.step(heuristic(env, obs))
                if d.any():
                    eps += int(d.sum()); succ += int(info['success'][d].sum()); tip += int(info['tipped'][d].sum())
                    ret += list(info['episode_return'][d])
            print('%-16s randomize=%-5s obs %s  episodes %4d  success %4d  tipped %3d  mean return %.2f' % (
                cls.__name__, rnd, obs.shape, eps, succ, tip, np.mean(ret) if ret else float('nan')))
