"""Batched terrains for the lite sim.

Every terrain answers  query(env_idx, px, py) -> (h, hx, hy)  for arrays of world points (shape (N, 4) for the
four wheel contacts; env_idx (N, 1) says which env each row belongs to, so parameters can differ per env).
h is the CONTACT height: the height of the wheel centre minus the wheel radius. For smooth ground that is the
ground height; for steps and heightfields it is the wheel envelope (a 40 mm wheel rolls over a sharp kerb
edge on an arc, so the "ground" it feels is rounded and steep, not a vertical wall).
hx, hy are the gradients dh/dx, dh/dy (world frame).

Optional surface(env_idx, px, py) -> (mu, c_long, c_lat) arrays or None (env-level preset used).

Terrains: Flat, Incline (uniform tilted plane = Gazebo gravity-tilt tests), SlopeBoard (the C1 validation
ladder board: low edge flush at x0, free top edge), Step (kerb), HeightField (PNG / array), plus MuPatches
(rectangles with another grip preset, e.g. a wet-grass patch) wrapped around any terrain.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def _per_env(v, n):
    a = np.asarray(v, float)
    return np.full((n, 1), float(a)) if a.ndim == 0 else a.reshape(n, 1)


class Terrain:
    n = None
    def bind(self, n):                       # called by the sim with the number of envs
        self.n = n; return self
    def surface(self, ei, px, py):
        return None
    def query(self, ei, px, py):
        raise NotImplementedError


class Flat(Terrain):
    def query(self, ei, px, py):
        z = np.zeros_like(px); return z, z, z


class Incline(Terrain):
    """Uniform plane through the origin, rising angle_x (rad) towards +x and angle_y towards +y (per env)."""
    def __init__(self, angle_x=0.0, angle_y=0.0):
        self.ax, self.ay = angle_x, angle_y
    def bind(self, n):
        self.n = n; self.tx = np.tan(_per_env(self.ax, n)); self.ty = np.tan(_per_env(self.ay, n)); return self
    def query(self, ei, px, py):
        tx = self.tx[ei[:, 0]]; ty = self.ty[ei[:, 0]]
        return px * tx + py * ty, np.broadcast_to(tx, px.shape), np.broadcast_to(ty, px.shape)


class SlopeBoard(Terrain):
    """C1 slope board (validation_courses.sdf): plane rising at `angle` (rad, per env) along +x from x0, length
    `length` along the slope, |y - y0| <= half_width. Outside: flat ground (top edge is a free drop)."""
    def __init__(self, angle, x0=1.0, length=1.22, y0=0.0, half_width=0.61):
        self.angle, self.x0, self.L, self.y0, self.hw = angle, x0, length, y0, half_width
    def bind(self, n):
        self.n = n; a = _per_env(self.angle, n)
        self.t = np.tan(a); self.x1 = _per_env(self.x0, n) + self.L * np.cos(a)
        self.xs = _per_env(self.x0, n); self.ys = _per_env(self.y0, n); return self
    def query(self, ei, px, py):
        i = ei[:, 0]; t = self.t[i]; x0 = self.xs[i]; x1 = self.x1[i]
        on = (px >= x0) & (px <= x1) & (np.abs(py - self.ys[i]) <= self.hw)
        h = np.where(on, (px - x0) * t, 0.0); hx = np.where(on, np.broadcast_to(t, px.shape), 0.0)
        return h, hx, np.zeros_like(px)


class Step(Terrain):
    """Kerb of height `height` (per env) rising at x = x0 (spanning all y), as the wheel envelope of a wheel of
    radius r. Heights >= r give an (almost) vertical envelope: gradient capped at max_grad (a wall)."""
    def __init__(self, height, x0=1.0, r=0.040, max_grad=20.0):
        self.H, self.x0, self.r, self.gmax = height, x0, r, max_grad
    def bind(self, n):
        self.n = n; self.h = _per_env(self.H, n); self.xs = _per_env(self.x0, n); return self
    def query(self, ei, px, py):
        i = ei[:, 0]; H = self.h[i]; x0 = self.xs[i]; r = self.r
        d = x0 - px                                         # distance of the wheel centre before the edge
        Hc = np.minimum(H, r)
        a = np.sqrt(np.maximum(r * r - (r - Hc) ** 2, 1e-12))   # start of the envelope arc
        arc = (d > 0) & (d < a)
        root = np.sqrt(np.maximum(r * r - d * d, 1e-12))
        h = np.where(d <= 0, H, np.where(arc, Hc - r + root, 0.0))
        hx = np.where(arc, np.minimum(d / root, self.gmax), 0.0)
        tall = (H > r) & (d > 0) & (d < r)                  # above the axle: wall, then the top
        h = np.where(tall, H - r + root, h)
        return h, hx, np.zeros_like(px)


class HeightField(Terrain):
    """Grid heightfield: `z` array (rows = y, row 0 at y_min, cols = x) or a PNG path. Covers
    [x_min, x_min + size_x] x [y_min, y_min + size_y]; outside it the edge value is used.
    PNG convention matches MuJoCo <hfield>: image row 0 is the +y edge (top of the image = north),
    grey 0..1 maps to z_base .. z_base + z_max. envelope=True dilates the grid by the wheel radius."""
    def __init__(self, z=None, png=None, size_x=10.0, size_y=10.0, z_max=0.3, x_min=None, y_min=None,
                 z_base=0.0, envelope=True, r=0.040):
        if png is not None:
            from pngio import read_png
            z = read_png(png)[::-1] * z_max + z_base       # flip: array row 0 = y_min
        self.z = np.asarray(z, float); ny, nx = self.z.shape
        self.sx, self.sy = size_x, size_y
        self.x0 = -size_x / 2 if x_min is None else x_min; self.y0 = -size_y / 2 if y_min is None else y_min
        self.dx = size_x / (nx - 1); self.dy = size_y / (ny - 1)
        if envelope: self.z = self._envelope(self.z, r)
    def _envelope(self, z, r):
        """Wheel-centre envelope: max over the disc of radius r of z(q) + sqrt(r^2 - |q-p|^2) - r."""
        ny, nx = z.shape; kx = int(np.ceil(r / self.dx)); ky = int(np.ceil(r / self.dy)); out = z.copy()
        if kx == 0 and ky == 0: return out
        pad = np.pad(z, ((ky, ky), (kx, kx)), mode='edge')
        for j in range(-ky, ky + 1):
            for i in range(-kx, kx + 1):
                d2 = (i * self.dx) ** 2 + (j * self.dy) ** 2
                if d2 > r * r or (i == 0 and j == 0): continue
                out = np.maximum(out, pad[ky + j:ky + j + ny, kx + i:kx + i + nx] + np.sqrt(r * r - d2) - r)
        return out
    def query(self, ei, px, py):
        ny, nx = self.z.shape
        fx = np.clip((px - self.x0) / self.dx, 0, nx - 1.000001); fy = np.clip((py - self.y0) / self.dy, 0, ny - 1.000001)
        ix = fx.astype(np.int64); iy = fy.astype(np.int64); tx = fx - ix; ty = fy - iy
        z = self.z; z00 = z[iy, ix]; z10 = z[iy, ix + 1]; z01 = z[iy + 1, ix]; z11 = z[iy + 1, ix + 1]
        h = (z00 * (1 - tx) + z10 * tx) * (1 - ty) + (z01 * (1 - tx) + z11 * tx) * ty
        hx = ((z10 - z00) * (1 - ty) + (z11 - z01) * ty) / self.dx
        hy = ((z01 - z00) * (1 - tx) + (z11 - z10) * tx) / self.dy
        return h, hx, hy


class MuPatches(Terrain):
    """Wrap a terrain and override the grip inside axis-aligned rectangles.
    patches: list of (x_min, x_max, y_min, y_max, preset_dict or name). Per-env offsets via shift_x (N,)."""
    def __init__(self, base, patches, default, shift_x=0.0, shift_y=0.0):
        from masq_params import grip_presets
        gp = grip_presets(); self.base = base; self.default = default if isinstance(default, dict) else gp[default]
        self.patches = [(a, b, c, d, p if isinstance(p, dict) else gp[p]) for a, b, c, d, p in patches]
        self.shx, self.shy = shift_x, shift_y
    def bind(self, n):
        self.n = n; self.base.bind(n); self.ox = _per_env(self.shx, n); self.oy = _per_env(self.shy, n); return self
    def query(self, ei, px, py):
        return self.base.query(ei, px, py)
    def surface(self, ei, px, py):
        i = ei[:, 0]; x = px - self.ox[i]; y = py - self.oy[i]
        mu = np.full(px.shape, self.default['mu']); cl = np.full(px.shape, self.default['c_long'])
        ct = np.full(px.shape, self.default['c_lat'])
        for a, b, c, d, p in self.patches:
            m = (x >= a) & (x <= b) & (y >= c) & (y <= d)
            mu = np.where(m, p['mu'], mu); cl = np.where(m, p['c_long'], cl); ct = np.where(m, p['c_lat'], ct)
        return mu, cl, ct
