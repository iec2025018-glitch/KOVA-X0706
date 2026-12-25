"""Vegetation-aware support surface for elevation_mapper.py (grass fix, 24 Dec). Pure numpy, no ROS: unit-testable.

Why: a depth camera (and a lidar) returns the TOP of tall grass, so a max-height elevation map reads a meadow as walls
and steps. The wheels roll on the ground under it. Grass and a rock differ in what the rays do inside the cell column:
  grass  rays pass through the column below its top to hit the ground behind it, and the hits in the column spread
         from near the ground to the tips (porous, scattered, volumetric)
  rock   no ray ever passes below its top, the hits stop at its surface (impenetrable), and it is a compact surface
This module keeps, per elevation-map cell, the evidence for "porous" next to the mapper's top height h:
  zlo    lowest hit in the column (fast down, slow up: a quantile tracker, robust to a missed frame)
  zfree  lowest height at which a ray PASSED through the column before reaching its own hit (ray marching;
         permeability, Castano & Matthies 2003, Lalonde et al. 2006, Ahtiainen et al. 2017 NDT-TM)
  nlow   decayed count of frames that showed such evidence (hit or pass well below the top)
and publishes the support surface (what a wheel would roll on) instead of the top:
  porous cell (h - low > thr, enough evidence, AND porous neighbours around it: vegetation is extended/volumetric,
  a post or a wall face is not -- Lalonde's 'scatter' saliency over a support region):
      s = local ground G (low percentile of the support values in a 7 x 7 window: the ground under a meadow is smooth,
          Wellington, Courville & Stentz 2006), EXCEPT when the cell's own lowest layer is well above G and no ray passed
          below it: that is an impenetrable layer inside the grass (a rock / log hidden in grass) and it is kept.
  any other cell: s = h (unchanged: rocks, kerbs, walls, posts, unobserved grass stay obstacles until proven porous)
Proprioception (Wellington & Stentz 2004; Frey et al. 2023 'Wild Visual Navigation': learn from what the wheels feel):
  cells driven over are confirmed traversable (state 2), or marked impassable for THIS motor (state 3) when the wheels
  stall at the torque limit inside vegetation; the measured rolling resistance (crr) is learned per vegetation-height
  class and applied to the vegetation ahead.
Outputs per cell: support z, top_z, veg_h (h - support), veg (0 none, 1 vegetation from the sensors, 2 confirmed by
the wheels, 3 impassable for this motor), crr (rolling resistance estimate of the vegetation, NaN elsewhere).
"""
import math
import warnings

import numpy as np

VEG_FIELDS = ('top_z', 'veg_h', 'veg', 'crr')
STATE_NONE, STATE_VEG, STATE_OK, STATE_BLOCK = 0, 1, 2, 3

DEFAULTS = dict(
    veg_min_h=0.05,             # m: vertical spread (top - lowest evidence) below this is a surface, not vegetation
                                # (= the terrain layer's step_lethal: a smaller spread never matters for a wheel)
    veg_k_sigma=3.0,            # ... and above k x the cell's range sigma (noise never makes a surface porous)
    veg_min_evidence=2.0,       # decayed count of frames with a low hit / a low pass-through needed
    veg_evidence_decay=0.97,    # per observation of the cell
    veg_up_rate=0.05,           # zlo / zfree relax upward by this share per observation (forgetting)
    veg_up_rate_cloud=0.05,     # the same for lidar clouds (v5 ran 0.0: zlo could only fall, the support / ground plane
                                # sank 6 cm -> everything 'above ground', Y2b v5 blocked at x 10.4; replay confirmed)
    veg_pending=False,          # a cell first seen (fewer than veg_min_hits) right next to vegetation and not higher than
                                # it is vegetation until its own evidence decides (lidar tuft tops at 1-1.4 m were 1-frame
                                # obstacles: path_blocked blips, Y2b v5 replay)
    veg_tex_hi_frac=0.0,        # the same split for the range-texture counts: 0 = off (0.5 cut log edges by 5-15 cm, rec3)
    veg_hi_frac=0.5,            # an 'elevated' hit (colour share; texture: veg_tex_hi_frac) lies in the upper part of its column: above
                                # zlo + max(thr / 2, veg_hi_frac x (top - zlo)). With thr / 2 alone, ground hits 2-3 cm above
                                # a slightly low zlo counted as 'elevated' and their soil colour vetoed tufts (Y2b v5)
    veg_extent_win=7,           # cells: porous neighbourhood window ...
    veg_extent_min=6,           # ... with at least this many porous cells (a post / thin pole is 1-2 cells: stays solid)
    veg_ground_win=7,           # cells: window of the local ground under vegetation ...
    veg_ground_pct=30.0,        # ... low percentile of the support values in it
    veg_ground_wide_pct=20.0,   # wide ground (7 x 7 window on a 2x coarser grid, ~0.7 m): low percentile ...
    veg_ground_wide_allow=0.02, # ... + this: the local ground never sits higher (dense tuft clusters hide the ground)
    veg_solid_margin=0.04,      # m: a dense layer this far above the local ground under vegetation is kept (hidden rock)
    veg_surface_tol=0.015,      # m (or 2 range sigma): hits within this of a layer belong to that surface
    veg_top_frac=0.5,           # share of a cell's hits on its top surface above which the top is a solid surface
    veg_low_hits=3.0,           # (decayed) hits on the lowest layer at a consistent height for a solid layer under grass
    veg_coherent_tol=0.025,     # m: neighbouring lowest layers within this belong to one surface (~27 deg at 5 cm)
    veg_hit_decay=0.9,          # per observation, hit counters
    veg_min_hits=3.0,           # fewer (decayed) hits: not enough to judge, the cell stays as measured (h)
    veg_grow=2,                 # cells: elevated cells without a solid top surface this close to vegetation join it
    veg_nopass_nbr=2,           # permeable 3 x 3 neighbours a cell without its own pass-through needs (of 8)
    veg_grow_nbr=1,             # ... for a cell to join vegetation by growth
    veg_core_min=8,             # impermeable elevated cells in 5 x 5 that make a solid body (0: guard off)
    veg_core_grow=1,            # cells around a solid body that never become vegetation
    veg_core_hits=1.0,          # (decayed) hits a body cell needs (a wall at range is hit rarely)
    veg_nbr_known=6,            # known 3 x 3 neighbours (of 8) both need (the 3 cells behind a wall face are hidden)
    veg_surface_hits=5.0,       # a solid top surface needs this many consistent (decayed) hits
    veg_ray_stride=2,           # every n-th depth ray (of the mapper's pixel_stride grid) is ray-marched
    veg_ray_rate=3.0,           # Hz, ray-marching passes (hits are used at the full fusion rate)
    veg_ray_step=0.035,         # m along the ray
    veg_ray_margin=0.10,        # m before the hit (plus 3 range sigma) that does not count as passed
    # semantic cue (colour; Woebbecke et al. 1995 colour indices, Manduchi et al. 2005 colour + geometry): a hit is
    # vegetation-coloured when its colour pixel is saturated and green-yellow (green AND dry grass; grey granite,
    # asphalt, brown soil are not). Only ever makes the map MORE conservative: elevated hits that are clearly not
    # vegetation-coloured veto 'porous', and a non-vegetation-coloured dense low layer inside grass is kept as solid.
    veg_colour=True,
    veg_col_sat=0.25,           # HSV saturation at least
    veg_col_hue=[40.0, 170.0],  # deg hue range (yellow-green .. green-cyan)
    veg_col_min=0.3,            # share of vegetation-coloured hits below which a layer is 'not vegetation'
    veg_col_hits=3.0,           # (decayed) coloured hits needed to judge
    veg_col_dark=60.0,          # max channel (0-255) below this: no colour evidence
    veg_col_conf=0.5,           # share of vegetation-coloured elevated hits that CONFIRMS vegetation without rays through
                                # it (dense tufts / clumps occlude their own core; 0: colour only vetoes)
    veg_col_body_grow=1,
    veg_col_body_min=6,         # coherent elevated surface cells in 5 x 5 that make a body (a box / rock top; a lone
                                # level spot on a tuft crown is not one)
    veg_mem=True,               # long-term vegetation memory (odom cells): vegetation classified with the full evidence
                                # (camera colour / texture) is remembered when its cells leave the rolling map; when they
                                # come back (e.g. reversing on the lane with only the rear lidar) a cell whose top is not
                                # higher than remembered is vegetation again, on its remembered ground
    veg_mem_tol=0.05,           # m a re-observed top may exceed the remembered one (higher: something new -> geometry)
    veg_mem_peak=True,          # remember the HIGHEST top seen while the cell was vegetation (and keep it through frames where
                                # the cell reads as low ground: blades flattened / only their base seen), not the top at the
                                # moment the cell leaves the map: the max-height cell sank from 0.31 to 0.13 m before leaving,
                                # the rear lidar re-saw the tuft at 0.22 m > 0.13 + tol -> 'geometry' -> path_blocked
                                # reversing (Y2b v6 leg 2, x 10.15). A cell that becomes elevated geometry is still forgotten.
    veg_mem_tol_frac=0.75,      # colour-confirmed memories: a re-observed top may exceed the remembered one by this share of
                                # the remembered height (at least veg_mem_tol): the rear L2 from 0.58-0.66 m sees a tuft's
                                # crown that the forward camera saw lower (camera 0.16 -> L2 0.25-0.27 m; Y2b v7g leg 2,
                                # x 6.41 / 5.31: the tufts read as geometry -> passage walls / path_blocked)
    veg_mem_hmax=0.40,          # ... but never more than this above the remembered ground (Yosemite tufts <= 0.3 m)
    veg_mem_ground_min=True,    # the remembered ground of colour-confirmed vegetation is the LOWEST support seen, not the
                                # last: zlo creeps up to the crowns when only they are seen from afar (0.003 -> 0.112 m,
                                # Y2b v7z x 9.1: the memory put the support 0.14 m above the robot's ground -> obstacle)
    veg_mem_zone=True,          # lidar-only elevated cells INSIDE remembered colour-confirmed vegetation (>= veg_mem_zone_min
                                # remembered cells in 7 x 7) with no camera colour of their own and at most veg_mem_hmax
                                # above the remembered ground are vegetation on that ground: the L2 sees grass cards the
                                # camera saw through (leg-1 ground 0.02 m, reverse L2 0.19 m; Y2b v7z x 9.1, v7g x 6.4 / 5.3).
                                # Never next to a remembered solid (camera non-vegetation colour / coherent body when it
                                # left the map), never on a coherent body now; colour veto + hidden-solid tests still apply.
    veg_mem_zone_min=12,
    veg_mem_max=400000,         # remembered cells (oldest dropped; 400k = 1000 m^2 at 5 cm)
    veg_rear=True,              # use rear-camera colour when the mapper supplies it (observe(..., rear=True); the mapper's
                                # veg_rear_colour param, default off, decides whether there is any): Y2b v9, 25 Dec. The rear
                                # L2 sees grass cards the forward camera saw through and, reversing, has no colour of its
                                # own -> lidar-only tufts read as solid (v7g / v7z leg 2). L2 hits projected into the rear
                                # IMX219 image get the same colour test as the forward camera's hits, in their own counts
                                # (nc_r / nv_r): they CONFIRM vegetation like the forward colour (same conf / pooling / body
                                # guard), and VETO it together with the forward counts (rock, box, kerb colour)
    veg_rear_occl_px=4,         # occlusion test of the projected hits: image bins of this many pixels ...
    veg_rear_occl_tol=0.10,     # ... a hit more than this behind the nearest hit in its bin is hidden from the rear camera
                                # (the L2 sits 0.3 m above it: a rock top the L2 sees between blades is green in the image)
    veg_col_win=3,              # colour / texture shares of the colour path pooled over this window (1: per cell)
    veg_texture=True,           # range-texture cue: inverse-depth planarity residual at each hit (blades are ragged;
                                # walls, box faces, rock and log surfaces are locally planar, whatever their colour)
    veg_tex_px=[2, 4, 8],       # pixel offsets of the second difference (max over them: blade cards are planar
                                # themselves, the residual comes from crossing card edges / the ground behind)
    veg_tex_rel=0.03,           # relative residual above which a hit is 'ragged' (plus veg_tex_k noise sigmas)
    veg_tex_k=4.0,
    veg_tex_min=0.25,           # share of ragged elevated hits the colour path also needs (0: texture not required)
    veg_tex_hits=3.0,           # (decayed) texture-judged hits needed        # cells around a coherent elevated surface (box / rock / log top) the colour path never takes
    # proprioception
    veg_wheel_radius=0.040,     # fallback; the mapper takes wheel_radius from motor_model.yaml
    veg_mass_kg=15.6,           # fallback; the mapper takes vehicle_mass_kg from motor_model.yaml
    veg_in_frac=0.5,            # share of the footprint cells in vegetation for 'driving in vegetation'
    veg_confirm_load=0.8,       # mean wheel load ratio below this while moving >= half the commanded speed: confirmed
    veg_stall_load=0.9,         # wheel load ratio at / above this = at the motor's torque limit
    veg_stall_v=0.02,           # m/s body speed below this = not moving
    veg_stall_s=1.5,            # s at the torque limit, commanded, not moving, in vegetation -> impassable (motor)
    veg_block_ahead=0.6,        # m ahead of the footprint marked impassable with the cells under the robot
    veg_crr_prior=0.06,         # rolling resistance of vegetation before any wheel measurement (Yosemite meadow crr)
    veg_crr_bins=[0.05, 0.15, 0.30, 0.50],   # veg_h class edges (m) for the learned resistance
    veg_crr_alpha=0.1,          # EMA weight of one measurement
    half_length=0.24, half_width=0.36,
    veg_solid_ok_exempt=True,   # 38 (25 Dec): a cell the wheels confirmed (state 2: the body drove over it at >= half the
                                # commanded speed with low wheel load) is never a hidden solid. False = the v9 behaviour
    veg_ok_cap=0.02,            # 38: ... and while it is still vegetation its support never rises more than this (m) above
                                # the support it had when the wheels confirmed it (s_ok). < 0 = off (the v9 behaviour)
)


def _box_sum(a, k):
    p = k // 2
    s = np.pad(a.astype(np.float64), p)
    S = np.pad(s.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    H, W = a.shape
    return S[k:k + H, k:k + W] - S[:H, k:k + W] - S[k:k + H, :W] + S[:H, :W]


def _win_max(a, k):
    """k x k sliding max (edges padded with -inf)."""
    p = k // 2
    ap = np.pad(a, p, mode='constant', constant_values=-np.inf)
    return np.lib.stride_tricks.sliding_window_view(ap, (k, k)).max(axis=(2, 3))


def _win_pct(a, k, pct, at=None):
    """NaN-aware percentile over k x k windows: same shape (NaN where the window is empty), or only at the flat
    indices `at` (1-D result; much cheaper when few cells need it)."""
    p = k // 2
    ap = np.pad(a, p, mode='constant', constant_values=np.nan)
    w = np.lib.stride_tricks.sliding_window_view(ap, (k, k)).reshape(a.shape[0] * a.shape[1], k * k)
    if at is not None:
        w = w[at]
    s = np.sort(w, axis=1)                     # NaN last
    c = np.isfinite(w).sum(1)
    i = np.clip(np.round((c - 1) * pct / 100.0).astype(np.int64), 0, k * k - 1)[:, None]
    out = np.take_along_axis(s, i, 1)[:, 0]
    out[c == 0] = np.nan
    return out if at is not None else out.reshape(a.shape)


class VegetationLayer:
    def __init__(self, N, res, params=None, logger=None):
        self.P = dict(DEFAULTS)
        if params:
            self.P.update(params)
        self.N, self.res, self.log = N, res, logger
        self.ox = self.oy = None
        f = lambda: np.full((N, N), np.nan)  # noqa: E731
        self.zlo, self.zfree, self.vhit = f(), f(), f()
        self.nlow = np.zeros((N, N))
        self.npass = np.zeros((N, N))
        self.ntot = np.zeros((N, N))                   # decayed hit counts: all, on the top surface, on the low layer
        self.ntop = np.zeros((N, N))
        self.nlo = np.zeros((N, N))
        self.nc_hi, self.nv_hi = np.zeros((N, N)), np.zeros((N, N))   # coloured / vegetation-coloured hits: elevated part
        self.nc_lo, self.nv_lo = np.zeros((N, N)), np.zeros((N, N))   # ... on the lowest layer
        self.nt_hi, self.nr_hi = np.zeros((N, N)), np.zeros((N, N))   # texture-judged / ragged hits: elevated part
        self.nc_r, self.nv_r = np.zeros((N, N)), np.zeros((N, N))     # rear-camera coloured / vegetation-coloured (elevated)
        self.zcol = np.full((N, N), np.nan)
        self.s_last, self.top_last = f(), f()                         # last support / top (for the memory)
        self.mem_s, self.mem_top = f(), f()                           # remembered vegetation ground / top in the window
        self.por_last = np.zeros((N, N), bool)
        self.vm_s, self.vm_top = f(), f()                             # vegetation seen here: its ground / highest top
        self.vm_cc = np.zeros((N, N), bool)                           # ... colour-confirmed
        self.mem_cc = np.zeros((N, N), bool)                          # remembered cell was colour-confirmed
        self.mem_solid = np.zeros((N, N), bool)                       # remembered solid (left the map as one)
        self.solid_last = np.zeros((N, N), bool)                      # elevated non-vegetation with camera evidence
        self.mem = {}                            # zlo the low-layer colour counts belong to
        self.state = np.zeros((N, N), np.uint8)       # proprioceptive: 0 / STATE_OK / STATE_BLOCK
        self.crr_cell = f()                            # measured under the wheels
        self.s_ok = f()                                # support when the wheels confirmed the cell (38)
        self.porous = np.zeros((N, N), bool)           # last classification (full map)
        self.veg_h = np.zeros((N, N))
        nb = len(self.P['veg_crr_bins'])
        self.crr_tab = np.full(nb, float(self.P['veg_crr_prior']))
        self.crr_n = np.zeros(nb)
        self.last_ray_t = -1e9
        self.h_prev = None
        self.prop = dict(in_veg=0.0, crr_meas=None, state='idle', reason='', stall_s=0.0)
        self._v_prev = None
        self.stats = dict(ray_ms=0.0, rays=0, samples=0, porous=0, kept_solid=0)

    # ------------------------------------------------------------------ grid bookkeeping
    def sync(self, ox, oy):
        """follow the mapper's rolling origin (same shift + NaN fill as ElevationMapper.roll_to)."""
        if self.ox is None:
            self.ox, self.oy = ox, oy
            return
        sx, sy = int(round((ox - self.ox) / self.res)), int(round((oy - self.oy) / self.res))
        if sx == 0 and sy == 0:
            return
        if self.P['veg_mem']:
            self._mem_store(sx, sy)
        for name in ('zlo', 'zfree', 'vhit', 'nlow', 'npass', 'ntot', 'ntop', 'nlo', 'state', 'crr_cell', 'porous', 'veg_h',
                     'nc_hi', 'nv_hi', 'nc_lo', 'nv_lo', 'zcol', 'nt_hi', 'nr_hi', 'nc_r', 'nv_r', 's_last', 'top_last', 'mem_s', 'mem_top', 'por_last',
                     'vm_s', 'vm_top', 'vm_cc', 'mem_cc', 'mem_solid', 'solid_last', 's_ok'):
            a = getattr(self, name)
            fill = np.nan if a.dtype.kind == 'f' and name not in ('nlow', 'npass', 'ntot', 'ntop', 'nlo', 'veg_h', 'nc_hi', 'nv_hi',
                                                                  'nc_lo', 'nv_lo', 'nt_hi', 'nr_hi', 'nc_r', 'nv_r') else 0
            a[:] = np.roll(a, (-sy, -sx), axis=(0, 1))
            if sy > 0:
                a[-sy:, :] = fill
            elif sy < 0:
                a[:-sy, :] = fill
            if sx > 0:
                a[:, -sx:] = fill
            elif sx < 0:
                a[:, :-sx] = fill
        self.ox, self.oy = ox, oy
        self.h_prev = None                             # re-taken at the next observation
        if self.P['veg_mem'] and self.mem:
            self._mem_load(sx, sy)

    def _band(self, sx, sy, leaving):
        """mask of the cells that leave (before the shift) / enter (after it) the window for a shift (sx, sy)."""
        m = np.zeros((self.N, self.N), bool)
        if leaving:
            if sx > 0: m[:, :sx] = True
            elif sx < 0: m[:, sx:] = True
            if sy > 0: m[:sy, :] = True
            elif sy < 0: m[sy:, :] = True
        else:
            if sx > 0: m[:, -sx:] = True
            elif sx < 0: m[:, :-sx] = True
            if sy > 0: m[-sy:, :] = True
            elif sy < 0: m[:-sy, :] = True
        return m

    def _mem_store(self, sx, sy):
        L = self._band(sx, sy, True)
        gx0, gy0 = int(round(self.ox / self.res)), int(round(self.oy / self.res))
        ms_, mt_ = self.s_last, self.top_last
        keep = self.por_last & np.isfinite(ms_) & np.isfinite(mt_)
        if self.P['veg_mem_peak']:
            pk = np.isfinite(self.vm_s) & np.isfinite(self.vm_top)
            ms_ = np.where(keep, np.fmin(ms_, self.vm_s) if self.P['veg_mem_ground_min'] else ms_, self.vm_s)
            mt_ = np.where(keep, np.fmax(mt_, self.vm_top), self.vm_top)
            keep = keep | pk
        iy, ix = np.nonzero(L & keep)
        for a, b, s_, t_, c_ in zip(iy.tolist(), ix.tolist(), ms_[iy, ix].tolist(), mt_[iy, ix].tolist(),
                                    self.vm_cc[iy, ix].tolist()):
            k = (gx0 + b, gy0 + a)
            self.mem.pop(k, None)
            self.mem[k] = (s_, t_, bool(c_))
        # a cell that leaves while it is geometry again (classified otherwise since) is forgotten
        iy, ix = np.nonzero(L & ~keep & np.isfinite(self.top_last))
        for a, b in zip(iy.tolist(), ix.tolist()):
            self.mem.pop((gx0 + b, gy0 + a), None)
        if self.P['veg_mem_zone']:      # remembered solids (guard the vegetation zone rule)
            iy, ix = np.nonzero(L & ~keep & self.solid_last)
            for a, b, t_ in zip(iy.tolist(), ix.tolist(), self.top_last[iy, ix].tolist()):
                self.mem[(gx0 + b, gy0 + a)] = (float('nan'), t_, 'S')
        over = len(self.mem) - int(self.P['veg_mem_max'])
        if over > 0:
            for k in list(self.mem)[:over]:
                del self.mem[k]

    def _mem_load(self, sx, sy):
        E = self._band(sx, sy, False)
        gx0, gy0 = int(round(self.ox / self.res)), int(round(self.oy / self.res))
        iy, ix = np.nonzero(E)
        for a, b in zip(iy.tolist(), ix.tolist()):
            v = self.mem.get((gx0 + b, gy0 + a))
            if v is not None:
                if len(v) > 2 and v[2] == 'S':
                    self.mem_solid[a, b] = True
                    continue
                self.mem_s[a, b], self.mem_top[a, b] = v[0], v[1]
                c_ = len(v) > 2 and v[2] is True
                self.mem_cc[a, b] = c_
                if c_:
                    self.vm_s[a, b], self.vm_top[a, b], self.vm_cc[a, b] = v[0], v[1], True

    def _flat(self, x, y):
        ix = np.floor((x - self.ox) / self.res).astype(np.int64)
        iy = np.floor((y - self.oy) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.N) & (iy >= 0) & (iy < self.N)
        return iy * self.N + ix, ok

    def _thr(self, flat_or_all=None):
        sig = np.sqrt(np.nan_to_num(self.vhit, nan=0.0))
        thr = np.maximum(self.P['veg_min_h'], self.P['veg_k_sigma'] * sig)
        return thr if flat_or_all is None else thr.reshape(-1)[flat_or_all]

    # ------------------------------------------------------------------ observations
    def texture_resid(self, depth, K, pc):
        """per hit: relative inverse-depth second difference (max of the u and v directions) at the hit's pixel, NaN
        where not judgeable. A plane is affine in inverse depth over the image, so the residual is ~0 on any locally
        planar surface (ground, wall, box face, rock / log skin) and large on blades against what lies behind them
        (range texture: Macedo, Manduchi & Matthies 2000; Lalonde et al. 2006). depth (H, W) metres, K depth 3x3 (9),
        pc (n, 3) hits in the depth camera's optical frame."""
        ks = self.P['veg_tex_px']
        ks = [int(q) for q in (ks if isinstance(ks, (list, tuple)) else [ks])]
        k = max(ks)
        out = np.full(len(pc), np.nan)
        z = pc[:, 2]
        ok = z > 0.05
        zz = np.where(ok, z, 1.0)
        u = np.round(K[0] * pc[:, 0] / zz + K[2]).astype(np.int64)
        v = np.round(K[4] * pc[:, 1] / zz + K[5]).astype(np.int64)
        H, W = depth.shape[:2]
        inside = ok & (u >= k) & (u < W - k) & (v >= k) & (v < H - k)
        u, v = u[inside], v[inside]
        with np.errstate(divide='ignore', invalid='ignore'):
            w = lambda vv, uu: 1.0 / depth[vv, uu].astype(np.float64)  # noqa: E731
            w0 = w(v, u)
            e = np.zeros(len(u))
            for q in ks:
                eu = np.abs(w(v, u - q) + w(v, u + q) - 2 * w0)
                ev = np.abs(w(v - q, u) + w(v + q, u) - 2 * w0)
                e = np.fmax(e, np.fmax(eu, ev) / w0)
        e[~np.isfinite(e)] = 10.0                 # a neighbour with no return (sky / beyond range): a silhouette edge
        out[inside] = e
        return out

    def colour_flags(self, rgb, K, pc):
        """per hit: 1 vegetation-coloured, 0 not, -1 outside the colour image. rgb (H, W, 3) uint8, K the colour
        camera's 3x3 (row-major, 9), pc (n, 3) hits in the colour camera's optical frame."""
        P = self.P
        out = np.full(len(pc), -1, np.int8)
        z = pc[:, 2]
        ok = z > 0.05
        zz = np.where(ok, z, 1.0)
        u = np.round(K[0] * pc[:, 0] / zz + K[2]).astype(np.int64)
        v = np.round(K[4] * pc[:, 1] / zz + K[5]).astype(np.int64)
        H, W = rgb.shape[:2]
        inside = ok & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        c = rgb[v[inside], u[inside], :3].astype(np.float32)
        mx, mn = c.max(1), c.min(1)
        ch = np.maximum(mx - mn, 1e-6)
        r, g, b = c[:, 0], c[:, 1], c[:, 2]
        hue = np.where(mx == r, ((g - b) / ch) % 6.0, np.where(mx == g, (b - r) / ch + 2.0, (r - g) / ch + 4.0)) * 60.0
        sat = (mx - mn) / np.maximum(mx, 1.0)
        lo, hi = P['veg_col_hue']
        lab = ((sat >= P['veg_col_sat']) & (hue >= lo) & (hue <= hi)).astype(np.int8)
        lab[mx < P['veg_col_dark']] = -1          # too dark (shadowed tuft bases, under-exposed): no colour evidence
        out[inside] = lab
        return out

    def rear_colour_flags(self, rgb, K, pc):
        """colour_flags() for hits of ANOTHER sensor (the L2) projected into the rear colour camera, with an occlusion
        test from the hits themselves: per veg_rear_occl_px image bin, only hits within veg_rear_occl_tol of the nearest
        hit in that bin are visible to the camera (the others get -1: no colour evidence)."""
        P = self.P
        out = self.colour_flags(rgb, K, pc)
        idx = np.flatnonzero(out >= 0)
        if len(idx):
            z = pc[idx, 2]
            px = max(int(P['veg_rear_occl_px']), 1)
            u = np.floor((K[0] * pc[idx, 0] / z + K[2]) / px).astype(np.int64)
            v = np.floor((K[4] * pc[idx, 1] / z + K[5]) / px).astype(np.int64)
            nu = rgb.shape[1] // px + 2
            key = np.clip(v, 0, rgb.shape[0] // px + 1) * nu + np.clip(u, 0, nu - 1)
            zmin = np.full((rgb.shape[0] // px + 2) * nu, np.inf)        # dense bin grid (a few thousand bins)
            np.minimum.at(zmin, key, z)
            hidden = z > zmin[key] + P['veg_rear_occl_tol']
            out[idx[hidden]] = -1
        return out

    def _col_all(self, sl):
        """elevated-hit colour counts of both cameras (forward + rear) on the window sl."""
        return self.nc_hi[sl] + self.nc_r[sl], self.nv_hi[sl] + self.nv_r[sl]

    def observe(self, h, origin, pw, d, var, sigma_range, tnow, col=None, tex=None, cloud=False, rear=False):
        """one fused frame. h: the mapper's height grid (after fusing this frame); origin: sensor position (odom);
        pw (n, 3) hits in odom (already band / self filtered), d (n,) ranges, var (n,) per-hit height variance,
        sigma_range (n,) range sigma (m) for the pass margin, col (n,) colour_flags() or None."""
        P = self.P
        if len(pw) == 0:
            return
        flat, ok = self._flat(pw[:, 0], pw[:, 1])
        flat, z, vv = flat[ok], pw[ok, 2], var[ok]
        NN = self.N * self.N
        zmin = np.full(NN, np.inf)
        np.minimum.at(zmin, flat, z)
        vmin = np.full(NN, np.inf)
        np.minimum.at(vmin, flat, vv)
        cells = np.nonzero(np.isfinite(zmin))[0]
        hf = h.reshape(-1)
        zl, vh, nl = self.zlo.reshape(-1), self.vhit.reshape(-1), self.nlow.reshape(-1)
        # hit dispersion against the surfaces established BEFORE this frame (a hit is not 'on the top' just because it
        # is the top): a rock top / the ground is hit again and again at the same height, grass blades are not
        # (Macedo, Manduchi & Matthies 2000: range-texture statistics; Lalonde et al. 2006: scatter vs surface)
        hp = (self.h_prev if self.h_prev is not None else np.full(NN, np.nan))[flat]
        lp = zl[flat]
        tol = np.maximum(P['veg_surface_tol'], 2.0 * np.sqrt(vv))
        seen = np.isfinite(hp) & np.isfinite(lp)
        on_top = seen & (np.abs(z - hp) <= tol)
        on_low = seen & (np.abs(z - lp) <= tol)
        n_f = np.bincount(flat, weights=seen, minlength=NN)[cells]
        t_f = np.bincount(flat, weights=on_top, minlength=NN)[cells]
        l_f = np.bincount(flat, weights=on_low, minlength=NN)[cells]
        dk = P['veg_hit_decay']
        for arr, add in ((self.ntot, n_f), (self.ntop, t_f), (self.nlo, l_f)):
            a = arr.reshape(-1)
            a[cells] = a[cells] * dk + add
        zm = zmin[cells]
        z0 = zl[cells]
        new = ~np.isfinite(z0)
        down = zm < z0
        upr = P['veg_up_rate_cloud'] if cloud else P['veg_up_rate']
        zl[cells] = np.where(new, zm, np.where(down, z0 + 0.5 * (zm - z0), z0 + upr * (zm - z0)))
        vh[cells] = np.where(np.isfinite(vh[cells]), np.minimum(vh[cells], vmin[cells]), vmin[cells])
        thr = self._thr(cells)
        low_hit = zm < hf[cells] - thr
        nl[cells] = nl[cells] * P['veg_evidence_decay'] + low_hit
        if col is not None and self.P['veg_colour']:
            cf = col[ok]
            has = cf >= 0
            zl_f = zl[flat]
            thr_f = self._thr(flat)
            hi = has & (z > zl_f + np.maximum(0.5 * thr_f, P['veg_hi_frac'] * (hf[flat] - zl_f)))   # the elevated part
            lo = has & (np.abs(z - zl_f) <= tol)                    # the lowest layer
            # the lowest layer moved (ground occluded as the robot came closer, zlo crept up): its colour counts
            # belonged to another surface, start again
            zc = self.zcol.reshape(-1)
            moved = ~(np.abs(zl[cells] - zc[cells]) <= P['veg_surface_tol'])
            mc = cells[moved]
            self.nc_lo.reshape(-1)[mc] = 0.0
            self.nv_lo.reshape(-1)[mc] = 0.0
            zc[mc] = zl[mc]
            # colour evidence fades only where the colour camera saw the cell again (its FOV is narrower than the
            # depth camera's: a tuft confirmed further out keeps its colour when it moves into the depth-only near field)
            dkc = np.where(np.bincount(flat, weights=has, minlength=NN)[cells] > 0, dk, 1.0)
            ch, cv = (self.nc_r, self.nv_r) if (rear and P['veg_rear']) else (self.nc_hi, self.nv_hi)
            for arr, w in ((ch, hi), (cv, hi & (cf == 1)), (self.nc_lo, lo), (self.nv_lo, lo & (cf == 1))):
                a = arr.reshape(-1)
                a[cells] = a[cells] * dkc + np.bincount(flat, weights=w, minlength=NN)[cells]
        if tex is not None and self.P['veg_texture']:
            te = tex[ok]
            has = np.isfinite(te)
            ragged = has & (te > P['veg_tex_rel'] + P['veg_tex_k'] * 2.45 * sigma_range[ok] / np.maximum(d[ok], 0.1))
            hi = has & (z > zl[flat] + np.maximum(0.5 * self._thr(flat), P['veg_tex_hi_frac'] * (hf[flat] - zl[flat])))
            dkt = np.where(np.bincount(flat, weights=has, minlength=NN)[cells] > 0, dk, 1.0)
            for arr, w in ((self.nt_hi, hi), (self.nr_hi, hi & ragged)):
                a = arr.reshape(-1)
                a[cells] = a[cells] * dkt + np.bincount(flat, weights=w, minlength=NN)[cells]
        self.h_prev = hf.copy()
        if tnow - self.last_ray_t >= 1.0 / P['veg_ray_rate']:
            self.last_ray_t = tnow
            self._march(hf, origin, pw, d, sigma_range)

    def _march(self, hf, origin, pw, d, sigma_range):
        """ray marching: lowest height at which each column was passed through, and pass counts below its top."""
        import time
        t0 = time.perf_counter()
        P = self.P
        k = max(1, int(P['veg_ray_stride']))
        idx = np.arange(0, len(pw), k)
        p, dd, sr = pw[idx], d[idx], sigma_range[idx]
        u = p - origin
        L = np.linalg.norm(u, axis=1)
        u = u / np.maximum(L, 1e-6)[:, None]
        L_free = L - (P['veg_ray_margin'] + 3.0 * sr)        # the end of each ray that does not count as passed
        step = P['veg_ray_step']
        ns = int(np.ceil(np.max(L_free, initial=0.0) / step))
        if ns <= 0:
            return
        s = (np.arange(ns) + 0.5) * step
        m = s[None, :] < L_free[:, None]
        ri, si = np.nonzero(m)
        q = origin[None, :] + u[ri] * s[si][:, None]
        flat, ok = self._flat(q[:, 0], q[:, 1])
        flat, zq = flat[ok], q[ok, 2]
        top = hf[flat]
        known = np.isfinite(top)
        flat, zq, top = flat[known], zq[known], top[known]
        below = zq < top - self._thr(flat)                   # passed through the column below its top (minus thr)
        flat, zq = flat[below], zq[below]
        NN = self.N * self.N
        zmin = np.full(NN, np.inf)
        np.minimum.at(zmin, flat, zq)
        cnt = np.bincount(flat, minlength=NN)
        cells = np.nonzero(cnt)[0]
        zf, npass, nl = self.zfree.reshape(-1), self.npass.reshape(-1), self.nlow.reshape(-1)
        z0, zm = zf[cells], zmin[cells]
        new = ~np.isfinite(z0)
        zf[cells] = np.where(new, zm, np.where(zm < z0, z0 + 0.5 * (zm - z0), z0 + P['veg_up_rate'] * (zm - z0)))
        npass[cells] = npass[cells] * P['veg_evidence_decay'] + 1.0
        nl[cells] = nl[cells] + 1.0                          # one more frame with porosity evidence
        self.stats.update(rays=int(len(idx)), samples=int(len(ri)), ray_ms=round((time.perf_counter() - t0) * 1e3, 1))

    # ------------------------------------------------------------------ classification
    def support(self, h, r0=0, r1=None, c0=0, c1=None):
        """-> (s, extra) on the window [r0:r1, c0:c1] of h: s the support surface, extra dict of layers."""
        P = self.P
        sl = (slice(r0, r1), slice(c0, c1))
        hw = h[sl]
        known = np.isfinite(hw)
        zlo, zfree, npass = self.zlo[sl], self.zfree[sl], self.npass[sl]
        thr = self._thr()[sl]
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            ntot = self.ntot[sl]
            enough = known & (ntot >= P['veg_min_hits'])
            f_top = self.ntop[sl] / np.maximum(ntot, 1e-9)
            zf_ok = np.where(npass >= 0.5, zfree, np.nan)         # a ray passed through below the top (minus thr)
            spread = (hw - zlo) > thr                              # hits spread down the column
            # candidate: not a solid top surface, and porosity evidence (rays passed below the top, or the hits spread
            # down the column), seen often enough
            # A cell with no ray through it of its own (a dense tuft core, but also a WALL FACE: its hits spread down
            # the column too) needs a fully observed 3 x 3 neighbourhood (a solid face hides the cells behind it) with
            # at least veg_nopass_nbr permeable neighbours (cells beside a wall face are ground or wall: never passed)
            passed = np.isfinite(zf_ok)
            nb_pass = _box_sum(passed, 3) - passed
            nb_known = _box_sum(known, 3) - known
            nbr_ok = (nb_known >= P['veg_nbr_known']) & (nb_pass >= P['veg_nopass_nbr'])
            cand = enough & (f_top < P['veg_top_frac']) & (passed | (spread & nbr_ok)) & \
                (self.nlow[sl] >= P['veg_min_evidence'])
            k = int(P['veg_extent_win'])
            por = cand & (_box_sum(cand, k) >= P['veg_extent_min'])   # vegetation is extended; a post is not
            # solid-body guard: cells at the boundary of an obstacle are only partly occupied, rays pass through the
            # free part below the obstacle's top and look permeable (wall faces, log sides, deck / kerb edges). An
            # extended body of impermeable elevated cells (no ray ever through them) protects veg_core_grow cells
            # around it from becoming vegetation. A tuft core without passes is small; a wall, log, rock, deck is not.
            if P['veg_core_min'] > 0:
                zlo5 = _win_pct(zlo, 5, 30.0)      # low ground near the cell (a percentile: slopes are not 'elevated')
                elev = known & (ntot >= P['veg_core_hits']) & ~passed & (hw - zlo5 > thr)
                core = elev & (_box_sum(elev, 5) >= P['veg_core_min'])
                near_core = _box_sum(core, 2 * int(P['veg_core_grow']) + 1) > 0
                por &= ~near_core
                por &= _box_sum(por, k) >= P['veg_extent_min']      # what is left must still be extended
            # colour-confirmed vegetation (Yosemite meadow: dense bunchgrass tufts ~0.4 m wide, 0.2-0.3 m tall occlude
            # their own core, so few rays pass and the core guard reads a tuft as a solid body). A cell whose elevated
            # hits are overwhelmingly vegetation-coloured (Woebbecke et al. 1995; Manduchi et al. 2005 colour + range
            # cues) and whose top is NOT a coherent surface is vegetation even without a pass. Never near a coherent
            # elevated surface (a green box / painted kerb top is flat and hit at the same height again and again;
            # tuft crowns are ragged), and the hidden-solid tests below still apply to these cells.
            tol_s = np.maximum(2 * P['veg_surface_tol'], thr * 0.5)
            nsim = sum(np.abs(np.roll(np.roll(hw, dy, 0), dx, 1) - hw) <= tol_s
                       for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx)
            surf = (f_top >= P['veg_top_frac']) & (ntot >= P['veg_surface_hits']) & (nsim >= 4)
            por_c = np.zeros_like(por)
            if P['veg_colour'] and P['veg_col_conf'] > 0:
                zlo5c = _win_pct(zlo, 5, 30.0)
                up = known & (hw - zlo5c > thr)
                wv = int(P['veg_col_win'])
                pool = (lambda a: _box_sum(a, wv)) if wv > 1 else (lambda a: a)
                nch0 = pool(self.nc_hi[sl])
                colveg = (nch0 >= P['veg_col_hits']) & (pool(self.nv_hi[sl]) >= P['veg_col_conf'] * nch0)
                nca, nva = self._col_all(sl)              # the veto counts both cameras
                cveto = (nca >= P['veg_col_hits']) & (nva < P['veg_col_min'] * nca)
                colveg &= ~cveto
                # a body top is a surface with nothing seen below it inside the cell (box / rock / log top: the lowest hit
                # is the top itself); a tuft crown hit again and again at the same height (the 360 deg lidar from a
                # standing robot: f_top 0.87) still has blade hits down the column (spread) or rays that passed through
                # it below its top (its zlo crept up to the crown when only the crown is seen) -> no body (Y2b v3)
                body = surf & up & ~spread & ~passed
                body &= _box_sum(body, 5) >= P['veg_col_body_min']
                bg = int(P['veg_col_body_grow'])
                near_body = _box_sum(body, 2 * bg + 1) > 0 if bg > 0 else body
                cc = enough & up & colveg & ~near_body
                if P['veg_texture'] and P['veg_tex_min'] > 0:
                    nt = pool(self.nt_hi[sl])
                    cc &= (nt >= P['veg_tex_hits']) & (pool(self.nr_hi[sl]) >= P['veg_tex_min'] * nt)
                if P['veg_rear']:
                    # rear-camera confirmation (reversing: the L2's hits in the rear image). Same share / pooling / body
                    # guard / veto as the forward colour; the forward camera's texture test applies where it judged
                    # the cell (a green box seen by the forward camera stays a box), not where only the rear saw it
                    ncr0 = pool(self.nc_r[sl])
                    colr = (ncr0 >= P['veg_col_hits']) & (pool(self.nv_r[sl]) >= P['veg_col_conf'] * ncr0) & ~cveto
                    ccr = enough & up & colr & ~near_body
                    if P['veg_texture'] and P['veg_tex_min'] > 0:
                        ccr &= (nt < P['veg_tex_hits']) | (pool(self.nr_hi[sl]) >= P['veg_tex_min'] * nt)
                    self.stats['rear_cc'] = int(ccr.sum())
                    cc = cc | ccr
                por_c = cc & (_box_sum(cc | por, k) >= P['veg_extent_min'])
                self.dbg = dict(up=up, colveg=colveg, near_body=near_body, cc=cc, enough=enough,
                                tex=cc | ~(enough & up & colveg & ~near_body))
                por = por | por_c
            # grow: blade edges / crowns seen only from the side carry no porosity evidence of their own; an elevated
            # cell right next to vegetation joins it unless its top is a solid surface (hit again and again at the
            # same height and level with >= 4 neighbours: a rock top, a log, a kerb top are; blade tips are not)
            g = int(P['veg_grow'])
            grow = known & ~surf & ~por & (_box_sum(por, 2 * g + 1) > 0) if g > 0 else np.zeros_like(por)
            grow &= (nb_known >= P['veg_nbr_known']) & (nb_pass >= P['veg_grow_nbr'])     # same guard as above (wall next to grass)
            pend = np.zeros_like(por)
            if P['veg_pending']:
                vtop = _win_max(np.where(por, hw, -np.inf), 5)
                pend = known & ~por & ~grow & (ntot < P['veg_min_hits']) & (_box_sum(por, 3) > 0) & \
                    (hw <= vtop + P['veg_mem_tol'])
                if 'near_body' in locals():
                    pend &= ~near_body
            # local ground under the vegetation (see _ground), only where it is needed
            low = np.fmin(zlo, zf_ok)
            G = self._ground(np.where(known, np.where(por, low, hw), np.nan), por | grow | pend)
            G = np.where(np.isfinite(G), G, low)
            por = por | (grow & (hw - G > thr)) | (pend & (hw - G > thr))
            # remembered vegetation (see veg_mem): only cells whose top is not higher than remembered, not next to a
            # coherent elevated surface; the colour veto and the hidden-solid tests below still apply
            memv = np.zeros_like(por)
            if P['veg_mem']:
                ms, mt = self.mem_s[sl], self.mem_top[sl]
                mcc = self.mem_cc[sl]
                tol_m = np.where(mcc, np.maximum(P['veg_mem_tol'], P['veg_mem_tol_frac'] * (mt - ms)), P['veg_mem_tol'])
                memv = known & ~por & np.isfinite(ms) & (hw <= mt + tol_m) & (hw - ms > thr) & \
                    (~mcc | (hw - ms <= P['veg_mem_hmax']))
                if 'near_body' in locals():
                    memv &= ~near_body
                por = por | memv
                G = np.where(memv, ms, G)
            zc = np.zeros_like(por)
            if P['veg_mem'] and P['veg_mem_zone']:
                mvalid = np.isfinite(self.mem_s[sl]) & self.mem_cc[sl]
                zc = known & ~por & (_box_sum(mvalid, 7) >= P['veg_mem_zone_min']) & \
                    (self._col_all(sl)[0] < P['veg_col_hits']) & ~(_box_sum(self.mem_solid[sl], 3) > 0)
                if 'near_body' in locals():
                    zc &= ~near_body
                if zc.any():
                    at = np.flatnonzero(zc)
                    gm = _win_pct(np.where(mvalid, self.mem_s[sl], np.nan), 7, 30.0, at=at)
                    hz = hw.reshape(-1)[at]; tz = thr.reshape(-1)[at]
                    ok = np.isfinite(gm) & (hz - gm > tz) & (hz - gm <= P['veg_mem_hmax'])
                    zc.reshape(-1)[at] = ok
                    Gf = G.reshape(-1).copy(); Gf[at[ok]] = gm[ok]; G = Gf.reshape(G.shape)
                    por = por | zc
            self.stats['mem_zone'] = int(zc.sum())
            # semantic veto: the elevated hits are clearly not vegetation-coloured (grey rock, a box, a kerb top)
            nch, nvh = self._col_all(sl)
            not_veg = (nch >= P['veg_col_hits']) & (nvh < P['veg_col_min'] * nch)
            vetoed = por & not_veg
            por = por & ~not_veg
            # an impenetrable surface inside the grass (a rock / log hidden by blades): the cell's lowest layer was hit
            # again and again at the same height (nlo), no ray ever passed below it, it is coherent with >= 4 of its 8
            # neighbours (a surface, at most ~27 deg steep: a blade card is steep and ragged) and it sits clearly above
            # the local ground. Only with the cell's own evidence of something above that layer (hw - zlo > thr): a cell
            # that joined by growth has none, its zlo is just its top seen from the side.
            tol_c = np.maximum(P['veg_coherent_tol'], 0.5 * thr)
            nsim_lo = sum(np.abs(np.roll(np.roll(zlo, dy, 0), dx, 1) - zlo) <= tol_c
                          for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx)
            passed_below = np.isfinite(zf_ok) & (zf_ok < zlo - 0.5 * thr)
            solid_in_veg = por & spread & (nsim_lo >= 4) & (self.nlo[sl] >= P['veg_low_hits']) & ~passed_below & \
                (zlo > G + np.maximum(P['veg_solid_margin'], 0.5 * thr))
            # ... or a dense lowest layer that is clearly not vegetation-coloured, well above the local ground
            ncl = self.nc_lo[sl]
            solid_col = por & spread & ~passed_below & (ncl >= P['veg_col_hits']) & \
                (self.nv_lo[sl] < P['veg_col_min'] * ncl) & (zlo > G + np.maximum(P['veg_solid_margin'], 0.5 * thr))
            solid_in_veg = solid_in_veg | solid_col
            # 38 (Y2b v9, 25 Dec): standing still at the lane end, the L2 sees a dense tuft core from above at 0.4 m
            # again and again: no ray passes below it, zlo creeps up (veg_up_rate_cloud) from the ground to the core
            # (0.08 -> 0.22 m in ~4 s) and the coherent-layer test above keeps it as a 'hidden rock' (support 0.15 m
            # above the ground) -> path_blocked 57.6 s at x 14.56 and 4.8 s at x 11.72, on cells the robot had just
            # driven over. Wheel evidence outranks this geometry (Wellington & Stentz 2004): confirmed cells are exempt,
            # before the patch rule, so a patch that was mostly driven over does not survive on its remaining cells.
            ok_ex = solid_in_veg & (self.state[sl] == STATE_OK) if P['veg_solid_ok_exempt'] else np.zeros_like(por)
            solid_in_veg &= ~ok_ex
            solid_in_veg &= _box_sum(solid_in_veg, 3) >= 3                    # a patch, not one cell
            s = np.where(por, np.fmin(G, hw), hw)
            s = np.where(solid_in_veg, np.fmin(zlo, hw), s)
            # 38: the same creep also lifts the local ground G of a large tuft (all cells of its 7 x 7 window crept up,
            # Y2b v9 replay x 11.72: s 0.05 -> 0.16 m in one frame). Wheel-confirmed vegetation keeps the support the
            # wheels rolled on: s <= s_ok + veg_ok_cap (only while it is still vegetation: a vetoed / new object is not)
            ok_cap = np.zeros_like(por)
            if P['veg_ok_cap'] >= 0:
                so = self.s_ok[sl]
                ok_cap = por & (self.state[sl] == STATE_OK) & np.isfinite(so) & (s > so + P['veg_ok_cap'])
                s = np.where(ok_cap, so + P['veg_ok_cap'], s)
        veg_h = np.where(por, np.maximum(hw - s, 0.0), 0.0)
        self.porous[:] = False
        self.porous[sl] = por
        self.por_last[sl] = por
        if P['veg_mem_zone']:
            body_ = near_body if 'near_body' in locals() else np.zeros_like(por)
            nch_, nvh_ = self._col_all(sl)
            camsolid = ((nch_ >= P['veg_col_hits']) & (nvh_ < P['veg_col_min'] * nch_)) | body_
            self.solid_last[sl] = known & ~por & camsolid & (hw - np.where(np.isfinite(G), G, hw) > thr)
        self.s_last[sl] = np.where(known, s, np.nan)
        self.top_last[sl] = np.where(known, hw, np.nan)
        if P['veg_mem_peak']:
            # peak of COLOUR-CONFIRMED vegetation only (camera: vegetation-coloured, ragged crown, no body near; a wall
            # cell that joined vegetation by growth / porosity for one frame must not lend its top to the memory)
            vs, vt = self.vm_s[sl], self.vm_top[sl]
            pk = por & por_c
            # geometry again: not vegetation now and higher than the vegetation's ground (+thr): forget (a new object)
            geo = known & ~por & ~(np.isfinite(vs) & (hw <= vs + thr))
            s_pk = np.fmin(vs, s) if P['veg_mem_ground_min'] else s
            self.vm_s[sl] = np.where(pk, s_pk, np.where(geo, np.nan, vs))
            self.vm_top[sl] = np.where(pk, np.fmax(vt, hw), np.where(geo, np.nan, vt))
            self.vm_cc[sl] = np.where(pk, True, np.where(geo, False, self.vm_cc[sl]))
        self.veg_h[:] = 0.0
        self.veg_h[sl] = veg_h
        st = self.state[sl]
        veg = np.where(por, np.maximum(st, STATE_VEG), np.where(st == STATE_BLOCK, STATE_BLOCK, STATE_NONE)).astype(np.float32)
        crr = np.where(veg > 0, self.crr_for(veg_h), np.nan)
        crr = np.where(np.isfinite(self.crr_cell[sl]) & (veg > 0), self.crr_cell[sl], crr)
        self.stats.update(porous=int(por.sum()), kept_solid=int(solid_in_veg.sum()), solid_colour=int(solid_col.sum()),
                          solid_ok_exempt=int(ok_ex.sum()), ok_cap=int(ok_cap.sum()),
                          colour_veto=int(vetoed.sum()), colour_conf=int(por_c.sum()), memory=int(memv.sum()),
                          mem_cells=len(self.mem))
        return s, dict(top_z=hw, veg_h=veg_h, veg=veg, crr=crr)

    def _ground(self, L, need):
        """local ground under vegetation at the cells `need` (bool) from L (support evidence, NaN unknown): the lower
        of a 7 x 7 low percentile and a ~0.7 m wide low percentile + veg_ground_wide_allow (progressive morphological
        ground filter idea, Zhang et al. 2003: a window larger than the plants removes them). NaN elsewhere."""
        P = self.P
        H, W = L.shape
        G = np.full(H * W, np.nan)
        at = np.flatnonzero(need)
        if not len(at):
            return G.reshape(H, W)
        G1 = _win_pct(L, int(P['veg_ground_win']), P['veg_ground_pct'], at)
        H2, W2 = (H + 1) // 2, (W + 1) // 2
        Lp = np.full((2 * H2, 2 * W2), np.nan)
        Lp[:H, :W] = L
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            Lc = np.nanmin(Lp.reshape(H2, 2, W2, 2), axis=(1, 3))
        r, c = np.divmod(at, W)
        atc = np.unique((r // 2) * W2 + c // 2)
        G2c = np.full(H2 * W2, np.nan)
        G2c[atc] = _win_pct(Lc, 7, P['veg_ground_wide_pct'], atc)
        G2 = G2c[(r // 2) * W2 + c // 2] + P['veg_ground_wide_allow']
        G[at] = np.fmin(G1, G2)
        return G.reshape(H, W)

    def crr_for(self, veg_h):
        b = np.clip(np.searchsorted(self.P['veg_crr_bins'], veg_h, side='right') - 1, 0, len(self.crr_tab) - 1)
        return self.crr_tab[b]

    # ------------------------------------------------------------------ proprioception
    def footprint(self, x, y, yaw, ahead=0.0):
        """flat indices of the cells under the robot footprint (+ `ahead` m in front of it)."""
        P, r = self.P, self.res
        a0, a1, b = -P['half_length'], P['half_length'] + ahead, P['half_width']
        uu, vv = np.meshgrid(np.arange(a0, a1 + 1e-9, r * 0.7), np.arange(-b, b + 1e-9, r * 0.7))
        c, s_ = math.cos(yaw), math.sin(yaw)
        X, Y = x + c * uu - s_ * vv, y + s_ * uu + c * vv
        flat, ok = self._flat(X.reshape(-1), Y.reshape(-1))
        return np.unique(flat[ok])

    def on_wheels(self, t, pose, ws):
        """ws: /terrain/wheel_states dict (terrain_proprioception.py). pose: (x, y, yaw) odom. -> event dict or None."""
        P = self.P
        if self.ox is None or not ws.get('wheels'):
            return None
        x, y, yaw = pose
        fp = self.footprint(x, y, yaw)
        por = self.porous.reshape(-1)[fp] | (self.state.reshape(-1)[fp] > 0)
        in_veg = float(por.mean()) if len(fp) else 0.0
        W = ws['wheels']
        body = ws.get('body', {})
        vx = float(body.get('vx') or 0.0)
        pitch = float(body.get('pitch') or 0.0)
        cmd = [abs(w['cmd_v']) for w in W if w.get('cmd_v') is not None]
        cmd = float(np.mean(cmd)) if cmd else 0.0
        loads = [w['load'] for w in W if w.get('load') is not None]
        load = float(np.mean(loads)) if loads else None
        tq = [w['torque'] for w in W if w.get('torque') is not None]
        sat = sum(1 for w in W if w.get('torque_saturated'))
        dt = 0.1 if self._v_prev is None else max(1e-3, t - self._v_prev[0])
        a = 0.0 if self._v_prev is None else (vx - self._v_prev[1]) / dt
        self._v_prev = (t, vx)
        m, g, r = P['veg_mass_kg'], 9.81, P['veg_wheel_radius']
        crr = None
        if len(tq) == len(W) and abs(vx) > 0.03 and abs(a) < 0.15:
            F = sum(abs(q) for q in tq) / r                    # drive force (wheel torque / radius)
            crr = (F - m * a * math.copysign(1.0, vx) - m * g * math.sin(pitch) * math.copysign(1.0, vx)) / (m * g * math.cos(pitch))
        F_cap = None
        if load and load > 0.05 and tq:
            F_cap = sum(abs(q) for q in tq) / r / load         # what the motors give at this speed (tau / load ratio)
        self.prop.update(in_veg=round(in_veg, 2), cmd=round(cmd, 3), vx=round(vx, 3), load=load and round(load, 2),
                         sat=sat, crr_meas=crr and round(crr, 4))
        ev = None
        if in_veg >= P['veg_in_frac'] and cmd >= 0.03:
            vh = self.veg_h.reshape(-1)[fp]
            vh = float(np.median(vh[vh > 0])) if (vh > 0).any() else 0.0
            b = int(np.clip(np.searchsorted(P['veg_crr_bins'], vh, side='right') - 1, 0, len(self.crr_tab) - 1))
            if crr is not None and crr > 0:
                self.crr_tab[b] += P['veg_crr_alpha'] * (crr - self.crr_tab[b]) if self.crr_n[b] else (crr - self.crr_tab[b])
                self.crr_n[b] += 1
                cc = self.crr_cell.reshape(-1)
                cc[fp[por]] = crr
            stalled = abs(vx) < P['veg_stall_v'] and ((load is not None and load >= P['veg_stall_load']) or sat >= 3)
            self.prop['stall_s'] = self.prop['stall_s'] + min(dt, 0.5) if stalled else 0.0   # any wheel_states rate
            if self.prop['stall_s'] >= P['veg_stall_s']:
                ahead = self.footprint(x, y, yaw, P['veg_block_ahead'])
                pa = self.porous.reshape(-1)[ahead] | (self.state.reshape(-1)[ahead] > 0)
                stt = self.state.reshape(-1)
                stt[ahead[pa]] = STATE_BLOCK
                cap = (F_cap / (m * g)) if F_cap else None
                if cap:
                    self.crr_tab[b:] = np.maximum(self.crr_tab[b:], cap)   # taller vegetation: at least as hard
                reason = (f'vegetation impassable for this motor: {sat}/4 wheels at the torque limit (mean load '
                          f'{load if load is None else round(load, 2)}) and stalled {self.prop["stall_s"]:.1f} s in '
                          f'grass (veg_h {vh:.2f} m); drag >= motor thrust' + (f' ~{F_cap:.1f} N (crr >= {cap:.3f})' if cap else ''))
                if self.prop['state'] != 'impassable':
                    ev = dict(kind='impassable', reason=reason, cells=int(pa.sum()))
                self.prop.update(state='impassable', reason=reason)
            elif load is not None and load < P['veg_confirm_load'] and abs(vx) >= 0.5 * cmd:
                stt = self.state.reshape(-1)
                sel = fp[por & (stt[fp] != STATE_BLOCK)]
                stt[sel] = STATE_OK
                so = self.s_ok.reshape(-1)
                so[sel] = np.fmin(so[sel], self.s_last.reshape(-1)[sel])   # 38: the support the wheels rolled on
                if self.prop['state'] != 'confirmed':
                    ev = dict(kind='confirmed', reason=f'driving in grass at {vx:.2f} m/s, mean wheel load {load:.2f} '
                              f'< {P["veg_confirm_load"]}, crr {self.crr_tab[b]:.3f}', cells=int(len(sel)))
                self.prop.update(state='confirmed', reason=ev['reason'] if ev else self.prop['reason'])
        else:
            self.prop['stall_s'] = 0.0
            if self.prop['state'] == 'confirmed':
                self.prop['state'] = 'idle'
        return ev

    def summary(self):
        return dict(self.stats, crr_tab=[round(c, 4) for c in self.crr_tab], crr_n=self.crr_n.astype(int).tolist(),
                    prop=self.prop)
