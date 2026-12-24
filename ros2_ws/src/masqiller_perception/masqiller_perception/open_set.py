"""Open-set layer around the terrain patch classifier (camfix, 24 Dec): numpy/OpenCV only, no ROS imports.

Why: the patch classifier is closed-set (8 Yosemite surfaces). Shown anything else it still answers with a confident
Yosemite class: the maze / shortcomings-demo floor (plain grey) came out as riverbed or dry_meadow, and walls, boxes
and trunks in the lower image (the flat-ground projection assumes everything there is ground) came out as rough
terrain (granite / dirt). Three additions, each cheap at the node's 16 x 16 px patch grid:

  1. geometry from depth (patch_geometry): total-least-squares plane per patch in the base frame. A patch whose
     surface normal is near horizontal (vertical surface: walls, box faces, trunks, boulder faces) or which stands
     well above the flat-ground ray hit is an OBSTACLE, not terrain. Porous vegetation (scattered depth, large plane
     residual) is deliberately NOT called an obstacle here (the grass agent's vegetation layer owns that question).
  2. out-of-distribution score (OodModel): Mahalanobis distance of the standardised colour/texture feature vector to
     the nearest training class (shrunk covariance per class, fitted on the training patches). Patches beyond the
     99.5th percentile of the training distances are UNKNOWN (e.g. untextured floors, sim surfaces never trained).
     Untextured patches (gradient energy below the training minimum) are unknown outright.
  3. temporal smoothing + trust (Smoother): exponential moving average of the corridor class distribution
     (time constant tau_s), and a label is only 'trusted' when the smoothed top probability, the known fraction and
     the agreement over the last frames all pass; otherwise the node publishes 'unknown' and mu_ahead = NaN, which the
     reconfig policy already treats as 'use mu_default'.
"""
import math

import numpy as np

from . import features as F

OBSTACLE = 'obstacle'
UNKNOWN = 'unknown'


def _bsum(a, P):
    R, C = a.shape[0] // P, a.shape[1] // P
    return a[:R * P, :C * P].reshape(R, P, C, P).sum((1, 3))


def patch_geometry(depth, P, K, R_bc, t_bc, row0=0, dmin=0.15, dmax=6.0, sub=2):
    """depth: float32 metres in the (scaled) colour pixel grid of the whole image; K (fx, fy, cx, cy) at that scale;
    R_bc / t_bc camera optical -> base. Patch grid from row0 (same grid as features.patch_features).
    Returns dict of (R, C) arrays: frac (valid depth fraction), nz (|normal z| of the TLS plane), res (plane residual
    RMS, m), hmean (mean height above base z = 0, m), hspan (p-to-p height spread estimate, m), rng (mean range, m)."""
    fx, fy, cx, cy = K
    D = depth[row0:]
    H, W = D.shape
    R, C = H // P, W // P
    D = D[:R * P:sub, :C * P:sub]                        # every sub-th pixel: 4x fewer points, same patch grid
    v, u = np.mgrid[row0:row0 + R * P:sub, 0:C * P:sub].astype(np.float32)
    P = P // sub
    ok = np.isfinite(D) & (D > dmin) & (D < dmax)
    Dz = np.where(ok, D, 0).astype(np.float32)
    pc = np.stack([(u - cx) / fx * Dz, (v - cy) / fy * Dz, Dz], -1)
    pts = pc @ np.asarray(R_bc, np.float32).T + np.asarray(t_bc, np.float32)
    w = ok.astype(np.float32)
    x, y, z = pts[..., 0] * w, pts[..., 1] * w, pts[..., 2] * w
    n = _bsum(w, P)
    nn = np.maximum(n, 1)
    S = {k: _bsum(a, P) / nn for k, a in (('x', x), ('y', y), ('z', z), ('xx', x * x), ('yy', y * y),
                                           ('zz', z * z), ('xy', x * y), ('xz', x * z), ('yz', y * z))}
    mx, my, mz = S['x'], S['y'], S['z']
    cov = np.empty((R, C, 3, 3), np.float64)
    cov[..., 0, 0] = S['xx'] - mx * mx
    cov[..., 1, 1] = S['yy'] - my * my
    cov[..., 2, 2] = S['zz'] - mz * mz
    cov[..., 0, 1] = cov[..., 1, 0] = S['xy'] - mx * my
    cov[..., 0, 2] = cov[..., 2, 0] = S['xz'] - mx * mz
    cov[..., 1, 2] = cov[..., 2, 1] = S['yz'] - my * mz
    cov += np.eye(3) * 1e-9
    ev, evec = np.linalg.eigh(cov)                       # ascending
    normal = evec[..., :, 0]
    nz = np.abs(normal[..., 2])
    res = np.sqrt(np.maximum(ev[..., 0], 0))
    hspan = 4 * np.sqrt(np.maximum(cov[..., 2, 2], 0))   # ~ +-2 sigma of the heights
    rng = np.sqrt(np.maximum(mx * mx + my * my + (mz - t_bc[2]) ** 2, 0))
    planar = np.sqrt(np.maximum(ev[..., 1], 0) / np.maximum(ev[..., 2], 1e-12))   # 2-D surface ~0.3-1, a line ~0
    frac = n / float(P * P)
    bad = frac < 0.3
    for a in (nz, res, hspan, planar):
        a[bad] = np.nan
    hmean = np.where(bad, np.nan, mz)
    nh = normal[..., :2] / np.maximum(np.linalg.norm(normal[..., :2], axis=-1, keepdims=True), 1e-9)
    return dict(frac=frac.astype(np.float32), nz=nz.astype(np.float32), res=res.astype(np.float32),
                hmean=hmean.astype(np.float32), hspan=hspan.astype(np.float32), rng=rng.astype(np.float32),
                planar=planar.astype(np.float32), dxy=np.hypot(mx, my).astype(np.float32), nhx=nh[..., 0].astype(np.float32), nhy=nh[..., 1].astype(np.float32))


def obstacle_mask(g, nz_max=0.6, res_rel_max=0.008, hspan_min=0.05, max_slope_deg=25.0, step_tol=0.10,
                  min_frac=0.3, veg=None, min_support=1, ground_d0=0.3, rigid_raised=True, res_abs=0.004, min_planar=0.08):
    """Obstacle patches from the geometry (base frame levelled by the IMU roll / pitch, so a pitching body does not
    tilt the ground):
      steep   smooth surface steeper than ~53 deg (|n_z| < nz_max) spanning > hspan_min of height: walls, box faces,
              trunks. Plane residual relative to range must stay small: porous vegetation scatters the depth.
      raised  column-wise ground scan from the bottom row up (the classic ground-segmentation sweep): a patch more
              than step_tol above the ground height the column has climbed so far, plus what a max_slope_deg slope
              would add over the horizontal distance, sticks up (wall tops, boxes, rocks); hills up to max_slope_deg
              stay ground. Patches the colour model calls vegetation (veg mask) are exempt from 'raised', and a raised
              patch must be a coherent surface too (rigid_raised: small plane residual): grass stalks scatter.
    """
    R, C = g['nz'].shape
    rng = np.maximum(np.nan_to_num(g['rng'], nan=1.0), 0.2)
    ok = g['frac'] >= min_frac
    with np.errstate(invalid='ignore'):
        smooth = np.nan_to_num(g['res'] < res_rel_max * rng + res_abs, nan=0).astype(bool)
        smooth &= ~np.nan_to_num(g['planar'] < min_planar, nan=0).astype(bool)   # line-like = stalks, not a surface
        steep = ok & (g['nz'] < nz_max) & (g['hspan'] > hspan_min) & smooth
    steep = np.nan_to_num(steep, nan=0).astype(bool)
    if veg is not None:
        steep &= ~veg
    if min_support > 0:                                # coherent surface: a steep 4-neighbour (walls yes, lone blades no)
        sp = np.pad(steep, 1)
        nb = sp[:-2, 1:-1].astype(int) + sp[2:, 1:-1] + sp[1:-1, :-2] + sp[1:-1, 2:]
        steep &= nb >= min_support
    raised = np.zeros((R, C), bool)
    gh = np.zeros(C)                                   # ground height and horizontal distance reached per column
    gd = np.full(C, ground_d0)                          # the robot stands on ground up to ~its front edge
    tan = math.tan(math.radians(max_slope_deg))
    h, d = np.nan_to_num(g['hmean'], nan=0.0), np.nan_to_num(g['dxy'], nan=0.0)
    for i in range(R - 1, -1, -1):                      # bottom (near) row first
        okr = ok[i] & ~steep[i]
        allowed = gh + tan * np.maximum(d[i] - gd, 0) + step_tol
        up = okr & (h[i] > allowed) & (smooth[i] if rigid_raised else True)
        if veg is not None:
            up &= ~veg[i]
        raised[i] = up
        grow = okr & ~up
        gh = np.where(grow, h[i], gh)
        gd = np.where(grow, np.maximum(d[i], gd), gd)
    return steep | raised


class OodModel:
    """Per-class Gaussian (Ledoit-Wolf-style shrinkage) in standardised feature space. Fit offline, saved as npz."""

    def __init__(self, path=None, d=None):
        if path is not None:
            d = dict(np.load(path))
        self.mu, self.sd = d['mu'], d['sd']
        self.means, self.prec = d['means'], d['prec']            # (nc, k), (nc, k, k)
        self.cols = d['cols'].astype(int)
        self.thr = float(d['thr'])
        self.grad_min = float(d['grad_min'])
        self.grad_col = int(d['grad_col'])
        self.lo, self.hi = d.get('lo'), d.get('hi')              # per-class feature envelope (nc, k)
        self.n_out = int(d.get('n_out', 3))

    @staticmethod
    def fit(X, y, nc, cols, grad_col, shrink=0.1, q=99.5):
        Z = X[:, cols]
        mu, sd = Z.mean(0), Z.std(0) + 1e-6
        Z = (Z - mu) / sd
        k = len(cols)
        means = np.zeros((nc, k))
        prec = np.zeros((nc, k, k))
        for c in range(nc):
            zc = Z[y == c]
            m = zc.mean(0)
            S = np.cov(zc.T)
            S = (1 - shrink) * S + shrink * np.eye(k) * np.trace(S) / k
            means[c], prec[c] = m, np.linalg.inv(S)
        d = dict(mu=mu, sd=sd, means=means, prec=prec, cols=np.asarray(cols), thr=0.0, grad_min=0.0, grad_col=grad_col)
        o = OodModel(d=d)
        dist = o.distance(X)
        o.thr = float(np.percentile(dist, q))
        o.grad_min = float(np.percentile(X[:, grad_col], 0.5))
        Zr = X[:, cols]
        o.lo = np.array([np.percentile(Zr[y == c], 0.5, 0) for c in range(nc)])
        o.hi = np.array([np.percentile(Zr[y == c], 99.5, 0) for c in range(nc)])
        return o

    def save(self, path):
        np.savez(path, mu=self.mu, sd=self.sd, means=self.means, prec=self.prec, cols=self.cols, thr=self.thr,
                 grad_min=self.grad_min, grad_col=self.grad_col, lo=self.lo, hi=self.hi, n_out=self.n_out)

    def distance(self, X):
        """sqrt of the smallest per-class Mahalanobis^2, normalised by sqrt(k) (~1 inside the training data)."""
        Z = (X[:, self.cols] - self.mu) / self.sd
        best = np.full(len(Z), np.inf)
        for m, Pm in zip(self.means, self.prec):
            dz = Z - m
            best = np.minimum(best, np.einsum('ij,jk,ik->i', dz, Pm, dz))
        return np.sqrt(best / len(self.cols))

    def n_outside(self, X, pred):
        """how many features lie outside the predicted class's 0.5..99.5 % training envelope"""
        Z = X[:, self.cols]
        return ((Z < self.lo[pred]) | (Z > self.hi[pred])).sum(1)

    def unknown(self, X, pred=None):
        u = (self.distance(X) > self.thr) | (X[:, self.grad_col] < self.grad_min)
        if pred is not None and self.lo is not None:
            u |= self.n_outside(X, pred) >= self.n_out
        return u


class Smoother:
    """EMA over the corridor class distribution (terrain classes + unknown + obstacle) with stamp-based decay.
    Decision order: obstacle when its smoothed share >= obst_share (a wall over a quarter of the corridor matters
    more than the floor beside it), else the most likely of unknown / terrain; a terrain label is trusted only when
    its share among the terrain classes >= min_prob, the terrain (known) mass >= min_known and the per-frame
    decision agreed on it in >= min_agree of the last `hist` frames."""

    def __init__(self, n=0, tau_s=0.6, min_prob=0.55, min_known=0.5, hist=5, min_agree=0.6, obst_share=0.25):
        self.tau, self.min_prob, self.min_known = tau_s, min_prob, min_known
        self.min_agree, self.hist, self.obst_share = min_agree, hist, obst_share
        self.p, self.t, self.last = None, None, []

    def _pick(self, p, nt):
        if p[nt + 1] >= self.obst_share:
            return nt + 1
        return int(np.argmax(p[:nt + 1]))

    def update(self, t, p):
        p = np.asarray(p, float)
        if self.p is None or self.t is None or t < self.t or t - self.t > 5 * self.tau:
            self.p = p.copy()
            self.last = []
        else:
            a = 1 - math.exp(-(t - self.t) / self.tau)
            self.p = (1 - a) * self.p + a * p
        self.t = t
        self.last = (self.last + [self._pick(p, len(p) - 2)])[-self.hist:]
        return self.p

    def decide(self, n_terrain):
        """returns (index, prob, trusted). Indices n_terrain / n_terrain + 1 are unknown / obstacle."""
        k = self._pick(self.p, n_terrain)
        agree = self.last.count(k) / max(len(self.last), 1)
        known = float(self.p[:n_terrain].sum())
        if k < n_terrain:
            share = self.p[k] / max(known, 1e-6)
            trusted = share >= self.min_prob and known >= self.min_known and agree >= self.min_agree
            return k, float(share), bool(trusted)
        return k, float(self.p[k]), bool(agree >= self.min_agree)


def level_extrinsic(R_bc, t_bc, roll, pitch):
    """camera optical -> gravity-levelled base frame (base_footprint origin, yaw kept): R_lvl R_bc, R_lvl t_bc"""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rl = Ry @ Rx
    return Rl @ np.asarray(R_bc), Rl @ np.asarray(t_bc)


def roll_pitch_from_R(Rw):
    Rw = np.asarray(Rw)
    return math.atan2(Rw[2, 1], Rw[2, 2]), -math.asin(max(-1.0, min(1.0, Rw[2, 0])))
