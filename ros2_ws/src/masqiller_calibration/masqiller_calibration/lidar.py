"""2D lidar helpers: scan -> points, robust medians, line extraction, point-to-line ICP, rotation-centre fit."""
import math

import numpy as np

from .geom import fit_line_tls, ransac_line, se2, se2_params


def beam_angles(meta, n):
    amin, inc = float(meta[0]), float(meta[1])
    return amin + inc * np.arange(n)


def valid(r, meta):
    rmin, rmax = float(meta[2]), float(meta[3])
    return np.isfinite(r) & (r > rmin) & (r < rmax)


def to_xy(r, meta, mask=None, min_range=0.0):
    """scan -> 2D points.  min_range drops returns closer than it (body-fixed parts such as cables, the mast or
    the width-calibration rods move with the lidar and would pull scan matching towards zero motion)."""
    a = beam_angles(meta, len(r)); ok = valid(r, meta) & (np.nan_to_num(r, nan=0.0) > min_range)
    if mask is not None:
        ok &= mask
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1), a[ok], r[ok]


def median_scan(R, meta, min_frac=0.5):
    """per-beam median over a static window (scans as rows); beams valid in < min_frac of the scans -> nan."""
    R = np.asarray(R, float).copy()
    ok = np.isfinite(R) & (R > meta[2]) & (R < meta[3])
    R[~ok] = np.nan
    med = np.nanmedian(np.where(ok.sum(0) >= max(1, min_frac * len(R)), R, np.nan), axis=0) if len(R) else np.zeros(0)
    return med


def mean_scan(R, meta, min_frac=0.5):
    """per-beam mean (lower noise than the median for Gaussian range noise, 1/sqrt(N))."""
    R = np.asarray(R, float).copy()
    ok = np.isfinite(R) & (R > meta[2]) & (R < meta[3])
    cnt = ok.sum(0); R[~ok] = 0.0
    m = R.sum(0) / np.maximum(cnt, 1)
    m[cnt < max(1, min_frac * len(R))] = np.nan
    return m


def line_near(P, bearing, half_width_deg=60.0, max_range=3.0, thresh=0.03, min_inliers=30):
    """dominant straight segment among points within +-half_width of `bearing` (rad) and closer than max_range.
    Returns (n, d, rms, npts) with n the unit normal pointing from the sensor to the line, d > 0 its distance."""
    ang = np.arctan2(P[:, 1], P[:, 0]); rng = np.hypot(P[:, 0], P[:, 1])
    da = np.abs((ang - bearing + math.pi) % (2 * math.pi) - math.pi)
    sel = (da < math.radians(half_width_deg)) & (rng < max_range)
    res = ransac_line(P[sel], thresh=thresh, min_inliers=min_inliers)
    if res is None:
        return None
    n, d, rms, inl = res
    return n, d, rms, int(inl.sum())


# ------------------------------------------------------------------------------------------------ ICP
def _normals(Q, k=4):
    """normals of an ordered scan point list from +-k neighbours (TLS); bad (curved / sparse) -> nan."""
    N = np.full_like(Q, np.nan)
    for i in range(len(Q)):
        lo, hi = max(0, i - k), min(len(Q), i + k + 1)
        nb = Q[lo:hi]
        if len(nb) < 4 or np.max(np.linalg.norm(nb - Q[i], axis=1)) > 0.4:
            continue
        n, _d, rms = fit_line_tls(nb)
        if rms < 0.02:
            N[i] = n
    return N


class Icp2D:
    """point-to-line ICP against a fixed reference scan (points in the reference sensor frame)."""

    def __init__(self, ref_pts, max_pts=1200):
        if len(ref_pts) > max_pts:
            ref_pts = ref_pts[np.linspace(0, len(ref_pts) - 1, max_pts).astype(int)]
        self.Q = ref_pts; self.N = _normals(ref_pts)
        ok = np.isfinite(self.N[:, 0]); self.Q, self.N = self.Q[ok], self.N[ok]

    def align(self, P, init=(0.0, 0.0, 0.0), iters=40, dmax=(0.5, 0.25, 0.1, 0.05), max_pts=700):
        if len(P) > max_pts:
            P = P[np.linspace(0, len(P) - 1, max_pts).astype(int)]
        x = np.array(init, float); stats = None
        sched = np.repeat(dmax, int(math.ceil(iters / len(dmax))))[:iters]
        for it, dm in enumerate(sched):
            c, s = math.cos(x[2]), math.sin(x[2])
            Pw = P @ np.array([[c, s], [-s, c]]) + x[:2]
            # brute-force nearest neighbours (no scipy): chunked
            idx = np.empty(len(Pw), int); dist = np.empty(len(Pw))
            for a in range(0, len(Pw), 256):
                D = ((Pw[a:a + 256, None, :] - self.Q[None, :, :]) ** 2).sum(-1)
                idx[a:a + 256] = D.argmin(1); dist[a:a + 256] = np.sqrt(D.min(1))
            ok = dist < dm
            if ok.sum() < 20:
                break
            q, n, p, pw = self.Q[idx[ok]], self.N[idx[ok]], P[ok], Pw[ok]
            r = ((pw - q) * n).sum(1)
            # d(pw)/dtheta = R' p ; R' = [[-s, -c], [c, -s]]
            dp = np.stack([-s * p[:, 0] - c * p[:, 1], c * p[:, 0] - s * p[:, 1]], 1)
            J = np.stack([n[:, 0], n[:, 1], (dp * n).sum(1)], 1)
            # Huber weights
            sig = max(np.median(np.abs(r)) * 1.5, 0.005)
            wgt = np.where(np.abs(r) < 2 * sig, 1.0, 2 * sig / np.maximum(np.abs(r), 1e-9))
            H = J.T @ (wgt[:, None] * J) + 1e-9 * np.eye(3)
            dx = -np.linalg.solve(H, J.T @ (wgt * r))
            x = x + dx
            stats = dict(n=int(ok.sum()), rms=float(np.sqrt(np.mean(r ** 2))), H=H)
            if np.linalg.norm(dx[:2]) < 1e-6 and abs(dx[2]) < 1e-7 and dm == sched[-1]:
                break
        return x, stats


ICP_MIN_RANGE = 0.5


def track_poses(scans, meta, ref_index=0, stride=1, chain=True, min_range=ICP_MIN_RANGE):
    """lidar poses (x, y, theta) of each scan in the reference scan's frame (ICP, each scan initialised from the
    previous result)."""
    ref, _a, _r = to_xy(scans[ref_index], meta, min_range=min_range)
    icp = Icp2D(ref)
    poses = np.full((len(scans), 3), np.nan); x = np.zeros(3); rms = np.full(len(scans), np.nan)
    for i in range(ref_index, len(scans), stride):
        P, _a, _r = to_xy(scans[i], meta, min_range=min_range)
        if len(P) < 50:
            continue
        x, st = icp.align(P, init=x if chain else (0, 0, 0))
        poses[i] = x; rms[i] = st['rms'] if st else np.nan
    return poses, rms


def fit_rotation_centre(poses):
    """poses (x, y, th) of the sensor in a fixed frame while the body rotates about a body-fixed point C:
    C_world = p(t) + R(th) q  ->  p(t) = C_world - R(th) q, linear in (C_world, q). q = rotation centre in the sensor frame."""
    ok = np.isfinite(poses).all(1); P = poses[ok]
    A, b = [], []
    for x, y, th in P:
        c, s = math.cos(th), math.sin(th)
        A += [[1, 0, -c, s], [0, 1, -s, -c]]; b += [x, y]
    sol, res, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
    pred = np.array(A) @ sol
    return sol[:2], sol[2:], float(np.sqrt(np.mean((pred - np.array(b)) ** 2)))


def T_lidar_to_body(xyz, yaw):
    """planar transform laser -> body for (x, y) and yaw"""
    return se2(xyz[0], xyz[1], yaw)


def body_poses_from_lidar(lp, lidar_xy, lidar_yaw):
    """lidar poses (in the lidar start frame) -> body poses in the body start frame."""
    T_bl = se2(lidar_xy[0], lidar_xy[1], lidar_yaw); T_lb = np.linalg.inv(T_bl)
    out = np.full_like(lp, np.nan)
    for i, (x, y, th) in enumerate(lp):
        if np.isfinite(x):
            out[i] = se2_params(T_bl @ se2(x, y, th) @ T_lb)
    return out
