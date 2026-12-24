"""Per-patch terrain features (colour + texture + optional depth roughness), numpy/OpenCV only.

Shared by the training scripts (~/swerve_metrics/masqiller_tests/vision) and the ROS node, so both compute
exactly the same vector. Everything is vectorised over a regular patch grid: whole-image maps are computed once,
then reduced per block with reshapes and bincounts (no Python loop over patches).

Feature vector (N_RGB = 39, + N_DEPTH = 3 with depth):
  colour  Lab mean (3), Lab std (3), rg chromaticity (2), excess green (1), saturation mean/std (2),
          hue histogram weighted by saturation (9)
  texture gradient magnitude mean/std (2), gradient / brightness (1), structure-tensor coherence (1) and
          orientation cos2t/sin2t (2), |Laplacian| mean (1), DoG band energy (1), uniform-LBP(8,1) histogram (10)
  scale   log of the ground range of the patch centre (1): ties texture scale to metres
  depth   plane-fit residual RMS (m), residual / range, ground-normal tilt (rad)    [optional]
"""
import math

import cv2
import numpy as np

HUE_BINS = 9
N_RGB = 39
N_DEPTH = 3
FEATURE_NAMES = (['L_mean', 'a_mean', 'b_mean', 'L_std', 'a_std', 'b_std', 'r_chroma', 'g_chroma', 'exg', 's_mean',
                  's_std'] + [f'hue{i}' for i in range(HUE_BINS)] +
                 ['grad_mean', 'grad_std', 'grad_rel', 'coherence', 'orient_c', 'orient_s', 'lap', 'dog'] +
                 [f'lbp{i}' for i in range(10)] + ['log_range'])
DEPTH_NAMES = ['rough_rms', 'rough_rel', 'tilt']


def _uniform_lut():
    lut = np.zeros(256, np.uint8)
    for c in range(256):
        b = [(c >> i) & 1 for i in range(8)]
        trans = sum(b[i] != b[(i + 1) % 8] for i in range(8))
        lut[c] = sum(b) if trans <= 2 else 9          # 0..8 uniform patterns (by #ones), 9 = non-uniform
    return lut


LBP_LUT = _uniform_lut()


def lbp_codes(g):
    """Uniform LBP(8, 1) bin index (0..9) of a uint8/float image; border pixels get bin 9."""
    g = g.astype(np.int16)
    c = g[1:-1, 1:-1]
    code = np.zeros(c.shape, np.uint8)
    offs = [(-1, -1), (-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1)]
    H, W = g.shape
    for k, (dy, dx) in enumerate(offs):
        n = g[1 + dy:H - 1 + dy, 1 + dx:W - 1 + dx]
        code |= ((n >= c).astype(np.uint8) << k)
    out = np.full(g.shape, 9, np.uint8)
    out[1:-1, 1:-1] = LBP_LUT[code]
    return out


def _blocks(x, P):
    """(R*P, C*P[, ch]) -> (R, C, P*P[, ch])"""
    R, C = x.shape[0] // P, x.shape[1] // P
    if x.ndim == 2:
        return x[:R * P, :C * P].reshape(R, P, C, P).transpose(0, 2, 1, 3).reshape(R, C, P * P)
    return x[:R * P, :C * P].reshape(R, P, C, P, -1).transpose(0, 2, 1, 3, 4).reshape(R, C, P * P, -1)


def _block_hist(idx, P, nb, weights=None):
    """Per-block histogram of integer map idx (values 0..nb-1), normalised to sum 1."""
    R, C = idx.shape[0] // P, idx.shape[1] // P
    b = _blocks(idx, P).reshape(R * C, -1).astype(np.int64)
    off = (np.arange(R * C) * nb)[:, None]
    w = None if weights is None else _blocks(weights, P).reshape(R * C, -1).ravel()
    h = np.bincount((b + off).ravel(), weights=w, minlength=R * C * nb).reshape(R, C, nb).astype(np.float32)
    return h / np.maximum(h.sum(-1, keepdims=True), 1e-6)


def patch_features(rgb, P, row0=0, log_range=None, depth=None, K=None, R_base_cam=None):
    """Features of the P x P patches of rgb[row0:] (uint8 RGB).

    log_range: (R, C) log ground range per patch (or None -> 0); depth: float32 metres in the colour camera's
    pixel grid (full image, same size as rgb) or None; K = (fx, fy, cx, cy) and R_base_cam (optical -> base
    rotation) are needed for the depth features.
    Returns F (R, C, n_feat) float32 for the patch grid starting at row0.
    """
    img = rgb[row0:]
    R, C = img.shape[0] // P, img.shape[1] // P
    img = img[:R * P, :C * P]
    f32 = np.float32
    lab = cv2.cvtColor(img, cv2.COLOR_RGB2Lab)
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    lb = _blocks(lab, P).astype(f32)
    lab_m, lab_s = lb.mean(2), lb.std(2)
    rgbf = _blocks(img, P).astype(f32)
    ssum = rgbf.sum(-1) + 1.0
    rch = (rgbf[..., 0] / ssum).mean(2)
    gch = (rgbf[..., 1] / ssum).mean(2)
    exg = ((2 * rgbf[..., 1] - rgbf[..., 0] - rgbf[..., 2]) / ssum).mean(2)
    S = hsv[..., 1].astype(f32) / 255.0
    sb = _blocks(S, P)
    s_m, s_s = sb.mean(2), sb.std(2)
    hbin = (hsv[..., 0].astype(np.int32) * HUE_BINS // 180).clip(0, HUE_BINS - 1)
    hue_h = _block_hist(hbin, P, HUE_BINS, weights=S)
    gray = lab[..., 0]
    gf = gray.astype(f32)
    gx = cv2.Sobel(gf, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gf, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    mb = _blocks(mag, P)
    g_m, g_s = mb.mean(2), mb.std(2)
    g_rel = g_m / (lab_m[..., 0] + 10.0)
    jxx, jyy, jxy = _blocks(gx * gx, P).mean(2), _blocks(gy * gy, P).mean(2), _blocks(gx * gy, P).mean(2)
    tr = jxx + jyy + 1e-3
    coh = np.sqrt((jxx - jyy) ** 2 + 4 * jxy ** 2) / tr
    oc, os_ = (jxx - jyy) / tr, 2 * jxy / tr
    lap = _blocks(np.abs(cv2.Laplacian(gf, cv2.CV_32F, ksize=1)), P).mean(2)
    b1 = cv2.GaussianBlur(gf, (0, 0), 1.0)
    b2 = cv2.GaussianBlur(b1, (0, 0), 2.0)
    dog = _blocks(np.abs(b1 - b2), P).mean(2)
    lbp_h = _block_hist(lbp_codes(gray), P, 10)
    lr = np.zeros((R, C), f32) if log_range is None else log_range.astype(f32)
    feats = [lab_m, lab_s, rch[..., None], gch[..., None], exg[..., None], s_m[..., None], s_s[..., None], hue_h,
             g_m[..., None], g_s[..., None], g_rel[..., None], coh[..., None], oc[..., None], os_[..., None],
             lap[..., None], dog[..., None], lbp_h, lr[..., None]]
    if depth is not None:
        feats.append(depth_features(depth[row0:row0 + R * P, :C * P], P, K, R_base_cam, row0))
    return np.concatenate(feats, -1).astype(f32)


def depth_features(D, P, K, R_bc, row0=0):
    """Plane fit per patch in base orientation: height h = a x + b y + c; residual RMS, RMS / range, tilt."""
    fx, fy, cx, cy = K
    H, W = D.shape
    v, u = np.mgrid[row0:row0 + H, 0:W].astype(np.float32)
    ok = np.isfinite(D) & (D > 0.15) & (D < 9.5)
    Dz = np.where(ok, D, 0).astype(np.float32)
    pts = np.stack([(u - cx) / fx * Dz, (v - cy) / fy * Dz, Dz], -1) @ np.asarray(R_bc, np.float32).T
    x, y, h = pts[..., 0], pts[..., 1], pts[..., 2]
    w = ok.astype(np.float32)
    S = lambda a: _blocks(a * w, P).sum(2)                           # noqa: E731
    n = S(np.ones_like(x))
    Sx, Sy, Sh = S(x), S(y), S(h)
    Sxx, Sxy, Syy, Sxh, Syh, Shh = S(x * x), S(x * y), S(y * y), S(x * h), S(y * h), S(h * h)
    A = np.stack([np.stack([Sxx, Sxy, Sx], -1), np.stack([Sxy, Syy, Sy], -1), np.stack([Sx, Sy, n], -1)], -2)
    rhs = np.stack([Sxh, Syh, Sh], -1)
    A = A + np.eye(3, dtype=np.float32) * 1e-6
    good = n > 0.3 * P * P
    theta = np.zeros_like(rhs)
    theta[good] = np.linalg.solve(A[good].astype(np.float64), rhs[good].astype(np.float64)[..., None])[..., 0]
    rss = np.maximum(Shh - (theta * rhs).sum(-1), 0)
    rms = np.sqrt(rss / np.maximum(n, 1))
    rng = np.sqrt(S(x * x + y * y + h * h) / np.maximum(n, 1))
    tilt = np.arctan(np.hypot(theta[..., 0], theta[..., 1]))
    out = np.stack([rms, rms / np.maximum(rng, 0.2), tilt], -1)
    out[~good] = -1.0
    return out.astype(np.float32)


def ground_range_grid(shape, P, row0, K, R_bc, t_bc, max_range=8.0):
    """Ground-plane (base z = 0) intersection of every patch-centre ray.

    Returns (rng (R, C) metres from the camera or nan, xy (R, C, 2) in the base frame or nan)."""
    fx, fy, cx, cy = K
    R, C = (shape[0] - row0) // P, shape[1] // P
    v = row0 + (np.arange(R) + 0.5) * P
    u = (np.arange(C) + 0.5) * P
    uu, vv = np.meshgrid(u, v)
    ray = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu)], -1) @ np.asarray(R_bc).T
    t = np.asarray(t_bc, float)
    with np.errstate(divide='ignore', invalid='ignore'):
        s = -t[2] / ray[..., 2]
    hit = (ray[..., 2] < -1e-3) & (s > 0)
    pts = t + ray * s[..., None]
    rng = np.linalg.norm(pts - t, axis=-1)
    hit &= rng < max_range
    rng = np.where(hit, rng, np.nan)
    xy = np.where(hit[..., None], pts[..., :2], np.nan)
    return rng, xy


def first_ground_row(shape, P, K, R_bc, t_bc, max_range=8.0):
    """First patch row whose centre (image middle column) hits the ground within max_range."""
    fx, fy, cx, cy = K
    for r in range(shape[0] // P):
        v = (r + 0.5) * P
        ray = np.asarray(R_bc) @ np.array([0.0, (v - cy) / fy, 1.0])
        if ray[2] < -1e-3 and -t_bc[2] / ray[2] * np.linalg.norm(ray) < max_range:
            return r * P
    return shape[0]


def optical_to_link():
    """Rotation optical (z fwd, x right, y down) -> link (x fwd, y left, z up)."""
    return np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
