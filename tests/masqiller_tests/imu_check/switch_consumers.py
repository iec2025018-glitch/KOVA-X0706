#!/usr/bin/env python3
"""Offline consumer impact of imu_accel_source gz -> kinematic (no sim; reads results/imu_*.npz + diagnose CSV).

For every consumer of IMU linear acceleration, replays the recorded gz and kinematic streams through the
consumer's own maths (imported where it is pure python, re-implemented line-for-line where it is a ROS node) and
reports the signal the consumer would see. Written for SWITCH_PLAN.md (11 Dec 2026).

  python3 switch_consumers.py            -> results/switch_consumers.json + results/switch_consumers.txt

Proxies (stated in SWITCH_PLAN.md): the EKF twist / wheel odometry is replaced by the GT body velocity (mu 1 lane,
no slip); /imu/data_fused by the single BMI088 stream /imu/a/data (rest offset removed, as calibration would);
wheel-command ramps by phase starts (+0.5 s ramp at 0.6 m/s^2 + cmd_steady_s 0.3 s).
"""
import gzip
import json
import math
import os
import sys

import numpy as np

sys.dont_write_bytecode = True       # importing terrain_proprioception must not write __pycache__ into ~/ros2_ws/src
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import imu_check_test as C  # noqa: E402

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_recovery/scripts'))
import terrain_proprioception as TP  # noqa: E402  (pure-python core; rclpy only imported inside main())

RES = os.path.join(HERE, 'results')
G = 9.80665
MOVING = ('drive_flat', 'stop_flat', 'climb', 'descend', 'stop2', 'spin_pos', 'stop3', 'spin_neg')
RAMP_PHASES = MOVING
SEGS = {'start_flat': ('drive_flat', 0.0, 1.5), 'stop_flat': ('stop_flat', 0.0, 2.0), 'climb': ('climb', 0.0, None),
        'descend': ('descend', 0.0, None), 'stop2': ('stop2', 0.0, None), 'spins': None}


def seg_mask(t, phases, name):
    if name == 'spins':
        return C.mask(t, C.window(phases, 'spin_pos'), C.window(phases, 'stop3'), C.window(phases, 'spin_neg'))
    lab, skip, dur = SEGS[name]
    return C.mask(t, C.window(phases, lab, skip, dur))


def gt_series(d, meta, key, t):
    """GT at times t for stream key: specific force f (sensor frame), roll, pitch, R (sensor->world), body-frame
    planar velocity and acceleration of base_footprint (wheel-odometry proxy)."""
    off = meta['offsets'][key]
    f, w, R, pos = C.gt_on_grid(d['gt'], t, off)
    r, p = C.mat_rp(R)
    gt = d['gt']; tt = gt[:, 0]; keep = np.concatenate([[True], np.diff(tt) > 1e-6]); gt = gt[keep]; tt = gt[:, 0]
    Rb = C.quat_to_mat(C.quat_continuous(gt[:, 4:8]))
    tm = 0.5 * (tt[1:] + tt[:-1]); v = np.diff(gt[:, 1:4], axis=0) / np.diff(tt)[:, None]
    vg = C.lowpass(C.interp(t, tm, v), 1.0 / np.median(np.diff(t)), 10.0)
    Rbg = C.quat_to_mat(C.interp(t, tt, C.quat_continuous(gt[:, 4:8])))
    vb = np.einsum('nji,nj->ni', Rbg, vg)                       # base_footprint velocity, body frame
    h = 0.005
    aw = (C.interp(t + h, tm, v) - C.interp(t - h, tm, v)) / (2 * h)
    aw = C.lowpass(aw, 1.0 / np.median(np.diff(t)), 10.0)
    ab = np.einsum('nji,nj->ni', Rbg, aw)                       # body-frame acceleration (dv/dt + w x v)
    return dict(f=f, roll=r, pitch=p, R=R, vb=vb, ab=ab)


def ramp_mask(t, phases, dur=0.8):
    m = np.zeros(len(t), bool)
    for lab, t0, t1 in phases:
        if lab in RAMP_PHASES:
            m |= (t >= t0) & (t <= t0 + dur)
    return m


# ------------------------------------------------------------------ terrain_proprioception observer (imported)
def proprio(stream, gts, phases, P_over=None, use_steady=True):
    P = dict(TP.DEFAULTS); P.update(P_over or {})
    ob = TP.Observer(P)
    t = stream[:, 0]
    rm = ramp_mask(t, phases)
    araw, apeak, af, innov, impact, coupled, alim = [], [], [], [], [], [], []
    for i in range(len(t)):
        q = tuple(stream[i, 7:11]); f = tuple(stream[i, 1:4]); g = tuple(stream[i, 4:7])
        v = (gts['vb'][i, 0], gts['vb'][i, 1])
        ctx = dict(cmd_steady=not (use_steady and rm[i]), lsq_rms=0.0, any_sat=False, any_droop=False,
                   stop_cmd=False, wheels_stopped=math.hypot(*v) < 0.005, v_req=math.hypot(*v))
        ob.imu(t[i], q, f, g, v, ctx, ts=t[i])
        araw.append(ob.araw[-1][1] if ob.araw else 0.0)
        apeak.append(ob.a_peak(t[i]))
        af.append(math.hypot(*ob.a_f))
        innov.append(ob.innov)
        coupled.append(ob.coupled)
        vn = math.hypot(*v)
        ux, uy = (v[0] / vn, v[1] / vn) if vn > 1e-3 else (1.0, 0.0)
        g_al = ob.g_b[0] * ux + ob.g_b[1] * uy
        a_l = P['a_body_max'] + max(0.0, -g_al)
        alim.append(a_l)
        impact.append(apeak[-1] > max(a_l, P['impact_acc']))
    return dict(araw=np.array(araw), apeak=np.array(apeak), af=np.array(af), innov=np.array(innov),
                impact=np.array(impact), coupled=np.array(coupled), alim=np.array(alim))


# ------------------------------------------------------------------ imu_complementary.py (re-implemented 1:1)
def complementary(stream, tau=1.0, gate=0.15, calib=2.0, ki=0.02, a_ref=None, ref_gate=None):
    """a_ref: optional body-frame motion acceleration (N,3) subtracted before the gravity tilt (compensation);
    ref_gate: optional m/s^2, skip the correction while |a_ref horizontal| > ref_gate."""
    r = p = y = 0.0; tp_ = None; t0 = None; b = [0.0, 0.0, 0.0]; acc = [0.0, 0.0, 0.0, 0]
    out = np.zeros((len(stream), 2)); used = np.zeros(len(stream), bool)
    for i, row in enumerate(stream):
        t = row[0]; ax, ay, az = row[1:4]
        if a_ref is not None and ref_gate is None:
            ax, ay, az = ax - a_ref[i, 0], ay - a_ref[i, 1], az - a_ref[i, 2]
        ra, pa = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
        if tp_ is None:
            r, p, tp_, t0 = ra, pa, t, t
        dt = min(max(t - tp_, 0.0), 0.1); tp_ = t
        w = row[4:7]
        if t - t0 < calib:
            if max(abs(v) for v in w) < 0.1:
                acc = [acc[0] + w[0], acc[1] + w[1], acc[2] + w[2], acc[3] + 1]
                n = acc[3]; b = [acc[0] / n, acc[1] / n, acc[2] / n]
            r, p = ra, pa
        gx, gy, gz = w[0] - b[0], w[1] - b[1], w[2] - b[2]
        cr, sr = math.cos(r), math.sin(r); cp = math.cos(p); tpp = math.tan(p) if abs(cp) > 1e-3 else 0.0
        r += dt * (gx + sr * tpp * gy + cr * tpp * gz)
        p += dt * (cr * gy - sr * gz)
        y += dt * ((sr * gy + cr * gz) / cp if abs(cp) > 1e-3 else 0.0)
        ok = abs(math.sqrt(ax * ax + ay * ay + az * az) - G) < gate * G
        if ref_gate is not None and a_ref is not None and math.hypot(a_ref[i, 0], a_ref[i, 1]) > ref_gate:
            ok = False
        if ok:
            a = dt / (tau + dt); er, ep = ra - r, pa - p
            r += a * er; p += a * ep
            b[0] -= ki * er * dt; b[1] -= ki * (cr * ep) * dt
        out[i] = (r, p); used[i] = ok
    return out, used


# ------------------------------------------------------------------ corner_leveler tilt_source accel
def accel_tilt(stream, tau=0.5):
    f = None; tp_ = None; out = np.zeros((len(stream), 2))
    for i, row in enumerate(stream):
        a = row[1:4]; t = row[0]
        if f is None:
            f = np.array(a, float)
        else:
            dt = min(max(t - tp_, 0.0), 0.2); k = dt / (tau + dt); f = f + k * (a - f)
        tp_ = t
        out[i] = (math.atan2(f[1], f[2]), math.atan2(-f[0], math.hypot(f[1], f[2])))
    return out


# ------------------------------------------------------------------ slip_odometry.py attitude + observer (1:1)
def slipodom(stream, gts, att_comp=True, tau=1.5, ki=0.02, k_obs=1.5):
    roll = pitch = 0.0; init = False; bxy = np.zeros(2); tp_ = None
    a_body = np.zeros(3); v_prev = None; v_obs = np.zeros(2); innov_f = 0.0
    att = np.zeros((len(stream), 2)); inn = np.zeros(len(stream))
    for i, row in enumerate(stream):
        t = row[0]; gyro = row[4:7]; acc = row[1:4]
        v = gts['vb'][i, :2]
        # wheel-twist body acceleration (slip_odometry: d/dt of the twist low-passed 0.08 s + w x v)
        if v_prev is not None and tp_ is not None and t > tp_:
            dtw = t - tp_
            dv = (v - v_prev) / dtw
            a_new = np.array([dv[0] - gyro[2] * v[1], dv[1] + gyro[2] * v[0], 0.0])
            a_body += min(1.0, dtw / 0.08) * (a_new - a_body)
        if init:
            dt = min(max(t - tp_, 0.0), 0.05)
            p_, q_, r_ = gyro[0] - bxy[0], gyro[1] - bxy[1], gyro[2]
            cr, sr = math.cos(roll), math.sin(roll); tpp = math.tan(pitch)
            roll += dt * (p_ + (q_ * sr + r_ * cr) * tpp); pitch += dt * (q_ * cr - r_ * sr)
            ax, ay, az = acc
            if att_comp:
                ax, ay, az = ax - a_body[0], ay - a_body[1], az - a_body[2]
            nrm = math.sqrt(ax * ax + ay * ay + az * az)
            if abs(nrm - G) < 0.15 * G:
                k = dt / tau
                er = math.atan2(ay, az) - roll; ep = math.atan2(-ax, math.hypot(ay, az)) - pitch
                roll += k * er; pitch += k * ep; bxy -= ki * dt * np.array([er, ep])
            # observer
            sr_, cr_, sp_, cp_ = math.sin(roll), math.cos(roll), math.sin(pitch), math.cos(pitch)
            g_b = G * np.array([-sp_, sr_ * cp_, cr_ * cp_])
            a_b = np.asarray(acc) - g_b
            dvo = np.array([a_b[0] + gyro[2] * v_obs[1], a_b[1] - gyro[2] * v_obs[0]])
            v_obs = v_obs + dt * dvo + (k_obs * dt) * (v - v_obs)
            if np.linalg.norm(v) < 0.004:
                v_obs[:] = 0.0
            innov_f += min(1.0, dt / 0.1) * (float(np.linalg.norm(v - v_obs)) - innov_f)
        else:
            ax, ay, az = acc; roll, pitch = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az)); init = True
        v_prev = v.copy(); tp_ = t
        att[i] = (roll, pitch); inn[i] = innov_f
    return att, inn


def tilt_err(est, gts):
    return np.degrees(np.maximum(np.abs(est[:, 0] - gts['roll']), np.abs(est[:, 1] - gts['pitch'])))


def stats_err(err, t, phases):
    mot = C.mask(t, *[C.window(phases, l) for l in MOVING])
    rest = C.mask(t, C.window(phases, 'rest_flat', 2.0, trim=0.2), C.window(phases, 'hold_slope', 2.0, trim=0.2))
    out = dict(rest_mean=float(np.mean(err[rest])), moving_rms=float(np.sqrt(np.mean(err[mot] ** 2))),
               moving_max=float(np.max(err[mot])))
    for s in ('stop_flat', 'climb', 'descend'):
        m = seg_mask(t, phases, s)
        out[f'max_{s}'] = float(np.max(err[m])) if m.any() else None
    return out


def clean(stream):
    return stream[np.concatenate([[True], np.diff(stream[:, 0]) > 1e-9])]


def run_source(src):
    meta, d = C.load(os.path.join(RES, f'imu_{src}.npz'))
    ph = meta['phases']
    t0 = d['gt'][0, 0] + 0.3; t1 = d['gt'][-1, 0] - 0.3
    S = {}
    imu = clean(d['imu']); imu = imu[(imu[:, 0] > t0) & (imu[:, 0] < t1)]
    ia = clean(d['imu_a']); ia = ia[(ia[:, 0] > t0) & (ia[:, 0] < t1)]
    filt = clean(d['filt']); filt = filt[(filt[:, 0] > t0) & (filt[:, 0] < t1)]
    g_imu = gt_series(d, meta, 'imu', imu[:, 0])
    g_ia = gt_series(d, meta, 'imu_a', ia[:, 0])
    g_filt = gt_series(d, meta, 'imu', filt[:, 0])
    # imu_a: remove the at-rest turn-on offset (calibration / imu_fusion would), gyro offset too
    wr = C.window(ph, 'rest_flat', 2.0, trim=0.2); mr = C.mask(ia[:, 0], wr)
    ia = ia.copy()
    ia[:, 1:4] -= np.mean(ia[mr, 1:4], 0) - np.mean(g_ia['f'][mr], 0)
    ia[:, 4:7] -= np.mean(ia[mr, 4:7], 0)
    t = imu[:, 0]

    # 1. raw signals: horizontal specific force minus gravity (GT-quaternion /imu/data), per segment
    S['proprio_gt_att'] = {}
    S['proprio_filt_att'] = {}
    for key, stream, gts in (('proprio_gt_att', imu, g_imu), ('proprio_filt_att', filt, g_filt)):
        for steady in (True, False):
            pr = proprio(stream, gts, ph, use_steady=steady)
            tag = 'with_cmd_steady' if steady else 'no_cmd_steady'
            seg = {}
            for s in SEGS:
                m = seg_mask(stream[:, 0], ph, s)
                if not m.any():
                    continue
                seg[s] = dict(araw_peak=float(np.max(pr['araw'][m])), araw_p95=float(np.percentile(pr['araw'][m], 95)),
                              af_peak=float(np.max(pr['af'][m])),
                              impact_frac=float(np.mean(pr['impact'][m])), impact_any=bool(pr['impact'][m].any()),
                              n_over_0p8=int(np.sum(pr['araw'][m] > 0.8)), n_over_1p0=int(np.sum(pr['araw'][m] > 1.0)),
                              innov_max=float(np.max(pr['innov'][m])), decoupled_frac=float(np.mean(~pr['coupled'][m])),
                              a_lim_min=float(np.min(pr['alim'][m])))
            S[key][tag] = seg
    # GT horizontal acceleration (anti-aliased), same segments
    S['gt_horiz'] = {}
    for s in SEGS:
        m = seg_mask(t, ph, s)
        if m.any():
            ah = np.hypot(g_imu['ab'][m, 0], g_imu['ab'][m, 1])
            S['gt_horiz'][s] = dict(peak=float(np.max(ah)), p95=float(np.percentile(ah, 95)))

    # 2. imu_complementary variants
    S['complementary'] = {}
    rec = C.quat_to_mat(C.quat_continuous(filt[:, 7:11])); rr, pp = C.mat_rp(rec)
    S['complementary']['recorded_node'] = stats_err(tilt_err(np.stack([rr, pp], 1), g_filt), filt[:, 0], ph)
    a_ref = np.zeros((len(imu), 3)); a_ref[:, :2] = g_imu['ab'][:, :2]
    # first-order 0.08 s low-pass on the reference, like slip_odometry's wheel-twist derivative
    for i in range(1, len(a_ref)):
        k = min(1.0, (t[i] - t[i - 1]) / 0.08); a_ref[i] = a_ref[i - 1] + k * (a_ref[i] - a_ref[i - 1])
    variants = {'baseline tau1.0 gate0.15g': dict(),
                'tau 2.0': dict(tau=2.0), 'tau 3.0': dict(tau=3.0),
                'gate 0.02g (|f|-g)': dict(gate=0.02), 'gate 0.005g (|f|-g)': dict(gate=0.005),
                'odom-accel compensation (tau 1.0)': dict(a_ref=a_ref),
                'odom-accel gate 0.1 m/s2 (tau 1.0)': dict(a_ref=a_ref, ref_gate=0.1),
                'compensation + tau 1.5': dict(a_ref=a_ref, tau=1.5)}
    for nm, kw in variants.items():
        est, used = complementary(imu, **kw)
        st = stats_err(tilt_err(est, g_imu), t, ph)
        st['corr_frac_moving'] = float(np.mean(used[C.mask(t, *[C.window(ph, l) for l in MOVING])]))
        S['complementary'][nm] = st
    # |f| - g during the flat stop: why a magnitude gate cannot see horizontal braking
    m = seg_mask(t, ph, 'stop_flat')
    S['complementary']['stop_flat_max_abs_norm_minus_g'] = float(np.max(np.abs(np.linalg.norm(imu[m, 1:4], axis=1) - C.G)))

    # 3. leveller tilt_source accel (accel_tau 0.5) on /imu/data and on imu_a (fused proxy)
    S['leveler_accel_tilt'] = {'imu_data': stats_err(tilt_err(accel_tilt(imu), g_imu), t, ph),
                               'imu_a_fused_proxy': stats_err(tilt_err(accel_tilt(ia), g_ia), ia[:, 0], ph)}
    # 4. slip_odometry on imu_a (fused proxy)
    S['slip_odometry'] = {}
    for comp in (True, False):
        att, inn = slipodom(ia, g_ia, att_comp=comp)
        st = stats_err(tilt_err(att, g_ia), ia[:, 0], ph)
        seg = {}
        for s in SEGS:
            mm = seg_mask(ia[:, 0], ph, s)
            if mm.any():
                seg[s] = float(np.max(inn[mm]))
        st['innov_max_by_seg'] = seg
        S['slip_odometry']['att_comp' if comp else 'no_att_comp'] = st
    # 5. feel_logger vibration (1 s windows, mean removed) and rt_metrics |a| / rough
    fl = {}
    for s in ('start_flat', 'stop_flat', 'climb', 'descend'):
        mm = seg_mask(t, ph, s); a = imu[mm, 1:4]
        if len(a) > 10:
            nwin = max(1, len(a) // 100); vals = []
            for k in range(nwin):
                w_ = a[k * 100:(k + 1) * 100]; w_ = w_ - w_.mean(0); vals.append(float(np.sqrt((w_ ** 2).sum(1).mean())))
            fl[s] = max(vals)
    S['feel_logger_acc_rms_max'] = fl
    nrm = np.linalg.norm(imu[:, 1:4], axis=1)
    mot = C.mask(t, *[C.window(ph, l) for l in MOVING])
    S['rt_metrics'] = dict(max_abs_a=float(np.max(nrm[mot])), n_rough_gt15=int(np.sum(nrm > 15.0)),
                           mean_abs_a_moving=float(np.mean(nrm[mot])))
    # 6. accel lag vs GT (5 Hz, x axis, flat drive + stop)
    wdf = C.mask(t, C.window(ph, 'drive_flat'), C.window(ph, 'stop_flat'))
    a_ = C.lowpass(imu[:, 1], 100.0)[wdf]; b_ = C.lowpass(g_imu['f'][:, 0], 100.0)[wdf]
    a_ = a_ - a_.mean(); b_ = b_ - b_.mean()
    lags = range(-10, 11)
    cc = [np.dot(a_[max(0, k):len(a_) + min(0, k)], b_[max(0, -k):len(b_) - max(0, k)]) for k in lags]
    k = int(np.argmax(cc)); lag = list(lags)[k]
    if 0 < k < len(cc) - 1:
        den = cc[k - 1] - 2 * cc[k] + cc[k + 1]
        lag += 0.5 * (cc[k - 1] - cc[k + 1]) / den if den else 0
    S['accel_lag_ms_vs_gt'] = float(lag * 10.0)
    return S


def gz_phase_raw():
    """diagnose 1 kHz CSV, sensor imu: raw (unfiltered) 100 Hz horizontal |a| the gz sampler shows at each of the
    10 sampling phases vs the kinematic output, in the flat stop and start (what the impact gate's raw peak sees)."""
    meta, _ = C.load(os.path.join(RES, 'imu_diagnose.npz'))
    ph = meta['phases']
    rows = []
    with gzip.open(os.path.join(RES, 'diagnose_steps.csv.gz'), 'rt') as fh:
        next(fh)
        for line in fh:
            c = line.rstrip('\n').split(',')
            if c[1] == 'imu':
                rows.append([float(v) for v in (c[0], *c[2:])])
    A = np.array(rows); t = A[:, 0]
    dart, kin, out = A[:, 1:4], A[:, 4:7], A[:, 7:10]
    res = {}
    for seg, w in (('stop_flat', C.window(ph, 'stop_flat', 0.0, 2.0)), ('start_flat', C.window(ph, 'drive_flat', 0.0, 1.5)),
                   ('climb', C.window(ph, 'climb')), ('descend', C.window(ph, 'descend'))):
        m = (t >= w[0]) & (t <= w[1])
        idx_all = np.where(m)[0]
        g_peaks, k_peaks, g_over = [], [], []
        for p0 in range(10):
            idx = idx_all[(idx_all - p0) % 10 == 0]
            hg = np.hypot(dart[idx, 0], dart[idx, 1]); hk = np.hypot(out[idx, 0], out[idx, 1])
            g_peaks.append(float(np.max(hg))); k_peaks.append(float(np.max(hk))); g_over.append(int(np.sum(hg > 1.0)))
        truth = C.lowpass(np.hypot(kin[m, 0], kin[m, 1]), 1000.0)
        res[seg] = dict(gz_raw_peak_by_phase=g_peaks, gz_n_over_1_by_phase=g_over, kin_raw_peak_by_phase=k_peaks,
                        truth_5hz_peak=float(np.max(truth)))
    return res


def main():
    out = {src: run_source(src) for src in ('gz', 'kinematic')}
    out['gz_phase_raw'] = gz_phase_raw()
    with open(os.path.join(RES, 'switch_consumers.json'), 'w') as fh:
        json.dump(out, fh, indent=1)
    L = []
    for src in ('gz', 'kinematic'):
        S = out[src]
        L.append(f'===== {src}')
        for key in ('proprio_gt_att', 'proprio_filt_att'):
            for tag, seg in S[key].items():
                L.append(f'-- terrain_proprioception observer ({key}, {tag})')
                for s, v in seg.items():
                    L.append(f'   {s:11s} araw peak {v["araw_peak"]:.3f} p95 {v["araw_p95"]:.3f} a_f peak {v["af_peak"]:.3f} '
                             f'>0.8:{v["n_over_0p8"]:3d} >1.0:{v["n_over_1p0"]:3d} impact {v["impact_frac"]:.2f} '
                             f'innov max {v["innov_max"]:.3f} decoupled {v["decoupled_frac"]:.2f} a_lim {v["a_lim_min"]:.2f}')
        L.append('-- GT horizontal accel: ' + ', '.join(f'{s} peak {v["peak"]:.3f} p95 {v["p95"]:.3f}' for s, v in S['gt_horiz'].items()))
        L.append('-- imu_complementary (deg: rest mean / moving rms / moving max / stop / climb / descend / corr frac)')
        for nm, v in S['complementary'].items():
            if isinstance(v, dict):
                L.append(f'   {nm:38s} {v["rest_mean"]:.3f} / {v["moving_rms"]:.3f} / {v["moving_max"]:.2f} / '
                         f'{v["max_stop_flat"]:.2f} / {v["max_climb"]:.2f} / {v["max_descend"]:.2f} / {v.get("corr_frac_moving", float("nan")):.2f}')
            else:
                L.append(f'   {nm}: {v:.4f}')
        for nm, v in S['leveler_accel_tilt'].items():
            L.append(f'-- leveller tilt_source accel {nm}: rest {v["rest_mean"]:.3f} moving rms {v["moving_rms"]:.3f} max {v["moving_max"]:.2f} '
                     f'(stop {v["max_stop_flat"]:.2f}, climb {v["max_climb"]:.2f}, descend {v["max_descend"]:.2f})')
        for nm, v in S['slip_odometry'].items():
            L.append(f'-- slip_odometry {nm}: rest {v["rest_mean"]:.3f} moving rms {v["moving_rms"]:.3f} max {v["moving_max"]:.2f} '
                     f'(stop {v["max_stop_flat"]:.2f}); innov max ' + ', '.join(f'{s} {x:.3f}' for s, x in v['innov_max_by_seg'].items()))
        L.append('-- feel_logger acc_rms max (1 s windows): ' + ', '.join(f'{s} {x:.3f}' for s, x in S['feel_logger_acc_rms_max'].items()))
        L.append(f'-- rt_metrics: max |a| moving {S["rt_metrics"]["max_abs_a"]:.3f}, n(|a|>15) {S["rt_metrics"]["n_rough_gt15"]}, '
                 f'mean |a| moving {S["rt_metrics"]["mean_abs_a_moving"]:.4f}')
        L.append(f'-- accel x lag vs GT (5 Hz, flat drive+stop): {S["accel_lag_ms_vs_gt"]:.1f} ms')
    L.append('===== gz sampler at all 10 phases (diagnose 1 kHz CSV, /imu/data raw 100 Hz horizontal |a|)')
    for s, v in out['gz_phase_raw'].items():
        L.append(f'   {s:11s} truth 5 Hz peak {v["truth_5hz_peak"]:.3f}; gz raw peak by phase '
                 + ' '.join(f'{x:.2f}' for x in v['gz_raw_peak_by_phase'])
                 + f'; gz samples >1.0 by phase {v["gz_n_over_1_by_phase"]}; kinematic raw peak '
                 + f'{min(v["kin_raw_peak_by_phase"]):.2f}-{max(v["kin_raw_peak_by_phase"]):.2f}')
    txt = '\n'.join(L)
    with open(os.path.join(RES, 'switch_consumers.txt'), 'w') as fh:
        fh.write(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
