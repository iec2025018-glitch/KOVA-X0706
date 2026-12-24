#!/usr/bin/env python3
"""reps.py --base <dir>... --test <dir>... [--T 130] [--name lean]: trajectory equivalence of demo drives (reconf course).

Each run (rtf_work/logs/<tag>/reconf_trace.csv, 10 Hz, sim time) is aligned on its own motion start t0 (first x > 0.05 m;
the terrain-map wait before it depends on wall time) and resampled on tau = 0..T s (0.1 s).
  pose RMSE (time)  sqrt(mean((x-x_ref)^2 + (y-y_ref)^2)) over tau; x_ref,y_ref = mean BASE trajectory (base runs:
                    leave-one-out mean of the other base runs, so both groups are scored the same way)
  path RMSE         RMSE of y(x) against the base mean y(x) on x = 0.5..20 m (shape of the path, timing removed)
  events (tau, s)   narrow1: actual width <= 360 mm; pass1_exit: x >= 3.7; rock_lift: mean lift >= 55 mm;
                    slope_widen: width >= 600 mm; narrow2: target width <= 300 mm at x >= 17; blocked: first path_blocked;
                    x2/x5/x10/x15/x20: first x >= that many metres
  final             x, y, yaw at tau = T
Statistics: mean, 95 % t-interval per group; difference test - base with a Welch 95 % interval. "match" = the
difference interval contains 0 (no detectable difference at this n), with the base-vs-base spread shown alongside.
"""
import argparse, csv, json, math, os, re
import numpy as np

T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
       12: 2.179, 15: 2.131, 20: 2.086, 30: 2.042}


def tq(df):
    df = max(1, int(math.floor(df)))
    return T95.get(df) or T95[max(k for k in T95 if k <= df)]


def load(d, T):
    R = list(csv.DictReader(open(os.path.join(d, 'reconf_trace.csv'))))
    R = [r for r in R if r['leg'] == '0']
    f = lambda k: np.array([float(r[k]) for r in R])  # noqa: E731
    t, x, y = f('t'), f('x'), f('y')
    i0 = int(np.argmax(x > 0.05)); t0 = t[i0]
    tau = np.arange(0, T + 1e-9, 0.1)
    I = lambda v: np.interp(t0 + tau, t, v)  # noqa: E731
    yaw = np.unwrap(np.radians(f('yaw')))
    h = (f('h1') + f('h2') + f('h3') + f('h4')) / 4
    run = dict(name=os.path.basename(d.rstrip('/')), t0=t0, tau=tau, x=I(x), y=I(y), yaw=I(yaw), w=I(f('width_mm')),
               h=I(h), complete=(t[-1] - t0) >= T, t_end=t[-1] - t0)
    tt = t - t0; wt = f('target_width_mm'); br = [r['branch'] for r in R]
    def first(mask, pre=False):            # pre: the event may come before the motion start (negative tau)
        idx = np.nonzero(mask & ((tt > -1e9) if pre else (tt >= 0)))[0]
        return float(tt[idx[0]]) if len(idx) else None
    run['ev'] = dict(narrow1=first(f('width_mm') <= 360, pre=True), pass1_exit=first(x >= 3.7), rock_lift=first((h >= 55) & (x >= 5)),
                     slope_widen=first(f('width_mm') >= 600), narrow2=first((wt <= 300) & (x >= 17)),
                     blocked=first(np.array([b == 'path_blocked' for b in br])),
                     **{f'x{m}': first(x >= m) for m in (2, 5, 10, 15, 20)})
    xs = np.arange(0.5, 20.0, 0.1)
    # y as a function of x on the outbound drive: monotone envelope of x (the robot may back up a little)
    xm = np.maximum.accumulate(x); keep = np.concatenate([[True], np.diff(xm) > 1e-4])
    run['xs'], run['yx'] = xs, np.interp(xs, xm[keep], y[keep], left=np.nan, right=np.nan)
    run['final'] = dict(x=float(run['x'][-1]), y=float(run['y'][-1]), yaw_deg=float(np.degrees(run['yaw'][-1])))
    m = re.search(r'REPORT (.*)', open(os.path.join(os.path.dirname(d.rstrip('/')), '..', 'results',
                                                   run['name'] + '.txt')).read()) if os.path.exists(
        os.path.join(os.path.dirname(d.rstrip('/')), '..', 'results', run['name'] + '.txt')) else None
    rep = json.loads(m.group(1)) if m else {}
    run['rtf'], run['cpu'] = rep.get('rtf'), rep.get('cpu_s_per_sim_s')
    try:
        run['prov'] = open(os.path.join(d, 'provenance.txt')).read()
    except OSError:
        run['prov'] = ''
    return run


def ci(v):
    v = np.array([a for a in v if a is not None and not (isinstance(a, float) and math.isnan(a))], float)
    if len(v) == 0:
        return None, None, 0
    if len(v) == 1:
        return float(v[0]), None, 1
    return float(v.mean()), float(tq(len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))), len(v)


def welch(a, b):
    a = np.array([v for v in a if v is not None], float); b = np.array([v for v in b if v is not None], float)
    if len(a) < 2 or len(b) < 2:
        return None, None
    va, vb = a.var(ddof=1) / len(a), b.var(ddof=1) / len(b)
    d = b.mean() - a.mean(); se = math.sqrt(va + vb)
    if se == 0:
        return float(d), 0.0
    df = (va + vb) ** 2 / (va ** 2 / (len(a) - 1) + vb ** 2 / (len(b) - 1))
    return float(d), float(tq(df) * se)


def fmt(m, h, n=None):
    if m is None:
        return 'n/a'
    return f'{m:.3f}' + (f' ± {h:.3f}' if h is not None else '') + (f' (n={n})' if n is not None else '')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', nargs='+', required=True); ap.add_argument('--test', nargs='+', required=True)
    ap.add_argument('--T', type=float, default=130.0); ap.add_argument('--name', default='lean')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    B = [load(d, a.T) for d in a.base]; X = [load(d, a.T) for d in a.test]
    short = [r['name'] for r in B + X if not r['complete']]          # shorter than T: excluded, listed
    B = [r for r in B if r['complete']]; X = [r for r in X if r['complete']]
    ref = lambda runs, k: np.mean([r[k] for r in runs], axis=0)  # noqa: E731
    def rmse_t(r, refruns):
        return float(np.sqrt(np.mean((r['x'] - ref(refruns, 'x')) ** 2 + (r['y'] - ref(refruns, 'y')) ** 2)))
    def rmse_p(r, refruns):
        yr = np.nanmean([q['yx'] for q in refruns], axis=0); d = r['yx'] - yr
        return float(np.sqrt(np.nanmean(d ** 2)))
    for r in B:
        others = [q for q in B if q is not r]
        r['rmse_t'], r['rmse_p'] = rmse_t(r, others), rmse_p(r, others)
    for r in X:
        r['rmse_t'], r['rmse_p'] = rmse_t(r, B), rmse_p(r, B)
    L = [f'# Trajectory equivalence: base (n={len(B)}) vs {a.name} (n={len(X)}), reconf course, first {a.T:.0f} sim s '
         'after motion start', '', 'mean ± 95 % CI half-width; diff = test - base (Welch 95 %); match = diff CI '
         'contains 0', '', f'| metric | base | {a.name} | diff | match |', '|---|---|---|---|---|']
    def row(name, fb, fx):
        vb, vx = [fb(r) for r in B], [fx(r) for r in X]
        mb, hb, nb = ci(vb); mx, hx, nx = ci(vx); d, hd = welch(vb, vx)
        ok = 'n/a' if d is None else ('yes' if abs(d) <= hd else 'NO')
        L.append(f'| {name} | {fmt(mb, hb, nb)} | {fmt(mx, hx, nx)} | {fmt(d, hd)} | {ok} |')
    row('pose RMSE vs base mean, time-aligned (m)', lambda r: r['rmse_t'], lambda r: r['rmse_t'])
    row('path RMSE y(x) vs base mean (m)', lambda r: r['rmse_p'], lambda r: r['rmse_p'])
    for k in B[0]['ev']:
        row(f'event {k} (s after start)', lambda r, k=k: r['ev'][k], lambda r, k=k: r['ev'][k])
    for k in ('x', 'y', 'yaw_deg'):
        row(f'final {k} at tau={a.T:.0f} s', lambda r, k=k: r['final'][k], lambda r, k=k: r['final'][k])
    row('RTF over the drive', lambda r: r['rtf'], lambda r: r['rtf'])
    row('CPU-s per sim-s', lambda r: r['cpu'], lambda r: r['cpu'])
    L += ['', '| run | t0 | complete | rmse_t | rmse_p | final x | blocked | rtf | cpu/sim-s |', '|---|---|---|---|---|---|---|---|---|']
    for r in B + X:
        L.append(f"| {r['name']} | {r['t0']:.1f} | {r['complete']} | {r['rmse_t']:.3f} | {r['rmse_p']:.4f} | "
                 f"{r['final']['x']:.2f} | {r['ev']['blocked']} | {r['rtf']} | {r['cpu']} |")
    provs = {r['name']: r['prov'] for r in B + X}
    ps = {}
    for n, p in provs.items():
        key = '\n'.join(l for l in p.splitlines() if not l.startswith('MASQILLER_DRIVE') and 'FROZEN' not in l)
        ps.setdefault(key, []).append(n)
    L += ['', f'excluded (trace shorter than T): {short or "none"}']
    L += ['', f'provenance groups (motor yaml / URDF / spawn launch / robot scripts md5): {len(ps)}'] + \
         [f'- {", ".join(v)}' for v in ps.values()]
    txt = '\n'.join(L)
    print(txt)
    if a.out:
        open(a.out, 'w').write(txt + '\n')


if __name__ == '__main__':
    main()
