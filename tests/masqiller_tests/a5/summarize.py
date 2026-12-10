"""Summarise a5 drive_test runs: python3 summarize.py TAG[:mass_kg] ...  (CSV files in a5/results/<TAG>.csv)
Prints step metrics, the effort-scale check (sum of wheel efforts / r vs m a in the 0.2-0.8 s window of every
ramp) and a 0.25 s series of mean wheel speed / command / motor current / battery voltage for the step."""
import csv, json, os, sys
import numpy as np

L = ['front_left', 'front_right', 'rear_left', 'rear_right']
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


def load(tag):
    r = list(csv.DictReader(open(os.path.join(D, f'{tag}.csv'))))
    f = lambda k: np.array([float(x[k]) for x in r])
    return dict(t=f('t'), ph=np.array([x['phase'] for x in r]),
                w=np.c_[[f(f'w_{l}') for l in L]].T, e=np.c_[[f(f'eff_{l}') for l in L]].T,
                req=np.c_[[f(f'req_{l}') for l in L]].T, cmd=np.c_[[f(f'cmd_{l}') for l in L]].T,
                im=np.c_[[f(f'imot_{l}') for l in L]].T, tl=np.c_[[f(f'tauL_{l}') for l in L]].T,
                v=f('bat_v'), i=f('bat_i'), soc=f('soc'))


def summary(tag, mass):
    d = load(tag); t, ph = d['t'], d['ph']; wm = d['w'].mean(1)
    acc = np.gradient(wm, t)
    out = dict(tag=tag)
    ratios = []
    for name in sorted(set(ph)):
        m = ph == name
        if not m.any() or name in ('rest',): continue
        tt = t[m] - t[m][0]; k = m.copy(); k[m] = (tt >= 0.2) & (tt < 0.8)
        a = acc[k].mean()
        if abs(a) > 5:
            exp = mass / 4 * a * 0.04 * 0.04 + 1.45e-4 * a
            ratios.append(round(float(d['e'][k].sum(1).mean() / 4 / exp), 3))
    out['effort_ratio_windows'] = ratios
    s = ph == 'step'; ts = t[s][0]; tt = t[s] - ts; ww = wm[s]
    fin = ww[tt > tt[-1] - 3].mean()
    first = lambda th: (round(float(tt[np.nonzero(ww >= th)[0][0]]), 3) if (ww >= th).any() else None)
    out['step'] = dict(final=round(float(fin), 3), top=round(float(ww.max()), 3), t10=first(0.1 * fin),
                       t90=first(0.9 * fin), t_14=first(14.0), t_12=first(12.0))
    # smoothness of the rise: largest dip below the running maximum, and accel sign changes (> 2 rad/s^2 swings)
    out['step']['max_dip'] = round(float(np.max(np.maximum.accumulate(ww) - ww)), 3)
    k = 10; sm = np.convolve(ww, np.ones(k) / k, 'same'); a = np.gradient(sm, tt)
    rise = (tt > 0.1) & (sm < 0.97 * fin)
    sg = np.sign(a[rise][np.abs(a[rise]) > 2.0]); out['step']['accel_sign_changes'] = int(np.sum(sg[1:] != sg[:-1]))
    g = np.arange(0, min(tt[-1], 4.0), 0.25)
    out['series_t'] = [round(float(x), 2) for x in g]
    out['series_w'] = [round(float(np.interp(x, tt, ww)), 2) for x in g]
    out['series_req'] = [round(float(np.interp(x, tt, d['req'][s].mean(1))), 2) for x in g]
    if np.isfinite(d['cmd'][s]).all():
        out['series_cmd'] = [round(float(np.interp(x, tt, d['cmd'][s].mean(1))), 2) for x in g]
        out['series_imot'] = [round(float(np.interp(x, tt, d['im'][s].mean(1))), 3) for x in g]
        out['series_vbat'] = [round(float(np.interp(x, tt, d['v'][s])), 3) for x in g]
        out['imot_peak_step'] = round(float(np.nanmax(d['im'][s].mean(1))), 3)
        out['vbat_min_step'] = round(float(np.nanmin(d['v'][s])), 3)
        # smoothness: wheel speed minus command after the ramp
        late = s & (t - ts > 1.5)
        out['track_rms_after_ramp'] = round(float(np.sqrt(np.mean((d['w'][late] - d['cmd'][late]) ** 2))), 4)
    return out


if __name__ == '__main__':
    for a in sys.argv[1:]:
        tag, _, m = a.partition(':')
        print(json.dumps(summary(tag, float(m or 14.96))))
