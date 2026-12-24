#!/usr/bin/env python3
"""rs_compare.py <run A> <run B> [label]: behaviour equality of two risk-suite runs (RTF invariance / repeatability).

Compared in SIM time / along the lane (both from reconf_trace.csv + summary.json):
  arrival      sim time at which x first passes 3, 6, 9, 12, 15, 18, 21, 24 m (leg 0); tolerance max(3 s, 10 %)
  shape        width / mean lift / lean profile binned every 0.25 m along x on leg 0; RMS difference
               (tolerance 25 mm width, 10 mm lift, 15 mm lean)
  zones        per-zone ok flags must match; width_min / lift max within 30 / 12 mm
  outcome      legs, x reached at the common end time (+-1 m), number of BT stop episodes >= 2 s (equal)
Prints a table and writes compare_<label>.json next to run A.
"""
import csv, json, math, os, sys


def f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def load(d):
    T = [r for r in csv.DictReader(open(os.path.join(d, 'reconf_trace.csv')))] if os.path.exists(os.path.join(d, 'reconf_trace.csv')) else []
    S = json.load(open(os.path.join(d, 'summary.json')))
    return T, S


def arrivals(T):
    out = {}
    for X in (3, 6, 9, 12, 15, 18, 21, 24):
        out[X] = next((f(r['t']) for r in T if int(r['leg']) == 0 and f(r['x']) >= X), None)
    return out


def profile(T):
    b = {}
    for r in T:
        if int(r['leg']) != 0:
            continue
        k = round(f(r['x']) / 0.25)
        h = [f(r[q]) for q in ('h1', 'h2', 'h3', 'h4')]
        b.setdefault(k, []).append((f(r['width_mm']), sum(h) / 4, max(h) - min(h)))
    return {k: tuple(sum(v[i] for v in vs) / len(vs) for i in range(3)) for k, vs in b.items()}


def main(a, b, label):
    TA, SA = load(a); TB, SB = load(b); rows = []; ok = True

    def chk(name, va, vb, passed, note=''):
        nonlocal ok
        ok = ok and passed; rows.append(dict(check=name, a=va, b=vb, ok=passed, note=note))
    def tmove(T):   # reference: the sim time of the first motion (x > start + 0.3 m), so start-up delays do not count
        return next((f(r['t']) for r in T if f(r['x']) - f(T[0]['x']) > 0.3), f(T[0]['t'])) if T else 0
    t0a, t0b = tmove(TA), tmove(TB)
    A, B = arrivals(TA), arrivals(TB)
    for X in A:
        if A[X] is None and B[X] is None:
            continue
        if A[X] is None or B[X] is None:
            chk(f'arrival x>={X} m (sim s)', A[X] and round(A[X] - t0a, 1), B[X] and round(B[X] - t0b, 1), False, 'reached in one run only'); continue
        da, db = A[X] - t0a, B[X] - t0b
        chk(f'arrival x>={X} m (sim s)', round(da, 1), round(db, 1), abs(da - db) <= max(3.0, 0.1 * max(da, db)))
    PA, PB = profile(TA), profile(TB); common = sorted(set(PA) & set(PB))
    if common:
        for i, (nm, tol) in enumerate((('width_mm', 25), ('lift_mean_mm', 10), ('lean_mm', 15))):
            rms = math.sqrt(sum((PA[k][i] - PB[k][i]) ** 2 for k in common) / len(common))
            chk(f'profile RMS diff {nm} over {len(common) * 0.25:.1f} m', 0, round(rms, 1), rms <= tol, f'tol {tol}')
    for z in sorted(set(SA.get('zones', {})) | set(SB.get('zones', {}))):
        za, zb = SA['zones'].get(z, {}), SB['zones'].get(z, {})
        chk(f'zone {z} reached/ok', (za.get('reached'), za.get('ok')), (zb.get('reached'), zb.get('ok')),
            (za.get('reached'), za.get('ok')) == (zb.get('reached'), zb.get('ok')))
        if za.get('reached') and zb.get('reached'):
            chk(f'zone {z} width_min mm', za['width_min'], zb['width_min'], abs(za['width_min'] - zb['width_min']) <= 30)
            chk(f'zone {z} lift max mm', za['lift_mean_max'], zb['lift_mean_max'], abs(za['lift_mean_max'] - zb['lift_mean_max']) <= 12)
    tend = min(f(TA[-1]['t']) - t0a, f(TB[-1]['t']) - t0b) if TA and TB else 0
    xa = next((f(r['x']) for r in TA[::-1] if f(r['t']) - t0a <= tend), math.nan)
    xb = next((f(r['x']) for r in TB[::-1] if f(r['t']) - t0b <= tend), math.nan)
    chk(f'x at common end {tend:.0f} sim s', round(xa, 2), round(xb, 2), abs(xa - xb) <= 1.0 or (SA.get('legs') != SB.get('legs')) is False and abs(xa - xb) <= 1.0)
    chk('legs', SA.get('legs'), SB.get('legs'), SA.get('legs') == SB.get('legs'))
    sa = [e for e in SA.get('bt_episodes', []) if e['dur_s'] >= 2]; sb = [e for e in SB.get('bt_episodes', []) if e['dur_s'] >= 2]
    chk('BT stop episodes >= 2 s', [(e['branch'], e['x']) for e in sa], [(e['branch'], e['x']) for e in sb], len(sa) == len(sb))
    chk('stall count', len(SA.get('stalls', [])), len(SB.get('stalls', [])), len(SA.get('stalls', [])) == len(SB.get('stalls', [])))
    res = dict(a=a, b=b, rtf_a=SA.get('rtf'), rtf_b=SB.get('rtf'), ok=ok, rows=rows)
    json.dump(res, open(os.path.join(a, f'compare_{label}.json'), 'w'), indent=1, default=str)
    print(f"compare {os.path.basename(a)} (rtf {SA.get('rtf')}) vs {os.path.basename(b)} (rtf {SB.get('rtf')}): {'MATCH' if ok else 'DIFFER'}")
    for r in rows:
        print(f"  {'ok ' if r['ok'] else 'XX '} {r['check']}: {r['a']} | {r['b']} {r['note']}")
    return ok


if __name__ == '__main__':
    sys.exit(0 if main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'ab') else 1)
