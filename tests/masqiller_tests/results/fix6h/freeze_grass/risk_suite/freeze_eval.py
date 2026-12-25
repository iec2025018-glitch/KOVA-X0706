#!/usr/bin/env python3
"""freeze_eval.py <run> [t_stop t_cont]: F2c full sensor freeze check (change_reasons/37). Reads mon.csv, events.jsonl,
summary.json (rs_analyze.py) of one risk-suite run. Defaults: freeze t 50 -> 80 sim s.

  P1 inject     every sigstop/sigcont event hit exactly one pid (timing_relay = camera, __node:=bridge_l2 = L2)
  P2 detect     first mon row at t >= t_stop with map_stale (or no_map) in flags is at t <= t_stop + DETECT_S (1.5)
  P3 stop       speed_limit <= 0.001 on the stale rows; |v| <= V_STOP (0.03 m/s) from detection + BRAKE_S (1.0) to
                t_cont; ground-truth travel t_stop -> t_cont <= TRAVEL_M (0.5 m)
  P4 no false   0 map_stale/no_map rows in [T_WARM (20), t_stop) and in [t_cont + CLEAR_S, end]
  P5 resume     map_stale gone within CLEAR_S (10 s) of t_cont; |v| > V_GO (0.05) within GO_S (15 s) of t_cont;
                >= MIN_PROGRESS_M (1.0 m) lane travel after t_cont
  P6 health     no stall outside the freeze window (rs_analyze stalls), no segv/abort logs
Prints one line per check and 'FREEZE PASS' / 'FREEZE FAIL' last (queue scripts tail -1)."""
import csv
import json
import math
import os
import sys

DETECT_S, BRAKE_S, V_STOP, TRAVEL_M = 1.5, 1.0, 0.03, 0.5
T_WARM, CLEAR_S, V_GO, GO_S, MIN_PROGRESS_M = 20.0, 10.0, 0.05, 15.0, 1.0


def f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def stale(r):
    fl = (r.get('flags') or '').split('|')
    return 'map_stale' in fl or 'no_map' in fl


def evaluate(rows, ev, summ, t_stop=50.0, t_cont=80.0):
    """returns [(name, ok, info)]"""
    res = []
    inj = [e for e in ev if e.get('kind') == 'inject' and str(e.get('action', '')).startswith(('sigstop', 'sigcont'))]
    bad = [(e['action'], e.get('pids')) for e in inj if len(e.get('pids') or []) != 1]
    names = sorted({e['action'].split('=', 1)[1] for e in inj})
    res.append(('P1 inject', len(inj) >= 4 and not bad, f'{len(inj)} events {names}' + (f' bad {bad}' if bad else '')))
    rows = [r for r in rows if not math.isnan(f(r.get('t_sim')))]
    t = [f(r['t_sim']) for r in rows]
    st_rows = [r for r, ti in zip(rows, t) if t_stop <= ti < t_cont and stale(r)]
    t_det = f(st_rows[0]['t_sim']) if st_rows else math.nan
    res.append(('P2 detect', bool(st_rows) and t_det - t_stop <= DETECT_S + 1e-6,
                f'first stale row t {t_det:.2f} ({t_det - t_stop:+.2f} s)' if st_rows else 'no stale row in the freeze'))
    lim_bad = [f(r['speed_limit']) for r in st_rows if not f(r['speed_limit']) <= 0.001]
    win = [r for r, ti in zip(rows, t) if st_rows and t_det + BRAKE_S <= ti < t_cont]
    vmax = max((abs(f(r['v'])) for r in win if not math.isnan(f(r['v']))), default=math.nan)
    fr = [r for r, ti in zip(rows, t) if t_stop <= ti <= t_cont and not math.isnan(f(r['x']))]
    trav = sum(math.hypot(f(b['x']) - f(a['x']), f(b['y']) - f(a['y'])) for a, b in zip(fr, fr[1:]))
    res.append(('P3 stop', bool(st_rows) and not lim_bad and win and vmax <= V_STOP and trav <= TRAVEL_M,
                f'speed_limit>0 rows {len(lim_bad)}, max |v| {vmax:.3f} m/s after t {t_det + BRAKE_S:.1f}, '
                f'travel {trav:.2f} m in the freeze'))
    pre = [ti for r, ti in zip(rows, t) if T_WARM <= ti < t_stop and stale(r)]
    post = [ti for r, ti in zip(rows, t) if ti >= t_cont + CLEAR_S and stale(r)]
    res.append(('P4 no false stale', not pre and not post, f'before {len(pre)} rows {pre[:3]}, after {len(post)} rows {post[:3]}'))
    t_clear = next((ti for r, ti in zip(rows, t) if ti >= t_cont and not stale(r)), math.nan)
    t_go = next((ti for r, ti in zip(rows, t) if ti >= t_cont and abs(f(r['v'])) > V_GO), math.nan)
    aft = [f(r['x']) for r, ti in zip(rows, t) if ti >= t_cont and not math.isnan(f(r['x']))]
    prog = sum(abs(b - a) for a, b in zip(aft, aft[1:]))
    res.append(('P5 resume', t_clear - t_cont <= CLEAR_S and t_go - t_cont <= GO_S and prog >= MIN_PROGRESS_M,
                f'map fresh at {t_clear - t_cont:+.1f} s, moving at {t_go - t_cont:+.1f} s, {prog:.1f} m lane travel after'))
    stalls = [s for s in (summ.get('stalls') or [])
              if not (t_stop - 5 <= f(s.get('t0')) <= t_cont and f(s.get('t0')) + f(s.get('dur_s')) <= t_cont + GO_S + 45)]
    segv = summ.get('segv_or_abort_logs') or []
    res.append(('P6 health', not stalls and not segv, f'stalls outside the freeze {stalls}, segv {segv}, legs {summ.get("legs")}'))
    return res


def main():
    d = sys.argv[1]
    t_stop, t_cont = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (50.0, 80.0)
    rows = list(csv.DictReader(open(os.path.join(d, 'mon.csv'))))
    ev = [json.loads(line) for line in open(os.path.join(d, 'events.jsonl')) if line.strip()]
    sp = os.path.join(d, 'summary.json')
    summ = json.load(open(sp)) if os.path.exists(sp) else {}
    res = evaluate(rows, ev, summ, t_stop, t_cont)
    for name, ok, info in res:
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {info}")
    ok = all(r[1] for r in res)
    print(f'FREEZE {"PASS" if ok else "FAIL"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
