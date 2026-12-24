#!/usr/bin/env python3
"""risk_suite analyzer: rs_analyze.py <run dir> [--json]  ->  summary.json in the run dir + a readable verdict.

Criteria (reconf_demo / yosemite_reconf lane, x along the lane):
  progress      legs completed (out + back = 1 lap), distance driven, mean speed while moving
  stalls        windows of >= STALL_S sim s with < 0.2 m progress away from the lane ends (and not in a scripted wait)
  false stops   BT branch path_blocked / failed episodes: position, duration
  reconfig      per zone: narrowed before / in passages (width < home), body raised on rocks, widened + lean on slope
  wild motion   |lateral offset| > 0.6 m, |yaw rate| > 2 rad/s, |v| > 1.1 m/s, stability margin < 0
  health        processes that died before the end (mem.csv), Tracebacks / 'process has died' / segfaults in the logs,
                log spam (lines per sim minute per log), RSS growth per process (MB per sim minute, 2nd half vs 1st)
  motor/battery peak and p99 motor current vs the VNH5019 12 A continuous / 30 A peak, SoC drain per sim minute, BMS cut
  rtf           sim seconds per wall second (from mon.csv)
"""
import csv, glob, json, math, os, re, sys
from collections import defaultdict

STALL_S = 45.0
TURN = False   # DEMO_TURN=1 runs turn round at the ends: the heading is 0 or 180 deg
ZONES = {'reconf': [('passage1', 2.5, 3.7, 'passage', 620), ('rocks', 7.5, 9.0, 'rocks', 90), ('slope', 12.5, 17.5, 'slope', 20),
                    ('passage2', 21.0, 22.2, 'passage', 560)],
         'yosemite_reconf': [('logs_gap', 2.8, 4.0, 'passage', 620), ('rocks', 8.6, 10.0, 'rocks', 90), ('bank', 12.6, 24.1, 'slope', 15)]}
HOME_W = 476


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def main(d):
    prov = open(os.path.join(d, 'provenance.txt')).read() if os.path.exists(os.path.join(d, 'provenance.txt')) else ''
    world = re.search(r'world (\S+)', prov).group(1) if 'world ' in prov else 'reconf'
    ends = (0.0, {'yosemite_reconf': 24.6, 'yosemite_meadow': 15.0}.get(world, 24.5))
    S = dict(run=os.path.basename(d.rstrip('/')), world=world, verdict={}, notes=[])
    global TURN
    TURN = 'DEMO_TURN=1' in prov
    vj = os.path.join(d, 'version.json')
    S['version'] = json.load(open(vj)) if os.path.exists(vj) else None
    rows = list(csv.DictReader(open(os.path.join(d, 'mon.csv')))) if os.path.exists(os.path.join(d, 'mon.csv')) else []
    ev = [json.loads(l) for l in open(os.path.join(d, 'events.jsonl'))] if os.path.exists(os.path.join(d, 'events.jsonl')) else []
    S['end'] = next((e for e in ev[::-1] if e['kind'] == 'end'), None)
    S['injections'] = [e for e in ev if e['kind'].startswith('inject')]
    rows = [r for r in rows if not math.isnan(fnum(r['x']))]
    if len(rows) < 4:
        S['verdict']['started'] = 'FAIL'; S['notes'].append('no pose rows: the stack / lap driver never ran')
        return S
    S['verdict']['started'] = 'PASS'
    t = [fnum(r['t_sim']) for r in rows]; tw = [fnum(r['t_wall']) for r in rows]; x = [fnum(r['x']) for r in rows]
    y = [fnum(r['y']) for r in rows]
    S['sim_s'] = round(t[-1] - t[0], 1); S['wall_s'] = round(tw[-1] - tw[0], 1)
    S['rtf'] = round(S['sim_s'] / max(S['wall_s'], 1e-6), 3)
    legs = max([int(fnum(rows[-1]['leg']))] + [int(e['leg']) for e in ev if e.get('kind') == 'leg'])  # last leg event comes after the last row
    S['legs'] = legs; S['laps'] = legs / 2
    dist = sum(abs(x[i + 1] - x[i]) for i in range(len(x) - 1)); S['dist_m'] = round(dist, 1); S['x_max'] = round(max(x), 2)
    S['first_move_sim_s'] = next((round(t[i] - t[0], 1) for i in range(len(x)) if abs(x[i] - x[0]) > 0.3), None)
    # stalls: windows with < 0.2 m progress (not within 0.6 m of a lane end), after the first move
    stalls = []; i0 = 0; start = next((i for i in range(len(x)) if abs(x[i] - x[0]) > 0.3), None)
    if start is not None:
        i0 = start
        for i in range(start, len(x)):
            if abs(x[i] - x[i0]) > 0.2:
                if t[i - 1] - t[i0] >= STALL_S and min(abs(x[i0] - e) for e in ends) > 0.6:
                    stalls.append(dict(x=round(x[i0], 2), t0=round(t[i0], 1), dur_s=round(t[i - 1] - t[i0], 1), ended=True,
                                       branch=rows[i0]['branch'], reasons=rows[i0]['reasons'], flags=rows[i0]['flags']))
                i0 = i
        if t[-1] - t[i0] >= STALL_S and min(abs(x[i0] - e) for e in ends) > 0.6:
            j = len(rows) - 1
            stalls.append(dict(x=round(x[i0], 2), t0=round(t[i0], 1), dur_s=round(t[-1] - t[i0], 1), ended=False,
                               branch=rows[j]['branch'], reasons=rows[j]['reasons'], flags=rows[j]['flags'], speed_limit=rows[j]['speed_limit']))
    S['stalls'] = stalls
    # BT stop episodes
    eps = []; cur = None
    for r, ti, xi in zip(rows, t, x):
        b = r['branch']
        if b in ('path_blocked', 'impassable', 'failed', 'recovery', 'wheel_fault', 'safety', 'margin_critical'):
            if cur is None or cur['branch'] != b:
                cur = dict(branch=b, x=round(xi, 2), t0=round(ti, 1), dur_s=0.0, reasons=r['reasons']); eps.append(cur)
            cur['dur_s'] = round(ti - cur['t0'], 1)
        else:
            cur = None
    S['bt_episodes'] = eps
    S['branches'] = sorted({r['branch'] for r in rows if r['branch']})
    # reconfig per zone (width_mm, target width etc. from reconf_trace.csv: actual joint widths and lifts)
    tr = os.path.join(d, 'reconf_trace.csv'); zs = {}
    if os.path.exists(tr):
        T = list(csv.DictReader(open(tr)))
        for name, a, b, kind, val in ZONES.get(world, []):
            inz = [r for r in T if a - 0.3 < fnum(r['x']) < b + 0.3]
            pre = [r for r in T if a - 1.0 < fnum(r['x']) < a - 0.3 and int(r['leg']) % 2 == 0]
            if not inz:
                zs[name] = dict(reached=False); continue
            W = [fnum(r['width_mm']) for r in inz]; H = [sum(fnum(r[k]) for k in ('h1', 'h2', 'h3', 'h4')) / 4 for r in inz]
            lean = [max(fnum(r[k]) for k in ('h1', 'h2', 'h3', 'h4')) - min(fnum(r[k]) for k in ('h1', 'h2', 'h3', 'h4')) for r in inz]
            z = dict(reached=True, rows=len(inz), width_min=min(W), width_max=max(W), lift_mean_max=round(max(H), 1),
                     lean_max_mm=round(max(lean), 1), width_before=pre and min(fnum(r['width_mm']) for r in pre),
                     roll_max_deg=max(abs(fnum(r['roll'])) for r in inz),
                     margin_min=min((fnum(r['margin']) for r in inz if r['margin'] not in ('', 'None')), default=None))
            if kind == 'passage':
                z['ok'] = z['width_min'] < HOME_W - 30
                z['narrowed_before_entry'] = bool(z['width_before']) and z['width_before'] < HOME_W - 30
            elif kind == 'rocks':
                z['ok'] = z['lift_mean_max'] >= 30
            else:
                z['ok'] = z['width_max'] > HOME_W + 20 or z['lean_max_mm'] > 15
            zs[name] = z
        S['trace_rows'] = len(T)
    else:
        S['notes'].append('no reconf_trace.csv')
    S['zones'] = zs
    # wild motion
    yr = [abs(fnum(r['yaw_rate'])) for r in rows if not math.isnan(fnum(r['yaw_rate']))]
    v = [abs(fnum(r['v'])) for r in rows if not math.isnan(fnum(r['v']))]
    mar = [fnum(r['margin']) for r in rows if r['margin'] not in ('', 'None')]
    S['wild'] = dict(lat_max_m=round(max(abs(q) for q in y), 3), yaw_rate_max=round(max(yr), 2) if yr else None,
                     v_max=round(max(v), 3) if v else None, margin_min_deg=round(min(mar), 2) if mar else None)
    # TURN runs turn round in place at the lane ends: rows within 1 m of an end are the intended turn, not a heading error
    xe = (min(x), max(x))
    yw = [abs(math.degrees(fnum(r['yaw']))) for r in rows if not math.isnan(fnum(r['yaw']))
          and not (TURN and (fnum(r['x']) - xe[0] < 1.0 or xe[1] - fnum(r['x']) < 1.0))]
    S['wild']['yaw_dev_max_deg'] = round(max(min(a, 180 - a) if TURN else a for a in yw), 1) if yw else None
    S['wild']['ok'] = (S['wild']['yaw_dev_max_deg'] or 0) < 30 and S['wild']['lat_max_m'] < 0.6 and (not yr or max(yr) < 2.0) and (not v or max(v) < 1.1) and (not mar or min(mar) > 0)
    # motor / battery
    im = [fnum(r['i_max']) for r in rows if r['i_max'] not in ('', 'None')]
    soc = [(ti, fnum(r['soc'])) for r, ti in zip(rows, t) if r['soc'] not in ('', 'None')]
    if im:
        s_im = sorted(im)
        S['motor'] = dict(i_peak_a=round(max(im), 2), i_p99_a=round(s_im[int(0.99 * (len(s_im) - 1))], 2), i_mean_a=round(sum(im) / len(im), 2),
                          limited_frac=round(sum(1 for r in rows if fnum(r['limited']) > 0) / len(rows), 3),
                          vnh5019_cont_12a_exceeded=max(im) > 12.0, vnh5019_peak_30a_exceeded=max(im) > 30.0)
    if len(soc) > 2:
        dm = (soc[-1][0] - soc[0][0]) / 60
        S['battery'] = dict(soc_start=soc[0][1], soc_end=soc[-1][1], drain_pct_per_sim_min=round(100 * (soc[0][1] - soc[-1][1]) / max(dm, 1e-6), 3),
                            bms_cut=any(r['bms_cut'] == 'True' for r in rows),
                            v_min=min(fnum(r['v_batt']) for r in rows if r['v_batt'] not in ('', 'None')))
    # health: dead processes, errors, log spam, memory growth
    mem = list(csv.DictReader(open(os.path.join(d, 'mem.csv')))) if os.path.exists(os.path.join(d, 'mem.csv')) else []
    seen = defaultdict(list)
    for r in mem:
        seen[(r['pid'], r['name'])].append((fnum(r['t_wall']), fnum(r['rss_kb'])))
    tend = max((fnum(r['t_wall']) for r in mem), default=0)
    died = [dict(pid=p, name=n, last_seen_wall_s=v[-1][0]) for (p, n), v in seen.items() if v[-1][0] < tend - 40 and v[0][0] < tend - 60
            and n not in ('tapwatch.py', 'tap.py', 'ltap.py') and not n.startswith(('ros2_', 'timeout', 'gz_service', 'gz_topic', 'sleep', 'bash', 'ps', 'grep', 'cat', 'tr'))]
    # processes that first appear > 30 wall s after monitoring started were not launched by rs_run (they come from an
    # external GUI attach with this run's env: gz-sim-main -g, gz-sim-gui-client, a second demo_panel, sh). Their exit
    # when the GUI closes is not a crash: list them apart.
    t0m = min((v[0][0] for v in seen.values()), default=0)
    late = {(d_['pid'], d_['name']) for d_ in died if seen[(d_['pid'], d_['name'])][0][0] > t0m + 30}
    S['attached_exited'] = [d_ for d_ in died if (d_['pid'], d_['name']) in late]
    died = [d_ for d_ in died if (d_['pid'], d_['name']) not in late]
    S['died'] = died
    growth = []
    rtf = S['rtf'] or 1e-6
    for (p, n), v in seen.items():
        if len(v) < 8:
            continue
        h = len(v) // 2; a = sum(q[1] for q in v[:h]) / h; b = sum(q[1] for q in v[h:]) / (len(v) - h)
        span_sim_min = (v[-1][0] - v[0][0]) / 2 * rtf / 60
        growth.append(dict(name=n, rss_mb_end=round(v[-1][1] / 1024, 1), growth_mb=round((b - a) / 1024, 1),
                           mb_per_sim_min=round((b - a) / 1024 / max(span_sim_min, 1e-6), 2)))
    growth.sort(key=lambda g: -g['mb_per_sim_min']); S['mem_top'] = growth[:8]
    S['rss_total_mb_end'] = round(sum(g['rss_mb_end'] for g in growth), 0)
    errs = {}; spam = []
    for f in glob.glob(os.path.join(d, '*.log')):
        txt = open(f, errors='replace').read(); nl = txt.count('\n')
        tb = txt.split('Traceback')[1:]
        sd = sum(1 for b in tb if re.search(r"ExternalShutdownException|KeyboardInterrupt|context is invalid|context is not valid|rcl_shutdown\(\) was called", b[:3000]))
        e = dict(traceback=len(tb) - sd, shutdown_tb=sd, died=len(re.findall(r'process has died', txt)), died_signal=len(re.findall(r'exit code -(?:6|11)\b', txt)),
                 segv=txt.count('Segmentation fault'), error=len(re.findall(r'\[ERROR\]', txt)), warn=len(re.findall(r'\[WARN\]', txt)))
        if any(e[k] for k in ('traceback', 'died', 'segv', 'shutdown_tb')) or e['error'] > 0:
            errs[os.path.basename(f)] = e
        per_min = nl / max(S['sim_s'] / 60, 1e-6)
        if per_min > 200:
            spam.append(dict(log=os.path.basename(f), lines=nl, lines_per_sim_min=round(per_min)))
    S['log_errors'] = errs; S['log_spam'] = spam
    # verdicts
    V = S['verdict']
    V['progress'] = 'PASS' if legs >= 2 else ('PARTIAL' if S['x_max'] > 10 else 'FAIL')
    V['no_stall'] = 'PASS' if not stalls else 'FAIL'
    S['bt_blips'] = sum(1 for e in eps if e['dur_s'] < 2.0)
    V['no_false_stop'] = 'PASS' if not [e for e in eps if e['branch'] in ('path_blocked', 'impassable', 'failed') and e['dur_s'] >= 2.0] else 'FAIL'
    if zs:
        V['reconfig'] = 'PASS' if all(z.get('ok') for z in zs.values() if z.get('reached')) and all(z.get('reached') for z in zs.values()) else \
            ('PARTIAL' if any(z.get('ok') for z in zs.values()) else 'FAIL')
    V['no_wild_motion'] = 'PASS' if S['wild']['ok'] else 'FAIL'
    V['no_crash'] = 'PASS' if not died and not any(e['traceback'] or e['died_signal'] for e in errs.values()) else 'FAIL'
    sv = os.path.join(d, 'segv_logs.txt')
    S['segv_or_abort_logs'] = open(sv).read().split() if os.path.exists(sv) else []
    V['no_segv_any_time'] = 'PASS' if not S['segv_or_abort_logs'] else 'WARN'
    V['no_log_spam'] = 'PASS' if not spam else 'WARN'
    return S


if __name__ == '__main__':
    d = sys.argv[1]; S = main(d)
    json.dump(S, open(os.path.join(d, 'summary.json'), 'w'), indent=1, default=str)
    print(json.dumps(S, indent=1, default=str)[:6000])
    print('VERDICT', S['run'], ' '.join(f'{k}={v}' for k, v in S['verdict'].items()))
