#!/usr/bin/env python3
"""Judge one regression run against baselines.yaml, write reports/<ts>.md + .json, print the coloured summary.

  compare.py <run_dir> <tier>                       judge, report; exit 1 on any FAIL
  compare.py --accept [--new-only] [--note TEXT] [report.json]
        rewrite baselines.yaml from a report (default: the latest reports/*.json). Pinned baselines (hand formulas,
        spec limits) and limit modes (max/min/range) are never rewritten. --new-only only adds checks without one.

Baseline entry (baselines.yaml, `checks:` map keyed by check id):
  baseline: <value>          reference value (or the limit for max/min, [lo, hi] for range)
  mode: tol | rel | eq | max | min | range
  tol: <abs tolerance> (mode tol) / <relative tolerance> (mode rel)
  tiers: [offline, quick, full]   tiers in which the check must be measured (missing = FAIL)
  source: where the number comes from (result file, hand formula, spec)
  pinned: true               --accept never changes it
  warn_only: true            a mismatch is a WARN, not a FAIL (e.g. a recorded-data fingerprint)
  accepted: dated note of the last --accept
"""
import datetime
import glob
import json
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, 'baselines.yaml')
REPORTS = os.path.join(HERE, 'reports')
TIERS = ['offline', 'quick', 'full']
C = dict(PASS='\033[32m', FAIL='\033[1;31m', WARN='\033[33m', NEW='\033[36m', SKIP='\033[33m', END='\033[0m')
if not sys.stdout.isatty() and not os.environ.get('REGRESS_COLOR'):
    C = {k: '' for k in C}


def load_base():
    if not os.path.exists(BASE):
        return {'checks': {}}
    d = yaml.safe_load(open(BASE)) or {}
    d.setdefault('checks', {})
    return d


def collect(run_dir):
    """All REGRESS / REGRESS_SKIP lines of the stage logs in run_dir (last value of an id wins)."""
    meas, skips, stages = {}, [], {}
    for log in sorted(glob.glob(os.path.join(run_dir, '*.log'))):
        stage = os.path.basename(log)[:-4]
        for line in open(log, errors='replace'):
            if line.startswith('REGRESS '):
                try:
                    r = json.loads(line[8:])
                except ValueError:
                    continue
                r['stage'] = stage
                meas[r['id']] = r
            elif line.startswith('REGRESS_SKIP '):
                try:
                    s = json.loads(line[13:])
                    s['stage'] = stage
                    skips.append(s)
                except ValueError:
                    pass
    meta = os.path.join(run_dir, 'stages.json')
    if os.path.exists(meta):
        stages = json.load(open(meta))
    return meas, skips, stages


def judge(v, b):
    """-> (ok, tolerance text)"""
    mode = b.get('mode', 'tol')
    ref = b.get('baseline')
    if mode == 'info':
        return True, 'info'
    if v is None:
        return False, mode
    if mode == 'eq':
        if isinstance(ref, float) or isinstance(v, float):
            try:
                return abs(float(v) - float(ref)) <= 1e-9, 'eq'
            except (TypeError, ValueError):
                return False, 'eq'
        return v == ref, 'eq'
    try:
        fv = float(v)
    except (TypeError, ValueError):
        return False, mode
    if mode == 'max':
        return fv <= float(ref), f'<= {ref}'
    if mode == 'min':
        return fv >= float(ref), f'>= {ref}'
    if mode == 'range':
        return float(ref[0]) <= fv <= float(ref[1]), f'in [{ref[0]}, {ref[1]}]'
    if ref is None:
        return False, mode
    tol = float(b.get('tol', 0.0))
    if mode == 'rel':
        return abs(fv - float(ref)) <= tol * abs(float(ref)), f'+-{tol * 100:g} %'
    return abs(fv - float(ref)) <= tol, f'+-{tol}'


def evaluate(run_dir, tier):
    base = load_base()['checks']
    meas, skips, stages = collect(run_dir)
    active = TIERS[:TIERS.index(tier) + 1]
    rows = []
    ids = sorted(set(meas) | {k for k, b in base.items() if set(b.get('tiers', ['quick'])) & set(active)})
    for cid in ids:
        m = meas.get(cid)
        b = base.get(cid)
        row = dict(id=cid, value=m['value'] if m else None, unit=(m or {}).get('unit') or (b or {}).get('unit', ''),
                   detail=(m or {}).get('detail', ''), stage=(m or {}).get('stage', ''))
        if b:
            row.update(baseline=b.get('baseline'), mode=b.get('mode', 'tol'), tol=b.get('tol'),
                       source=b.get('source', ''), accepted=b.get('accepted', ''))
        sk = next((s for s in skips if cid.startswith(s['prefix'])), None)
        if m is None:
            if sk:
                row.update(status='SKIP', detail=sk['reason'])
            else:
                row.update(status='FAIL', detail='not measured (stage failed or check missing)')
        elif cid.endswith('.section_error') or cid.endswith('.stage_error'):
            row.update(status='FAIL')
        elif b is None:
            row.update(status='NEW' if m['value'] is not None else 'FAIL',
                       tolerance=(m.get('suggest') or {}).get('mode', ''), suggest=m.get('suggest') or {})
        else:
            ok, ttxt = judge(m['value'], b)
            row['tolerance'] = ttxt
            row['status'] = 'PASS' if ok else ('WARN' if b.get('warn_only') else 'FAIL')
        rows.append(row)
    return rows, stages


def fmt(v):
    if isinstance(v, float):
        return f'{v:.4g}'
    if isinstance(v, list):
        return '[' + ', '.join(fmt(x) for x in v) + ']'
    return str(v)


def write_report(rows, stages, tier, run_dir):
    os.makedirs(REPORTS, exist_ok=True)
    ts = os.path.basename(os.path.normpath(run_dir))
    n = {s: sum(1 for r in rows if r['status'] == s) for s in ('PASS', 'FAIL', 'WARN', 'NEW', 'SKIP')}
    verdict = 'FAIL' if n['FAIL'] else 'PASS'
    js = dict(timestamp=ts, tier=tier, verdict=verdict, counts=n, stages=stages, run_dir=run_dir, checks=rows,
              host_load=open('/proc/loadavg').read().split()[:3])
    jp = os.path.join(REPORTS, f'{ts}.json')
    json.dump(js, open(jp, 'w'), indent=1)
    md = [f'# masqiller regression report {ts}', '',
          f'Tier **{tier}**, verdict **{verdict}**: ' + ', '.join(f'{v} {k}' for k, v in n.items() if v) + '.',
          f'Run logs: `{run_dir}`. Machine load at the end: {" ".join(js["host_load"])}.', '']
    if stages:
        md += ['| Stage | Wall time | Exit | Note |', '|---|---|---|---|']
        md += [f"| {k} | {v.get('wall_s', '?')} s | {v.get('rc', '?')} | {v.get('note', '')} |" for k, v in stages.items()]
        md.append('')
    md += ['| Status | Check | Value | Baseline | Tolerance | Source | Detail |', '|---|---|---|---|---|---|---|']
    order = {'FAIL': 0, 'WARN': 1, 'NEW': 2, 'SKIP': 3, 'PASS': 4}
    for r in sorted(rows, key=lambda r: (order[r['status']], r['id'])):
        val = fmt(r['value']) + (f" {r['unit']}" if r.get('unit') and r['value'] is not None else '')
        md.append(f"| {r['status']} | `{r['id']}` | {val} | {fmt(r.get('baseline', ''))} | {r.get('tolerance', '')} | "
                  f"{str(r.get('source', '')).replace('|', '/')} | {str(r.get('detail', '')).replace('|', '/')[:200]} |")
    open(os.path.join(REPORTS, f'{ts}.md'), 'w').write('\n'.join(md) + '\n')
    return jp, verdict, n


def print_summary(rows, n, jp):
    order = {'FAIL': 0, 'WARN': 1, 'NEW': 2, 'SKIP': 3, 'PASS': 4}
    for r in sorted(rows, key=lambda r: (order[r['status']], r['id'])):
        st = r['status']
        exp = ''
        if 'baseline' in r:
            exp = f" (baseline {fmt(r['baseline'])} {r.get('tolerance', '')})"
        val = fmt(r['value']) + (f" {r['unit']}" if r.get('unit') and r['value'] is not None else '')
        why = f" - {r['detail'][:90]}" if st in ('FAIL', 'WARN', 'SKIP') and r.get('detail') else ''
        print(f"{C[st]}{st:4s} {r['id']} = {val}{exp}{why}{C['END']}")
    tot = ', '.join(f'{v} {k}' for k, v in n.items() if v)
    col = C['FAIL'] if n['FAIL'] else C['PASS']
    print(f"{col}== {'FAILED' if n['FAIL'] else 'PASSED'}: {tot}. Report: {jp[:-5]}.md{C['END']}")
    if n['NEW']:
        print(f"{C['NEW']}   {n['NEW']} check(s) have no baseline yet: review, then run_regress.sh --accept --new-only{C['END']}")


def accept(report=None, new_only=False, note=''):
    if report is None:
        reps = sorted(glob.glob(os.path.join(REPORTS, '*.json')))
        if not reps:
            sys.exit('no report to accept')
        report = reps[-1]
    rep = json.load(open(report))
    d = load_base()
    checks = d['checks']
    today = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
    rel = os.path.relpath(report, HERE)
    changed, kept = [], []
    for r in rep['checks']:
        cid, v = r['id'], r['value']
        if v is None or r['status'] == 'SKIP' or cid.endswith(('.section_error', '.stage_error')):
            continue
        b = checks.get(cid)
        if b is None:
            b = _suggest(r, rep)
            b['source'] = b.get('source') or f'first measured in {rel}'
            b['accepted'] = f'{today} added from {rel}' + (f': {note}' if note else '')
            checks[cid] = b
            changed.append(cid)
            continue
        if new_only or b.get('pinned') or b.get('mode', 'tol') in ('max', 'min', 'range', 'info'):
            continue
        if b.get('baseline') != v:
            b['previous'] = b.get('baseline')
            b['baseline'] = v
            b['accepted'] = f'{today} from {rel}' + (f': {note}' if note else '')
            changed.append(cid)
        else:
            kept.append(cid)
    d['updated'] = f'{today} ({len(changed)} changed, from {rel})' + (f': {note}' if note else '')
    write_base(d)
    print(f'accepted {len(changed)} baseline(s) from {rel}' + (' (new only)' if new_only else ''))
    for c in changed:
        print(f"  {c} = {fmt(checks[c]['baseline'])}")


def _suggest(r, rep):
    """Baseline entry for a check that has none yet: its value, plus the mode / tolerance / tier the script suggested
    (else eq for strings, bools and counts, 10 % for numbers)."""
    s = dict(r.get('suggest') or {})
    v = r['value']
    cid = r['id']
    out = dict(baseline=v)
    if isinstance(v, (bool, str)) or (isinstance(v, int) and not s.get('mode')):
        out['mode'] = 'eq'
    else:
        out['mode'] = s.get('mode', 'tol')
        if out['mode'] == 'tol':
            out['tol'] = s.get('tol', round(max(abs(float(v)) * 0.1, 1e-3), 6))
        elif out['mode'] == 'rel':
            out['tol'] = s.get('tol', 0.1)
        elif out['mode'] in ('max', 'min'):
            out['baseline'] = s.get('limit', v)
    out['tiers'] = [s.get('tier') or ('offline' if cid.startswith('offline.') else rep['tier'])]
    for k in ('source', 'unit', 'warn_only', 'pinned'):
        if s.get(k):
            out[k] = s[k]
    if r.get('unit') and 'unit' not in out:
        out['unit'] = r['unit']
    return out


def write_base(d):
    head = ('# masqiller regression baselines (regress/run_regress.sh). Edit by hand or with run_regress.sh --accept.\n'
            '# Each check: baseline, mode (tol|rel|eq|max|min|range), tol, tiers, source (result file / hand formula),\n'
            '# pinned (never rewritten by --accept), warn_only, accepted (dated note of the last --accept).\n')
    out = {k: v for k, v in d.items() if k != 'checks'}
    out['checks'] = {k: d['checks'][k] for k in sorted(d['checks'])}
    tmp = BASE + '.tmp'
    with open(tmp, 'w') as f:
        f.write(head)
        yaml.safe_dump(out, f, sort_keys=False, width=160, allow_unicode=True, default_flow_style=False)
    os.replace(tmp, BASE)


if __name__ == '__main__':
    a = sys.argv[1:]
    if a and a[0] == '--accept':
        a = a[1:]
        new_only = '--new-only' in a
        note = ''
        if '--note' in a:
            note = a[a.index('--note') + 1]
            del a[a.index('--note'):a.index('--note') + 2]
        a = [x for x in a if x != '--new-only']
        accept(a[0] if a else None, new_only, note)
        sys.exit(0)
    run_dir, tier = a[0], a[1]
    rows, stages = evaluate(run_dir, tier)
    jp, verdict, n = write_report(rows, stages, tier, run_dir)
    print_summary(rows, n, jp)
    sys.exit(1 if verdict == 'FAIL' else 0)
