#!/usr/bin/env python3
"""freeze_eval.evaluate on synthetic mon rows: a good run passes, late detection / creeping / no resume / false stale fail."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'risk_suite'))
import freeze_eval as FE  # noqa: E402

EV = [{'kind': 'inject', 'action': a, 'pids': [1]} for a in
      ('sigstop=timing_relay', 'sigstop=__node:=bridge_l2', 'sigcont=timing_relay', 'sigcont=__node:=bridge_l2')]


def rows(detect=50.5, creep=0.0, resume=82.0, false_at=None, end=200.0):
    out, x, t = [], 0.0, 13.0
    while t <= end:
        st = (detect <= t < resume) or (false_at is not None and abs(t - false_at) < 0.01)
        v = creep if st and t >= detect + 1.0 else (0.0 if st or (80 <= t < resume + 0.5) else 0.3)
        x += v * 0.5
        out.append(dict(t_sim=str(t), x=str(x), y='0', v=str(v), speed_limit='0.0' if st else '0.35',
                        flags='no_map|map_stale' if st else '', reasons=''))
        t = round(t + 0.5, 2)
    return out


def verdict(**kw):
    return {n: ok for n, ok, _ in FE.evaluate(rows(**kw), kw.pop('ev', EV) if 'ev' in kw else EV, {'stalls': []})}


def main():
    cases = [('good run passes', verdict(), lambda v: all(v.values())),
             ('detect at +2.0 s fails P2', verdict(detect=52.0), lambda v: not v['P2 detect']),
             ('creeping 0.1 m/s fails P3', verdict(creep=0.1), lambda v: not v['P3 stop']),
             ('never fresh again fails P5', verdict(resume=999), lambda v: not v['P5 resume']),
             ('false stale at t 30 fails P4', verdict(false_at=30.0), lambda v: not v['P4 no false stale']),
             ('missing pid fails P1', {n: ok for n, ok, _ in FE.evaluate(rows(), EV[:3] + [dict(EV[3], pids=[])], {})},
              lambda v: not v['P1 inject'])]
    bad = 0
    for name, v, cond in cases:
        ok = cond(v); bad += not ok; print(f"{'ok  ' if ok else 'FAIL'} {name} {v}")
    print('ALL OK' if not bad else f'{bad} FAILED'); return bad


if __name__ == '__main__':
    sys.exit(main())
