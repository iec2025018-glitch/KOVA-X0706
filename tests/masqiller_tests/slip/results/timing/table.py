"""Summarise tc_<set>_<tag>.json: per config, FA in normal driving per seed, FA before the event, max stuck / stall
latency over seeds.  python3 table.py tag [tag ...]"""
import json, sys, os
H = os.path.dirname(os.path.abspath(__file__))
for tag in sys.argv[1:]:
    print(f'## {tag}')
    for s in ('v330', 'v330L', 'v06'):
        p = os.path.join(H, f'tc_{s}_{tag}.json')
        if not os.path.exists(p):
            print(s, 'missing'); continue
        d = json.load(open(p))[s]
        for c, runs in d.items():
            fa = [r['false_alarms_normal'] for r in runs]
            fb = [r['false_alarms_before_event'] for r in runs]
            lat = [r['max_latency'] for r in runs if r['max_latency'] is not None]
            st = [v for r in runs for v in r['stall_latencies'].values()]
            print(f"{s:6s} {c:12s} FA normal {fa} before-event {fb} | stuck max {max(lat) if lat else None} | "
                  f"stall max {max(st) if st else None}")
