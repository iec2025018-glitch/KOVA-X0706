#!/usr/bin/env python3
"""table_gz.py: counts from results_gz/*.json"""
import collections, glob, json
D = collections.defaultdict(list)
for f in glob.glob('results_gz/*.json'): r = json.load(open(f)); D[r['drive'], r['shape'], r['policy'], r['kerb_mm']].append(r)
for k, R in sorted(D.items()):
    o = collections.Counter(r['outcome'] for r in R); t = collections.Counter(r['route'] for r in R)
    print(*k, f"n {len(R)} | passed {o['passed']} (over {t['over']}, part {t['part']}, around {t['around']}) | all four on top {sum(r['top_max'] == 4 for r in R)}, two or more {sum(r['top_max'] >= 2 for r in R)} | left area {o['left_area']}, tipped {o['tipped']}, timeout {o['timeout']}")
