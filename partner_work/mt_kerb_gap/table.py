#!/usr/bin/env python3
"""table.py [results dir]: one line per arm / policy / kerb height, from the per-episode CSVs."""
import csv, glob, os, sys
print(f"{'arm':5}{'policy':11}{'mm':>3}{'seed':>6}{'n':>5} | {'passed':>6} {'over':>5} {'part':>5} {'around':>6} | {'>=2 on top':>10} {'4 on top':>8} | {'left area':>9} {'tipped':>6}")
for f in sorted(glob.glob(os.path.join(sys.argv[1] if len(sys.argv) > 1 else 'results', '*.csv'))):
    R = list(csv.DictReader(open(f))); q = R[0]; c = lambda g: sum(map(g, R))
    print(f"{q['arm']:5}{q['controller']:11}{q['kerb_mm']:>3}{q['seed']:>6}{len(R):>5} | {c(lambda r: r['outcome'] == 'passed'):>6} {c(lambda r: r['route'] == 'over'):>5} {c(lambda r: r['route'] == 'part'):>5} {c(lambda r: r['route'] == 'around'):>6} | "
          f"{c(lambda r: int(r['top_max']) >= 2):>10} {c(lambda r: int(r['top_max']) == 4):>8} | {c(lambda r: r['outcome'] == 'left_area'):>9} {c(lambda r: r['outcome'] == 'tipped'):>6}")
