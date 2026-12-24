"""Success table from results/results.csv: depth x strategy x motor."""
import csv
import os
import sys

f = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'results.csv')
rows = list(csv.DictReader(open(f)))
print(f'{"motor":8} {"trap":5} {"strategy":7} {"trapped":7} {"ok":3} {"t_esc s":8} {"sub/exit":16} {"pk roll/pitch":13} {"pk I A":6} {"E kJ":5} reason')
for r in rows:
    sub = r.get('exit') or r.get('sub') or ''
    print(f'{r["motor"]:8} {r["course"]:5} {r["strategy"]:7} {r["trapped"]:7} {r["success"]:3} {r["t_escape"] or "-":8} {sub:16} '
          f'{r["peak_roll"]}/{r["peak_pitch"]:9} {r["peak_i_motor"]:6} {float(r["energy_j"] or 0) / 1e3:5.2f} {r["reason"]}')
