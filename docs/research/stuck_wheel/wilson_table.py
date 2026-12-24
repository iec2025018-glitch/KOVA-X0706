"""Paper table (R2): success per cell (motor x trap x strategy) with Wilson 95 % intervals.
Usage: python3 wilson_table.py [csv ...]  (default: results/paper_*.csv). Only seeded rows (rep >= 1) are counted.
Success rate is over TRAPPED trials; trials the robot simply drove through are counted separately (thru)."""
import csv
import glob
import math
import os
import sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))


def wilson(k, n, z=1.96):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def main():
    files = sys.argv[1:] or sorted(glob.glob(os.path.join(HERE, 'results', 'paper_*.csv')))
    cells = defaultdict(list)
    for f in files:
        for r in csv.DictReader(open(f)):
            if int(r.get('rep') or 0) < 1:
                continue
            key = (r.get('motor'), r.get('course') or r.get('lane'), r['strategy'])
            cells[key].append(r)
    print(f'{"motor":8} {"cell":5} {"strategy":16} {"n":>2} {"thru":>4} {"trap":>4} {"ok":>3} {"rate":>5} {"Wilson95":>13} '
          f'{"t med s":>7} {"pk pitch":>8} {"pk I A":>6}')
    for key in sorted(cells):
        rs = cells[key]
        if 'trapped' in rs[0]:
            thru = sum(1 for r in rs if r['trapped'] == '0')
            tr = [r for r in rs if r['trapped'] == '1']
            tkey = 't_escape'
        else:                                            # ditch rows: every trial counts
            thru, tr, tkey = 0, rs, 't_cross'
        k = sum(int(r['success']) for r in tr); n = len(tr)
        lo, hi = wilson(k, n)
        ts = sorted(float(r[tkey]) for r in tr if r.get(tkey) not in (None, '', 'None'))
        tmed = ts[len(ts) // 2] if ts else float('nan')
        pp = max((float(r['peak_pitch']) for r in tr if r.get('peak_pitch') not in (None, '')), default=float('nan'))
        pi = max((float(r['peak_i_motor']) for r in tr if r.get('peak_i_motor') not in (None, '', 'None')), default=float('nan'))
        rate = f'{k / n:.2f}' if n else '  -  '
        print(f'{key[0]:8} {key[1]:5} {key[2]:16} {len(rs):2d} {thru:4d} {n:4d} {k:3d} {rate:>5} [{lo:.2f}, {hi:.2f}] '
              f'{tmed:7.1f} {pp:8.1f} {pi:6.2f}')
    stamps = {(r.get('git_head'), r.get('git_dirty'), r.get('src_hash')) for rs in cells.values() for r in rs}
    print('stamps (git_head, dirty, src_hash):', sorted(stamps))


if __name__ == '__main__':
    main()
