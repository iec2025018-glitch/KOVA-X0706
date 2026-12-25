"""Positive control for the kerb test: 20 and 30 mm kerbs through the same job() as 40..80 mm."""
import multiprocessing as mp, os, sys
import run_jobs as J
if __name__ == '__main__':
    kit, out = map(os.path.abspath, sys.argv[1:3])
    with mp.get_context('spawn').Pool(4, maxtasksperchild=1) as p:
        for f, s in p.imap_unordered(J.job, [('kerb', 'steps', c, h, 100, 777, kit, out) for h in (20, 30) for c in ('scripted', 'mt')]): print(os.path.basename(f), round(s), flush=True)
