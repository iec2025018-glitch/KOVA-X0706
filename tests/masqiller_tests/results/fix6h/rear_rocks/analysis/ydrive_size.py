#!/usr/bin/env python3
"""ydrive_size.py <ydrive args>: read-only. grassfix/yos/ydrive.py (unchanged on disk) with the map size from env YD_SIZE
(m, default 8.0 = elevation_mapper size_m) while the cloud range cut stays 8/sqrt(2) = 5.66 m (as the live mapper's
size_m 8; with a larger size_m set cloud_max_range 5.66 to keep it)."""
import os, sys
src = open(os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/yos/ydrive.py')).read()
for a, b in (("size=8.0,", "size=float(os.environ.get('YD_SIZE', '8.0')),"),
             ("(rng < S.size / math.sqrt(2))", "(rng < 8.0 / math.sqrt(2))")):
    assert src.count(a) == 1, a
    src = src.replace(a, b)
exec(compile(src, 'ydrive_size', 'exec'), {'__name__': '__main__'})
