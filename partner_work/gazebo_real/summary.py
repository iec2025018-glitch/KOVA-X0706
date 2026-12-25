#!/usr/bin/env python3
"""Prints the result tables from runs/ and runs_fault/."""
import collections, glob, json, os
D = os.path.dirname(os.path.abspath(__file__)); L = lambda p: [json.load(open(f)) | {'f': os.path.basename(f)} for f in sorted(glob.glob(f'{D}/{p}/*.json'))]
for r in L('runs'): print({k: r[k] for k in ('kerb_mm', 'lift_mm', 'seed', 'really_on_top', 'result', 'time_s', 'retries', 'peak_tilt_deg', 'grip', 'distance_error_mm', 'pictures', 'pictures_used', 'pictures_late', 'peak_current_a', 'lowest_battery_v', 'extra_mass_kg', 'wall_s')})
G = collections.defaultdict(list)
for r in L('runs_fault'): G['low' in r['f'], r['slope_deg'], r['controller']].append(r)
for k in sorted(G): q = sorted(G[k], key=lambda r: r['bad_wheel']); print('grip 0.4-0.6' if k[0] else 'grip 0.6-1.0', f'{k[1]:.0f} deg', k[2], 'reached', sum(r['result'] == 'reached' for r in q), 'of', len(q), '| found', sum(r['found_right'] for r in q), '|', [(r['bad_wheel'], r['result'], r['time_s'], r['x_m'], r['grip'], r['lowest_battery_v']) for r in q])
