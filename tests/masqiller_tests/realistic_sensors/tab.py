#!/usr/bin/env python3
"""one line per run: tab.py <run dirs...> (reads summary.json and the last reconf_trace.csv row)"""
import json, sys
for r in sys.argv[1:]:
    d = json.load(open(r + '/summary.json')); w = d['wild']
    fails = [k + '=' + x for k, x in d['verdict'].items() if x != 'PASS']
    last = open(r + '/reconf_trace.csv').read().strip().split('\n')[-1].split(',')
    print(r, '| legs', d['legs'], d['dist_m'], 'm | ends leg', last[1], 'x', last[2], '| rtf', d['rtf'], '| yaw', w['yaw_dev_max_deg'],
          'margin', w['margin_min_deg'], '| stall', [(s['x'], s['dur_s']) for s in d['stalls']], fails)
