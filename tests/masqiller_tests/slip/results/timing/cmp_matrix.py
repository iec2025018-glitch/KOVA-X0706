"""Compare two analyze.py --matrix JSON outputs (bit-identity check of the timing-off matrix)."""
import json, sys
a = json.load(open(sys.argv[1])); b = json.load(open(sys.argv[2]))
print(sys.argv[1], 'vs', sys.argv[2], 'IDENTICAL' if a == b else 'DIFFERENT')
if a != b:
    for c in a:
        for ra, rb in zip(a[c], b.get(c, [])):
            if ra != rb:
                print(' differs:', c, ra['seed'], ra['summary']['false_alarms_normal'], rb['summary']['false_alarms_normal'])
