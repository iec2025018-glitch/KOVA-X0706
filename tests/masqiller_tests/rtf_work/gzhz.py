"""gzhz.py <topic> [secs]: gz-transport message count / wall s and per sim s (sim time from /clock msgs)."""
import sys, time
from gz.transport import Node
from gz.msgs.clock_pb2 import Clock
n = Node(); c = {'n': 0, 't0': None, 't1': None}
def cb(m):
    c['n'] += 1; t = m.sim.sec + m.sim.nsec * 1e-9
    c['t0'] = t if c['t0'] is None else c['t0']; c['t1'] = t
n.subscribe(Clock, sys.argv[1], cb); T = float(sys.argv[2]) if len(sys.argv) > 2 else 5; time.sleep(T)
print(sys.argv[1], 'msgs/wall-s', round(c['n'] / T, 1), 'msgs/sim-s', round(c['n'] / max(1e-9, c['t1'] - c['t0']), 1))
