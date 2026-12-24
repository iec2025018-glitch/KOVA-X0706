import time
from gz.transport import Node
from gz.msgs.clock_pb2 import Clock
n = Node(); p = n.advertise('/clock', Clock); t = 0; nxt = time.perf_counter()
while True:
    t += 1000000; m = Clock(); m.sim.sec = t // 10**9; m.sim.nsec = t % 10**9; p.publish(m)
    nxt += 0.002; d = nxt - time.perf_counter()
    if d > 0: time.sleep(d)
