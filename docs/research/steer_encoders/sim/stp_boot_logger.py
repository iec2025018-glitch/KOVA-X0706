"""Boot-time /stepper_model/state logger, started by harness.sh BEFORE the spawn: enc_test.py only starts after
all controllers are active (sim t ~6 s), by which time the power-up homing (initial_steer_deg) is already over.
Writes [t_sim, 'stp', state, 'boot'] lines (t from the state message) to argv[1] until SIGINT/SIGTERM
(harness cleanup). analyze.py uses the lines older than enc_test.py's first state for the '_homing' metric."""
import json
import os
import signal
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

assert os.environ.get('GZ_PARTITION', '').startswith('enc_')
out = open(sys.argv[1], 'w')
rclpy.init()
n = Node('enc_stp_boot')


def cb(m):
    d = json.loads(m.data)
    out.write(json.dumps([d.get('t', 0.0), 'stp', d, 'boot']) + '\n')
    out.flush()


n.create_subscription(String, '/stepper_model/state', cb, 50)
run = [True]
signal.signal(signal.SIGINT, lambda *a: run.__setitem__(0, False))
signal.signal(signal.SIGTERM, lambda *a: run.__setitem__(0, False))
while run[0]:
    rclpy.spin_once(n, timeout_sec=0.2)
out.close()
os._exit(0)
