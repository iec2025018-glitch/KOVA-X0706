#!/usr/bin/env python3
"""Keyboard E-stop for masqiller (run it next to teleop_twist_keyboard, in its own terminal).

  ros2 run masqiller_safety estop_keyboard.py
    SPACE or e   E-stop (latching: /estop true + /safety/estop service)
    r            reset (/safety/reset service; refused while /cmd_vel is non-zero or a cause is still present)
    q / Ctrl-C   quit (quitting does NOT release the E-stop)
Shows the safety state line from /safety/state.
"""
import json
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    n = Node('estop_keyboard')
    pub = n.create_publisher(Bool, '/estop', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    cli_e = n.create_client(Trigger, '/safety/estop')
    cli_r = n.create_client(Trigger, '/safety/reset')
    last = {'s': ''}

    def on_state(m):
        try:
            d = json.loads(m.data)
            s = f"[{d['state']}] " + ('; '.join(d['reasons'][:3]) if d['reasons'] else 'ok')
        except (ValueError, KeyError):
            return
        if s != last['s']:
            last['s'] = s
            sys.stdout.write('\r\x1b[K' + s + '\r\n')
            sys.stdout.flush()

    n.create_subscription(String, '/safety/state', on_state, 10)
    old = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
    print(__doc__.split('\n\n')[1] if '\n\n' in __doc__ else __doc__)
    try:
        if old:
            tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if not select.select([sys.stdin], [], [], 0)[0]:
                continue
            c = sys.stdin.read(1)
            if c in (' ', 'e', 'E'):
                pub.publish(Bool(data=True))                # works even if the service is not up
                if cli_e.service_is_ready():
                    cli_e.call_async(Trigger.Request())
                print('\r\x1b[KE-STOP sent\r')
            elif c in ('r', 'R'):
                if not cli_r.service_is_ready():
                    print('\r\x1b[K/safety/reset not available\r')
                    continue
                fut = cli_r.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(n, fut, timeout_sec=2.0)
                r = fut.result()
                print('\r\x1b[K' + ('reset: ' + r.message if r else 'reset: no answer') + '\r')
            elif c in ('q', 'Q', '\x03'):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if old:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
