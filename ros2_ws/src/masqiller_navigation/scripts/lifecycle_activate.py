#!/usr/bin/env python3
"""Bring lifecycle nodes to ACTIVE and keep retrying until they are (robust replacement for launch autostart).

  lifecycle_activate.py --ros-args -p node_names:="['ekf_filter_node']"

launch_ros autostart sends configure, then activate on the configure *response*; when that response is lost
(seen here: 'failed to send response to /ekf_filter_node/change_state (timeout)') the node stays INACTIVE.
This helper polls get_state and sends whichever transition is missing, then exits once all are active.
"""
import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


def main():
    rclpy.init()
    n = Node('lifecycle_activate')
    names = n.declare_parameter('node_names', ['ekf_filter_node']).value
    timeout = n.declare_parameter('timeout', 120.0).value
    clients = {m: (n.create_client(GetState, f'/{m}/get_state'), n.create_client(ChangeState, f'/{m}/change_state'))
               for m in names}
    done = set()
    t_end = n.get_clock().now().nanoseconds * 1e-9 + timeout
    while rclpy.ok() and len(done) < len(names) and n.get_clock().now().nanoseconds * 1e-9 < t_end:
        for m, (gs, cs) in clients.items():
            if m in done or not gs.wait_for_service(timeout_sec=1.0):
                continue
            f = gs.call_async(GetState.Request())
            rclpy.spin_until_future_complete(n, f, timeout_sec=3.0)
            if not f.done() or f.result() is None:
                continue
            st = f.result().current_state.id
            if st == State.PRIMARY_STATE_ACTIVE:
                n.get_logger().info(f'{m} is active')
                done.add(m)
                continue
            tr = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                  State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}.get(st)
            if tr is not None:
                c = cs.call_async(ChangeState.Request(transition=Transition(id=tr)))
                rclpy.spin_until_future_complete(n, c, timeout_sec=5.0)
        rclpy.spin_once(n, timeout_sec=0.5)
    if len(done) < len(names):
        n.get_logger().error(f'not active after {timeout} s: {sorted(set(names) - done)}')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
