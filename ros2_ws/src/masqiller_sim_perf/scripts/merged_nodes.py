#!/usr/bin/env python3
"""merged_nodes.py: run several unmodified masqiller rclpy node scripts in ONE process and ONE executor (opt-in).

  merged_nodes.py --node <script.py>[:<Class>] [--node ...] [--executor events|single] --ros-args ...

Each script is imported (its `if __name__ == '__main__'` main() does not run) and its rclpy Node subclass is
instantiated with no arguments, exactly as its own main() does. Parameters and remappings come from the usual
--ros-args, written per node by the launch file: a params file with one section per node name and node-scoped
remaps (`-r swerve_driver:/cmd_vel:=/cmd_vel_safe`), so every node sees what it would see as its own process.

Why: the light per-robot nodes (driver, odometry, lift actuator, mimic follower, IMU covariance fill, ...) each cost a
process, a DDS participant and a wake-up per message (/clock, /joint_states, /imu/data). In one process with the C++
EventsExecutor (default here) that overhead is paid once. Python's GIL makes this one core in total, so only nodes whose
real work is small belong here; the heavy ones stay separate processes.
A node that raises in its constructor is reported and the others keep running (as separate processes would).
"""
import argparse
import importlib.util
import inspect
import os
import sys
import traceback

import rclpy
from rclpy.node import Node


def load(spec):
    path, _, cls = spec.partition(':')
    name = 'masq_merged_' + os.path.splitext(os.path.basename(path))[0]
    sys.path.insert(0, os.path.dirname(os.path.realpath(path)))     # sibling imports (tip_model, ...)
    sp = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(sp)
    sys.modules[name] = mod
    sp.loader.exec_module(mod)
    if cls:
        return getattr(mod, cls)
    found = [c for _, c in inspect.getmembers(mod, inspect.isclass)
             if issubclass(c, Node) and c is not Node and c.__module__ == name]
    if len(found) != 1:
        raise RuntimeError(f'{path}: {len(found)} Node classes ({[c.__name__ for c in found]}); give <script>:<Class>')
    return found[0]


def main():
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser()
    ap.add_argument('--node', action='append', default=[])
    ap.add_argument('--executor', default='events', choices=('events', 'single'))
    a = ap.parse_args(argv)
    rclpy.init(args=sys.argv)
    nodes = []
    for spec in a.node:
        try:
            nodes.append(load(spec)())
        except Exception:  # noqa: BLE001
            sys.stderr.write(f'[merged_nodes] {spec} failed to start:\n{traceback.format_exc()}')
    if not nodes:
        sys.exit(1)
    if a.executor == 'events':
        from rclpy.experimental import EventsExecutor
        ex = EventsExecutor()
    else:
        from rclpy.executors import SingleThreadedExecutor
        ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    nodes[0].get_logger().info(f'merged_nodes: {len(nodes)} nodes in one process ({a.executor} executor): '
                               + ', '.join(n.get_name() for n in nodes))
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        for n in nodes:
            try:
                n.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
