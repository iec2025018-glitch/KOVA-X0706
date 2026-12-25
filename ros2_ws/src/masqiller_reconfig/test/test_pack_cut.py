#!/usr/bin/env python3
"""25 Dec (change_reasons/24): after the pack cut (BatteryState power_supply_health DEAD) the lifts, steering and width
hold and the wheels get 0; mission_bt sees the cut. Unit + in-process rclpy test (ROS sourced):
python3 -m pytest -q test_pack_cut.py"""
import os, sys, time
H = os.path.dirname(os.path.realpath(__file__))
for d in (os.path.join(H, '..', 'scripts'), os.path.join(H, '..', '..', 'swerve_sim_env', 'scripts', 'roboterrain'),
          os.path.join(H, '..', '..', 'masqiller_description', 'scripts')):
    sys.path.insert(0, d)
for d in ('masqiller_reconfig/scripts', 'swerve_sim_env/scripts/roboterrain', 'masqiller_description/scripts'):
    sys.path.append(os.path.expanduser('~/ros2_ws/src/' + d))      # staged copy: unchanged helper modules
import rclpy  # noqa: E402
from sensor_msgs.msg import BatteryState, JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
import lift_actuator as la  # noqa: E402
import swerve_driver as sd  # noqa: E402
import mission_bt as mb  # noqa: E402


def bat(dead):
    m = BatteryState(); m.voltage = 9.7; m.percentage = 0.016
    m.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD if dead else BatteryState.POWER_SUPPLY_HEALTH_GOOD
    return m


def test_slew_holds_when_cut():
    assert la.slew([0.0, 0.01], [0.08, 0.08], 0.001, False) == [0.001, 0.011]
    assert la.slew([0.0, 0.01], [0.08, 0.08], 0.001, True) == [0.0, 0.01]


def test_driver_gate():
    assert sd.cut_command([1.0, 2.0], None) == [1.0, 2.0]
    assert sd.cut_command([1.0, 2.0], [0.0, 0.0]) == [0.0, 0.0]
    sent = []
    class P:
        def publish(self, m): sent.append(list(m.data))
    hold = {'v': None}
    g = sd._CutGate(P(), lambda: hold['v'])
    g.publish(Float64MultiArray(data=[0.3, 0.3, 0.3, 0.3])); hold['v'] = [0.0] * 4
    g.publish(Float64MultiArray(data=[0.3, 0.3, 0.3, 0.3]))
    assert sent == [[0.3] * 4, [0.0] * 4]


def test_battery_dead():
    assert mb.battery_dead(bat(True)) and not mb.battery_dead(bat(False)) and not mb.battery_dead(object())


def test_lift_actuator_node_holds_after_cut():
    """in-process: LiftActuator gets a target, moves, then the pack is cut: no further motion, new targets ignored."""
    os.environ.setdefault('ROS_DOMAIN_ID', '47'); os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    try:
        n = la.LiftActuator()
        js = JointState(); js.name = list(la.JOINTS); js.position = [0.0] * 4
        n.on_js(js)
        n.on_target(Float64MultiArray(data=[0.08] * 4))
        for _ in range(50):
            n.step()
        moved = list(n.cmd)
        assert all(abs(c - 50 * n.speed * n.dt) < 1e-9 for c in moved), moved
        n.on_battery(bat(True))
        n.on_target(Float64MultiArray(data=[0.0] * 4))
        for _ in range(50):
            n.step()
        assert n.cmd == moved, (n.cmd, moved)
        n.on_battery(bat(False))
        for _ in range(10):
            n.step()
        assert n.cmd == moved            # power back: the old target was dropped, no surprise move
        n.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_driver_node_holds_after_cut():
    """in-process: SwerveDriver captures steering / width at the cut; its gated publishers send the holds."""
    os.environ.setdefault('ROS_DOMAIN_ID', '47'); os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    try:
        n = sd.SwerveDriver()
        js = JointState(); js.name = [k + '_steer_joint' for k in sd.NAMES] + ['width_left_joint', 'width_right_joint']
        js.position = [0.1, -0.2, 0.3, -0.4, 0.05, 0.04]
        n.on_js(js)
        n.on_battery(bat(True))
        assert n.cut_hold is not None
        assert [round(a, 6) for a in n.cut_hold['steer']] == [round(p, 6) for p in (0.1, -0.2, 0.3, -0.4)]
        assert n.cut_hold['width'] == [0.05, 0.04] and n.cut_hold['wheel'] == [0.0] * 4
        n.on_battery(bat(False))
        assert n.cut_hold is None
        n.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
