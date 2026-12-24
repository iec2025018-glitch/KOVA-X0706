#!/usr/bin/env python3
"""masqiller safety supervisor: watchdogs, latching E-stop, LiPo cut-off, VNH5019 over-current / over-temperature.

Rules: safety_core.py (pure Python, unit-tested). Same limits as the Teensy firmware
(masqiller_hardware/firmware/teensy_drive), which keeps protecting the motors when this node or the Jetson is gone.

E-STOP IS HARDWARE FIRST (stop category 0): the mushroom's normally-closed contact drops a relay / contactor that breaks
MOTOR power only (VNH5019 VIN, stepper VMOT); a broken wire = E-stop; logic power (Teensy, Jetson, sensors) stays on.
The Teensy only SENSES the loop (pin 21) and reports it (STATUS_HW_ESTOP in the heartbeat). This node and the firmware
latch it and stop commanding; neither ever switches motor power.

Acts through swerve_driver (no extra mux in the command path):
  /hard_stop                Bool, 50 Hz      swerve_driver's hard-stop path: wheels 0 in the same cycle, ramp bypassed
  /safety/speed_scale       Float64, 50 Hz   swerve_driver speed_scale_topic (opt-in param): 0..1 body-speed limit;
                                             also the driver's dead man (no message for 0.3 s -> driver hard-stops)
  /estop                    Bool             echoed true when the latch engages (the hardware plugin latches too),
                                             false after an accepted reset (releases the plugin)
  /safety/hw_reset          Empty            on an accepted reset: the plugin sends CLEAR_FAULTS to the boards
Status:
  /safety/state             String (JSON), 10 Hz: state OK|WARN|LIMITED|IDLE|STOPPED|FAULT|ESTOP, reasons, battery,
                            per-channel current / I2t / temperatures, watchdog ages
  /safety/estop_active      Bool (transient local), on change + 1 Hz
  /diagnostics              diagnostic_msgs/DiagnosticArray, 2 Hz
Inputs:
  cmd_topic (/cmd_vel)                    Twist: watchdog (cmd_timeout 0.25 s)
  /estop                                  Bool: true latches (false is ignored: release only by reset)
  /safety/reset                           Empty: reset request (dashboard / Foxglove publish panel)
  services /safety/estop, /safety/reset   std_srvs/Trigger
  heartbeat_topic (/hardware/heartbeat)   diagnostic_msgs/DiagnosticStatus from masqiller_hardware (real robot) or
                                          teensy_sim.py (sim): board status bits, vbat, per-wheel flags + current (mA);
                                          the board's own latches (DIAG, over-current, over-temperature, LV stop,
                                          STATUS_LATCHED) are latched here too (board_faults, safety_core.py)
  /battery_state                          sensor_msgs/BatteryState (sim: motor_model.py; real: optional)
  current_source: heartbeat (default; the VNH CS readings) | motor_model (/motor_model/state i_motor) | none
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import Trigger

from safety_core import CORNERS, DEFAULTS, LEVEL_ERROR, LEVEL_OK, LEVEL_WARN, MOTOR_PROFILES, SafetyCore, profile_for_variant


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__('safety_supervisor')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        cfg = {k: P(k, v) for k, v in DEFAULTS.items()}
        # motor_variant (25 Dec codefix; '' = default = the configured per-channel values, real-robot behaviour
        # unchanged): a known variant (spawn_masqiller passes the sim's) replaces i_cont_a / i2t_max / i_peak_a /
        # i_peak_s / motor_r25_ohm with safety_core.MOTOR_PROFILES of that motor, as teensy_sim's board does
        mv = str(P('motor_variant', '') or '')
        prof = profile_for_variant(mv)
        if prof:
            cfg.update(MOTOR_PROFILES[prof])
        elif mv:
            self.get_logger().warning(f'safety supervisor: no channel profile for motor variant {mv!r}: configured limits')
        self.cmd_topic = P('cmd_topic', '/cmd_vel')
        self.hb_topic = P('heartbeat_topic', '/hardware/heartbeat')
        self.bat_topic = P('battery_topic', '/battery_state')
        self.cur_src = P('current_source', 'heartbeat')
        self.base_load = P('base_load_a', 2.0)          # electronics current when the pack current is unknown
        self.rate = P('rate', 100.0)
        if not self.hb_topic:
            cfg['require_heartbeat'] = False
        if self.cur_src == 'none':
            cfg['require_currents'] = False
        if not self.bat_topic and self.cur_src != 'heartbeat':
            cfg['require_battery'] = False
        self.core = SafetyCore(**cfg)
        self.bat_from_topic_t = None

        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_hs = self.create_publisher(Bool, '/hard_stop', 10)
        self.pub_scale = self.create_publisher(Float64, '/safety/speed_scale', 10)
        self.pub_state = self.create_publisher(String, '/safety/state', 10)
        self.pub_active = self.create_publisher(Bool, '/safety/estop_active', latched_qos)
        self.pub_estop = self.create_publisher(Bool, '/estop', rel)
        self.pub_hwreset = self.create_publisher(Empty, '/safety/hw_reset', rel)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        self.create_subscription(Twist, self.cmd_topic, self.on_cmd, 10)
        self.create_subscription(Bool, '/estop', self.on_estop, rel)
        self.create_subscription(Empty, '/safety/reset', lambda _m: self.do_reset('topic /safety/reset'), rel)
        if self.hb_topic:
            self.create_subscription(DiagnosticStatus, self.hb_topic, self.on_heartbeat, 20)
        if self.bat_topic:
            self.create_subscription(BatteryState, self.bat_topic, self.on_battery, 10)
        if self.cur_src == 'motor_model':
            self.create_subscription(String, '/motor_model/state', self.on_motor_state, 10)
        self.create_service(Trigger, '/safety/estop', self.srv_estop)
        self.create_service(Trigger, '/safety/reset', self.srv_reset)

        self.k = 0
        self.prev_active = None
        self.prev_state = None
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f'safety supervisor: cmd {self.cmd_topic} ({cfg["cmd_timeout"]} s), heartbeat {self.hb_topic or "OFF"} '
            f'({cfg["heartbeat_timeout"]} s), battery {self.bat_topic or "heartbeat"}, currents {self.cur_src}; '
            f'LiPo {cfg["v_warn"]}/{cfg["v_limit"]}/{cfg["v_stop"]} V/cell, I_cont {cfg["i_cont_a"]} A, '
            f'I2t {cfg["i2t_max"]} A^2s, peak {cfg["i_peak_a"]} A')
        if not self.hb_topic:
            self.get_logger().warning('heartbeat_topic is empty: board heartbeat watchdog DISABLED')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, level, text):
        # rclpy refuses a different severity from the same call site: one call per level
        if level >= LEVEL_ERROR:
            self.get_logger().error(text)
        elif level == LEVEL_WARN:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    # ---------------------------------------------------------------- inputs
    def on_cmd(self, m):
        self.core.on_cmd(self.now(), m.linear.x, m.linear.y, m.angular.z)

    def on_estop(self, m):
        if m.data:
            self.core.estop(self.now(), 'topic /estop')
        # false: ignored on purpose (the latch is released only by an explicit reset)

    def srv_estop(self, _req, res):
        self.core.estop(self.now(), 'service /safety/estop')
        res.success, res.message = True, 'E-stop latched'
        return res

    def srv_reset(self, _req, res):
        res.success, res.message = self.do_reset('service /safety/reset')
        return res

    def do_reset(self, src):
        # Board-held latches clear only on CLEAR_FAULTS (/safety/hw_reset -> the plugin's next 5 CMD frames). The
        # core judges only its own conditions and asks for CLEAR_FAULTS whenever it released something (accepted or
        # partial reset); board-reported latches are then ignored for board_clear_grace and re-latch if the board
        # still holds them (see safety_core.py). This replaces the 11 Dec retry (deadlock found by safety_tests T5:
        # the reset was refused while the board reported the fault that only CLEAR_FAULTS could clear).
        self.core.clear_request = False
        ok, msg = self.core.reset(self.now())
        if self.core.clear_request:
            self.pub_hwreset.publish(Empty())                 # CLEAR_FAULTS to the boards
            self.core.clear_request = False
            msg += '; CLEAR_FAULTS sent to the boards (a board latch that persists is reported again in ' \
                f"{self.core.c['board_clear_grace']:.1f} s)"
        self.log(LEVEL_OK if ok else LEVEL_WARN, f'reset via {src}: {msg}')
        if ok:
            self.pub_estop.publish(Bool(data=False))          # release the hardware plugin's latch
        return ok, msg

    def on_heartbeat(self, m):
        kv = {v.key: v.value for v in m.values}
        flags, amps = [0] * 4, [None] * 4
        for k, c in enumerate(CORNERS):
            for key, val in kv.items():
                if key.startswith(c) and 'wheel' in key:
                    try:
                        if key.endswith('.flags'):
                            flags[k] = int(float(val))
                        elif key.endswith('.effort_raw'):
                            amps[k] = abs(float(val)) * 1e-3          # mA -> A
                    except ValueError:
                        pass
        t = self.now()
        try:
            status = int(float(kv.get('status', '0')))
        except ValueError:
            status = 0
        self.core.on_heartbeat(t, status, flags)
        if self.cur_src == 'heartbeat' and all(a is not None for a in amps):
            self.core.on_currents(t, amps)
            # battery from the board when no BatteryState arrives (real robot without a battery node)
            fresh_topic = self.bat_from_topic_t is not None and t - self.bat_from_topic_t < self.core.c['input_timeout']
            if not fresh_topic:
                try:
                    v = float(kv.get('vbat_mV', 'nan')) * 1e-3
                except ValueError:
                    v = float('nan')
                if v > 1.0:
                    self.core.on_battery(t, v, sum(amps) + self.base_load)

    def on_battery(self, m):
        t = self.now()
        self.bat_from_topic_t = t
        i = -m.current if math.isfinite(m.current) else None     # ROS: negative = discharging
        cells = len(m.cell_voltage) if len(m.cell_voltage) > 0 else None
        self.core.on_battery(t, m.voltage, i, cells, m.percentage)

    def on_motor_state(self, m):
        try:
            d = json.loads(m.data)
            self.core.on_currents(self.now(), [float(x) for x in d['i_motor']])
        except (ValueError, KeyError, TypeError):
            pass

    # ---------------------------------------------------------------- loop
    def tick(self):
        o = self.core.step(self.now())
        for lvl, text in self.core.events:
            self.log(lvl, text)
        self.core.events.clear()
        active = o['estop']['latched']
        if active and self.prev_active is not True:
            self.pub_estop.publish(Bool(data=True))            # the hardware plugin latches as well
        if o['state'] != self.prev_state:
            msg = f"safety state {self.prev_state} -> {o['state']}" + (f": {'; '.join(o['reasons'])}" if o['reasons'] else '')
            self.log(LEVEL_WARN if o['level'] else LEVEL_OK, msg)
            self.prev_state = o['state']
        self.k += 1
        every = lambda hz: self.k % max(1, int(round(self.rate / hz))) == 0  # noqa: E731
        if every(50):
            self.pub_hs.publish(Bool(data=bool(o['hard_stop'])))
            self.pub_scale.publish(Float64(data=float(o['speed_scale'])))
        if every(10):
            self.pub_state.publish(String(data=json.dumps(o)))
        if active != self.prev_active or every(1):
            self.pub_active.publish(Bool(data=bool(active)))
            self.prev_active = active
        if every(2):
            self.publish_diag(o)

    def publish_diag(self, o):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        def status(name, level, message, values):
            st = DiagnosticStatus(name=f'masqiller_safety: {name}', hardware_id='masqiller', message=message)
            st.level = bytes([level])
            st.values = [KeyValue(key=str(k), value=str(v)) for k, v in values.items()]
            arr.status.append(st)

        status('summary', o['level'], o['state'] + (': ' + '; '.join(o['reasons']) if o['reasons'] else ''),
               dict(hard_stop=o['hard_stop'], speed_scale=o['speed_scale']))
        w = o['watchdog']
        status('watchdog', LEVEL_ERROR if (w['heartbeat_stale'] or w['input_stale']) else LEVEL_OK,
               'heartbeat lost' if w['heartbeat_stale'] else 'input stale' if w['input_stale'] else
               'idle (no /cmd_vel)' if w['cmd_stale'] else 'ok', w)
        e = o['estop']
        status('estop', LEVEL_ERROR if e['latched'] else LEVEL_OK,
               f"LATCHED ({e['source']})" if e['latched'] else 'released', e)
        b = o['battery']
        status('battery', {'ok': LEVEL_OK, 'warn': LEVEL_WARN, 'limit': LEVEL_WARN, 'stop': LEVEL_ERROR}[b['stage']],
               f"{b['stage']}: {b['v']} V ({b['v_cell_filtered']} V/cell filtered)", b)
        for ch in o['channels']:
            bad = ch['oc'] or ch['diag_fault'] or ch['t_motor'] >= self.core.c['motor_t_stop']
            hot = ch['t_motor'] >= self.core.c['motor_t_warn'] or ch['t_driver'] >= self.core.c['driver_t_warn']
            status(f"motor {ch['name']}", LEVEL_ERROR if bad else LEVEL_WARN if hot else LEVEL_OK,
                   'over-current' if ch['oc'] else 'DIAG fault' if ch['diag_fault'] else 'hot' if hot else 'ok', ch)
        self.pub_diag.publish(arr)


def main():
    rclpy.init()
    n = SafetySupervisor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
