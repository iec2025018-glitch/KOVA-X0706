#!/usr/bin/env python3
"""Sim stand-in for the Teensy 4.1 drive board: its link (heartbeat) AND its own motor output stage.

Link: publishes the same heartbeat as masqiller_hardware does on the real robot (diagnostic_msgs/DiagnosticStatus on
/hardware/heartbeat, 100 Hz; masqiller_system.cpp publish_heartbeat), so safety_supervisor runs unchanged.
  currents   '<wheel joint>.effort_raw' in mA: the board's CS reading (|i_motor| of /motor_model/state, low-passed, 0
             while the bridge brakes / is off), signed with i_motor
  battery    /motor_model/state v_batt -> 'vbat_mV'
  status     STATUS bits of protocol.hpp from the board model exactly as the firmware sets them (teensy_drive main.cpp
             status_bits, Stage F fill_snapshot): HW_ESTOP (loop open now), WATCHDOG, UNDERVOLT, FAULT, LATCHED,
             OVERCURRENT, OVERTEMP, LOWBATT
  flags      '<wheel joint>.flags' = AX_HOMED | the board's ch_flags (AX_FAULT, AX_OVERCURRENT, AX_OVERTEMP)
Test hooks (sim only):
  /sim/teensy/estop_button  std_msgs/Bool   true = mushroom pressed (loop open), false = released
  /sim/teensy/mute          std_msgs/Bool   true = the board goes silent (USB unplugged / firmware hang)
  /sim/teensy/inject        std_msgs/String 'diag:<0-3>' VNH EN/DIAG fault on that channel (latched like the chip
                                            until /safety/hw_reset), 'clear' drops every injection

Board output stage (11 Dec 2026): BoardModel mirrors the firmware's own safety logic, firmware/teensy_drive
lib/masq_safety/src/safety_core.cpp SafetyCore::step (l. 102-209, config safety_core.h l. 63-91) and src/main.cpp
control_tick (l. 225-268), stepped at the firmware's 1 kHz inside each tick. Its inputs are what the real board sees,
NOT the Jetson supervisor's /hard_stop:
  host CMD frames      every tick unless muted (the link). Their flags are built as masqiller_hardware
                       MasqillerSystem::write() (masqiller_system.cpp l. 664-752) builds them: ENABLE = no E-stop
                       (/estop latched true, or the board's HW_ESTOP status bit), SW_ESTOP = /estop, CLEAR_FAULTS in 5
                       frames after /safety/hw_reset; the wheel axes are MODE_VELOCITY only while the plugin's wheels
                       are armed (re-armed from |cmd| <= rearm_threshold after an E-stop / board latch / link loss) and
                       wheel_cmd_topic is fresh (cmd_timeout), else MODE_STOP (target 0 -> that wheel brakes)
  E-stop loop          the sim button (latches F_ESTOP_HW)
  EN/DIAG              the injected DIAG faults (read only while the outputs are enabled, as the firmware does)
  CS currents          |i_motor| of /motor_model/state while that wheel is driven; 0 in BRAKE / DISABLE (VNH5019 CS is
                       high-impedance in brake-to-GND; Stage F firmware.cpp: 'the CS mirrors the high side only'),
                       low-passed like main.cpp sample() (0.1 per 1 ms tick)
  battery ADC          /motor_model/state v_batt, low-passed like sample() (0.05 per 1 ms tick)
Latches of its own (same thresholds as the firmware): HW E-stop + DIAG -> DISABLE; I2t / peak over-current, motor /
driver over-temperature estimate, LV stop -> BRAKE; no host yet / heartbeat > 100 ms / no ENABLE / SW_ESTOP -> BRAKE
(WATCHDOG, not latched); only ARMED (re-armed from a ~0 command) -> DRIVE.
  out  /board/output_mode  std_msgs/String  'DRIVE' | 'BRAKE' | 'DISABLE' (the wheels' effective VNH5019 state), every
                                            tick, also while muted (it is the board's physics, not its link);
                                            motor_model.py applies it
       '<MODE>[;cap=<rad/s>;slew=<rad/s^2>]': cap = CONFIG max_vel x the board's speed_scale (the
                                            firmware CAPS |target| there: LV / OT limit stage = last line of
                                            defence, the supervisor's speed_scale is the planned limit), slew = the
                                            CONFIG max_acc reference ramp of the wheel PI
  out  /board/state        std_msgs/String  JSON, 10 Hz: firmware state, mode, latched / transient faults, I2t, CS,
                                            battery stage, host-link view, and 'status' / 'flags' (the same integers
                                            as the heartbeat)
Approximations: the wheel PI itself is not modelled (motor_model.py does the DRIVE physics on the capped, ramped
reference); a muted board is modelled as USB unplugged (board alive, no frames),
not as a firmware hang (outputs frozen); host frames arrive once per tick (100 Hz).
Parameter brake_output: 'BRAKE' (default, teensy_drive vnh_brake: PWM high, terminals shorted) or 'DISABLE' (what the
Stage F masqiller_teensy firmware does: INA = INB = 0 with PWM 0, which per the VNH5019 datasheet turns the low sides
off too, i.e. open terminals).
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from std_msgs.msg import Bool, Empty, Float64MultiArray, String

from safety_core import MOTOR_PROFILES, Battery, I2t, Thermal, profile_for_variant

WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']
# protocol.hpp STATUS bits and axis flags
ST_HW_ESTOP, ST_WATCHDOG, ST_UNDERVOLT, ST_FAULT, ST_LATCHED, ST_OVERCURRENT, ST_OVERTEMP, ST_LOWBATT = \
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
AX_HOMED, AX_FAULT, AX_OVERCURRENT, AX_OVERTEMP = 0x01, 0x10, 0x40, 0x80
DRIVE, BRAKE, DISABLE = 'DRIVE', 'BRAKE', 'DISABLE'

# firmware fault bits (safety_core.h Fault)
F_ESTOP_HW, F_ESTOP_SW, F_HEARTBEAT, F_DISABLED, F_DIAG, F_OVERCURRENT = 1, 2, 4, 8, 16, 32
F_OT_MOTOR, F_OT_DRIVER, F_LV_STOP, F_LV_LIMIT, F_LV_WARN, F_OT_LIMIT, F_OT_WARN, F_NO_HOST_YET = \
    64, 128, 256, 512, 1024, 2048, 4096, 8192
FAULT_NAMES = {F_ESTOP_HW: 'ESTOP_HW', F_ESTOP_SW: 'ESTOP_SW', F_HEARTBEAT: 'HEARTBEAT', F_DISABLED: 'DISABLED',
               F_DIAG: 'DIAG', F_OVERCURRENT: 'OVERCURRENT', F_OT_MOTOR: 'OT_MOTOR', F_OT_DRIVER: 'OT_DRIVER',
               F_LV_STOP: 'LV_STOP', F_LV_LIMIT: 'LV_LIMIT', F_LV_WARN: 'LV_WARN', F_OT_LIMIT: 'OT_LIMIT',
               F_OT_WARN: 'OT_WARN', F_NO_HOST_YET: 'NO_HOST_YET'}

# SafetyConfig defaults (safety_core.h l. 63-91), in the key names of masqiller_safety safety_core.py, whose Battery /
# I2t / Thermal classes are line-for-line the firmware's BatteryMonitor / I2tMonitor / ThermalModel
FW_CFG = dict(
    heartbeat_timeout=0.100, cells=3, v_warn=3.50, v_limit=3.40, v_stop=3.30, v_hyst=0.05, v_confirm_s=0.5,
    r_pack_ohm=0.09, base_load_a=2.0, v_filter_tau_s=2.0, v_floor_cell=3.0, v_floor_s=0.3,
    i_cont_a=0.8, i2t_max=2.0, i_peak_a=5.0, i_peak_s=0.020, i2t_rearm_frac=0.5, ambient_c=25.0,
    motor_r25_ohm=10.0, motor_tempco=0.00393, motor_rth=15.0, motor_cth=15.0,
    motor_t_warn=100.0, motor_t_limit=110.0, motor_t_stop=120.0,
    driver_r25_ohm=0.036, driver_tempco=0.006, driver_rth=40.0, driver_cth=2.0,
    driver_t_warn=110.0, driver_t_limit=125.0, driver_t_stop=140.0,
    lv_limit_scale=0.5, ot_limit_scale=0.5,
    rearm_cmd_abs=1.0)                # counts/s
FW_TICK = 0.001                       # CONTROL_US (teensy_drive include/pins.h)
WHEEL_SCALE = 131.6549                # counts per rad (masqiller_bringup hardware.yaml joints.wheel.scale)


def fault_names(bits):
    return [n for b, n in FAULT_NAMES.items() if bits & b]


def default_motor_variant():
    """the `variant:` of swerve_sim_env config/masqiller_models/motor_model.yaml (as spawn_masqiller / nav.launch), or ''"""
    try:
        import os
        import yaml
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models', 'motor_model.yaml')
        with open(p) as f:
            return str(yaml.safe_load(f)['motor_model']['variant'])
    except Exception:  # noqa: BLE001  (no swerve_sim_env: real-robot install)
        return ''


class BoardModel:
    """SafetyCore::step + the output part of control_tick, one 1 kHz firmware tick per step() call. No ROS."""

    def __init__(self, cfg=None, profile=None):
        # profile: a safety_core.MOTOR_PROFILES key (per-channel I2t / peak / winding R of that motor), None = FW_CFG
        # as is (the JGB37-520 values); cfg entries win over both
        self.profile = profile
        self.c = c = dict(FW_CFG, **(MOTOR_PROFILES[profile] if profile else {}), **(cfg or {}))
        self.bat = Battery(c)
        self.i2t = [I2t(c) for _ in range(4)]
        self.tm = [Thermal(c, 'motor_') for _ in range(4)]
        self.td = [Thermal(c, 'driver_') for _ in range(4)]
        self.t_last = None; self.t_host = None
        self.host_seen = False; self.host_enable = False; self.host_sw_estop = False; self.cmd_abs = 0.0
        self.latched = 0; self.transient = 0
        self.diag_latched = [False] * 4; self.ot_latched = [False] * 4
        self.state = 'BOOT'; self.mode = BRAKE; self.scale = 0.0; self.stage = 0
        self.outputs_disabled = True          # setup(): vnh_disable_all_fast()
        self.axis_velocity = [False] * 4      # wheel axis mode of the newest CMD (MODE_VELOCITY or not)
        self.cs = [0.0] * 4                   # filtered |CS| current, A
        self.vbat = 0.0                       # filtered battery ADC, V
        self.output = [DISABLE] * 4           # what each VNH5019 does now

    def step(self, t, frame=None, estop_open=False, diag_low=(False,) * 4, i_motor=(0.0,) * 4, v_batt=None):
        """t: board time (s). frame: None (no CMD arrived since the last tick) or dict(enable, sw_estop, clear,
        axis_velocity (4 bools), cmd_abs (counts/s)). i_motor: true motor currents (A), v_batt: pack voltage (V) or
        None (unknown yet: the battery monitor is not stepped)."""
        c = self.c
        # ---- sample(): CS mirrors the high side only (0 unless the bridge drives), ADC low-pass
        for k in range(4):
            i = abs(i_motor[k]) if self.output[k] == DRIVE else 0.0
            self.cs[k] += 0.1 * (i - self.cs[k])
        if v_batt is not None:
            self.vbat = v_batt if self.vbat <= 0 else self.vbat + 0.05 * (v_batt - self.vbat)
        # ---- SafetyCore::step
        dt = 0.0 if self.t_last is None else min(max(t - self.t_last, 0.0), 0.1)
        self.t_last = t
        if frame is not None:
            self.t_host = t; self.host_seen = True
            self.host_enable, self.host_sw_estop = bool(frame['enable']), bool(frame['sw_estop'])
            self.cmd_abs = abs(frame['cmd_abs'])
            self.axis_velocity = list(frame['axis_velocity'])
        hb_ok = self.host_seen and t - self.t_host <= c['heartbeat_timeout'] + 1e-9
        tr = 0
        if estop_open:
            self.latched |= F_ESTOP_HW
        i_sum = 0.0
        for k in range(4):
            i = self.cs[k]
            i_sum += i
            if diag_low[k] and not self.outputs_disabled:     # DIAG only meaningful while not pulled low by us
                self.diag_latched[k] = True
            if self.i2t[k].step(dt, i):
                self.latched |= F_OVERCURRENT
            tm, td = self.tm[k].step(dt, i), self.td[k].step(dt, i)
            if tm >= c['motor_t_stop']:
                self.latched |= F_OT_MOTOR; self.ot_latched[k] = True
            if td >= c['driver_t_stop']:
                self.latched |= F_OT_DRIVER; self.ot_latched[k] = True
            if tm >= c['motor_t_limit'] or td >= c['driver_t_limit']:
                tr |= F_OT_LIMIT
            if tm >= c['motor_t_warn'] or td >= c['driver_t_warn']:
                tr |= F_OT_WARN
        if any(self.diag_latched):
            self.latched |= F_DIAG
        if v_batt is not None or self.bat.init:
            self.stage = self.bat.step(dt, self.vbat, i_sum + c['base_load_a'], c['cells'])
        if self.stage >= 3:
            self.latched |= F_LV_STOP
        if self.stage == 2:
            tr |= F_LV_LIMIT
        if self.stage >= 1:
            tr |= F_LV_WARN
        # CLEAR_FAULTS: release every cause that is gone, only from a ~zero command
        if frame is not None and frame.get('clear') and self.latched and self.cmd_abs <= c['rearm_cmd_abs']:
            keep = F_ESTOP_HW if estop_open else 0
            for k in range(4):
                self.diag_latched[k] = False
                if not self.i2t[k].clear():
                    keep |= F_OVERCURRENT
                if self.ot_latched[k]:
                    if self.tm[k].t < c['motor_t_limit'] and self.td[k].t < c['driver_t_limit']:
                        self.ot_latched[k] = False
                    else:
                        keep |= self.latched & (F_OT_MOTOR | F_OT_DRIVER)
            if not self.bat.clear():
                keep |= F_LV_STOP
            self.latched &= keep
        # state machine
        mode = BRAKE
        if self.latched:
            self.state = 'LATCHED'
            mode = DISABLE if self.latched & (F_ESTOP_HW | F_DIAG) else BRAKE
        elif not self.host_seen:
            self.state = 'DISARMED'; tr |= F_NO_HOST_YET
        elif not hb_ok:
            self.state = 'WATCHDOG'; tr |= F_HEARTBEAT
        elif not self.host_enable or self.host_sw_estop:
            self.state = 'WATCHDOG'; tr |= F_ESTOP_SW if self.host_sw_estop else F_DISABLED
        elif self.state == 'ARMED' or self.cmd_abs <= c['rearm_cmd_abs']:
            self.state = 'ARMED'; mode = DRIVE
        elif self.state in ('BOOT', 'LATCHED'):
            self.state = 'DISARMED'
        self.mode, self.transient = mode, tr
        sc = 1.0 if self.state == 'ARMED' else 0.0
        if tr & F_LV_LIMIT:
            sc = min(sc, c['lv_limit_scale'])
        if tr & F_OT_LIMIT:
            sc = min(sc, c['ot_limit_scale'])
        self.scale = sc
        # ---- control_tick outputs
        if mode == DISABLE:
            self.outputs_disabled = True
        elif self.outputs_disabled and not estop_open:
            self.outputs_disabled = False
        self.output = [DISABLE if self.outputs_disabled else
                       DRIVE if (mode == DRIVE and self.axis_velocity[k]) else BRAKE for k in range(4)]
        return self.output

    def status_bits(self, estop_open):
        """teensy_drive main.cpp status_bits() / Stage F fill_snapshot()"""
        f = self.latched | self.transient
        return ((ST_HW_ESTOP if estop_open else 0) |
                (ST_WATCHDOG if f & (F_HEARTBEAT | F_DISABLED | F_ESTOP_SW | F_NO_HOST_YET) else 0) |
                (ST_UNDERVOLT if f & F_LV_STOP else 0) | (ST_FAULT if f & F_DIAG else 0) |
                (ST_LATCHED if self.latched else 0) | (ST_OVERCURRENT if f & F_OVERCURRENT else 0) |
                (ST_OVERTEMP if f & (F_OT_MOTOR | F_OT_DRIVER | F_OT_LIMIT) else 0) |
                (ST_LOWBATT if f & (F_LV_WARN | F_LV_LIMIT) else 0))

    def axis_flags(self):
        """safety_core.cpp l. 199-207 ch_flags | AX_HOMED (DC wheels need no reference)"""
        c = self.c
        return [AX_HOMED | (AX_FAULT if self.diag_latched[k] else 0) | (AX_OVERCURRENT if self.i2t[k].trip else 0) |
                (AX_OVERTEMP if (self.ot_latched[k] or self.tm[k].t >= c['motor_t_limit'] or
                                 self.td[k].t >= c['driver_t_limit']) else 0) for k in range(4)]


class TeensySim(Node):
    def __init__(self):
        super().__init__('teensy_sim')
        self.rate = self.declare_parameter('rate', 100.0).value
        topic = self.declare_parameter('heartbeat_topic', '/hardware/heartbeat').value
        # host-side (masqiller_hardware plugin) parameters, masqiller_bringup hardware.yaml / masqiller_shared.yaml
        wcmd = self.declare_parameter('wheel_cmd_topic', '/wheel_controller/commands').value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.5).value
        self.link_timeout = self.declare_parameter('link_timeout', 0.25).value
        self.rearm_thr = self.declare_parameter('rearm_threshold', 0.05).value
        self.brake_output = str(self.declare_parameter('brake_output', BRAKE).value).upper()
        # CONFIG the plugin sends (hardware.yaml joints.wheel max_velocity / max_acceleration), as the firmware clamps it
        self.max_vel = min(max(float(self.declare_parameter('wheel_max_velocity', 15.0).value), 0.0), 20.0)
        self.max_acc = min(max(float(self.declare_parameter('wheel_max_acceleration', 40.0).value), 1.0), 40.0)
        if self.brake_output not in (BRAKE, DISABLE):
            self.get_logger().warning(f'brake_output {self.brake_output!r} unknown: BRAKE'); self.brake_output = BRAKE
        self.pub = self.create_publisher(DiagnosticStatus, topic, 20)
        self.pub_mode = self.create_publisher(String, '/board/output_mode', 10)
        self.pub_state = self.create_publisher(String, '/board/state', 10)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/motor_model/state', self.on_motor, 10)
        self.create_subscription(Bool, '/sim/teensy/estop_button', self.on_button, rel)
        self.create_subscription(Bool, '/sim/teensy/mute', self.on_mute, rel)
        self.create_subscription(String, '/sim/teensy/inject', self.on_inject, rel)
        self.create_subscription(Empty, '/safety/hw_reset', self.on_reset, rel)
        self.create_subscription(Bool, '/estop', self.on_estop, rel)               # as the plugin's estop_topic
        self.create_subscription(Float64MultiArray, wcmd, self.on_wheel_cmd, 10)   # as the plugin's watchdog_topic
        self.i = [0.0] * 4
        self.v = None
        self.button = False
        self.estop_latched = False
        self.diag = [False] * 4
        self.mute = False
        self.n = 0
        # host (plugin) view
        self.sw_estop = False; self.clear_frames = 0; self.armed = False
        self.wcmd = None; self.t_wcmd = None; self.t_mute = None
        # motor profile of the board's channel limits (25 Dec codefix): parameter motor_variant ('' = the variant of
        # swerve_sim_env motor_model.yaml, the sim's motor); unknown -> FW_CFG (JGB37-520) with a warning
        mv = str(self.declare_parameter('motor_variant', '').value or '') or default_motor_variant()
        prof = profile_for_variant(mv)
        if prof is None:
            self.get_logger().warning(f'teensy_sim: no board profile for motor variant {mv!r}: FW_CFG (JGB37-520) limits')
        self.board = BoardModel(profile=prof); self.t_board = None; self.k = 0; self.prev_out = None
        bc = self.board.c
        self.get_logger().info(f'teensy_sim: motor {mv or "?"} -> board profile {prof or "FW_CFG"}: I_cont {bc["i_cont_a"]} A, '
                               f'I2t {bc["i2t_max"]} A^2s, peak {bc["i_peak_a"]} A')
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f'teensy_sim: heartbeat on {topic} at {self.rate:.0f} Hz; board output stage on '
                               f'/board/output_mode (brake_output {self.brake_output})')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_motor(self, m):
        try:
            d = json.loads(m.data)
            self.i = [float(x) for x in d['i_motor']]
            self.v = float(d['v_batt'])
        except (ValueError, KeyError, TypeError):
            pass

    def on_button(self, m):
        self.button = bool(m.data)
        if self.button:
            self.estop_latched = True
        self.get_logger().warning(f'sim E-stop button {"PRESSED" if self.button else "released"}')

    def on_mute(self, m):
        self.mute = bool(m.data)
        self.t_mute = self.now() if self.mute else None
        self.get_logger().warning('heartbeat ' + ('MUTED' if self.mute else 'resumed'))

    def on_inject(self, m):
        s = m.data.strip()
        if s.startswith('diag:'):
            k = int(s.split(':')[1])
            self.diag[k] = True
            self.get_logger().warning(f'injected VNH DIAG fault on channel {k}')
        elif s == 'clear':
            self.diag = [False] * 4

    def on_reset(self, _m):
        # CLEAR_FAULTS: the chip latch clears (the injected fault is assumed gone); the E-stop latch only with the
        # button released. The plugin sends CLEAR_FAULTS in its next 5 CMD frames.
        self.diag = [False] * 4
        if not self.button:
            self.estop_latched = False
        self.clear_frames = 5

    def on_estop(self, m):
        self.sw_estop = bool(m.data)          # plugin: true engages, false releases

    def on_wheel_cmd(self, m):
        if len(m.data) == 4:
            self.wcmd, self.t_wcmd = list(m.data), self.now()

    def host_frame(self, t):
        """the CMD frame MasqillerSystem::write() sends this cycle (None while the link is cut)"""
        b = self.board
        hw = self.button                                  # STATUS_HW_ESTOP of the last STATE (live pin)
        estop = hw or self.sw_estop
        link_lost = self.mute and t - self.t_mute > self.link_timeout
        cmds = self.wcmd or [0.0] * 4
        if estop or b.latched or link_lost:
            self.armed = False
        elif not self.armed and all(abs(x) <= self.rearm_thr for x in cmds):
            self.armed = True
        stale = self.t_wcmd is None or t - self.t_wcmd > self.cmd_timeout
        vel = self.armed and not stale
        clear = self.clear_frames > 0
        self.clear_frames = max(self.clear_frames - 1, 0)
        if self.mute:
            return None
        return dict(enable=not estop, sw_estop=self.sw_estop, clear=clear, axis_velocity=[vel] * 4,
                    cmd_abs=max(abs(x) for x in cmds) * WHEEL_SCALE if vel else 0.0)

    def board_tick(self, t):
        if self.t_board is None:
            self.t_board = t - FW_TICK
        n = max(1, min(int(round((t - self.t_board) / FW_TICK)), 200))
        tb0, dtb = self.t_board, (t - self.t_board) / n
        frame = self.host_frame(t)
        for j in range(n):            # the frame is consumed by the first firmware tick after it arrived
            self.board.step(tb0 + (j + 1) * dtb, frame if j == 0 else None, self.button, self.diag, self.i, self.v)
        self.t_board = t
        out = [self.brake_output if o == BRAKE else o for o in self.board.output]
        s = out[0] if len(set(out)) == 1 else ','.join(out)
        self.pub_mode.publish(String(data=f'{s};cap={self.max_vel * self.board.scale:.4f};slew={self.max_acc:.4f}'))
        if s != self.prev_out:
            msg = (f'board output {self.prev_out} -> {s} (state {self.board.state}, '
                   f'faults {fault_names(self.board.latched | self.board.transient)})')
            if s == DRIVE:
                self.get_logger().info(msg)
            else:
                self.get_logger().warning(msg)
            self.prev_out = s
        self.k += 1
        if self.k % max(1, int(round(self.rate / 10.0))) == 0:
            b = self.board
            self.pub_state.publish(String(data=json.dumps(dict(
                t=round(t, 3), state=b.state, mode=b.mode, output=out, latched=fault_names(b.latched),
                transient=fault_names(b.transient), i2t=[round(x.e, 3) for x in b.i2t],
                cs_a=[round(x, 3) for x in b.cs], v_cell_filtered=round(b.bat.v_eff, 3) if b.bat.init else None,
                battery_stage=b.stage, hb_age=round(t - b.t_host, 3) if b.t_host is not None else None,
                status=b.status_bits(self.button), flags=b.axis_flags(), speed_scale=b.scale,
                cap_rad_s=round(self.max_vel * b.scale, 4),
                host=dict(enable=b.host_enable, sw_estop=b.host_sw_estop, wheels_armed=self.armed,
                          axis_velocity=b.axis_velocity[0], muted=self.mute)))))

    def tick(self):
        self.board_tick(self.now())
        if self.mute:
            return
        self.n += 1
        b = self.board
        status = b.status_bits(self.button)
        flags = b.axis_flags()
        st = DiagnosticStatus(name='masqiller_hardware: heartbeat (teensy_sim)', hardware_id='sim',
                              message=f'rx {self.n}')
        st.level = bytes([2 if status & (ST_HW_ESTOP | ST_FAULT) else 0])
        kv = [KeyValue(key='rx_states', value=str(self.n)), KeyValue(key='status', value=str(status)),
              KeyValue(key='vbat_mV', value=str(int((self.v or 0.0) * 1000)))]
        for k, w in enumerate(WHEELS):
            kv.append(KeyValue(key=f'{w}.flags', value=str(flags[k])))
            kv.append(KeyValue(key=f'{w}.effort_raw', value=f'{math.copysign(b.cs[k], self.i[k]) * 1000.0:.1f}'))
        st.values = kv
        self.pub.publish(st)


def main():
    rclpy.init()
    n = TeensySim()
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
