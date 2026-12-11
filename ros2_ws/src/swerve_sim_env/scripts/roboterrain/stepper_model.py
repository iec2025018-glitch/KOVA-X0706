#!/usr/bin/env python3
"""Sim-only stepper + absolute-encoder model for the masqiller steering (4x) and lift (4x) axes (opt-in).

The steering and lift axes are NEMA17 steppers (PR42HS40-1504-D, TMC2209). Under load a stepper can lose steps: the
rotor slips by whole electrical periods (4 full steps) and the board's step count no longer matches the axis. The
plain sim assumes perfect angles; this node puts the board and the motor between the commands and the joints:

  /steering_controller/commands  (swerve_driver, targets)  --+                 +--> /steering_controller/stepper
  /lift_controller/slewed        (lift_actuator, targets)  --+--> board  -->  plant      (true angles -> gz servo)
  /joint_states (gz truth: efforts = load, positions = encoder truth) --------+
     board  = stepper_axis.AxisController (mirror of the Teensy module): step generator, encoder outer loop,
              step-loss detection / re-sync / slow-down, auto-homing from the absolute angle
     plant  = stepper_axis.StepperPlant: pull-out torque-speed curve vs load torque from the joint effort
              (tyre scrub, kerb) -> lost steps + elastic load angle
  out /joint_states_hw            /joint_states with steer / lift positions replaced by what the board reports
                                  (encoder angle in closed loop, step count / cpu in open loop) - the real
                                  hardware plugin's view; driver and odometry are remapped to it by the launch
      /steer_encoders, /lift_encoders   sensor_msgs/JointState: decoded AS5600 angle (rad) / lift (m), only for
                                  axes with an encoder; separate from the commanded angles
      /stepper_model/steer_rate_scale   std_msgs/Float64MultiArray, per module 1.0 or slow_factor after a loss
      /stepper_model/state        std_msgs/String JSON at 10 Hz (truth, report, counters, lost steps, flags)
Parameters: config (yaml, default config/masqiller_models/stepper_model.yaml), axes ('steer,lift'),
  steer_encoders / lift_encoders (bool), slip (bool, false = ideal motor: the board logic only),
  initial_steer_deg ('' = yaml; comma list overrides, e.g. power-up angles for the homing test),
  encoder_source ('plant' = motor-model axis angle, default; 'joint' = gz joint position incl. its servo lag).
"""
import json
import math
import os
import random
import sys

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from stepper_axis import AS5600Model, AxisConfig, AxisController, ENC_COUNTS, StepperPlant  # noqa: E402


class Axis:
    def __init__(s, name, ctl, plant, enc, load_to_motor_unit, eff_sign, eff_scale, eff_tau, friction=0.0):
        s.name, s.ctl, s.plant, s.enc = name, ctl, plant, enc
        s.eff_sign, s.eff_scale, s.eff_tau, s.friction = eff_sign, eff_scale, eff_tau, friction
        s.eff_f = 0.0
        s.raw, s.valid = 0, False
        s.target = None


class StepperModel(Node):
    def __init__(self):
        super().__init__('stepper_model')
        path = self.declare_parameter('config', '').value
        if not path or not os.path.exists(path):
            path = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'config', 'masqiller_models',
                                'stepper_model.yaml')
        c = yaml.safe_load(open(path))['stepper_model']
        axes = [a.strip() for a in self.declare_parameter('axes', 'steer,lift').value.split(',') if a.strip()]
        enc_on = {'steer': self.declare_parameter('steer_encoders', False).value,
                  'lift': self.declare_parameter('lift_encoders', False).value}
        slip = self.declare_parameter('slip', True).value
        init_over = self.declare_parameter('initial_steer_deg', '').value
        # what the encoder sees: 'plant' = the axis angle from the motor model (the gz joint follows it through a
        # servo and lags by 1-3 cycles, which a real encoder read in the same cycle as the step counter never sees);
        # 'joint' = the gz joint position (includes that servo lag: false loss alarms at full steering speed)
        self.enc_src = self.declare_parameter('encoder_source', 'plant').value
        self.dt = 1.0 / float(c.get('rate_hz', 100.0))
        rng = random.Random(int(c.get('seed', 7)))
        mo, dr, pl = c['motor'], c['driver'], c.get('plant', {})
        ms = int(dr['microsteps']); fs = int(mo['full_steps_per_rev'])
        self.groups = {}
        for g in axes:
            a = c[g]
            if g == 'steer':
                cpu = fs * ms * a['gear_ratio'] / (2 * math.pi)
                k_load = 1.0 / (a['gear_ratio'] * a['gear_efficiency'])
                upr = 2 * math.pi
                init = [math.radians(v) for v in a.get('initial_deg', [0.0] * 4)]
                if init_over:
                    init = [math.radians(float(v)) for v in init_over.split(',')]
                cc = a['controller']
                kw = dict(max_vel=cc['max_vel'], max_acc=cc['max_acc'], min_pos=math.radians(cc['min_deg']),
                          max_pos=math.radians(cc['max_deg']), deadband=math.radians(cc['deadband_deg']),
                          loss_threshold=math.radians(cc['loss_threshold_deg']), home_tol=math.radians(cc['home_tol_deg']))
                fric = 0.0
                hs = math.radians(float(a.get('hard_stop_deg', 90.0)))   # URDF steer joint limit +-1.5708
                stops = (-hs, hs)
            else:
                cpu = fs * ms / a['lead_m']
                k_load = a['lead_m'] / (2 * math.pi * a['screw_efficiency'])
                upr = a['lead_m']
                init = list(a.get('initial_m', [0.0] * 4))
                cc = a['controller']
                kw = dict(max_vel=cc['max_vel'], max_acc=cc['max_acc'], min_pos=cc['min_m'], max_pos=cc['max_m'],
                          deadband=cc['deadband_m'], loss_threshold=cc['loss_threshold_m'], home_tol=cc['home_tol_m'])
                fric = float(a.get('sim_friction_n', 0.0))
                stops = (a.get('hard_stop_lo_m'), a.get('hard_stop_hi_m'))    # none unless configured
            kw.update(corr_gain=cc['corr_gain'], slow_factor=cc['slow_factor'], slow_hold_s=cc['slow_hold_s'],
                      home_samples=cc['home_samples'], enc_fail_limit=cc['enc_fail_limit'])
            ec = a['encoder']
            group = []
            for i, j in enumerate(a['joints']):
                if enc_on[g]:
                    off = rng.uniform(0, ENC_COUNTS)                     # magnet mounted at any angle
                    zero = int(round(off + rng.gauss(0.0, ec['calib_err_deg']) / 360.0 * ENC_COUNTS)) % ENC_COUNTS
                    enc = AS5600Model(rng, upr, 1, off, ec['ecc1_deg'], ec['ecc2_deg'], ec['noise_deg'],
                                      ec['rate_hz'], ec.get('dropout', 0.0))
                    cfg = AxisConfig(counts_per_unit=cpu, units_per_enc_rev=upr, enc_sign=1, enc_zero=zero,
                                     multiturn=(g == 'lift'), closed_loop=True, **kw)
                    ctl = AxisController(cfg, saved_pos=init[i])         # lift: position saved at power-down
                else:
                    enc = None
                    cfg = AxisConfig(counts_per_unit=cpu, units_per_enc_rev=upr, closed_loop=False, **kw)
                    ctl = AxisController(cfg)
                    ctl.set_counter_units(init[i])                       # homed by a switch (open-loop baseline)
                plant = StepperPlant(cpu, ms, mo['pullout_sps'], mo['pullout_nm'], mo['holding_torque_nm'],
                                     dr['run_current_scale'], dr['hold_current_scale'],
                                     k_load if slip else 0.0, mo['rotor_inertia_kgm2'] if slip else 0.0,
                                     initial=init[i], lag=bool(pl.get('load_lag', True)) and slip,
                                     refractory_s=float(pl.get('refractory_s', 0.03)),
                                     stop_lo=stops[0], stop_hi=stops[1])
                ax = Axis(j, ctl, plant, enc, k_load, float(a.get('effort_sign', 1.0)), float(a.get('effort_scale', 1.0)),
                          float(a.get('effort_filter_s', 0.03)), fric)
                group.append(ax)
            self.groups[g] = group
        self.truth = {}
        self.js_seen = False
        self.t_prev = None
        self.k = 0
        self.pub_cmd = {'steer': self.create_publisher(Float64MultiArray, '/steering_controller/stepper', 10),
                        'lift': self.create_publisher(Float64MultiArray, '/lift_controller/stepper', 10)}
        self.pub_enc = {'steer': self.create_publisher(JointState, '/steer_encoders', 20),
                        'lift': self.create_publisher(JointState, '/lift_encoders', 20)}
        self.pub_hw = self.create_publisher(JointState, '/joint_states_hw', 20)
        self.pub_rate = self.create_publisher(Float64MultiArray, '/stepper_model/steer_rate_scale', 10)
        self.pub_state = self.create_publisher(String, '/stepper_model/state', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(Float64MultiArray, '/steering_controller/commands',
                                 lambda m: self.on_target('steer', m), 10)
        self.create_subscription(Float64MultiArray, '/lift_controller/slewed', lambda m: self.on_target('lift', m), 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'stepper model: axes {axes}, encoders {enc_on}, slip {slip}, '
                               f'{fs}x{ms} microsteps, config {os.path.realpath(path)}')

    def on_target(self, g, m):
        if g in self.groups and len(m.data) == len(self.groups[g]):
            for ax, v in zip(self.groups[g], m.data):
                ax.target = float(v)

    def on_js(self, m):
        n = len(m.name)
        pos = list(m.position) if len(m.position) == n else [0.0] * n
        eff = list(m.effort) if len(m.effort) == n else [0.0] * n
        for k, name in enumerate(m.name):
            self.truth[name] = (pos[k], 0.0 if math.isnan(eff[k]) else eff[k])
        self.js_seen = True
        # the hardware plugin's view: board positions instead of the true joint positions
        rep = {ax.name: ax.ctl.position() for g in self.groups.values() for ax in g}
        out = JointState()
        out.header = m.header
        out.name = list(m.name)
        out.position = [rep.get(nm, p) for nm, p in zip(m.name, pos)]
        out.velocity = list(m.velocity)
        out.effort = list(m.effort)
        self.pub_hw.publish(out)

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_prev is None or not self.js_seen:
            self.t_prev = now
            return
        dt = now - self.t_prev
        if dt <= 0:
            return
        dt = min(dt, 0.05)
        self.t_prev = now
        stamp = self.get_clock().now().to_msg()
        for g, axes in self.groups.items():
            out = []
            for ax in axes:
                p, e = self.truth.get(ax.name, (ax.plant.position(), 0.0))
                e = ax.eff_sign * ax.eff_scale * e
                if ax.friction:                                    # sim-only lead-screw friction artefact
                    e = math.copysign(max(0.0, abs(e) - ax.friction), e)
                ax.eff_f += dt / (ax.eff_tau + dt) * (e - ax.eff_f)
                if ax.enc is not None:
                    ax.raw, ax.valid = ax.enc.read(dt, p if self.enc_src == 'joint' else ax.plant.position())
                if ax.target is None and (ax.ctl.flags & 1):
                    ax.target = ax.ctl.counter / ax.ctl.c.counts_per_unit   # no command yet: hold where homed
                tgt = ax.target if ax.target is not None else 0.0
                ax.ctl.update(dt, tgt, ax.raw, ax.valid)
                out.append(ax.plant.step(dt, ax.ctl.emitted, ax.eff_f))
            self.pub_cmd[g].publish(Float64MultiArray(data=out))
            if any(ax.enc is not None for ax in axes):
                js = JointState()
                js.header.stamp = stamp
                js.name = [ax.name for ax in axes if ax.enc is not None]
                js.position = [float(ax.ctl.enc_pos if ax.ctl.enc_pos is not None else float('nan'))
                               for ax in axes if ax.enc is not None]
                self.pub_enc[g].publish(js)
        if 'steer' in self.groups:
            self.pub_rate.publish(Float64MultiArray(data=[
                ax.ctl.c.slow_factor if ax.ctl.slow_t > 0 else 1.0 for ax in self.groups['steer']]))
        self.k += 1
        if self.k % 10 == 0:
            st = dict(t=round(now, 3))
            for g, axes in self.groups.items():
                ms = axes[0].plant.ms
                st[g] = dict(
                    true=[round(self.truth.get(ax.name, (0.0, 0.0))[0], 6) for ax in axes],
                    plant=[round(ax.plant.position(), 6) for ax in axes],
                    report=[round(ax.ctl.position(), 6) for ax in axes],
                    target=[None if ax.target is None else round(ax.target, 6) for ax in axes],
                    enc=[None if ax.ctl.enc_pos is None else round(ax.ctl.enc_pos, 6) for ax in axes],
                    lost_full_steps=[ax.plant.lost / ms for ax in axes],
                    slips=[ax.plant.slip_events for ax in axes],
                    stop_hits=[ax.plant.stop_hits for ax in axes],
                    loss_events=[ax.ctl.loss_events for ax in axes],
                    resync_full_steps=[round(ax.ctl.lost_counts / ms, 2) for ax in axes],
                    trim_full_steps=[round(ax.ctl.trim_counts / ms, 2) for ax in axes],
                    flags=[ax.ctl.flags for ax in axes],
                    load=[round(ax.eff_f, 4) for ax in axes],
                    tau_req=[round(ax.plant.tau_req, 4) for ax in axes],
                    tau_av=[round(ax.plant.tau_av, 4) for ax in axes])
            self.pub_state.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    n = StepperModel()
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
