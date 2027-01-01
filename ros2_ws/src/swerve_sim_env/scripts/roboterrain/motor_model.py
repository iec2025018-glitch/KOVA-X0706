#!/usr/bin/env python3
"""A5 wheel motor + battery model for masqiller: the wheel commands become what four brushed DC gear motors
(JGB37-520, 12 V) fed from the battery can actually deliver.

Topics
  in   /wheel_controller/commands  std_msgs/Float64MultiArray  requested wheel speeds, rad/s, FL FR RL RR
  in   /joint_states                sensor_msgs/JointState      wheel / steer / lift / width velocity + effort
  out  /wheel_controller/motor      std_msgs/Float64MultiArray  speed the motors deliver (to the velocity servo)
  out  /battery_state               sensor_msgs/BatteryState    pack voltage, current, SoC (motor V comes from it)
  out  /motor_model/state           std_msgs/String (JSON)      per wheel: current, winding temp, load / available
                                                                torque, max speed, limited flag; load breakdown
Parameters: config (path of motor_model.yaml), variant (overrides the yaml `variant`, '' = keep),
            fault_topic ('' = off, the default: no fault code runs). Set (e.g. /fault_injector/state, by
            fault_injector.py) to inject per-wheel drive faults, std_msgs/String JSON
            {"faults": {"<corner>": {"mode": "free" | "locked"}}, "free_speed": {"<corner>": rad/s}}:
              free    open circuit: no motor torque, current 0; the wheel is commanded to the free-rolling speed the
                      injector computes (the sim wheel joint is a velocity servo, so free rolling is emulated)
              locked  gearbox jam / shorted motor: the wheel is held at 0 rad/s (servo effort cap 1.5 N m = the
                      sliding torque mu N r, i.e. it skids); the driver still pushes stall current into it
            Faulted wheels are left out of the common load share (3 motors carry the traction load).
            board_mode_topic ('/board/output_mode', '' = off), board_mode_timeout (0.25 s): see below.

Board output stage (11 Dec 2026). in /board/output_mode std_msgs/String, published by masqiller_safety teensy_sim.py
(the Teensy drive board's own SafetyCore + host-link mirror): 'DRIVE' | 'BRAKE' | 'DISABLE' for all four wheels, or
four comma-separated tokens FL,FR,RL,RR, optionally followed by ';cap=<rad/s>;slew=<rad/s^2>': the board caps
|target| at cap (CONFIG max_vel x its speed_scale: 7.5 rad/s in its LV / OT limit stage) and ramps its wheel-PI
reference at slew (CONFIG max_acc, 40 rad/s^2); the model's request is that reference (a hard stop to 0 then takes
7.5 / 40 = 0.19 s, as on the board, not the motor's ~0.11 s). No message, or none for board_mode_timeout -> DRIVE for every wheel: the
DRIVE path is the unchanged model below (bit-identical to the model without this input), so every campaign that runs
without the safety stack is unaffected.
  DRIVE    the VNH5019 is driven by the board's speed PI (a 0 target = active reverse-voltage braking): Motor.step.
  BRAKE    INA = INB = 0, low sides on (teensy_drive main.cpp vnh_brake): terminals shorted. Motor.passive: only the
           back-EMF current I = -Ko w / R flows (nothing from the battery: the short returns no power), the wheel is
           slowed by Ko (Ko w / R) + Coulomb friction Ko I0 (+ the viscous cv term) + the load, and the velocity
           servo is commanded the resulting decaying speed (not 0). A stopped shorted motor makes no torque: at
           standstill only friction (Ko I0) holds a load; a larger one turns the wheel.
  DISABLE  VNH EN/DIAG low (DIAG fault) or motor power cut (hardware E-stop contactor): terminals open, I = 0, the
           wheel coasts against friction and load only.
The friction in BRAKE / DISABLE uses fr()'s I0 and cv as exact Coulomb friction with stiction (fr()'s tanh smoothing
through 0 is for the driven case; without a drive it would let any load creep the wheel). Like step()'s reverse-drive
torque, the back-driven gearbox loss (1/eta) is NOT added to the brake torque (conservative: weakest braking).
The load in BRAKE / DISABLE is NOT the 0.3 s effort_filter_s value the DRIVE path uses, but passive_effort_filter_s
(default 0 = the last model step's effort, its inertial share removed with the same delay as in DRIVE). 11 Dec, T4:
the robot stalled against a wall holds a real contact preload (0.9 N m per wheel offline); braking lets the wall push
it back ~1 mm, which releases the preload within ~10 ms. With the 0.3 s filter the model kept applying the vanished
preload for ~0.3 s (0.26 N m s of phantom impulse) and spun the braked wheels backwards to 20 rad/s (sim: 11.9 rad/s
1 s after the trip, robot driven ~0.8 m off the wall). A passive wheel is moved only by the load present now, against
dynamic braking + friction; the steady state (a slope in BRAKE) is unchanged. The DRIVE path is untouched.

Standstill load (self-lock fix, 11 Dec 2026; yaml standstill_load: motion, default; 'reaction' = the old path). A wheel
the model commands to ~0 and that does not turn (|w_out|, |w_meas| < hold_speed_eps) is HELD by the rigid sim velocity
servo; its joint effort is then a constraint reaction, which on uneven ground includes the preload of four
velocity-held wheels on one rigid chassis. The old path filtered that reaction as the load: Rubicon A2 (1.2 deg, nose
down: gravity asks -0.03 N m per wheel) read +0.115 N m on every wheel > the 0.107 N m available at stall, so w_max 0,
the request was never passed on (wmot 0 for 3 s of vx 0.2), the reaction stayed, and every wheel drew stall current
(1.14 A) at ZERO command. A real motor applies its torque and the wheel turns if that beats the real resistance; the
preload of a compliant real chassis never builds up beyond what the motors can hold. Held, the DRIVE load is now:
  - request != 0 in the direction and at the steer angle (hold_steer_tol) of the last request-driven motion: the load
    measured in that motion (a real stall at a kerb / too steep a slope stays stalled: no creep cycle);
  - otherwise (zero request, first start, direction or steer changed): the static load only, the slope torque
    (m/4) g r (slope along the wheel, see "Gravity load" below; with gravity_feedforward it is in grav already).
    Zero command on flat ground -> 0 A; on a slope the active hold current of the firmware's speed PI (gravity
    share, same current convention as before).
The reaction is not used, so breakaway is decided by the motion: once the wheel turns, the measured effort is the real
load (preload released) and the usual 0.3 s path limits it. Moving wheels, the passive (BRAKE / DISABLE) path, the
current clamp, plugging and the battery model are unchanged; with no hold the output is bit-identical to 'reaction'.

Gravity load (slope_torques; the standstill static load and gravity_feedforward; terrain-load fix, 11 Dec 2026).
  per wheel  tau_g = -(m/4) r (g_b . u),  g_b = gravity in base_link, u = the wheel's rolling direction ALONG THE
  CONTACT PLANE (unit, perpendicular to the axle), m = URDF total (vehicle_mass_from_urdf) else vehicle_mass_kg.
  Attitude source (gravity_attitude_source): imu = /imu/data (sensor-data QoS); gt = Gazebo ground truth, the
  model's world pose on gz /world/<gt_world>/pose/info (gz-transport; world '' = discovered with topic_list), for
  the sim only; auto (default) = the IMU while it delivers (<= 0.5 s old), else gt. sensors:=false runs (slope
  ladders, rough_set, safety) publish no /imu/data, so before this the held wheel's slope load was 0 and holds were
  free. No source -> 0 and ONE get_logger().warning() (5 s sim after the first need).
  Contact plane (gravity_terrain_plane, default on): the friction forces that hold the robot act in the contact
  plane, so only the in-plane gravity component m g sin(grade) loads the wheels; the BODY attitude (IMU / pose)
  also contains the lean of the body on its suspension springs and lifts (regress 18:22: body 11.97 deg on the
  10 deg board -> motor load 0.3044 N m = m g r sin(11.97 deg) / 4 instead of 0.2548 = the joint effort). The
  plane is the least-squares plane through the 4 wheel centres in base_link, from forward kinematics of the URDF
  chains base_link -> width -> lift -> steer -> suspension -> wheel (robot_description) at the /joint_states
  positions; for equal wheel radii it is parallel to the contact plane (offset r along its normal). u = axle x n
  (axle from the FK, so the steer angle is in it). On a flat plane under the body (n = z) this is exactly the old
  (cos d, sin d) formula. Uneven ground: the mean contact plane of the four wheels; the correction is clamped to
  terrain_plane_max_deg. No robot_description / wheel chain -> the body attitude (old behaviour).

Roll-back (yaml rollback: true, default; false = the old model, bit-identical). Before this a DRIVE wheel whose gravity
load exceeded the motor was commanded max(w, 0): the rigid sim velocity servo then held it at 0 with up to 1.5 N m
(slope ladder 15/20/25 deg: creep 0.0, v_end ~0), and a downhill request was never exceeded however steep the grade.
A real backdrivable spur-gear motor is pushed back instead. Quasi-static per wheel, gearbox output, joint frame:
  Gearbox power flow (the asymmetry). Forward (motor drives the load):  tau_out = eta_g tau_in.  Back-driven (the load
  drives the motor; every roll-back, every BRAKE / DISABLE stop):  tau_in = eta_b tau_out, i.e. the load must apply
  tau_in / eta_b; the mesh friction now RESISTS the load. Mesh with Coulomb friction (loss proportional to the
  transmitted load): eta_b = 2 - 1/eta_f per stage (Sim & Ramos, "The dynamic effect of mechanical losses of actuators
  on the equations of motion of legged robots", arXiv:2011.02506, eq. 15 after Matsuki, Nagano & Fujimoto, IEEE/ASME
  T-Mech 24(6) 2019, in the small-ratio limit; the same relation as MathWorks Simscape's gear loss model, forward loss
  1 - eta, backward loss 1/eta - 1, "Model Gears with Losses"). eta_b < eta_f always; eta_f <= 0.5 per stage -> 0
  (self-locking). Per stage for n stages: eta_s = eta_g^(1/n), eta_bg = (2 - 1/eta_s)^n.
  Splitting the lumped eta. The vendor-derived eta (0.297 for the 330 rpm: vendor stall torque / (Ko (I_stall - I0)))
  cannot all be mesh friction: a 0.297 spur train would nearly self-lock (eta_bg = (2 - 1/0.297^(1/3))^3 = 0.125,
  G_b 8: a driven wheel would hold any slope, a shorted one ~8 deg), and small spur gearboxes are backdrivable. The mesh gets gearbox_mesh_efficiency eta_g (0.6: the yaml's "real 5-stage spur gearbox ~0.5-0.65" and
  the _eta06 variant), the rest is a motor torque deficit k_m = eta / eta_g (torque per amp below Ke, i.e. the vendor
  stall torque / current inconsistency), which acts in BOTH directions. Forward unchanged: tau_out = eta Ko (i - I0).
  Back-driven: tau_load = (k_m / eta_bg) Ko (i + I0 + cv |w|) = G_b Ko (i + I0 + cv |w|)       (G_b: self.gb)
  330 rpm: k_m 0.495, eta_bg 0.540 (3 stages) -> G_b 0.917;  _eta06: k_m 1 -> G_b 1.852. backdrive_efficiency sets
  eta_bg directly. Uncalibrated: the bench decides (hang a weight on the wheel: terminals open / shorted / driven).
  Gravity G = |tau_g| (slope_torques, the CONTACT-plane slope load; never the measured effort: a kerb or wall reaction
  only resists, it does not push the robot back: the reason allow_backdrive stays false), d = sign(tau_g) = the
  direction the motor must push.
  DRIVE (board speed PI, any request that is not downhill faster than the roll-back; a 0 target included: the PI
  winds up to full duty in d as soon as the wheel rolls back): full voltage in d, plugging current
  i = min(I_lim, (V + Ko u) / R) at roll-back speed u = -d w >= 0:
      J_tot du/dt = G - G_b Ko (i(u) + I0 + cv u)
      holds (u = 0) while G <= tau_hold = G_b Ko (V / R + I0)          (330 rpm, 12.2 V: 0.385 N m = 15.2 deg at 15 kg)
      else u_eq = (G - tau_hold) / (G_b (Ko^2 / R + Ko cv))            (330 rpm: 0.0096 N m s/rad: weak, high-R motor)
  Between the forward stall torque eta Ko (V / R - I0) (0.11 N m, 4.3 deg) and tau_hold the wheel is held: a
  real geared motor's dead band (forward needs tau_in eta_g >= G, back-driving needs eta_bg G >= tau_in), not an
  artefact. A downhill request is exceeded when gravity beats full braking at that speed (same equation).
  BRAKE (terminals shorted): i = -Ko w / R, J_tot dw/dt = -G_b (Ko^2 / R + Ko cv) w - G_b Ko I0 sgn(w) - tau_L;
  holds while |tau_L| <= G_b Ko I0. DISABLE (open): the same without the Ko^2 / R term (free roll against friction).
  Passive modes are always back-driven, so backdrive_in_passive (default true) puts G_b on all their motor torques
  (before: G_b = 1, "conservative"); flat BRAKE / DISABLE stops change by 1 / G_b (330 rpm: ~9 % longer).
  Implementation: step() runs the old path, then (Motor._rollback) integrates u implicitly from the model state and
  commands -d u while u > 0 (current: the full-duty plugging current at the real wheel speed); no slope load or a load
  the motor holds -> nothing changes (flat DRIVE bit-identical to rollback: false).

Model (per wheel, gearbox-output quantities; N ratio, eta gearbox efficiency, T winding temperature)
  R(T)  = R25 (1 + a_cu (T - 25)) + R_driver         Kt(T) = Kt25 (1 + a_mag (T - 25)),  Ko = Kt N
  steady line:   w_max(tau, V) = (V - (I0 + tau / (Ko eta)) R) / Ko  =  w0(V) (1 - tau / tau_stall(V))
                 tau_stall(V)  = Ko eta (V / R - I0),   w0(V) = (V - I0 R) / Ko
  current:       I = I0 + tau / (Ko eta)  (motoring),   I = I0 + tau eta / Ko  (braking, back-driven gearbox)
  current limit  |I| <= I_lim  caps the available torque
  dynamics:      J_tot dw/dt = tau_avail(w, V) - tau_load,   J_tot = J_vehicle_share + J_wheel + J_rotor N^2
                 -> first-order mechanical lag, tau_mech = J_tot w0 / tau_stall; plus an electrical lag L/R
  load:          tau_load = filtered joint effort - (J_vehicle_share + J_wheel) * (commanded acceleration):
                 the sim's velocity servo already accelerates the vehicle, so its inertial torque is taken out of
                 the measured effort and accounted for in J_tot instead (keeps the loop stable for any delay).
                 load_sharing common (default): the effort used is the mean over the four wheels (request
                 direction); per-wheel effort in this sim is dominated by front/rear fighting of the rigid
                 velocity servos (+-1.35 N m), which cancels in the sum.
  thermal:       C dT/dt = I^2 R(T) - (T - T_amb) / R_th   (derates tau_stall through R(T) and Kt(T))
  output:        request clipped to w_max(tau_load) and approached at the torque-limited rate.
Battery: OCV(SoC) per cell x series, R0 + one RC branch, SoC -= I dt / capacity; total current = 4 wheel
motors (through the driver) + electronics (constant power) + steering servos (from steer effort) + lifts/width.
"""
import copy
import json
import math
import os
import re
import time
from collections import deque

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data

KGCM = 0.0980665          # N m per kg.cm
RPM = 2 * math.pi / 60
DRIVE, BRAKE, DISABLE = 'DRIVE', 'BRAKE', 'DISABLE'     # board output modes (teensy_drive safety_core.h OutMode)


def _interp(x, xs, ys):
    if x <= xs[0]: return ys[0]
    if x >= xs[-1]: return ys[-1]
    for k in range(1, len(xs)):
        if x <= xs[k]:
            f = (x - xs[k - 1]) / (xs[k] - xs[k - 1]); return ys[k - 1] + f * (ys[k] - ys[k - 1])
    return ys[-1]


# ---- contact-plane geometry (gravity load, module doc): 3-vectors / 3x3 matrices as tuples / lists
def _mv(R, v):
    return [R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _rpy(r, p, y):
    """URDF origin rpy -> rotation matrix (Rz(y) Ry(p) Rx(r))"""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _axis_rot(a, q):
    """rotation by q about the unit axis a (Rodrigues)"""
    x, y, z = a; c, s = math.cos(q), math.sin(q); C = 1 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v] if n > 1e-12 else None


class CornerGeometry:
    """Wheel centres and axles in body_link from the URDF kinematic chains (body_link -> ... -> wheel joint) at the
    given joint positions (fixed / prismatic / revolute / continuous joints, <mimic> honoured)."""

    def __init__(self, urdf_xml, wheel_joints, body_link='base_link'):
        import xml.etree.ElementTree as ET
        root = ET.fromstring(urdf_xml)
        J = {}
        for j in root.findall('joint'):                       # top-level joints only (not ros2_control / gazebo)
            p, c = j.find('parent'), j.find('child')
            if p is None or c is None: continue
            o = j.find('origin'); a = j.find('axis'); mi = j.find('mimic')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            ax = _unit([float(v) for v in (a.get('xyz', '1 0 0') if a is not None else '1 0 0').split()]) or [1.0, 0, 0]
            J[j.get('name')] = dict(name=j.get('name'), type=j.get('type'), parent=p.get('link'), child=c.get('link'),
                                    xyz=xyz, R=_rpy(*rpy), axis=ax,
                                    mimic=(mi.get('joint'), float(mi.get('multiplier', 1.0)), float(mi.get('offset', 0.0)))
                                    if mi is not None else None)
        by_child = {d['child']: d for d in J.values()}
        self.chains = []
        for wj in wheel_joints:
            d = J.get(wj)
            if d is None:
                raise ValueError(f'wheel joint {wj} not in the URDF')
            ch, link = [], d['parent']
            while link != body_link:
                if link not in by_child:
                    raise ValueError(f'{wj}: no chain to {body_link}')
                ch.append(by_child[link]); link = by_child[link]['parent']
            self.chains.append((ch[::-1], d))
        self.joints = sorted({e['name'] for ch, _ in self.chains for e in ch})

    @staticmethod
    def _q(e, pos):
        if e['mimic'] is not None:
            m, k, off = e['mimic']; return k * pos(m) + off
        return pos(e['name'])

    def corners(self, pos):
        """pos(name) -> joint position. Returns [(centre, axle)] per wheel joint, in body_link."""
        out = []
        for ch, wd in self.chains:
            R = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]; p = [0.0, 0.0, 0.0]
            for e in ch + [wd]:
                d = _mv(R, e['xyz']); p = [p[i] + d[i] for i in range(3)]; R = _mm(R, e['R'])
                if e is wd: break                                 # the wheel's own spin does not move its centre
                if e['type'] == 'prismatic':
                    s = self._q(e, pos); d = _mv(R, e['axis']); p = [p[i] + s * d[i] for i in range(3)]
                elif e['type'] in ('revolute', 'continuous'):
                    R = _mm(R, _axis_rot(e['axis'], self._q(e, pos)))
            out.append((p, _mv(R, wd['axis'])))
        return out


def plane_normal(pts, max_deg=90.0):
    """least-squares plane z = a + b x + c y through the points (body frame); unit normal, +z side. The tilt from z is
    clamped to max_deg. None if degenerate (< 3 points, collinear)."""
    n = len(pts)
    if n < 3: return None
    mx = sum(p[0] for p in pts) / n; my = sum(p[1] for p in pts) / n; mz = sum(p[2] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts); syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    sxz = sum((p[0] - mx) * (p[2] - mz) for p in pts); syz = sum((p[1] - my) * (p[2] - mz) for p in pts)
    det = sxx * syy - sxy * sxy
    if det < 1e-9: return None
    b = (sxz * syy - syz * sxy) / det; c = (syz * sxx - sxz * sxy) / det
    t = math.hypot(b, c); tmax = math.tan(math.radians(min(max_deg, 89.0)))
    if t > tmax: b, c = b * tmax / t, c * tmax / t
    return _unit([-b, -c, 1.0])


def motor_constants(v):
    """Variant dict -> (N, R25, Kt25 motor side, I0, eta, v_nom). Accepts datasheet form (no_load_rpm,
    stall_torque_kgcm, stall_current_a) or direct form (resistance_ohm, kt_nm_per_a, efficiency) from fit_motor.py."""
    N = float(v['ratio']); vn = float(v.get('v_nom', 12.0)); i0 = float(v.get('no_load_current_a', 0.08))
    if 'resistance_ohm' in v:
        R = float(v['resistance_ohm']); kt = float(v['kt_nm_per_a']); eta = float(v.get('efficiency', 0.6))
    else:
        R = vn / float(v['stall_current_a'])
        w0 = float(v['no_load_rpm']) * RPM
        kt = (vn - i0 * R) / (w0 * N)
        if 'efficiency_override' in v:
            eta = float(v['efficiency_override'])
        else:
            eta = float(v['stall_torque_kgcm']) * KGCM / (kt * N * (float(v['stall_current_a']) - i0))
    return N, R, kt, i0, min(max(eta, 0.05), 1.0), vn


class Motor:
    def __init__(self, var, c, dt):
        self.N, self.R25, self.Kt25, self.I0, self.eta, self.vn = motor_constants(var)
        self.rot_in = float(var.get('rotor_inertia', c.get('rotor_inertia', 1.5e-6)))
        # opt-in variant keys from the sysid bench fit (fit_motor.py --bench); absent = 0 / the global value, so
        # every datasheet variant behaves exactly as before
        self.cv = float(var.get('viscous_current_a_per_rad_s', 0.0))    # no-load current per output rad/s
        self.vb = float(var.get('brush_drop_v', 0.0))                    # brush drop, adds to the driver drop
        r = c.get('wheel_radius', 0.04)
        self.Jw = c.get('wheel_inertia', 1.45e-4)
        self.Jveh = c.get('vehicle_mass_kg', 14.96) * r * r / 4 + self.Jw
        self.Jrot = self.rot_in * self.N ** 2
        self.Jtot = self.Jveh + self.Jrot
        self.c = c
        self.v_pack = None                                    # set by step(): pack voltage for the power bound
        self.Rdrv = c.get('driver_resistance_ohm', 0.0); self.drop = c.get('driver_drop_v', 0.0)
        self.ilim = self.ilim_drv = c.get('current_limit_a', 2.5)
        # 1 Jan 2027 (change 65, MASQ_PHYS_FIX): the firmware's per-motor limit (wheel_ctrl.cpp): burst_a for burst_s,
        # then cont_a; the budget returns at 1/4 rate below 0.8 cont_a. Only for variants that list fw_limit_cont_a.
        fix = os.environ.get('MASQ_PHYS_FIX', '1') in ('1', 'true', 'True')
        self.i_cont = float(var.get('fw_limit_cont_a', 0.0)) if fix else 0.0
        self.i_burst = float(var.get('fw_limit_burst_a', self.i_cont))
        self.t_burst = float(var.get('fw_burst_s', 0.5))
        self.burst_used = 0.0
        self.tf = c.get('effort_filter_s', 0.04)
        self.te = float(var.get('electrical_time_constant_s', c.get('electrical_time_constant_s', 0.002)))
        self.T = c.get('ambient_c', 25.0)
        self.w_c = None; self.w_out = 0.0; self.acc = 0.0
        self.eff_f = 0.0; self.acc_f = 0.0; self.eff_used = 0.0
        self.tfp = float(c.get('passive_effort_filter_s', 0.0))    # BRAKE / DISABLE load path (module doc)
        self.eff_p = 0.0; self.acc_p = 0.0
        self.grav = 0.0        # gravity_feedforward: this wheel's slope torque (N m, + = wheel-forward needed), unfiltered
        # standstill load (self-lock fix, module doc): 'motion' (default) = a held wheel's constraint reaction is not
        # used as load; 'reaction' = the old behaviour (the reaction is filtered like any effort)
        self.sl_on = str(c.get('standstill_load', 'motion')) == 'motion'
        self.hold_eps = float(c.get('hold_speed_eps', 0.05))      # rad/s: |w_meas| and |w_out| below = held
        self.steer_tol = float(c.get('hold_steer_tol', 0.15))     # rad: steer change that makes a motion load stale
        self.g_static = 0.0    # slope torque (node, every step: slope_torques; 0 without an attitude source)
        self.steer = 0.0       # this module's steer angle (node, every step)
        self.mv = None         # (eff_f, acc_f, direction, steer) of the last sample driven by a request
        self.held = False
        self.acc_hist = deque([0.0] * max(int(c.get('effort_delay_steps', 2)), 1), maxlen=max(int(c.get('effort_delay_steps', 2)), 1))
        self.i = 0.0; self.tau_L = 0.0; self.tau_av = 0.0; self.w_line = 0.0; self.p_batt = 0.0; self.p_cu = 0.0
        self.limited = False
        self.init_rollback(c, var)

    def init_rollback(self, c, var=None):
        """roll-back parameters (module doc "Roll-back"): rb_on, back-driven gain gb = k_m / eta_bg, passive gain gbp
        (gb, or exactly 1.0 = the old passive path). Callable again (tests) with another config."""
        var = var or {}
        self.rb_on = bool(c.get('rollback', True))
        eg = float(var.get('gearbox_mesh_efficiency', c.get('gearbox_mesh_efficiency', 0.6)))
        eg = min(1.0, max(eg, self.eta))          # the mesh is never worse than the whole motor
        n = max(1, int(var.get('gearbox_stages', c.get('gearbox_stages', 3))))
        eb = var.get('backdrive_efficiency', c.get('backdrive_efficiency', None))
        if eb is None or str(eb).strip().lower() in ('', 'auto', 'none'):
            es = eg ** (1.0 / n)
            eb = max(0.0, 2.0 - 1.0 / es) ** n    # Coulomb mesh, per stage (module doc); 0 = self-locking
        self.eta_g, self.n_stages, self.eta_bg, self.k_m = eg, n, float(eb), self.eta / eg
        self.gb = self.k_m / max(self.eta_bg, 1e-3)
        self.gbp = self.gb if (self.rb_on and bool(c.get('backdrive_in_passive', True))) else 1.0
        self.rb = False        # roll-back active (last step)
        self.rb_u = 0.0        # roll-back speed of the model state (rad/s, >= 0), diag

    def _rb_net(self, u, G, V, R, Ko):
        """(c0, k): net roll-back torque G - G_b Ko (i(u) + I0 + cv u) = c0 - k u around u, at full duty in the hold
        direction (plugging current i = (V + Ko u) / R, capped at the driver limit)"""
        if (V + Ko * u) / R < self.ilim:
            return G - self.gb * Ko * (V / R + self.I0), self.gb * (Ko * Ko / R + Ko * self.cv)
        return G - self.gb * Ko * (self.ilim + self.I0), self.gb * Ko * self.cv

    def _rollback(self, dt, req, w_prev, V, R, Ko, w_meas):
        """DRIVE roll-back stage (module doc): after the normal path set self.w_c. Returns the hold direction d if the
        roll-back commands this step (the caller then sets the plugging current), else None."""
        G = abs(self.g_static)
        if G == 0.0:
            self.rb = False; self.rb_u = 0.0
            return None
        d = 1.0 if self.g_static > 0 else -1.0
        u0 = max(0.0, -d * w_prev)
        c0, k = self._rb_net(u0, G, V, R, Ko)
        if not (self.rb or (c0 - k * u0 > 0.0 and d * w_prev <= 1e-9)):
            return None
        J = self.Jtot
        u1 = max(0.0, (u0 + dt * c0 / J) / (1.0 + dt * k / J))        # implicit in the linear part
        if (V + Ko * u0) / R < self.ilim <= (V + Ko * u1) / R:        # crossed the current limit: re-step capped
            c0, k = self._rb_net(u1, G, V, R, Ko); u1 = max(0.0, (u0 + dt * c0 / J) / (1.0 + dt * k / J))
        vr = d * req
        if vr < -u1:                         # asked downhill faster than gravity pushes: the normal path
            self.rb = False; self.rb_u = 0.0
            return None
        if u1 <= 0.0:                        # stopped (load now held): standstill, or the normal path if it climbs
            self.w_c = d * max(d * self.w_c, 0.0)
            self.rb = False; self.rb_u = 0.0
            return None
        win = self.c.get('track_window', 3.0)
        self.w_c = max(w_meas - win, min(w_meas + win, -d * u1))
        self.rb = True; self.rb_u = u1
        c0e, ke = self._rb_net(0.0, G, V, R, Ko)
        self.limited = True
        self.w_line = -d * (c0e / ke if ke > 0 else float('inf'))     # diag: equilibrium roll-back speed
        self.tau_av = d * (G - (c0 - k * u1))                         # diag: motor torque resisting the roll-back
        return d

    def set_vehicle_mass(self, m):
        r = self.c.get('wheel_radius', 0.04)
        self.Jveh = m * r * r / 4 + self.Jw; self.Jtot = self.Jveh + self.Jrot

    # ---- temperature-dependent constants
    def consts(self):
        dT = self.T - 25.0
        Rm = self.R25 * (1 + self.c.get('copper_tempco', 0.00393) * dT)
        Ko = self.Kt25 * (1 + self.c.get('magnet_tempco', -0.002) * dT) * self.N
        return Rm, Rm + self.Rdrv, Ko

    def nominal(self):
        Rm, R, Ko = self.consts()
        w0 = (self.vn - self.vb - self.I0 * R) / (Ko + self.cv * R); ts = Ko * self.eta * ((self.vn - self.vb) / R - self.I0)
        return dict(R_ohm=round(R, 3), Kt_motor=round(Ko / self.N, 5), Ko_out=round(Ko, 4), eta=round(self.eta, 3),
                    ratio=self.N, I0=self.I0, w0_nom=round(w0, 3), tau_stall_nom=round(ts, 4),
                    J_tot=round(self.Jtot, 6), J_rotor_out=round(self.Jrot, 6),
                    tau_mech_s=round(self.Jtot * w0 / ts, 3), tau_mech_noload_s=round((self.Jrot + self.Jw) * w0 / ts, 3))

    def filt(self, dt, eff, w_meas=None, req=None):
        """Low-pass the measured joint effort and (equally) the commanded acceleration it contains.
        w_meas / req (the node passes both; None = the old reaction path, e.g. unit tests): the standstill-load rule
        of the module doc for the DRIVE load (eff_f / acc_f). The passive load (eff_p / acc_p) is never changed."""
        cl = self.c.get('effort_clip', 3.0); a = dt / (self.tf + dt)
        e = self.c.get('effort_sign', 1.0) * self.c.get('effort_scale', 1.0) * eff
        # the passive (BRAKE / DISABLE) load path: same input, passive_effort_filter_s (0 = unfiltered); not read by
        # the DRIVE path
        ap = dt / (self.tfp + dt)
        self.eff_p += ap * (max(-cl, min(cl, e)) - self.grav - self.eff_p)
        self.acc_p += ap * (self.acc_hist[0] - self.acc_p)
        if self.sl_on and w_meas is not None and req is not None:
            # held: the rigid sim servo keeps the wheel at the ~0 speed the model commanded, so its effort is a
            # constraint reaction (incl. the preload of four velocity-held wheels on a rigid chassis), not a load
            self.held = abs(w_meas) < self.hold_eps and abs(self.w_out) < self.hold_eps
            if self.held:
                s = self.direction(req); mv = self.mv
                if abs(req) > 1e-6 and mv is not None and mv[2] == s and abs(self.steer - mv[3]) <= self.steer_tol:
                    self.eff_f, self.acc_f = mv[0], mv[1]        # the load last measured driving this way: a real
                    return                                       # stall stays a stall (no creep cycle)
                # zero request, or no fresh motion load: the static load only (slope torque, slope_torques; with
                # gravity_feedforward it is already in grav, so the filtered residual is 0)
                self.eff_f, self.acc_f = (0.0 if self.c.get('gravity_feedforward', False) else self.g_static), 0.0
                return
        self.eff_f += a * (max(-cl, min(cl, e)) - self.grav - self.eff_f)   # grav 0 unless gravity_feedforward
        self.acc_f += a * (self.acc_hist[0] - self.acc_f)
        if self.sl_on and req is not None and abs(req) > 1e-6:
            self.mv = (self.eff_f, self.acc_f, self.direction(req), self.steer)

    def direction(self, req):
        w = self.w_c if self.w_c is not None else 0.0
        return 1.0 if req > 1e-6 else -1.0 if req < -1e-6 else (1.0 if w >= 0 else -1.0)

    def fr(self, w):
        """friction current: Coulomb (I0, direction smooth through zero) + (opt-in) viscous"""
        return self.I0 * math.tanh(w / 0.5) + self.cv * w

    def _load(self, s, eff_dir, passive=False):
        """tau_L (joint frame) from the filtered effort in direction s (eff_dir None = this wheel's own).
        passive: the BRAKE / DISABLE load path (eff_p / acc_p, passive_effort_filter_s) instead of eff_f / acc_f."""
        eff, acc = (self.eff_p, self.acc_p) if passive else (self.eff_f, self.acc_f)
        if eff_dir is None: eff_dir = s * (eff + self.grav)
        self.eff_used = s * eff_dir
        # load = effort minus the vehicle's inertial share of the acceleration the servo just made
        # the sim effort carries only part (inertial_effort_ratio) of the vehicle's inertial torque, but static
        # loads (slope, kerb at rest) in full: remove just the part that is really in the effort
        self.tau_L = s * eff_dir - self.c.get('inertial_effort_ratio', 1.0) * self.Jveh * acc

    def _lag(self, dt):
        """electrical lag of the output, commanded acceleration (for the inertial correction in _load)"""
        prev = self.w_out
        self.w_out += dt / (self.te + dt) * (self.w_c - self.w_out)
        self.acc = (self.w_out - prev) / dt
        self.acc_hist.append(self.acc)

    def _power_heat(self, dt, w_meas, Rm, R, Ko):
        """battery-side power of self.i at the wheel's real speed, winding heating"""
        c = self.c
        # electrical power at the bridge = battery power x eta_d (duty * V * i): the terminal voltage Ko w + i R (R
        # includes the driver resistance) plus the fixed driver / brush drop in the current's direction (11 Dec,
        # bms audit: the drop was left out, i.e. L298N battery draw ~1.9 V x |I| low; 0 for the vnh5019 preset and the
        # datasheet variants, so the default model is unchanged)
        p = (Ko * w_meas + self.i * R) * self.i + (self.drop + self.vb) * abs(self.i)
        # 25 Dec codefix (m2 finding 4): the bridge input power is duty x V_pack x i with |duty| <= 1, so it can never
        # exceed V_pack |i| (|i| <= the current limit). The current clamp in step() already keeps feasible samples
        # inside it (equality at full duty); a state whose terminal voltage would exceed the pack (gz wheel-speed
        # spikes, |Ko w| > V + ilim R) must not draw more. Applied only beyond a 1e-9 margin so full-duty samples
        # keep their exact (rounded) value.
        vp = self.v_pack
        if vp is not None and p > vp * abs(self.i) * (1 + 1e-9) + 1e-12:
            p = vp * abs(self.i)
        eta_d = c.get('driver_efficiency', 0.95)
        self.p_batt = p / eta_d if p > 0 else (p * eta_d if c.get('regen', False) else 0.0)
        self.p_cu = self.i ** 2 * Rm
        Ta = c.get('ambient_c', 25.0)
        self.T += dt * (self.p_cu - (self.T - Ta) / c.get('thermal_resistance_k_per_w', 15.0)) \
            / c.get('thermal_capacitance_j_per_k', 15.0)

    def step(self, dt, req, w_meas, V, eff_dir=None, cap=None):
        """eff_dir: filtered effort in the request direction (+ = opposing the request) to use as this wheel's
        load; None = this wheel's own filtered effort (load_sharing: wheel)."""
        c = self.c
        if self.i_cont > 0.0:                  # firmware current limit: uses the current of the previous step
            if abs(self.i) > 1.05 * self.i_cont:
                self.burst_used += dt
            elif abs(self.i) < 0.8 * self.i_cont:
                self.burst_used = max(self.burst_used - 0.25 * dt, 0.0)
            self.ilim = min(self.ilim_drv, self.i_burst if self.burst_used < self.t_burst else self.i_cont)
        Rm, R, Ko = self.consts()
        self.v_pack = V                                       # pack voltage at the bridge (power bound, _power_heat)
        V = max(V - self.drop - self.vb, 0.0)
        if self.w_c is None: self.w_c = self.w_out = w_meas
        w_prev = self.w_c
        # ---- direction frame: + = direction of the request
        s = self.direction(req)
        self._load(s, eff_dir)
        wc, tl, rq = s * self.w_c, s * self.tau_L, abs(req)
        fr = self.fr
        i_f = max(-self.ilim, min(self.ilim, (V - Ko * wc) / R))
        tau_av = Ko * self.eta * (i_f - fr(wc))              # full forward drive at speed wc
        i_r = max(-self.ilim, min(self.ilim, (-V - Ko * wc) / R))
        tau_brk = Ko * (-i_r + fr(wc))                       # full reverse drive (braking) at speed wc
        # steady max speed under load tl (motoring line, or above w0 when the load pushes)
        i_need = self.I0 + (tl / (Ko * self.eta) if tl >= 0 else tl * self.eta / Ko)
        if i_need > self.ilim:
            w_line = -abs(V / Ko)                            # current limit below the load: cannot hold speed
        else:
            w_line = (V - i_need * R) / (Ko + self.cv * R)
        if not c.get('allow_backdrive', False): w_line = max(w_line, 0.0)
        wm = s * w_meas
        if rq >= wc:
            # speed loop asks for more than the motor turns: full forward drive, the speed follows the torque
            # balance (the steady line w_line is where this settles; it is never jumped to)
            wc0 = wc; wc = min(rq, wc + (tau_av - tl) / self.Jtot * dt); acc_dyn = (wc - wc0) / dt
            # a motor at full forward drive never brakes: do not command (much) below the wheel's real speed, or
            # the rigid sim servo would brake / reverse the wheel at its full 1.5 N m (seen at the kerb)
            floor = wm - c.get('drive_floor_margin', 0.3)
            if not c.get('allow_backdrive', False): floor = max(floor, min(rq, 0.0))
            wc = min(rq, max(wc, floor)) if rq >= floor else wc
        else:
            # request below the speed: the driver brakes (reverse drive) as hard as the motor allows
            dec = max((tau_brk + tl) / self.Jtot, 0.0); wc0 = wc; wc = max(rq, wc - dec * dt); acc_dyn = (wc - wc0) / dt
        # ratio-preserving limit (common load sharing, unequal requests): no wheel is let run ahead of the most
        # limited wheel's fraction of its request, so the swerve speed ratios of an arc / spin survive the limit
        if cap is not None and rq > 0 and wc <= rq: wc = min(wc, rq * cap)
        # the internal state never runs away from the wheel's real speed
        win = c.get('track_window', 3.0)
        wc = max(wm - win, min(wm + win, wc))
        self.w_c = s * wc
        self.limited = rq > 0 and wc < rq - 0.05
        self.tau_av = s * tau_av; self.w_line = s * w_line
        # ---- roll-back (module doc): gravity beyond what the motor holds at full duty pushes the wheel back
        d_rb = self._rollback(dt, req, w_prev, V, R, Ko, w_meas) if self.rb_on else None
        # ---- electrical lag, commanded acceleration (for the inertial correction above)
        self._lag(dt)
        # ---- current, electrical power, heating (joint frame, actual wheel speed)
        # torque the motor makes in this model: external load + everything it accelerates (vehicle share from the
        # URDF mass, wheel, rotor). Taken from the model rather than the raw effort, which in this sim is ~0.4-0.5x
        # the physical value and noisy (wheel fight), so currents stay consistent with the speed the model allows.
        # (acceleration of the model's own torque balance only: a jump of the state to the wheel's real speed, e.g. a
        # wheel stopped dead by the kerb, is the obstacle's doing, not motor torque)
        tau_m = self.tau_L + self.Jtot * s * acc_dyn
        # bounded by what the bridge can drive at the wheel's real speed (full forward / full reverse drive): the
        # current clamp below. (11 Dec, bms audit: the former torque clip here, tau in [Ko (i_rm - fr), Ko eta (i_fm -
        # fr)], used the forward-motoring conversion in every quadrant: back-driven (plugging, wheel turning against
        # the request) it capped the current at ~eta^2 i_fm = 0.09 x the real (V + Ko|w|) / R, in regenerative braking
        # at ~eta i_rm, and in reverse motoring it allowed 1/eta x too much (the mix2 phantom). Where it was right
        # (forward motoring) it equals the current clamp exactly. Wheel dynamics do not use tau_m: currents only.)
        i_fm = max(-self.ilim, min(self.ilim, (V - Ko * wm) / R)); i_rm = max(-self.ilim, min(self.ilim, (-V - Ko * wm) / R))
        drive = tau_m * w_meas >= 0 or abs(w_meas) < 0.3    # stalled / creeping: motoring (stall current)
        i = fr(w_meas) + (tau_m / (Ko * self.eta) if drive else tau_m * self.eta / Ko)
        # 11 Dec (mix2 dead drive): the current must be one the bridge can drive at the wheel's real speed, i.e. the
        # terminal voltage Ko w + i R stays within +-V: i in [i_rm, i_fm] (direction frame). Back-driven (plugging)
        # that allows up to (V + Ko|w|) / R > V / R (capped at the driver limit), as a real bridge does. The old t_lo
        # bound was the no-gearbox-loss braking bound; when the wheel turns against the request it is reverse MOTORING, and
        # tau / (Ko eta) then asked up to the driver's current limit at a terminal voltage far above the pack (offline
        # sweep, vnh5019 preset: up to ~190 W battery power per wheel and +78 V terminal excess at wheel-speed spikes,
        # vs <= 16 W feasible). That phantom load (~400 W for 1 s is enough) pulled the battery model under its
        # 3.3 V/cell cut-off and the BMS latch then cut every motor for the rest of the sim (probe3 m330 rows, mix2).
        # Wheel dynamics (w_c / w_out) are not touched: only the current (heating, battery draw).
        self.i = s * max(i_rm, min(i_fm, s * max(-self.ilim, min(self.ilim, i))))
        if d_rb is not None:
            # rolling back: the PI is saturated at full duty in the hold direction d -> the plugging current at the
            # wheel's real speed (terminal voltage exactly d V: feasible, the bound of the clamp above)
            self.i = d_rb * max(-self.ilim, min(self.ilim, (V - Ko * d_rb * w_meas) / R))
        self._power_heat(dt, w_meas, Rm, R, Ko)
        return self.w_out

    def passive(self, dt, mode, w_meas, eff_dir=None):
        """Board output not driving (see the module doc): mode BRAKE = terminals shorted, DISABLE = open (coast).
        Integrates the model's wheel-speed state w_c (joint frame) with
            J_tot dw/dt = -kb w - Ko cv w - tau_L - Ko I0 sgn(w)   (stiction: |.| <= Ko I0 holds w = 0)
            kb = Ko^2 / R in BRAKE (back-EMF current through the short), 0 in DISABLE
        (linear part implicit: stable for any dt), keeps it in the track window of the real wheel speed and returns
        the electrically lagged speed for the velocity servo, as step() does. eff_dir: the load as in step(), taken in
        the direction of the wheel's own motion, from the passive load path (eff_p: module doc)."""
        Rm, R, Ko = self.consts()
        if self.w_c is None: self.w_c = self.w_out = w_meas
        self.rb = False; self.rb_u = 0.0
        self._load(self.direction(0.0), eff_dir, passive=True)   # direction(0): the sign of the wheel's own motion
        # always back-driven here: the motor torques reach the wheel through eta_bg (gain gbp = G_b with roll-back,
        # exactly 1.0 = the old path without; module doc "Roll-back")
        Kb = Ko * self.gbp
        kb = Kb * Ko / R if mode == BRAKE else 0.0
        J = self.Jtot
        f = dt * Kb * self.I0 / J                             # Coulomb friction impulse of this step
        d = 1.0 + dt * (kb + Kb * self.cv) / J                # implicit factor of the linear (back-EMF, viscous) part
        if self.rb_on:
            # 25 Dec codefix (555 board-mode m2): the friction impulse belongs INSIDE the implicit step,
            #   J (w' - w) / dt = -tau_L - (kb + Kb cv) w' - Kb I0 sgn  ->  w' = (w - dt tau_L / J -+ f) / d,
            # with stiction when the friction can cancel the free update (|w - dt tau_L / J| <= f: exactly
            # |tau_L| <= Kb I0 from rest). The old form subtracted f AFTER the division, i.e. friction x d: with the
            # 555's d = 1.29 (520: ~1.02) the BRAKE creep speed above the friction was 0.18 instead of 0.41 rad/s
            # (roll-away under-predicted) and loads up to d x the friction were held. Steady state now = the
            # continuous hand calc (tau_L - Kb I0) / (kb + Kb cv). rollback: false keeps the pre-rollback passive
            # path below bit-identical (its regression contract, test_board_mode K).
            u = self.w_c - dt * self.tau_L / J
            w = 0.0 if abs(u) <= f else (u - math.copysign(f, u)) / d
        else:
            w = (self.w_c - dt * self.tau_L / J) / d
            w = 0.0 if abs(w) <= f else w - math.copysign(f, w)
        win = self.c.get('track_window', 3.0)
        self.w_c = max(w_meas - win, min(w_meas + win, w))
        self.limited = False
        self.tau_av = -kb * self.w_c; self.w_line = 0.0      # diag: motor torque now (brake), no driven line
        self._lag(dt)
        # back-EMF current through the shorted bridge (0 when open): it heats the winding, but the terminal voltage
        # Ko w + I R is 0, so nothing flows to or from the battery (regen or not; set exactly, not via rounding)
        self.i = max(-self.ilim_drv, min(self.ilim_drv, -Ko * w_meas / R)) if mode == BRAKE else 0.0
        self._power_heat(dt, w_meas, Rm, R, Ko)
        self.p_batt = 0.0
        return self.w_out


class Battery:
    def __init__(self, b):
        self.b = b; self.ns = int(b.get('cells_series', 3)); self.cap = float(b.get('capacity_ah', 3.0))
        self.soc = float(b.get('initial_soc', 0.9)); self.v1 = 0.0; self.i = 0.0
        self.v = self.ocv(); self.cut = False; self.ah_used = 0.0; self.t_low = 0.0

    def ocv(self):
        return self.ns * _interp(self.soc, self.b['ocv_soc'], self.b['ocv_v_cell'])

    def step(self, dt, i):
        b = self.b; self.i = i
        r1, t1 = b.get('r1_ohm', 0.0), b.get('tau1_s', 20.0)
        self.v1 += dt / (t1 + dt) * (i * r1 - self.v1)
        self.soc = max(0.0, self.soc - i * dt / (3600 * self.cap)); self.ah_used += i * dt / 3600
        self.v = max(self.ocv() - i * b.get('r0_ohm', 0.15) - self.v1, 0.0)
        low = self.v < self.ns * b.get('cutoff_v_per_cell', 2.8) or self.soc <= 0
        self.t_low = self.t_low + dt if low else 0.0
        if self.t_low > b.get('cutoff_delay_s', 1.0): self.cut = True          # BMS latches off
        return self.v


class MotorModel(Node):
    def __init__(self):
        super().__init__('motor_model')
        path = self.declare_parameter('config', '').value
        var_over = self.declare_parameter('variant', '').value
        fault_topic = self.declare_parameter('fault_topic', '').value
        self.faults = {}; self.free_speed = {}
        if not path or not os.path.exists(path):
            path = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'config', 'masqiller_models',
                                'motor_model.yaml')
        cfg = yaml.safe_load(open(path))
        self.c = c = cfg['motor_model']; self.var = var_over or c['variant']
        # driver preset (drivers: in the yaml) overrides driver_drop_v / driver_resistance_ohm / current_limit_a
        self.driver = c.get('driver', '')
        if self.driver:
            c.update(cfg.get('drivers', {})[self.driver])
        variant = cfg['variants'][self.var]
        self.enabled = bool(c.get('enabled', True)); self.share = c.get('load_sharing', 'common')
        self.dt_nom = 1.0 / float(c.get('rate_hz', 100.0))
        self.m = [Motor(variant, c, self.dt_nom) for _ in range(4)]
        self.bat = Battery(cfg['battery']); self.chem = cfg['battery'].get('chemistry', 'li-ion')
        self.W = c['wheel_joints']; self.ST = c['steer_joints']; self.LI = c['lift_joints']; self.WI = c['width_joints']
        self.req = None; self.js = {}; self.t_prev = None; self.k = 0
        self.warned_low = self.warned_cut = False     # one-time battery warnings (warn_battery)
        self.loads = dict(wheels=0.0, servos=0.0, lifts=0.0, electronics=0.0)
        self.pub = self.create_publisher(Float64MultiArray, '/wheel_controller/motor', 10)
        self.pub_b = self.create_publisher(BatteryState, '/battery_state', 10)
        self.pub_s = self.create_publisher(String, '/motor_model/state', 10)
        self.create_subscription(Float64MultiArray, '/wheel_controller/commands', self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        # board output stage (DRIVE / BRAKE / DISABLE) from teensy_sim.py; absent without the safety stack -> DRIVE
        bm_topic = self.declare_parameter('board_mode_topic', '/board/output_mode').value
        self.bm_timeout = float(self.declare_parameter('board_mode_timeout', 0.25).value)
        self.bm, self.bm_t, self.bm_log, self.bm_now = None, None, None, None
        self.bm_cap = self.bm_slew = self.bref = None
        if bm_topic:
            self.create_subscription(String, bm_topic, self.on_board_mode, 10)
        if fault_topic:      # opt-in fault injection (off by default: nothing below runs without it)
            self.create_subscription(String, fault_topic, self.on_fault, 10)
            self.get_logger().info(f'fault injection input on {fault_topic}')
        self.mass = c.get('vehicle_mass_kg', 14.96)
        # gravity_feedforward (opt-in, 11 Dec): the 0.3 s effort filter delayed slope loads 0.3-0.5 s (fastsim:
        # 0.011/0.051/0.093 sensed vs 0.051/0.117/0.128 N m true at 5 deg -> 9-15 cm of free climb). The slope part
        # (m/4) g r (slope along each wheel's rolling direction, from the /imu/data attitude) is added unfiltered;
        # only the residual (rolling resistance + servo fight) goes through the filter. No IMU for 0.5 s -> 0.
        self.gff = bool(c.get('gravity_feedforward', False)); self.q = None; self.q_t = None
        # standstill_load motion (module doc) also needs the slope torque (the static load of a held wheel)
        self.sl_on = str(c.get('standstill_load', 'motion')) == 'motion'
        # roll-back (module doc) needs the slope torque too
        self.rb_on = bool(c.get('rollback', True))
        if self.rb_on:
            m0 = self.m[0]
            self.get_logger().info(f'roll-back on: back-driven gain G_b {m0.gb:.3f} (k_m {m0.k_m:.3f}, mesh eta_g '
                                   f'{m0.eta_g:.2f}, eta_bg {m0.eta_bg:.3f}, {m0.n_stages} stages), passive gain '
                                   f'{m0.gbp:.3f}')
        # gravity load source + contact-plane correction (module doc "Gravity load", terrain-load fix 11 Dec)
        self.att_src = str(c.get('gravity_attitude_source', 'auto')).strip().lower()
        if self.att_src not in ('imu', 'gt', 'auto'):
            self.get_logger().warning(f'gravity_attitude_source {self.att_src!r} unknown: auto'); self.att_src = 'auto'
        self.gt_world = self.declare_parameter('gt_world', '').value or str(c.get('gt_world', '') or '')
        self.gt_model = self.declare_parameter('gt_model', '').value or str(c.get('gt_model', 'masqiller'))
        self.gt = None; self.gt_n = 0; self.gzn = None; self.gt_topics = []; self.gt_failed = False
        self.gt_thread = None; self.gt_stop_flag = False
        # pose/info may be throttled in wall time (60 Hz): at a high RTF its sim-time spacing grows, hence 2 s
        self.gt_timeout = float(c.get('gt_timeout_s', 2.0))
        self.att_used = None; self.att_need_t = None; self.att_warned = False
        self.plane_on = bool(c.get('gravity_terrain_plane', True))
        self.plane_max = float(c.get('terrain_plane_max_deg', 30.0))
        self.geom = None; self.plane_corr_deg = None; self.mass_from_urdf = bool(c.get('vehicle_mass_from_urdf', True))
        if self.gff or self.sl_on or self.rb_on:
            if self.att_src in ('imu', 'auto'):
                # sensor-data QoS (BEST_EFFORT) matches the bridge (RELIABLE) and imu_cov_fill.py alike
                self.create_subscription(Imu, c.get('gravity_imu_topic', '/imu/data'), self.on_imu,
                                         qos_profile_sensor_data)
            self.get_logger().info(f'gravity load: attitude {self.att_src}, contact plane '
                                   f'{"on" if self.plane_on else "off (body attitude)"}')
        if self.gff:
            self.get_logger().info('gravity feedforward on (slope load unfiltered)')
        if self.mass_from_urdf or (self.plane_on and (self.gff or self.sl_on or self.rb_on)):
            # mass (includes the payload_kg box the spawn launch adds) and / or the wheel-corner geometry
            self.create_subscription(String, '/robot_description', self.on_urdf,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(self.dt_nom, self.step)
        self.diag_every = max(1, int(round(float(c.get('rate_hz', 100.0)) / float(c.get('diag_rate_hz', 10.0)))))
        self.get_logger().info(f'motor model variant {self.var} enabled={self.enabled}: {json.dumps(self.m[0].nominal())}')

    def on_urdf(self, m):
        if self.plane_on and (self.gff or self.sl_on or self.rb_on):
            try:
                self.geom = CornerGeometry(m.data, self.W, self.c.get('gravity_body_link', 'base_link'))
                self.get_logger().info(f'contact plane: wheel corners from robot_description ({len(self.geom.joints)} '
                                       f'chain joints)')
            except Exception as e:
                self.geom = None
                self.get_logger().warning(f'contact plane off (body attitude used): no wheel chains in '
                                          f'robot_description: {e}')
        if not self.mass_from_urdf:
            return
        try:
            import xml.etree.ElementTree as ET
            tot = sum(float(i.find('mass').get('value')) for i in ET.fromstring(m.data).iter('inertial')
                      if i.find('mass') is not None)
        except Exception as e:
            self.get_logger().warning(f'robot_description mass not read: {e}'); return
        if tot > 1.0 and abs(tot - self.mass) > 1e-3:
            self.mass = tot
            for mo in self.m: mo.set_vehicle_mass(tot)
            self.get_logger().info(f'vehicle mass from robot_description: {tot:.2f} kg -> J_tot {self.m[0].Jtot:.5f}')

    def on_board_mode(self, m):
        parts = m.data.split(';')
        tok = [t.strip().upper() for t in parts[0].split(',')]
        if len(tok) == 1: tok = tok * 4
        try:
            kv = {k.strip(): float(v) for k, v in (p.split('=', 1) for p in parts[1:] if p.strip())}
        except ValueError:
            kv = None
        if kv is None or len(tok) != 4 or any(t not in (DRIVE, BRAKE, DISABLE) for t in tok):
            self.get_logger().warning(f'board output mode not understood: {m.data!r}', throttle_duration_sec=5.0)
            return
        self.bm, self.bm_t = tok, self.get_clock().now().nanoseconds * 1e-9
        self.bm_cap, self.bm_slew = kv.get('cap'), kv.get('slew')

    def board_req(self, dt, bm):
        """the wheel PI's reference on the board: |target| capped at cap (CONFIG max_vel x the board's speed_scale),
        ramped at slew (CONFIG max_acc); reset to 0 while the wheel is not driven (teensy_drive main.cpp l. 256-262,
        Stage F wheel_ctrl.cpp ref_s_). Either key absent in the message = that stage off."""
        if self.bref is None: self.bref = list(self.req)           # board model appeared: start where the host is
        cap, sl = self.bm_cap, self.bm_slew
        for k, (r, md) in enumerate(zip(self.req, bm)):
            if md != DRIVE:
                self.bref[k] = 0.0; continue
            tgt = max(-cap, min(cap, r)) if cap is not None else r
            d = tgt - self.bref[k]
            self.bref[k] = tgt if sl is None or abs(d) <= sl * dt else self.bref[k] + math.copysign(sl * dt, d)
        return list(self.bref)

    def board_modes(self, now):
        """per-wheel board output mode; None (= DRIVE everywhere, the unchanged path) without a fresh message"""
        bm = self.bm if self.bm is not None and now - self.bm_t <= self.bm_timeout else None
        key = ','.join(bm) if bm is not None else ('stale' if self.bm is not None else None)
        if key != self.bm_log:
            if key == 'stale':
                self.get_logger().warning(f'board output mode older than {self.bm_timeout} s: DRIVE assumed')
            elif key is not None:
                self.get_logger().info(f'board output mode: {key}')
            self.bm_log = key
        return bm

    def on_cmd(self, m):
        if len(m.data) == 4: self.req = list(m.data)

    def on_fault(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        names = [w.replace('_wheel_joint', '') for w in self.W]
        f = {names.index(k): v.get('mode') for k, v in d.get('faults', {}).items()
             if k in names and v.get('mode') in ('free', 'locked')}
        if f != self.faults:
            self.get_logger().warning(f'drive faults now: {({names[k]: v for k, v in f.items()}) or "none"}')
        self.faults = f
        self.free_speed = {names.index(k): float(v) for k, v in d.get('free_speed', {}).items() if k in names}

    def apply_faults(self, out, V):
        """Override the faulted wheels' output speed and current (called only when self.faults is non-empty)."""
        for k, mode in self.faults.items():
            m, w_meas = self.m[k], self.g(self.W[k])[0]
            m.w_c = m.w_out = w_meas; m.limited = False; m.p_cu = 0.0
            if mode == 'free':
                out[k] = self.free_speed.get(k, w_meas)
                m.i = 0.0; m.p_batt = 0.0
            else:          # locked: stalled motor; the wheel-speed PI saturates, so the driver applies full voltage
                out[k] = 0.0
                Rm, R, Ko = m.consts()
                i_st = min(max(V - m.drop, 0.0) / R, m.ilim)
                m.i = math.copysign(i_st, self.req[k]) if abs(self.req[k]) > 0.1 else 0.0
                m.p_batt = m.i * m.i * R / self.c.get('driver_efficiency', 0.95)
        return out

    def on_imu(self, m):
        o = m.orientation
        if abs(o.x) + abs(o.y) + abs(o.z) + abs(o.w) > 0.5:
            self.q = (o.x, o.y, o.z, o.w); self.q_t = self.get_clock().now().nanoseconds * 1e-9

    def gravity_torques(self, now):
        """gravity_feedforward: slope_torques, else 0"""
        return self.slope_torques(now) if self.gff else [0.0] * 4

    def on_gt_pose(self, msg):
        """gz-transport thread: the model's world orientation from /world/<w>/pose/info (Pose_V)"""
        for p in msg.pose:
            if p.name == self.gt_model:
                o = p.orientation
                if abs(o.x) + abs(o.y) + abs(o.z) + abs(o.w) > 0.5:
                    self.gt = ((o.x, o.y, o.z, o.w), self.get_clock().now().nanoseconds * 1e-9); self.gt_n += 1
                return

    def _gt_start(self):
        """start (once) the background thread that subscribes to the gz ground-truth pose: gt_world, or every
        /world/*/pose/info that gz topic_list shows (topic_list blocks ~2 s for discovery: never in the timer
        callback; retried every 1 s until found). Returns True once subscribed."""
        if self.gt_topics: return True
        if self.gt_thread is None and not self.gt_failed:
            import threading
            self.gt_stop_flag = False
            self.gt_thread = threading.Thread(target=self._gt_discover, daemon=True, name='motor_model_gt')
            self.gt_thread.start()
        return False

    def _gt_discover(self):
        try:
            from gz.transport import Node as GzNode
            from gz.msgs.pose_v_pb2 import Pose_V
            gzn = GzNode()
        except Exception as e:                   # no gz-transport python (real robot): IMU only
            self.gt_failed = True; self.gt_thread = None
            self.get_logger().warning(f'gz ground-truth attitude unavailable ({e!r}): slope load needs /imu/data')
            return
        while not self.gt_stop_flag:
            try:
                tops = ([f'/world/{self.gt_world}/pose/info'] if self.gt_world else
                        sorted(t for t in gzn.topic_list() if re.fullmatch(r'/world/[^/]+/pose/info', t)))
                subs = [t for t in tops if gzn.subscribe(Pose_V, t, self.on_gt_pose)]
            except Exception as e:
                self.gt_failed = True; self.gt_thread = None
                self.get_logger().warning(f'gz ground-truth attitude: subscribe failed ({e!r})')
                return
            if subs:
                self.gzn = gzn; self.gt_topics = subs; self.gt_thread = None
                self.get_logger().info(f'gravity attitude: gz ground truth of model {self.gt_model} on {subs} '
                                       f'({"used while /imu/data is silent" if self.att_src == "auto" else "always"})')
                return
            time.sleep(1.0)
        self.gt_thread = None

    def _gt_stop(self):
        self.gt_stop_flag = True                 # a discovery thread still looking ends
        for t in self.gt_topics:
            try: self.gzn.unsubscribe(t)
            except Exception: pass
        self.gt_topics = []; self.gt = None

    def attitude(self, now):
        """(quaternion x, y, z, w of base_link in the world, source) from gravity_attitude_source; (None, None) if no
        source is fresh (IMU <= 0.5 s, ground truth <= gt_timeout_s): then one warning 5 s (sim) after the first need."""
        if self.att_need_t is None: self.att_need_t = now
        imu_ok = self.att_src != 'gt' and self.q is not None and now - self.q_t <= 0.5
        if imu_ok:
            if self.gt_topics and self.att_src == 'auto' and now - self.q_t <= 0.1 and self.att_used == 'imu':
                self._gt_stop()                  # the IMU is back for good: no ground-truth parsing
            self.att_used = 'imu'; return self.q, 'imu'
        if self.att_src == 'gt' or (self.att_src == 'auto' and now - self.att_need_t > 0.5):
            self._gt_start()                     # auto: only after 0.5 s without the IMU (sensors:=true never starts it)
            g = self.gt
            if g is not None and now - g[1] <= self.gt_timeout:
                self.att_used = 'gt'; return g[0], 'gt'
        self.att_used = None
        if not self.att_warned and now - self.att_need_t > 5.0:
            self.att_warned = True
            self.get_logger().warning(
                f'no gravity attitude (source {self.att_src}: /imu/data '
                f'{"never received" if self.q is None else "stale"}, gz ground truth '
                f'{"topics " + str(self.gt_topics) + " silent for model " + self.gt_model if self.gt_topics else "not found"}'
                f'): slope load 0, a held wheel on a slope draws ~0 A')
        return None, None

    def slope_torques(self, now):
        """per wheel: torque the wheel must give (wheel-forward +) to hold the chassis against gravity along its
        rolling direction in the CONTACT plane (module doc "Gravity load"). Attitude: attitude(); contact plane: the
        least-squares plane through the 4 wheel centres (CornerGeometry at the /joint_states positions), else the
        body plane, u = (cos d, sin d, 0), d = steer joint angle. Mass: the URDF total (vehicle_mass_from_urdf:
        battery, electronics and payload included), else vehicle_mass_kg. No attitude source -> 0."""
        q, src = self.attitude(now)
        if q is None:
            self.plane_corr_deg = None
            return [0.0] * 4
        x, y, z, w = q
        # world -z (gravity) expressed in base_link = third row of R^T scaled: R^T [0,0,-g]
        gx = -9.81 * 2.0 * (x * z - w * y)
        gy = -9.81 * 2.0 * (y * z + w * x)
        gz = -9.81 * (1.0 - 2.0 * (x * x + y * y))
        r = self.m[0].c.get('wheel_radius', 0.04); mk = self.mass / 4.0
        if self.geom is not None:
            cs = self.geom.corners(lambda j: (lambda v: 0.0 if math.isnan(v) else v)(self.js.get(j + '__pos', 0.0)))
            n = plane_normal([p for p, _ in cs], self.plane_max)
            if n is not None:
                self.plane_corr_deg = math.degrees(math.acos(max(-1.0, min(1.0, n[2]))))
                out = []
                for _, ax in cs:
                    u = _unit(_cross(ax, n))
                    out.append(0.0 if u is None else -mk * r * (gx * u[0] + gy * u[1] + gz * u[2]))
                return out
        self.plane_corr_deg = None
        out = []
        for j in self.ST:
            d = self.js.get(j + "__pos", 0.0)
            out.append(-mk * r * (gx * math.cos(d) + gy * math.sin(d)))
        return out

    def on_js(self, m):
        n = len(m.name)
        vel = m.velocity if len(m.velocity) == n else [0.0] * n
        eff = m.effort if len(m.effort) == n else [0.0] * n
        pos = m.position if len(m.position) == n else [0.0] * n
        for k, name in enumerate(m.name):
            self.js[name] = (vel[k], eff[k])
            self.js[name + '__pos'] = pos[k]

    def g(self, name):
        v = self.js.get(name, (0.0, 0.0))
        return (0.0 if math.isnan(v[0]) else v[0]), (0.0 if math.isnan(v[1]) else v[1])

    def ratio_caps(self, dt, V, cm, req=None):
        """Ratio-preserving limit (fix, 11 Dec 2026). With load_sharing common, every wheel gets the same load but
        in an arc / spin the requests differ (outer wheels faster). Limiting each wheel separately then limits the
        fast wheels more, breaks the swerve speed ratios, and the rigid sim velocity servos fight harder, which
        raises the common load further: positive feedback that stalled a 0.2 m/s + 0.3 rad/s arc on flat ground
        (slip agent, v330 GT: steering exact, lateral slip <= 0.012 m/s, yet all four limited). Real motors limit
        independently but compliant tyres absorb the small ratio error; keeping the ratios is the closer model.
        A trial step on copies gives each moving wheel's reachable fraction of its request; all wheels are then
        capped at the smallest fraction. Equal requests (straight driving) return no caps: bit-identical to before."""
        req = self.req if req is None else req
        mv = [(k, abs(r)) for k, r in enumerate(req) if abs(r) > 0.05]
        if len(mv) < 2 or max(a for _, a in mv) - min(a for _, a in mv) < 1e-6:
            return [None] * 4
        fr = []
        for k, a in mv:
            m = self.m[k]; t = copy.copy(m); t.acc_hist = deque(m.acc_hist, maxlen=m.acc_hist.maxlen)
            t.step(dt, req[k], self.g(self.W[k])[0], V, cm)
            fr.append(max(0.0, min(1.0, t.direction(req[k]) * t.w_c / a)))
        f = min(fr)
        return [f if k in dict(mv) else None for k in range(4)] if f < 1.0 - 1e-9 else [None] * 4

    def step_board(self, dt, V, sg, bm, req):
        """Some wheel's board output is not DRIVE: those wheels run Motor.passive, the others Motor.step (no ratio
        caps: the speed ratios of a partly braked chassis mean nothing). The load is formed as in the DRIVE path, each
        passive wheel's in the direction of its own motion and from the passive load path (eff_p, not the 0.3 s eff_f:
        module doc)."""
        sp = [m.direction(0.0) if md != DRIVE else s for m, s, md in zip(self.m, sg, bm)]
        cm = cp = None
        if self.share == 'common':
            ok = [k for k in range(4) if k not in self.faults] or [0]
            cm = sum(sp[k] * (self.m[k].eff_f + self.m[k].grav) for k in ok) / len(ok)
            cp = sum(sp[k] * (self.m[k].eff_p + self.m[k].grav) for k in ok) / len(ok)
        out = []
        for m, r, w, md in zip(self.m, req, self.W, bm):
            wm = self.g(w)[0]
            out.append(m.step(dt, r, wm, V, cm) if md == DRIVE else m.passive(dt, md, wm, cp))
        return out

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_prev is None: self.t_prev = now; return
        dt = now - self.t_prev
        if dt <= 0: return                                   # sim paused
        dt = min(dt, 0.05); self.t_prev = now
        c = self.c; V = 0.0 if self.bat.cut else self.bat.v
        out = None
        if self.req is not None and all(w in self.js for w in self.W):
            if self.enabled:
                if self.gff:
                    for m, gt in zip(self.m, self.gravity_torques(now)): m.grav = gt
                bm = self.bm_now = self.board_modes(now)
                if bm is None: self.bref = None
                # board model live: its speed cap + reference ramp shape the request (absent: the host's request)
                req = self.req if bm is None else self.board_req(dt, bm)
                if self.sl_on or self.rb_on:     # standstill load / roll-back (module doc): slope torque, steer
                    for m, gs, st in zip(self.m, self.slope_torques(now), self.ST):
                        m.g_static = gs; m.steer = self.js.get(st + '__pos', 0.0)
                if self.sl_on:      # standstill load (module doc): needs the wheel speed, request, steer and slope
                    for m, w, r in zip(self.m, self.W, req):
                        v, e = self.g(w); m.filt(dt, e, v, r)
                else:
                    for m, w in zip(self.m, self.W): m.filt(dt, self.g(w)[1])
                sg = [m.direction(r) for m, r in zip(self.m, req)]
                if bm is not None and any(md != DRIVE for md in bm):
                    out = self.step_board(dt, V, sg, bm, req)  # board BRAKE / DISABLE (teensy_sim)
                elif self.share == 'common':
                    # rigid velocity servos make the wheels of one rigid chassis fight (front +1.4 / rear -1.4 N m
                    # seen in sim); the fight cancels in the sum, which is the real traction load
                    if self.faults:      # injected drive fault: the healthy motors share the load
                        ok = [k for k in range(4) if k not in self.faults] or [0]
                        cm = sum(sg[k] * (self.m[k].eff_f + self.m[k].grav) for k in ok) / len(ok)
                    else:
                        cm = sum(s * (m.eff_f + m.grav) for s, m in zip(sg, self.m)) / 4.0
                    caps = [None] * 4
                    if c.get('ratio_preserving_limit', True) and not self.faults:
                        caps = self.ratio_caps(dt, V, cm, req)
                    out = [m.step(dt, r, self.g(w)[0], V, cm, cap) for m, r, w, cap in zip(self.m, req, self.W, caps)]
                else:
                    out = [m.step(dt, r, self.g(w)[0], V) for m, r, w in zip(self.m, req, self.W)]
                if self.faults:
                    out = self.apply_faults(out, V)
                    for k in self.faults:                      # a faulted wheel on a non-driving board: no current
                        if bm is not None and bm[k] != DRIVE: self.m[k].i = 0.0; self.m[k].p_batt = 0.0
            else:
                out = list(self.req)
                for m, w in zip(self.m, self.W): m.i = 0.0; m.p_batt = 0.0
            self.pub.publish(Float64MultiArray(data=out))
        # ---- battery
        vb = max(self.bat.v, 1.0)
        p_w = sum(m.p_batt for m in self.m)
        i_servo = sum(c.get('servo_idle_a', 0.01) + c.get('servo_stall_a', 2.5) * min(abs(self.g(j)[1]), c.get('servo_stall_nm', 1.2))
                      / c.get('servo_stall_nm', 1.2) for j in self.ST)
        p_servo = c.get('servo_supply_v', 6.0) * i_servo / c.get('servo_bec_efficiency', 0.85)
        thr = c.get('move_threshold', 0.0005)
        p_lift = sum(c.get('lift_moving_w', 4.0) if abs(self.g(j)[0]) > thr else c.get('lift_hold_w', 1.0) for j in self.LI)
        p_lift += c.get('width_moving_w', 4.0) if any(abs(self.g(j)[0]) > thr for j in self.WI) else 0.0
        p_el = c.get('electronics_w', 12.0)
        if self.bat.cut: p_w = p_servo = p_lift = p_el = 0.0
        self.loads = dict(wheels=p_w / vb, servos=p_servo / vb, lifts=p_lift / vb, electronics=p_el / vb)
        self.bat.step(dt, sum(self.loads.values()))
        self.warn_battery(now, out)
        self.k += 1
        if self.k % self.diag_every == 0: self.publish_diag(now, out)

    def warn_battery(self, now, out):
        """One-time log warnings (11 Dec, bms audit): the pack first under its cut-off (LV: cutoff_v_per_cell, or SoC
        0) and the BMS latch cutting every motor for the rest of the run. Before this a cut showed only as bms_cut in
        /motor_model/state, and a dead drive looked like a planner / terrain failure."""
        b = self.bat
        if (b.t_low > 0 or b.cut) and not self.warned_low:
            self.warned_low = True
            self.get_logger().warning(f'battery LV: pack {b.v:.2f} V < cut-off '
                                      f'{b.ns * b.b.get("cutoff_v_per_cell", 2.8):.2f} V (or SoC 0); '
                                      f'BMS latches in {b.b.get("cutoff_delay_s", 1.0):.1f} s if it stays. '
                                      + self.battery_snapshot(now, out))
        if b.cut and not self.warned_cut:
            self.warned_cut = True
            self.get_logger().warning('BMS CUT latched: every motor / load at 0 V for the rest of the run. '
                                      + self.battery_snapshot(now, out))

    def battery_snapshot(self, now, out):
        b = self.bat
        return (f't={now:.2f} V={b.v:.2f} I={b.i:.2f} A soc={b.soc:.3f} '
                f'loads_a={json.dumps({k: round(v, 2) for k, v in self.loads.items()})} '
                f'w_meas={[round(self.g(w)[0], 2) for w in self.W]} req={[round(v, 2) for v in (self.req or [])]} '
                f'cmd={[round(v, 2) for v in (out or [])]} i_motor={[round(m.i, 2) for m in self.m]} '
                f'p_batt_w={[round(m.p_batt, 1) for m in self.m]} board_mode={self.bm_now}')

    def publish_diag(self, now, out):
        b = self.bat; bs = BatteryState()
        bs.header.stamp = self.get_clock().now().to_msg(); bs.header.frame_id = 'base_link'
        bs.voltage = float(b.v); bs.temperature = float('nan'); bs.current = float(-b.i)   # ROS: negative = discharging
        bs.charge = float(b.soc * b.cap); bs.capacity = float(b.cap); bs.design_capacity = float(b.cap)
        bs.percentage = float(b.soc)
        bs.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        bs.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD if b.cut else BatteryState.POWER_SUPPLY_HEALTH_GOOD
        bs.power_supply_technology = (BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO if self.chem == 'lipo'
                                      else BatteryState.POWER_SUPPLY_TECHNOLOGY_LION)
        bs.present = True; bs.cell_voltage = [float(b.v / b.ns)] * b.ns
        bs.cell_temperature = [float('nan')] * b.ns; bs.location = 'masqiller (sim A5 model)'; bs.serial_number = 'sim'
        self.pub_b.publish(bs)
        mx = self.c.get('max_winding_c', 120.0)
        st = dict(t=round(now, 3), variant=self.var, driver=self.driver, enabled=self.enabled,
                  v_batt=round(b.v, 3), i_batt=round(b.i, 3), soc=round(b.soc, 5), ah_used=round(b.ah_used, 5),
                  bms_cut=b.cut, mass_kg=round(self.mass, 3), loads_a={k: round(v, 3) for k, v in self.loads.items()},
                  req=[round(v, 3) for v in (self.req or [0.0] * 4)],
                  cmd=[round(v, 3) for v in (out or [0.0] * 4)],
                  w_meas=[round(self.g(w)[0], 3) for w in self.W],
                  i_motor=[round(m.i, 3) for m in self.m], temp_c=[round(m.T, 2) for m in self.m],
                  tau_load=[round(m.tau_L, 4) for m in self.m], grav=[round(m.grav, 4) for m in self.m], tau_avail=[round(m.tau_av, 4) for m in self.m],
                  w_max=[round(m.w_line, 3) for m in self.m], limited=[m.limited for m in self.m],
                  overtemp=[m.T > mx for m in self.m])
        if self.sl_on or self.gff or self.rb_on:   # gravity load source (terrain-load fix); absent otherwise (D identity)
            st['att_src'] = self.att_used
            st['plane_corr_deg'] = None if self.plane_corr_deg is None else round(self.plane_corr_deg, 3)
        if self.rb_on:                      # roll-back speed of each wheel's model state (rad/s, 0 = not rolling back)
            st['rollback'] = [round(m.rb_u, 3) for m in self.m]
            st['g_static'] = [round(m.g_static, 4) for m in self.m]
        if self.bm_now is not None:
            st['board_mode'] = self.bm_now                    # only with a live board model (teensy_sim)
            st['board_ref'] = [round(v, 3) for v in (self.bref or [0.0] * 4)]
            st['board_cap'] = self.bm_cap
        self.pub_s.publish(String(data=json.dumps(st)))


def main():
    rclpy.init(); n = MotorModel()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
