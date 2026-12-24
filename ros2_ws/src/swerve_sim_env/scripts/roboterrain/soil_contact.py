#!/usr/bin/env python3
"""Soil contact for masqiller: couples terramechanics.py (Bekker-Wong / Wong-Reece) to Gazebo's rigid contact.

Opt-in: spawn_masqiller.launch.py soil_model:=true soil_zones:=<yaml>. Default off: nothing changes for other sims.

Gazebo's ground is rigid, so the soil cannot deform. The coupling splits the wheel-soil force into three parts:
  1. sinkage at rest   geometric: inside a soil zone the world's collision surface lies z_rest (model static
                       sinkage at the nominal wheel load) below the visual soil surface (see soil_test world).
  2. gross traction    implicit: the rigid contact (DART friction + gz-sim WheelSlip compliance) is re-tuned per
                       wheel while it is in a zone: mu = soil traction limit, slip compliance c = soil traction-slip
                       slope (least-squares fit of T(s) / (r W) from the model). Set through the WheelSlip parameter
                       registry; parameters are restored to the launch baseline when the wheel leaves the zone.
                       Contact friction stays a constraint, so it is stable at any step and cannot create energy.
  3. motion resistance explicit, dissipative: R = F_c(s) - DP(s, W, passes) where F_c(s) = min(s Fz_cfg / c, mu W)
                       is the traction the WheelSlip contact transmits at the measured slip. Applied at the wheel's
                       contact point (on the wheel carrier, not the wheel: no spurious torque about the axle) through
                       ApplyLinkWrench persistent wrenches, opposite to the wheel's motion:
                           F = -R max(0, tanh(v' / v0)) e_drive        v' = wheel speed along the drive direction
                       so F . v <= 0 always (it only removes energy); R is clipped at >= 0.
     The net horizontal force of the wheel is then F_c - R = DP(s) (the model's drawbar pull) and the motor torque
     is r F_c ~ T(s) (the model's driving torque, up to the WheelSlip fit residual).
  Dig-in (multi-pass): a slipping wheel re-shears the soil it stands on. The slipped distance d accumulates while
  the wheel slips and is forgotten as the wheel rolls onto fresh soil (d *= exp(-forward travel / L)); the soil
  then has N = 1 + d / L passes (L = contact length) and terramechanics.scaled() weakens it -> deeper sinkage,
  more resistance, less traction: a wheel spinning in place digs itself in.

Inputs : gz /world/<w>/pose/info (link poses -> wheel centre velocity by differentiation), /joint_states (wheel
         speed, suspension deflection -> wheel load W = k (q - q_ref) + unsprung weight).
Outputs: gz /world/<w>/wrench/persistent (+ /clear), WheelSlip registry, ROS /soil_contact/state (JSON, 10 Hz).
Wrench update: ApplyLinkWrench appends persistent wrenches and clears by entity, so each update alternates between
two links of the same rigid wheel module (wheel carrier / steer link, same world application point): the new
wrench is added on one link and the other link's old wrench is cleared.
"""
import hashlib
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import terramechanics as tm  # noqa: E402

CORNERS = ['front_left', 'front_right', 'rear_left', 'rear_right']
LONG_GAIN = 2.0   # masq_grip.py: WheelSlip longitudinal compliance is written x2 to get s = c F / Fz in DART


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def qrot(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def qinv_rot(q, v):
    w, x, y, z = q
    return qrot((w, -x, -y, -z), v)


class SoilContact(Node):
    def __init__(self):
        super().__init__('soil_contact', parameter_overrides=[Parameter('use_sim_time', value=True)])
        p = self.declare_parameter
        self.world = p('world', 'soil_test').value
        self.model = p('model', 'masqiller').value
        zones_file = p('zones', '').value
        self.rate = float(p('rate_hz', 50.0).value)
        self.v0 = float(p('v0', 0.03).value)               # m/s, regularisation of the resistance near v = 0
        self.r = float(p('wheel_radius', 0.040).value)
        self.b = float(p('wheel_width', 0.030).value)
        self.k_spring = float(p('spring_k', 1910.0).value)  # N/m, URDF springStiffness
        # free position of the explicit suspension spring (masqiller_gazebo.xacro JointPositionController target,
        # spring-load audit 11 Dec 2026): the spring force K (q - q_ref) is the SPRUNG load, + m_u g below = W.
        # (The former implicit <springReference> -0.0192053 + DART's bias read 14-29 % high.)
        self.q_ref = float(p('spring_ref', -0.016426).value)
        # wheel 0.223 + carrier 0.319 (+ 0.18 drive-motor delta with xacro drive_motor:=555, the default since 24 Dec 2026)
        self.m_unsprung = float(p('unsprung_kg', 0.541 + tm.DRIVE_MOTOR_KG.get(
            os.environ.get('MASQILLER_DRIVE_MOTOR', '555'), 0.0) / 4).value)
        self.w_nom = float(p('w_nominal', tm.masqiller_load()).value)
        self.fz_cfg = float(p('wheelslip_fz', 40.0).value)  # WheelSlip <wheel_normal_force> (grip_presets.yaml; 36.7 before 24 Dec)
        self.base_mu = float(p('rigid_mu', 1.0).value)      # launch baseline (preset) restored outside zones
        self.base_mu2 = float(p('rigid_mu2', 1.0).value)
        self.base_clong = float(p('rigid_slip_long', 0.0).value)
        self.base_clat = float(p('rigid_slip_lat', 0.0).value)
        self.apply_force = bool(p('apply_resistance', True).value)
        self.set_grip = bool(p('set_grip', True).value)
        self.dig_in = bool(p('dig_in', True).value)
        self.filt_tau = float(p('filter_tau', 0.04).value)  # s, velocity low-pass
        # hold_at_stall (default off): also cancel the traction the contact transmits when DP < 0, so that a wheel that
        # cannot propel does not creep at ~v0 (the net force then is DP * tanh(v / v0), dissipative on both sides of
        # v = 0). The cancelled traction is low-passed (hold_tau) to keep the delayed explicit term stable.
        self.hold = bool(p('hold_at_stall', False).value)
        self.hold_tau = float(p('hold_tau', 0.2).value)
        self.zones, self.soils = self.load_zones(zones_file)
        # tables + WheelSlip fits per soil (cached on disk: building one takes ~10 s)
        self.tabs, self.fits = {}, {}
        wheel = tm.Wheel(self.r, self.b)
        cache = os.path.expanduser('~/.ros/masqiller_sim/soil_tables')
        os.makedirs(cache, exist_ok=True)
        for name, soil in self.soils.items():
            key = f'{name}_{hashlib.md5(repr((soil, wheel, tm.N_INT)).encode()).hexdigest()[:10]}.npz'
            path = os.path.join(cache, key)
            if os.path.exists(path):
                d = np.load(path, allow_pickle=True)
                tab = {k: d[k] for k in d.files}
                tab['r'] = float(tab['r'])
            else:
                t0 = time.time()
                tab = tm.build_table(soil, wheel)
                np.savez(path, **{k: v for k, v in tab.items()})
                self.get_logger().info(f'built soil table {name} in {time.time() - t0:.1f} s')
            self.tabs[name] = tab
            self.fits[name] = {float(npass): tm.grip_fit(tab, self.w_nom, passes=float(npass)) for npass in tab['passes']}
            mu, c, e = self.fits[name][1.0]
            zr = tm.static_sinkage(self.w_nom, soil, wheel)
            self.get_logger().info(f'soil {name}: WheelSlip fit mu {mu:.3f} c {c:.3f} (rms F/W {e:.3f}); '
                                   f'z_rest {1e3 * zr:.1f} mm at W {self.w_nom:.1f} N; {soil.source}')
        # state
        self.lock = threading.Lock()
        self.model_pose = None
        self.links = {}
        self.t_pose = None
        self.js = {}
        self.w = {c: dict(pos=None, t=None, vel=(0.0, 0.0, 0.0), zone=None, d_slip=0.0, slot=0, grip=None,
                          last=dict()) for c in CORNERS}
        # gz transport
        from gz.transport import Node as GzNode
        from gz.msgs.pose_v_pb2 import Pose_V
        from gz.msgs.entity_wrench_pb2 import EntityWrench
        from gz.msgs.entity_pb2 import Entity
        self.EntityWrench, self.Entity = EntityWrench, Entity
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{self.world}/pose/info', self.on_pose)
        self.pub_w = self.gz.advertise(f'/world/{self.world}/wrench/persistent', EntityWrench)
        self.pub_c = self.gz.advertise(f'/world/{self.world}/wrench/clear', Entity)
        # never together with TerrainZones' own Bekker soil forces (it would double-count compaction resistance)
        self.disabled = False
        try:
            tz = [t for t in self.gz.topic_list() if t.startswith('/terrain/')]
        except Exception:  # noqa: BLE001
            tz = []
        if tz and self.zones:
            self.disabled = True
            self.get_logger().warning(f'soil_contact: TerrainZones is active in this world ({tz[0]} ...): it already '
                                      'applies Bekker soil forces. soil_contact stays IDLE to avoid double counting.')
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.pub_state = self.create_publisher(String, '/soil_contact/state', 10)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.t_last = None
        self.n_tick = 0
        # WheelSlip registry worker
        self.grip_want = {c: None for c in CORNERS}
        self.grip_have = {c: None for c in CORNERS}
        self.param_names = {}
        self.grip_evt = threading.Event()
        if self.set_grip:
            threading.Thread(target=self.grip_worker, daemon=True).start()
        self.get_logger().info(f'soil_contact: world {self.world}, {len(self.zones)} zones, soils {list(self.soils)}, '
                               f'resistance {"on" if self.apply_force else "off"}, grip {"on" if self.set_grip else "off"}, '
                               f'dig-in {"on" if self.dig_in else "off"}')

    # ------------------------------------------------------------------ config
    def load_zones(self, path):
        if not path or not os.path.exists(path):
            self.get_logger().warning(f'soil_contact: zones file {path!r} not found: no soil zones, node idle')
            return [], {}
        cfg = yaml.safe_load(open(path))
        soils = {}
        for name, d in (cfg.get('soils') or {}).items():      # custom soils: {base: loose_sand, phi_deg: ..}
            base = tm.SOILS[d.get('base', name)] if d.get('base', name) in tm.SOILS else None
            fields = {k: v for k, v in d.items() if k != 'base'}
            soils[name] = tm.replace(base, name=name, **fields) if base else tm.Soil(name=name, **fields)
        zones = []
        for z in cfg.get('zones', []):
            soil = z['soil']
            if soil not in soils:
                soils[soil] = tm.SOILS[soil]
            zones.append(dict(name=z['name'], soil=soil, box=[float(v) for v in z['box']]))   # xmin xmax ymin ymax
        return zones, soils

    def zone_at(self, x, y):
        for z in self.zones:
            x0, x1, y0, y1 = z['box']
            if x0 <= x <= x1 and y0 <= y <= y1:
                return z
        return None

    # ------------------------------------------------------------------ inputs
    def on_pose(self, msg):
        links, mp = {}, None
        for p in msg.pose:
            if p.name == self.model:
                mp = p
            elif p.name.startswith(tuple(CORNERS)):
                links[p.name] = ((p.position.x, p.position.y, p.position.z),
                                 (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z))
        if mp is None:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        with self.lock:
            self.model_pose = ((mp.position.x, mp.position.y, mp.position.z),
                               (mp.orientation.w, mp.orientation.x, mp.orientation.y, mp.orientation.z))
            self.links.update(links)
            self.t_pose = t

    def on_js(self, m):
        for i, nm in enumerate(m.name):
            self.js[nm] = (m.position[i] if i < len(m.position) else 0.0, m.velocity[i] if i < len(m.velocity) else 0.0)

    def world_link(self, name):
        """world pose of a model link (pose/info gives link poses relative to the model)."""
        lp = self.links.get(name)
        if lp is None or self.model_pose is None:
            return None
        (mx, my, mz), mq = self.model_pose
        v = qrot(mq, lp[0])
        return (mx + v[0], my + v[1], mz + v[2]), qmul(mq, lp[1])

    # ------------------------------------------------------------------ WheelSlip registry
    def gz_param(self, *args, timeout=10):
        try:
            return subprocess.run(['gz', 'param', '-r', f'/world/{self.world}'] + list(args), capture_output=True,
                                  text=True, timeout=timeout).stdout
        except subprocess.TimeoutExpired:
            return ''

    def grip_worker(self):
        while rclpy.ok() and not self.param_names:
            names = {}
            for line in self.gz_param('-l').splitlines():
                s = line.strip()
                if s.startswith('WheelSlip.'):
                    for c in CORNERS:
                        if f'.{c}_wheel.' in s:
                            names.setdefault(c, set()).add(s.split()[0])
            if len(names) == 4:
                self.param_names = names
                self.get_logger().info('WheelSlip registry: ' + ', '.join(sorted(n.split('.')[-1] for n in names['front_left'])))
                break
            time.sleep(2.0)
        while rclpy.ok():
            self.grip_evt.wait(0.5)
            self.grip_evt.clear()
            for c in CORNERS:
                want = self.grip_want[c]
                if want is None or want == self.grip_have[c]:
                    continue
                mu, mu2, clong, clat = want
                vals = {'friction_coefficient_primary': mu, 'friction_coefficient_secondary': mu2,
                        'slip_compliance_longitudinal': LONG_GAIN * clong, 'slip_compliance_lateral': clat}
                for full in self.param_names.get(c, ()):
                    key = full.split('.')[-1]
                    if key in vals:
                        self.gz_param('-s', '-n', full, '-t', 'gz.msgs.Double', '-m', f'data: {vals[key]}')
                self.grip_have[c] = want
                self.get_logger().info(f'{c}: grip mu {mu:.3f} c_long {clong:.3f} c_lat {clat:.3f}')

    # ------------------------------------------------------------------ wrench
    def send_wrench(self, c, force, point_world):
        """persistent wrench on alternating links of the module; force in world, applied at point_world."""
        st = self.w[c]
        new = (f'{c}_wheel_carrier', f'{c}_steer')[st['slot']]
        old = (f'{c}_wheel_carrier', f'{c}_steer')[1 - st['slot']]
        st['slot'] = 1 - st['slot']
        if force is not None:
            lp = self.world_link(new)
            if lp is not None:
                off = qinv_rot(lp[1], tuple(point_world[i] - lp[0][i] for i in range(3)))
                m = self.EntityWrench()
                m.entity.name = f'{self.model}::{new}'
                m.entity.type = self.Entity.LINK
                m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = force
                m.wrench.force_offset.x, m.wrench.force_offset.y, m.wrench.force_offset.z = off
                self.pub_w.publish(m)
        e = self.Entity()
        e.name = f'{self.model}::{old}'
        e.type = self.Entity.LINK
        self.pub_c.publish(e)

    def clear_all(self):
        for c in CORNERS:
            for ln in (f'{c}_wheel_carrier', f'{c}_steer'):
                e = self.Entity()
                e.name = f'{self.model}::{ln}'
                e.type = self.Entity.LINK
                self.pub_c.publish(e)

    # ------------------------------------------------------------------ main loop
    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_last is None or now <= self.t_last:
            self.t_last = now
            return
        dt = min(now - self.t_last, 0.2)
        self.t_last = now
        with self.lock:
            have = self.model_pose is not None
            poses = {c: self.world_link(f'{c}_wheel') for c in CORNERS} if have else {}
            tp = self.t_pose
        if not have or not self.js or self.disabled or not self.zones:
            return
        a = min(1.0, dt / self.filt_tau)
        state = {}
        for c in CORNERS:
            st = self.w[c]
            wp = poses.get(c)
            if wp is None:
                continue
            pos, q = wp
            # wheel-centre velocity from successive poses (pose stamps), low-passed
            if st['pos'] is not None and math.dist(pos, st['pos']) > 0.3:     # teleported: restart the estimate
                st['pos'], st['vel'], st['d_slip'] = None, (0.0, 0.0, 0.0), 0.0
            if st['pos'] is not None and tp is not None and st['t'] is not None and tp > st['t']:
                dtp = tp - st['t']
                raw = tuple((pos[i] - st['pos'][i]) / dtp for i in range(3))
                st['vel'] = tuple(st['vel'][i] + a * (raw[i] - st['vel'][i]) for i in range(3))
            if tp != st['t']:
                st['pos'], st['t'] = pos, tp
            zone = self.zone_at(pos[0], pos[1])
            axle = qrot(q, (0.0, 1.0, 0.0))
            fwd = (axle[1] * 1.0 - 0.0, 0.0 - axle[0] * 1.0, 0.0)        # axle x z_up
            nf = math.hypot(fwd[0], fwd[1]) or 1.0
            fwd = (fwd[0] / nf, fwd[1] / nf, 0.0)
            v_long = st['vel'][0] * fwd[0] + st['vel'][1] * fwd[1]
            om = self.js.get(f'{c}_wheel_joint', (0.0, 0.0))[1]
            wr = om * self.r
            qs = self.js.get(f'{c}_suspension_joint', (None,))[0]
            W = self.w_nom if qs is None else self.k_spring * (qs - self.q_ref) + self.m_unsprung * tm.G
            W = min(max(W, 0.0), 4 * self.w_nom)
            if zone is None:
                if st['zone'] is not None:            # left the soil: rigid baseline, no wrench
                    self.send_wrench(c, None, None)
                    self.send_wrench(c, None, None)
                    st['d_slip'] = 0.0
                    self.grip_want[c] = (self.base_mu, self.base_mu2, self.base_clong, self.base_clat)
                    self.grip_evt.set()
                st['zone'] = None
                state[c] = dict(zone=None, W=round(W, 1))
                continue
            st['zone'] = zone['name']
            soil = zone['soil']
            tab = self.tabs[soil]
            # slip in the drive direction
            d = math.copysign(1.0, wr) if abs(wr) > 0.01 else (math.copysign(1.0, v_long) if abs(v_long) > 0.005 else 1.0)
            wr_d, v_d = d * wr, d * v_long
            den = max(abs(wr_d), abs(v_d), 0.02)
            s = max(-0.95, min(0.99, (wr_d - v_d) / den))
            # multi-pass dig-in bookkeeping
            npass = 1.0
            z_now = tm.interp_table(tab, 'z', W, s, 1.0)
            L = max(self.r * math.acos(max(-1.0, 1.0 - z_now / self.r)), 0.005)
            if self.dig_in:
                st['d_slip'] += abs(wr - v_long) * dt
                st['d_slip'] *= math.exp(-max(v_d, 0.0) * dt / L)
                npass = min(1.0 + st['d_slip'] / L, float(tab['passes'][-1]))
            DP = tm.interp_table(tab, 'DP', W, s, npass)
            T = tm.interp_table(tab, 'T', W, s, npass)
            z = tm.interp_table(tab, 'z', W, s, npass)
            # WheelSlip parameters for this soil at the nearest table pass level
            lv = float(tab['passes'][int(np.argmin(np.abs(np.log(tab['passes']) - math.log(npass))))])
            mu, cl, _ = self.fits[soil][lv]
            want = (mu, mu, cl, 1.2 * cl)
            if self.set_grip and want != self.grip_want[c]:
                self.grip_want[c] = want
                self.grip_evt.set()
            mu_h, _, cl_h, _ = self.grip_have[c] or want
            Fc = min(max(s, 0.0) * self.fz_cfg / max(cl_h, 1e-3), mu_h * W)   # traction the contact transmits
            R = max(0.0, Fc - DP)
            gate = max(0.0, math.tanh(v_d / self.v0))
            Fr = R * gate if self.apply_force else 0.0
            if self.hold and self.apply_force:
                st['fc_f'] = st.get('fc_f', 0.0) + min(1.0, dt / self.hold_tau) * (Fc - st.get('fc_f', 0.0))
                if DP < 0.0:   # net = DP tanh(v/v0): applied = net - traction
                    Fr = st['fc_f'] - DP * math.tanh(v_d / self.v0)
            force = (-d * Fr * fwd[0], -d * Fr * fwd[1], 0.0)
            contact = (pos[0], pos[1], pos[2] - (self.r - 0.0))   # lowest point of the rigid wheel (on the collision)
            self.send_wrench(c, force, contact)
            st['last'] = dict(DP=DP, T=T, R=Fr)
            state[c] = dict(zone=zone['name'], soil=soil, W=round(W, 2), s=round(s, 3), v=round(v_long, 4),
                            wr=round(wr, 4), z_mm=round(1e3 * z, 2), DP=round(DP, 3), T=round(T, 4), Fc=round(Fc, 3),
                            R=round(Fr, 3), passes=round(npass, 2), mu=round(mu_h, 3), c_long=round(cl_h, 3))
        self.n_tick += 1
        if self.n_tick % max(1, int(self.rate / 10)) == 0:
            self.pub_state.publish(String(data=json.dumps(dict(t=round(now, 3), wheels=state))))

    def shutdown(self):
        self.clear_all()


def main():
    rclpy.init()
    n = SoilContact()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            n.shutdown()
            time.sleep(0.2)
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
