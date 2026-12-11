#!/usr/bin/env python3
"""Sim tests of the soil coupling (soil_contact.py) in soil_test.sdf. Run inside soil_harness.sh (one sim).

Tests (env TESTS, comma list; default rest,dp,slope,strip):
  rest   sinkage at rest per bed: wheel-centre height vs the visual soil surface; robot drift while parked (stability)
  dp     drawbar pull - slip: persistent horizontal force F = -k W_tot on the root link (k > 0 drawbar load, k < 0 forward
         assist), drive at 0.10 m/s; steady slip s = 1 - v / (omega r) vs the model (sum of wheel DP = k W_tot)
  slope  emulated slope (A6 method): F = (-W sin th, 0, +W (1 - cos th)) on the root link, drive 0.10 m/s
  strip  RQ2 case: left wheels run into the loose-sand strip, right wheels on rigid floor; drive 0.15 m/s for STRIP_S s
         (default 20). escaped = FL wheel past the strip end x -1.0; escaped_all = RL wheel past it too.
Output: REPORT {json} line + results_<TAG>.json + trace csv (10 Hz). Env: WORLD, TAG, OUTDIR, DP_BEDS, SLOPE_BEDS, STRIP_S.
Exit: os._exit(0) after the files are written (gz-transport python callbacks during interpreter teardown abort, rc 134).
"""
import csv
import json
import math
import os
import re
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_wrench_pb2 import EntityWrench
from gz.msgs.entity_pb2 import Entity

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm  # noqa: E402
import yaml  # noqa: E402

WORLD = os.environ.get('WORLD', 'soil_test')
TAG = os.environ.get('TAG', 'soil')
OUT = os.environ.get('OUTDIR', os.path.expanduser('~/swerve_metrics/research/terramechanics/results'))
TESTS = os.environ.get('TESTS', 'rest,dp,slope,strip').split(',')
ZONES = yaml.safe_load(open(os.path.expanduser('~/swerve_metrics/research/terramechanics/soil_zones.yaml')))
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
R = 0.040
def robot_mass():
    """URDF robot mass with electronics:=true (soil_harness.sh exports it): 14.96 kg + electronics 0.42 kg with the
    3S 2200 mAh pack (battery small) or 0.63 kg with the 3S 5000 mAh pack (large; URDF 15.587 kg). Battery: env
    MASQILLER_BATTERY, else the default of ~/ros2_ws's xacro (before the bundle: small; after: optenv ... large)."""
    bat = os.environ.get('MASQILLER_BATTERY')
    if not bat:
        try:
            txt = open(os.path.expanduser('~/ros2_ws/src/masqiller_description/urdf/masqiller.urdf.xacro')).read()
            m = re.search(r'<xacro:arg name="battery" default="(?:\$\(optenv MASQILLER_BATTERY )?(\w+)', txt)
            bat = m.group(1) if m else 'small'
        except OSError:
            bat = 'small'
    return 14.96 + (0.42 if bat == 'small' else 0.63), bat


MASS, BATTERY = robot_mass()
WT = MASS * tm.G
os.makedirs(OUT, exist_ok=True)


def soil_obj(name):
    if name in ZONES.get('soils', {}):
        d = dict(ZONES['soils'][name])
        return tm.replace(tm.SOILS[d.pop('base')], name=name, **d)
    return tm.SOILS[name]


BEDS = {z['name']: z for z in ZONES['zones']}


class Rig(Node):
    def __init__(self):
        super().__init__('soil_tests', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.pose, self.links, self.js, self.soil = None, {}, {}, {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(String, '/soil_contact/state', self.on_soil, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', self.on_pose)
        self.pw = self.gz.advertise(f'/world/{WORLD}/wrench/persistent', EntityWrench)
        self.pc = self.gz.advertise(f'/world/{WORLD}/wrench/clear', Entity)
        self.trace = []
        self.label = ''
        self.pose_times = []

    def on_js(self, m):
        for i, n in enumerate(m.name):
            self.js[n] = (m.position[i], m.velocity[i] if i < len(m.velocity) else 0.0,
                          m.effort[i] if i < len(m.effort) else float('nan'))

    def on_soil(self, m):
        self.soil = json.loads(m.data)

    def on_pose(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        links, mp = {}, None
        for p in msg.pose:
            if p.name == 'masqiller':
                mp = p
            elif p.name.endswith('_wheel'):
                links[p.name] = (p.position.x, p.position.y, p.position.z)
        if mp is None:
            return
        q = mp.orientation
        with self.lock:
            self.pose = dict(t=t, x=mp.position.x, y=mp.position.y, z=mp.position.z, q=(q.w, q.x, q.y, q.z),
                             yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                             pitch=math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
            self.links = links
            self.pose_times.append(t)
            if len(self.pose_times) > 200:
                self.pose_times = self.pose_times[-200:]

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wheels_world(self):
        with self.lock:
            p, links = self.pose, dict(self.links)
        if p is None:
            return None
        out = []
        for c in C:
            lp = links.get(f'{c}_wheel')
            if lp is None:
                return None
            w, x, y, z = p['q']
            vx, vy, vz = lp
            tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
            v = (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))
            out.append((p['x'] + v[0], p['y'] + v[1], p['z'] + v[2]))
        return out

    def spin(self, dt, vx=0.0, sample=None):
        t0, w0 = self.now(), time.time()
        tw = Twist()
        tw.linear.x = vx
        nxt = t0
        while self.now() - t0 < dt and time.time() - w0 < 40 * dt + 30:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.now() >= nxt:
                nxt += 0.1
                self.log_row()
                if sample is not None:
                    sample.append(self.snapshot())

    def snapshot(self):
        with self.lock:
            p = dict(self.pose) if self.pose else None
        om = [self.js.get(f'{c}_wheel_joint', (0, 0, 0))[1] for c in C]
        ef = [self.js.get(f'{c}_wheel_joint', (0, 0, 0))[2] for c in C]
        return dict(t=self.now(), pose=p, om=om, eff=ef, soil=self.soil.get('wheels', {}), wh=self.wheels_world())

    def log_row(self):
        s = self.snapshot()
        if s['pose'] is None:
            return
        row = dict(t=round(s['t'], 3), label=self.label, x=round(s['pose']['x'], 4), y=round(s['pose']['y'], 4),
                   z=round(s['pose']['z'], 4), yaw=round(s['pose']['yaw'], 4), pitch=round(s['pose']['pitch'], 4))
        for i, c in enumerate(C):
            row[f'om_{c}'] = round(s['om'][i], 3)
            row[f'eff_{c}'] = round(s['eff'][i], 4)
            w = s['soil'].get(c, {})
            for k in ('s', 'W', 'DP', 'R', 'z_mm', 'passes'):
                row[f'{k}_{c}'] = w.get(k, '')
            if s['wh']:
                row[f'zc_{c}'] = round(s['wh'][i][2], 5)
        self.trace.append(row)

    def set_pose(self, x, y, z, yaw=0.0):
        req = Pose()
        req.name = 'masqiller'
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.w, req.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        ok, rep = self.gz.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 3000)
        return ok and rep.data

    def place(self, x, y, sink, settle=2.5):
        self.wrench()
        for _ in range(2):
            self.set_pose(x, y, 0.12 - sink + 0.005, 0.0)
            self.spin(1.0)
        self.spin(settle)

    def wrench(self, fx=0.0, fz=0.0):
        e = Entity()
        e.name, e.type = 'masqiller::base_footprint', Entity.LINK
        self.pc.publish(e)
        t0 = time.time()
        while time.time() - t0 < 0.4:
            rclpy.spin_once(self, timeout_sec=0.02)
        if fx or fz:
            m = EntityWrench()
            m.entity.name, m.entity.type = 'masqiller::base_footprint', Entity.LINK
            m.wrench.force.x, m.wrench.force.z = fx, fz
            self.pw.publish(m)


def window_stats(samp):
    """slip etc. over a sample window: v from the robot x travel, omega r from the mean wheel speed."""
    a, b = samp[0], samp[-1]
    if a['pose'] is None or b['pose'] is None:
        return None
    dt = b['t'] - a['t']
    v = (b['pose']['x'] - a['pose']['x']) / dt
    wr = sum(sum(abs(o) for o in s['om']) / 4 for s in samp) / len(samp) * R
    slip = 1.0 - v / wr if wr > 1e-3 else float('nan')
    per = {}
    for c in C:
        vals = [s['soil'].get(c, {}) for s in samp]
        vals = [x for x in vals if 's' in x]
        if vals:
            per[c] = {k: round(sum(x[k] for x in vals) / len(vals), 4) for k in ('s', 'W', 'DP', 'T', 'R', 'z_mm', 'passes')}
    W = [s['soil'].get(c, {}).get('W') for s in samp for c in C]
    W = [x for x in W if x]
    eff = [sum(abs(e) for e in s['eff'] if e == e) / 4 for s in samp]
    return dict(v=round(v, 4), wr=round(wr, 4), slip=round(slip, 4), per_wheel=per,
                W_sum=round(sum(W) / len(samp), 2) if W else None, mean_abs_effort=round(sum(eff) / len(eff), 4),
                dz=round(b['pose']['z'] - a['pose']['z'], 5), dy=round(b['pose']['y'] - a['pose']['y'], 4))


def model_slip(soil, W_wheel, dp_target_wheel):
    s = tm.free_rolling_slip(W_wheel, soil, tm.Wheel(), dp_target_wheel)
    return None if s != s else round(s, 4)


def main():
    rclpy.init()
    rig = Rig()
    end = time.time() + 180
    while (rig.pose is None or not rig.js or rig.count_subscribers('/cmd_vel') == 0) and time.time() < end:
        rclpy.spin_once(rig, timeout_sec=0.1)
    print(f'ready: pose {rig.pose is not None} js {bool(rig.js)}', flush=True)
    rig.spin(3.0)
    pt = rig.pose_times
    rate = (len(pt) - 1) / (pt[-1] - pt[0]) if len(pt) > 2 and pt[-1] > pt[0] else None
    res = dict(tag=TAG, world=WORLD, pose_info_hz_sim=rate, mass_kg=MASS, battery=BATTERY, tests={})
    t_wall0 = time.time()
    beds_dp = os.environ.get('DP_BEDS', 'bed_compact,bed_firm,bed_clay,bed_loose,rigid').split(',')
    beds_slope = os.environ.get('SLOPE_BEDS', 'bed_compact,bed_firm,rigid').split(',')

    def bed_xy(bed, x=1.0):
        if bed == 'rigid':
            return x - 6.0, -6.0, 0.0, None      # rigid floor west of the beds (x < 0), y = -6
        z = BEDS[bed]
        return z['box'][0] + x, 0.5 * (z['box'][2] + z['box'][3]), z['sink'], soil_obj(z['soil'])

    # ------------------------------------------------------------------ rest
    if 'rest' in TESTS:
        out = {}
        for bed in ['rigid', 'bed_compact', 'bed_firm', 'bed_clay', 'bed_loose']:
            x, y, sink, soil = bed_xy(bed, 4.0)
            rig.label = f'rest_{bed}'
            rig.place(x, y, sink, settle=3.0)
            samp = []
            rig.spin(3.0, sample=samp)
            a, b = samp[0], samp[-1]
            zc = [w[2] for w in b['wh']] if b['wh'] else None
            Ws = [b['soil'].get(c, {}).get('W') for c in C]
            drift = math.hypot(b['pose']['x'] - a['pose']['x'], b['pose']['y'] - a['pose']['y'])
            d = dict(sinkage_sim_mm=[round(1e3 * (R - z), 2) for z in zc] if zc else None, W=Ws,
                     drift_3s_mm=round(1e3 * drift, 3), sink_collision_mm=round(1e3 * sink, 2))
            if soil is not None and all(Ws):
                d['z_rest_model_mm'] = [round(1e3 * tm.static_sinkage(w, soil, tm.Wheel()), 2) for w in Ws]
            if soil is not None:      # at the true static load (W from the spring is biased, see dp below)
                d['z_rest_model_trueW_mm'] = round(1e3 * tm.static_sinkage(WT / 4, soil, tm.Wheel()), 2)
            out[bed] = d
            print('rest', bed, d, flush=True)
        res['tests']['rest'] = out

    # ------------------------------------------------------------------ dp
    if 'dp' in TESTS:
        ks = {'bed_compact': [0.15, 0.10, 0.05, 0.0, -0.05, -0.10], 'bed_firm': [0.0, -0.05, -0.10, -0.15, -0.20],
              'bed_clay': [0.0, -0.10, -0.15, -0.20], 'bed_loose': [0.0, -0.05, -0.10], 'rigid': [0.2, 0.4]}
        out = {}
        for bed in beds_dp:
            soil = bed_xy(bed)[3]
            rows = []
            for k in ks[bed]:
                x, y, sink, _ = bed_xy(bed, 1.0)
                rig.label = f'dp_{bed}_{k}'
                rig.place(x, y, sink, settle=1.5)
                rig.wrench(fx=-k * WT)
                rig.spin(3.0, vx=0.10)
                samp = []
                rig.spin(3.0, vx=0.10, sample=samp)
                rig.wrench()
                st = window_stats(samp)
                st['k'] = k
                if soil is not None:
                    # 11 Dec 2026 spring-load audit: the applied drawbar is k WT (true weight), so the model target is
                    # DP = k WT / 4 per wheel. W_sum (soil_contact's spring-derived load) reads 195 N at 2 ms and
                    # 172 N at 1 ms for a true 150.9 N (DART implicit-spring bias, masqiller_tests/results/
                    # proposed_springload.patch). s_model: at the load the coupling used (its fidelity);
                    # s_model_trueW: at the true load (the physical prediction). Before: DP = k W_sum / 4 (mismatched).
                    Wn = (st['W_sum'] or WT) / 4
                    st['s_model'] = model_slip(soil, Wn, k * WT / 4)
                    st['s_model_trueW'] = model_slip(soil, WT / 4, k * WT / 4)
                    st['DP_model_sum_at_sim_slip'] = round(sum(w['DP'] for w in st['per_wheel'].values()), 3) \
                        if st['per_wheel'] else None
                    st['DP_applied'] = round(k * WT, 3)
                rows.append(st)
                print('dp', bed, k, {kk: st[kk] for kk in ('v', 'wr', 'slip', 's_model', 'W_sum') if kk in st}, flush=True)
            out[bed] = rows
        res['tests']['dp'] = out

    # ------------------------------------------------------------------ slope
    if 'slope' in TESTS:
        out = {}
        for bed in beds_slope:
            soil = bed_xy(bed)[3]
            rows = []
            for th in (5, 10, 15):
                x, y, sink, _ = bed_xy(bed, 1.0)
                rig.label = f'slope_{bed}_{th}'
                rig.place(x, y, sink, settle=1.5)
                t = math.radians(th)
                rig.wrench(fx=-WT * math.sin(t), fz=WT * (1 - math.cos(t)))
                rig.spin(3.0, vx=0.10)
                samp = []
                rig.spin(4.0, vx=0.10, sample=samp)
                rig.wrench()
                st = window_stats(samp)
                st['theta'] = th
                st['outcome'] = 'climb' if st['v'] > 0.02 and st['slip'] < 0.8 else ('slow' if st['v'] > 0.005 else 'stall')
                if soil is not None:
                    Wn = WT * math.cos(t) / 4
                    st['s_model'] = model_slip(soil, Wn, WT * math.sin(t) / 4)
                    st['model_outcome'] = 'stall' if st['s_model'] is None or st['s_model'] > 0.8 else 'climb'
                rows.append(st)
                print('slope', bed, th, {kk: st.get(kk) for kk in ('v', 'slip', 'outcome', 's_model', 'model_outcome')}, flush=True)
            out[bed] = rows
        res['tests']['slope'] = out

    # ------------------------------------------------------------------ strip (RQ2)
    if 'strip' in TESTS:
        rig.label = 'strip'
        rig.place(-4.10, 0.0, 0.0, settle=2.0)        # FL wheel (x + 0.14) just inside the strip (x >= -3.95)
        samp = []
        strip_s = float(os.environ.get('STRIP_S', '20'))
        rig.spin(strip_s, vx=0.15, sample=samp)
        segs = [window_stats(samp[i:i + 20]) for i in range(0, len(samp) - 19, 20)]
        a, b = samp[0], samp[-1]
        maxp = {c: max((s['soil'].get(c, {}).get('passes') or 1.0) for s in samp) for c in C}
        maxz = {c: max((s['soil'].get(c, {}).get('z_mm') or 0.0) for s in samp) for c in C}
        out = dict(progress_m=round(b['pose']['x'] - a['pose']['x'], 3), yaw_deg=round(math.degrees(b['pose']['yaw']), 2),
                   y_drift_m=round(b['pose']['y'] - a['pose']['y'], 3), segments=segs, max_passes=maxp, max_z_mm=maxz,
                   escaped=b['pose']['x'] + 0.14 > -1.0, escaped_all=b['pose']['x'] - 0.14 > -1.0, strip_s=strip_s)
        print('strip', {k: v for k, v in out.items() if k != 'segments'}, flush=True)
        res['tests']['strip'] = out

    rig.pub.publish(Twist())
    res['wall_s'] = round(time.time() - t_wall0, 1)
    with open(os.path.join(OUT, f'results_{TAG}.json'), 'w') as f:
        json.dump(res, f, indent=1)
    if rig.trace:
        with open(os.path.join(OUT, f'trace_{TAG}.csv'), 'w', newline='') as f:
            keys = sorted({k for r in rig.trace for k in r}, key=lambda k: (k not in ('t', 'label'), k))
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rig.trace)
    print('REPORT ' + json.dumps(dict(tag=TAG, done=list(res['tests']))), flush=True)
    # gz-transport keeps delivering pose/info on its own thread; letting the interpreter tear down protobuf while a
    # callback runs raises inside pybind11 -> std::terminate -> SIGABRT (rc 134, run D 2026-12-11). Results are
    # already on disk, so stop the subscription and leave without interpreter finalisation.
    try:
        rig.gz.unsubscribe(f'/world/{WORLD}/pose/info')
    except Exception:
        pass
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
