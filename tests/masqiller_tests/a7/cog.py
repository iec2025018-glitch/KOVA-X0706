"""A1/A7: whole-robot CoG, contact polygon and analytic tip/slide angles for masqiller (own FK over the URDF).

Mimic joints are applied from the base URDF (multiplier * master + offset); link inertials from the resolved sim
URDF (identical to the base URDF, checked). Ground: wheel contact plane.  Frames: x fwd, y left, z up.
"""
import json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np

HOME = os.path.expanduser('~')
BASE = f'{HOME}/ros2_ws/src/masqiller_description/urdf/masqiller.urdf'
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'masqiller_sim_sprung.urdf')   # copy of the resolved sim URDF (sprung, cascade)
R_W, HALF_W = 0.040, 0.015           # wheel radius, half the 30 mm cylinder width
K_SPRING, G = 1910.0, 9.81
SIM_CAL = True
CORNERS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def rpy2R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def axis_R(a, q):
    a = np.asarray(a, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


class Robot:
    def __init__(self, urdf=SIM, mimic_src=BASE):
        r = ET.parse(urdf).getroot()
        self.joints, self.child_of = {}, {}
        for j in r.findall('joint'):
            o = j.find('origin'); a = j.find('axis')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            self.joints[j.get('name')] = dict(type=j.get('type'), parent=j.find('parent').get('link'),
                                              child=j.find('child').get('link'), xyz=np.array(xyz), R=rpy2R(*rpy),
                                              axis=[float(v) for v in a.get('xyz').split()] if a is not None else [1, 0, 0])
        self.links = {}
        for l in r.findall('link'):
            i = l.find('inertial')
            if i is None: continue
            o = i.find('origin')
            self.links[l.get('name')] = (float(i.find('mass').get('value')),
                                         np.array([float(v) for v in o.get('xyz', '0 0 0').split()]))
        self.mimic = {}
        for j in ET.parse(mimic_src).getroot().findall('joint'):
            m = j.find('mimic')
            if m is not None:
                self.mimic[j.get('name')] = (m.get('joint'), float(m.get('multiplier', 1)), float(m.get('offset', 0)))
        self.by_child = {j['child']: n for n, j in self.joints.items()}
        self.mass = sum(m for m, _ in self.links.values())

    def q_full(self, q):
        q = dict(q)
        for _ in range(3):
            for n, (master, k, off) in self.mimic.items():
                if master in q: q[n] = k * q[master] + off
        return q

    def fk(self, q, apply_mimic=True):
        """link name -> (R, p) in base_footprint."""
        q = self.q_full(q) if apply_mimic else dict(q); T = {'base_footprint': (np.eye(3), np.zeros(3))}
        def get(link):
            if link in T: return T[link]
            jn = self.by_child[link]; j = self.joints[jn]; Rp, pp = get(j['parent'])
            R, p = Rp @ j['R'], pp + Rp @ j['xyz']
            v = q.get(jn, 0.0)
            if j['type'] == 'prismatic': p = p + R @ (np.asarray(j['axis']) * v)
            elif j['type'] in ('revolute', 'continuous'): R = R @ axis_R(j['axis'], v)
            T[link] = (R, p); return T[link]
        for l in list(self.by_child): get(l)
        return T

    def cog(self, q):
        T = self.fk(q); s = np.zeros(3)
        for l, (m, c) in self.links.items():
            R, p = T[l]; s += m * (p + R @ c)
        return s / self.mass, T


def config_q(w, h, s, steer=0.0):
    """w: arm travel per side, h: lift, s: dict corner -> suspension position (m), steer: all modules (rad)."""
    q = {'width_left_joint': w, 'width_right_joint': w}
    q.update({f'{c}_steer_joint': steer for c in CORNERS})
    q.update({f'{c}_lift_joint': h for c in CORNERS})
    q.update({f'{c}_suspension_joint': s[c] for c in CORNERS})
    # right-side stages follow width_right_joint in sim (same command): mimic table uses width_left_joint, equal here
    return q


def unsprung(rb, c):
    return sum(rb.links[l][0] for l in (f'{c}_wheel_carrier', f'{c}_wheel'))


def s_static(rb, load_N, c, cos_t=1.0):
    """suspension position for a wheel normal load (N): spring force = N - unsprung weight."""
    # SIM_CAL: the gz/DART robot sits at s = 0.0 mm on flat ground (measured), i.e. its spring alone carries the
    # full corner load; the physical expectation (spring carries load minus unsprung weight) gives -2.8 mm.
    sp = load_N - (0.0 if SIM_CAL else unsprung(rb, c) * G * cos_t)
    return min(max(-0.0192053 + sp / K_SPRING, -0.025), 0.0095)


def static_state(rb, w, h):
    """flat-ground static: wheel loads from CoG position (iterate once for s)."""
    s = {c: 0.0 for c in CORNERS}
    for _ in range(4):
        cg, T = rb.cog(config_q(w, h, s))
        x = {c: T[f'{c}_wheel'][1] for c in CORNERS}
        a = x['front_left'][0]; b = -x['rear_left'][0]; yl = x['front_left'][1]; yr = -x['front_right'][1]
        fx = (cg[0] + b) / (a + b); fy = (cg[1] + yr) / (yl + yr)
        W = rb.mass * G
        loads = {'front_left': W*fx*fy, 'front_right': W*fx*(1-fy), 'rear_left': W*(1-fx)*fy, 'rear_right': W*(1-fx)*(1-fy)}
        s = {c: s_static(rb, loads[c], c) for c in CORNERS}
    return s, loads, cg, T


def contacts(T, n_body, width=True, bias=None):
    """lowest wheel point per corner along -n (n: plane normal in body frame). Cylinder (axis = wheel y), or a disc.
    bias: tip direction; breaks the tie between the two rim edges of a level wheel (the body leans that way)."""
    out = {}
    nb = n_body if bias is None else (n_body - 1e-4 * bias) / np.linalg.norm(n_body - 1e-4 * bias)
    for c in CORNERS:
        R, p = T[f'{c}_wheel']; a = R[:, 1]
        d = -(n_body - (n_body @ a) * a); d /= np.linalg.norm(d)
        cands = [p + R_W * d + e * a for e in ((-HALF_W, HALF_W) if width else (0.0,))]
        out[c] = min(cands, key=lambda v: v @ nb)
    return out


def tip_angle(rb, w, h, direction, sprung=True, width=True, lip=0.0, iters=30, steer=0.0):
    """Static tip angle (deg) for gravity tilting toward `direction` in body xy ('-y' roll right, '+y', '+x', '-x').
    sprung: uphill wheels unloaded (spring at free hang), downhill share the load; else s stays at flat static.
    width: 30 mm flat cylinder (contact at its edge once tilted); else contact on the wheel mid-plane.
    lip: pivot raised by `lip` m (sim lateral stop block), roll only."""
    ax = {'-y': np.array([0, -1, 0.]), '+y': np.array([0, 1, 0.]), '+x': np.array([1, 0, 0.]), '-x': np.array([-1, 0, 0.])}[direction]
    s0, _, _, _ = static_state(rb, w, h)
    th = math.radians(40); phi = 0.0
    down = [c for c in CORNERS if (('right' in c) if direction == '-y' else ('left' in c) if direction == '+y'
                                   else ('front' in c) if direction == '+x' else ('rear' in c))]
    up = [c for c in CORNERS if c not in down]
    for _ in range(iters):
        if sprung:
            W = rb.mass * G * math.cos(th)
            # downhill pair: share split by the CoG position along the edge
            cg, T = rb.cog(config_q(w, h, s0))
            pa, pb = (T[f'{c}_wheel'][1] for c in down)
            e = pb - pa; t = np.clip(((cg - pa) @ e) / (e @ e), 0, 1)
            loads = {down[0]: W * (1 - t), down[1]: W * t}
            s = {c: s_static(rb, loads[c], c, math.cos(th)) for c in down}
            s.update({c: s_static(rb, 0.0, c, math.cos(th)) for c in up})
        else:
            s = dict(s0)
        q = config_q(w, h, s, steer)
        cg, T = rb.cog(q)
        # body attitude relative to the plane: solve the plane normal so that all 4 contact points are coplanar
        # (least squares; exact for 3 of them) -> rotate about the tilt axis by phi
        n = np.array([0, 0, 1.0])
        for _ in range(8):
            P = contacts(T, n, width)
            pts = np.array([P[c] for c in CORNERS])
            A = np.c_[pts[:, 0], pts[:, 1], np.ones(4)]
            coef, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
            n = np.array([-coef[0], -coef[1], 1.0]); n /= np.linalg.norm(n)
        P = contacts(T, n, width, bias=ax)
        piv = 0.5 * (P[down[0]] + P[down[1]])
        if lip: piv = piv + lip * n
        rel = cg - piv
        hgt = rel @ n
        horiz = rel - hgt * n
        # downhill direction in the plane = component of ax in the plane
        dd = ax - (ax @ n) * n; dd /= np.linalg.norm(dd)
        dist = -(horiz @ dd)             # CoG is uphill of the pivot by `dist`
        th_new = math.atan2(dist, hgt)
        if abs(th_new - th) < 1e-7: th = th_new; break
        th = th_new
    phi = math.degrees(math.acos(max(-1, min(1, n[2]))))
    return math.degrees(th), dict(s_mm={c: round(1e3 * s[c], 2) for c in CORNERS}, d=dist, h=hgt, body_vs_plane_deg=phi)


def main():
    rb = Robot()
    rb_base = Robot(BASE)
    print(f'mass sim urdf {rb.mass:.3f} kg, base urdf {rb_base.mass:.3f} kg')
    widths, heights = [-0.12, 0.0, 0.108], [0.0, 0.04, 0.08]
    rows = []
    for w in widths:
        for h in heights:
            s0, loads, cg, T = static_state(rb, w, h)
            sbar = np.mean(list(s0.values()))
            P = contacts(T, np.array([0, 0, 1.0]), width=False)
            gz = np.mean([P[c][2] for c in CORNERS])         # ground z in base_footprint frame
            cgb, _ = rb_base.cog(config_q(w, h, s0))
            cg_rigid, _ = rb.cog(config_q(w, h, {c: 0.0 for c in CORNERS}))
            poly = {c: [round(P[c][0], 4), round(P[c][1], 4)] for c in CORNERS}
            xf, xr = P['front_left'][0], P['rear_left'][0]; yl, yr = P['front_left'][1], P['front_right'][1]
            hz = cg[2] - gz
            ana = {}
            for dname, dirn in (('roll_right', '-y'), ('roll_left', '+y'), ('pitch_fwd', '+x'), ('pitch_back', '-x')):
                ana[dname] = {
                    'rigid_centre': tip_angle(rb, w, h, dirn, sprung=False, width=False)[0],   # textbook: polygon + CoG
                    'rigid_edge': tip_angle(rb, w, h, dirn, sprung=False, width=True)[0],
                    'sprung_centre': tip_angle(rb, w, h, dirn, sprung=True, width=False)[0],
                    'sprung_edge': tip_angle(rb, w, h, dirn, sprung=True, width=True)[0],
                }
                tq = tip_angle(rb, w, h, dirn, sprung=True, width=True)[1]
                ana[dname]['sprung_edge_detail'] = tq
                if dirn in ('+x', '-x'):   # sim pitch test: modules steered 90 deg so friction (not the brake) holds
                    ana[dname]['sprung_edge_steer90'] = tip_angle(rb, w, h, dirn, sprung=True, width=True, steer=math.pi / 2)[0]
                    ana[dname]['rigid_edge_steer90'] = tip_angle(rb, w, h, dirn, sprung=False, width=True, steer=math.pi / 2)[0]
                if dirn in ('-y', '+y'):
                    ana[dname]['sprung_edge_lip3mm'] = tip_angle(rb, w, h, dirn, sprung=True, width=True, lip=0.003)[0]
            d_side_r = cg[1] - yr; d_side_l = yl - cg[1]; d_f = xf - cg[0]; d_r = cg[0] - xr
            row = dict(width_offset=w, ride_height=h, track_m=round(yl - yr, 4), wheelbase_m=round(xf - xr, 4),
                       susp_static_mm=round(1e3 * sbar, 2),
                       cog_base_footprint=[round(v, 5) for v in cg],
                       cog_x=round(cg[0], 4), cog_y=round(cg[1], 4), cog_z_above_ground=round(hz, 4),
                       cog_z_rigid_s0=round(cg_rigid[2] - (0.04 - h - R_W) - 0.0, 4),
                       cog_base_urdf_diff_mm=round(1e3 * float(np.linalg.norm(cgb - cg)), 3),
                       contact_polygon=poly, wheel_loads_N={c: round(v, 2) for c, v in loads.items()},
                       d_roll_right=round(d_side_r, 4), d_roll_left=round(d_side_l, 4), d_pitch_fwd=round(d_f, 4), d_pitch_back=round(d_r, 4),
                       textbook={'roll_right': math.degrees(math.atan2(d_side_r, hz)), 'roll_left': math.degrees(math.atan2(d_side_l, hz)),
                                 'pitch_fwd': math.degrees(math.atan2(d_f, hz)), 'pitch_back': math.degrees(math.atan2(d_r, hz))},
                       analytic=ana, slide_deg_mu1=45.0)
            rows.append(row)
    json.dump(dict(mass=rb.mass, rows=rows), open(os.path.join(os.path.dirname(__file__), 'cog_analytic.json'), 'w'), indent=1)
    print(f"{'w':>6} {'h':>5} {'track':>6} {'x':>7} {'y':>7} {'z':>6} | roll_R: tb  rE  sC  sE  sElip | pitch_F: tb rE sE | pitch_B tb sE")
    for r in rows:
        a = r['analytic']
        print(f"{r['width_offset']:6.3f} {r['ride_height']:5.2f} {r['track_m']:6.3f} {r['cog_x']:7.4f} {r['cog_y']:7.4f} {r['cog_z_above_ground']:6.4f} | "
              f"{r['textbook']['roll_right']:5.1f} {a['roll_right']['rigid_edge']:5.1f} {a['roll_right']['sprung_centre']:5.1f} {a['roll_right']['sprung_edge']:5.1f} {a['roll_right']['sprung_edge_lip3mm']:5.1f} | "
              f"{r['textbook']['pitch_fwd']:5.1f} {a['pitch_fwd']['rigid_edge']:5.1f} {a['pitch_fwd']['sprung_edge']:5.1f} | {r['textbook']['pitch_back']:5.1f} {a['pitch_back']['sprung_edge']:5.1f} | st90 F {a['pitch_fwd']['sprung_edge_steer90']:5.1f} {a['pitch_fwd']['rigid_edge_steer90']:5.1f}  s0={r['susp_static_mm']} basediff={r['cog_base_urdf_diff_mm']}mm")


if __name__ == '__main__':
    main()
