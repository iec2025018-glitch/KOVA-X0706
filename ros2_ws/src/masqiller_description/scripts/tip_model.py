"""Static tip-over model for masqiller from a URDF string (used by stability_guard.py at start-up).

Port of the A7-validated model (~/swerve_metrics/masqiller_tests/a7/cog.py; sim tilt test within 0.6 deg in 18/18
cases): FK over every link inertial (mimic joints applied when the URDF carries them, else from a second URDF),
suspension springs read from the URDF's <gazebo> springStiffness / springReference, or the explicit spring-damper
(JointPositionController p_gain / initial_position on the suspension joint, 11 Dec 2026) (uphill springs at free hang,
downhill springs sharing the load, clamped to the joint limits), contact on the wheel mid-plane (a real rounded tyre;
the conservative "springs, centre contact" column of A7). numpy only.

  m = TipModel(urdf_xml)                      # parse once
  m.tip_deg(width, lift, '+x' | '-x' | '+y' | '-y')   # static slope angle at tip-over, deg
  m.table(widths, lifts)                      # {edge: 2-D list [width][lift]} for interpolation
  m.mass, m.cog(width, lift)                  # total mass, CoG in base_footprint (z above the wheel-contact plane)
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
EDGES = ('+x', '-x', '+y', '-y')          # tip toward front, back, left, right
G = 9.81


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_R(a, q):
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def _vec(s, n=3):
    return [float(v) for v in (s or ' '.join(['0'] * n)).split()]


class TipModel:
    def __init__(self, urdf_xml, mimic_xml=None, wheel_radius=None):
        root = ET.fromstring(urdf_xml)
        self.joints, self.by_child = {}, {}
        for j in root.findall('joint'):
            o, a = j.find('origin'), j.find('axis')
            self.joints[j.get('name')] = dict(
                type=j.get('type'), parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                xyz=np.array(_vec(o.get('xyz') if o is not None else None)),
                R=_rpy(*_vec(o.get('rpy') if o is not None else None)),
                axis=_vec(a.get('xyz')) if a is not None else [1.0, 0.0, 0.0],
                lim=(float(j.find('limit').get('lower', '-1e9')), float(j.find('limit').get('upper', '1e9')))
                if j.find('limit') is not None else (-1e9, 1e9))
            self.by_child[j.find('child').get('link')] = j.get('name')
        self.links = {}
        for ln in root.findall('link'):
            i = ln.find('inertial')
            if i is None or i.find('mass') is None:
                continue
            o = i.find('origin')
            self.links[ln.get('name')] = (float(i.find('mass').get('value')), np.array(_vec(o.get('xyz') if o is not None else None)))
        self.mass = sum(m for m, _ in self.links.values())
        self.mimic = self._mimics(root)
        if not self.mimic and mimic_xml:
            self.mimic = self._mimics(ET.fromstring(mimic_xml))
        self.k, self.s_ref = {}, {}
        for gz in root.findall('gazebo'):
            ref = gz.get('reference', '')
            if ref.endswith('_suspension_joint') and gz.find('springStiffness') is not None:
                self.k[ref] = float(gz.find('springStiffness').text)
                self.s_ref[ref] = float(gz.find('springReference').text) if gz.find('springReference') is not None else 0.0
            # explicit spring-damper (spring-load audit 11 Dec 2026): a JointPositionController in force mode on the
            # suspension joint, p_gain = K, target = free position q_ref of the SPRUNG load. _s() takes the whole
            # corner load, so the unsprung mass below the joint (wheel + carrier) is moved into the reference:
            # K (s - s_ref) = load  <=>  K (s - q_ref) = load - m_u g
            for pl in gz.findall('plugin'):
                jn = (pl.findtext('joint_name') or '').strip()
                if not (jn.endswith('_suspension_joint') and 'JointPositionController' in (pl.get('name') or '')):
                    continue
                if (pl.findtext('use_velocity_commands') or 'false').strip().lower() == 'true':
                    continue
                k = float(pl.findtext('p_gain') or 0.0)
                if k <= 0.0:
                    continue
                self.k[jn] = k
                self.s_ref[jn] = float(pl.findtext('initial_position') or 0.0) - self._mass_below(root, jn) * G / k
        self.sprung = all(self.joints.get(f'{c}_suspension_joint', {}).get('type') == 'prismatic' and
                          f'{c}_suspension_joint' in self.k for c in CORNERS)
        if wheel_radius is None:
            wheel_radius = 0.040
            for ln in root.findall('link'):
                if ln.get('name') == 'front_left_wheel':
                    cyl = ln.find('collision/geometry/cylinder')
                    if cyl is not None:
                        wheel_radius = float(cyl.get('radius'))
        self.r_w = wheel_radius

    def _mass_below(self, root, joint):
        """mass (kg) of every link below `joint` (its child link and that link's subtree)"""
        kids = {}
        for j in root.findall('joint'):
            kids.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
        stack, m = [self.joints[joint]['child']] if joint in self.joints else [], 0.0
        while stack:
            ln = stack.pop()
            m += self.links.get(ln, (0.0, None))[0]
            stack += kids.get(ln, [])
        return m

    @staticmethod
    def _mimics(root):
        out = {}
        for j in root.findall('joint'):
            m = j.find('mimic')
            if m is not None:
                out[j.get('name')] = (m.get('joint'), float(m.get('multiplier', 1)), float(m.get('offset', 0)))
        return out

    # ------------------------------------------------------------------ kinematics
    def _q(self, w, h, s):
        q = {'width_left_joint': w, 'width_right_joint': w}
        for c in CORNERS:
            q[f'{c}_lift_joint'] = h
            q[f'{c}_suspension_joint'] = s[c]
        for _ in range(3):
            for n, (master, k, off) in self.mimic.items():
                if master in q:
                    q[n] = k * q[master] + off
        return q

    def _fk(self, q):
        T = {}

        def get(link):
            if link in T:
                return T[link]
            jn = self.by_child.get(link)
            if jn is None:
                T[link] = (np.eye(3), np.zeros(3))
                return T[link]
            j = self.joints[jn]
            Rp, pp = get(j['parent'])
            R, p = Rp @ j['R'], pp + Rp @ j['xyz']
            v = q.get(jn, 0.0)
            if j['type'] == 'prismatic':
                p = p + R @ (np.asarray(j['axis']) * v)
            elif j['type'] in ('revolute', 'continuous'):
                R = R @ _axis_R(j['axis'], v)
            T[link] = (R, p)
            return T[link]
        for ln in self.by_child:
            get(ln)
        return T

    def _cog(self, q):
        T = self._fk(q)
        s = np.zeros(3)
        for ln, (m, c) in self.links.items():
            if ln in T:
                R, p = T[ln]
                s += m * (p + R @ c)
        return s / self.mass, T

    def _s(self, c, load):
        jn = f'{c}_suspension_joint'
        if not self.sprung:
            return 0.0
        lo, hi = self.joints[jn]['lim']
        # the spring carries the whole corner load (A7: the sim robot sits exactly there on flat ground)
        return min(max(self.s_ref[jn] + load / self.k[jn], lo), hi)

    def _contacts(self, T, n):
        out = {}
        for c in CORNERS:
            R, p = T[f'{c}_wheel']
            a = R[:, 1]
            d = -(n - (n @ a) * a)
            d /= np.linalg.norm(d)
            out[c] = p + self.r_w * d
        return out

    def _static(self, w, h):
        s = {c: 0.0 for c in CORNERS}
        for _ in range(4):
            cg, T = self._cog(self._q(w, h, s))
            x = {c: T[f'{c}_wheel'][1] for c in CORNERS}
            a, b = x['front_left'][0], -x['rear_left'][0]
            yl, yr = x['front_left'][1], -x['front_right'][1]
            fx, fy = (cg[0] + b) / (a + b), (cg[1] + yr) / (yl + yr)
            W = self.mass * G
            loads = {'front_left': W * fx * fy, 'front_right': W * fx * (1 - fy),
                     'rear_left': W * (1 - fx) * fy, 'rear_right': W * (1 - fx) * (1 - fy)}
            s = {c: self._s(c, loads[c]) for c in CORNERS}
        return s, cg, T

    def cog(self, w, lift):
        """CoG (x, y, z above the flat-ground contact plane) at the static ride position."""
        s, cg, T = self._static(w, lift)
        P = self._contacts(T, np.array([0, 0, 1.0]))
        gz = float(np.mean([P[c][2] for c in CORNERS]))
        return np.array([cg[0], cg[1], cg[2] - gz])

    def tip_deg(self, w, lift, edge, iters=30):
        ax = {'-y': np.array([0, -1, 0.]), '+y': np.array([0, 1, 0.]),
              '+x': np.array([1, 0, 0.]), '-x': np.array([-1, 0, 0.])}[edge]
        s0, _, _ = self._static(w, lift)
        down = [c for c in CORNERS if {'-y': 'right', '+y': 'left', '+x': 'front', '-x': 'rear'}[edge] in c]
        up = [c for c in CORNERS if c not in down]
        th = math.radians(40.0)
        for _ in range(iters):
            if self.sprung:
                W = self.mass * G * math.cos(th)
                cg, T = self._cog(self._q(w, lift, s0))
                pa, pb = (T[f'{c}_wheel'][1] for c in down)
                e = pb - pa
                t = float(np.clip(((cg - pa) @ e) / (e @ e), 0, 1))
                s = {down[0]: self._s(down[0], W * (1 - t)), down[1]: self._s(down[1], W * t)}
                s.update({c: self._s(c, 0.0) for c in up})
            else:
                s = dict(s0)
            cg, T = self._cog(self._q(w, lift, s))
            n = np.array([0, 0, 1.0])
            for _ in range(6):          # ground plane through the 4 contacts (least squares)
                P = self._contacts(T, n)
                pts = np.array([P[c] for c in CORNERS])
                coef, *_ = np.linalg.lstsq(np.c_[pts[:, 0], pts[:, 1], np.ones(4)], pts[:, 2], rcond=None)
                n = np.array([-coef[0], -coef[1], 1.0])
                n /= np.linalg.norm(n)
            P = self._contacts(T, n)
            rel = cg - 0.5 * (P[down[0]] + P[down[1]])
            hgt = rel @ n
            dd = ax - (ax @ n) * n
            dd /= np.linalg.norm(dd)
            th_new = math.atan2(-((rel - hgt * n) @ dd), hgt)
            if abs(th_new - th) < 1e-7:
                th = th_new
                break
            th = th_new
        return math.degrees(th)

    def table(self, widths, lifts):
        return {e: [[self.tip_deg(w, h, e) for h in lifts] for w in widths] for e in EDGES}


def bilinear(widths, lifts, grid, w, h):
    """grid[i][j] at (widths[i], lifts[j]); clamps outside the grid."""
    def locate(xs, x):
        if x <= xs[0]:
            return 0, 0.0
        for i in range(1, len(xs)):
            if x <= xs[i]:
                return i - 1, (x - xs[i - 1]) / (xs[i] - xs[i - 1])
        return len(xs) - 2, 1.0
    i, fw = locate(widths, w)
    j, fh = locate(lifts, h)
    a = grid[i][j] * (1 - fh) + grid[i][j + 1] * fh
    b = grid[i + 1][j] * (1 - fh) + grid[i + 1][j + 1] * fh
    return a * (1 - fw) + b * fw
