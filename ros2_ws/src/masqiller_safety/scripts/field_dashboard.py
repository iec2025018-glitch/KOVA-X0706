#!/usr/bin/env python3
"""Field dashboard status aggregator for masqiller: one place for the operator view, in RViz2 now and Foxglove later.

Reads (all optional; missing sources are shown as "no data"):
  /stability/margin_deg, /stability/state        stability_guard.py (Float64 deg, String)
  /terrain/wheel_states                           terrain_proprioception.py (String JSON: per wheel state / slip)
  /battery_state                                  sensor_msgs/BatteryState (sim: motor_model.py)
  /safety/state                                   safety_supervisor.py (String JSON)
  /perception/mu_grid, /elevation_map/height      nav_msgs/OccupancyGrid (only their age / size is summarised)
  /joint_states                                   track width, to place the wheel discs
Publishes:
  /dashboard/markers    visualization_msgs/MarkerArray (frame base_link, 5 Hz): wheel discs coloured by state
                        (OK green, SLIPPING yellow, STUCK red, BLOCKED orange, HANGING magenta, no data grey),
                        stability-margin gauge, battery bar, safety banner, map / input status text
  /dashboard/status     std_msgs/String JSON (2 Hz) - the same content, for Foxglove's Raw Messages / Indicator panels
  /diagnostics          diagnostic_msgs/DiagnosticArray (2 Hz), names "masqiller_dashboard: ..."
  typed copies for Foxglove panels (Indicator / Gauge / Plot need typed fields, not JSON), 2 Hz:
    /dashboard/wheel_codes   std_msgs/Int8MultiArray FL FR RL RR: -1 no data, 0 OK, 1 SLIPPING, 2 STUCK, 3 HANGING,
                             4 BLOCKED
    /dashboard/safety_code   std_msgs/Int8: -1 no data, 0 OK, 1 IDLE, 2 WARN, 3 LIMITED, 4 STOPPED, 5 FAULT, 6 ESTOP
    /dashboard/battery       sensor_msgs/BatteryState (voltage, current, percentage 0..1; from /battery_state or the
                             safety node's board voltage)
  interactive markers   server "dashboard_buttons": red E-STOP and green RESET buttons (click in RViz2 with the
                        Interact tool) -> /estop true, /safety/reset
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, ColorRGBA, Empty, Float64, Int8, Int8MultiArray, String
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker, MarkerArray

try:
    from interactive_markers import InteractiveMarkerServer
except ImportError:          # interactive_markers not installed: no RViz buttons, everything else works
    InteractiveMarkerServer = None

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SIGNS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
WHEEL_COLOR = {'OK': (0.1, 0.8, 0.2), 'SLIPPING': (1.0, 0.85, 0.0), 'STUCK': (0.9, 0.1, 0.1),
               'BLOCKED': (1.0, 0.45, 0.0), 'HANGING': (0.85, 0.1, 0.85), None: (0.5, 0.5, 0.5)}
SAFETY_COLOR = {'OK': (0.1, 0.8, 0.2), 'IDLE': (0.4, 0.7, 1.0), 'WARN': (1.0, 0.85, 0.0), 'LIMITED': (1.0, 0.55, 0.0),
                'STOPPED': (0.9, 0.1, 0.1), 'FAULT': (0.9, 0.1, 0.1), 'ESTOP': (0.9, 0.0, 0.0), None: (0.5, 0.5, 0.5)}
OK, WARN, ERROR, STALE = 0, 1, 2, 3
WHEEL_CODE = {'OK': 0, 'SLIPPING': 1, 'STUCK': 2, 'HANGING': 3, 'BLOCKED': 4}
SAFETY_CODE = {'OK': 0, 'IDLE': 1, 'WARN': 2, 'LIMITED': 3, 'STOPPED': 4, 'FAULT': 5, 'ESTOP': 6}


def rgba(c, a=1.0):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(a))


class FieldDashboard(Node):
    def __init__(self):
        super().__init__('field_dashboard')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.frame = P('frame', 'base_link')
        self.hx = P('half_wheelbase', 0.1403)
        self.hy0 = P('half_track_home', 0.238)
        self.warn_deg = P('margin_warn_deg', 15.0)       # same as stability_guard warn_deg / stop_deg
        self.stop_deg = P('margin_stop_deg', 5.0)
        self.gauge_full_deg = P('margin_full_scale_deg', 45.0)
        self.stale_s = P('stale_s', 2.0)
        self.v_empty = P('battery_empty_v_cell', 3.3)     # bar fallback when no SoC: 3.3 .. 4.2 V/cell
        self.v_full = P('battery_full_v_cell', 4.2)
        self.buttons = P('buttons', True)
        self.d = dict(margin=None, stab_state=None, wheels=None, battery=None, safety=None, width=(0.0, 0.0))
        self.t = {}                                       # last receipt time per source
        self.grid_info = {}
        self.create_subscription(Float64, '/stability/margin_deg', lambda m: self.got('margin', m.data), 10)
        self.create_subscription(String, '/stability/state', lambda m: self.got('stab_state', m.data), 10)
        self.create_subscription(String, '/terrain/wheel_states', self.on_wheels, 10)
        self.create_subscription(BatteryState, '/battery_state', self.on_battery, 10)
        self.create_subscription(String, '/safety/state', self.on_safety, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        for key, topic in (('mu_grid', '/perception/mu_grid'), ('elevation', '/elevation_map/height')):
            self.create_subscription(OccupancyGrid, topic, lambda m, k=key: self.on_grid(k, m), 2)
        self.pub_m = self.create_publisher(MarkerArray, '/dashboard/markers', 5)
        self.pub_s = self.create_publisher(String, '/dashboard/status', 5)
        self.pub_d = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.pub_wc = self.create_publisher(Int8MultiArray, '/dashboard/wheel_codes', 5)
        self.pub_sc = self.create_publisher(Int8, '/dashboard/safety_code', 5)
        self.pub_b = self.create_publisher(BatteryState, '/dashboard/battery', 5)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_estop = self.create_publisher(Bool, '/estop', rel)
        self.pub_reset = self.create_publisher(Empty, '/safety/reset', rel)
        self.server = None
        if self.buttons and InteractiveMarkerServer is not None:
            self.server = InteractiveMarkerServer(self, 'dashboard_buttons')
            self.add_button('estop', 'E-STOP', (0.9, 0.0, 0.0), (-0.42, 0.22, 0.12), self.on_estop_click)
            self.add_button('reset', 'RESET', (0.1, 0.7, 0.2), (-0.42, -0.22, 0.12), self.on_reset_click)
            self.server.applyChanges()
        self.k = 0
        self.create_timer(0.2, self.tick)
        self.get_logger().info('field dashboard: /dashboard/markers, /dashboard/status, /diagnostics'
                               + (', RViz buttons on dashboard_buttons' if self.server else ''))

    # ---------------------------------------------------------------- inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def got(self, key, val):
        self.d[key] = val
        self.t[key] = self.now()

    def fresh(self, key):
        return key in self.t and self.now() - self.t[key] < self.stale_s

    def on_wheels(self, m):
        try:
            self.got('wheels', json.loads(m.data))
        except ValueError:
            pass

    def on_battery(self, m):
        self.got('battery', dict(v=m.voltage, i=m.current, pct=m.percentage,
                                 cells=len(m.cell_voltage) or 3, cut=m.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_DEAD))

    def on_safety(self, m):
        try:
            self.got('safety', json.loads(m.data))
        except ValueError:
            pass

    def on_js(self, m):
        if 'width_left_joint' in m.name:
            wl = m.position[m.name.index('width_left_joint')]
            wr = m.position[m.name.index('width_right_joint')] if 'width_right_joint' in m.name else wl
            self.d['width'] = (wl, wr)

    def on_grid(self, key, m):
        self.grid_info[key] = dict(w=m.info.width, h=m.info.height, res=round(m.info.resolution, 3),
                                   frame=m.header.frame_id)
        self.t[key] = self.now()

    # ---------------------------------------------------------------- buttons
    def add_button(self, name, text, color, xyz, cb):
        im = InteractiveMarker()
        im.header.frame_id = self.frame
        im.name = name
        im.description = text
        im.scale = 0.2
        im.pose.position.x, im.pose.position.y, im.pose.position.z = xyz
        box = Marker(type=Marker.CUBE, color=rgba(color, 0.9))
        box.scale.x, box.scale.y, box.scale.z = 0.10, 0.16, 0.05
        ctl = InteractiveMarkerControl(interaction_mode=InteractiveMarkerControl.BUTTON, always_visible=True,
                                       name=name + '_button')
        ctl.markers.append(box)
        im.controls.append(ctl)
        self.server.insert(im, feedback_callback=cb)

    def on_estop_click(self, fb):
        if fb.event_type == fb.BUTTON_CLICK:
            self.pub_estop.publish(Bool(data=True))
            self.get_logger().warning('E-STOP pressed on the dashboard')

    def on_reset_click(self, fb):
        if fb.event_type == fb.BUTTON_CLICK:
            self.pub_reset.publish(Empty())
            self.get_logger().info('reset requested from the dashboard')

    # ---------------------------------------------------------------- summary
    def summary(self):
        s = {}
        # stability
        if self.fresh('margin'):
            mg = float(self.d['margin'])
            lvl = OK if mg >= self.warn_deg else WARN if mg >= self.stop_deg else ERROR
            s['stability'] = dict(level=lvl, margin_deg=round(mg, 2), guard=self.d['stab_state'] if self.fresh('stab_state') else None)
        else:
            s['stability'] = dict(level=STALE, margin_deg=None, guard=None)
        # wheels
        ws = self.d['wheels'] if self.fresh('wheels') else None
        wheels = []
        for k, c in enumerate(CORNERS):
            w = next((x for x in (ws or {}).get('wheels', []) if x.get('name') == c), None)
            wheels.append(dict(name=c, state=w.get('state') if w else None, slip=w.get('slip') if w else None))
        bad = [w for w in wheels if w['state'] not in (None, 'OK')]
        s['wheels'] = dict(level=STALE if ws is None else ERROR if any(w['state'] in ('STUCK', 'BLOCKED', 'HANGING') for w in bad)
                           else WARN if bad else OK, wheels=wheels, stuck=bool(ws.get('stuck')) if ws else None)
        # battery: BatteryState first, else the safety node's view (real robot: board vbat)
        sf = self.d['safety'] if self.fresh('safety') else None
        b = self.d['battery'] if self.fresh('battery') else None
        bat = dict(v=None, pct=None, current_a=None, stage=None, v_cell_filtered=None)
        if b is not None:
            bat.update(v=round(b['v'], 3), current_a=round(-b['i'], 3) if math.isfinite(b['i']) else None,
                       pct=round(100 * b['pct'], 1) if math.isfinite(b['pct']) else None)
            if bat['pct'] is None:
                bat['pct'] = round(100 * min(max((b['v'] / b['cells'] - self.v_empty) / (self.v_full - self.v_empty), 0), 1), 1)
        if sf:
            sb = sf.get('battery', {})
            bat['stage'] = sb.get('stage')
            bat['v_cell_filtered'] = sb.get('v_cell_filtered')
            if bat['v'] is None and sb.get('v') is not None:
                bat.update(v=sb['v'], current_a=sb.get('i'))
                vc = sb.get('v_cell_filtered') or sb.get('v_cell')
                if vc:
                    bat['pct'] = round(100 * min(max((vc - self.v_empty) / (self.v_full - self.v_empty), 0), 1), 1)
        bat['level'] = STALE if bat['v'] is None else {'stop': ERROR, 'limit': WARN, 'warn': WARN}.get(bat['stage'], OK)
        s['battery'] = bat
        # safety
        if sf:
            s['safety'] = dict(level={0: OK, 1: WARN, 2: ERROR}.get(sf.get('level'), WARN), state=sf.get('state'),
                               reasons=sf.get('reasons', []), speed_scale=sf.get('speed_scale'),
                               hard_stop=sf.get('hard_stop'), estop=sf.get('estop', {}).get('latched'))
        else:
            s['safety'] = dict(level=STALE, state=None, reasons=[], speed_scale=None, hard_stop=None, estop=None)
        # maps
        maps = {}
        for key in ('mu_grid', 'elevation'):
            age = self.now() - self.t[key] if key in self.t else None
            maps[key] = dict(age_s=round(age, 1) if age is not None else None, **self.grid_info.get(key, {}))
        s['maps'] = dict(level=OK if all(m['age_s'] is not None and m['age_s'] < 10 for m in maps.values()) else WARN,
                         **maps)
        return s

    # ---------------------------------------------------------------- markers
    def marker(self, ns, mid, mtype, xyz, scale, color, alpha=1.0, text=''):
        m = Marker(ns=ns, id=mid, type=mtype, action=Marker.ADD, text=text, frame_locked=True)
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(v) for v in xyz]
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = [float(v) for v in scale]
        m.color = rgba(color, alpha)
        m.lifetime.sec = 2
        return m

    def bar(self, out, ns, y, frac, color, label):
        L, x0 = 0.5, -0.25
        frac = min(max(frac, 0.0), 1.0)
        out.append(self.marker(ns, 0, Marker.CUBE, (0.0, y, 0.02), (L, 0.05, 0.02), (0.25, 0.25, 0.25), 0.6))
        if frac > 0:
            out.append(self.marker(ns, 1, Marker.CUBE, (x0 + L * frac / 2, y, 0.035), (L * frac, 0.05, 0.03), color))
        else:
            out.append(Marker(ns=ns, id=1, action=Marker.DELETE))
        out.append(self.marker(ns, 2, Marker.TEXT_VIEW_FACING, (0.0, y, 0.10), (0, 0, 0.045), (1, 1, 1), 1.0, label))

    def markers(self, s):
        out = []
        wl, wr = self.d['width']
        for k, (sx, sy) in enumerate(SIGNS):
            w = s['wheels']['wheels'][k]
            x, y = sx * self.hx, sy * (self.hy0 + (wl if sy > 0 else wr))
            col = WHEEL_COLOR.get(w['state'], WHEEL_COLOR[None])
            out.append(self.marker('wheel_state', k, Marker.CYLINDER, (x, y, 0.005), (0.13, 0.13, 0.01), col, 0.9))
            label = (w['state'] or 'no data') + (f"\nslip {w['slip']:+.2f}" if w['slip'] is not None else '')
            out.append(self.marker('wheel_text', k, Marker.TEXT_VIEW_FACING, (x, y, 0.16), (0, 0, 0.035), col, 1.0, label))
        st = s['stability']
        mg = st['margin_deg']
        col = (0.5, 0.5, 0.5) if mg is None else (0.1, 0.8, 0.2) if mg >= self.warn_deg else \
            (1.0, 0.75, 0.0) if mg >= self.stop_deg else (0.9, 0.1, 0.1)
        self.bar(out, 'stability_gauge', 0.62, 0.0 if mg is None else mg / self.gauge_full_deg, col,
                 'stability: no data' if mg is None else f"stability margin {mg:.1f} deg ({st['guard'] or '-'})")
        # threshold ticks on the gauge
        for i, th in enumerate((self.stop_deg, self.warn_deg)):
            out.append(self.marker('stability_gauge', 10 + i, Marker.CUBE,
                                   (-0.25 + 0.5 * min(th / self.gauge_full_deg, 1), 0.62, 0.04), (0.006, 0.07, 0.05),
                                   (1, 1, 1), 0.9))
        b = s['battery']
        bcol = {ERROR: (0.9, 0.1, 0.1), WARN: (1.0, 0.65, 0.0), OK: (0.1, 0.8, 0.2)}.get(b['level'], (0.5, 0.5, 0.5))
        blabel = 'battery: no data' if b['v'] is None else \
            f"battery {b['v']:.2f} V  {b['pct'] if b['pct'] is not None else '?'} %  " \
            f"{b['current_a'] if b['current_a'] is not None else '?'} A  [{b['stage'] or '-'}]"
        self.bar(out, 'battery_bar', 0.80, (b['pct'] or 0) / 100.0, bcol, blabel)
        sf = s['safety']
        scol = SAFETY_COLOR.get(sf['state'], SAFETY_COLOR[None])
        out.append(self.marker('safety', 0, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.50), (0, 0, 0.09), scol, 1.0,
                               'SAFETY ' + (sf['state'] or 'no data')
                               + (f"  x{sf['speed_scale']:.2f}" if sf['speed_scale'] not in (None, 1.0) else '')))
        out.append(self.marker('safety', 1, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.42), (0, 0, 0.04), scol, 1.0,
                               '\n'.join(sf['reasons'][:4])))
        mp = s['maps']
        txt = '  '.join(f"{k}: {'no data' if v['age_s'] is None else str(v['age_s']) + ' s ago'}"
                        for k, v in mp.items() if isinstance(v, dict))
        out.append(self.marker('maps', 0, Marker.TEXT_VIEW_FACING, (0.0, -0.62, 0.08), (0, 0, 0.04), (0.8, 0.8, 1.0), 1.0, txt))
        return MarkerArray(markers=out)

    def diag(self, s):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        names = dict(stability='stability margin', wheels='wheel states', battery='battery', safety='safety', maps='maps')
        for key, name in names.items():
            v = s[key]
            msg = {'stability': lambda: 'no data' if v['margin_deg'] is None else f"{v['margin_deg']} deg ({v['guard']})",
                   'wheels': lambda: ', '.join(f"{w['name']} {w['state'] or '?'}" for w in v['wheels']),
                   'battery': lambda: 'no data' if v['v'] is None else f"{v['v']} V {v['pct']} % {v['current_a']} A ({v['stage']})",
                   'safety': lambda: (v['state'] or 'no data') + (': ' + '; '.join(v['reasons']) if v['reasons'] else ''),
                   'maps': lambda: ', '.join(f"{k} {m['age_s']} s" for k, m in v.items() if isinstance(m, dict))}[key]()
            st = DiagnosticStatus(name=f'masqiller_dashboard: {name}', hardware_id='masqiller', message=msg)
            st.level = bytes([v['level']])
            flat = {}
            for k2, v2 in v.items():
                if k2 == 'level':
                    continue
                flat[k2] = json.dumps(v2) if isinstance(v2, (list, dict)) else v2
            st.values = [KeyValue(key=str(k2), value=str(v2)) for k2, v2 in flat.items()]
            arr.status.append(st)
        return arr

    def tick(self):
        s = self.summary()
        self.pub_m.publish(self.markers(s))
        self.k += 1
        if self.k % 2 == 0:
            self.pub_s.publish(String(data=json.dumps(s)))
            self.pub_d.publish(self.diag(s))
            self.pub_wc.publish(Int8MultiArray(data=[WHEEL_CODE.get(w['state'], -1) for w in s['wheels']['wheels']]))
            self.pub_sc.publish(Int8(data=SAFETY_CODE.get(s['safety']['state'], -1)))
            b = s['battery']
            bs = BatteryState(voltage=float(b['v']) if b['v'] is not None else float('nan'),
                              current=-float(b['current_a']) if b['current_a'] is not None else float('nan'),
                              percentage=float(b['pct']) / 100.0 if b['pct'] is not None else float('nan'),
                              present=b['v'] is not None)
            bs.header.stamp = self.get_clock().now().to_msg()
            bs.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            self.pub_b.publish(bs)


def main():
    rclpy.init()
    n = FieldDashboard()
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
