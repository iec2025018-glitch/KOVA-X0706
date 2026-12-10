"""Field dashboard headless verification (run by safety_sim.sh with sensors, motor_model, stability_guard, safety on).

Starts field_dashboard.launch.py (rviz:=false, perception:=true), drives the robot a little, measures the rate of every
dashboard input and output topic, clicks the RViz E-STOP / RESET interactive-marker buttons through their feedback
topic, and saves a top-down render of /dashboard/markers (matplotlib; RViz itself cannot render offscreen here).
Output: results/dashboard_check.json, results/dashboard_markers_topdown.png, REPORT line.
"""
import json
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from visualization_msgs.msg import InteractiveMarkerFeedback, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
TOPICS = {
    # outputs of the dashboard
    '/dashboard/markers': 'visualization_msgs/msg/MarkerArray', '/dashboard/status': 'std_msgs/msg/String',
    '/dashboard/wheel_codes': 'std_msgs/msg/Int8MultiArray', '/dashboard/safety_code': 'std_msgs/msg/Int8',
    '/dashboard/battery': 'sensor_msgs/msg/BatteryState', '/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
    '/dashboard_buttons/update': 'visualization_msgs/msg/InteractiveMarkerUpdate',
    # inputs
    '/stability/margin_deg': 'std_msgs/msg/Float64', '/stability/state': 'std_msgs/msg/String',
    '/terrain/wheel_states': 'std_msgs/msg/String', '/terrain/slip': 'std_msgs/msg/Float64MultiArray',
    '/battery_state': 'sensor_msgs/msg/BatteryState', '/safety/state': 'std_msgs/msg/String',
    '/safety/speed_scale': 'std_msgs/msg/Float64', '/safety/estop_active': 'std_msgs/msg/Bool',
    '/hard_stop': 'std_msgs/msg/Bool', '/hardware/heartbeat': 'diagnostic_msgs/msg/DiagnosticStatus',
    '/scan': 'sensor_msgs/msg/LaserScan', '/perception/mu_grid': 'nav_msgs/msg/OccupancyGrid',
    '/elevation_map/height': 'nav_msgs/msg/OccupancyGrid', '/elevation_map/cells': 'sensor_msgs/msg/PointCloud2',
    '/tf': 'tf2_msgs/msg/TFMessage', '/joint_states': 'sensor_msgs/msg/JointState',
}

L = os.path.join(HERE, 'logs', 'dashboard_launch.log')
dash = subprocess.Popen(['ros2', 'launch', 'masqiller_bringup', 'field_dashboard.launch.py', 'rviz:=false',
                         'perception:=true'], stdout=open(L, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
n = Node('dashboard_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
cnt = {t: [] for t in TOPICS}
last = {}
diag_names = set()


def cb(topic):
    def f(m):
        cnt[topic].append(time.time())
        last[topic] = m
        if topic == '/diagnostics':
            for st in m.status:
                diag_names.add(st.name)
    return f


for t, ty in TOPICS.items():
    n.create_subscription(get_message(ty), t, cb(t), be)
rd = {}
n.create_subscription(String, '/robot_description', lambda m: rd.__setitem__('ok', len(m.data)),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
pc = n.create_publisher(Twist, '/cmd_vel', 10)
pfb = n.create_publisher(InteractiveMarkerFeedback, '/dashboard_buttons/feedback', 10)


def spin(dur, cmd=None):
    t0 = time.time()
    tn = 0
    while time.time() - t0 < dur:
        if cmd is not None and time.time() >= tn:
            tw = Twist(); tw.linear.x, tw.linear.y, tw.angular.z = cmd; pc.publish(tw); tn = time.time() + 0.05
        rclpy.spin_once(n, timeout_sec=0.01)


def click(name):
    fb = InteractiveMarkerFeedback(client_id='dashboard_check', marker_name=name, control_name=name + '_button',
                                   event_type=InteractiveMarkerFeedback.BUTTON_CLICK)
    fb.header.frame_id = 'base_link'
    pfb.publish(fb)


def safety_state():
    m = last.get('/safety/state')
    return json.loads(m.data)['state'] if m else None


# warm-up: let the perception / mapping nodes start, drive slowly so the maps fill and slip is computed
spin(40.0, cmd=(0.0, 0.0, 0.0))
spin(10.0, cmd=(0.15, 0.0, 0.0))
spin(8.0, cmd=(0.0, 0.0, 0.25))
for t in cnt:
    cnt[t] = []
w0 = time.time()
spin(20.0, cmd=(-0.1, 0.0, 0.0))                # measurement window (wall clock)
win = time.time() - w0
rates = {t: round(len(v) / win, 2) for t, v in cnt.items()}
# buttons
spin(1.0, cmd=(0.0, 0.0, 0.0))
click('estop')
spin(1.5, cmd=(0.0, 0.0, 0.0))
after_estop = safety_state()
click('reset')
spin(1.5, cmd=(0.0, 0.0, 0.0))
after_reset = safety_state()
status = json.loads(last['/dashboard/status'].data) if '/dashboard/status' in last else None
# top-down render of the markers
png = None
ma = last.get('/dashboard/markers')
if ma is not None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.set_facecolor('#202228')
    for m in ma.markers:
        c = (m.color.r, m.color.g, m.color.b)
        x, y = m.pose.position.x, m.pose.position.y
        if m.type == m.CYLINDER:
            ax.add_patch(Circle((x, y), m.scale.x / 2, color=c, alpha=m.color.a))
        elif m.type == m.CUBE:
            ax.add_patch(Rectangle((x - m.scale.x / 2, y - m.scale.y / 2), m.scale.x, m.scale.y, color=c, alpha=m.color.a))
        elif m.type == m.TEXT_VIEW_FACING and m.text:
            ax.text(x, y + (0.05 if m.ns != 'safety' else 0.12 if m.id == 0 else 0.0), m.text, color=c, ha='center',
                    va='center', fontsize=7 + 60 * m.scale.z)
    ax.set_xlim(-0.75, 0.75); ax.set_ylim(-0.9, 1.0); ax.set_aspect('equal')
    ax.set_xlabel('base_link x [m] (forward)'); ax.set_ylabel('base_link y [m]')
    ax.set_title('/dashboard/markers, top-down (matplotlib render of the live MarkerArray; not RViz)', fontsize=9)
    png = os.path.join(RES, 'dashboard_markers_topdown.png')
    fig.savefig(png, dpi=110, facecolor='#202228'); plt.close(fig)
R = dict(window_s=round(win, 1), rates_hz=rates, silent=[t for t, r in rates.items() if r == 0],
         robot_description_len=rd.get('ok'),
         diagnostics_names=sorted(x for x in diag_names if 'dashboard' in x or 'safety' in x or 'terrain' in x),
         button_estop_state=after_estop, button_reset_state=after_reset, status=status, png=png,
         markers=len(ma.markers) if ma else 0)
json.dump(R, open(os.path.join(RES, 'dashboard_check.json'), 'w'), indent=1)
print('REPORT ' + json.dumps(dict(R, status=None)))
os.killpg(dash.pid, signal.SIGINT)
time.sleep(3)
