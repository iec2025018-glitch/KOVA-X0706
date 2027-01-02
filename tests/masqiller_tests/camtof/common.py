import json, math, subprocess, time
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float64

rclpy.init()
n = rclpy.create_node('camtof_drive')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
pub_w = n.create_publisher(Float64, '/track_width_offset', 10)


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def spin(sec, vx=0.0, vy=0.0, each=None):
    t0, w = now(), time.time()
    while now() - t0 < sec and time.time() - w < sec * 10 + 60:
        c = Twist()
        c.linear.x, c.linear.y = float(vx), float(vy)
        pub.publish(c)
        rclpy.spin_once(n, timeout_sec=0.05)
        if each:
            each()


def pose(model='masqiller'):
    """Ground truth (x, y, z) from gz."""
    o = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=30).stdout
    rows = [l.strip() for l in o.splitlines() if l.strip().startswith('[')]
    return [float(v) for v in rows[0].strip('[]').split()]


def set_pose(world, name, x, y, z, roll=0.0, yaw=0.0):
    q = (math.sin(roll / 2) * math.cos(yaw / 2), math.sin(roll / 2) * math.sin(yaw / 2),
         math.cos(roll / 2) * math.sin(yaw / 2), math.cos(roll / 2) * math.cos(yaw / 2))
    subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '5000', '--req', f'name: "{name}", position: {{x: {x:.3f}, y: {y:.3f}, z: {z}}}, '
                    f'orientation: {{x: {q[0]:.5f}, y: {q[1]:.5f}, z: {q[2]:.5f}, w: {q[3]:.5f}}}'], capture_output=True)
