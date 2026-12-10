"""Background /cmd_vel publisher for sim tests.
Why: tests call `gz model -p` / `gz service` (about 0.5 s wall each at load 14) inside their drive loops. While that
blocks, nothing publishes /cmd_vel, and swerve_driver's 0.5 s cmd_timeout ramps the wheels down. Found 11 Dec:
yos_rock_test crawled 0.54 m in 10 s at 0.3 m/s, and the slope ladder had a dropout every pose read.
Usage: ka = CmdKeepAlive(pub); ka.set(vx=0.3) ... ka.set() (zero). Publishes at 50 Hz wall from a daemon thread."""
import threading, time


class CmdKeepAlive:
    def __init__(self, pub, rate_hz=50.0):
        from geometry_msgs.msg import Twist
        self._Twist = Twist; self.pub = pub; self.dt = 1.0 / rate_hz
        self.msg = Twist(); self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def set(self, vx=0.0, vy=0.0, wz=0.0):
        t = self._Twist(); t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        with self.lock: self.msg = t

    def _loop(self):
        import rclpy
        while rclpy.ok():
            with self.lock: m = self.msg
            try: self.pub.publish(m)
            except Exception: return
            time.sleep(self.dt)
