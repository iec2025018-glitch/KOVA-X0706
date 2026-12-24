import rclpy, threading, time, os
from rclpy.parameter import Parameter
rclpy.init(); n = rclpy.create_node('trivial2', parameter_overrides=[Parameter('use_sim_time', value=True)])
c = [0]; n.create_timer(0.05, lambda: c.__setitem__(0, c[0] + 1))
def rep():
    time.sleep(3); a = os.times(); time.sleep(15); b = os.times()
    print('patched', getattr(rclpy, '_masq_fast_executor', False), type(rclpy.get_global_executor()).__name__, 'fires', c[0], 'cpu %', round((b.user + b.system - a.user - a.system) / 15 * 100, 1), flush=True)
    os._exit(0)
threading.Thread(target=rep, daemon=True).start()
rclpy.spin(n)
