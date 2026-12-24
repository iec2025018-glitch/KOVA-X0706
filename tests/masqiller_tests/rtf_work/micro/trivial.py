"""trivial sim-time node: one 20 Hz timer. argv[1] = default | events."""
import sys, rclpy
from rclpy.parameter import Parameter
rclpy.init(); n = rclpy.create_node('trivial', parameter_overrides=[Parameter('use_sim_time', value=True)])
c = [0]; n.create_timer(0.05, lambda: c.__setitem__(0, c[0] + 1))
if sys.argv[1] == 'events':
    from rclpy.experimental import EventsExecutor; ex = EventsExecutor()
else:
    from rclpy.executors import SingleThreadedExecutor; ex = SingleThreadedExecutor()
ex.add_node(n)
import threading, time
def rep():
    time.sleep(20); print('timer fires', c[0], flush=True)
threading.Thread(target=rep, daemon=True).start()
ex.spin()
