import rclpy, sys, os
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
V = sys.argv[1]
rclpy.init(); n = Node('sigt', parameter_overrides=[Parameter('use_sim_time', value=True)])
n.create_timer(0.05, lambda: None)
ex = EventsExecutor(context=rclpy.get_default_context())
if V == 'reset':
    rclpy.get_default_context().on_shutdown(lambda: ex.shutdown())
ex.add_node(n)
try:
    ex.spin()
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    if V == 'explicit':
        ex.shutdown()
    try: ex.remove_node(n)
    except Exception as e: print('remove', e)
    n.destroy_node(); rclpy.try_shutdown()
    if V == 'del':
        del ex
print('end', V, flush=True)
