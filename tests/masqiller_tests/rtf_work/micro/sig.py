import rclpy, sys
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
def main():
    rclpy.init(); n = Node('sigt', parameter_overrides=[Parameter('use_sim_time', value=True)])
    n.create_timer(0.05, lambda: None)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node(); rclpy.try_shutdown()
main()
