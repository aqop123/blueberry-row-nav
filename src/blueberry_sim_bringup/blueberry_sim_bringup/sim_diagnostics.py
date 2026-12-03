"""Print navigation state and row observations to the launch terminal.

The navigation node publishes both topics at the control rate (20 Hz by
default).  Printing every message floods the launch terminal, so this node
throttles each topic to one line per ``log_period_sec`` (default 5 s).
"""

from rclpy.node import Node
from std_msgs.msg import String


class SimDiagnostics(Node):
    def __init__(self):
        super().__init__('sim_diagnostics')
        self.declare_parameter('log_period_sec', 5.0)
        self.log_period_ns = int(max(
            float(self.get_parameter('log_period_sec').value), 0.1) * 1e9)

        self.create_subscription(String, '/navigation/state', self.on_state, 10)
        self.create_subscription(
            String, '/row/observation', self.on_observation, 10)

        self.next_log_ns = {'state': 0, 'observation': 0}

    def _log_if_due(self, key, label, data):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns < self.next_log_ns[key]:
            return
        self.next_log_ns[key] = now_ns + self.log_period_ns
        self.get_logger().info(f'[{label}] {data}')

    def on_state(self, msg):
        self._log_if_due('state', 'navigation/state', msg.data)

    def on_observation(self, msg):
        self._log_if_due('observation', 'row/observation', msg.data)


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = SimDiagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
