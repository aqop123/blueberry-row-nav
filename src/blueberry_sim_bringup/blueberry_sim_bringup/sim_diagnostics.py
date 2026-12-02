"""Print navigation state and row observations to the launch terminal."""

from rclpy.node import Node
from std_msgs.msg import String


class SimDiagnostics(Node):
    def __init__(self):
        super().__init__('sim_diagnostics')
        self.create_subscription(String, '/navigation/state', self.on_state, 10)
        self.create_subscription(
            String, '/row/observation', self.on_observation, 10)
        self.last_observation = None

    def on_state(self, msg):
        self.get_logger().info(f'[navigation/state] {msg.data}')

    def on_observation(self, msg):
        if msg.data == self.last_observation:
            return
        self.last_observation = msg.data
        self.get_logger().info(f'[row/observation] {msg.data}')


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
