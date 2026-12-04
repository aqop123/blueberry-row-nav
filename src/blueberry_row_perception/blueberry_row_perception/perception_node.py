"""ROS 2 perception node: run row perception and publish observations."""

import json

from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from blueberry_row_nav_common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_nav_common.params import declare_parameters
from blueberry_row_nav_common.serialization import observation_to_dict

from .params import PARAM_SPECS as PERCEPTION_SPECS
from .perception import RowPerception


class RowPerceptionNode(Node):
    def __init__(self):
        super().__init__('row_perception')
        self.params = declare_parameters(
            self, COMMON_SPECS, PERCEPTION_SPECS)
        self.declare_parameter('perception_rate', 20.0)
        rate = max(float(self.get_parameter('perception_rate').value), 1.0)

        self.perception = RowPerception(self.params)
        self.latest_scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.observation_pub = self.create_publisher(
            String, '/row/observation', 10)
        self.timer = self.create_timer(1.0 / rate, self.update)
        self.get_logger().info(f'row_perception started at {rate:.1f} Hz')

    def on_scan(self, msg):
        self.latest_scan = msg

    def update(self):
        if self.latest_scan is None:
            return
        observation = self.perception.update(self.latest_scan)
        self.observation_pub.publish(
            String(data=json.dumps(
                observation_to_dict(observation, self.params))))


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = RowPerceptionNode()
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
