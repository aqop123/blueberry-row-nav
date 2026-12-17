"""ROS 2 node that loads, validates and serves the greenhouse map."""

import json

from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from blueberry_navigation_interfaces.srv import GetGreenhouseMap

from blueberry_greenhouse_navigation.common.parameters import (
    declare_parameters,
)
from .map_model import load_map


class GlobalMapNode(Node):
    def __init__(self):
        super().__init__('global_map')
        declare_parameters(self, {'map_file': ''})

        map_file = str(self.get_parameter('map_file').value)
        if not map_file:
            raise RuntimeError('global_map: map_file parameter is required')
        self.map = load_map(map_file)
        self.payload = json.dumps(self.map.to_dict(), ensure_ascii=False)
        self.map_msg = String(data=self.payload)

        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(String, '/global_map', qos)
        # TRANSIENT_LOCAL delivers this latched snapshot to late joiners,
        # so no periodic republish timer is needed.
        self.map_pub.publish(self.map_msg)
        self.get_map_srv = self.create_service(
            GetGreenhouseMap, '/global_map/get_map', self.on_get_map)
        self.get_logger().info(
            f'global_map loaded: {len(self.map.aisles)} aisles, '
            f'{len(self.map.rows)} rows, frame={self.map.frame_id}')

    def publish_map(self):
        self.map_pub.publish(self.map_msg)

    def on_get_map(self, request, response):
        self.publish_map()
        response.success = True
        response.message = 'ok'
        response.frame_id = self.map.frame_id
        response.map_json = self.payload
        return response


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = GlobalMapNode()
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
