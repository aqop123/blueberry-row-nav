"""Publish NavSatFix RTK samples from the Gazebo ground-truth pose."""

import math
import random

from sensor_msgs.msg import NavSatFix, NavSatStatus
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_greenhouse_navigation.map.projection import enu_to_lla


def extract_truth(msg: TFMessage, truth_frame: str):
    """Return (x, y, yaw) for ``truth_frame`` from a Gazebo pose message."""
    for transform in msg.transforms:
        if transform.child_frame_id != truth_frame:
            continue
        t = transform.transform
        q = t.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.translation.x), float(t.translation.y), yaw
    return None


class SimRtkBridge(Node):
    def __init__(self):
        super().__init__('sim_rtk_bridge')
        self.declare_parameter('truth_topic', '/sim/ground_truth_tf')
        self.declare_parameter('truth_frame', 'robot')
        self.declare_parameter('output_topic', '/rtk/navsatfix')
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('map_file', '')
        self.declare_parameter('origin_lla', [30.123456, 120.123456, 0.0])
        self.declare_parameter('fix_type', 3)
        self.declare_parameter('position_sigma', 0.01)
        self.declare_parameter('noise_std', 0.0)
        self.declare_parameter('publish_rate', 10.0)

        map_file = str(self.get_parameter('map_file').value)
        if map_file:
            self.origin_lla = load_map(map_file).origin_lla
        else:
            self.origin_lla = tuple(
                float(value)
                for value in self.get_parameter('origin_lla').value)
        self.truth_frame = str(self.get_parameter('truth_frame').value)
        self.fix_type = int(self.get_parameter('fix_type').value)
        self.position_sigma = float(
            self.get_parameter('position_sigma').value)
        self.noise_std = float(self.get_parameter('noise_std').value)

        self.truth = None
        self.create_subscription(
            TFMessage, str(self.get_parameter('truth_topic').value),
            self.on_truth, 20)
        self.pub = self.create_publisher(
            NavSatFix, str(self.get_parameter('output_topic').value), 20)
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.timer = self.create_timer(1.0 / rate, self.publish_fix)
        self.get_logger().info(
            f'sim_rtk_bridge ready: frame={self.truth_frame} '
            f'origin={self.origin_lla}')

    def on_truth(self, msg: TFMessage):
        truth = extract_truth(msg, self.truth_frame)
        if truth is not None:
            self.truth = truth

    def publish_fix(self):
        if self.truth is None:
            return
        x, y, _ = self.truth
        if self.noise_std > 0.0:
            x += random.gauss(0.0, self.noise_std)
            y += random.gauss(0.0, self.noise_std)
        lat, lon, alt = enu_to_lla((x, y, 0.0), self.origin_lla)

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('frame_id').value)
        msg.status.status = (
            NavSatStatus.STATUS_GBAS_FIX if self.fix_type >= 3
            else NavSatStatus.STATUS_FIX)
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = float(alt)
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        variance = self.position_sigma ** 2
        msg.position_covariance[0] = variance
        msg.position_covariance[4] = variance
        msg.position_covariance[8] = variance
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimRtkBridge()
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
