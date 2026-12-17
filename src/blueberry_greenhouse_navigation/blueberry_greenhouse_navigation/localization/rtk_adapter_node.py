"""Hardware-isolating RTK adapter.

Supports the two message shapes seen in the field:

* ``sensor_msgs/NavSatFix`` -- latitude/longitude converted to the greenhouse
  local ENU frame using the map origin.
* ``geometry_msgs/PoseWithCovarianceStamped`` -- already planar coordinates,
  useful for simulation and for drivers that publish a local pose.

The navigation core never sees the hardware-specific message: it subscribes to
the normalised ``RtkFix`` output only.
"""

import math
from typing import Optional, Tuple

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from blueberry_greenhouse_navigation.common.parameters import (
    declare_parameters,
)
from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_greenhouse_navigation.map.projection import EnuProjector
from blueberry_navigation_interfaces.msg import RtkFix

STATUS_NO_FIX = -1


class RtkAdapterNode(Node):
    def __init__(self):
        super().__init__('rtk_adapter')
        self._declare_parameters()
        self.input_mode = str(
            self.get_parameter('input_mode').value).strip().lower()
        if self.input_mode not in ('navsatfix', 'planar'):
            raise RuntimeError(
                "rtk_adapter: input_mode must be 'navsatfix' or 'planar'")
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.navsat_fix_type = int(
            self.get_parameter('navsat_fix_type').value)
        self.planar_fix_type = int(
            self.get_parameter('planar_fix_type').value)
        self.float_covariance_threshold = float(
            self.get_parameter('navsat_float_covariance_threshold').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.origin = self.load_origin()
        self.projector = EnuProjector(self.origin)
        self.last_input_time: Optional[float] = None

        self.output_pub = self.create_publisher(
            RtkFix, str(self.get_parameter('output_topic').value), 20)
        if self.input_mode == 'navsatfix':
            self.input_sub = self.create_subscription(
                NavSatFix, str(self.get_parameter('navsatfix_topic').value),
                self.on_navsatfix, 20)
        else:
            self.input_sub = self.create_subscription(
                PoseWithCovarianceStamped,
                str(self.get_parameter('planar_topic').value),
                self.on_planar, 20)

        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.timer = self.create_timer(1.0 / rate, self.check_timeout)
        self.get_logger().info(
            f'rtk_adapter mode={self.input_mode} origin={self.origin}')

    def _declare_parameters(self):
        declare_parameters(self, {
            'input_mode': 'navsatfix',
            'navsatfix_topic': '/rtk/navsatfix',
            'planar_topic': '/rtk/pose',
            'output_topic': '/rtk/fix',
            'frame_id': 'map',
            'map_file': '',
            'origin_lla': [0.0, 0.0, 0.0],
            'navsat_fix_type': 3,
            'planar_fix_type': 3,
            'navsat_float_covariance_threshold': 0.01,
            'timeout': 0.5,
            'publish_rate': 10.0,
        })

    def load_origin(self) -> Tuple[float, float, float]:
        map_file = str(self.get_parameter('map_file').value)
        if map_file:
            try:
                return load_map(map_file).origin_lla
            except Exception as exc:
                raise RuntimeError(
                    f'rtk_adapter: cannot load map origin from {map_file}: '
                    f'{exc}') from exc
        values = list(self.get_parameter('origin_lla').value)
        if len(values) != 3 or not all(
                math.isfinite(float(value)) for value in values):
            raise RuntimeError(
                'rtk_adapter: origin_lla must contain three finite values '
                'or map_file must be set')
        return tuple(float(value) for value in values)

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def publish_fix(self, stamp, valid: bool, fix_type: int,
                    x: float, y: float, z: float,
                    covariance) -> None:
        message = RtkFix()
        message.header.stamp = stamp if stamp is not None \
            else self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.valid = bool(valid)
        message.fix_type = int(fix_type)
        message.x = float(x)
        message.y = float(y)
        message.z = float(z)
        message.covariance = [float(value) for value in covariance]
        self.output_pub.publish(message)

    def on_navsatfix(self, msg: NavSatFix):
        self.last_input_time = self.now_seconds()
        if (msg.status.status == STATUS_NO_FIX
                or not math.isfinite(msg.latitude)
                or not math.isfinite(msg.longitude)
                or not math.isfinite(msg.altitude)):
            self.publish_fix(msg.header.stamp, False, 0, 0.0, 0.0, 0.0,
                             [0.0] * 9)
            return
        try:
            east, north, up = self.projector.to_enu(
                (msg.latitude, msg.longitude, msg.altitude))
        except ValueError:
            self.publish_fix(msg.header.stamp, False, 0, 0.0, 0.0, 0.0,
                             [0.0] * 9)
            return

        fix_type = self.navsat_fix_type
        if msg.position_covariance_type > 0:
            raw_covariance = [
                float(msg.position_covariance[index])
                for index in (0, 1, 4, 8)
            ]
            if not all(math.isfinite(value)
                       for value in raw_covariance):
                self.publish_fix(msg.header.stamp, False, 0,
                                 0.0, 0.0, 0.0, [0.0] * 9)
                return
            r_xx = max(raw_covariance[0], 1e-9)
            r_yy = max(raw_covariance[2], 1e-9)
            r_zz = max(raw_covariance[3], 1e-9)
            r_xy = raw_covariance[1]
            if r_xx + r_yy > self.float_covariance_threshold:
                fix_type = min(fix_type, 2)
        else:
            default = 0.0004 if fix_type >= 3 else 0.04
            r_xx = r_yy = default
            r_zz = 0.01
            r_xy = 0.0
        covariance = [0.0] * 9
        covariance[0] = r_xx
        covariance[1] = r_xy
        covariance[3] = r_xy
        covariance[4] = r_yy
        covariance[8] = r_zz
        self.publish_fix(msg.header.stamp, True, fix_type,
                         east, north, up, covariance)

    def on_planar(self, msg: PoseWithCovarianceStamped):
        self.last_input_time = self.now_seconds()
        position = msg.pose.pose.position
        if not all(math.isfinite(value)
                   for value in (position.x, position.y, position.z)):
            self.publish_fix(msg.header.stamp, False, 0, 0.0, 0.0, 0.0,
                             [0.0] * 9)
            return
        covariance_in = list(msg.pose.covariance)
        raw_covariance = [
            float(covariance_in[index]) for index in (0, 1, 6, 7, 14)
        ]
        if not all(math.isfinite(value) for value in raw_covariance):
            self.publish_fix(msg.header.stamp, False, 0,
                             0.0, 0.0, 0.0, [0.0] * 9)
            return
        covariance = [0.0] * 9
        covariance[0] = max(raw_covariance[0], 1e-9) \
            if raw_covariance[0] > 0.0 else 0.0004
        covariance[1] = raw_covariance[1]
        covariance[3] = raw_covariance[2]
        covariance[4] = max(raw_covariance[3], 1e-9) \
            if raw_covariance[3] > 0.0 else 0.0004
        covariance[8] = max(raw_covariance[4], 1e-9) \
            if raw_covariance[4] > 0.0 else 0.01
        if covariance[0] + covariance[4] > self.float_covariance_threshold:
            fix_type = min(self.planar_fix_type, 2)
        else:
            fix_type = self.planar_fix_type
        self.publish_fix(msg.header.stamp, True, fix_type,
                         position.x, position.y, position.z, covariance)

    def check_timeout(self):
        if self.last_input_time is None:
            self.publish_fix(None, False, 0, 0.0, 0.0, 0.0, [0.0] * 9)
            return
        if self.now_seconds() - self.last_input_time <= self.timeout:
            return
        self.publish_fix(None, False, 0, 0.0, 0.0, 0.0, [0.0] * 9)


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = RtkAdapterNode()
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
