"""
RViz-only visualization: row markers and the temp_odom anchor frame.

This node is deliberately separate from the navigation node.  The design
requires the controller to run without any external pose source, so the
visualization-only ``/tf`` subscription lives here instead of in the
control path.
"""

import json

from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, String
from tf2_ros import (
    Buffer,
    TransformBroadcaster,
    TransformException,
    TransformListener,
)
from visualization_msgs.msg import Marker

CENTER_COLOR = ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0)
LEFT_COLOR = ColorRGBA(r=0.9, g=0.3, b=0.2, a=1.0)
RIGHT_COLOR = ColorRGBA(r=0.2, g=0.4, b=0.9, a=1.0)


class RowVisualizationNode(Node):
    def __init__(self):
        super().__init__('row_navigation_viz')
        self.declare_parameter('observation_topic', '/row/observation')
        self.declare_parameter('state_topic', '/navigation/state')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')
        # Empty disables the temp_odom anchor frame.
        self.declare_parameter('temp_odom_frame', '')
        self.declare_parameter('publish_rate', 20.0)

        self.observation_topic = str(
            self.get_parameter('observation_topic').value)
        state_topic = str(self.get_parameter('state_topic').value)
        self.base_frame = str(
            self.get_parameter('base_frame').value).strip('/')
        self.odom_frame = str(
            self.get_parameter('odom_frame').value).strip('/')
        self.temp_odom_frame = str(
            self.get_parameter('temp_odom_frame').value).strip('/')
        rate = max(float(self.get_parameter('publish_rate').value), 1.0)

        self.centerline_pub = self.create_publisher(
            Marker, '/row/centerline', 10)
        self.left_boundary_pub = self.create_publisher(
            Marker, '/row/left_boundary', 10)
        self.right_boundary_pub = self.create_publisher(
            Marker, '/row/right_boundary', 10)

        self.create_subscription(
            String, self.observation_topic, self.on_observation, 10)
        self.create_subscription(String, state_topic, self.on_state, 10)

        self.goal_seq = None
        self.temp_odom_anchor = None
        # Wait for the first navigation state before anchoring.  Anchoring at
        # startup and again on goal_seq=None -> 0 makes the frame jump twice.
        self.temp_odom_dirty = False
        self.temp_odom_warn_time = 0.0
        # Marker publishing is driven by the timer so a fast observation
        # publisher cannot force marker allocation at an unbounded rate.
        self.latest_observation = None
        self.observation_seq = 0
        self.published_seq = 0
        if self.temp_odom_frame:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'row_navigation_viz started at {rate:.1f} Hz '
            f'(temp_odom={self.temp_odom_frame or "off"})')

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_state(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(data, dict):
            return
        goal_seq = data.get('goal_seq')
        if goal_seq is not None and goal_seq != self.goal_seq:
            self.goal_seq = goal_seq
            self.temp_odom_dirty = bool(self.temp_odom_frame)

    def on_observation(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(data, dict):
            return
        # Only keep the newest payload; the timer renders at publish_rate.
        self.latest_observation = data
        self.observation_seq += 1

    @staticmethod
    def _number(data, key, default=0.0):
        """Read an optional numeric JSON field without trusting its type."""
        value = data.get(key, default)
        if value is None:
            return default
        try:
            return float(value)
        except (TypeError, ValueError):
            return default

    def publish_observation(self, data):
        roi_x_min = self._number(data, 'roi_x_min')
        roi_x_max = self._number(data, 'roi_x_max')
        roi_y_min = self._number(data, 'roi_y_min', -3.0)
        roi_y_max = self._number(data, 'roi_y_max', 3.0)
        self.publish_line_marker(
            self.centerline_pub, 'row', 0, data, 'center', roi_x_min,
            roi_x_max, roi_y_min, roi_y_max,
            CENTER_COLOR, bool(data.get('centerline_valid')))
        self.publish_line_marker(
            self.left_boundary_pub, 'row', 1, data, 'left', roi_x_min,
            roi_x_max, roi_y_min, roi_y_max,
            LEFT_COLOR, bool(data.get('left_valid')))
        self.publish_line_marker(
            self.right_boundary_pub, 'row', 2, data, 'right', roi_x_min,
            roi_x_max, roi_y_min, roi_y_max,
            RIGHT_COLOR, bool(data.get('right_valid')))

    def publish_line_marker(self, publisher, name, marker_id, data, prefix,
                            roi_x_min, roi_x_max, roi_y_min, roi_y_max,
                            color, visible):
        marker = Marker()
        marker.header.frame_id = self.base_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = name
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if visible else Marker.DELETE
        marker.scale.x = 0.02
        marker.color = color
        if visible:
            nx_key = f'{prefix}_nx'
            if all(key in data for key in (
                    nx_key, f'{prefix}_ny', f'{prefix}_rho')):
                nx = self._number(data, nx_key)
                ny = self._number(data, f'{prefix}_ny')
                rho = self._number(data, f'{prefix}_rho')
                if abs(nx) >= abs(ny) and abs(nx) > 1e-9:
                    for y in (roi_y_min, roi_y_max):
                        marker.points.append(
                            Point(x=(rho - ny * y) / nx, y=y, z=0.0))
                elif abs(ny) > 1e-9:
                    for x in (roi_x_min, roi_x_max):
                        marker.points.append(
                            Point(x=x, y=(rho - nx * x) / ny, z=0.0))
            else:
                # Legacy payloads only carry slope/intercept.
                k = self._number(data, f'{prefix}_k')
                b = self._number(data, f'{prefix}_b')
                for x in (roi_x_min, roi_x_max):
                    marker.points.append(Point(x=x, y=k * x + b, z=0.0))
        publisher.publish(marker)

    def anchor_temp_odom(self):
        """Freeze <temp_odom_frame> at the robot's current global pose."""
        if not self.temp_odom_frame:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, Time())
        except TransformException as exc:
            now = self.now_seconds()
            if now - self.temp_odom_warn_time >= 5.0:
                self.temp_odom_warn_time = now
                self.get_logger().warn(
                    f'cannot anchor {self.temp_odom_frame}: '
                    f'{self.odom_frame}->{self.base_frame} unavailable ({exc})')
            return
        self.temp_odom_anchor = transform.transform
        self.temp_odom_dirty = False

    def broadcast_temp_odom(self):
        if not self.temp_odom_frame or self.temp_odom_anchor is None:
            return
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.temp_odom_frame
        msg.transform = self.temp_odom_anchor
        self.tf_broadcaster.sendTransform(msg)

    def tick(self):
        if (self.latest_observation is not None
                and self.observation_seq != self.published_seq):
            self.published_seq = self.observation_seq
            self.publish_observation(self.latest_observation)
        # Only a new accepted goal may move the anchor.  Re-anchoring merely
        # because no anchor exists yet causes a second jump at startup.
        if self.temp_odom_frame and self.temp_odom_dirty:
            self.anchor_temp_odom()
        self.broadcast_temp_odom()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = RowVisualizationNode()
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
