"""ROS 2 node wiring perception, goal handling and the single-axis state machine."""

import json
import math

from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from tf2_ros import (
    Buffer,
    TransformBroadcaster,
    TransformException,
    TransformListener,
)
from visualization_msgs.msg import Marker

from blueberry_row_controller.state_machine import NavigationStateMachine
from blueberry_row_goal_check.goal_check import GoalCheck
from blueberry_row_odom.odom import TempOdom
from blueberry_row_perception.perception import RowPerception

from .params import declare_all


class RowNavigationNode(Node):
    def __init__(self):
        super().__init__('row_navigation')
        self.params = declare_all(self)

        self.scan_msg = None
        self.scan_time = None
        self.vel_msg = None
        self.vel_time = None
        self.goal_msg = None
        self.observation = None
        self.perception = RowPerception(self.params)
        self.goal_check = GoalCheck(self.params)
        self.odom = TempOdom(self.params)
        self.state_machine = NavigationStateMachine(self.params, self.odom)
        self.state = 'IDLE'
        self.reason = ''

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, 10)
        self.vel_sub = self.create_subscription(
            Twist, self.params.feedback_vel_topic, self.on_feedback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/custom_goal', self.on_goal, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/navigation/state', 10)
        self.observation_pub = self.create_publisher(
            String, '/row/observation', 10)
        self.centerline_pub = self.create_publisher(
            Marker, '/row/centerline', 10)
        self.left_boundary_pub = self.create_publisher(
            Marker, '/row/left_boundary', 10)
        self.right_boundary_pub = self.create_publisher(
            Marker, '/row/right_boundary', 10)

        # Visualization-only frame: origin = robot pose when the latest goal
        # was accepted.  It never feeds the controller, whose own TempOdom
        # integration remains the source of truth.
        self.temp_odom_frame = str(self.params.temp_odom_frame).strip('/')
        self.odom_frame = str(self.params.odom_frame).strip('/')
        self.temp_odom_anchor = None
        self.temp_odom_dirty = bool(self.temp_odom_frame)
        self.temp_odom_warn_time = 0.0
        if self.temp_odom_frame:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_broadcaster = TransformBroadcaster(self)

        self.period = 1.0 / max(self.params.control_rate, 1.0)
        self.last_tick_time = self.now_seconds()
        self.timer = self.create_timer(self.period, self.tick)

        self.get_logger().info(
            'row_navigation started at %.1f Hz' % self.params.control_rate)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_scan(self, msg):
        self.scan_msg = msg
        self.scan_time = self.now_seconds()

    def on_feedback(self, msg):
        self.vel_msg = msg
        self.vel_time = self.now_seconds()

    def on_goal(self, msg):
        self.goal_msg = msg

    @staticmethod
    def json_value(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value

    def publish_state(self, state, reason=''):
        self.state = state
        self.reason = reason
        payload = {'state': state, 'reason': reason}
        self.state_pub.publish(String(data=json.dumps(payload)))

    def anchor_temp_odom(self):
        """Freeze <temp_odom_frame> at the robot's current global pose."""
        if not self.temp_odom_frame:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.odom_frame, 'base_link', Time())
        except TransformException as exc:
            now = self.now_seconds()
            if now - self.temp_odom_warn_time >= 5.0:
                self.temp_odom_warn_time = now
                self.get_logger().warn(
                    f'cannot anchor {self.temp_odom_frame}: '
                    f'{self.odom_frame}->base_link unavailable ({exc})')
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

    def publish_observation(self, observation):
        payload = {
            'left_valid': observation.left_valid,
            'right_valid': observation.right_valid,
            'centerline_valid': observation.centerline_valid,
            'percep_code': observation.percep_code,
            'percep_ok': observation.percep_ok,
            'd_C': self.json_value(observation.d_C),
            'heading_error': self.json_value(observation.heading_error),
            'left_inliers': observation.left_inliers,
            'right_inliers': observation.right_inliers,
            'left_rmse': self.json_value(observation.left_rmse),
            'right_rmse': self.json_value(observation.right_rmse),
            'lr_angle_diff': self.json_value(observation.lr_angle_diff),
            'corridor_width': self.json_value(observation.corridor_width),
            'confidence': self.json_value(observation.confidence),
        }
        self.observation_pub.publish(String(data=json.dumps(payload)))

    def publish_line_marker(self, publisher, name, marker_id, k, b, color,
                            visible):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = name
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if visible else Marker.DELETE
        marker.scale.x = 0.02
        marker.color = color
        if visible:
            for x in (self.params.roi_x_min, self.params.roi_x_max):
                marker.points.append(Point(x=x, y=k * x + b, z=0.0))
        publisher.publish(marker)

    def publish_row_markers(self, observation):
        self.publish_line_marker(
            self.centerline_pub, 'row', 0, observation.center_k,
            observation.center_b, ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0),
            observation.centerline_valid)
        left = observation.left_line
        right = observation.right_line
        self.publish_line_marker(
            self.left_boundary_pub, 'row', 1,
            left.k if left else 0.0, left.b if left else 0.0,
            ColorRGBA(r=0.9, g=0.3, b=0.2, a=1.0),
            observation.left_valid)
        self.publish_line_marker(
            self.right_boundary_pub, 'row', 2,
            right.k if right else 0.0, right.b if right else 0.0,
            ColorRGBA(r=0.2, g=0.4, b=0.9, a=1.0),
            observation.right_valid)

    def tick(self):
        now = self.now_seconds()
        dt = now - self.last_tick_time
        self.last_tick_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = self.period

        if self.scan_time is None or self.vel_time is None:
            self.cmd_pub.publish(Twist())
            self.publish_state('IDLE', 'WAITING_SENSORS')
            return

        if self.scan_msg is not None:
            self.observation = self.perception.update(self.scan_msg)
            self.publish_observation(self.observation)
            self.publish_row_markers(self.observation)

        if self.goal_msg is not None:
            goal = self.goal_msg
            self.goal_msg = None
            result = self.goal_check.check(
                goal, self.observation, now, self.scan_time, self.vel_time)
            if result.accepted:
                self.state_machine.accept_goal(result, self.observation, now)
                self.temp_odom_dirty = bool(self.temp_odom_frame)
            else:
                self.state_machine.stop(result.reason)

        velocity = (0.0, 0.0, 0.0)
        if self.vel_msg is not None:
            velocity = (self.vel_msg.linear.x, self.vel_msg.linear.y,
                        self.vel_msg.angular.z)
        scan_ok = (self.scan_time is not None
                   and now - self.scan_time <= self.params.scan_timeout)
        vel_ok = (self.vel_time is not None
                  and now - self.vel_time <= self.params.vel_timeout)
        output = self.state_machine.tick(
            now, dt, self.observation, velocity, scan_ok, vel_ok)

        command = Twist()
        command.linear.x = output.vx
        command.linear.y = output.vy
        command.angular.z = output.wz
        self.cmd_pub.publish(command)
        self.publish_state(output.state, output.reason)

        if self.temp_odom_frame and (
                self.temp_odom_dirty or self.temp_odom_anchor is None):
            self.anchor_temp_odom()
        self.broadcast_temp_odom()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = RowNavigationNode()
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
