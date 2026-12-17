"""ROS 2 motion arbiter node."""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from blueberry_navigation_interfaces.msg import MotionCommand
from blueberry_navigation_interfaces.srv import SelectMotionSource

from blueberry_greenhouse_navigation.common.parameters import (
    declare_parameters,
)
from .arbiter import (
    GLOBAL_AISLE,
    MANUAL,
    ROW_NAV,
    MotionArbiter,
    source_name,
)


class MotionArbiterNode(Node):
    def __init__(self):
        super().__init__('motion_arbiter')
        self._declare_parameters()
        self._validate_parameters()

        self.arbiter = MotionArbiter(
            command_timeout=float(
                self.get_parameter('command_timeout').value),
            axis_epsilon=float(
                self.get_parameter('axis_epsilon').value),
            switch_zero_cycles=int(
                self.get_parameter('switch_zero_cycles').value),
            feedback_epsilon=float(
                self.get_parameter('feedback_epsilon').value),
            switch_timeout=float(
                self.get_parameter('switch_timeout').value))

        self.feedback = (0.0, 0.0, 0.0)
        self.last_warning = ''
        self.cmd_msg = Twist()

        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 20)
        self.create_subscription(
            MotionCommand, '/global_motion_cmd', self.on_global, 20)
        self.create_subscription(
            Twist, '/row_motion_cmd', self.on_row, 20)
        self.create_subscription(Twist, '/manual_cmd', self.on_manual, 20)
        self.create_subscription(Twist, '/safety_cmd', self.on_safety, 20)
        self.create_subscription(
            Twist, str(self.get_parameter('feedback_vel_topic').value),
            self.on_feedback, 20)

        self.select_srv = self.create_service(
            SelectMotionSource, '/motion_arbiter/select_source',
            self.on_select_source)
        self.clear_srv = self.create_service(
            Trigger, '/motion_arbiter/clear_safety', self.on_clear_safety)

        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'motion_arbiter started: timeout={self.arbiter.command_timeout}'
            f' s, rate={rate:.1f} Hz')

    def _declare_parameters(self):
        declare_parameters(self, {
            'cmd_vel_topic': '/cmd_vel',
            'feedback_vel_topic': '/feedback_vel',
            'publish_rate': 50.0,
            'command_timeout': 0.25,
            'axis_epsilon': 1e-5,
            'switch_zero_cycles': 2,
            'feedback_epsilon': 0.01,
            'switch_timeout': 3.0,
        })

    def _validate_parameters(self):
        checks = (
            ('publish_rate', float(self.get_parameter('publish_rate').value),
             lambda value: value > 0.0, '> 0'),
            ('command_timeout',
             float(self.get_parameter('command_timeout').value),
             lambda value: value > 0.0, '> 0'),
            ('axis_epsilon',
             float(self.get_parameter('axis_epsilon').value),
             lambda value: value >= 0.0, '>= 0'),
            ('feedback_epsilon',
             float(self.get_parameter('feedback_epsilon').value),
             lambda value: value >= 0.0, '>= 0'),
            ('switch_zero_cycles',
             int(self.get_parameter('switch_zero_cycles').value),
             lambda value: value >= 1, '>= 1'),
            ('switch_timeout',
             float(self.get_parameter('switch_timeout').value),
             lambda value: math.isfinite(value) and value > 0.0, '> 0'),
        )
        for name, value, predicate, description in checks:
            if not math.isfinite(float(value)) or not predicate(value):
                raise RuntimeError(
                    f'motion_arbiter: parameter {name}={value!r} must be '
                    f'finite and {description}')

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ---------------------------------------------------------------- inputs
    def on_feedback(self, msg: Twist):
        self.feedback = (msg.linear.x, msg.linear.y, msg.angular.z)

    def on_global(self, msg: MotionCommand):
        source = int(msg.source)
        if source == MotionCommand.SAFETY:
            self.arbiter.latch_safety('global_motion_cmd safety')
            self.get_logger().error('SAFETY stop latched (global_motion_cmd)')
            return
        if source not in (GLOBAL_AISLE, ROW_NAV, MANUAL):
            self.get_logger().warn(
                f'/global_motion_cmd carries invalid source {source}')
            return
        twist = (msg.twist.linear.x, msg.twist.linear.y,
                 msg.twist.angular.z)
        self._submit(source, twist)

    def on_row(self, msg: Twist):
        self._submit(ROW_NAV, (msg.linear.x, msg.linear.y, msg.angular.z))

    def on_manual(self, msg: Twist):
        self._submit(MANUAL, (msg.linear.x, msg.linear.y, msg.angular.z))

    def on_safety(self, msg: Twist):
        nonzero = any(abs(value) > self.arbiter.axis_epsilon
                      for value in (msg.linear.x, msg.linear.y,
                                    msg.angular.z))
        reason = 'safety command'
        if not nonzero:
            reason = 'safety zero command'
        self.arbiter.latch_safety(reason)
        self.get_logger().error(f'SAFETY stop latched ({reason})')

    def _submit(self, source, twist):
        if (source != self.arbiter.active_source
                and all(abs(value) <= self.arbiter.axis_epsilon
                        for value in twist)):
            # Idle controllers keep publishing zero; do not spam warnings.
            return
        accepted, reason = self.arbiter.submit(
            source, twist, self.now_seconds())
        if not accepted and reason != self.last_warning:
            self.last_warning = reason
            if 'axis' in reason:
                self.get_logger().error(
                    f'REJECTED {source_name(source)} command: {reason}')
            elif 'active source' in reason:
                self.get_logger().warn(
                    f'rejected {source_name(source)} command: {reason}')

    # --------------------------------------------------------------- service
    def on_select_source(self, request, response):
        success, message = self.arbiter.select_source(
            int(request.source), self.now_seconds())
        response.success = success
        response.message = message
        if success:
            self.get_logger().info(
                f'motion source request: {source_name(int(request.source))}'
                f' -> {message}')
        else:
            self.get_logger().warn(
                f'motion source request rejected: {message}')
        return response

    def on_clear_safety(self, request, response):
        success, message = self.arbiter.clear_safety()
        response.success = success
        response.message = message
        self.get_logger().info(message)
        return response

    # ------------------------------------------------------------------ tick
    def tick(self):
        command, reason = self.arbiter.tick(
            self.now_seconds(), self.feedback)
        msg = self.cmd_msg
        msg.linear.x, msg.linear.y, msg.angular.z = command
        self.cmd_pub.publish(msg)
        if reason.startswith('safety stop') or 'timeout' in reason:
            self.get_logger().warn(reason, throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = MotionArbiterNode()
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
