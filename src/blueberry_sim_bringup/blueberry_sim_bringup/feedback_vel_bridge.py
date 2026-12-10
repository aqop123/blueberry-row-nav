"""Expose only the measured chassis twist from Gazebo odometry.

Pose truth is deliberately discarded: the navigation node must operate without
an external odometry/pose source.  The bridge also provides the fault injection
switches used by the watchdog acceptance tests.
"""

import math
import random
import statistics
from collections import deque

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


def body_twist(previous, current, dt):
    """Twist between two planar poses ``(x, y, yaw)`` in the previous body frame."""
    x1, y1, yaw1 = previous
    x2, y2, yaw2 = current
    dx = x2 - x1
    dy = y2 - y1
    # Wrapped yaw difference, NOT the difference of sin/cos values:
    # atan2(sin(y2)-sin(y1), cos(y2)-cos(y1)) is not the rotation between the
    # two angles and degenerates near +-90 degrees.
    dyaw = math.atan2(math.sin(yaw2 - yaw1), math.cos(yaw2 - yaw1))
    cos_y = math.cos(yaw1)
    sin_y = math.sin(yaw1)
    return (
        (dx * cos_y + dy * sin_y) / dt,
        (-dx * sin_y + dy * cos_y) / dt,
        dyaw / dt,
    )


def filter_velocity(history, value, window=3, linear_limit=0.7,
                    angular_limit=0.7):
    """Median-filter each axis and clamp implausible TF-differentiation spikes."""
    samples = list(history) + [value]
    if window > 1:
        samples = samples[-window:]
        vx = statistics.median(sample[0] for sample in samples)
        vy = statistics.median(sample[1] for sample in samples)
        wz = statistics.median(sample[2] for sample in samples)
    else:
        vx, vy, wz = value
        samples = samples[-1:]
    linear_limit = abs(linear_limit)
    angular_limit = abs(angular_limit)
    vx = max(-linear_limit, min(linear_limit, vx))
    vy = max(-linear_limit, min(linear_limit, vy))
    wz = max(-angular_limit, min(angular_limit, wz))
    return (vx, vy, wz), samples


def stamped_from_sample(seconds: float, twist: Twist) -> TwistStamped:
    """Attach the original sample time to a feedback velocity message."""
    message = TwistStamped()
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    message.header.stamp = Time(
        sec=sec, nanosec=max(0, min(999999999, nanosec)))
    message.twist = twist
    return message


class FeedbackVelocityBridge(Node):
    def __init__(self):
        super().__init__('feedback_vel_bridge')
        self.declare_parameters('', [
            ('odom_topic', '/do100_0000/platform/odom'),
            ('raw_scan_topic', '/do100_0000/sensors/lidar2d_0/scan'),
            ('raw_scan1_topic', '/do100_0000/sensors/lidar2d_1/scan'),
            ('scan_topic', '/scan'),
            ('scan0_topic', '/scan_0'),
            ('scan1_topic', '/scan_1'),
            ('feedback_topic', '/feedback_vel'),
            ('feedback_stamped_topic', '/feedback_vel_stamped'),
            ('use_ground_truth', False),
            ('truth_topic', '/sim/ground_truth_tf'),
            ('truth_frame', 'do100_0000/robot'),
            ('vel_noise_std', 0.005),
            ('vel_delay_ms', 40.0),
            ('vel_filter_window', 3),
            ('vel_clamp_linear', 0.7),
            ('vel_clamp_angular', 0.7),
            ('publish_rate', 100.0),
            ('seed', 7),
        ])
        self.noise_std = float(self.param('vel_noise_std'))
        self.delay_sec = max(0.0, float(self.param('vel_delay_ms'))) / 1000.0
        self.pub_rate = max(1.0, float(self.param('publish_rate')))
        self.rng = random.Random(int(self.param('seed')))
        self.queue = deque()
        self.vel_filter_window = max(1, int(self.param('vel_filter_window')))
        self.vel_clamp_linear = float(self.param('vel_clamp_linear'))
        self.vel_clamp_angular = float(self.param('vel_clamp_angular'))
        self.vel_history = deque(maxlen=self.vel_filter_window)
        self.drop_feedback = False
        self.drop_scan = False
        self.drop_scan1 = False
        self.stall = False
        self.use_ground_truth = bool(self.param('use_ground_truth'))
        self.truth_frame = str(self.param('truth_frame'))
        self.last_truth = None

        self.feedback_pub = self.create_publisher(
            Twist, str(self.param('feedback_topic')), 10)
        self.feedback_stamped_pub = self.create_publisher(
            TwistStamped, str(self.param('feedback_stamped_topic')), 10)
        self.scan_pub = self.create_publisher(
            LaserScan, str(self.param('scan_topic')), qos_profile_sensor_data)
        self.scan0_pub = self.create_publisher(
            LaserScan, str(self.param('scan0_topic')), qos_profile_sensor_data)
        self.scan1_pub = self.create_publisher(
            LaserScan, str(self.param('scan1_topic')), qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, str(self.param('odom_topic')), self.on_odom, 20)
        if self.use_ground_truth:
            self.truth_sub = self.create_subscription(
                TFMessage, str(self.param('truth_topic')), self.on_truth, 20)
        self.scan_sub = self.create_subscription(
            LaserScan, str(self.param('raw_scan_topic')), self.on_scan0,
            qos_profile_sensor_data)
        self.scan1_sub = self.create_subscription(
            LaserScan, str(self.param('raw_scan1_topic')), self.on_scan1,
            qos_profile_sensor_data)

        self.drop_feedback_srv = self.create_service(
            SetBool, '/sim/drop_feedback', self.on_drop_feedback)
        self.drop_scan_srv = self.create_service(
            SetBool, '/sim/drop_scan', self.on_drop_scan)
        self.drop_scan1_srv = self.create_service(
            SetBool, '/sim/drop_scan1', self.on_drop_scan1)
        self.stall_srv = self.create_service(
            SetBool, '/sim/simulate_stall', self.on_stall)

        self.timer = self.create_timer(1.0 / self.pub_rate, self.publish_due)
        self.get_logger().info(
            f'feedback bridge: noise={self.noise_std:.4f}, '
            f'delay={self.delay_sec * 1000.0:.0f} ms')

    def param(self, name):
        return self.get_parameter(name).value

    @staticmethod
    def success_response(request, message):
        return SetBool.Response(success=True, message=message)

    def on_drop_feedback(self, request, response):
        self.drop_feedback = request.data
        self.queue.clear()
        self.vel_history.clear()
        return self.success_response(
            request, f'drop_feedback={self.drop_feedback}')

    def on_drop_scan(self, request, response):
        self.drop_scan = request.data
        return self.success_response(request, f'drop_scan={self.drop_scan}')

    def on_drop_scan1(self, request, response):
        self.drop_scan1 = request.data
        return self.success_response(request, f'drop_scan1={self.drop_scan1}')

    def on_stall(self, request, response):
        self.stall = request.data
        self.queue.clear()
        self.vel_history.clear()
        return self.success_response(request, f'simulate_stall={self.stall}')

    def on_odom(self, msg: Odometry) -> None:
        if self.drop_feedback:
            return
        twist = Twist()
        twist.linear.x = msg.twist.twist.linear.x
        twist.linear.y = msg.twist.twist.linear.y
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = msg.twist.twist.angular.z
        self.queue.append((self.get_clock().now().nanoseconds / 1e9, twist))
        self.publish_due()

    def on_truth(self, msg: TFMessage) -> None:
        """Derive body-frame twist from ground-truth pose differences."""
        if self.drop_feedback:
            return
        for transform in msg.transforms:
            if transform.child_frame_id != self.truth_frame:
                continue
            t = transform.transform
            q = t.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            stamp = transform.header.stamp
            now = stamp.sec + stamp.nanosec / 1e9
            if now <= 0.0:
                now = self.get_clock().now().nanoseconds / 1e9
            if self.last_truth is not None:
                x, y, last_yaw, last_time = self.last_truth
                dt = now - last_time
                if dt > 1e-4:
                    raw = body_twist(
                        (x, y, last_yaw),
                        (t.translation.x, t.translation.y, yaw),
                        dt)
                    filtered, history = filter_velocity(
                        self.vel_history, raw, self.vel_filter_window,
                        self.vel_clamp_linear, self.vel_clamp_angular)
                    self.vel_history = deque(
                        history, maxlen=self.vel_filter_window)
                    twist = Twist()
                    twist.linear.x = filtered[0]
                    twist.linear.y = filtered[1]
                    twist.angular.z = filtered[2]
                    self.queue.append((now, twist))
                    self.publish_due()
            self.last_truth = (
                t.translation.x, t.translation.y, yaw, now)
            break

    def on_scan0(self, msg: LaserScan) -> None:
        if self.drop_scan:
            return
        self.scan_pub.publish(msg)
        self.scan0_pub.publish(msg)

    def on_scan1(self, msg: LaserScan) -> None:
        if self.drop_scan or self.drop_scan1:
            return
        self.scan1_pub.publish(msg)

    def noisy(self, value: float) -> float:
        if self.noise_std <= 0.0:
            return value
        return value + self.rng.gauss(0.0, self.noise_std)

    def publish_due(self) -> None:
        if self.drop_feedback:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.stall:
            zero = Twist()
            self.feedback_pub.publish(zero)
            self.feedback_stamped_pub.publish(stamped_from_sample(now, zero))
            return
        while self.queue and now - self.queue[0][0] >= self.delay_sec:
            sample_time, sample = self.queue.popleft()
            twist = Twist()
            twist.linear.x = self.noisy(sample.linear.x)
            twist.linear.y = self.noisy(sample.linear.y)
            twist.angular.z = self.noisy(sample.angular.z)
            self.feedback_pub.publish(twist)
            self.feedback_stamped_pub.publish(
                stamped_from_sample(sample_time, twist))


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = FeedbackVelocityBridge()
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
