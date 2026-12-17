"""ROS 2 node wiring perception, goal handling and the single-axis state machine."""

import json
import math
from collections import deque

from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool

from blueberry_row_navigation.controller.state_machine import NavigationStateMachine
from blueberry_row_navigation.goal_check.goal_check import GoalCheck
from blueberry_row_navigation.common.geometry import cloud_to_base, scan_to_base
from blueberry_row_navigation.common.serialization import observation_from_dict
from blueberry_row_navigation.common.status import NavState, Reason
from blueberry_row_navigation.odom.odom import TempOdom

from .params import declare_all


class RowNavigationNode(Node):
    def __init__(self):
        super().__init__('row_navigation')
        self.params = declare_all(self)

        self.scan_msg = None
        self.cloud_msg = None
        self.scan_time = None
        self.cloud_time = None
        self.vel_msg = None
        self.vel_time = None
        self.vel_samples = deque()
        self.last_vel_stamp = None
        self.stamped_vel_active = False
        self.goal_msg = None
        self.observation = None
        self.observation_time = None
        self.goal_check = GoalCheck(self.params)
        self.odom = TempOdom(self.params)
        self.state_machine = NavigationStateMachine(self.params, self.odom)
        self.state = NavState.IDLE
        self.reason = ''
        self.last_state = None
        self.last_reason = ''
        self.last_velocity = (0.0, 0.0, 0.0)
        self.goal_seq = 0
        # Test-only precheck hook: make the goal check see a stale scan
        # timestamp without tripping the runtime scan watchdog.  This lets the
        # acceptance suite exercise the SENSOR_TIMEOUT precheck directly.
        self.force_goal_scan_stale = False
        self.force_goal_scan_srv = self.create_service(
            SetBool, '/sim/force_goal_scan_stale',
            self.on_force_goal_scan_stale)

        self.cloud_sub = self.create_subscription(
            PointCloud2, self.params.fused_cloud_topic, self.on_cloud,
            qos_profile_sensor_data)
        # Test-only fallback: publish a single synthetic LaserScan directly.
        self.scan_sub = self.create_subscription(
            LaserScan, self.params.reference_scan_topic, self.on_scan,
            qos_profile_sensor_data)
        self.observation_sub = self.create_subscription(
            String, '/row/observation', self.on_observation, 10)
        self.vel_sub = self.create_subscription(
            Twist, self.params.feedback_vel_topic, self.on_feedback, 10)
        self.vel_stamped_sub = self.create_subscription(
            TwistStamped, self.params.feedback_vel_stamped_topic,
            self.on_feedback_stamped, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/custom_goal', self.on_goal, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/navigation/state', 10)

        self.period = 1.0 / max(self.params.control_rate, 1.0)
        self.last_tick_time = self.now_seconds()
        self.timer = self.create_timer(self.period, self.tick)

        self.get_logger().info(
            'row_navigation started at %.1f Hz' % self.params.control_rate)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_cloud(self, msg):
        now = self.now_seconds()
        self.cloud_msg = msg
        self.cloud_time = now
        self.scan_time = now

    def on_scan(self, msg):
        # Compatibility path: take over only once the fused cloud is stale,
        # not merely because a cloud arrived at least once in the past.
        now = self.now_seconds()
        if (self.cloud_time is not None
                and now - self.cloud_time <= self.params.cloud_timeout):
            return
        self.scan_msg = msg
        self.scan_time = now

    def on_feedback(self, msg):
        self.vel_msg = msg
        self.vel_time = self.now_seconds()

    def on_feedback_stamped(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        velocity = (msg.twist.linear.x, msg.twist.linear.y,
                    msg.twist.angular.z)
        self.vel_msg = msg.twist
        self.vel_samples.append((stamp, velocity))
        if len(self.vel_samples) > 1000:
            self.vel_samples.popleft()
        self.vel_time = self.now_seconds()
        self.stamped_vel_active = True

    def take_vel_samples(self):
        """Consume buffered samples using their own timestamps as dt."""
        samples = list(self.vel_samples)
        self.vel_samples.clear()
        if not samples or not self.stamped_vel_active:
            return None
        result = []
        for stamp, velocity in samples:
            if self.last_vel_stamp is None:
                self.last_vel_stamp = stamp
                continue
            dt = stamp - self.last_vel_stamp
            self.last_vel_stamp = stamp
            if dt <= 0.0 or dt > 0.5:
                self.odom.freeze_previous()
                continue
            result.append((velocity, dt))
        return result

    def on_goal(self, msg):
        self.goal_msg = msg
        self.get_logger().info(
            f'goal received: frame={msg.header.frame_id!r} '
            f'x={msg.pose.position.x:.3f} y={msg.pose.position.y:.3f}')

    def on_force_goal_scan_stale(self, request, response):
        self.force_goal_scan_stale = bool(request.data)
        response.success = True
        response.message = f'force_goal_scan_stale={self.force_goal_scan_stale}'
        return response

    def on_observation(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(data, dict):
            return
        try:
            self.observation = observation_from_dict(data)
        except (TypeError, ValueError):
            # A malformed but syntactically valid payload must not kill the
            # control node; treat it as no new observation.
            return
        self.observation_time = self.now_seconds()

    @staticmethod
    def json_value(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value

    def publish_state(self, output=None, state=None, reason=''):
        if output is not None:
            payload = {'state': output.state, 'reason': output.reason}
            payload.update(output.telemetry)
            payload['cmd'] = {'vx': output.vx, 'vy': output.vy,
                              'wz': output.wz}
        else:
            payload = {'state': state, 'reason': reason}
        payload['goal_seq'] = self.goal_seq
        payload['feedback'] = {
            'vx': self.last_velocity[0], 'vy': self.last_velocity[1],
            'wz': self.last_velocity[2]}
        if self.observation is not None:
            payload['perception'] = {
                'd_C': self.json_value(self.observation.d_C),
                'heading_error': self.json_value(
                    self.observation.heading_error),
                'percep_code': self.observation.percep_code}
        self.state_pub.publish(String(data=json.dumps(payload)))

        current = output.state if output is not None else state
        if (self.last_state is not None
                and (current != self.last_state
                     or payload['reason'] != self.last_reason)):
            self.get_logger().info(
                f'navigation state {self.last_state} -> {current} '
                f'({payload["reason"] or "-"})')
        self.last_state = current
        self.last_reason = payload['reason']
        self.state = current
        self.reason = payload['reason']
        if output is not None and output.event:
            self.get_logger().info(output.event)

    def tick(self):
        now = self.now_seconds()
        dt = now - self.last_tick_time
        self.last_tick_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = self.period

        # Do not keep a dead sensor's payload alive: a PointCloud2 can be
        # large and the fallback scan is only useful while it is fresh.
        if (self.cloud_time is not None
                and now - self.cloud_time > self.params.cloud_timeout):
            self.cloud_msg = None
        if (self.scan_time is not None
                and now - self.scan_time > self.params.scan_timeout):
            self.scan_msg = None

        if self.scan_time is None or self.vel_time is None:
            self.cmd_pub.publish(Twist())
            self.publish_state(state=NavState.IDLE,
                               reason=Reason.WAITING_SENSORS)
            return

        # A perception message that exists but has stopped updating must be
        # treated as unavailable rather than as fresh zero-error data.
        observation_ok = (
            self.observation is None
            or (self.observation_time is not None
                and now - self.observation_time
                <= self.params.observation_timeout))
        cloud_fresh = (
            self.cloud_msg is not None and self.cloud_time is not None
            and now - self.cloud_time <= self.params.cloud_timeout)
        scan_fresh = (
            self.scan_msg is not None and self.scan_time is not None
            and now - self.scan_time <= self.params.cloud_timeout)

        if self.goal_msg is not None:
            goal = self.goal_msg
            self.goal_msg = None
            observation = self.observation if observation_ok else None
            # Raw points are only needed by the swept-envelope precheck, so
            # they are projected on demand instead of being serialized by the
            # perception node on every update.
            if observation is not None:
                if cloud_fresh:
                    observation.points = cloud_to_base(self.cloud_msg)
                elif scan_fresh:
                    observation.points = scan_to_base(
                        self.scan_msg, self.params)
                else:
                    observation.points = []
            goal_scan_time = self.scan_time
            if self.force_goal_scan_stale and goal_scan_time is not None:
                goal_scan_time -= self.params.goal_scan_timeout + 1.0
            result = self.goal_check.check(
                goal, observation, now, goal_scan_time, self.vel_time)
            if observation is not None:
                # The full swept-envelope check is complete; drop the
                # projected point list rather than retaining it for the whole
                # trip.  It is rebuilt on demand for the next goal.
                observation.points = None
            if result.accepted:
                self.get_logger().info(
                    f'goal accepted: x={result.x:.3f} y={result.y:.3f} '
                    f'yaw={result.yaw:.3f} zero={result.zero_motion}')
                self.goal_seq += 1
                self.state_machine.accept_goal(result, observation, now)
            else:
                self.get_logger().warn(f'goal rejected: {result.reason}')
                self.state_machine.stop(result.reason)

        velocity = (0.0, 0.0, 0.0)
        if self.vel_msg is not None:
            velocity = (self.vel_msg.linear.x, self.vel_msg.linear.y,
                        self.vel_msg.angular.z)
        self.last_velocity = velocity
        vel_samples = self.take_vel_samples()
        scan_ok = (self.scan_time is not None
                   and now - self.scan_time <= self.params.scan_timeout)
        vel_ok = (self.vel_time is not None
                  and now - self.vel_time <= self.params.vel_timeout)
        output = self.state_machine.tick(
            now, dt, self.observation, velocity, scan_ok, vel_ok,
            observation_ok, vel_samples)

        command = Twist()
        command.linear.x = output.vx
        command.linear.y = output.vy
        command.angular.z = output.wz
        self.cmd_pub.publish(command)
        self.publish_state(output)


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
