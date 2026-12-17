"""ROS 2 action server for public aisle segments and in-place alignment."""

import math
import time

from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from blueberry_navigation_interfaces.action import FollowSegment
from blueberry_navigation_interfaces.msg import LocalizationStatus, MotionCommand

from .state_machine import (
    INVALID,
    AisleParams,
    AisleStateMachine,
    SegmentSpec,
)


def yaw_from_quaternion(quaternion) -> float:
    x = quaternion.x
    y = quaternion.y
    z = quaternion.z
    w = quaternion.w
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


class AisleControllerNode(Node):
    def __init__(self):
        super().__init__('aisle_controller')
        self.params = self._load_params()

        self.pose = None
        self.pose_time = None
        self.loc_state = INVALID
        self.heading_initialized = False
        self.feedback = (0.0, 0.0, 0.0)
        self.last_command_time = None

        self.command_pub = self.create_publisher(
            MotionCommand, '/global_motion_cmd', 20)
        self.create_subscription(
            Odometry, '/odometry/global', self.on_odometry, 20)
        self.create_subscription(
            LocalizationStatus, '/localization/status',
            self.on_localization, 20)
        self.create_subscription(
            Twist, '/feedback_vel', self.on_feedback, 20)

        self.control_rate = max(
            1.0, float(self.get_parameter('control_rate').value))
        self.action_server = ActionServer(
            self, FollowSegment, '/aisle_follow_segment',
            self.execute_goal)
        self.get_logger().info(
            f'aisle_controller ready at {self.control_rate:.1f} Hz')

    def _load_params(self) -> AisleParams:
        defaults = {
            'control_rate': (20.0, float),
            'vx_max': (0.35, float),
            'vy_max': (0.20, float),
            'wz_max': (0.40, float),
            'vx_min': (0.06, float),
            'vy_min': (0.04, float),
            'wz_min': (0.03, float),
            'acc_limit': (0.50, float),
            'decel_x': (0.30, float),
            'kp_yaw': (1.50, float),
            'kd_yaw': (0.25, float),
            'kp_x': (1.00, float),
            'kp_y': (1.20, float),
            'position_tolerance': (0.05, float),
            'lateral_tolerance': (0.10, float),
            'yaw_tolerance': (0.02, float),
            'realign_yaw_thresh': (0.08, float),
            'axis_switch_move_thresh': (0.02, float),
            'axis_switch_confirm_frames': (2, int),
            'axis_switch_timeout': (5.0, float),
            'align_confirm_frames': (3, int),
            'stop_velocity_threshold': (0.01, float),
            'stop_confirm_frames': (2, int),
            'max_lateral_corrections': (3, int),
            'max_goal_retries': (5, int),
            'max_overshoot_tolerance': (0.30, float),
            'degraded_speed_scale': (0.50, float),
            'pose_timeout': (0.5, float),
        }
        for name, (default, kind) in defaults.items():
            self.declare_parameter(name, default)

        kwargs = {}
        for name in AisleParams.__dataclass_fields__:
            kwargs[name] = self.get_parameter(name).value
        return AisleParams(**kwargs)

    # ---------------------------------------------------------------- inputs
    def on_odometry(self, msg: Odometry):
        pose = msg.pose.pose
        self.pose = (pose.position.x, pose.position.y,
                     yaw_from_quaternion(pose.orientation))
        self.pose_time = time.monotonic()

    def on_localization(self, msg: LocalizationStatus):
        self.loc_state = int(msg.state)
        self.heading_initialized = bool(msg.heading_initialized)

    def on_feedback(self, msg: Twist):
        self.feedback = (msg.linear.x, msg.linear.y, msg.angular.z)

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ---------------------------------------------------------------- action
    def execute_goal(self, goal_handle):
        request = goal_handle.request
        spec = self._segment_spec(request.segment)
        self.get_logger().info(
            f'follow segment {spec.segment_id}: '
            f'({spec.start_x:.2f},{spec.start_y:.2f}) -> '
            f'({spec.goal_x:.2f},{spec.goal_y:.2f}) '
            f'align_only={request.align_only}')

        machine = AisleStateMachine(self.params)
        machine.start(spec, bool(request.align_only))
        result = FollowSegment.Result()
        feedback_msg = FollowSegment.Feedback()

        last_time = time.monotonic()
        pose_timeout = float(self.get_parameter('pose_timeout').value)
        period = 1.0 / self.control_rate

        while rclpy.ok():
            now = time.monotonic()
            dt = now - last_time
            last_time = now

            if goal_handle.is_cancel_requested:
                self._publish_zero(request.segment.segment_id, 'CANCELED')
                goal_handle.canceled()
                result.success = False
                result.message = 'canceled'
                if self.pose is not None:
                    result.final_pose = Pose2D(
                        x=self.pose[0], y=self.pose[1], theta=self.pose[2])
                return result

            if self.pose is None or (
                    time.monotonic() - self.pose_time > pose_timeout):
                output = self._abort(
                    machine, 'global odometry unavailable', feedback_msg)
                goal_handle.publish_feedback(feedback_msg)
                self._publish_zero(request.segment.segment_id, 'POSE_TIMEOUT')
                goal_handle.abort()
                result.success = False
                result.message = output.message
                return result

            output = machine.update(
                dt, self.pose, self.feedback, self.loc_state,
                self.heading_initialized)
            self._publish_command(request.segment.segment_id, output)

            feedback_msg.state = output.state
            feedback_msg.progress = float(output.progress)
            feedback_msg.e_rem = float(output.e_rem)
            feedback_msg.e_y = float(output.e_y)
            feedback_msg.e_psi = float(output.e_psi)
            goal_handle.publish_feedback(feedback_msg)

            if output.finished:
                result.final_pose = Pose2D(
                    x=self.pose[0], y=self.pose[1], theta=self.pose[2])
                result.success = output.success
                result.message = output.message
                if output.success:
                    self._publish_zero(
                        request.segment.segment_id, 'SUCCEEDED')
                    goal_handle.succeed()
                else:
                    self._publish_zero(
                        request.segment.segment_id, 'FAILED')
                    goal_handle.abort()
                return result

            time.sleep(max(0.0, period - (time.monotonic() - now)))

        self._publish_zero(request.segment.segment_id, 'SHUTDOWN')
        goal_handle.abort()
        result.success = False
        result.message = 'ros shutdown'
        return result

    def _abort(self, machine, message, feedback_msg):
        output = machine._fail(message)
        feedback_msg.state = output.state
        feedback_msg.progress = float(output.progress)
        return output

    def _segment_spec(self, segment) -> SegmentSpec:
        start_x = float(segment.start_position.x)
        start_y = float(segment.start_position.y)
        goal_x = float(segment.goal_position.x)
        goal_y = float(segment.goal_position.y)
        heading = float(segment.target_heading)
        if not math.isfinite(heading):
            heading = math.atan2(goal_y - start_y, goal_x - start_x)
        length = float(segment.expected_length)
        if length <= 0.0:
            length = math.hypot(goal_x - start_x, goal_y - start_y)
        return SegmentSpec(
            segment_id=str(segment.segment_id), start_x=start_x,
            start_y=start_y, goal_x=goal_x, goal_y=goal_y,
            target_heading=heading, expected_length=length)

    # -------------------------------------------------------------- commands
    def _publish_command(self, segment_id, output):
        msg = MotionCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.source = MotionCommand.GLOBAL_AISLE
        msg.mode = int(output.mode)
        msg.twist.linear.x = float(output.vx)
        msg.twist.linear.y = float(output.vy)
        msg.twist.angular.z = float(output.wz)
        msg.reason = f'{segment_id}:{output.state}'
        self.command_pub.publish(msg)
        self.last_command_time = time.monotonic()

    def _publish_zero(self, segment_id, reason):
        msg = MotionCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.source = MotionCommand.GLOBAL_AISLE
        msg.mode = MotionCommand.MODE_IDLE
        msg.reason = f'{segment_id}:{reason}'
        self.command_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AisleControllerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
