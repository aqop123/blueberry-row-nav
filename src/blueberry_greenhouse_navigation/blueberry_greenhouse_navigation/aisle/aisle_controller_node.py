"""ROS 2 action server for public aisle segments and in-place alignment."""

import math
import threading
import time

from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from blueberry_navigation_interfaces.action import FollowSegment
from blueberry_navigation_interfaces.msg import LocalizationStatus, MotionCommand

from blueberry_greenhouse_navigation.common.geometry import (
    yaw_from_quaternion,
)
from blueberry_greenhouse_navigation.common.parameters import (
    declare_dataclass_parameters,
    declare_parameters,
    load_dataclass_parameters,
)
from .state_machine import (
    INVALID,
    AisleParams,
    AisleStateMachine,
    SegmentSpec,
)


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
        self._goal_lock = threading.Lock()
        self._busy = False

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
            execute_callback=self.execute_goal,
            goal_callback=self._goal_callback)
        self.get_logger().info(
            f'aisle_controller ready at {self.control_rate:.1f} Hz')

    def _load_params(self) -> AisleParams:
        declare_parameters(self, {
            'control_rate': 20.0,
            'pose_timeout': 0.5,
        })
        declare_dataclass_parameters(self, AisleParams)

        for name in ('control_rate', 'pose_timeout'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise RuntimeError(
                    f'aisle_controller: parameter {name} must be finite '
                    f'and > 0 (got {value!r})')
        try:
            return load_dataclass_parameters(self, AisleParams).validate()
        except (TypeError, ValueError) as exc:
            raise RuntimeError(
                f'aisle_controller: invalid parameter configuration: {exc}'
            ) from exc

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
    def _goal_callback(self, goal_request):
        with self._goal_lock:
            if self._busy:
                self.get_logger().warn(
                    'rejecting concurrent aisle follow_segment goal')
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def execute_goal(self, goal_handle):
        try:
            return self._execute_goal(goal_handle)
        finally:
            with self._goal_lock:
                self._busy = False

    def _execute_goal(self, goal_handle):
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

        last_time = self.now_seconds()
        pose_timeout = float(self.get_parameter('pose_timeout').value)
        period = 1.0 / self.control_rate

        while rclpy.ok():
            cycle_start = time.monotonic()
            now = self.now_seconds()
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

            if self.pose is None or self.pose_time is None or (
                    time.monotonic() - self.pose_time > pose_timeout):
                output = self._abort(
                    machine, 'global odometry unavailable', feedback_msg)
                goal_handle.publish_feedback(feedback_msg)
                self._publish_zero(request.segment.segment_id, 'POSE_TIMEOUT')
                goal_handle.abort()
                result.success = False
                result.message = output.message
                return result

            if not math.isfinite(dt) or dt <= 0.0:
                time.sleep(max(0.0, period - (time.monotonic() - cycle_start)))
                continue
            if dt > 0.5:
                dt = period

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

            time.sleep(max(0.0, period - (time.monotonic() - cycle_start)))

        self._publish_zero(request.segment.segment_id, 'SHUTDOWN')
        goal_handle.abort()
        result.success = False
        result.message = 'ros shutdown'
        return result

    def _abort(self, machine, message, feedback_msg):
        output = machine.fail(message)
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
