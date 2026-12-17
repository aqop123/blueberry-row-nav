"""ROS 2 bridge between the global manager and the legacy row_navigation."""

import json
import math
import time

from geometry_msgs.msg import Pose2D, PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_navigation_interfaces.action import TraverseRow
from blueberry_navigation_interfaces.msg import LocalizationStatus

from .row_exit_supervisor import (
    INVALID,
    RECOVERING,
    RowExitParams,
    RowExitSpec,
    RowExitSupervisor,
    effective_exit_margin,
    entry_validation_error,
)


def yaw_from_quaternion(quaternion) -> float:
    x, y, z, w = (quaternion.x, quaternion.y, quaternion.z,
                  quaternion.w)
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


class RowNavAdapterNode(Node):
    def __init__(self):
        super().__init__('row_nav_adapter')
        self._declare_parameters()

        map_file = str(self.get_parameter('map_file').value)
        if not map_file:
            raise RuntimeError('row_nav_adapter: map_file is required')
        self.map = load_map(map_file)
        self.exit_params = RowExitParams(
            row_exit_margin=float(
                self.get_parameter('row_exit_margin').value),
            exit_arrival_tol=float(
                self.get_parameter('exit_arrival_tol').value),
            aisle_capture_tol=float(
                self.get_parameter('aisle_capture_tol').value),
            max_exit_overshoot=float(
                self.get_parameter('max_exit_overshoot').value),
            max_row_lateral=float(
                self.get_parameter('max_row_lateral').value),
            stop_velocity_threshold=float(
                self.get_parameter('stop_velocity_threshold').value),
            stop_confirm_frames=int(
                self.get_parameter('stop_confirm_frames').value),
            stop_timeout=float(
                self.get_parameter('stop_timeout').value))

        self.pose = None
        self.pose_time = None
        self.loc_state = INVALID
        self.heading_initialized = False
        self.nav_state = ''
        self.nav_reason = ''
        self.nav_seq = 0
        self.perception_heading_error = 0.0
        self.feedback = (0.0, 0.0, 0.0)
        self.feedback_time = None

        self.goal_pub = self.create_publisher(
            PoseStamped, '/custom_goal', 10)
        self.safety_pub = self.create_publisher(
            Twist, '/safety_cmd', 10)
        self.create_subscription(
            Odometry, '/odometry/global', self.on_odometry, 20)
        self.create_subscription(
            LocalizationStatus, '/localization/status',
            self.on_localization, 20)
        self.create_subscription(
            String, '/navigation/state', self.on_nav_state, 20)
        self.create_subscription(
            String, '/row/observation', self.on_row_observation, 20)
        self.create_subscription(
            Twist, '/feedback_vel', self.on_feedback, 20)
        self.action_server = ActionServer(
            self, TraverseRow, '/row_traverse', self.execute_goal)

        self.get_logger().info(
            f'row_nav_adapter ready: {len(self.map.rows)} rows, '
            f'margin={self.exit_params.row_exit_margin:.2f} m')

    def _declare_parameters(self):
        defaults = {
            'map_file': ('', str),
            'row_exit_margin': (0.60, float),
            'exit_arrival_tol': (0.05, float),
            'aisle_capture_tol': (0.15, float),
            'max_exit_overshoot': (0.40, float),
            'max_row_lateral': (0.45, float),
            'robot_half_length': (0.35, float),
            'exit_wall_clearance': (0.05, float),
            'entry_position_tolerance': (0.0, float),
            'entry_heading_tolerance': (0.10, float),
            'entry_prime_distance': (0.30, float),
            'entry_prime_timeout': (25.0, float),
            'goal_accept_timeout': (5.0, float),
            'stop_velocity_threshold': (0.01, float),
            'stop_confirm_frames': (2, int),
            'stop_timeout': (3.0, float),
            'max_goal_distance': (50.0, float),
            'pose_timeout': (0.50, float),
            'control_rate': (10.0, float),
        }
        for name, (default, kind) in defaults.items():
            self.declare_parameter(name, default)

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ---------------------------------------------------------------- inputs
    def on_odometry(self, msg: Odometry):
        pose = msg.pose.pose
        self.pose = (pose.position.x, pose.position.y,
                     yaw_from_quaternion(pose.orientation))
        self.pose_time = time.monotonic()

    def on_localization(self, msg: LocalizationStatus):
        self.loc_state = int(msg.state)
        self.heading_initialized = bool(msg.heading_initialized)

    def on_nav_state(self, msg: String):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict):
            self.nav_state = str(data.get('state', ''))
            self.nav_reason = str(data.get('reason', ''))
            try:
                self.nav_seq = int(data.get('goal_seq', self.nav_seq))
            except (TypeError, ValueError):
                pass

    def on_row_observation(self, msg: String):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict):
            try:
                self.perception_heading_error = float(
                    data.get('heading_error', 0.0))
            except (TypeError, ValueError):
                pass

    def on_feedback(self, msg: Twist):
        self.feedback = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.feedback_time = time.monotonic()

    # ---------------------------------------------------------------- action
    def execute_goal(self, goal_handle):
        result = TraverseRow.Result()
        request = goal_handle.request
        row_id = request.row_id.strip()
        entry_side = request.entry_side.strip().upper()
        if row_id not in self.map.rows or entry_side not in ('A', 'B'):
            goal_handle.abort()
            result.success = False
            result.message = f'unknown row/side: {row_id}/{entry_side}'
            return result

        if not self._wait_for_pose():
            goal_handle.abort()
            result.success = False
            result.message = 'global odometry unavailable'
            return result

        exit_side = self.map.opposite_side(entry_side)
        row = self.map.rows[row_id]
        entry_point = row.entry(entry_side)
        exit_point = row.entry(exit_side)
        aisle = self.map.aisle_for_side(exit_side)
        validation = self._validate_entry(entry_side, entry_point, row)
        if validation:
            self._publish_goal(0.0)
            goal_handle.abort()
            result.success = False
            result.message = validation
            return result

        prime_distance = float(
            self.get_parameter('entry_prime_distance').value)
        if prime_distance > 0.0:
            prime_ok, prime_message = self._prime_entry(
                goal_handle, prime_distance,
                self.perception_heading_error)
            if not prime_ok:
                self._publish_goal(0.0)
                goal_handle.abort()
                result.success = False
                result.message = prime_message
                return result

        spec = RowExitSpec(
            row_id=row_id, entry_point=entry_point, exit_point=exit_point,
            row_length=row.length, travel_heading=row.heading(entry_side),
            aisle_normal=aisle.normal)
        supervisor = RowExitSupervisor(spec, self.exit_params)

        start_pose = self.pose
        distance = math.hypot(self.pose[0] - exit_point[0],
                              self.pose[1] - exit_point[1])
        configured_margin = self.exit_params.row_exit_margin
        margin = effective_exit_margin(
            configured_margin, aisle.width,
            float(self.get_parameter('robot_half_length').value),
            float(self.get_parameter('exit_wall_clearance').value))
        if margin < configured_margin - 1e-9:
            self.get_logger().warn(
                f'row_exit_margin clamped {configured_margin:.2f} -> '
                f'{margin:.2f} m for {aisle.id} width={aisle.width:.2f} m')
        goal_distance = distance + margin
        max_goal = float(self.get_parameter('max_goal_distance').value)
        if goal_distance > max_goal:
            goal_handle.abort()
            result.success = False
            result.message = (
                f'goal distance {goal_distance:.2f} m exceeds {max_goal:.2f} m')
            return result

        self.get_logger().info(
            f'row traverse {row_id}: entry={entry_side} '
            f'exit={exit_side} L_map={distance:.2f} '
            f'margin={margin:.2f} goal_x={goal_distance:.2f}')
        goal_sequence = self.nav_seq
        self._publish_goal(goal_distance)
        if not self._wait_goal_sequence(goal_handle, goal_sequence):
            goal_handle.abort()
            result.success = False
            result.message = 'row traverse goal was not accepted'
            return result

        feedback_msg = TraverseRow.Feedback()
        rate = max(1.0, float(self.get_parameter('control_rate').value))
        period = 1.0 / rate
        pose_timeout = float(self.get_parameter('pose_timeout').value)
        last_time = time.monotonic()

        while rclpy.ok():
            now = time.monotonic()
            dt = now - last_time
            last_time = now

            if goal_handle.is_cancel_requested:
                self._publish_goal(0.0)
                self._wait_for_stop()
                goal_handle.canceled()
                result.success = False
                result.message = 'canceled'
                self._fill_pose(result, start_pose)
                return result

            if self.pose is None or (
                    time.monotonic() - self.pose_time > pose_timeout):
                self._publish_goal(0.0)
                goal_handle.abort()
                result.success = False
                result.message = 'global odometry lost during row traverse'
                self._fill_pose(result, start_pose)
                return result

            output = supervisor.update(
                dt, self.pose, self.loc_state, self.nav_state,
                self.nav_reason, self.feedback)
            if output.request_zero_goal:
                self._publish_goal(0.0)
                self.get_logger().info(
                    f'row exit preemption: {output.message}')
            if output.emergency:
                self.safety_pub.publish(Twist())
                self.get_logger().error(
                    f'EMERGENCY row exit stop: {output.message}')

            feedback_msg.state = output.state
            feedback_msg.remaining_distance = float(output.remaining)
            feedback_msg.progress = float(output.progress)
            goal_handle.publish_feedback(feedback_msg)

            if output.finished:
                result.success = output.success
                result.message = output.message
                result.final_node = self.map.node_id(row_id, exit_side)
                self._fill_pose(result, start_pose)
                if output.success:
                    goal_handle.succeed()
                else:
                    goal_handle.abort()
                return result

            time.sleep(max(0.0, period - (time.monotonic() - now)))

        self._publish_goal(0.0)
        goal_handle.abort()
        result.success = False
        result.message = 'ros shutdown'
        return result

    # --------------------------------------------------------------- helpers
    def _wait_goal_sequence(self, goal_handle, sequence: int):
        deadline = time.monotonic() + float(
            self.get_parameter('goal_accept_timeout').value)
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return False
            if self.nav_seq > sequence:
                return True
            time.sleep(0.02)
        return False

    def _prime_entry(self, goal_handle, distance: float, yaw: float):
        """Enter the row briefly so row_navigation aligns to the real walls.

        A long base_link goal locked before the perception-based
        ALIGN_CENTERLINE would appear laterally offset by L*sin(heading_error)
        and cause a phantom SHIFT_Y, so the full traversal goal is only sent
        after a short entry goal has converged.
        """
        sequence = self.nav_seq
        self._publish_goal(distance, yaw)
        deadline = time.monotonic() + float(
            self.get_parameter('entry_prime_timeout').value)
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return False, 'canceled during entry alignment'
            if self.nav_seq > sequence and self.nav_state == 'IDLE' \
                    and self.nav_reason in ('GOAL_REACHED', 'ZERO_GOAL'):
                self._wait_for_stop()
                self.get_logger().info(
                    f'row entry primed: advanced {distance:.2f} m, '
                    f'heading aligned to row walls (yaw={yaw:.3f})')
                return True, ''
            if self.nav_state == 'SAFETY_STOP':
                return False, (
                    f'row entry alignment failed: {self.nav_reason}')
            time.sleep(0.02)
        return False, 'row entry alignment timed out'

    def _validate_entry(self, entry_side, entry_point, row):
        if int(self.loc_state) >= RECOVERING \
                or not self.heading_initialized:
            return 'localization is not VALID/DEGRADED at the row entry'
        entry_aisle = self.map.aisle_for_side(entry_side)
        tolerance = float(self.get_parameter(
            'entry_position_tolerance').value)
        if tolerance <= 0.0:
            tolerance = entry_aisle.entry_tolerance
        limit = float(self.get_parameter('entry_heading_tolerance').value)
        return entry_validation_error(
            self.pose, entry_point, row.heading(entry_side),
            tolerance, limit)

    def _wait_for_pose(self):
        timeout = float(self.get_parameter('pose_timeout').value)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and self.pose is None:
            if time.monotonic() > deadline:
                return False
            time.sleep(0.02)
        return True

    def _wait_for_stop(self):
        timeout = float(self.get_parameter('stop_timeout').value)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if all(abs(value) <= 0.01 for value in self.feedback):
                return True
            time.sleep(0.02)
        return False

    def _publish_goal(self, x: float, yaw: float = 0.0):
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'base_link'
        goal.pose.position.x = float(x)
        goal.pose.position.y = 0.0
        goal.pose.position.z = 0.0
        yaw = math.atan2(math.sin(float(yaw)), math.cos(float(yaw)))
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(goal)

    def _fill_pose(self, result, start_pose):
        if self.pose is not None:
            result.exit_pose = Pose2D(
                x=self.pose[0], y=self.pose[1], theta=self.pose[2])
            result.traveled_distance = math.hypot(
                self.pose[0] - start_pose[0],
                self.pose[1] - start_pose[1])


def main(args=None):
    rclpy.init(args=args)
    node = RowNavAdapterNode()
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
