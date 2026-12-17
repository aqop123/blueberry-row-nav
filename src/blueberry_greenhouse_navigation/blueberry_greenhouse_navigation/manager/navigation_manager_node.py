"""Global greenhouse task manager and action orchestration."""

import math
import threading
import time

from geometry_msgs.msg import Point, Pose2D, PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from blueberry_greenhouse_navigation.common.constants import (
    DEGRADED,
    IDLE_SOURCE,
    INVALID,
    MANAGER_STATE_ALIGN,
    MANAGER_STATE_CHECK_LOCALIZATION,
    MANAGER_STATE_DISPATCH_SEGMENT,
    MANAGER_STATE_EXECUTE_AISLE_NAV,
    MANAGER_STATE_EXECUTE_ROW_NAV,
    MANAGER_STATE_GLOBAL_PLAN,
    MANAGER_STATE_ROW_LOCAL,
    MANAGER_STATE_ROW_LOCAL_DONE,
    MANAGER_STATE_SEGMENT_COMPLETED,
    MANAGER_STATE_TURN_TO_ROW,
    NAV_IDLE,
    NAV_SAFETY_STOP,
    REASON_GOAL_REACHED,
    REASON_ZERO_GOAL,
)
from blueberry_greenhouse_navigation.common.geometry import (
    yaw_from_quaternion,
    yaw_to_quaternion_z_w,
)
from blueberry_greenhouse_navigation.common.parameters import (
    declare_parameters,
)
from blueberry_greenhouse_navigation.common.status_message import (
    parse_navigation_status,
)
from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_navigation_interfaces.action import (
    FollowSegment,
    GreenhouseNavigate,
    TraverseRow,
)
from blueberry_navigation_interfaces.msg import (
    LocalizationStatus,
    MotionCommand,
    PathSegment,
)
from blueberry_navigation_interfaces.srv import (
    PlanPath,
    SelectMotionSource,
)

from .manager_core import (
    ARRIVE_AT_ENTRY,
    ROW_LOCAL,
    TRAVERSE_ROW,
    TaskTracker,
    derive_entry_side,
    derive_final_node,
    row_local_goal_valid,
)


class TaskCanceled(Exception):
    pass


class TaskFailed(Exception):
    pass


class NavigationManagerNode(Node):
    def __init__(self):
        super().__init__('navigation_manager')
        self._declare_parameters()
        self._validate_parameters()

        map_file = str(self.get_parameter('map_file').value)
        if not map_file:
            raise RuntimeError('navigation_manager: map_file is required')
        self.map = load_map(map_file)

        self.pose = None
        self.pose_time = None
        self.loc_state = INVALID
        self.heading_initialized = False
        self.feedback = (0.0, 0.0, 0.0)
        self.feedback_time = None
        self.nav_state = ''
        self.nav_reason = ''
        self.nav_seq = 0
        self._nav_event = threading.Event()
        self._feedback_event = threading.Event()
        self._localization_event = threading.Event()

        self._goal_lock = threading.Lock()
        self._busy = False
        self._task_handle = None
        self._active_child = None
        self._tracker = None
        self._state = NAV_IDLE
        self._segment_id = ''

        self.create_subscription(
            Odometry, '/odometry/global', self.on_odometry, 20)
        self.create_subscription(
            LocalizationStatus, '/localization/status',
            self.on_localization, 20)
        self.create_subscription(
            Twist, '/feedback_vel', self.on_feedback, 20)
        self.create_subscription(
            String, '/navigation/state', self.on_nav_state, 20)

        self.plan_client = self.create_client(
            PlanPath, '/global_planner/plan')
        self.source_client = self.create_client(
            SelectMotionSource, '/motion_arbiter/select_source')
        self.aisle_client = ActionClient(
            self, FollowSegment, '/aisle_follow_segment')
        self.row_client = ActionClient(
            self, TraverseRow, '/row_traverse')
        self.goal_pub = self.create_publisher(
            PoseStamped, '/custom_goal', 10)
        self.action_server = ActionServer(
            self, GreenhouseNavigate, '/greenhouse_navigate',
            execute_callback=self.execute_goal,
            goal_callback=self._goal_callback)
        self.get_logger().info(
            f'navigation_manager ready: {len(self.map.rows)} rows')

    def _declare_parameters(self):
        declare_parameters(self, {
            'map_file': '',
            'localization_timeout': 10.0,
            'pose_timeout': 0.50,
            'service_timeout': 5.0,
            'align_timeout': 30.0,
            'stop_timeout': 3.0,
            'min_speed_for_timeout': 0.05,
            'row_local_timeout': 60.0,
            'row_goal_accept_timeout': 5.0,
            'row_local_release_delay': 0.3,
            'feedback_timeout': 0.50,
        })

    def _validate_parameters(self):
        positive = (
            'localization_timeout', 'pose_timeout', 'service_timeout',
            'align_timeout', 'stop_timeout', 'min_speed_for_timeout',
            'row_local_timeout', 'row_goal_accept_timeout',
            'feedback_timeout',
        )
        for name in positive:
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise RuntimeError(
                    f'navigation_manager: parameter {name} must be finite '
                    f'and > 0 (got {value!r})')
        delay = float(self.get_parameter('row_local_release_delay').value)
        if not math.isfinite(delay) or delay < 0.0:
            raise RuntimeError(
                'navigation_manager: row_local_release_delay must be finite '
                f'and >= 0 (got {delay!r})')

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ---------------------------------------------------------------- inputs
    def on_odometry(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        self.pose = (pose.position.x, pose.position.y, yaw)
        self.pose_time = time.monotonic()
        self._localization_event.set()

    def on_localization(self, msg: LocalizationStatus):
        self.loc_state = int(msg.state)
        self.heading_initialized = bool(msg.heading_initialized)
        self._localization_event.set()

    def on_feedback(self, msg: Twist):
        self.feedback = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.feedback_time = time.monotonic()
        self._feedback_event.set()

    def on_nav_state(self, msg: String):
        status = parse_navigation_status(msg.data, self.nav_seq)
        if status is None:
            return
        self.nav_state = status.state
        self.nav_reason = status.reason
        self.nav_seq = status.goal_seq
        self._nav_event.set()

    # ---------------------------------------------------------------- action
    def _goal_callback(self, goal_request):
        with self._goal_lock:
            if self._busy:
                self.get_logger().warn(
                    'rejecting concurrent greenhouse navigate goal')
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def execute_goal(self, goal_handle):
        self._task_handle = goal_handle
        try:
            return self._run_task(goal_handle)
        except TaskCanceled:
            return self._finish_cancel(goal_handle)
        except TaskFailed as exc:
            return self._finish_failure(goal_handle, str(exc))
        except Exception as exc:  # pragma: no cover - defensive
            self.get_logger().error(f'unexpected manager error: {exc}')
            return self._finish_failure(goal_handle, f'internal error: {exc}')
        finally:
            with self._goal_lock:
                self._busy = False
            self._task_handle = None
            self._active_child = None

    def _run_task(self, goal_handle):
        request = goal_handle.request
        row_id = request.target_row_id.strip()
        entry_side = request.entry_side.strip().upper()
        task_mode = int(request.task_mode)
        if task_mode == ROW_LOCAL:
            return self._run_row_local(goal_handle, request)
        if row_id not in self.map.rows:
            raise TaskFailed(f'unknown target row: {row_id}')
        if entry_side not in ('A', 'B'):
            raise TaskFailed(f'unknown entry side: {request.entry_side!r}')
        if task_mode not in (ARRIVE_AT_ENTRY, TRAVERSE_ROW):
            raise TaskFailed(f'unknown task mode: {task_mode}')

        self._publish_feedback(
            goal_handle, MANAGER_STATE_CHECK_LOCALIZATION, '', 0.0)
        self._check_localization()
        pose = self.pose

        self._publish_feedback(
            goal_handle, MANAGER_STATE_GLOBAL_PLAN, '', 0.0)
        segments = self._plan(pose, row_id, entry_side, task_mode)
        tracker = TaskTracker(segments)
        self._tracker = tracker
        self.get_logger().info(
            f'plan for {row_id}/{entry_side} mode={task_mode}: '
            f'{[segment.segment_id for segment in segments]}')

        while tracker.begin_segment():
            segment = tracker.current()
            self._segment_id = str(segment.segment_id)
            self._publish_feedback(
                goal_handle, MANAGER_STATE_DISPATCH_SEGMENT,
                self._segment_id, tracker.overall_progress)
            if int(segment.segment_type) == PathSegment.AISLE_SEGMENT:
                self._publish_feedback(
                    goal_handle, MANAGER_STATE_EXECUTE_AISLE_NAV,
                    self._segment_id, tracker.overall_progress)
                self._execute_aisle(goal_handle, segment, tracker)
            else:
                self._execute_row(goal_handle, segment, tracker)
            self._publish_feedback(
                goal_handle, MANAGER_STATE_SEGMENT_COMPLETED,
                self._segment_id, tracker.overall_progress)
            tracker.complete_segment()

        if task_mode == ARRIVE_AT_ENTRY:
            self._publish_feedback(
                goal_handle, MANAGER_STATE_TURN_TO_ROW, self._segment_id,
                tracker.overall_progress)
            heading = self.map.rows[row_id].heading(entry_side)
            self._align_to(goal_handle, heading, 'final_entry_align')

        self._select_source(IDLE_SOURCE)
        result = GreenhouseNavigate.Result()
        result.success = True
        result.message = 'navigation completed'
        result.final_node = derive_final_node(
            segments, row_id, entry_side, task_mode, self.map)
        goal_handle.succeed()
        self.get_logger().info(
            f'task succeeded: {row_id}/{entry_side} -> {result.final_node}')
        return result

    # ------------------------------------------------------------ row-local
    def _run_row_local(self, goal_handle, request):
        local_goal = request.row_local_goal
        if not row_local_goal_valid(local_goal):
            result = GreenhouseNavigate.Result()
            result.success = False
            result.message = 'row_local_goal contains NaN/Inf'
            result.final_node = ''
            goal_handle.abort()
            return result

        self._segment_id = MANAGER_STATE_ROW_LOCAL
        self._publish_feedback(
            goal_handle, MANAGER_STATE_ROW_LOCAL,
            MANAGER_STATE_ROW_LOCAL, 0.0)
        try:
            self._select_source(MotionCommand.ROW_NAV)
            if not self._wait_zero_feedback(1.0):
                raise TaskFailed(
                    'feedback did not reach zero before row-local goal')
            sequence = self.nav_seq
            self._publish_row_goal(local_goal)
            if not self._wait_row_goal_sequence(sequence):
                raise TaskFailed('row-local goal was not accepted')

            deadline = time.monotonic() + float(
                self.get_parameter('row_local_timeout').value)
            event = self._nav_event
            while rclpy.ok():
                event.clear()
                self._raise_if_canceled()
                if self.nav_seq > sequence and self.nav_state == NAV_IDLE \
                        and self.nav_reason in (REASON_GOAL_REACHED,
                                                REASON_ZERO_GOAL):
                    self._publish_feedback(
                        goal_handle, MANAGER_STATE_ROW_LOCAL_DONE,
                        MANAGER_STATE_ROW_LOCAL, 1.0)
                    result = GreenhouseNavigate.Result()
                    result.success = True
                    result.message = 'row-local goal reached'
                    result.final_node = ''
                    goal_handle.succeed()
                    self.get_logger().info('row-local goal reached')
                    return result
                if self.nav_state == NAV_SAFETY_STOP:
                    raise TaskFailed(
                        f'row navigation stopped: '
                        f'{self.nav_reason or "unknown reason"}')
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TaskFailed('row-local goal timed out')
                event.wait(min(remaining, 0.05))
            raise TaskFailed('ros shutdown during row-local navigation')
        finally:
            delay = float(self.get_parameter('row_local_release_delay').value)
            if delay > 0.0:
                time.sleep(delay)
            try:
                self._select_source(IDLE_SOURCE)
            except TaskFailed as exc:
                self.get_logger().warn(f'could not release ROW_NAV: {exc}')

    def _publish_row_goal(self, local_goal):
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'base_link'
        goal.pose.position.x = float(local_goal.x)
        goal.pose.position.y = float(local_goal.y)
        goal.pose.position.z = 0.0
        qz, qw = yaw_to_quaternion_z_w(float(local_goal.theta))
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 0.0
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw
        self.goal_pub.publish(goal)

    def _wait_row_goal_sequence(self, sequence: int):
        deadline = time.monotonic() + float(
            self.get_parameter('row_goal_accept_timeout').value)
        event = self._nav_event
        while rclpy.ok():
            event.clear()
            self._raise_if_canceled()
            if self.nav_seq > sequence:
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            event.wait(min(remaining, 0.05))
        return False

    def _feedback_is_zero_and_fresh(self) -> bool:
        if self.feedback_time is None:
            return False
        feedback_timeout = float(
            self.get_parameter('feedback_timeout').value)
        if time.monotonic() - self.feedback_time > feedback_timeout:
            return False
        return all(abs(value) <= 0.01 for value in self.feedback)

    def _wait_zero_feedback(self, timeout: float):
        deadline = time.monotonic() + max(0.0, timeout)
        event = self._feedback_event
        while rclpy.ok():
            event.clear()
            if self._feedback_is_zero_and_fresh():
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            event.wait(min(remaining, 0.05))
        return False

    # ---------------------------------------------------------------- phases
    def _wait_localization_ready(self):
        deadline = time.monotonic() + float(
            self.get_parameter('localization_timeout').value)
        pose_timeout = float(self.get_parameter('pose_timeout').value)
        event = self._localization_event
        while True:
            event.clear()
            self._raise_if_canceled()
            fresh = (
                self.pose is not None and self.pose_time is not None
                and time.monotonic() - self.pose_time <= pose_timeout)
            if fresh and self.loc_state <= DEGRADED:
                if not self.heading_initialized:
                    raise TaskFailed(
                        'single-antenna heading is not initialized; inject '
                        'an initial heading or run the straight-line COG '
                        'calibration before an automatic task')
                return
            if int(self.loc_state) == INVALID \
                    and not self.heading_initialized:
                raise TaskFailed(
                    'localization INVALID and heading not initialized')
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TaskFailed(
                    f'localization not ready (state={self.loc_state})')
            if not rclpy.ok():
                raise TaskCanceled()
            event.wait(min(remaining, 0.05))

    def _check_localization(self):
        self._wait_localization_ready()

    def _plan(self, pose, row_id, entry_side, task_mode):
        if not self.plan_client.wait_for_service(
                timeout_sec=float(self.get_parameter('service_timeout').value)):
            raise TaskFailed('/global_planner/plan is not available')
        request = PlanPath.Request()
        request.start = Pose2D(
            x=float(pose[0]), y=float(pose[1]), theta=float(pose[2]))
        request.target_row_id = row_id
        request.entry_side = entry_side
        request.task_mode = int(task_mode)
        request.goal_node = ''
        response = self._call_service(self.plan_client, request)
        if response is None:
            raise TaskFailed('global planner call failed')
        if not response.success:
            raise TaskFailed(f'planning failed: {response.message}')
        return list(response.segments)

    def _execute_aisle(self, goal_handle, segment, tracker):
        # After a row with a transient RTK outage the task must wait for a
        # healthy fix before re-entering the public aisle.
        self._wait_localization_ready()
        self._select_source(MotionCommand.GLOBAL_AISLE)
        timeout = self._segment_timeout(float(segment.expected_length))
        result = self._send_follow_segment(
            goal_handle, segment, False, timeout, tracker)
        if not result.success:
            raise TaskFailed(
                f'aisle segment {segment.segment_id} failed: '
                f'{result.message}')

    def _execute_row(self, goal_handle, segment, tracker):
        entry_side = derive_entry_side(segment)
        if entry_side not in ('A', 'B'):
            raise TaskFailed(
                f'cannot derive row entry side from {segment.start_node}')

        self._publish_feedback(
            goal_handle, MANAGER_STATE_TURN_TO_ROW, str(segment.segment_id),
            tracker.overall_progress)
        self._align_to(goal_handle, float(segment.target_heading),
                       str(segment.segment_id))

        self._select_source(MotionCommand.ROW_NAV)
        self._publish_feedback(
            goal_handle, MANAGER_STATE_EXECUTE_ROW_NAV,
            str(segment.segment_id), tracker.overall_progress)
        goal = TraverseRow.Goal()
        goal.row_id = str(segment.corridor_id)
        goal.entry_side = entry_side
        timeout = self._segment_timeout(float(segment.expected_length))
        result = self._send_action(
            goal_handle, self.row_client, goal, timeout, tracker)
        if not result.success:
            raise TaskFailed(
                f'row segment {segment.segment_id} failed: {result.message}')

    def _align_to(self, goal_handle, heading, segment_id):
        self._wait_localization_ready()
        self._select_source(MotionCommand.GLOBAL_AISLE)
        pose = self.pose if self.pose is not None else (0.0, 0.0, 0.0)
        segment = PathSegment()
        segment.segment_id = f'align:{segment_id}'
        segment.segment_type = PathSegment.AISLE_SEGMENT
        segment.corridor_id = ''
        segment.start_node = ''
        segment.goal_node = ''
        segment.start_position = Point(x=pose[0], y=pose[1], z=0.0)
        segment.goal_position = Point(x=pose[0], y=pose[1], z=0.0)
        segment.target_heading = float(heading)
        segment.expected_length = 0.0
        result = self._send_follow_segment(
            goal_handle, segment, True,
            float(self.get_parameter('align_timeout').value), None)
        if not result.success:
            raise TaskFailed(f'alignment failed: {result.message}')

    # --------------------------------------------------------------- actions
    def _send_follow_segment(self, goal_handle, segment, align_only,
                             timeout, tracker):
        goal = FollowSegment.Goal()
        goal.segment = segment
        goal.align_only = bool(align_only)
        return self._send_action(
            goal_handle, self.aisle_client, goal, timeout, tracker,
            align_only=align_only)

    def _send_action(self, goal_handle, client, goal, timeout, tracker,
                     align_only=False):
        if not client.wait_for_server(
                timeout_sec=float(self.get_parameter('service_timeout').value)):
            raise TaskFailed(f'{client} action server is not available')

        def on_feedback(message):
            progress = getattr(message.feedback, 'progress', 0.0)
            if tracker is not None:
                tracker.update_child(progress)
            self._publish_feedback(
                goal_handle,
                MANAGER_STATE_ALIGN if align_only else self._state,
                self._segment_id,
                tracker.overall_progress if tracker is not None else 0.0)

        future = client.send_goal_async(goal, feedback_callback=on_feedback)
        if not self._wait_future(future, float(
                self.get_parameter('service_timeout').value)):
            raise TaskFailed('goal was not accepted in time')
        child = future.result()
        if child is None or not child.accepted:
            raise TaskFailed('action goal rejected')
        self._active_child = child
        result_future = child.get_result_async()
        if not self._wait_future(result_future, timeout):
            child.cancel_goal_async()
            raise TaskFailed('action timed out')
        self._active_child = None
        return result_future.result().result

    def _call_service(self, client, request):
        future = client.call_async(request)
        if not self._wait_future(
                future, float(self.get_parameter('service_timeout').value)):
            return None
        return future.result()

    def _select_source(self, source):
        if not self.source_client.wait_for_service(
                timeout_sec=float(self.get_parameter('service_timeout').value)):
            raise TaskFailed('/motion_arbiter/select_source is not available')
        request = SelectMotionSource.Request()
        request.source = int(source)
        response = self._call_service(self.source_client, request)
        if response is None:
            raise TaskFailed('motion source selection timed out')
        if not response.success:
            raise TaskFailed(f'motion source selection failed: '
                             f'{response.message}')
        return response

    # -------------------------------------------------------------- feedback
    def _publish_feedback(self, goal_handle, state, segment_id, progress):
        self._state = state
        feedback = GreenhouseNavigate.Feedback()
        feedback.current_state = state
        feedback.current_segment = segment_id
        feedback.progress = float(max(0.0, min(1.0, progress)))
        try:
            goal_handle.publish_feedback(feedback)
        except Exception:
            pass

    # --------------------------------------------------------------- cancel
    def _raise_if_canceled(self):
        if self._task_handle is not None \
                and self._task_handle.is_cancel_requested:
            raise TaskCanceled()

    def _wait_future(self, future, timeout):
        deadline = time.monotonic() + max(0.1, timeout)
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        while not future.done():
            event.clear()
            if future.done():
                return True
            self._raise_if_canceled()
            if not rclpy.ok():
                raise TaskCanceled()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            event.wait(min(remaining, 0.05))
        return True

    def _finish_cancel(self, goal_handle):
        self.get_logger().info('greenhouse task canceled')
        self._stop_everything()
        result = GreenhouseNavigate.Result()
        result.success = False
        result.message = 'canceled'
        result.final_node = ''
        goal_handle.canceled()
        return result

    def _finish_failure(self, goal_handle, message):
        self.get_logger().error(f'greenhouse task failed: {message}')
        self._stop_everything()
        result = GreenhouseNavigate.Result()
        result.success = False
        result.message = message
        result.final_node = ''
        goal_handle.abort()
        return result

    def _stop_everything(self):
        child = self._active_child
        self._active_child = None
        if child is not None:
            try:
                child.cancel_goal_async()
            except Exception:
                pass
        self._publish_zero_goal()
        timeout = float(self.get_parameter('stop_timeout').value)
        if not self._wait_zero_feedback(timeout):
            self.get_logger().warn(
                'timed out waiting for fresh zero velocity feedback')
        try:
            self._request_select_idle()
        except Exception as exc:
            self.get_logger().warn(f'could not select IDLE: {exc}')

    def _request_select_idle(self):
        request = SelectMotionSource.Request()
        request.source = IDLE_SOURCE
        future = self.source_client.call_async(request)
        deadline = time.monotonic() + 2.0
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        while not future.done():
            event.clear()
            if future.done():
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            event.wait(min(remaining, 0.05))

    def _publish_zero_goal(self):
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'base_link'
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def _segment_timeout(self, length):
        speed = max(0.01, float(
            self.get_parameter('min_speed_for_timeout').value))
        return 30.0 + max(0.0, length) / speed


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManagerNode()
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
