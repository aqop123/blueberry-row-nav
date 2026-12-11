"""Automated Gazebo acceptance cases and ground-truth error statistics."""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage

# Maximum coasting distance allowed after the final zero command is issued.
STOP_TRAVEL_LIMIT = 0.05


def quaternion_yaw(quaternion):
    x, y, z, w = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def command_axes(twist, threshold=1e-6):
    """Return the names of the axes carrying a non-zero command."""
    values = (
        ('x', twist.linear.x),
        ('y', twist.linear.y),
        ('z', twist.angular.z),
    )
    return tuple(name for name, value in values if abs(value) > threshold)


def yaw_error(start, final, goal_yaw):
    """Yaw remaining after a goal expressed in the start body frame."""
    return normalize_angle(final[2] - start[2] - goal_yaw)


class SimTestRunner(Node):
    def __init__(self, frame_id='base_link'):
        super().__init__('sim_test_runner')
        self.state = {'state': 'UNKNOWN', 'reason': ''}
        self.observation = {}
        self.truth = None
        self.max_command = 0.0
        self.last_command = 0.0
        self.command_axes_seen = set()
        self.axis_violations = 0
        self.seen_codes = set()
        self.degraded_seen = False
        self.track_clearance = False
        self.min_clearance = float('inf')
        self.stop_truth = None
        self.stop_state_seen = False
        self.stop_travel_telemetry = None
        self.stop_error_telemetry = None
        self.declare_parameter('frame_id', frame_id)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.create_subscription(String, '/navigation/state', self.on_state, 10)
        self.create_subscription(String, '/row/observation', self.on_observation, 10)
        self.declare_parameter('robot_namespace', 'do100_0000')
        namespace = str(self.get_parameter('robot_namespace').value).strip('/')
        self.create_subscription(
            Twist, f'/{namespace}/cmd_vel', self.on_command, 10)
        self.create_subscription(TFMessage, '/sim/ground_truth_tf', self.on_tf, 10)
        self.create_subscription(
            PointCloud2, '/lidar/points_fused', self.on_cloud,
            qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(PoseStamped, '/custom_goal', 10)
        self.fault_clients = {
            name: self.create_client(SetBool, '/sim/' + name)
            for name in (
                'drop_feedback', 'drop_scan', 'drop_scan1', 'drop_perception',
                'drop_cloud', 'simulate_stall', 'force_conf_slow',
                'force_conf_stop', 'force_width_abnormal', 'force_side_left',
                'force_side_right', 'force_left_wall', 'force_right_wall',
                'force_front_blocked', 'force_goal_scan_stale')
        }

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except json.JSONDecodeError:
            self.state = {'state': msg.data, 'reason': ''}
        # The stop pose must be captured at the instant the final zero
        # command is issued, not when SETTLING starts: SETTLING still ramps
        # the last command down at acc_limit.  stop_command_pending flips to
        # False exactly when that ramp completes.
        cmd = self.state.get('cmd') or {}
        zero_cmd = all(
            abs(cmd.get(axis, 0.0)) < 1e-6 for axis in ('vx', 'vy', 'wz'))
        stop_issued = (
            not self.state.get('stop_command_pending', True) or zero_cmd)
        # Refresh on every zero-command tick: SETTLING can start another
        # correction move, in which case only the last zero command matters.
        if (self.state.get('state') == 'SETTLING' and stop_issued
                and self.truth is not None):
            self.stop_state_seen = True
            self.stop_truth = tuple(self.truth)
        elif (self.state.get('state') == 'IDLE'
              and self.state.get('reason') == 'GOAL_REACHED'):
            self.stop_travel_telemetry = self.state.get('stop_travel')
            self.stop_error_telemetry = self.state.get('stop_error')

    def stop_report(self):
        """Coast distance after the zero command, from truth and telemetry."""
        truth_travel = None
        if (self.stop_state_seen and self.stop_truth is not None
                and self.truth is not None):
            truth_travel = math.hypot(
                self.truth[0] - self.stop_truth[0],
                self.truth[1] - self.stop_truth[1])
        return truth_travel, self.stop_travel_telemetry, self.stop_error_telemetry

    def on_observation(self, msg):
        try:
            self.observation = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        code = self.observation.get('percep_code')
        if code:
            self.seen_codes.add(code)
        scale = self.observation.get('speed_scale')
        if (code in ('RIGHT_LOST', 'LEFT_LOST', 'CONF_SLOW')
                and isinstance(scale, (int, float))
                and scale <= 0.55):
            self.degraded_seen = True

    def on_command(self, msg):
        self.last_command = max(
            abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))
        self.max_command = max(
            self.max_command, abs(msg.linear.x), abs(msg.linear.y),
            abs(msg.angular.z))
        axes = command_axes(msg)
        self.command_axes_seen.update(axes)
        if len(axes) > 1:
            self.axis_violations += 1

    def on_cloud(self, msg):
        """Track the minimum body-frame obstacle clearance for TC-35."""
        if not self.track_clearance:
            return
        try:
            data = point_cloud2.read_points(
                msg, field_names=('x', 'y'), skip_nans=False)
        except (ValueError, TypeError, IndexError, AssertionError):
            return
        if data.size == 0 or data.dtype.names is None:
            return
        x = np.asarray(data['x'], dtype=float)
        y = np.asarray(data['y'], dtype=float)
        valid = np.isfinite(x) & np.isfinite(y)
        if not valid.any():
            return
        distance = np.hypot(x[valid], y[valid])
        distance = distance[distance > 1e-3]
        if distance.size:
            self.min_clearance = min(
                self.min_clearance, float(distance.min()))

    def on_tf(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id.endswith('/robot'):
                position = transform.transform.translation
                self.truth = (position.x, position.y,
                              quaternion_yaw(transform.transform.rotation))
                break

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy_ok():
            rclpy_spin_once(self, timeout_sec=0.05)

    def wait_for(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy_ok():
            if predicate():
                return True
            rclpy_spin_once(self, timeout_sec=0.05)
        return False

    def call_service(self, name, data, timeout=10.0):
        """Call a fault service, spinning while discovery completes."""
        client = self.fault_clients[name]
        end = time.monotonic() + timeout
        while (not client.service_is_ready()
               and time.monotonic() < end and rclpy_ok()):
            rclpy_spin_once(self, timeout_sec=0.05)
        if not client.service_is_ready():
            return None
        future = client.call_async(SetBool.Request(data=data))
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end and rclpy_ok():
            rclpy_spin_once(self, timeout_sec=0.05)
        if not future.done():
            future.cancel()
            return None
        return future.result()

    def send_goal(self, x, y, yaw, frame_id=None):
        goal = PoseStamped()
        goal.header.frame_id = frame_id or self.frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self.goal_pub.publish(goal)

    def wait_ready(self, timeout=30.0):
        ready = self.wait_for(
            lambda: self.truth is not None
            and self.state.get('reason') != 'WAITING_SENSORS'
            and bool(self.observation)
            and self.goal_pub.get_subscription_count() > 0, timeout)
        if ready:
            self.spin_for(0.5)
        return ready

    def send_goal_until_active(self, goal):
        # A previous case may have left GOAL_REACHED or SAFETY_STOP latched in
        # /navigation/state.  Reset with a legal zero goal first so that only
        # this case's goal_seq (accepted) or fresh SAFETY_STOP (rejected) can
        # satisfy the wait below.
        for _ in range(5):
            self.send_goal(0.0, 0.0, 0.0, frame_id='base_link')
            if self.wait_for(
                    lambda: self.state.get('reason') == 'ZERO_GOAL', 1.0):
                break
            self.spin_for(0.2)
        baseline = self.state.get('goal_seq', 0)
        for _ in range(5):
            self.send_goal(*goal)
            if self.wait_for(
                    lambda: self.state.get('goal_seq', 0) > baseline
                    or self.state.get('state') == 'SAFETY_STOP', 1.0):
                return
            self.spin_for(0.5)

    def body_error(self, start, goal_x, goal_y):
        dx = self.truth[0] - start[0]
        dy = self.truth[1] - start[1]
        yaw = start[2]
        ex = math.cos(yaw) * dx + math.sin(yaw) * dy - goal_x
        ey = -math.sin(yaw) * dx + math.cos(yaw) * dy - goal_y
        return math.hypot(ex, ey), ex, ey

    def run_case(self, case, goal, timeout, fault=None,
                 expect_reason='GOAL_LIMIT_EXCEEDED'):
        self.max_command = 0.0
        self.last_command = 0.0
        self.command_axes_seen.clear()
        self.axis_violations = 0
        self.seen_codes.clear()
        self.degraded_seen = False
        self.track_clearance = False
        self.min_clearance = float('inf')
        self.stop_truth = None
        self.stop_state_seen = False
        self.stop_travel_telemetry = None
        self.stop_error_telemetry = None
        if not self.wait_ready():
            return self.result(case, False, 'simulation not ready')
        start = tuple(self.truth)
        started = time.monotonic()
        # Cases whose fault or perception override must be active before the
        # goal is checked.  These are keyed by fault name because several
        # acceptance cases reuse a runner case (e.g. TC-19/TC-20 run the
        # TC-10 precheck branch).  Faults that are injected mid-motion after
        # the robot starts moving are deliberately excluded.
        pre_inject_faults = {
            'force_conf_slow', 'force_side_left', 'force_side_right',
            'force_left_wall', 'force_right_wall',
        }
        pre_injected = False
        pre_inject = (
            fault in pre_inject_faults
            or (fault == 'simulate_stall' and case == 'TC-23'))
        if pre_inject:
            for _ in range(3):
                response = self.call_service(fault, True)
                pre_injected = bool(
                    response is not None and response.success)
                if pre_injected:
                    break
                self.spin_for(1.0)
        if case == 'TC-35':
            self.track_clearance = True
        d_C0 = None
        if case == 'TC-36':
            # Plan A keeps the relative-displacement goal contract: starting
            # from a lateral offset and ending on the row centre means the
            # lateral goal component is the perceived offset d_C at t0.
            d_C0 = self.observation.get('d_C')
            if not isinstance(d_C0, (int, float)) or not math.isfinite(d_C0):
                return self.result(case, False, f'no valid initial d_C: {d_C0}')
            goal = (goal[0], float(d_C0), goal[2])
        # TC-21 drops the scan first and then sends the goal, so it must not
        # go through the usual zero-goal reset loop.
        if case != 'TC-21':
            self.send_goal_until_active(goal)
        notes = []

        if case == 'TC-01':
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'ZERO_GOAL', timeout)
            self.spin_for(1.0)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            passed = ok and error < 0.02 and self.max_command < 1e-6
            notes.append(f'displacement={error:.4f} m')
        elif case in ('TC-02', 'TC-12'):
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            truth_travel, tel_travel, _ = self.stop_report()
            # The stop-distance check only applies when a zero command was
            # actually observed; a safety stop never reaches this branch.
            coast_ok = (truth_travel is None
                        or truth_travel < STOP_TRAVEL_LIMIT)
            passed = ok and error < 0.05 and coast_ok
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            if truth_travel is not None:
                notes.append(
                    f'stop_travel={truth_travel:.4f} m '
                    f'(telemetry={tel_travel:.4f} m)')
        elif case in ('TC-03', 'TC-04'):
            ok = self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP', timeout)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            passed = ok and self.max_command < 1e-6 and error < 0.05
            notes.append(f'reason={self.state.get("reason")}')
        elif case == 'TC-05':
            def done():
                return ('RIGHT_LOST' in self.seen_codes
                        and self.state.get('state') == 'SAFETY_STOP'
                        and self.state.get('reason') == 'BOTH_LOST')
            ok = self.wait_for(done, timeout)
            passed = ok
            notes.append(f'codes={sorted(self.seen_codes)}')
        elif case in ('TC-05A', 'TC-05a'):
            # Single-side loss must keep the row following degraded (50%) and
            # still reach a goal placed inside the missing-crop gap.
            right_lost = self.wait_for(
                lambda: 'RIGHT_LOST' in self.seen_codes, timeout)
            reached = right_lost and self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            passed = bool(reached and self.degraded_seen
                          and error < 0.10 and self.axis_violations == 0)
            notes.append(f'right_lost={right_lost}, '
                         f'degraded={self.degraded_seen}, '
                         f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
        elif case in ('TC-05B', 'TC-05b'):
            # Leaving the row head must latch BOTH_LOST and cut all motion.
            ok = self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == 'BOTH_LOST', timeout)
            if ok:
                self.max_command = 0.0
            self.spin_for(0.5)
            passed = bool(ok and self.max_command < 1e-6)
            notes.append(f'codes={sorted(self.seen_codes)}')
        elif case == 'TC-06':
            moving = self.wait_for(
                lambda: self.state.get('state') in (
                    'ALIGN_CENTERLINE', 'SHIFT_Y', 'MOVE_X', 'FINAL_YAW',
                    'AXIS_SWITCH'), timeout)
            moving = moving and self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            response = self.call_service(fault or 'simulate_stall', True)
            injected = bool(moving and response is not None
                            and response.success)
            stopped = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP', 3.0)
            if stopped:
                self.max_command = 0.0
            if injected:
                self.call_service(fault or 'simulate_stall', False)
            self.spin_for(0.5)
            passed = bool(stopped and self.max_command < 1e-6)
            notes.append(f'fault={fault or "simulate_stall"}, '
                         f'injected={injected}, '
                         f'state={self.state.get("state")}, '
                         f'reason={self.state.get("reason")}')
        elif case == 'TC-07':
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, *goal[:2])
            axes = sorted(self.command_axes_seen)
            passed = bool(ok and error < 0.08
                          and self.axis_violations == 0
                          and set(axes) <= {'y'})
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            notes.append(f'axes={axes}, violations={self.axis_violations}')
        elif case == 'TC-08':
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            yaw_err = yaw_error(start, self.truth, goal[2])
            axes = sorted(self.command_axes_seen)
            passed = bool(ok and error < 0.10 and abs(yaw_err) < 0.12
                          and self.axis_violations == 0
                          and set(axes) <= {'z'})
            notes.append(f'yaw_error={yaw_err:.4f} rad, displacement={error:.4f} m')
            notes.append(f'axes={axes}, violations={self.axis_violations}')
        elif case == 'TC-09':
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, *goal[:2])
            yaw_err = yaw_error(start, self.truth, goal[2])
            axes = sorted(self.command_axes_seen)
            passed = bool(ok and error < 0.10 and abs(yaw_err) < 0.12
                          and self.axis_violations == 0
                          and {'x', 'y', 'z'}.issubset(axes))
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            notes.append(f'yaw_error={yaw_err:.4f} rad')
            notes.append(f'axes={axes}, violations={self.axis_violations}')
        elif case in ('TC-10', 'TC-11'):
            ok = self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == expect_reason, timeout)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            passed = bool(ok and error < 0.05 and self.max_command < 1e-6)
            notes.append(f'expect={expect_reason}, got={self.state.get("reason")}')
            if fault:
                notes.append(f'fault={fault}, injected={pre_injected}')
        elif case == 'TC-15':
            # Non-finite goals must be rejected before any motion.  The goal
            # itself cannot be used for a truth comparison, so evaluate the
            # "did not move" criterion against the start pose.
            ok = self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == expect_reason, timeout)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            passed = bool(ok and error < 0.05 and self.max_command < 1e-6)
            notes.append(f'expect={expect_reason}, got={self.state.get("reason")}')
            notes.append(f'displacement={error:.4f} m')
        elif case == 'TC-23':
            ok = pre_injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == 'AXIS_SWITCH_TIMEOUT',
                timeout)
            if pre_injected:
                self.call_service(fault or 'simulate_stall', False)
            if ok:
                self.max_command = 0.0
            self.spin_for(0.5)
            passed = bool(ok and self.max_command < 1e-6)
            notes.append(f'fault={fault or "simulate_stall"}, '
                         f'reason={self.state.get("reason")}')
        elif case == 'TC-24':
            moving = self.wait_for(
                lambda: self.state.get('state') in (
                    'ALIGN_CENTERLINE', 'SHIFT_Y', 'MOVE_X', 'FINAL_YAW',
                    'AXIS_SWITCH'), timeout)
            moving = moving and self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            response = self.call_service(fault or 'drop_perception', True)
            injected = bool(moving and response is not None
                            and response.success)
            ok = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == 'PERCEPTION_UNAVAILABLE',
                timeout)
            if injected:
                self.call_service(fault or 'drop_perception', False)
            if ok:
                self.max_command = 0.0
            self.spin_for(0.5)
            passed = bool(ok and self.max_command < 1e-6)
            notes.append(f'fault={fault or "drop_perception"}, '
                         f'reason={self.state.get("reason")}')
        elif case == 'TC-13':
            moving = self.wait_for(
                lambda: self.state.get('state') in (
                    'ALIGN_CENTERLINE', 'SHIFT_Y', 'MOVE_X', 'FINAL_YAW',
                    'AXIS_SWITCH'), timeout)
            moving = moving and self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            fault_name = fault or 'drop_scan1'
            response = self.call_service(fault_name, True)
            injected = bool(moving and response is not None and response.success)
            done = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                or (self.state.get('state') == 'IDLE'
                    and self.state.get('reason') == 'GOAL_REACHED'), timeout)
            stopped = done and self.state.get('state') == 'SAFETY_STOP'
            if stopped:
                self.max_command = 0.0
            if injected:
                self.call_service(fault_name, False)
            self.spin_for(0.5)
            passed = bool(done and self.axis_violations == 0
                          and (not stopped or self.max_command < 1e-6))
            notes.append(f'fault={fault_name}, reason={self.state.get("reason")}')
            notes.append(f'axes={sorted(self.command_axes_seen)}, '
                         f'violations={self.axis_violations}')
        elif case == 'TC-28':
            # Losing the fused cloud must fall back to the single reference
            # scan and still reach the goal without tripping a safety stop.
            moving = self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            fault_name = fault or 'drop_cloud'
            response = self.call_service(fault_name, True) if moving else None
            injected = bool(moving and response is not None
                            and response.success)
            ok = injected and self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            if injected:
                self.call_service(fault_name, False)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            passed = bool(ok and error < 0.12
                          and self.axis_violations == 0)
            notes.append(f'fault={fault_name}, reason={self.state.get("reason")}')
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
        elif case == 'TC-32':
            # Robustness sweep: elevated velocity noise and transport delay
            # from the bridge.  Motion must still complete within a relaxed
            # envelope without axis mixing or a safety stop.
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, *goal[:2])
            yaw_err = yaw_error(start, self.truth, goal[2])
            passed = bool(ok and error < 0.15 and abs(yaw_err) < 0.20
                          and self.axis_violations == 0)
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            notes.append(f'yaw_error={yaw_err:.4f} rad')
            notes.append(f'axes={sorted(self.command_axes_seen)}, '
                         f'violations={self.axis_violations}')
        elif case == 'TC-33':
            # Replacing the goal while moving must preempt cleanly.  The
            # second goal is a pure lateral shift, so a stale odometer or
            # queued phase would surface as axis mixing or a large error.
            resend = (0.0, -0.30, 0.0)
            moved = self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            resend_start = tuple(self.truth)
            baseline = self.state.get('goal_seq', 0)
            self.send_goal(*resend)
            accepted = moved and self.wait_for(
                lambda: self.state.get('goal_seq', 0) > baseline
                or self.state.get('state') == 'SAFETY_STOP', 5.0)
            accepted = bool(
                accepted and self.state.get('state') != 'SAFETY_STOP')
            reached = accepted and self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(
                resend_start, resend[0], resend[1])
            passed = bool(reached and error < 0.08
                          and self.axis_violations == 0)
            notes.append(f'first_leg_moved={moved}, resend_accepted={accepted}')
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            notes.append(f'axes={sorted(self.command_axes_seen)}, '
                         f'violations={self.axis_violations}')
        elif case == 'TC-21':
            # A goal that arrives while the scan is stale must be rejected by
            # the precheck with SENSOR_TIMEOUT rather than driven blindly.
            # The test hook only ages the timestamp the precheck sees, so the
            # runtime scan watchdog stays healthy and cannot mask the reason.
            fault_name = fault or 'force_goal_scan_stale'
            response = self.call_service(fault_name, True)
            injected = bool(response is not None and response.success)
            self.send_goal(*goal)
            ok = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == expect_reason, timeout)
            if injected:
                self.call_service(fault_name, False)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            passed = bool(ok and error < 0.05)
            notes.append(f'fault={fault_name}, expect={expect_reason}, '
                         f'got={self.state.get("reason")}')
        elif case in ('TC-22L', 'TC-22R'):
            # A side obstacle discovered during the Y shift must stop motion.
            ok = pre_injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == expect_reason, timeout)
            error, _, _ = self.body_error(start, 0.0, 0.0)
            if ok:
                self.max_command = 0.0
            self.spin_for(0.5)
            passed = bool(ok and error < 0.15 and self.max_command < 1e-6)
            notes.append(f'expect={expect_reason}, '
                         f'got={self.state.get("reason")}, '
                         f'displacement={error:.4f} m')
        elif case == 'TC-25':
            # Low confidence must slow the robot (x0.5) but still complete.
            degraded = pre_injected and self.wait_for(
                lambda: 'CONF_SLOW' in self.seen_codes, timeout)
            reached = degraded and self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            passed = bool(reached and self.degraded_seen and error < 0.10
                          and self.axis_violations == 0)
            notes.append(f'conf_slow={degraded}, '
                         f'degraded={self.degraded_seen}, '
                         f'error={error:.4f} m')
        elif case in ('TC-26', 'TC-27'):
            # Runtime perception failure: confidence collapse or an abnormal
            # corridor width must stop immediately with the matching reason.
            fault_name = fault or (
                'force_conf_stop' if case == 'TC-26'
                else 'force_width_abnormal')
            moving = self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            response = self.call_service(fault_name, True) if moving else None
            injected = bool(moving and response is not None
                            and response.success)
            ok = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP'
                and self.state.get('reason') == expect_reason, timeout)
            if injected:
                self.call_service(fault_name, False)
            if ok:
                self.max_command = 0.0
            self.spin_for(0.5)
            passed = bool(ok and self.max_command < 1e-6)
            notes.append(f'fault={fault_name}, expect={expect_reason}, '
                         f'got={self.state.get("reason")}')
        elif case == 'TC-34':
            # A transient forward block must pause MOVE_X and, once cleared,
            # resume and finish the same goal.
            fault_name = fault or 'force_front_blocked'
            moving = self.wait_for(
                lambda: self.state.get('state') == 'MOVE_X'
                and math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            response = self.call_service(fault_name, True) if moving else None
            injected = bool(moving and response is not None
                            and response.success)
            paused = injected and self.wait_for(
                lambda: self.state.get('state') == 'MOVE_X'
                and self.last_command < 1e-6, 3.0)
            if injected:
                self.call_service(fault_name, False)
            reached = paused and self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            passed = bool(reached and error < 0.12
                          and self.axis_violations == 0)
            notes.append(f'paused={paused}, error={error:.4f} m')
        elif case == 'TC-36':
            # Initial lateral offset with LiDAR-fused SHIFT_Y: the goal
            # returns the robot to the row centre (y = d_C at t0) while it
            # travels forward.  The truth lateral error and the remaining
            # centreline offset d_C must both converge below tolerance.
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            final_d_C = self.observation.get('d_C')
            fuse = self.state.get('y_fusion') or {}
            d_C_ok = (isinstance(final_d_C, (int, float))
                      and math.isfinite(final_d_C)
                      and abs(final_d_C) < 0.05)
            # The doc's criterion is the *lateral* truth error: the forward
            # leg carries the known pure-odometry MOVE_X drift, which this
            # case deliberately does not correct.
            passed = bool(ok and abs(ey) < 0.05 and d_C_ok
                          and self.axis_violations == 0)
            notes.append(f'd_C0={d_C0:.4f} m, '
                         f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
            notes.append(f'final_d_C={final_d_C}, d_C_converged={d_C_ok}, '
                         f'fusion={fuse}')
        elif case == 'TC-35':
            # Non-functional: the swept envelope must keep a minimum
            # clearance throughout the manoeuvre, not just at the goal.
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            self.track_clearance = False
            error, ex, ey = self.body_error(start, *goal[:2])
            min_clear = self.min_clearance
            passed = bool(ok and error < 0.10
                          and math.isfinite(min_clear) and min_clear >= 0.15)
            notes.append(f'error={error:.4f} m, '
                         f'min_clearance={min_clear:.4f} m')
        else:
            return self.result(case, False, f'unknown case {case}')

        if self.stop_state_seen and case not in ('TC-02', 'TC-12'):
            truth_travel, tel_travel, _ = self.stop_report()
            if truth_travel is not None:
                notes.append(
                    f'stop_travel={truth_travel:.4f} m '
                    f'(telemetry={tel_travel:.4f} m)')

        return self.result(
            case, passed, notes, elapsed=time.monotonic() - started,
            reason=self.state.get('reason'), start=start, final=self.truth)

    def result(self, case, passed, notes, elapsed=0.0, reason='',
               start=None, final=None):
        report = {
            'case': case,
            'passed': bool(passed),
            'reason': reason,
            'notes': notes if isinstance(notes, list) else [notes],
            'elapsed_s': round(elapsed, 3),
            'start': start,
            'final': final,
            'axes': sorted(self.command_axes_seen),
            'axis_violations': self.axis_violations,
        }
        if self.stop_state_seen:
            truth_travel, tel_travel, stop_error = self.stop_report()
            report['stop_travel_truth'] = truth_travel
            report['stop_travel_telemetry'] = tel_travel
            report['stop_error_at_command'] = stop_error
            report['stop_verified'] = (
                truth_travel is not None
                and truth_travel < STOP_TRAVEL_LIMIT)
        return report


def rclpy_ok():
    import rclpy
    return rclpy.ok()


def rclpy_spin_once(node, timeout_sec):
    import rclpy
    rclpy.spin_once(node, timeout_sec=timeout_sec)


def main(args=None):
    import rclpy

    parser = argparse.ArgumentParser()
    parser.add_argument('--case', required=True)
    parser.add_argument('--goal-x', type=float, default=0.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--goal-yaw', type=float, default=0.0)
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--fault', choices=[
        'drop_scan', 'drop_scan1', 'drop_feedback', 'drop_perception',
        'drop_cloud', 'simulate_stall', 'force_conf_slow',
        'force_conf_stop', 'force_width_abnormal', 'force_side_left',
        'force_side_right', 'force_left_wall', 'force_right_wall',
        'force_front_blocked', 'force_goal_scan_stale'], default=None)
    parser.add_argument('--frame-id', default='base_link')
    parser.add_argument('--expect-reason', default='GOAL_LIMIT_EXCEEDED')
    parser.add_argument('--output', default=None)
    parsed = parser.parse_args(args)

    rclpy.init(args=[])
    runner = SimTestRunner(frame_id=parsed.frame_id)
    result = runner.run_case(
        parsed.case, (parsed.goal_x, parsed.goal_y, parsed.goal_yaw),
        parsed.timeout, parsed.fault, parsed.expect_reason)
    runner.destroy_node()
    rclpy.shutdown()

    print(json.dumps(result, ensure_ascii=False))
    if parsed.output:
        path = Path(parsed.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
