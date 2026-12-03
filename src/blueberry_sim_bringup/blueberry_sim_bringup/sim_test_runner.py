"""Automated Gazebo acceptance cases and ground-truth error statistics."""

import argparse
import json
import math
import time
from pathlib import Path

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


def quaternion_yaw(quaternion):
    x, y, z, w = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SimTestRunner(Node):
    def __init__(self):
        super().__init__('sim_test_runner')
        self.state = {'state': 'UNKNOWN', 'reason': ''}
        self.observation = {}
        self.truth = None
        self.max_command = 0.0
        self.seen_codes = set()
        self.create_subscription(String, '/navigation/state', self.on_state, 10)
        self.create_subscription(String, '/row/observation', self.on_observation, 10)
        self.declare_parameter('robot_namespace', 'do100_0000')
        namespace = str(self.get_parameter('robot_namespace').value).strip('/')
        self.create_subscription(
            Twist, f'/{namespace}/cmd_vel', self.on_command, 10)
        self.create_subscription(TFMessage, '/sim/ground_truth_tf', self.on_tf, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/custom_goal', 10)
        self.fault_clients = {
            name: self.create_client(SetBool, '/sim/' + name)
            for name in ('drop_feedback', 'drop_scan', 'simulate_stall')
        }

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except json.JSONDecodeError:
            self.state = {'state': msg.data, 'reason': ''}

    def on_observation(self, msg):
        try:
            self.observation = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        code = self.observation.get('percep_code')
        if code:
            self.seen_codes.add(code)

    def on_command(self, msg):
        self.max_command = max(
            self.max_command, abs(msg.linear.x), abs(msg.linear.y),
            abs(msg.angular.z))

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

    def call_service(self, name, data):
        client = self.fault_clients[name]
        while not client.wait_for_service(timeout_sec=1.0):
            pass
        future = client.call_async(SetBool.Request(data=data))
        while not future.done():
            rclpy_spin_once(self, timeout_sec=0.05)
        return future.result()

    def send_goal(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = 'base_link'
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
        for _ in range(5):
            self.send_goal(*goal)
            if self.wait_for(
                    lambda: self.state.get('state') != 'IDLE'
                    or self.state.get('reason') in ('ZERO_GOAL', 'GOAL_REACHED'),
                    1.0):
                return
            self.spin_for(0.5)

    def body_error(self, start, goal_x, goal_y):
        dx = self.truth[0] - start[0]
        dy = self.truth[1] - start[1]
        yaw = start[2]
        ex = math.cos(yaw) * dx + math.sin(yaw) * dy - goal_x
        ey = -math.sin(yaw) * dx + math.cos(yaw) * dy - goal_y
        return math.hypot(ex, ey), ex, ey

    def run_case(self, case, goal, timeout, fault=None):
        self.max_command = 0.0
        self.seen_codes.clear()
        if not self.wait_ready():
            return self.result(case, False, 'simulation not ready')
        start = tuple(self.truth)
        started = time.monotonic()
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
        elif case == 'TC-02':
            ok = self.wait_for(
                lambda: self.state.get('state') == 'IDLE'
                and self.state.get('reason') == 'GOAL_REACHED', timeout)
            error, ex, ey = self.body_error(start, goal[0], goal[1])
            passed = ok and error < 0.05
            notes.append(f'error={error:.4f} m (ex={ex:.4f}, ey={ey:.4f})')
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
        elif case == 'TC-06':
            moving = self.wait_for(
                lambda: self.state.get('state') in (
                    'ALIGN_CENTERLINE', 'SHIFT_Y', 'MOVE_X', 'FINAL_YAW',
                    'AXIS_SWITCH'), timeout)
            moving = moving and self.wait_for(
                lambda: math.hypot(
                    self.truth[0] - start[0], self.truth[1] - start[1]) > 0.1,
                timeout)
            injected = moving and self.call_service(
                fault or 'simulate_stall', True).success
            stopped = injected and self.wait_for(
                lambda: self.state.get('state') == 'SAFETY_STOP', 3.0)
            if stopped:
                self.max_command = 0.0
            if injected:
                self.call_service(fault or 'simulate_stall', False)
            self.spin_for(0.5)
            passed = bool(stopped and self.max_command < 1e-6)
            notes.append(f'fault={fault or "simulate_stall"}')
        else:
            return self.result(case, False, f'unknown case {case}')

        return self.result(
            case, passed, notes, elapsed=time.monotonic() - started,
            reason=self.state.get('reason'), start=start, final=self.truth)

    def result(self, case, passed, notes, elapsed=0.0, reason='',
               start=None, final=None):
        return {
            'case': case,
            'passed': bool(passed),
            'reason': reason,
            'notes': notes if isinstance(notes, list) else [notes],
            'elapsed_s': round(elapsed, 3),
            'start': start,
            'final': final,
        }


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
        'drop_scan', 'drop_feedback', 'simulate_stall'], default=None)
    parser.add_argument('--output', default=None)
    parsed = parser.parse_args(args)

    rclpy.init(args=[])
    runner = SimTestRunner()
    result = runner.run_case(
        parsed.case, (parsed.goal_x, parsed.goal_y, parsed.goal_yaw),
        parsed.timeout, parsed.fault)
    runner.destroy_node()
    rclpy.shutdown()

    print(json.dumps(result, ensure_ascii=False))
    if parsed.output:
        path = Path(parsed.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
