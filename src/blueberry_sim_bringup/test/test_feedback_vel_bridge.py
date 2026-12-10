"""Tests for the ground-truth twist derivation."""

import math
from collections import deque

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

from blueberry_sim_bringup.feedback_vel_bridge import (
    FeedbackVelocityBridge,
    body_twist,
    filter_velocity,
    stamped_from_sample,
)


def test_translation_in_previous_body_frame():
    vx, vy, wz = body_twist((0.0, 0.0, 0.0), (1.0, 0.5, 0.0), 1.0)
    assert abs(vx - 1.0) < 1e-12
    assert abs(vy - 0.5) < 1e-12
    assert abs(wz) < 1e-12


def test_translation_respects_heading():
    # Facing +Y in the world (yaw=90 deg): a world +Y move is body +X.
    vx, vy, wz = body_twist(
        (0.0, -7.0, math.pi / 2), (0.0, -6.0, math.pi / 2), 1.0)
    assert abs(vx - 1.0) < 1e-9
    assert abs(vy) < 1e-9
    assert abs(wz) < 1e-9


def test_yaw_rate_is_correct_near_ninety_degrees():
    dt = 0.02
    yaw = math.pi / 2
    vx, vy, wz = body_twist(
        (0.0, 0.0, yaw), (0.0, 0.0, yaw + 0.08 * dt), dt)
    assert abs(vx) < 1e-9
    assert abs(vy) < 1e-9
    assert abs(wz - 0.08) < 1e-9


def test_yaw_wraps_across_pi():
    dt = 0.02
    _, _, wz = body_twist(
        (0.0, 0.0, math.pi - 0.01), (0.0, 0.0, -math.pi + 0.01), dt)
    assert abs(wz - 1.0) < 1e-6


def test_filter_velocity_removes_single_spike():
    history = []
    _, history = filter_velocity(history, (0.40, 0.0, 0.0))
    _, history = filter_velocity(history, (0.42, 0.0, 0.0))
    filtered, _ = filter_velocity(history, (0.90, 0.0, 0.0))
    assert abs(filtered[0] - 0.42) < 1e-12


def test_filter_velocity_clamps_implausible_speed():
    filtered, _ = filter_velocity([], (0.90, 0.0, 0.0), window=1,
                                  linear_limit=0.7)
    assert abs(filtered[0] - 0.7) < 1e-12


def test_stamped_from_sample_keeps_original_time():
    sample = Twist()
    sample.linear.x = 0.2
    message = stamped_from_sample(1.25, sample)
    assert message.header.stamp.sec == 1
    assert abs(message.header.stamp.nanosec - 250000000) < 1000
    assert abs(message.twist.linear.x - 0.2) < 1e-12


def test_single_lidar_drop_suppresses_only_scan1():
    class FakePublisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    bridge = object.__new__(FeedbackVelocityBridge)
    bridge.drop_scan = False
    bridge.drop_scan1 = True
    bridge.scan1_pub = FakePublisher()
    bridge.on_scan1(LaserScan())
    assert bridge.scan1_pub.messages == []
    bridge.drop_scan1 = False
    bridge.on_scan1(LaserScan())
    assert len(bridge.scan1_pub.messages) == 1


def test_ground_truth_twist_uses_transform_stamp():
    def pose(seconds, x):
        message = TransformStamped()
        message.header = Header(stamp=Time(sec=seconds))
        message.child_frame_id = 'robot'
        message.transform.translation.x = x
        return message

    bridge = object.__new__(FeedbackVelocityBridge)
    bridge.drop_feedback = False
    bridge.truth_frame = 'robot'
    bridge.last_truth = None
    bridge.queue = deque()
    bridge.vel_filter_window = 1
    bridge.vel_clamp_linear = 10.0
    bridge.vel_clamp_angular = 10.0
    bridge.vel_history = deque(maxlen=1)
    bridge.publish_due = lambda: None
    bridge.on_truth(TFMessage(transforms=[pose(1, 0.0)]))
    bridge.on_truth(TFMessage(transforms=[pose(2, 1.0)]))
    assert len(bridge.queue) == 1
    assert abs(bridge.queue[-1][1].linear.x - 1.0) < 1e-6
