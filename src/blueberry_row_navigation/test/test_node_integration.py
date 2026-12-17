"""ROS-level integration test with a simulated 2D LiDAR and chassis feedback."""

import math
import time

from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

from blueberry_row_navigation.navigation_node import RowNavigationNode
from blueberry_row_navigation.common.testing import make_scan
from blueberry_row_navigation.perception.perception_node import RowPerceptionNode


class SensorSimulator(Node):
    def __init__(self):
        super().__init__('sensor_simulator')
        self.scan = make_scan([0.85, -0.65])
        self.feedback = Twist()
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.vel_pub = self.create_publisher(Twist, '/feedback_vel', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.timer = self.create_timer(0.02, self.tick)

    def on_command(self, msg):
        self.feedback = msg

    def tick(self):
        self.scan_pub.publish(self.scan)
        self.vel_pub.publish(self.feedback)


def make_goal(x, y, yaw):
    goal = PoseStamped()
    goal.header.frame_id = 'base_link'
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation = Quaternion(
        z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
    return goal


def spin_for(executor, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.005)


def test_node_moves_single_axis_and_completes():
    import rclpy

    rclpy.init()
    node = RowNavigationNode()
    perception = RowPerceptionNode()
    simulator = SensorSimulator()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(perception)
    executor.add_node(simulator)

    commands = []
    states = []
    node.create_subscription(Twist, '/cmd_vel',
                             lambda msg: commands.append(msg), 10)
    node.create_subscription(String, '/navigation/state',
                             lambda msg: states.append(msg.data), 10)
    goal_pub = node.create_publisher(PoseStamped, '/custom_goal', 10)

    try:
        spin_for(executor, 0.6)
        commands.clear()
        goal_pub.publish(make_goal(0.30, 0.0, 0.0))

        deadline = time.monotonic() + 12.0
        reached = False
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
            if any('GOAL_REACHED' in state for state in states[-1:]):
                reached = True
                break

        assert reached, 'goal not completed: %s' % states[-5:]
        assert any('MOVE_X' in state for state in states)
        for command in commands:
            assert sum(abs(value) > 1e-12 for value in (
                command.linear.x, command.linear.y, command.angular.z)) <= 1
        assert all(abs(getattr(commands[-1].linear, axis)) < 1e-12
                   for axis in ('x', 'y'))
        assert abs(commands[-1].angular.z) < 1e-12
    finally:
        executor.remove_node(node)
        executor.remove_node(perception)
        executor.remove_node(simulator)
        node.destroy_node()
        perception.destroy_node()
        simulator.destroy_node()
        rclpy.shutdown()


def test_zero_goal_keeps_all_axes_zero():
    import rclpy

    rclpy.init()
    node = RowNavigationNode()
    perception = RowPerceptionNode()
    simulator = SensorSimulator()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(perception)
    executor.add_node(simulator)
    commands = []
    node.create_subscription(Twist, '/cmd_vel',
                             lambda msg: commands.append(msg), 10)
    goal_pub = node.create_publisher(PoseStamped, '/custom_goal', 10)
    try:
        spin_for(executor, 0.6)
        commands.clear()
        goal_pub.publish(make_goal(0.0, 0.0, 0.0))
        spin_for(executor, 0.4)
        assert commands
        assert all(command.linear.x == 0.0 and command.linear.y == 0.0
                   and command.angular.z == 0.0 for command in commands)
    finally:
        executor.remove_node(node)
        executor.remove_node(perception)
        executor.remove_node(simulator)
        node.destroy_node()
        perception.destroy_node()
        simulator.destroy_node()
        rclpy.shutdown()


def test_navigation_releases_stale_sensor_payloads():
    import rclpy

    rclpy.init()
    node = RowNavigationNode()
    try:
        node.on_cloud(PointCloud2())
        node.scan_msg = LaserScan()
        # Malformed observation payloads are ignored, not raised.
        node.on_observation(String(data='not json'))
        node.on_observation(String(data='[]'))
        assert node.observation is None
        now = node.now_seconds()
        # Age both inputs past their watchdogs, then let one control tick run.
        node.cloud_time = now - node.params.cloud_timeout - 1.0
        node.scan_time = now - node.params.scan_timeout - 1.0
        node.vel_time = now

        node.tick()

        assert node.cloud_msg is None
        assert node.scan_msg is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
