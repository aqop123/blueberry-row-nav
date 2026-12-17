"""ROS-level test for the visualization-only marker node."""

import json
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from blueberry_row_navigation.visualization_node import RowVisualizationNode


def spin_for(executor, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.005)


def test_visualization_publishes_row_markers():
    rclpy.init()
    node = RowVisualizationNode()
    driver = Node('viz_test_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)

    markers = []
    driver.create_subscription(Marker, '/row/centerline', markers.append, 10)
    pub = driver.create_publisher(String, '/row/observation', 10)
    payload = {
        'centerline_valid': True, 'left_valid': True, 'right_valid': False,
        'center_k': 0.0, 'center_b': 0.1,
        'left_k': -0.02, 'left_b': 0.8,
        'roi_x_min': 0.05, 'roi_x_max': 4.0,
    }
    try:
        spin_for(executor, 0.5)
        for _ in range(5):
            pub.publish(String(data=json.dumps(payload)))
            spin_for(executor, 0.1)
        assert markers
        assert markers[-1].action == Marker.ADD
        assert len(markers[-1].points) == 2
        assert abs(markers[-1].points[0].y - 0.1) < 1e-9
    finally:
        executor.remove_node(node)
        executor.remove_node(driver)
        node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


def test_visualization_publishes_vertical_centerline():
    rclpy.init()
    node = RowVisualizationNode()
    driver = Node('viz_vertical_test_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)

    markers = []
    driver.create_subscription(Marker, '/row/centerline', markers.append, 10)
    pub = driver.create_publisher(String, '/row/observation', 10)
    payload = {
        'centerline_valid': True,
        'center_nx': -1.0, 'center_ny': 0.0, 'center_rho': 0.0,
        'roi_x_min': 0.25, 'roi_x_max': 3.5,
        'roi_y_min': -1.1, 'roi_y_max': 1.1,
    }
    try:
        spin_for(executor, 0.5)
        for _ in range(5):
            pub.publish(String(data=json.dumps(payload)))
            spin_for(executor, 0.1)
        assert markers
        assert markers[-1].action == Marker.ADD
        assert len(markers[-1].points) == 2
        assert abs(markers[-1].points[0].x) < 1e-9
        assert abs(markers[-1].points[1].x) < 1e-9
        assert abs(markers[-1].points[0].y + 1.1) < 1e-9
        assert abs(markers[-1].points[1].y - 1.1) < 1e-9
    finally:
        executor.remove_node(node)
        executor.remove_node(driver)
        node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


def test_visualization_survives_malformed_payloads():
    rclpy.init()
    node = RowVisualizationNode()
    driver = Node('viz_malformed_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)

    markers = []
    driver.create_subscription(Marker, '/row/centerline', markers.append, 10)
    pub = driver.create_publisher(String, '/row/observation', 10)
    try:
        spin_for(executor, 0.5)
        # Non-numeric line fields and a non-object JSON document must be
        # ignored instead of raising inside the node callback.
        pub.publish(String(data=json.dumps({
            'centerline_valid': True,
            'center_nx': None, 'center_ny': None, 'center_rho': None,
        })))
        spin_for(executor, 0.2)
        pub.publish(String(data='[1, 2, 3]'))
        spin_for(executor, 0.2)
        assert markers
        assert markers[-1].action == Marker.ADD
        assert len(markers[-1].points) == 0
    finally:
        executor.remove_node(node)
        executor.remove_node(driver)
        node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()
