"""Idle node that serves the robot description to gz_ros2_control.

The ``ign_ros2_control`` plugin fetches ``robot_description`` through the ROS
parameter service of a node named ``robot_state_publisher`` by default.  When
Gazebo spawns the robot immediately after the world loads, robot_state_publisher
can still be busy, and the (relatively large) parameter response occasionally
times out.  A dropped response makes the plugin block forever inside
``Configure``: Gazebo stops stepping, ``/clock`` disappears and
``controller_manager`` never appears.

This node holds the same description as a parameter but does nothing else, so
it is idle by the time the plugin asks and answers immediately.
"""

from rclpy.node import Node


class DescriptionServer(Node):
    def __init__(self):
        super().__init__('blueberry_description_server')
        self.declare_parameter('robot_description', '')
        description = self.get_parameter('robot_description').value
        if not description:
            raise RuntimeError('robot_description parameter is empty')
        self.get_logger().info(
            f'description server ready ({len(description)} bytes)')


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = DescriptionServer()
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
