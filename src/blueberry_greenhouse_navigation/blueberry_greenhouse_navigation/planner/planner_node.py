"""ROS 2 service wrapper around the topology planner."""

import rclpy
from rclpy.node import Node

from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_navigation_interfaces.srv import PlanPath

from .planner import PlanningError, TopologyPlanner


class GlobalPlannerNode(Node):
    def __init__(self):
        super().__init__('global_planner')
        self.declare_parameter('map_file', '')
        self.declare_parameter('robot_half_width', 0.26)
        self.declare_parameter('robot_half_length', 0.35)
        self.declare_parameter('aisle_start_clearance', 0.05)

        map_file = str(self.get_parameter('map_file').value)
        if not map_file:
            raise RuntimeError('global_planner: map_file is required')
        self.map = load_map(map_file)
        self.planner = TopologyPlanner(
            self.map,
            robot_half_width=float(
                self.get_parameter('robot_half_width').value),
            robot_half_length=float(
                self.get_parameter('robot_half_length').value),
            aisle_start_clearance=float(
                self.get_parameter('aisle_start_clearance').value))

        self.plan_srv = self.create_service(
            PlanPath, '/global_planner/plan', self.on_plan)
        self.get_logger().info(
            f'global_planner ready: {len(self.map.rows)} rows, '
            f'{len(self.map.aisles)} aisles')

    def on_plan(self, request, response):
        target_row_id = request.target_row_id.strip()
        goal_node = request.goal_node.strip()
        start = request.start
        try:
            segments = self.planner.plan(
                start, target_row_id, request.entry_side,
                int(request.task_mode), goal_node)
        except (PlanningError, KeyError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
            response.segments = []
            return response

        response.success = True
        response.message = f'{len(segments)} segment(s)'
        response.segments = segments
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlannerNode()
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
