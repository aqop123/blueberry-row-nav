"""Collect perception statistics to diagnose fusion quality in simulation."""

import argparse
import json
import math
import statistics
import time
from pathlib import Path

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String

FIELDS = ('d_C', 'heading_error', 'corridor_width', 'confidence')


def summarise(records):
    """Return mean/std/min/max for the numeric fields we care about."""
    result = {}
    for field in FIELDS:
        values = [record[field] for record in records
                  if isinstance(record.get(field), (int, float))
                  and math.isfinite(record[field])]
        if not values:
            continue
        result[field] = {
            'mean': statistics.fmean(values),
            'std': statistics.pstdev(values) if len(values) > 1 else 0.0,
            'min': min(values),
            'max': max(values),
        }
    return result


def main(args=None):
    import rclpy

    parser = argparse.ArgumentParser()
    parser.add_argument('--samples', type=int, default=60)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--goal-x', type=float, default=2.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--goal-yaw', type=float, default=0.0)
    parser.add_argument('--output', required=True)
    parsed = parser.parse_args(args)

    rclpy.init(args=[])
    node = Node('fusion_diagnostics')
    records = []

    def on_observation(message):
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict):
            records.append(payload)

    node.create_subscription(
        String, '/row/observation', on_observation, 10)
    goal_pub = node.create_publisher(PoseStamped, '/custom_goal', 10)
    goal = PoseStamped()
    goal.header.frame_id = 'base_link'
    goal.header.stamp = node.get_clock().now().to_msg()
    goal.pose.position.x = parsed.goal_x
    goal.pose.position.y = parsed.goal_y
    goal.pose.orientation.z = math.sin(parsed.goal_yaw / 2.0)
    goal.pose.orientation.w = math.cos(parsed.goal_yaw / 2.0)
    goal_pub.publish(goal)

    deadline = time.monotonic() + parsed.timeout
    while len(records) < parsed.samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

    payload = {
        'samples': len(records),
        'goal': [parsed.goal_x, parsed.goal_y, parsed.goal_yaw],
        'statistics': summarise(records),
    }
    path = Path(parsed.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding='utf-8')
    print(json.dumps(payload, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
