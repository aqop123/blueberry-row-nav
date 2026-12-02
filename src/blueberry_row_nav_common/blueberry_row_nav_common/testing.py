"""Synthetic LaserScan generator shared by package tests."""

import math

from sensor_msgs.msg import LaserScan


def make_scan(ys, count=1440):
    scan = LaserScan()
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    scan.angle_increment = 2.0 * math.pi / count
    scan.range_min = 0.05
    scan.range_max = 6.0
    scan.ranges = []
    for index in range(count):
        angle = scan.angle_min + index * scan.angle_increment
        candidates = []
        if abs(math.sin(angle)) > 1e-6:
            for y in ys:
                distance = y / math.sin(angle)
                x = distance * math.cos(angle)
                if 0.05 < distance < 6.0 and 0.25 <= x <= 3.5:
                    candidates.append(distance)
        scan.ranges.append(
            min(candidates) + 0.002 * math.sin(index * 0.37)
            if candidates else float('inf'))
    return scan
