import math
import os
import struct
import subprocess
import time
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


def build_scan(stamp, frame, angle_shift=0.0):
    scan = LaserScan()
    scan.header.stamp = stamp
    scan.header.frame_id = frame
    scan.angle_min = -0.5 + angle_shift
    scan.angle_max = 0.5 + angle_shift
    scan.angle_increment = 1.0 / 9.0
    scan.scan_time = 0.1
    scan.time_increment = 0.01
    scan.range_min = 0.05
    scan.range_max = 5.0
    scan.ranges = [1.0] * 10
    scan.intensities = [100.0] * 10
    return scan


class FusionSmokeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Keep this smoke test isolated from any running fusion node.
        os.environ['ROS_DOMAIN_ID'] = '97'
        rclpy.init()
        cls.node = Node('fusion_smoke_test')
        cls.pub0 = cls.node.create_publisher(LaserScan, 'scan_0', 10)
        cls.pub1 = cls.node.create_publisher(LaserScan, 'scan_1', 10)
        cls.clouds = []
        cls.sub = cls.node.create_subscription(
            PointCloud2, '/lidar/points_fused',
            lambda msg: cls.clouds.append(msg), qos_profile_sensor_data)
        config = ('/home/cersei/blueberry_row_nav_spec_ws/src/'
                  'laser_bridge/config/fusion.yaml')
        executable = os.path.join(
            get_package_prefix('laser_bridge'), 'lib', 'laser_bridge',
            'dual_lidar_fusion_node')
        cls.fusion = subprocess.Popen([
            executable, '--ros-args', '--params-file', config,
        ])

    @classmethod
    def tearDownClass(cls):
        cls.fusion.terminate()
        cls.fusion.wait(timeout=5)
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_fused_cloud_published(self):
        deadline = time.time() + 8.0
        while time.time() < deadline and not self.clouds:
            stamp = self.node.get_clock().now().to_msg()
            self.pub0.publish(build_scan(stamp, 'laser_0_link'))
            self.pub1.publish(build_scan(stamp, 'laser_1_link'))
            rclpy.spin_once(self.node, timeout_sec=0.2)

        self.assertTrue(self.clouds, '未收到融合点云')
        cloud = self.clouds[-1]
        self.assertEqual(cloud.header.frame_id, 'base_link')
        fields = {field.name for field in cloud.fields}
        self.assertIn('rgb', fields)
        points = list(point_cloud2.read_points(
            cloud, field_names=('x', 'y', 'rgb'), skip_nans=True))
        self.assertGreater(len(points), 10)
        self.assertTrue(all(math.isfinite(x) and math.isfinite(y)
                            for x, y, _ in points))
        color_bits = {
            struct.unpack('<I', struct.pack('<f', float(rgb)))[0]
            for _, _, rgb in points
        }
        self.assertEqual(len(color_bits), 2)


if __name__ == '__main__':
    unittest.main()
