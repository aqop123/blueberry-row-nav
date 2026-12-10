import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAGIC = 0x5A
VERSION = 0x01
HEADER_SIZE = 16
API_QUERY_LASER = 1009


def build_response_body():
    """Same API 1009 schema, with beams deliberately before device_info."""
    return json.dumps({
        'ret_code': 0,
        'lasers': [
            {
                'beams': [
                    {'valid': True, 'dist': 1.0, 'rssi': 11},
                    {'valid': False, 'dist': 0.5, 'rssi': 22},
                    {'valid': True, 'dist': 3.0, 'rssi': 33},
                ],
                'device_info': {
                    'min_angle': -90.0,
                    'max_angle': 90.0,
                    'frequency': 10.0,
                },
            },
            {
                'device_info': {
                    'min_angle': -45.0,
                    'max_angle': 45.0,
                    'frequency': 20.0,
                },
                'beams': [
                    {'valid': True, 'dist': 2.0, 'rssi': 44},
                    {'valid': True, 'dist': 4.0, 'rssi': 55},
                ],
            },
        ],
    }).encode()


class BridgeProtocolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_DOMAIN_ID'] = '96'
        cls.body = build_response_body()
        cls.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cls.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        cls.server.bind(('127.0.0.1', 0))
        cls.server.listen(1)
        cls.port = cls.server.getsockname()[1]
        cls.server_thread = threading.Thread(
            target=cls._serve, args=(cls.server,), daemon=True)
        cls.server_thread.start()

        rclpy.init()
        cls.node = Node('bridge_protocol_test')
        cls.scans = {}
        cls.node.create_subscription(
            LaserScan, 'scan',
            lambda msg: cls.scans.setdefault('scan', msg),
            qos_profile_sensor_data)
        cls.node.create_subscription(
            LaserScan, 'scan_1',
            lambda msg: cls.scans.setdefault('scan_1', msg),
            qos_profile_sensor_data)

        executable = os.path.join(
            get_package_prefix('laser_bridge'), 'lib', 'laser_bridge',
            'laser_bridge_node')
        cls.bridge = subprocess.Popen([
            executable, '--ros-args',
            '-p', 'robot_ip:=127.0.0.1',
            '-p', f'robot_port:={cls.port}',
            '-p', 'publish_rate_hz:=20.0',
            '-p', 'target_laser_idx:=0',
            '-p', 'main_topic_name:=scan',
            '-p', 'publish_per_laser:=true',
            '-p', 'min_range:=0.05',
            '-p', 'max_range:=5.0',
        ])

    @classmethod
    def _serve(cls, server):
        conn, _ = server.accept()
        conn.settimeout(5.0)
        try:
            while True:
                request = b''
                while len(request) < HEADER_SIZE + 2:
                    chunk = conn.recv(HEADER_SIZE + 2 - len(request))
                    if not chunk:
                        return
                    request += chunk
                # 请求帧必须保持 API 1009 的固定格式, 不允许改动。
                assert request[0] == MAGIC
                assert request[1] == VERSION
                assert request[7] == 2
                assert struct.unpack('>H', request[8:10])[0] == API_QUERY_LASER
                assert request[HEADER_SIZE:HEADER_SIZE + 2] == b'{}'
                header = bytearray(HEADER_SIZE)
                header[0] = MAGIC
                header[1] = VERSION
                header[4:8] = struct.pack('>I', len(cls.body))
                header[8:10] = struct.pack('>H', API_QUERY_LASER + 10000)
                conn.sendall(bytes(header) + cls.body)
        finally:
            conn.close()

    @classmethod
    def tearDownClass(cls):
        cls.bridge.terminate()
        try:
            cls.bridge.wait(timeout=5)
        except subprocess.TimeoutExpired:
            cls.bridge.kill()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.server.close()

    def test_api_1009_scans(self):
        deadline = time.time() + 10.0
        while time.time() < deadline and len(self.scans) < 2:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertIn('scan', self.scans, '未收到主通道 /scan')
        self.assertIn('scan_1', self.scans, '未收到分通道 /scan_1')

        scan0 = self.scans['scan']
        self.assertEqual(scan0.header.frame_id, 'laser_0_link')
        self.assertAlmostEqual(scan0.angle_min, -math.pi / 2, places=6)
        self.assertAlmostEqual(scan0.angle_max, math.pi / 2, places=6)
        self.assertAlmostEqual(scan0.angle_increment, math.pi / 2, places=6)
        self.assertAlmostEqual(scan0.scan_time, 0.1, places=6)
        self.assertAlmostEqual(scan0.time_increment, 0.1 / 3.0, places=6)
        self.assertEqual(len(scan0.ranges), 3)
        self.assertAlmostEqual(scan0.ranges[0], 1.0, places=6)
        self.assertTrue(math.isinf(scan0.ranges[1]))
        self.assertAlmostEqual(scan0.ranges[2], 3.0, places=6)
        self.assertEqual(list(scan0.intensities), [11.0, 22.0, 33.0])

        scan1 = self.scans['scan_1']
        self.assertEqual(scan1.header.frame_id, 'laser_1_link')
        self.assertAlmostEqual(scan1.angle_min, -math.pi / 4, places=6)
        self.assertAlmostEqual(scan1.angle_max, math.pi / 4, places=6)
        self.assertAlmostEqual(scan1.scan_time, 0.05, places=6)
        self.assertEqual(list(scan1.ranges), [2.0, 4.0])
        self.assertEqual(list(scan1.intensities), [44.0, 55.0])


if __name__ == '__main__':
    unittest.main()
