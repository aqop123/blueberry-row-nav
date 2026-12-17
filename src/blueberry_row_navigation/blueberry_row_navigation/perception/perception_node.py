"""ROS 2 perception node: consume fused LiDAR cloud and publish observations."""

import json

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool

from blueberry_row_navigation.common.geometry import cloud_to_base, scan_to_base
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import declare_parameters
from blueberry_row_navigation.common.serialization import observation_to_dict

from .params import PARAM_SPECS as PERCEPTION_SPECS
from .perception import RowPerception


class RowPerceptionNode(Node):
    def __init__(self):
        super().__init__('row_perception')
        self.params = declare_parameters(
            self, COMMON_SPECS, PERCEPTION_SPECS)
        rate = max(float(self.params.perception_rate), 1.0)

        self.perception = RowPerception(self.params)
        self.latest_points = None
        self.latest_time = None
        self.cloud_time = None
        # Arrival counter: a repeated scan/cloud (same header stamp, e.g. in
        # tests) still counts as new data, while idle timer ticks do not.
        self.latest_seq = 0
        self.last_processed_seq = 0
        self.create_subscription(
            PointCloud2, self.params.fused_cloud_topic, self.on_cloud,
            qos_profile_sensor_data)
        # Kept for unit/integration tests that drive the node with a single
        # synthetic scan.  The production chain always uses the fused cloud.
        self.create_subscription(
            LaserScan, self.params.reference_scan_topic, self.on_scan,
            qos_profile_sensor_data)
        self.observation_pub = self.create_publisher(
            String, '/row/observation', 10)
        # Test-only switch used by the runtime perception-timeout acceptance
        # case.  When enabled the node stops publishing observations, which
        # must trip the controller's observation watchdog.
        self.drop_perception = False
        self.drop_perception_srv = self.create_service(
            SetBool, '/sim/drop_perception', self.on_drop_perception)
        # Test-only switch for the fused-cloud fallback acceptance case.
        # Ignoring the fused cloud ages ``cloud_time`` so the single-scan
        # compatibility path takes over, exercising the same fallback the
        # production chain uses when fusion dies.
        self.drop_cloud = False
        self.drop_cloud_srv = self.create_service(
            SetBool, '/sim/drop_cloud', self.on_drop_cloud)
        # Test-only overrides used by the acceptance suite to drive the
        # controller through perception degradation paths that are hard to
        # reproduce with a static world.  Each SetBool enables a mode that is
        # applied to the observation right before it is published.
        self.overrides = {
            name: False for name in (
                'force_conf_slow', 'force_conf_stop', 'force_width_abnormal',
                'force_side_left', 'force_side_right', 'force_left_wall',
                'force_right_wall', 'force_front_blocked')
        }
        self.override_srvs = [
            self.create_service(
                SetBool, '/sim/' + name, self.make_override_handler(name))
            for name in self.overrides
        ]
        self.timer = self.create_timer(1.0 / rate, self.update)
        self.get_logger().info(
            f'row_perception started at {rate:.1f} Hz, '
            f'cloud={self.params.fused_cloud_topic}')

    def on_drop_perception(self, request, response):
        self.drop_perception = request.data
        response.success = True
        response.message = f'drop_perception={self.drop_perception}'
        return response

    def on_drop_cloud(self, request, response):
        self.drop_cloud = request.data
        if self.drop_cloud:
            # Force the next scan to be accepted immediately instead of
            # waiting a full cloud_timeout; keeps the fallback well inside the
            # controller's observation watchdog.
            self.cloud_time = None
        response.success = True
        response.message = f'drop_cloud={self.drop_cloud}'
        return response

    def make_override_handler(self, mode):
        def handler(request, response):
            self.overrides[mode] = bool(request.data)
            response.success = True
            response.message = f'{mode}={self.overrides[mode]}'
            return response
        return handler

    def apply_overrides(self, observation):
        """Apply the test-only degradation modes to one observation."""
        params = self.params
        if self.overrides['force_conf_slow']:
            observation.confidence = 0.40
            observation.percep_code = 'CONF_SLOW'
            observation.percep_ok = True
            observation.speed_scale = params.degraded_speed_scale
        if self.overrides['force_conf_stop']:
            observation.confidence = 0.10
            observation.percep_code = 'CONF_STOP'
            observation.percep_ok = False
            observation.centerline_valid = False
            observation.speed_scale = 0.0
        if self.overrides['force_width_abnormal']:
            observation.percep_code = 'WIDTH_ABNORMAL'
            observation.percep_ok = False
            observation.centerline_valid = False
            observation.speed_scale = 0.0
        envelope = observation.envelope
        if envelope is not None:
            if self.overrides['force_side_left']:
                envelope.left_clear = 0.0
            if self.overrides['force_side_right']:
                envelope.right_clear = 0.0
            if self.overrides['force_front_blocked']:
                envelope.front = 0.0
        if self.overrides['force_left_wall']:
            observation.d_L = 0.30
            observation.left_valid = True
        if self.overrides['force_right_wall']:
            observation.d_R = -0.30
            observation.right_valid = True

    def on_cloud(self, msg):
        if self.drop_cloud:
            return
        if msg.header.frame_id and msg.header.frame_id.lstrip('/') != 'base_link':
            self.get_logger().warn(
                f'fused cloud frame={msg.header.frame_id!r}, expected base_link')
            return
        points = cloud_to_base(msg)
        if not points:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self.latest_points = points
        self.latest_time = now
        self.cloud_time = now
        self.latest_seq += 1

    def on_scan(self, msg):
        """Compatibility path: project a single scan using configured offsets."""
        now = self.get_clock().now().nanoseconds / 1e9
        # Only fall back to a single scan when the fused cloud has actually
        # gone stale; a cloud that arrived once must not lock this path out.
        if (self.cloud_time is not None
                and now - self.cloud_time <= self.params.cloud_timeout):
            return
        points = scan_to_base(msg, self.params)
        if not points:
            return
        self.latest_points = points
        self.latest_time = now
        self.latest_seq += 1

    def update(self):
        if self.latest_points is None:
            return
        if self.drop_perception:
            return
        # The timer only bounds the output rate; skip work when no new cloud
        # or scan has arrived so we do not republish a stale observation.
        if self.latest_seq == self.last_processed_seq:
            return
        self.last_processed_seq = self.latest_seq
        observation = self.perception.update(self.latest_points)
        self.apply_overrides(observation)
        self.observation_pub.publish(
            String(data=json.dumps(
                observation_to_dict(observation, self.params))))


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = RowPerceptionNode()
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
