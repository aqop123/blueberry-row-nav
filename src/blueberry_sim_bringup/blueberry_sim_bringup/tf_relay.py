"""Relay the namespaced robot TF tree onto the global /tf topics.

Clearpath publishes its transforms under ``/<namespace>/tf`` and
``/<namespace>/tf_static``.  RViz and most downstream TF consumers listen on
``/tf`` and ``/tf_static``, so without this relay ``base_link`` and
``lidar2d_0_laser`` only exist inside the robot namespace.

When ``ground_truth_topic`` is set, the simulated robot pose is additionally
republished as ``odom -> base_link`` on the global ``/tf``.  Without it the
robot tree has no world root: ``odom`` does not exist, so RViz (fixed frame
``odom``) and the navigation node's visualization-only ``temp_odom`` anchor
both fail.  This is a simulation-only convenience; the controller keeps
integrating ``/feedback_vel`` and never uses this pose.

QoS is preserved: ``tf`` is best-effort friendly reliable/volatile, while
``tf_static`` is reliable/transient-local so late subscribers (for example
RViz started after the robot) still receive the static tree.
"""

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from tf2_msgs.msg import TFMessage

DYNAMIC_DEPTH = 100


def _join(namespace: str, topic: str) -> str:
    namespace = namespace.strip('/')
    return f'/{namespace}/{topic}' if namespace else f'/{topic}'


def build_world_transform(transform, stamp, odom_frame: str,
                          base_frame: str) -> TransformStamped:
    """Wrap a ground-truth pose as an ``odom -> base_link`` transform."""
    world = TransformStamped()
    world.header.stamp = stamp
    world.header.frame_id = odom_frame
    world.child_frame_id = base_frame
    world.transform = transform
    return world


class TfRelay(Node):
    def __init__(self):
        super().__init__('tf_relay')
        self.declare_parameter('source_namespace', '/r100_0000')
        self.declare_parameter('target_namespace', '')
        self.declare_parameter('ground_truth_topic', '')
        self.declare_parameter('truth_frame', '')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        source = str(self.get_parameter('source_namespace').value)
        target = str(self.get_parameter('target_namespace').value)

        dynamic_qos = QoSProfile(
            depth=DYNAMIC_DEPTH,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        static_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._tf_pub = self.create_publisher(
            TFMessage, _join(target, 'tf'), dynamic_qos)
        self._relay(_join(source, 'tf'), self._tf_pub, dynamic_qos)
        self._static_transforms = {}
        self._static_pub = self.create_publisher(
            TFMessage, _join(target, 'tf_static'), static_qos)
        self.create_subscription(
            TFMessage, _join(source, 'tf_static'),
            self._on_static, static_qos)

        self.odom_frame = str(self.get_parameter('odom_frame').value).strip('/')
        self.base_frame = str(self.get_parameter('base_frame').value).strip('/')
        self.truth_frame = str(self.get_parameter('truth_frame').value).strip('/')
        truth_topic = str(self.get_parameter('ground_truth_topic').value)
        if truth_topic and self.truth_frame and self.odom_frame:
            self.create_subscription(
                TFMessage, truth_topic, self._on_truth, DYNAMIC_DEPTH)
            self.get_logger().info(
                f'TF world frame: {truth_topic} -> '
                f'{self.odom_frame}->{self.base_frame}')
        self.get_logger().info(
            f'TF relay: {_join(source, "*")} -> {_join(target, "*")}')

    def _on_static(self, msg: TFMessage) -> None:
        # tf_static is latched per topic, so publishing each incoming message
        # separately would keep only the last publisher's transforms (for
        # example only the lidar mount, not the whole robot tree).  Merge the
        # transforms first and publish the union.
        for transform in msg.transforms:
            key = (transform.header.frame_id, transform.child_frame_id)
            self._static_transforms[key] = transform
        self._static_pub.publish(
            TFMessage(transforms=list(self._static_transforms.values())))

    def _on_truth(self, msg: TFMessage) -> None:
        """Republish the simulated robot pose as ``odom -> base_link``."""
        for transform in msg.transforms:
            if transform.child_frame_id.strip('/') != self.truth_frame:
                continue
            world = build_world_transform(
                transform.transform, self.get_clock().now().to_msg(),
                self.odom_frame, self.base_frame)
            self._tf_pub.publish(TFMessage(transforms=[world]))
            return

    def _relay(self, source: str, publisher, sub_qos) -> None:
        self.create_subscription(
            TFMessage, source, publisher.publish, sub_qos)


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = TfRelay()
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
