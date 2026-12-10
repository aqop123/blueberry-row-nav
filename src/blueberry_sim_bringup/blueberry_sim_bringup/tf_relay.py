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

from geometry_msgs.msg import Transform, TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from tf2_msgs.msg import TFMessage

DYNAMIC_DEPTH = 100


def _join(namespace: str, topic: str) -> str:
    namespace = namespace.strip('/')
    return f'/{namespace}/{topic}' if namespace else f'/{topic}'


def offset_transform(transform: Transform, dx: float, dy: float) -> Transform:
    """Copy a transform and apply a planar translation offset."""
    result = Transform()
    result.translation.x = transform.translation.x + dx
    result.translation.y = transform.translation.y + dy
    result.translation.z = transform.translation.z
    result.rotation = transform.rotation
    return result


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
        # Legacy single-source parameter, kept as a fallback.
        self.declare_parameter('laser_source_frame', 'lidar2d_0_laser')
        self.declare_parameter(
            'laser_source_frames', ['lidar2d_0_laser', 'lidar2d_1_laser'])
        self.declare_parameter(
            'laser_alias_frames', ['laser_0_link', 'laser_1_link'])
        self.declare_parameter('laser_alias_offsets', [0.0, 0.0, 0.0, 0.0])
        source = str(self.get_parameter('source_namespace').value)
        target = str(self.get_parameter('target_namespace').value)

        dynamic_qos = QoSProfile(
            depth=DYNAMIC_DEPTH,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        static_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._tf_pub = self.create_publisher(
            TFMessage, _join(target, 'tf'), dynamic_qos)
        self._relay(_join(source, 'tf'), self._tf_pub, dynamic_qos)
        self._static_transforms = {}
        self._static_pub = self.create_publisher(
            TFMessage, _join(target, 'tf_static'), static_qos)
        # Fusion nodes consume base_link -> laser_0_link / laser_1_link.
        # Mirror the namespaced laser mount onto those stable aliases once the
        # real static transform arrives through the relay above.
        sources = [
            str(value).strip('/') for value in
            self.get_parameter('laser_source_frames').value if str(value).strip('/')]
        if not sources:
            legacy = str(self.get_parameter('laser_source_frame').value).strip('/')
            sources = [legacy] if legacy else []
        aliases = [
            str(value).strip('/') for value in
            self.get_parameter('laser_alias_frames').value if str(value).strip('/')]
        self._laser_aliases = list(zip(sources, aliases))
        offset_values = [float(value) for value in
                         self.get_parameter('laser_alias_offsets').value]
        self._alias_offsets = {}
        for index, (_, alias) in enumerate(self._laser_aliases):
            if 2 * index + 1 < len(offset_values):
                self._alias_offsets[alias] = (
                    offset_values[2 * index], offset_values[2 * index + 1])
        self._laser_alias_done = {source: False for source in sources}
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
            child = transform.child_frame_id.strip('/')
            for source, alias in self._laser_aliases:
                if child != source or self._laser_alias_done[source]:
                    continue
                mirrored = TransformStamped()
                mirrored.header.stamp = transform.header.stamp
                mirrored.header.frame_id = transform.header.frame_id.strip('/')
                mirrored.child_frame_id = alias
                dx, dy = self._alias_offsets.get(alias, (0.0, 0.0))
                if dx or dy:
                    mirrored.transform = offset_transform(
                        transform.transform, dx, dy)
                else:
                    mirrored.transform = transform.transform
                key = (mirrored.header.frame_id, mirrored.child_frame_id)
                self._static_transforms[key] = mirrored
                self._laser_alias_done[source] = True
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
