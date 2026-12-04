"""Tests for the ground-truth world transform helper."""

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, TransformStamped

from blueberry_sim_bringup.tf_relay import build_world_transform


def test_build_world_transform_copies_pose_and_frames():
    pose = Transform()
    pose.translation.x = 1.0
    pose.translation.y = -7.0
    stamp = Time(sec=3)
    world = build_world_transform(pose, stamp, 'odom', 'base_link')
    assert isinstance(world, TransformStamped)
    assert world.header.frame_id == 'odom'
    assert world.child_frame_id == 'base_link'
    assert world.header.stamp.sec == 3
    assert world.transform.translation.x == 1.0
    assert world.transform.translation.y == -7.0
