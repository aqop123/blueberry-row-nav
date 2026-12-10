"""Tests for the ground-truth world transform helper."""

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, TransformStamped

from blueberry_sim_bringup.tf_relay import build_world_transform, offset_transform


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


def test_offset_transform_copies_without_mutating_source():
    pose = Transform()
    pose.translation.x = 0.18
    pose.translation.y = -0.18
    pose.translation.z = 0.12
    result = offset_transform(pose, 0.10, -0.05)
    assert result.translation.x == 0.28
    assert abs(result.translation.y + 0.23) < 1e-12
    assert result.translation.z == 0.12
    assert pose.translation.x == 0.18
