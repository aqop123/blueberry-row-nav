import math

import pytest
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from blueberry_greenhouse_navigation.map.projection import enu_to_lla, lla_to_enu
from blueberry_sim_bringup.sim_rtk_bridge import extract_truth


def make_transform(frame, x, y, yaw):
    transform = TransformStamped()
    transform.child_frame_id = frame
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.rotation.z = math.sin(yaw / 2.0)
    transform.transform.rotation.w = math.cos(yaw / 2.0)
    return transform


def test_extract_truth_matches_frame():
    msg = TFMessage()
    msg.transforms = [
        make_transform('other/robot', 1.0, 2.0, 0.0),
        make_transform('r100/robot', 10.0, -3.0, math.pi / 2.0),
    ]
    truth = extract_truth(msg, 'r100/robot')
    assert truth is not None
    assert truth[0] == 10.0
    assert truth[1] == -3.0
    assert truth[2] == pytest.approx(math.pi / 2.0)


def test_extract_truth_missing_frame():
    msg = TFMessage()
    msg.transforms = [make_transform('other/robot', 1.0, 2.0, 0.0)]
    assert extract_truth(msg, 'r100/robot') is None


def test_enu_roundtrip_for_sim_origin():
    origin = (30.123456, 120.123456, 0.0)
    enu = (3.5, -7.5, 0.0)
    lla = enu_to_lla(enu, origin)
    back = lla_to_enu(lla, origin)
    assert back[0] == pytest.approx(3.5, abs=1e-6)
    assert back[1] == pytest.approx(-7.5, abs=1e-6)
