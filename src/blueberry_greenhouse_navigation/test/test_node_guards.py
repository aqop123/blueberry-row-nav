from collections import deque
import math
from types import SimpleNamespace
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import pytest
from rclpy.action import GoalResponse
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Header, String

from blueberry_greenhouse_navigation.aisle.aisle_controller_node import (
    AisleControllerNode,
)
from blueberry_greenhouse_navigation.arbitration.arbiter_node import (
    MotionArbiterNode,
)
from blueberry_greenhouse_navigation.localization.cog import CourseOverGround
from blueberry_greenhouse_navigation.localization.ekf import Ekf3
from blueberry_greenhouse_navigation.localization.local_odometry import (
    LocalOdometry,
)
from blueberry_greenhouse_navigation.localization.localization_node import (
    LocalizationNode,
)
from blueberry_greenhouse_navigation.localization.rtk_adapter_node import (
    RtkAdapterNode,
)
from blueberry_greenhouse_navigation.map.projection import EnuProjector
from blueberry_greenhouse_navigation.manager import (
    navigation_manager_node as manager_module,
)
from blueberry_greenhouse_navigation.manager.navigation_manager_node import (
    NavigationManagerNode,
)
from blueberry_greenhouse_navigation.row_adapter.row_exit_supervisor import (
    RowExitParams,
)
from blueberry_greenhouse_navigation.row_adapter.row_nav_adapter_node import (
    RowNavAdapterNode,
)
from blueberry_navigation_interfaces.msg import LocalizationStatus, RtkFix


class FakeLogger:
    def __init__(self):
        self.warnings = []
        self.infos = []
        self.errors = []

    def warn(self, message, **_kwargs):
        self.warnings.append(message)

    def info(self, message, **_kwargs):
        self.infos.append(message)

    def error(self, message, **_kwargs):
        self.errors.append(message)


def make_localization_stub():
    node = object.__new__(LocalizationNode)
    node.logger = FakeLogger()
    node.get_logger = lambda: node.logger
    node.ekf = Ekf3(pos_var=0.001, yaw_var=0.001)
    node.local = LocalOdometry()
    node.cog = CourseOverGround()
    node.health = SimpleNamespace(max_feedback_age=0.3, anomaly_start=None)
    node.fix_type_acceptable = lambda fix_type: True
    node.gps_offset = (0.0, 0.0)
    node.ekf.set_pose(0.0, 0.0, 0.0, 0.001, 0.001)
    node.local_pose_initialized = True
    node.heading_initialized = True
    node.pending_rtk = None
    node.last_fix_type = 3
    node.last_rtk_stamp = None
    node.max_position_jump = 1.0
    node.max_innovation_chi2 = 9.21
    node.rtk_min_variance = 0.0001
    node.initial_pos_var = 0.25
    node.initial_yaw_var = 0.0025
    node.latest_antenna = None
    node.heading_anchor = None
    node.reacquire_candidate = None
    node.reacquire_count = 0
    node.last_jump_time = None
    node.transient_hold_duration = 1.5
    node.reacquire_radius = 0.30
    node.reacquire_confirmations = 3
    node.latest_velocity = (0.0, 0.0, 0.0)
    node.cog_min_speed = 0.05
    node.cog_max_lateral_speed = 0.05
    node.cog_max_yaw_rate = 0.10
    node.feedback_time = None
    node.stamped_vel_active = False
    node.vel_samples = deque()
    node.last_vel_stamp = None
    node.last_stamped_time = None
    node.stamped_vel_timeout = 0.2
    node.q_xy = 0.0
    node.q_yaw = 0.0
    return node


def rtk_fix(x=0.0, y=0.0, cov_xx=0.0004, cov_xy=0.0, cov_yy=0.0004):
    msg = RtkFix()
    msg.valid = True
    msg.fix_type = 3
    msg.x = float(x)
    msg.y = float(y)
    msg.covariance[0] = float(cov_xx)
    msg.covariance[1] = float(cov_xy)
    msg.covariance[4] = float(cov_yy)
    return msg


def test_localization_rejects_non_finite_rtk_covariance():
    node = make_localization_stub()
    node.local_pose_initialized = False
    node.pending_rtk = rtk_fix(x=1.0, y=2.0, cov_xx=float('nan'))
    node.process_rtk(0.0)
    assert node.pending_rtk is None
    assert not node.local_pose_initialized
    assert node.latest_antenna is None
    assert node.last_rtk_stamp is None
    assert any('non-finite covariance' in warning
               for warning in node.logger.warnings)


def test_localization_mahalanobis_gate_rejects_short_jump():
    node = make_localization_stub()
    # 0.15 m is within max_position_jump=1.0, but exceeds 9.21 sigma^2
    # against the tight prior covariance.
    node.pending_rtk = rtk_fix(x=0.15, y=0.0)
    node.process_rtk(0.0)
    assert node.latest_antenna is None
    assert node.ekf.x == pytest.approx(0.0)
    assert node.last_jump_time == 0.0

    node.pending_rtk = rtk_fix(x=0.02, y=0.0)
    node.process_rtk(1.0)
    assert node.latest_antenna == pytest.approx((0.02, 0.0))
    assert node.last_rtk_stamp == 1.0


def test_stamped_velocity_timeout_falls_back():
    node = make_localization_stub()
    node.stamped_vel_active = True
    node.last_stamped_time = 10.0
    node.last_vel_stamp = 10.0
    node.vel_samples.append((10.0, (0.1, 0.0, 0.0)))
    assert node.take_vel_samples(now=11.0) is None
    assert not node.stamped_vel_active
    assert node.last_vel_stamp is None
    assert len(node.vel_samples) == 0
    assert any('timed out' in warning for warning in node.logger.warnings)


def test_apply_velocity_uses_deadband_and_slip_for_ekf():
    node = make_localization_stub()
    node.local = LocalOdometry(deadband=0.02, slip_x=2.0)
    node.ekf = Ekf3(pos_var=1.0, yaw_var=1.0)
    node.apply_velocity((0.01, 0.0, 0.0), 0.1)
    assert node.ekf.x == pytest.approx(0.0)
    assert node.local.x == pytest.approx(0.0)

    node.apply_velocity((0.10, 0.0, 0.0), 0.1)
    assert node.ekf.x == pytest.approx(0.02)
    assert node.local.x == pytest.approx(0.01)


def test_initial_heading_service_reanchors_lever_arm():
    node = make_localization_stub()
    node.gps_offset = (1.0, 0.0)
    node.latest_antenna = (2.0, 4.0)
    node.local.psi = 0.0
    request = SimpleNamespace(yaw=math.pi / 2.0)
    response = SimpleNamespace(success=False, message='')
    result = node.on_set_initial_heading(request, response)
    assert result.success
    assert node.ekf.x == pytest.approx(2.0, abs=1e-9)
    assert node.ekf.y == pytest.approx(3.0, abs=1e-9)
    assert node.heading_initialized
    assert node.heading_anchor == pytest.approx((2.0, 4.0, 0.0))


def test_initial_heading_service_rejects_non_finite_yaw():
    node = make_localization_stub()
    request = SimpleNamespace(yaw=float('nan'))
    response = SimpleNamespace(success=True, message='')
    result = node.on_set_initial_heading(request, response)
    assert not result.success
    assert 'finite' in result.message


def make_rtk_adapter_stub():
    node = object.__new__(RtkAdapterNode)
    node.frame_id = 'map'
    node.navsat_fix_type = 3
    node.planar_fix_type = 3
    node.float_covariance_threshold = 0.01
    node.origin = (0.0, 0.0, 0.0)
    node.projector = EnuProjector(node.origin)
    node.last_input_time = None
    node.calls = []
    node.publish_fix = lambda *args, **kwargs: node.calls.append(args)
    node.now_seconds = lambda: 0.0
    return node


def test_rtk_adapter_rejects_non_finite_navsat_covariance():
    node = make_rtk_adapter_stub()
    msg = NavSatFix()
    msg.header = Header()
    msg.latitude = 0.0
    msg.longitude = 0.0
    msg.altitude = 0.0
    msg.position_covariance_type = 2
    msg.position_covariance[0] = float('nan')
    node.on_navsatfix(msg)
    assert len(node.calls) == 1
    _stamp, valid, fix_type, x, y, z, covariance = node.calls[0]
    assert not valid
    assert fix_type == 0
    assert (x, y, z) == (0.0, 0.0, 0.0)
    assert covariance == [0.0] * 9


def test_rtk_adapter_rejects_non_finite_planar_covariance():
    node = make_rtk_adapter_stub()
    msg = PoseWithCovarianceStamped()
    msg.header = Header()
    msg.pose.pose.position.x = 1.0
    msg.pose.pose.position.y = 2.0
    msg.pose.covariance[0] = float('inf')
    node.on_planar(msg)
    assert len(node.calls) == 1
    _stamp, valid, fix_type, x, y, z, covariance = node.calls[0]
    assert not valid
    assert fix_type == 0
    assert (x, y, z) == (0.0, 0.0, 0.0)
    assert covariance == [0.0] * 9


@pytest.mark.parametrize('node_class', [
    AisleControllerNode,
    RowNavAdapterNode,
    NavigationManagerNode,
])
def test_goal_callbacks_reject_concurrent_goals(node_class):
    node = object.__new__(node_class)
    logger = FakeLogger()
    node.get_logger = lambda: logger
    node._goal_lock = threading.Lock()
    node._busy = False
    barrier = threading.Barrier(8)
    results = []
    lock = threading.Lock()

    def request_goal():
        barrier.wait()
        response = node._goal_callback(SimpleNamespace())
        with lock:
            results.append(response)

    threads = [threading.Thread(target=request_goal) for _ in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    assert results.count(GoalResponse.ACCEPT) == 1
    assert results.count(GoalResponse.REJECT) == 7
    assert any('rejecting concurrent' in warning
               for warning in logger.warnings)


def _parameter(value):
    return SimpleNamespace(value=value)


def test_row_adapter_feedback_freshness():
    node = object.__new__(RowNavAdapterNode)
    node.feedback = (0.0, 0.0, 0.0)
    node.feedback_time = time.monotonic()
    node.exit_params = RowExitParams(stop_velocity_threshold=0.01)
    node.get_parameter = lambda name: _parameter(0.5)
    assert node._feedback_is_zero_and_fresh()

    node.feedback = (0.2, 0.0, 0.0)
    assert not node._feedback_is_zero_and_fresh()

    node.feedback = (0.0, 0.0, 0.0)
    node.feedback_time = time.monotonic() - 10.0
    assert not node._feedback_is_zero_and_fresh()


def test_row_adapter_pose_freshness():
    node = object.__new__(RowNavAdapterNode)
    node.pose = (0.0, 0.0, 0.0)
    node.pose_time = time.monotonic()
    node.get_parameter = lambda name: _parameter(0.5)
    assert node._pose_is_fresh()
    node.pose_time = time.monotonic() - 10.0
    assert not node._pose_is_fresh()


def test_manager_feedback_freshness():
    node = object.__new__(NavigationManagerNode)
    node.feedback = (0.0, 0.0, 0.0)
    node.feedback_time = time.monotonic()
    node.get_parameter = lambda name: _parameter(0.5)
    assert node._feedback_is_zero_and_fresh()

    node.feedback = (0.0, 0.1, 0.0)
    assert not node._feedback_is_zero_and_fresh()

    node.feedback = (0.0, 0.0, 0.0)
    node.feedback_time = time.monotonic() - 10.0
    assert not node._feedback_is_zero_and_fresh()


def test_row_adapter_nav_state_parsing_uses_shared_helper():
    node = object.__new__(RowNavAdapterNode)
    node.nav_state = ''
    node.nav_reason = ''
    node.nav_seq = 4
    node._nav_event = threading.Event()
    node.on_nav_state(String(
        data='{"state":"IDLE","reason":"GOAL_REACHED","goal_seq":5}'))
    assert node.nav_state == 'IDLE'
    assert node.nav_reason == 'GOAL_REACHED'
    assert node.nav_seq == 5
    assert node._nav_event.is_set()

    node._nav_event.clear()
    node.on_nav_state(String(data='not json'))
    assert node.nav_state == 'IDLE'
    assert node.nav_reason == 'GOAL_REACHED'
    assert node.nav_seq == 5
    assert not node._nav_event.is_set()


def test_arbiter_node_reuses_cmd_vel_message():
    node = object.__new__(MotionArbiterNode)
    node.cmd_msg = Twist()
    node.feedback = (0.0, 0.0, 0.0)
    node.now_seconds = lambda: 1.0
    node.arbiter = SimpleNamespace(
        tick=lambda now, feedback: ((0.2, 0.0, 0.0), 'ok'))
    published = []
    node.cmd_pub = SimpleNamespace(publish=published.append)
    node.get_logger = lambda: FakeLogger()

    node.tick()
    node.tick()

    assert len(published) == 2
    assert published[0] is node.cmd_msg
    assert published[1] is node.cmd_msg
    assert published[0].linear.x == pytest.approx(0.2)


def test_localization_node_reuses_output_messages():
    node = make_localization_stub()
    node.map_frame = 'map'
    node.odom_frame = 'odom'
    node.base_frame = 'base_link'
    node._local_odom_msg = Odometry()
    node._global_odom_msg = Odometry()
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped
    node._odom_to_base_tf = TransformStamped()
    node._map_to_odom_tf = TransformStamped()
    node._status_msg = LocalizationStatus()
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=Time))
    published = {'local': [], 'global': [], 'status': [], 'tf': []}
    node.odom_local_pub = SimpleNamespace(
        publish=published['local'].append)
    node.odom_global_pub = SimpleNamespace(
        publish=published['global'].append)
    node.status_pub = SimpleNamespace(
        publish=published['status'].append)
    node.tf_broadcaster = SimpleNamespace(
        sendTransform=lambda transforms: published['tf'].append(transforms))

    node.publish_odometry(0.0)
    node.publish_odometry(0.0)
    node.publish_status(0.0, 0, 'OK', 0.0)
    node.publish_status(0.0, 0, 'OK', 0.0)

    assert published['local'][0] is node._local_odom_msg
    assert published['local'][1] is node._local_odom_msg
    assert published['global'][0] is node._global_odom_msg
    assert published['status'][0] is node._status_msg
    assert published['status'][1] is node._status_msg
    assert published['tf'][0][0] is node._odom_to_base_tf
    assert published['tf'][1][0] is node._odom_to_base_tf
    assert published['tf'][0][1] is node._map_to_odom_tf
    assert published['tf'][1][1] is node._map_to_odom_tf


class FakeFuture:
    def __init__(self):
        self._done = False
        self._callback = None

    def done(self):
        return self._done

    def add_done_callback(self, callback):
        self._callback = callback

    def complete(self):
        self._done = True
        self._callback(self)


def test_manager_wait_future_wakes_on_callback(monkeypatch):
    monkeypatch.setattr(manager_module.rclpy, 'ok', lambda: True)
    node = object.__new__(NavigationManagerNode)
    node._raise_if_canceled = lambda: None
    future = FakeFuture()

    def finish():
        time.sleep(0.03)
        future.complete()

    thread = threading.Thread(target=finish)
    thread.start()
    start = time.monotonic()
    assert node._wait_future(future, 1.0)
    elapsed = time.monotonic() - start
    thread.join()
    assert elapsed < 0.5

    stalled = FakeFuture()
    assert not node._wait_future(stalled, 0.01)
