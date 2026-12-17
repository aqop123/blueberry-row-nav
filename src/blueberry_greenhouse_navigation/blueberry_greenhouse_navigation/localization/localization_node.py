"""Global localization node: local integration, RTK fusion and health."""

import math
from collections import deque
from typing import Optional, Tuple

from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from blueberry_navigation_interfaces.msg import LocalizationStatus, RtkFix
from blueberry_navigation_interfaces.srv import SetInitialHeading

from blueberry_greenhouse_navigation.common.geometry import (
    wrap_to_pi,
    yaw_to_quaternion,
)
from blueberry_greenhouse_navigation.common.parameters import (
    declare_parameters,
)
from .cog import CourseOverGround
from .ekf import Ekf3
from .health import (
    FIXED,
    FLOAT,
    NO_FIX,
    LocalizationHealth,
)
from .local_odometry import LocalOdometry

DEFAULT_RTK_VARIANCE = {
    FIXED: 0.0004,
    FLOAT: 0.04,
}


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) / 1e9


class LocalizationNode(Node):
    def __init__(self):
        super().__init__('blueberry_localization')
        self._declare_parameters()
        self._validate_parameters()

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.control_rate = max(
            1.0, float(self.get_parameter('control_rate').value))
        self.deadband = float(self.get_parameter('vel_deadband').value)
        self.q_xy = float(self.get_parameter('process_noise_xy').value)
        self.q_yaw = float(self.get_parameter('process_noise_yaw').value)
        self.initial_pos_var = float(
            self.get_parameter('initial_position_variance').value)
        self.initial_yaw_var = float(
            self.get_parameter('initial_yaw_variance').value)
        self.rtk_min_variance = float(
            self.get_parameter('rtk_min_variance').value)
        self.max_position_jump = float(
            self.get_parameter('max_position_jump').value)
        self.max_innovation_chi2 = float(
            self.get_parameter('max_innovation_chi2').value)
        self.stamped_vel_timeout = float(
            self.get_parameter('stamped_vel_timeout').value)
        self.min_motion_for_heading_align = float(
            self.get_parameter('min_motion_for_heading_align').value)
        self.cog_min_speed = float(
            self.get_parameter('cog_min_speed').value)
        self.cog_max_lateral_speed = float(
            self.get_parameter('cog_max_lateral_speed').value)
        self.cog_max_yaw_rate = float(
            self.get_parameter('cog_max_yaw_rate').value)
        self.cog_rtk_sigma = float(
            self.get_parameter('cog_rtk_sigma').value)
        self.cog_min_variance = float(
            self.get_parameter('cog_min_variance').value)
        self.reacquire_confirmations = int(
            self.get_parameter('reacquire_confirmations').value)
        self.reacquire_radius = float(
            self.get_parameter('reacquire_radius').value)
        self.gps_offset = (
            float(self.get_parameter('gps_x_offset').value),
            float(self.get_parameter('gps_y_offset').value),
        )
        self.transient_hold_duration = float(
            self.get_parameter('transient_hold_duration').value)

        self.local = LocalOdometry(
            deadband=self.deadband,
            slip_x=float(self.get_parameter('k_slip_x').value),
            slip_y=float(self.get_parameter('k_slip_y').value),
            slip_yaw=float(self.get_parameter('k_slip_yaw').value))
        self.ekf = Ekf3(self.initial_pos_var, self.initial_yaw_var)
        self.cog = CourseOverGround(
            min_baseline=float(self.get_parameter('cog_min_baseline').value),
            max_age=float(self.get_parameter('cog_max_age').value),
            max_yaw_change=float(
                self.get_parameter('cog_max_yaw_change').value))
        self.health = LocalizationHealth(
            max_pose_age=float(self.get_parameter('max_pose_age').value),
            max_feedback_age=float(
                self.get_parameter('max_feedback_age').value),
            max_position_covariance=float(
                self.get_parameter('max_position_covariance').value),
            max_yaw_covariance=float(
                self.get_parameter('max_yaw_covariance').value),
            transient_hold_duration=self.transient_hold_duration,
            recovery_stable_duration=float(
                self.get_parameter('recovery_stable_duration').value),
            require_rtk_fixed=bool(
                self.get_parameter('require_rtk_fixed').value))

        self.local_pose_initialized = False
        self.heading_initialized = False
        self.latest_velocity = (0.0, 0.0, 0.0)
        self.feedback_time: Optional[float] = None
        self.vel_samples = deque()
        self.last_vel_stamp: Optional[float] = None
        self.last_stamped_time: Optional[float] = None
        self.stamped_vel_active = False
        self.pending_rtk = None
        self.last_fix_type = NO_FIX
        self.last_rtk_stamp: Optional[float] = None
        self.last_jump_time: Optional[float] = None
        self.latest_antenna: Optional[Tuple[float, float]] = None
        self.heading_anchor: Optional[Tuple[float, float, float]] = None
        self.reacquire_candidate = None
        self.reacquire_count = 0

        initial_yaw = float(self.get_parameter('initial_yaw').value)
        if math.isfinite(initial_yaw):
            self.ekf.set_heading(initial_yaw, self.initial_yaw_var)
            self.heading_initialized = True
            self.get_logger().info(
                f'heading initialised from parameter: {initial_yaw:.4f} rad')

        self.rtk_sub = self.create_subscription(
            RtkFix, str(self.get_parameter('rtk_topic').value),
            self.on_rtk, 20)
        self.vel_sub = self.create_subscription(
            Twist, str(self.get_parameter('feedback_vel_topic').value),
            self.on_feedback, 20)
        self.vel_stamped_sub = self.create_subscription(
            TwistStamped,
            str(self.get_parameter('feedback_vel_stamped_topic').value),
            self.on_feedback_stamped, 20)

        self.odom_global_pub = self.create_publisher(
            Odometry, str(self.get_parameter('odom_global_topic').value), 20)
        self.odom_local_pub = self.create_publisher(
            Odometry, str(self.get_parameter('odom_local_topic').value), 20)
        self.status_pub = self.create_publisher(
            LocalizationStatus,
            str(self.get_parameter('status_topic').value), 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.set_heading_srv = self.create_service(
            SetInitialHeading, '/localization/set_initial_heading',
            self.on_set_initial_heading)

        # Reused output messages avoid allocating several ROS objects every
        # control cycle.
        self._local_odom_msg = Odometry()
        self._global_odom_msg = Odometry()
        self._odom_to_base_tf = TransformStamped()
        self._map_to_odom_tf = TransformStamped()
        self._status_msg = LocalizationStatus()

        self.period = 1.0 / self.control_rate
        now = self.now_seconds()
        self.last_tick = now
        self.timer = self.create_timer(self.period, self.tick)
        self.get_logger().info(
            f'blueberry_localization started at {self.control_rate:.1f} Hz')

    def _declare_parameters(self):
        declare_parameters(self, {
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'feedback_vel_topic': '/feedback_vel',
            'feedback_vel_stamped_topic': '/feedback_vel_stamped',
            'rtk_topic': '/rtk/fix',
            'odom_global_topic': '/odometry/global',
            'odom_local_topic': '/odometry/local',
            'status_topic': '/localization/status',
            'gps_x_offset': 0.0,
            'gps_y_offset': 0.0,
            'initial_yaw': float('nan'),
            'control_rate': 50.0,
            'vel_deadband': 0.01,
            'k_slip_x': 1.0,
            'k_slip_y': 1.0,
            'k_slip_yaw': 1.0,
            'process_noise_xy': 0.0025,
            'process_noise_yaw': 0.00001,
            'initial_position_variance': 0.25,
            'initial_yaw_variance': 0.0025,
            'rtk_min_variance': 0.0001,
            'max_pose_age': 0.30,
            'max_feedback_age': 0.30,
            'max_position_covariance': 0.05,
            'max_yaw_covariance': 0.01,
            'max_position_jump': 0.40,
            'max_innovation_chi2': 9.21,
            'stamped_vel_timeout': 0.2,
            'min_motion_for_heading_align': 0.80,
            'cog_min_baseline': 0.30,
            'cog_max_age': 2.5,
            'cog_max_yaw_change': 0.15,
            'cog_min_speed': 0.05,
            'cog_max_lateral_speed': 0.05,
            'cog_max_yaw_rate': 0.10,
            'cog_rtk_sigma': 0.03,
            'cog_min_variance': 0.0025,
            'transient_hold_duration': 1.5,
            'recovery_stable_duration': 3.0,
            'require_rtk_fixed': True,
            'reacquire_confirmations': 3,
            'reacquire_radius': 0.30,
        })

    def _validate_parameters(self):
        positive = (
            'control_rate', 'rtk_min_variance', 'max_pose_age',
            'max_feedback_age', 'max_position_covariance',
            'max_yaw_covariance', 'max_position_jump', 'max_innovation_chi2',
            'stamped_vel_timeout', 'min_motion_for_heading_align',
            'cog_min_baseline', 'cog_max_age', 'cog_rtk_sigma',
            'cog_min_variance', 'transient_hold_duration',
            'recovery_stable_duration', 'reacquire_radius',
            'initial_position_variance', 'initial_yaw_variance',
            'k_slip_x', 'k_slip_y', 'k_slip_yaw',
        )
        nonnegative = (
            'vel_deadband', 'process_noise_xy', 'process_noise_yaw',
            'cog_max_yaw_change', 'cog_min_speed', 'cog_max_lateral_speed',
            'cog_max_yaw_rate',
        )
        for name in positive:
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise RuntimeError(
                    f'blueberry_localization: parameter {name} must be '
                    f'finite and > 0 (got {value!r})')
        for name in nonnegative:
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value < 0.0:
                raise RuntimeError(
                    f'blueberry_localization: parameter {name} must be '
                    f'finite and >= 0 (got {value!r})')
        for name in ('gps_x_offset', 'gps_y_offset'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value):
                raise RuntimeError(
                    f'blueberry_localization: parameter {name} must be '
                    f'finite (got {value!r})')
        if int(self.get_parameter('reacquire_confirmations').value) < 1:
            raise RuntimeError(
                'blueberry_localization: reacquire_confirmations must be '
                '>= 1')

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------ input
    def on_rtk(self, msg: RtkFix):
        self.pending_rtk = msg

    def on_feedback(self, msg: Twist):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(value) for value in velocity):
            return
        self.latest_velocity = velocity
        self.feedback_time = self.now_seconds()

    def on_feedback_stamped(self, msg: TwistStamped):
        stamp = stamp_seconds(msg.header.stamp)
        velocity = (msg.twist.linear.x, msg.twist.linear.y,
                    msg.twist.angular.z)
        if not math.isfinite(stamp) or not all(
                math.isfinite(value) for value in velocity):
            return
        now = self.now_seconds()
        self.latest_velocity = velocity
        self.feedback_time = now
        self.last_stamped_time = now
        self.vel_samples.append((stamp, velocity))
        if len(self.vel_samples) > 2000:
            self.vel_samples.popleft()
        self.stamped_vel_active = True

    def take_vel_samples(self, now: Optional[float] = None):
        if not self.stamped_vel_active:
            return None
        if now is None:
            now = self.now_seconds()
        if self.last_stamped_time is None or (
                now - self.last_stamped_time > self.stamped_vel_timeout):
            self.stamped_vel_active = False
            self.last_vel_stamp = None
            self.vel_samples.clear()
            self.get_logger().warn(
                'stamped feedback timed out; falling back to /feedback_vel',
                throttle_duration_sec=2.0)
            return None
        samples = list(self.vel_samples)
        self.vel_samples.clear()
        if not samples:
            return []
        result = []
        for stamp, velocity in samples:
            if self.last_vel_stamp is None:
                self.last_vel_stamp = stamp
                continue
            dt = stamp - self.last_vel_stamp
            self.last_vel_stamp = stamp
            if dt <= 0.0 or dt > 0.5:
                self.local.freeze_previous()
                continue
            result.append((velocity, dt))
        return result

    # ---------------------------------------------------------------- geometry
    def antenna_position(self, x: float, y: float,
                         psi: float) -> Tuple[float, float]:
        ox, oy = self.gps_offset
        cos_psi, sin_psi = math.cos(psi), math.sin(psi)
        return x + cos_psi * ox - sin_psi * oy, \
            y + sin_psi * ox + cos_psi * oy

    def base_from_antenna(self, ax: float, ay: float,
                          psi: float) -> Tuple[float, float]:
        ox, oy = self.gps_offset
        cos_psi, sin_psi = math.cos(psi), math.sin(psi)
        return ax - (cos_psi * ox - sin_psi * oy), \
            ay - (sin_psi * ox + cos_psi * oy)

    # -------------------------------------------------------------- integration
    def apply_velocity(self, velocity, dt: float):
        vx, vy, wz = velocity
        eff_vx, eff_vy, eff_wz = self.local.effective_velocity(vx, vy, wz)
        self.local.integrate(vx, vy, wz, dt)
        self.ekf.predict(eff_vx, eff_vy, eff_wz, dt,
                         self.q_xy, self.q_yaw)

    def _reanchor_lever_arm(self):
        if self.latest_antenna is None:
            return
        bx, by = self.base_from_antenna(
            self.latest_antenna[0], self.latest_antenna[1], self.ekf.psi)
        if math.isfinite(bx) and math.isfinite(by):
            self.ekf.set_position(bx, by)

    def motion_gate(self) -> bool:
        vx, vy, wz = self.latest_velocity
        return (abs(vx) >= self.cog_min_speed
                and abs(vy) <= self.cog_max_lateral_speed
                and abs(wz) <= self.cog_max_yaw_rate)

    # -------------------------------------------------------------------- RTK
    def fix_type_acceptable(self, fix_type: int) -> bool:
        return self.health.fix_type_ok(fix_type)

    def process_rtk(self, now: float):
        msg = self.pending_rtk
        self.pending_rtk = None
        if msg is None:
            return
        self.last_fix_type = int(msg.fix_type)
        if not msg.valid or int(msg.fix_type) == NO_FIX:
            return
        if not all(math.isfinite(value) for value in (msg.x, msg.y)):
            return

        fix_type = int(msg.fix_type)
        if not self.fix_type_acceptable(fix_type):
            # Transient hold: do not feed a degraded RTK solution into the
            # filter.  The health monitor keeps the vehicle in DEGRADED for
            # transient_hold_duration before escalating to INVALID.
            return
        try:
            r_xx = float(msg.covariance[0])
            r_yy = float(msg.covariance[4])
            r_xy = float(msg.covariance[1])
        except (IndexError, TypeError, ValueError):
            return
        if not all(math.isfinite(value) for value in (r_xx, r_yy, r_xy)):
            self.get_logger().warn(
                'rejecting RTK fix with non-finite covariance',
                throttle_duration_sec=2.0)
            return
        default_variance = DEFAULT_RTK_VARIANCE.get(fix_type, 1.0)
        if r_xx <= 0.0:
            r_xx = default_variance
        if r_yy <= 0.0:
            r_yy = default_variance
        r_xx = max(r_xx, self.rtk_min_variance)
        r_yy = max(r_yy, self.rtk_min_variance)

        psi_for_lever = self.ekf.psi if self.heading_initialized else 0.0
        z_base = self.base_from_antenna(msg.x, msg.y, psi_for_lever)
        if not all(math.isfinite(value) for value in z_base):
            return
        jump = math.hypot(z_base[0] - self.ekf.x,
                          z_base[1] - self.ekf.y) \
            if self.local_pose_initialized else 0.0
        mahalanobis2 = (
            self.ekf.position_innovation_squared(
                z_base[0], z_base[1], r_xx, r_yy, r_xy)
            if self.local_pose_initialized else 0.0)
        gated = (jump > self.max_position_jump
                 or mahalanobis2 > self.max_innovation_chi2)
        long_outage = (
            self.last_rtk_stamp is not None
            and now - self.last_rtk_stamp > self.transient_hold_duration)
        if gated:
            if long_outage and self.accept_reacquire(msg, now):
                pass
            else:
                self.last_jump_time = now
                return
        else:
            self.reacquire_candidate = None
            self.reacquire_count = 0

        self.latest_antenna = (float(msg.x), float(msg.y))
        if not self.local_pose_initialized:
            self.ekf.set_pose(
                z_base[0], z_base[1], self.ekf.psi,
                self.initial_pos_var, self.ekf.P[2, 2])
            self.local_pose_initialized = True
            self.heading_anchor = (msg.x, msg.y, self.local.psi)
            self.cog.reset()
        else:
            self.ekf.update_position(
                z_base[0], z_base[1], r_xx, r_yy, r_xy)

        self.cog.add(now, msg.x, msg.y, self.local.psi)
        self.update_heading(msg, now)

        self.last_rtk_stamp = now
        self.last_jump_time = None
        if self.heading_anchor is None:
            self.heading_anchor = (msg.x, msg.y, self.local.psi)

    def accept_reacquire(self, msg, now: float) -> bool:
        """Allow a position reset after an outage without accepting a flypoint."""
        if self.reacquire_candidate is None:
            self.reacquire_candidate = (msg.x, msg.y)
            self.reacquire_count = 1
            self.last_jump_time = now
            return False
        distance = math.hypot(
            msg.x - self.reacquire_candidate[0],
            msg.y - self.reacquire_candidate[1])
        if distance > self.reacquire_radius:
            self.reacquire_candidate = (msg.x, msg.y)
            self.reacquire_count = 1
            self.last_jump_time = now
            return False
        self.reacquire_candidate = (msg.x, msg.y)
        self.reacquire_count += 1
        if self.reacquire_count < max(1, self.reacquire_confirmations):
            self.last_jump_time = now
            return False
        psi_for_lever = self.ekf.psi if self.heading_initialized else 0.0
        z_base = self.base_from_antenna(msg.x, msg.y, psi_for_lever)
        self.ekf.set_pose(
            z_base[0], z_base[1], self.ekf.psi,
            self.initial_pos_var, self.ekf.P[2, 2])
        self.local_pose_initialized = True
        self.heading_anchor = (msg.x, msg.y, self.local.psi)
        self.cog.reset()
        self.reacquire_candidate = None
        self.reacquire_count = 0
        self.last_jump_time = None
        self.get_logger().warn('RTK position re-acquired after outage')
        return True

    def update_heading(self, msg, now: float):
        if not self.motion_gate():
            return
        vx = self.latest_velocity[0]
        if not self.heading_initialized:
            if self.heading_anchor is None:
                return
            dx = msg.x - self.heading_anchor[0]
            dy = msg.y - self.heading_anchor[1]
            distance = math.hypot(dx, dy)
            if distance < self.min_motion_for_heading_align:
                return
            local_change = math.atan2(
                math.sin(self.local.psi - self.heading_anchor[2]),
                math.cos(self.local.psi - self.heading_anchor[2]))
            if abs(local_change) > self.cog.max_yaw_change:
                return
            heading = math.atan2(dy, dx) - local_change
            if vx < 0.0:
                heading += math.pi
            self.ekf.set_heading(heading, self.initial_yaw_var)
            self._reanchor_lever_arm()
            self.heading_initialized = True
            self.heading_anchor = (msg.x, msg.y, self.local.psi)
            self.cog.reset()
            self.get_logger().info(
                f'heading initialised by COG: {wrap_to_pi(heading):.4f} rad '
                f'over {distance:.2f} m')
            return

        estimate = self.cog.estimate(now)
        if estimate is None:
            return
        heading = estimate.heading - estimate.local_yaw_change
        if vx < 0.0:
            heading += math.pi
        variance = max(
            self.cog_min_variance,
            2.0 * self.cog_rtk_sigma ** 2
            / max(estimate.baseline ** 2, 1e-6))
        self.ekf.update_heading(heading, variance)

    # ------------------------------------------------------------------- tick
    def tick(self):
        now = self.now_seconds()
        dt = now - self.last_tick
        self.last_tick = now
        if dt <= 0.0 or dt > 0.5:
            dt = self.period

        samples = self.take_vel_samples(now)
        if samples is not None:
            for velocity, sample_dt in samples:
                self.apply_velocity(velocity, sample_dt)
        else:
            feedback_age = (
                now - self.feedback_time
                if self.feedback_time is not None else float('inf'))
            if feedback_age <= self.health.max_feedback_age:
                self.apply_velocity(self.latest_velocity, dt)

        self.process_rtk(now)

        rtk_age = (now - self.last_rtk_stamp
                   if self.last_rtk_stamp is not None else float('inf'))
        feedback_age = (now - self.feedback_time
                        if self.feedback_time is not None else float('inf'))
        jump_recent = (
            self.last_jump_time is not None
            and now - self.last_jump_time <= self.health.max_pose_age)
        state, message = self.health.update(
            now=now,
            rtk_age=rtk_age,
            feedback_age=feedback_age,
            fix_type=self.last_fix_type,
            heading_initialized=self.heading_initialized,
            pos_cov=self.ekf.position_covariance(),
            yaw_cov=self.ekf.yaw_covariance(),
            jump_recent=jump_recent)

        self.publish_odometry(now)
        self.publish_status(now, state, message, rtk_age)

    # ---------------------------------------------------------------- outputs
    @staticmethod
    def fill_pose(message, x, y, yaw):
        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw

    def publish_odometry(self, now: float):
        stamp = self.get_clock().now().to_msg()
        local = self._local_odom_msg
        local.header.stamp = stamp
        local.header.frame_id = self.odom_frame
        local.child_frame_id = self.base_frame
        self.fill_pose(local, self.local.x, self.local.y, self.local.psi)
        local.pose.covariance[0] = 0.01
        local.pose.covariance[7] = 0.01
        local.pose.covariance[35] = 0.0025
        vx, vy, wz = self.latest_velocity
        local.twist.twist.linear.x = vx
        local.twist.twist.linear.y = vy
        local.twist.twist.angular.z = wz
        self.odom_local_pub.publish(local)

        global_msg = self._global_odom_msg
        global_msg.header.stamp = stamp
        global_msg.header.frame_id = self.map_frame
        global_msg.child_frame_id = self.base_frame
        self.fill_pose(global_msg, self.ekf.x, self.ekf.y, self.ekf.psi)
        global_msg.pose.covariance[0] = float(self.ekf.P[0, 0])
        global_msg.pose.covariance[1] = float(self.ekf.P[0, 1])
        global_msg.pose.covariance[6] = float(self.ekf.P[1, 0])
        global_msg.pose.covariance[7] = float(self.ekf.P[1, 1])
        global_msg.pose.covariance[35] = float(self.ekf.P[2, 2])
        global_msg.twist.twist.linear.x = vx
        global_msg.twist.twist.linear.y = vy
        global_msg.twist.twist.angular.z = wz
        self.odom_global_pub.publish(global_msg)

        self.publish_transforms(stamp)

    def publish_transforms(self, stamp):
        odom_to_base = self._odom_to_base_tf
        odom_to_base.header.stamp = stamp
        odom_to_base.header.frame_id = self.odom_frame
        odom_to_base.child_frame_id = self.base_frame
        odom_to_base.transform.translation.x = self.local.x
        odom_to_base.transform.translation.y = self.local.y
        qx, qy, qz, qw = yaw_to_quaternion(self.local.psi)
        odom_to_base.transform.rotation.x = qx
        odom_to_base.transform.rotation.y = qy
        odom_to_base.transform.rotation.z = qz
        odom_to_base.transform.rotation.w = qw

        yaw_diff = wrap_to_pi(self.ekf.psi - self.local.psi)
        cos_diff, sin_diff = math.cos(yaw_diff), math.sin(yaw_diff)
        map_to_odom = self._map_to_odom_tf
        map_to_odom.header.stamp = stamp
        map_to_odom.header.frame_id = self.map_frame
        map_to_odom.child_frame_id = self.odom_frame
        map_to_odom.transform.translation.x = (
            self.ekf.x - (cos_diff * self.local.x
                          - sin_diff * self.local.y))
        map_to_odom.transform.translation.y = (
            self.ekf.y - (sin_diff * self.local.x
                          + cos_diff * self.local.y))
        qx, qy, qz, qw = yaw_to_quaternion(yaw_diff)
        map_to_odom.transform.rotation.x = qx
        map_to_odom.transform.rotation.y = qy
        map_to_odom.transform.rotation.z = qz
        map_to_odom.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform([odom_to_base, map_to_odom])

    def publish_status(self, now: float, state: int, message: str,
                       rtk_age: float):
        status = self._status_msg
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = self.map_frame
        status.state = int(state)
        status.rtk_fix_type = int(self.last_fix_type)
        status.heading_initialized = bool(self.heading_initialized)
        status.pos_cov = float(self.ekf.position_covariance())
        status.yaw_cov = float(self.ekf.yaw_covariance())
        status.pose_age = float(rtk_age if math.isfinite(rtk_age) else 1e9)
        status.message = message
        self.status_pub.publish(status)

    def on_set_initial_heading(self, request, response):
        if not math.isfinite(request.yaw):
            response.success = False
            response.message = 'yaw must be finite'
            return response
        self.ekf.set_heading(request.yaw, self.initial_yaw_var)
        self._reanchor_lever_arm()
        self.heading_initialized = True
        if self.latest_antenna is not None:
            self.heading_anchor = (
                self.latest_antenna[0], self.latest_antenna[1],
                self.local.psi)
        else:
            self.heading_anchor = None
        self.cog.reset()
        self.health.anomaly_start = None
        response.success = True
        response.message = f'initial heading set to {request.yaw:.4f} rad'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = LocalizationNode()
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
