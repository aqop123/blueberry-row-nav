"""Temporary local frame (temp_odom) pose integration from feedback velocity."""

import math
from dataclasses import dataclass
from typing import Tuple

from blueberry_row_nav_common.geometry import normalize_angle


@dataclass
class BodyErrors:
    ex: float
    ey: float
    eyaw: float


class TempOdom:
    def __init__(self, params):
        self.params = params
        self.active = False
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_yaw = 0.0
        self.prev_vx_temp = 0.0
        self.prev_vy_temp = 0.0
        self.prev_wz = 0.0

    def reset(self, goal_x: float, goal_y: float, goal_yaw: float):
        self.active = True
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self.goal_x = goal_x
        self.goal_y = goal_y
        self.goal_yaw = goal_yaw
        self.prev_vx_temp = 0.0
        self.prev_vy_temp = 0.0
        self.prev_wz = 0.0

    def deactivate(self):
        self.active = False
        self.prev_vx_temp = 0.0
        self.prev_vy_temp = 0.0
        self.prev_wz = 0.0

    def freeze_previous(self):
        """Avoid a trapezoid jump after a frozen integration period."""
        self.prev_vx_temp = 0.0
        self.prev_vy_temp = 0.0
        self.prev_wz = 0.0

    def integrate(self, body_velocity: Tuple[float, float, float],
                  dt: float, gating_ok: bool = True):
        if not self.active or dt <= 0.0:
            return
        if not gating_ok:
            self.freeze_previous()
            return

        params = self.params
        vx, vy, wz = body_velocity
        deadband = params.vel_deadband
        vx = 0.0 if abs(vx) < deadband else vx
        vy = 0.0 if abs(vy) < deadband else vy
        wz = 0.0 if abs(wz) < deadband else wz

        slip_wz = params.k_slip_yaw * wz
        self.psi = normalize_angle(
            self.psi + 0.5 * (self.prev_wz + slip_wz) * dt)

        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        slip_vx = params.k_slip_x * vx
        slip_vy = params.k_slip_y * vy
        vx_temp = cos_psi * slip_vx - sin_psi * slip_vy
        vy_temp = sin_psi * slip_vx + cos_psi * slip_vy

        self.x += 0.5 * (self.prev_vx_temp + vx_temp) * dt
        self.y += 0.5 * (self.prev_vy_temp + vy_temp) * dt
        self.prev_vx_temp = vx_temp
        self.prev_vy_temp = vy_temp
        self.prev_wz = slip_wz

    def body_errors(self) -> BodyErrors:
        dx_temp = self.goal_x - self.x
        dy_temp = self.goal_y - self.y
        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        return BodyErrors(
            ex=dx_temp * cos_psi + dy_temp * sin_psi,
            ey=-dx_temp * sin_psi + dy_temp * cos_psi,
            eyaw=normalize_angle(self.goal_yaw - self.psi),
        )
