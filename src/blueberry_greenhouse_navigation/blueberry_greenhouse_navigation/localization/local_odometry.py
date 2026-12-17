"""Continuous local odometry integrated from chassis feedback velocity."""

import math
from typing import Tuple


class LocalOdometry:
    """Trapezoidal body-velocity integration in a jump-free local frame."""

    def __init__(self, deadband: float = 0.01, slip_x: float = 1.0,
                 slip_y: float = 1.0, slip_yaw: float = 1.0):
        self.deadband = deadband
        self.slip_x = slip_x
        self.slip_y = slip_y
        self.slip_yaw = slip_yaw
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_wz = 0.0

    def reset(self, x: float = 0.0, y: float = 0.0, psi: float = 0.0):
        self.x = x
        self.y = y
        self.psi = math.atan2(math.sin(psi), math.cos(psi))
        self.freeze_previous()

    def freeze_previous(self):
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_wz = 0.0

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.psi

    def integrate(self, vx: float, vy: float, wz: float, dt: float):
        if dt <= 0.0:
            return
        vx = 0.0 if abs(vx) < self.deadband else vx
        vy = 0.0 if abs(vy) < self.deadband else vy
        wz = 0.0 if abs(wz) < self.deadband else wz

        slip_wz = self.slip_yaw * wz
        self.psi = math.atan2(
            math.sin(self.psi + 0.5 * (self.prev_wz + slip_wz) * dt),
            math.cos(self.psi + 0.5 * (self.prev_wz + slip_wz) * dt))

        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        slip_vx = self.slip_x * vx
        slip_vy = self.slip_y * vy
        vx_local = cos_psi * slip_vx - sin_psi * slip_vy
        vy_local = sin_psi * slip_vx + cos_psi * slip_vy

        self.x += 0.5 * (self.prev_vx + vx_local) * dt
        self.y += 0.5 * (self.prev_vy + vy_local) * dt
        self.prev_vx = vx_local
        self.prev_vy = vy_local
        self.prev_wz = slip_wz
