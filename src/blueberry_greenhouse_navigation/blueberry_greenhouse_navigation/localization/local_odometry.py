"""Continuous local odometry integrated from chassis feedback velocity."""

import math
from typing import Tuple

from blueberry_greenhouse_navigation.common.geometry import wrap_to_pi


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
        self.psi = wrap_to_pi(psi)
        self.freeze_previous()

    def freeze_previous(self):
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_wz = 0.0

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.psi

    def effective_velocity(self, vx: float, vy: float, wz: float):
        """Apply the deadband and slip calibration used by odometry."""
        vx = 0.0 if abs(vx) < self.deadband else vx
        vy = 0.0 if abs(vy) < self.deadband else vy
        wz = 0.0 if abs(wz) < self.deadband else wz
        return self.slip_x * vx, self.slip_y * vy, self.slip_yaw * wz

    def integrate(self, vx: float, vy: float, wz: float, dt: float):
        if (not all(math.isfinite(float(value))
                    for value in (vx, vy, wz, dt)) or dt <= 0.0):
            return
        slip_vx, slip_vy, slip_wz = self.effective_velocity(vx, vy, wz)
        self.psi = wrap_to_pi(
            self.psi + 0.5 * (self.prev_wz + slip_wz) * dt)

        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        vx_local = cos_psi * slip_vx - sin_psi * slip_vy
        vy_local = sin_psi * slip_vx + cos_psi * slip_vy

        self.x += 0.5 * (self.prev_vx + vx_local) * dt
        self.y += 0.5 * (self.prev_vy + vy_local) * dt
        self.prev_vx = vx_local
        self.prev_vy = vy_local
        self.prev_wz = slip_wz
