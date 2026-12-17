"""Small 3-state EKF (x, y, yaw) for single-antenna RTK and odometry."""

import math
from typing import Tuple

import numpy as np


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Return (x, y, z, w) for a planar yaw."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Ekf3:
    def __init__(self, pos_var: float = 0.25, yaw_var: float = 0.05):
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self.P = np.diag([float(pos_var), float(pos_var),
                          float(yaw_var)])

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.psi

    def set_pose(self, x: float, y: float, psi: float,
                 pos_var: float, yaw_var: float):
        self.x = float(x)
        self.y = float(y)
        self.psi = wrap_to_pi(float(psi))
        self.P = np.diag([float(pos_var), float(pos_var),
                          float(yaw_var)])

    def set_heading(self, psi: float, yaw_var: float):
        self.psi = wrap_to_pi(float(psi))
        self.P[2, :] = 0.0
        self.P[:, 2] = 0.0
        self.P[2, 2] = max(float(yaw_var), 1e-9)

    def position_covariance(self) -> float:
        return float(self.P[0, 0] + self.P[1, 1])

    def yaw_covariance(self) -> float:
        return float(self.P[2, 2])

    def predict(self, vx: float, vy: float, wz: float, dt: float,
                q_xy: float, q_yaw: float):
        if dt <= 0.0:
            return
        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        vx_map = cos_psi * vx - sin_psi * vy
        vy_map = sin_psi * vx + cos_psi * vy

        self.x += vx_map * dt
        self.y += vy_map * dt
        self.psi = wrap_to_pi(self.psi + wz * dt)

        # d(x,y)/d(psi) at the pre-update heading.
        f = np.eye(3)
        f[0, 2] = -vy_map * dt
        f[1, 2] = vx_map * dt
        self.P = f @ self.P @ f.T
        self.P[0, 0] += max(q_xy, 0.0) * dt
        self.P[1, 1] += max(q_xy, 0.0) * dt
        self.P[2, 2] += max(q_yaw, 0.0) * dt
        self._symmetrise()

    def update_position(self, zx: float, zy: float, r_xx: float,
                        r_yy: float, r_xy: float = 0.0):
        innovation = np.array([float(zx) - self.x, float(zy) - self.y])
        r_xx = max(float(r_xx), 1e-9)
        r_yy = max(float(r_yy), 1e-9)
        s00 = self.P[0, 0] + r_xx
        s01 = self.P[0, 1] + float(r_xy)
        s10 = self.P[1, 0] + float(r_xy)
        s11 = self.P[1, 1] + r_yy
        det = s00 * s11 - s01 * s10
        if abs(det) < 1e-15:
            return
        inv = np.array([[s11, -s01], [-s10, s00]]) / det
        k = self.P[:, :2] @ inv
        delta = k @ innovation
        self.x += float(delta[0])
        self.y += float(delta[1])
        self.psi = wrap_to_pi(self.psi + float(delta[2]))
        self.P = self.P - k @ self.P[:2, :]
        self._symmetrise()

    def update_heading(self, zpsi: float, variance: float):
        innovation = wrap_to_pi(float(zpsi) - self.psi)
        s = float(self.P[2, 2] + max(float(variance), 1e-9))
        if s <= 1e-15:
            return
        k = self.P[:, 2] / s
        delta = k * innovation
        self.x += float(delta[0])
        self.y += float(delta[1])
        self.psi = wrap_to_pi(self.psi + float(delta[2]))
        self.P = self.P - np.outer(k, self.P[2, :])
        self._symmetrise()

    def _symmetrise(self):
        self.P = 0.5 * (self.P + self.P.T)
        # Numerical drift must never produce a negative variance.
        for index in range(3):
            if self.P[index, index] < 1e-12:
                self.P[index, index] = 1e-12
