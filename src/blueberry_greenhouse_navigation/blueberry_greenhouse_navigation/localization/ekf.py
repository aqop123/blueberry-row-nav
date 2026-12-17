"""Small 3-state EKF (x, y, yaw) for single-antenna RTK and odometry."""

import math
from typing import Tuple

from blueberry_greenhouse_navigation.common.geometry import (
    wrap_to_pi,
    yaw_to_quaternion,
)


class _MatrixView:
    """Tuple-indexable view over a tiny row-major 3x3 matrix."""

    __slots__ = ('_values',)

    def __init__(self, values):
        self._values = values

    def __getitem__(self, key):
        if isinstance(key, tuple):
            row, column = key
            return self._values[3 * int(row) + int(column)]
        return self._values[3 * int(key):3 * int(key) + 3]

    def __setitem__(self, key, value):
        if isinstance(key, tuple):
            row, column = key
            self._values[3 * int(row) + int(column)] = float(value)
            return
        raise TypeError('matrix view expects a (row, column) index')


class Ekf3:
    """Pure-Python 3-state EKF with an explicit symmetric covariance."""

    def __init__(self, pos_var: float = 0.25, yaw_var: float = 0.05):
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0
        self._p = [0.0] * 9
        self.P = _MatrixView(self._p)
        self._set_diagonal(float(pos_var), float(pos_var),
                           float(yaw_var))

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.psi

    def _set_diagonal(self, p00: float, p11: float, p22: float):
        p = self._p
        p[0] = p00
        p[1] = p[2] = p[3] = p[5] = p[6] = p[7] = 0.0
        p[4] = p11
        p[8] = p22

    def set_pose(self, x: float, y: float, psi: float,
                 pos_var: float, yaw_var: float):
        x, y, psi = float(x), float(y), float(psi)
        pos_var, yaw_var = float(pos_var), float(yaw_var)
        if not all(math.isfinite(value)
                   for value in (x, y, psi, pos_var, yaw_var)):
            return
        self.x = x
        self.y = y
        self.psi = wrap_to_pi(psi)
        self._set_diagonal(pos_var, pos_var, yaw_var)

    def set_position(self, x: float, y: float):
        x, y = float(x), float(y)
        if math.isfinite(x) and math.isfinite(y):
            self.x = x
            self.y = y

    def set_heading(self, psi: float, yaw_var: float):
        psi, yaw_var = float(psi), float(yaw_var)
        if not math.isfinite(psi) or not math.isfinite(yaw_var):
            return
        self.psi = wrap_to_pi(psi)
        p = self._p
        p01 = 0.5 * (p[1] + p[3])
        p[1] = p[3] = p01
        p[2] = p[6] = 0.0
        p[5] = p[7] = 0.0
        p[8] = max(yaw_var, 1e-9)

    def position_covariance(self) -> float:
        return float(self._p[0] + self._p[4])

    def yaw_covariance(self) -> float:
        return float(self._p[8])

    def _state_is_finite(self) -> bool:
        if not all(math.isfinite(value)
                   for value in (self.x, self.y, self.psi)):
            return False
        return all(math.isfinite(value) for value in self._p)

    def predict(self, vx: float, vy: float, wz: float, dt: float,
                q_xy: float, q_yaw: float):
        values = tuple(float(value)
                       for value in (vx, vy, wz, dt, q_xy, q_yaw))
        if not all(math.isfinite(value) for value in values):
            return
        if not self._state_is_finite() or dt <= 0.0:
            return
        vx, vy, wz, dt, q_xy, q_yaw = values
        cos_psi = math.cos(self.psi)
        sin_psi = math.sin(self.psi)
        vx_map = cos_psi * vx - sin_psi * vy
        vy_map = sin_psi * vx + cos_psi * vy

        new_x = self.x + vx_map * dt
        new_y = self.y + vy_map * dt
        new_psi = wrap_to_pi(self.psi + wz * dt)
        if not all(math.isfinite(value)
                   for value in (new_x, new_y, new_psi)):
            return

        a = -vy_map * dt
        b = vx_map * dt
        p = self._p
        p00, p01, p02 = p[0], p[1], p[2]
        p11, p12, p22 = p[4], p[5], p[8]
        p01 = 0.5 * (p01 + p[3])
        p02 = 0.5 * (p02 + p[6])
        p12 = 0.5 * (p12 + p[7])
        # F = [[1, 0, a], [0, 1, b], [0, 0, 1]], P <- F P F^T.
        n00 = p00 + 2.0 * a * p02 + a * a * p22
        n01 = p01 + a * p12 + b * p02 + a * b * p22
        n02 = p02 + a * p22
        n11 = p11 + 2.0 * b * p12 + b * b * p22
        n12 = p12 + b * p22
        n22 = p22
        n00 += max(q_xy, 0.0) * dt
        n11 += max(q_xy, 0.0) * dt
        n22 += max(q_yaw, 0.0) * dt
        if not all(math.isfinite(value)
                   for value in (n00, n01, n02, n11, n12, n22)):
            return

        self.x, self.y, self.psi = new_x, new_y, new_psi
        p[0], p[1], p[2] = n00, n01, n02
        p[3], p[4], p[5] = n01, n11, n12
        p[6], p[7], p[8] = n02, n12, n22

    def position_innovation_squared(self, zx: float, zy: float,
                                    r_xx: float, r_yy: float,
                                    r_xy: float = 0.0) -> float:
        values = [float(value)
                  for value in (zx, zy, r_xx, r_yy, r_xy)]
        if not all(math.isfinite(value) for value in values):
            return float('inf')
        if not self._state_is_finite():
            return float('inf')
        zx, zy, r_xx, r_yy, r_xy = values
        p = self._p
        p01 = 0.5 * (p[1] + p[3])
        s00 = p[0] + max(r_xx, 1e-9)
        s01 = p01 + r_xy
        s11 = p[4] + max(r_yy, 1e-9)
        det = s00 * s11 - s01 * s01
        if not math.isfinite(det) or abs(det) < 1e-15:
            return float('inf')
        ix = zx - self.x
        iy = zy - self.y
        value = (s11 * ix * ix - 2.0 * s01 * ix * iy
                 + s00 * iy * iy) / det
        if not math.isfinite(value) or value < 0.0:
            return float('inf')
        return value

    def update_position(self, zx: float, zy: float, r_xx: float,
                        r_yy: float, r_xy: float = 0.0):
        values = [float(value)
                  for value in (zx, zy, r_xx, r_yy, r_xy)]
        if not all(math.isfinite(value) for value in values):
            return
        if not self._state_is_finite():
            return
        zx, zy, r_xx, r_yy, r_xy = values
        r_xx = max(r_xx, 1e-9)
        r_yy = max(r_yy, 1e-9)
        ix = zx - self.x
        iy = zy - self.y

        p = self._p
        p00, p01, p02 = p[0], 0.5 * (p[1] + p[3]), p[2]
        p10, p11, p12 = 0.5 * (p[3] + p[1]), p[4], 0.5 * (p[5] + p[7])
        p20 = 0.5 * (p[6] + p[2])
        p21 = 0.5 * (p[7] + p[5])
        s00 = p00 + r_xx
        s01 = p01 + r_xy
        s11 = p11 + r_yy
        det = s00 * s11 - s01 * s01
        if not math.isfinite(det) or abs(det) < 1e-15:
            return

        k00 = (p00 * s11 - p01 * s01) / det
        k01 = (-p00 * s01 + p01 * s00) / det
        k10 = (p10 * s11 - p11 * s01) / det
        k11 = (-p10 * s01 + p11 * s00) / det
        k20 = (p02 * s11 - p12 * s01) / det
        k21 = (-p02 * s01 + p12 * s00) / det

        dx = k00 * ix + k01 * iy
        dy = k10 * ix + k11 * iy
        dpsi = k20 * ix + k21 * iy

        n00 = p00 - k00 * p00 - k01 * p10
        n01 = p01 - k00 * p01 - k01 * p11
        n02 = p02 - k00 * p02 - k01 * p12
        n10 = p10 - k10 * p00 - k11 * p10
        n11 = p11 - k10 * p01 - k11 * p11
        n12 = p12 - k10 * p02 - k11 * p12
        n20 = p20 - k20 * p00 - k21 * p10
        n21 = p21 - k20 * p01 - k21 * p11
        n22 = p[8] - k20 * p02 - k21 * p12

        new_x = self.x + dx
        new_y = self.y + dy
        new_psi = wrap_to_pi(self.psi + dpsi)
        updated = (new_x, new_y, new_psi, n00, n01, n02, n10, n11, n12,
                   n20, n21, n22)
        if not all(math.isfinite(value) for value in updated):
            return
        self.x, self.y, self.psi = new_x, new_y, new_psi
        p[0], p[1], p[2] = n00, n01, n02
        p[3], p[4], p[5] = n10, n11, n12
        p[6], p[7], p[8] = n20, n21, n22
        self._symmetrise()

    def update_heading(self, zpsi: float, variance: float):
        zpsi, variance = float(zpsi), float(variance)
        if not math.isfinite(zpsi) or not math.isfinite(variance):
            return
        if not self._state_is_finite():
            return
        innovation = wrap_to_pi(zpsi - self.psi)
        p = self._p
        p02 = 0.5 * (p[2] + p[6])
        p12 = 0.5 * (p[5] + p[7])
        p22 = p[8]
        s = p22 + max(variance, 1e-9)
        if not math.isfinite(s) or s <= 1e-15:
            return
        k0 = p02 / s
        k1 = p12 / s
        k2 = p22 / s
        dx, dy, dpsi = k0 * innovation, k1 * innovation, k2 * innovation

        p00, p01, p10, p11 = p[0], 0.5 * (p[1] + p[3]), p[3], p[4]
        p20, p21 = p[6], p[7]
        n00 = p00 - k0 * p20
        n01 = p01 - k0 * p21
        n02 = p02 - k0 * p22
        n10 = p10 - k1 * p20
        n11 = p11 - k1 * p21
        n12 = p12 - k1 * p22
        n20 = p20 - k2 * p20
        n21 = p21 - k2 * p21
        n22 = p22 - k2 * p22

        new_x = self.x + dx
        new_y = self.y + dy
        new_psi = wrap_to_pi(self.psi + dpsi)
        updated = (new_x, new_y, new_psi, n00, n01, n02, n10, n11, n12,
                   n20, n21, n22)
        if not all(math.isfinite(value) for value in updated):
            return
        self.x, self.y, self.psi = new_x, new_y, new_psi
        p[0], p[1], p[2] = n00, n01, n02
        p[3], p[4], p[5] = n10, n11, n12
        p[6], p[7], p[8] = n20, n21, n22
        self._symmetrise()

    def _symmetrise(self):
        p = self._p
        p01 = 0.5 * (p[1] + p[3])
        p02 = 0.5 * (p[2] + p[6])
        p12 = 0.5 * (p[5] + p[7])
        p[1] = p[3] = p01
        p[2] = p[6] = p02
        p[5] = p[7] = p12
        # Numerical drift must never produce a negative variance.
        for index in (0, 4, 8):
            if p[index] < 1e-12:
                p[index] = 1e-12
