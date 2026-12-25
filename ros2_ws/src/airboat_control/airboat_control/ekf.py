"""2D EKF. State [x, y, vx, vy, psi] in ENU. IMU drives prediction; GPS and compass correct."""

import math

from .pid import wrap


def _mul(a, b):
    return [[sum(x * y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def _t(a):
    return [list(r) for r in zip(*a)]


class EKF2D:
    def __init__(self, x0=(0, 0, 0, 0, 0), accel_std=0.3, gyro_std=0.02, gps_std=1.5, compass_std=0.05):
        self.x = [float(v) for v in x0]
        self.p = [[(4.0 if i == j else 0.0) for j in range(5)] for i in range(5)]
        self.qa, self.qg, self.rg, self.rc = accel_std ** 2, gyro_std ** 2, gps_std ** 2, compass_std ** 2

    def predict(self, ax_body, ay_body, gyro_z, dt):
        x, y, vx, vy, psi = self.x
        c, s = math.cos(psi), math.sin(psi)
        ax, ay = c * ax_body - s * ay_body, s * ax_body + c * ay_body
        self.x = [x + vx * dt + 0.5 * ax * dt * dt, y + vy * dt + 0.5 * ay * dt * dt,
                  vx + ax * dt, vy + ay * dt, wrap(psi + gyro_z * dt)]
        f = [[float(i == j) for j in range(5)] for i in range(5)]
        f[0][2] = f[1][3] = dt
        f[2][4], f[3][4] = -ay * dt, ax * dt
        self.p = _mul(_mul(f, self.p), _t(f))
        for i, q in ((2, self.qa * dt * dt), (3, self.qa * dt * dt), (4, self.qg * dt * dt)):
            self.p[i][i] += q

    def _update(self, index, z, variance, angle=False):
        """Sequential scalar update of one directly measured state."""
        innov = z - self.x[index]
        if angle:
            innov = wrap(innov)
        s = self.p[index][index] + variance
        k = [self.p[i][index] / s for i in range(5)]
        self.x = [v + g * innov for v, g in zip(self.x, k)]
        row = self.p[index][:]
        self.p = [[self.p[i][j] - k[i] * row[j] for j in range(5)] for i in range(5)]

    def update_gps(self, x, y):
        self._update(0, x, self.rg)
        self._update(1, y, self.rg)

    def update_compass(self, psi):
        self._update(4, psi, self.rc, angle=True)
        self.x[4] = wrap(self.x[4])
