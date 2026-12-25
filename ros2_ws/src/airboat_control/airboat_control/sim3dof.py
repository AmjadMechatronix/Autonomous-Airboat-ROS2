"""3-DOF (surge, sway, yaw) closed-loop simulator, ENU, flat water. Not a substitute for Gazebo.

Inertia and damping are the estimates used by the SDF model (UNVERIFIED).
THROTTLE_TAU_S (motor spool-up) is an assumption.
"""

import math

from airboat_sim.thrust_model import aero_drag_n, airspeed_body_x, thrust_n

MASS = 14.1987
IZZ = 2.549
XU, XUU = 3.297, 0.724
YVV = 62.68
NRR = 6.764
NR = 1.0          # small linear yaw damping (assumption)
ARM = 0.375
THROTTLE_TAU_S = 0.2


class Boat:
    def __init__(self, x=0.0, y=0.0, psi=0.0, current=(0.0, 0.0), wind=(0.0, 0.0)):
        self.x, self.y, self.psi = x, y, psi
        self.u = self.v = self.r = 0.0       # ground velocity in body axes, yaw rate
        self.ax = self.ay = 0.0              # inertial acceleration in body axes (IMU)
        self.current, self.wind = current, wind
        self.left = self.right = 0.0

    def step(self, left_cmd, right_cmd, dt):
        a = min(1.0, dt / THROTTLE_TAU_S)
        self.left += a * (left_cmd - self.left)
        self.right += a * (right_cmd - self.right)
        c, s = math.cos(self.psi), math.sin(self.psi)
        cu = c * self.current[0] + s * self.current[1]
        cv = -s * self.current[0] + c * self.current[1]
        uw, vw = self.u - cu, self.v - cv
        va = airspeed_body_x(self.u, self.psi, *self.wind)
        fl, fr = thrust_n(self.left, va), thrust_n(self.right, va)
        fx = fl + fr - XU * uw - XUU * uw * abs(uw) - aero_drag_n(va)
        fy = -YVV * vw * abs(vw)
        n = ARM * (fr - fl) - NRR * self.r * abs(self.r) - NR * self.r
        self.ax, self.ay = fx / MASS, fy / MASS
        self.u += (self.ax + self.v * self.r) * dt
        self.v += (self.ay - self.u * self.r) * dt
        self.r += n / IZZ * dt
        self.psi = math.atan2(math.sin(self.psi + self.r * dt), math.cos(self.psi + self.r * dt))
        c, s = math.cos(self.psi), math.sin(self.psi)
        self.x += (c * self.u - s * self.v) * dt
        self.y += (s * self.u + c * self.v) * dt

    @property
    def velocity_world(self):
        c, s = math.cos(self.psi), math.sin(self.psi)
        return c * self.u - s * self.v, s * self.u + c * self.v
