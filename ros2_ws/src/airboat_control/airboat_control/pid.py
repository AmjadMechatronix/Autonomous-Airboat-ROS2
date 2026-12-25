"""PID with output limits and conditional-integration anti-windup."""

import math


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, lo=-1.0, hi=1.0):
        self.kp, self.ki, self.kd, self.lo, self.hi = kp, ki, kd, lo, hi
        self.i = 0.0

    def reset(self):
        self.i = 0.0

    def step(self, error, dt, rate=0.0, ff=0.0):
        """rate is the measured derivative of the controlled variable."""
        i = self.i + self.ki * error * dt
        u = ff + self.kp * error + i - self.kd * rate
        out = min(self.hi, max(self.lo, u))
        if u == out or (u > self.hi and error < 0) or (u < self.lo and error > 0):
            self.i = i
        return out


class BoatController:
    """Speed + heading -> (throttle, steer). steer > 0 turns to port (CCW).

    Gains were tuned on sim3dof only; re-tune in Gazebo and on water.
    """

    def __init__(self):
        self.heading = PID(kp=0.9, ki=0.03, kd=0.9, lo=-0.5, hi=0.5)
        self.speed = PID(kp=0.35, ki=0.12, lo=0.0, hi=1.0)

    def step(self, speed_sp, heading_sp, speed, heading, yaw_rate, dt):
        if speed_sp <= 0.0:
            self.speed.reset()
            throttle = 0.0
        else:
            throttle = self.speed.step(speed_sp - speed, dt, ff=0.2 * speed_sp)
        steer = self.heading.step(wrap(heading_sp - heading), dt, rate=yaw_rate)
        return throttle, steer
