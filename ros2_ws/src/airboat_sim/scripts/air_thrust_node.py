#!/usr/bin/env python3
"""ESC command (-1..1) -> propeller thrust [N] for the Gazebo thrusters.

Half of the longitudinal air drag is subtracted from each side (lateral air
drag is not modelled). Thrust drops to zero if commands stop for 500 ms.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

from airboat_sim.thrust_model import aero_drag_n, airspeed_body_x, thrust_n

TIMEOUT_S = 0.5


class AirThrust(Node):
    def __init__(self):
        super().__init__("air_thrust_node")
        self.wind_e = self.declare_parameter("wind_east_ms", -3.707).value
        self.wind_n = self.declare_parameter("wind_north_ms", 0.0).value
        self.u, self.yaw = 0.0, 0.0
        self.cmd = {"left": (0.0, None), "right": (0.0, None)}
        self.pub = {}
        for side in self.cmd:
            self.pub[side] = self.create_publisher(Float64, f"/airboat/{side}_thrust", 10)
            self.create_subscription(Float64, f"/airboat/cmd/{side}",
                                     lambda m, s=side: self.on_cmd(s, m.data), 10)
        self.create_subscription(Odometry, "/model/airboat/odometry", self.on_odom, 10)
        self.create_timer(0.02, self.step)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, side, value):
        self.cmd[side] = (value, self.now_s())

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.u = msg.twist.twist.linear.x

    def step(self):
        va = airspeed_body_x(self.u, self.yaw, self.wind_e, self.wind_n)
        half_drag = aero_drag_n(va) / 2.0
        for side, (value, stamp) in self.cmd.items():
            if stamp is None or self.now_s() - stamp > TIMEOUT_S:
                value = 0.0
            self.pub[side].publish(Float64(data=thrust_n(value, va) - half_drag))


def main():
    rclpy.init()
    rclpy.spin(AirThrust())


if __name__ == "__main__":
    main()
