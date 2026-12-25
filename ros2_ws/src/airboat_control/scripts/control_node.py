#!/usr/bin/env python3
"""Stand-alone PID mode (bypasses ArduPilot): setpoint Twist -> ESC commands.

/airboat/setpoint: linear.x = speed [m/s], angular.z = heading in ENU [rad].
Run either this node or ArduPilot, never both (they drive the same topics).
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

from airboat_control.mixer import mix
from airboat_control.pid import BoatController
from airboat_control.uart import Watchdog


class Control(Node):
    def __init__(self):
        super().__init__("airboat_control")
        self.mode = self.declare_parameter("esc_mode", "unidir").value
        odom = self.declare_parameter("odom_topic", "/model/airboat/odometry").value
        self.ctl, self.dog = BoatController(), Watchdog()
        self.sp, self.state = (0.0, 0.0), None
        self.left = self.create_publisher(Float64, "/airboat/cmd/left", 10)
        self.right = self.create_publisher(Float64, "/airboat/cmd/right", 10)
        self.create_subscription(Twist, "/airboat/setpoint", self.on_setpoint, 10)
        self.create_subscription(Odometry, odom, self.on_odom, 10)
        self.create_timer(0.02, self.step)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_setpoint(self, msg):
        self.sp = (msg.linear.x, msg.angular.z)
        self.dog.feed(self.now_s())

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.state = (msg.twist.twist.linear.x, yaw, msg.twist.twist.angular.z)

    def step(self):
        if self.state is None or self.dog.expired(self.now_s()):
            self.ctl.speed.reset()
            self.ctl.heading.reset()
            left = right = 0.0
        else:
            throttle, steer = self.ctl.step(*self.sp, *self.state, 0.02)
            left, right = mix(throttle, steer, self.mode)
        self.left.publish(Float64(data=left))
        self.right.publish(Float64(data=right))


def main():
    rclpy.init()
    rclpy.spin(Control())


if __name__ == "__main__":
    main()
