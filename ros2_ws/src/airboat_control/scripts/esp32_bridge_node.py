#!/usr/bin/env python3
"""/airboat/setpoint -> ESP32-S3 UART frames (needs pyserial). The firmware must stop thrust after 500 ms."""

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node

from airboat_control import uart


class Bridge(Node):
    def __init__(self):
        super().__init__("esp32_bridge")
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        baud = self.declare_parameter("baud", 115200).value
        self.serial = serial.Serial(port, baud, timeout=0)
        self.seq, self.dog, self.sp = 0, uart.Watchdog(), (0.0, 0.0)
        self.create_subscription(Twist, "/airboat/setpoint", self.on_setpoint, 10)
        self.create_timer(0.1, self.send)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_setpoint(self, msg):
        self.sp = (msg.linear.x, msg.angular.z)
        self.dog.feed(self.now_s())

    def send(self):
        stale = self.dog.expired(self.now_s())
        v, hdg = (0.0, self.sp[1]) if stale else self.sp
        self.serial.write(uart.encode(self.seq, v, hdg, "HOLD" if stale else "GUIDED"))
        self.seq += 1


def main():
    rclpy.init()
    rclpy.spin(Bridge())


if __name__ == "__main__":
    main()
