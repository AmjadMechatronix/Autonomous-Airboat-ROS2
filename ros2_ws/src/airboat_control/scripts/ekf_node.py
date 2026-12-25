#!/usr/bin/env python3
"""/mavros IMU + local odometry (GPS position, ENU) -> /airboat/ekf/odom, for comparison with EKF3."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from airboat_control.ekf import EKF2D


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EkfNode(Node):
    def __init__(self):
        super().__init__("airboat_ekf")
        self.ekf, self.t = EKF2D(), None
        self.pub = self.create_publisher(Odometry, "/airboat/ekf/odom", 10)
        self.create_subscription(Imu, "/mavros/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/mavros/local_position/odom", self.on_gps, qos_profile_sensor_data)

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t is not None and 0.0 < t - self.t < 0.5:
            self.ekf.predict(msg.linear_acceleration.x, msg.linear_acceleration.y,
                             msg.angular_velocity.z, t - self.t)
        self.t = t

    def on_gps(self, msg):
        p = msg.pose.pose
        self.ekf.update_gps(p.position.x, p.position.y)
        self.ekf.update_compass(yaw_of(p.orientation))
        x, y, vx, vy, psi = self.ekf.x
        out = Odometry()
        out.header = msg.header
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(psi / 2), math.cos(psi / 2)
        c, s = math.cos(psi), math.sin(psi)
        out.twist.twist.linear.x, out.twist.twist.linear.y = c * vx + s * vy, -s * vx + c * vy
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(EkfNode())


if __name__ == "__main__":
    main()
