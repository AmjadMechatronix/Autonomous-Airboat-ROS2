#!/usr/bin/env python3
"""Mission manager node.

Out: MAVROS velocity command in the body frame (set setpoint_velocity mav_frame
to BODY_NED) when output:=mavros, or /airboat/setpoint when output:=pid.
/airboat/obstacles: Float32MultiArray [x, y, radius, ...] in base_link.
/airboat/target_bearing: Float32 [rad], positive to port.
/airboat/operator: String hold|approach|retreat|rth.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, Float32MultiArray, String

from airboat_control.pid import wrap
from airboat_navigation.mission import Mission


class Navigator(Node):
    def __init__(self):
        super().__init__("airboat_navigator")
        flat = self.declare_parameter("waypoints", [30.0, 0.0, 30.0, 30.0, 0.0, 0.0]).value
        track = self.declare_parameter("track_enabled", False).value
        self.output = self.declare_parameter("output", "mavros").value
        odom = self.declare_parameter("odom_topic", "/mavros/local_position/odom").value
        self.mission = Mission(list(zip(flat[::2], flat[1::2])), track_enabled=track)
        self.pose, self.obstacles, self.odom_at = None, [], -math.inf
        topic = "/mavros/setpoint_velocity/cmd_vel_unstamped" if self.output == "mavros" else "/airboat/setpoint"
        self.pub = self.create_publisher(Twist, topic, 10)
        self.gimbal = self.create_publisher(Float32, "/airboat/gimbal_yaw", 10)
        self.create_subscription(Odometry, odom, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, "/airboat/obstacles", self.on_obstacles, 10)
        self.create_subscription(Float32, "/airboat/target_bearing",
                                 lambda m: self.mission.see_target(self.now_s(), m.data), 10)
        self.create_subscription(String, "/airboat/operator", self.on_operator, 10)
        self.create_timer(0.1, self.step)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        self.pose = ((p.x, p.y), (c * v.x - s * v.y, s * v.x + c * v.y), yaw)
        self.odom_at = self.now_s()

    def on_obstacles(self, msg):
        if self.pose is None:
            return
        (px, py), _, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        d = msg.data
        self.obstacles = [(px + c * x - s * y, py + s * x + c * y, r)
                          for x, y, r in zip(d[::3], d[1::3], d[2::3])]

    def on_operator(self, msg):
        if msg.data == "rth":
            self.mission.return_home()
        elif msg.data in ("hold", "approach", "retreat"):
            self.mission.operator = msg.data

    def step(self):
        if self.pose is None or self.now_s() - self.odom_at > 0.5:
            self.pub.publish(Twist())      # stale state: stop
            return
        pos, vel, yaw = self.pose
        speed, heading = self.mission.step(self.now_s(), pos, vel, yaw, self.obstacles)
        cmd = Twist()
        cmd.linear.x = float(speed)
        if self.output == "mavros":
            cmd.angular.z = max(-0.6, min(0.6, wrap(heading - yaw)))
        else:
            cmd.angular.z = float(heading)
        self.pub.publish(cmd)
        self.gimbal.publish(Float32(data=float(self.mission.gimbal_yaw)))


def main():
    rclpy.init()
    rclpy.spin(Navigator())


if __name__ == "__main__":
    main()
