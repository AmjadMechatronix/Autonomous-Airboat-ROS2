#!/usr/bin/env python3
"""ROS 2 plant using sim3dof, for machines without Gazebo Harmonic.

Subscribes the ESC commands, publishes odometry, path and ground-truth obstacles
(perfect perception), and moves a Gazebo Classic model for display only: the
physics is the 3-DOF model, not Gazebo.
"""

import math

import rclpy
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Float64

from airboat_control.sim3dof import Boat

WAYPOINTS = [(40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]
OBSTACLES = [(20.0, 0.0, 0.3), (40.0, 22.0, 0.6), (18.0, 40.0, 0.5)]   # keep in step with demo_classic.world
HULL_RADIUS = 1.02
DT = 0.02


class Plant(Node):
    def __init__(self):
        super().__init__("airboat_sim3dof")
        self.result_file = self.declare_parameter("result_file", "").value
        self.boat = Boat(current=(-0.5, 0.0), wind=(-3.707, 0.0))
        self.cmd = {"left": 0.0, "right": 0.0}
        self.stamp = {"left": -1.0, "right": -1.0}
        self.t, self.ticks, self.next_wp = 0.0, 0, 0
        self.gap, self.done = math.inf, False
        for side in self.cmd:
            self.create_subscription(Float64, f"/airboat/cmd/{side}",
                                     lambda m, s=side: self.on_cmd(s, m.data), 10)
        self.odom = self.create_publisher(Odometry, "/model/airboat/odometry", 10)
        self.obstacles = self.create_publisher(Float32MultiArray, "/airboat/obstacles", 10)
        self.path_pub = self.create_publisher(Path, "/airboat/path", 10)
        self.path = Path()
        self.path.header.frame_id = "map"
        self.gazebo = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.create_timer(DT, self.step)

    def on_cmd(self, side, value):
        self.cmd[side], self.stamp[side] = value, self.t

    def step(self):
        b = self.boat
        left, right = (self.cmd[s] if self.t - self.stamp[s] < 0.5 else 0.0 for s in ("left", "right"))
        b.step(left, right, DT)
        self.t += DT
        self.ticks += 1
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(b.psi / 2), math.cos(b.psi / 2)

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, "map", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = b.x, b.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = b.u, b.v
        odom.twist.twist.angular.z = b.r
        self.odom.publish(odom)

        c, s = math.cos(b.psi), math.sin(b.psi)
        data = []
        for ox, oy, r in OBSTACLES:
            dx, dy = ox - b.x, oy - b.y
            data += [c * dx + s * dy, -s * dx + c * dy, r]
            self.gap = min(self.gap, math.hypot(dx, dy) - r - HULL_RADIUS)
        if self.ticks % 5 == 0:
            self.obstacles.publish(Float32MultiArray(data=data))
            pose = PoseStamped()
            pose.header = odom.header
            pose.pose = odom.pose.pose
            self.path.poses.append(pose)
            self.path.header.stamp = now
            self.path_pub.publish(self.path)
        if self.ticks % 3 == 0 and self.gazebo.service_is_ready():
            req = SetEntityState.Request()
            req.state.name = "airboat"
            req.state.pose = odom.pose.pose
            self.gazebo.call_async(req)
        self.report()

    def report(self):
        if self.next_wp < len(WAYPOINTS):
            wx, wy = WAYPOINTS[self.next_wp]
            if math.hypot(wx - self.boat.x, wy - self.boat.y) <= 3.2:
                self.next_wp += 1
                self.log(f"waypoint {self.next_wp}/{len(WAYPOINTS)} at t={self.t:.1f} s")
        if not self.done and self.next_wp == len(WAYPOINTS):
            self.done = True
            verdict = "PASS" if self.gap >= 2.0 else "FAIL"
            self.log(f"MISSION COMPLETE t={self.t:.1f} s, min obstacle gap={self.gap:.2f} m (>=2.0: {verdict})")
        elif not self.done and self.ticks % 500 == 0:
            self.log(f"t={self.t:.0f} s x={self.boat.x:.1f} y={self.boat.y:.1f} u={self.boat.u:.2f} m/s gap={self.gap:.2f} m")

    def log(self, text):
        self.get_logger().info(text)
        if self.result_file:
            with open(self.result_file, "a", encoding="utf-8", newline="\n") as f:
                f.write(text + "\n")


def main():
    rclpy.init()
    rclpy.spin(Plant())


if __name__ == "__main__":
    main()
