"""Waypoint mission with avoidance, camera tracking (Doc1222.pdf) and return-to-home.

Tracking, per the report: a target of interest is seen -> stop the boat -> the
camera follows it -> an operator may order approach or retreat -> when it is lost,
resume the route. Obstacle clearance stays active in every moving state.
"""

import math

from airboat_control.pid import wrap

from .planner import astar, dwa, keep_out, pure_pursuit, segment_clear

GIMBAL_LIMIT = math.radians(160)   # ZR10 yaw range quoted in Doc1222.pdf


class Mission:
    def __init__(self, waypoints, home=(0.0, 0.0), speed=2.0, wp_radius=3.0,
                 track_enabled=False, lost_timeout_s=5.0, battery_low=0.15):
        self.waypoints, self.home = list(waypoints), home
        self.speed, self.wp_radius = speed, wp_radius
        self.track_enabled, self.lost_timeout_s, self.battery_low = track_enabled, lost_timeout_s, battery_low
        self.index, self.state = 0, "FOLLOW"
        self.path, self.seen_at, self.bearing = None, None, 0.0
        self.operator = "hold"          # hold | approach | retreat
        self.gimbal_yaw = 0.0           # command relative to the hull [rad]

    def see_target(self, now_s, bearing_rad):
        """bearing_rad is relative to the hull, positive to port."""
        if self.track_enabled and self.state in ("FOLLOW", "TRACK"):
            self.state, self.seen_at, self.bearing = "TRACK", now_s, bearing_rad

    def return_home(self):
        if self.state != "RTH":
            self.state, self.waypoints, self.index, self.path = "RTH", [self.home], 0, None

    def step(self, now_s, pos, velocity, heading, obstacles=(), battery=1.0):
        """Return (speed_sp, heading_sp)."""
        obstacles = list(obstacles)
        if battery <= self.battery_low:
            self.return_home()
        if self.state == "TRACK":
            if now_s - self.seen_at > self.lost_timeout_s:
                self.state, self.operator, self.path, self.gimbal_yaw = "FOLLOW", "hold", None, 0.0
            else:
                self.gimbal_yaw = max(-GIMBAL_LIMIT, min(GIMBAL_LIMIT, self.bearing))
                target = wrap(heading + self.bearing)
                if self.operator == "hold":
                    return 0.0, heading
                course = target if self.operator == "approach" else wrap(target + math.pi)
                return dwa(pos, velocity, heading, course, 0.5 * self.speed, obstacles)
        if self.state == "DONE" or not self.waypoints:
            return 0.0, heading

        goal = self.waypoints[self.index]
        blocked = any(math.hypot(goal[0] - o[0], goal[1] - o[1]) < keep_out(o[2]) for o in obstacles)
        if math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= self.wp_radius or (blocked and
                math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 3 * self.wp_radius):
            self.index += 1
            self.path = None
            if self.index >= len(self.waypoints):
                self.state = "DONE"
                return 0.0, heading
            goal = self.waypoints[self.index]

        if self.path is None:
            start = pos if self.index == 0 else self.waypoints[self.index - 1]
            self.path = astar(start, goal, obstacles) or [start, goal]
        elif not all(segment_clear(a, b, obstacles, margin=0.0) for a, b in zip(self.path, self.path[1:])):
            replanned = astar(pos, goal, obstacles)
            self.path = replanned or self.path
        lookahead = max(3.0, min(8.0, 2.0 * math.hypot(*velocity)))
        desired = pure_pursuit(pos, self.path, lookahead)

        near = [o for o in obstacles if math.hypot(o[0] - pos[0], o[1] - pos[1]) < keep_out(o[2]) + 15.0]
        if near:
            return dwa(pos, velocity, heading, desired, self.speed, near)
        return self.speed, desired
