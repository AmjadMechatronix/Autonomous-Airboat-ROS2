"""Phase 3 gate: closed loop on sim3dof."""

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for sub in ("ros2_ws/src/airboat_sim", "ros2_ws/src/airboat_control", "ros2_ws/src/airboat_navigation"):
    sys.path.insert(0, str(ROOT / sub))

from airboat_control.mixer import mix  # noqa: E402
from airboat_control.pid import BoatController  # noqa: E402
from airboat_control.sim3dof import Boat  # noqa: E402
from airboat_navigation.mission import Mission  # noqa: E402
from airboat_navigation.planner import BOAT_RADIUS, astar, cross_track, segment_clear  # noqa: E402

DT = 0.05
ROUTE = [(40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]
WINTER = dict(current=(-0.5, 0.0), wind=(-3.707, 0.0))


def run(mission, obstacles_at=lambda t: [], seconds=200.0, mode="unidir", **env):
    boat, ctl = Boat(**env), BoatController()
    gap, track = math.inf, []
    for i in range(int(seconds / DT)):
        t = i * DT
        obstacles = obstacles_at(t)
        speed, heading = mission.step(t, (boat.x, boat.y), boat.velocity_world, boat.psi, obstacles)
        throttle, steer = ctl.step(speed, heading, boat.u, boat.psi, boat.r, DT)
        boat.step(*mix(throttle, steer, mode), DT)
        track.append((boat.x, boat.y))
        for o in obstacles:
            gap = min(gap, math.hypot(boat.x - o[0], boat.y - o[1]) - o[2] - BOAT_RADIUS)
        if mission.state == "DONE":
            break
    return boat, gap, track


class NavigationTest(unittest.TestCase):
    def test_calm_water_tracking(self):
        mission = Mission(ROUTE)
        _, _, track = run(mission)
        self.assertEqual(mission.state, "DONE")
        legs = [(0.0, 0.0)] + ROUTE
        # steady tracking error, excluding 10 m around each turn
        errors = [cross_track(p, legs) for p in track if all(math.dist(p, w) > 10 for w in ROUTE)]
        self.assertLessEqual(max(errors), 1.0, f"max CTE {max(errors):.2f} m")

    def test_static_obstacle(self):
        for env in ({}, WINTER):
            mission = Mission(ROUTE)
            _, gap, track = run(mission, lambda t: [(20.0, 0.0, 0.3)], **env)
            self.assertEqual(mission.state, "DONE", env)
            self.assertGreaterEqual(gap, 2.0, f"{env} gap {gap:.2f} m")
            back = [abs(y) for x, y in track if 32 < x < 36 and y < 10]
            self.assertLess(min(back), 2.5, "returns to the route")

    def test_moving_obstacle(self):
        for env in ({}, WINTER):
            mission = Mission(ROUTE)
            moving = lambda t: [(25.0, -12.0 + 0.8 * t, 0.6, 0.0, 0.8)]
            _, gap, _ = run(mission, moving, **env)
            self.assertEqual(mission.state, "DONE", env)
            self.assertGreaterEqual(gap, 2.0, f"{env} gap {gap:.2f} m")

    def test_astar_goes_around(self):
        obstacles = [(20.0, y, 1.0) for y in range(-6, 7, 3)]
        path = astar((0.0, 0.0), (40.0, 0.0), obstacles)
        self.assertGreater(len(path), 2)
        self.assertTrue(all(segment_clear(a, b, obstacles, margin=0.0) for a, b in zip(path, path[1:])))


class TrackingTest(unittest.TestCase):
    def test_stop_track_resume(self):
        mission = Mission(ROUTE, track_enabled=True)
        args = ((0.0, 0.0), (0.0, 0.0), 0.0)
        mission.see_target(0.0, math.radians(30))
        speed, _ = mission.step(0.1, *args)
        self.assertEqual((mission.state, speed), ("TRACK", 0.0))
        self.assertAlmostEqual(mission.gimbal_yaw, math.radians(30))
        mission.operator = "approach"
        speed, heading = mission.step(1.0, *args)
        self.assertGreater(speed, 0)
        self.assertGreater(heading, 0)
        speed, _ = mission.step(6.0, *args)
        self.assertEqual(mission.state, "FOLLOW")
        self.assertGreater(speed, 0)

    def test_disabled_by_default(self):
        mission = Mission(ROUTE)
        mission.see_target(0.0, 0.0)
        self.assertEqual(mission.state, "FOLLOW")

    def test_low_battery_returns_home(self):
        mission = Mission(ROUTE)
        mission.step(0.0, (10.0, 0.0), (0.0, 0.0), 0.0, battery=0.1)
        self.assertEqual((mission.state, mission.waypoints), ("RTH", [(0.0, 0.0)]))


if __name__ == "__main__":
    unittest.main()
