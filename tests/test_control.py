"""Phase 2 gate."""

import math
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for sub in ("ros2_ws/src/airboat_sim", "ros2_ws/src/airboat_control"):
    sys.path.insert(0, str(ROOT / sub))

from airboat_control import uart  # noqa: E402
from airboat_control.ekf import EKF2D  # noqa: E402
from airboat_control.mixer import mix, safe_pwm_us, to_pwm_us  # noqa: E402
from airboat_control.pid import BoatController, wrap  # noqa: E402
from airboat_control.sim3dof import Boat  # noqa: E402

DT = 0.02
WINTER = dict(current=(-0.5, 0.0), wind=(-3.707, 0.0))


def run_step(mode, target, seconds=40.0, **env):
    boat, ctl, log = Boat(**env), BoatController(), []
    for i in range(int(seconds / DT)):
        heading_sp = target if i * DT > 10.0 else 0.0
        thr, st = ctl.step(2.0, heading_sp, boat.u, boat.psi, boat.r, DT)
        boat.step(*mix(thr, st, mode), DT)
        if i * DT > 10.0:
            log.append(wrap(boat.psi - 0.0))
    return boat, log


class HeadingTest(unittest.TestCase):
    def test_step_response(self):
        target = math.radians(60)
        for mode in ("unidir", "bidir"):
            for env in ({}, WINTER):
                boat, log = run_step(mode, target, **env)
                overshoot = (max(log) - target) / target * 100
                self.assertLessEqual(overshoot, 10.0, f"{mode} {env}")
                self.assertLessEqual(abs(math.degrees(wrap(boat.psi - target))), 3.0, f"{mode} {env}")

    def test_winter_speed_reached(self):
        boat, ctl = Boat(**WINTER), BoatController()
        for _ in range(int(60 / DT)):
            thr, st = ctl.step(2.0, 0.0, boat.u, boat.psi, boat.r, DT)
            boat.step(*mix(thr, st), DT)
        self.assertAlmostEqual(boat.u, 2.0, delta=0.1)


class MixerTest(unittest.TestCase):
    def test_signs_and_limits(self):
        for mode in ("unidir", "bidir"):
            left, right = mix(0.5, 0.3, mode)
            self.assertGreater(right, left, "positive steer turns to port")
            left, right = mix(0.0, -0.4, mode)
            self.assertGreater(left, right)
            self.assertGreaterEqual(min(mix(1.0, 1.0, mode)), 0.0 if mode == "unidir" else -1.0)
            self.assertLessEqual(max(mix(1.0, 1.0, mode)), 1.0)
        self.assertGreaterEqual(min(mix(0.0, 0.5, "unidir")), 0.0)
        self.assertLess(mix(0.0, 0.5, "bidir")[0], 0.0)

    def test_pwm(self):
        self.assertEqual((to_pwm_us(0), to_pwm_us(1)), (1000, 2000))
        self.assertEqual((to_pwm_us(-1, "bidir"), to_pwm_us(1, "bidir")), (1100, 1900))
        self.assertEqual((safe_pwm_us("unidir"), safe_pwm_us("bidir")), (1000, 1500))


class EkfTest(unittest.TestCase):
    def test_beats_raw_gps_by_25_percent(self):
        rnd = random.Random(1)
        boat, ctl = Boat(**WINTER), BoatController()
        ekf = EKF2D()
        raw = est = 0.0
        n = 0
        for i in range(int(120 / DT)):
            hsp = math.radians(45) if i * DT % 60 > 30 else 0.0
            thr, st = ctl.step(2.0, hsp, boat.u, boat.psi, boat.r, DT)
            boat.step(*mix(thr, st), DT)
            ekf.predict(boat.ax + rnd.gauss(0, 0.2), boat.ay + rnd.gauss(0, 0.2), boat.r + rnd.gauss(0, 0.01), DT)
            if i % 10 == 0:
                gx, gy = boat.x + rnd.gauss(0, 1.5), boat.y + rnd.gauss(0, 1.5)
                ekf.update_gps(gx, gy)
                ekf.update_compass(boat.psi + rnd.gauss(0, 0.05))
                if i * DT > 10:
                    raw += (gx - boat.x) ** 2 + (gy - boat.y) ** 2
                    est += (ekf.x[0] - boat.x) ** 2 + (ekf.x[1] - boat.y) ** 2
                    n += 1
        reduction = 1 - math.sqrt(est / n) / math.sqrt(raw / n)
        self.assertGreaterEqual(reduction, 0.25, f"RMSE reduction {reduction:.0%}")


class UartTest(unittest.TestCase):
    def test_round_trip_and_corruption(self):
        frame = uart.encode(7, 1.5, -0.25, "GUIDED")
        self.assertEqual(uart.decode(frame), (7, 1.5, -0.25, "GUIDED"))
        self.assertIsNone(uart.decode(frame.replace(b"1.500", b"9.500")))
        self.assertIsNone(uart.decode(b"garbage"))
        self.assertEqual(uart.crc8(b"123456789"), 0xF4)  # CRC-8/SMBUS check value

    def test_watchdog(self):
        dog = uart.Watchdog()
        self.assertTrue(dog.expired(0.0))
        dog.feed(1.0)
        self.assertFalse(dog.expired(1.49))
        self.assertTrue(dog.expired(1.5))


if __name__ == "__main__":
    unittest.main()
