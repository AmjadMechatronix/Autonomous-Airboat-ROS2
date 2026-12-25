"""Phase 4 gate: geometry only (no camera, no model, no Jetson)."""

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "airboat_perception"))

from airboat_perception.ranging import CAMERA_HEIGHT_M, focal_px, fuse_lidar, locate  # noqa: E402

W, H = 1280, 720


def project(x, y, roll=0.0, pitch=0.0):
    """Independent forward model: water point (level frame) -> pixel, via inverse rotations."""
    px, py, pz = x, y, -CAMERA_HEIGHT_M
    px, pz = math.cos(pitch) * px - math.sin(pitch) * pz, math.sin(pitch) * px + math.cos(pitch) * pz
    py, pz = math.cos(roll) * py + math.sin(roll) * pz, -math.sin(roll) * py + math.cos(roll) * pz
    f = focal_px(W)
    return W / 2 - f * py / px, H / 2 - f * pz / px


class RangingTest(unittest.TestCase):
    def test_bearing_and_range_with_tilt(self):
        for x, y in ((5.0, 0.0), (8.0, 3.0), (15.0, -6.0)):
            for roll, pitch in ((0, 0), (math.radians(5), math.radians(-3)), (math.radians(-8), math.radians(4))):
                u, v = project(x, y, roll, pitch)
                bearing, rng, _ = locate((u - 10, v - 40, u + 10, v), W, H, roll, pitch)
                self.assertAlmostEqual(math.degrees(bearing), math.degrees(math.atan2(y, x)), delta=2.0)
                self.assertAlmostEqual(rng, math.hypot(x, y), delta=0.02 * math.hypot(x, y))

    def test_ignoring_tilt_is_wrong(self):
        u, v = project(10.0, 0.0, pitch=math.radians(1.0))
        _, rng, _ = locate((u, v - 10, u, v), W, H)
        self.assertTrue(rng is None or abs(rng - 10.0) > 2.0)

    def test_above_horizon_has_no_range(self):
        self.assertIsNone(locate((600, 10, 700, 100), W, H)[1])

    def test_lidar_fusion(self):
        n, amin, inc = 720, -math.pi, 2 * math.pi / 720
        scan = [float("inf")] * n
        scan[int((math.radians(20) - amin) / inc)] = 7.5
        self.assertEqual(fuse_lidar(math.radians(20), scan, amin, inc), 7.5)
        self.assertIsNone(fuse_lidar(math.radians(-20), scan, amin, inc))


class JetsonFilesTest(unittest.TestCase):
    def test_lf_and_content(self):
        for f in (ROOT / "jetson").iterdir():
            self.assertNotIn(b"\r", f.read_bytes(), f.name)
        self.assertIn("--fp16", (ROOT / "jetson" / "export_yolo_trt.sh").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
