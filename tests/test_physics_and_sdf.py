"""Phase 1 gate: SDF structure + numbers recomputed from the generated model (stdlib only)."""

import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ros2_ws" / "src"
for sub in ("calculations", "ros2_ws/src/airboat_description/scripts", "ros2_ws/src/airboat_sim"):
    sys.path.insert(0, str(ROOT / sub))

import airboat_engineering_calc as calc  # noqa: E402
import generate_model as gen  # noqa: E402
from airboat_sim import thrust_model as tm  # noqa: E402

P = gen.load_params()
MH = P["mass_and_hydrostatics"]
PROP = P["propulsion"]
MODELS = SRC / "airboat_description" / "models"


def floats(text):
    return [float(v) for v in text.split()]


def boxes(model):
    out = []
    for c in model.findall(".//link[@name='base_link']/collision"):
        x, y, z = floats(c.findtext("pose"))[:3]
        dx, dy, dz = floats(c.findtext("geometry/box/size"))
        out.append((x, y, z, dx, dy, dz))
    return out


def submerged(bx, draft):
    """Volume, x-moment, z-moment below the waterline."""
    v = mx = mz = 0.0
    for x, _, z, dx, dy, dz in bx:
        lo = z - dz / 2
        h = min(max(draft - lo, 0.0), dz)
        dv = dx * dy * h
        v, mx, mz = v + dv, mx + dv * x, mz + dv * (lo + h / 2)
    return v, mx, mz


def solve_draft(bx, mass):
    lo, hi = 0.0, 0.25
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if submerged(bx, mid)[0] < mass / MH["water_density_kg_m3"] else (lo, mid)
    return lo


class ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ET.parse(MODELS / "airboat" / "model.sdf").getroot().find("model")
        cls.boxes = boxes(cls.model)

    def test_all_xml_parses(self):
        for f in list(SRC.rglob("*.sdf")) + list(SRC.rglob("package.xml")) + list(SRC.rglob("model.config")):
            ET.parse(f)

    def test_generated_files_match_params(self):
        for name, (mode, lidar) in gen.VARIANTS.items():
            text = (MODELS / name / "model.sdf").read_text(encoding="utf-8")
            self.assertEqual(text, gen.build_sdf(P, mode, lidar), f"{name} is stale: rerun generate_model.py")

    def test_mass_and_cg(self):
        total, moment = 0.0, [0.0, 0.0, 0.0]
        for link in self.model.findall("link"):
            m = float(link.findtext("inertial/mass"))
            origin = floats(link.findtext("pose", "0 0 0 0 0 0"))[:3]
            local = floats(link.findtext("inertial/pose", "0 0 0 0 0 0"))[:3]
            total += m
            moment = [s + m * (a + b) for s, a, b in zip(moment, origin, local)]
        self.assertAlmostEqual(total, MH["mass_listed_kg"], places=4)
        for got, want in zip((v / total for v in moment), MH["cg_stern_bottom_m"]):
            self.assertAlmostEqual(got, want, places=4)

    def test_draft_and_trim(self):
        draft = solve_draft(self.boxes, MH["mass_listed_kg"])
        self.assertAlmostEqual(draft * 1000, 44.50, delta=2.0)
        v, mx, _ = submerged(self.boxes, draft)
        trim = math.degrees((mx / v - MH["cg_stern_bottom_m"][0]) * MH["mass_listed_kg"] * 9.81 / MH["k55_nm_rad"])
        self.assertLess(abs(trim), 0.5, "static trim [deg]")

    def test_metacentric_heights(self):
        draft = solve_draft(self.boxes, MH["mass_listed_kg"])
        v, mx, mz = submerged(self.boxes, draft)
        wl = [b for b in self.boxes if b[2] - b[5] / 2 < draft - 1e-4 <= b[2] + b[5] / 2]
        area = sum(b[3] * b[4] for b in wl)
        lcf = sum(b[3] * b[4] * b[0] for b in wl) / area
        it = sum(b[3] * b[4] ** 3 / 12 + b[3] * b[4] * b[1] ** 2 for b in wl)
        il = sum(b[4] * b[3] ** 3 / 12 + b[3] * b[4] * (b[0] - lcf) ** 2 for b in wl)
        kg = MH["cg_stern_bottom_m"][2]
        self.assertAlmostEqual(mz / v + it / v - kg, MH["gm_t_m"], delta=0.05 * MH["gm_t_m"])
        self.assertAlmostEqual(mz / v + il / v - kg, MH["gm_l_m"], delta=0.05 * MH["gm_l_m"])

    def test_prop_joints_and_moments(self):
        for side, key in (("left", "left_mount_flu_m"), ("right", "right_mount_flu_m")):
            pose = floats(self.model.findtext(f"link[@name='{side}_prop_link']/pose"))[:3]
            self.assertEqual(pose, PROP[key])
            self.assertEqual(self.model.findtext(f"joint[@name='{side}_prop_joint']/axis/xyz"), "1 0 0")
        yl, yr = PROP["left_mount_flu_m"][1], PROP["right_mount_flu_m"][1]
        tau_z = lambda fl, fr: -yl * fl - yr * fr  # r x F about +Z
        self.assertGreater(tau_z(5, 10), 0, "F_R > F_L must turn to port (CCW)")
        self.assertAlmostEqual(tau_z(0, 18.63), 6.986, places=2)
        dz = PROP["left_mount_flu_m"][2] - MH["cg_stern_bottom_m"][2]
        self.assertAlmostEqual(37.27 * dz, 5.15, places=2)

    def test_servo_mapping(self):
        for name, lo, hi in (("airboat", 0.0, 1.0), ("airboat_bidir", -1.0, 1.0)):
            model = ET.parse(MODELS / name / "model.sdf").getroot().find("model")
            controls = model.findall(".//plugin[@name='ArduPilotPlugin']/control")
            self.assertEqual([(c.get("channel"), c.findtext("jointName")) for c in controls],
                             [("0", "left_prop_joint"), ("2", "right_prop_joint")])
            for c in controls:
                m, o = float(c.findtext("multiplier")), float(c.findtext("offset"))
                self.assertEqual((m * (0 + o), m * (1 + o)), (lo, hi))

    def test_sensors(self):
        cam = self.model.find(".//sensor[@name='siyi_zr10']")
        self.assertAlmostEqual(math.degrees(float(cam.findtext("camera/horizontal_fov"))), 71.5, places=3)
        self.assertEqual(floats(cam.findtext("pose"))[:3], P["compute_and_vision"]["camera_mount_m"])
        self.assertIsNone(self.model.find(".//sensor[@type='gpu_lidar']"))
        lidar = ET.parse(MODELS / "airboat_lidar" / "model.sdf").getroot()
        self.assertIsNotNone(lidar.find(".//sensor[@type='gpu_lidar']"))


class PropulsionTest(unittest.TestCase):
    def test_matches_calculation_script(self):
        self.assertAlmostEqual(tm.thrust_n(1.0), PROP["static_max_thrust_per_motor_n"], places=6)
        for v in (0.0, 2.0, 5.707):
            self.assertAlmostEqual(tm.thrust_n(1.0, v), calc.prop_in_flow(6040.0, v)[0], places=2)

    def test_winter_thrust_exceeds_resistance(self):
        va = tm.airspeed_body_x(2.0, 0.0, -3.707, 0.0)
        total = 2 * tm.thrust_n(1.0, va)
        self.assertAlmostEqual(total, 29.38, delta=0.9)
        self.assertGreater(total, 16.81)

    def test_drag_models(self):
        self.assertAlmostEqual(tm.aero_drag_n(5.707), 3.56, delta=0.02)
        a, b = gen.hydro_fit()
        self.assertAlmostEqual(a * 2.5 + b * 2.5 ** 2, 13.25, delta=0.05 * 13.25)
        self.assertGreaterEqual(a, 0.0)
        self.assertGreaterEqual(b, 0.0)

    def test_reverse_and_zero(self):
        self.assertEqual(tm.thrust_n(0.0, 3.0), 0.0)
        self.assertLess(tm.thrust_n(-0.5), 0.0)


if __name__ == "__main__":
    unittest.main()
