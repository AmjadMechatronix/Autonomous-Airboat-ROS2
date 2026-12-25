#!/usr/bin/env python3
"""Generate the airboat SDF models from config/airboat_params.yaml (stdlib only).

Frame: base_link origin at stern (x=0), centreline (y=0), pontoon bottom (z=0), FLU.

Buoyancy: each pontoon is approximated by boxes (longitudinal stations x vertical
layers). Each box holds the exact hull volume of its cell (numerical integration),
so displacement is exact at every layer boundary. A thin layer straddles the design
draft so the waterplane (and therefore GM) is right there.

Values marked UNVERIFIED are engineering assumptions, not measurements.
"""

from __future__ import annotations

import ast
import math
import sys
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
ROOT = PKG.parents[2]
sys.path.insert(0, str(ROOT / "calculations"))
import airboat_engineering_calc as calc  # noqa: E402  (hull geometry, single copy)

LAYERS_M = [0.0, 0.015, 0.030, 0.042, 0.047, 0.060, 0.080, 0.110, 0.140, 0.180, 0.220, 0.250]
STATIONS = 18

# --- Assumptions (UNVERIFIED) ---
DAMPING_RATIO = 0.30        # heave/roll/pitch linear damping ratio [-]
LATERAL_DRAG_N = 15.67      # study sec.11 lateral current force, read as acting at 0.50 m/s
LATERAL_SPEED_MS = 0.50
PROP_LINK_MASS = 0.02       # [kg] numerical rotor mass, taken out of the hull mass
FRAME_BOX_M = (0.93, 0.75, 0.25)  # equipment envelope used for the inertia estimate
CAMERA_RES = (1280, 720)
LIDAR_POS_M = (0.420, 0.0, 0.500)
LIDAR_MAX_RANGE_M = 25.0


def load_params(path: Path = ROOT / "config" / "airboat_params.yaml") -> dict:
    """Parse the simple YAML subset used by airboat_params.yaml."""
    root: dict = {}
    stack = [(-1, root)]
    for raw in path.read_text(encoding="utf-8").splitlines():
        line, quote = "", None
        for ch in raw:
            if quote:
                quote = None if ch == quote else quote
            elif ch in "\"'":
                quote = ch
            elif ch == "#":
                break
            line += ch
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        key, _, value = line.strip().partition(":")
        value = value.strip()
        while stack[-1][0] >= indent:
            stack.pop()
        parent = stack[-1][1]
        if not value:
            parent[key] = {}
            stack.append((indent, parent[key]))
        elif value == "null":
            parent[key] = None
        elif value in ("true", "false"):
            parent[key] = value == "true"
        else:
            try:
                parent[key] = ast.literal_eval(value)
            except (ValueError, SyntaxError):
                parent[key] = value
    return root


def buoyancy_boxes(spacing_m: float) -> list:
    """Return (x, y, z, dx, dy, dz) boxes for both pontoons."""
    dx = calc.L_HULL / STATIONS
    sub = 40
    boxes = []
    for i in range(STATIONS):
        xs = [i * dx + (k + 0.5) * dx / sub for k in range(sub)]
        below = [sum(calc.submerged_section(x, z)[0] for x in xs) * dx / sub for z in LAYERS_M]
        for j in range(len(LAYERS_M) - 1):
            vol = below[j + 1] - below[j]
            dz = LAYERS_M[j + 1] - LAYERS_M[j]
            if vol < 1e-7:
                continue
            for y in (spacing_m / 2, -spacing_m / 2):
                boxes.append(((i + 0.5) * dx, y, LAYERS_M[j] + dz / 2, dx, vol / (dx * dz), dz))
    return boxes


def inertia(p: dict) -> tuple:
    """Ixx, Iyy, Izz about the CG [kg m^2]. Two shell cylinders + one box (UNVERIFIED)."""
    hull, mh = p["hull"], p["mass_and_hydrostatics"]
    xg, _, zg = mh["cg_stern_bottom_m"]
    skin = hull["skin_mass_both_kg"]
    r, length = hull["pontoon_diameter_m"] / 2, hull["length_m"]
    y = hull["pontoon_spacing_m"] / 2
    dx, dz = length / 2 - xg, r - zg
    ixx = skin * (r * r + y * y + dz * dz)
    iyy = skin * (length ** 2 / 12 + r * r / 2 + dx * dx + dz * dz)
    izz = skin * (length ** 2 / 12 + r * r / 2 + y * y + dx * dx)
    rest = mh["mass_listed_kg"] - skin
    a, b, c = FRAME_BOX_M
    ixx += rest * (b * b + c * c) / 12
    iyy += rest * (a * a + c * c) / 12
    izz += rest * (a * a + b * b) / 12
    return ixx, iyy, izz


def hydro_fit() -> tuple:
    """Least-squares R_H(u) = a*u + b*u^2 over the study's winter table (u = V_g + current)."""
    pts = [(0.5, 3.02), (1.0, 5.97), (1.5, 10.10), (2.0, 13.25), (2.5, 16.60),
           (3.0, 20.42), (3.5, 24.70), (4.0, 29.31)]
    data = [(v + calc.U_CURRENT, r) for v, r in pts]
    s2 = sum(u ** 2 for u, _ in data)
    s3 = sum(u ** 3 for u, _ in data)
    s4 = sum(u ** 4 for u, _ in data)
    t1 = sum(u * r for u, r in data)
    t2 = sum(u * u * r for u, r in data)
    det = s2 * s4 - s3 * s3
    return (t1 * s4 - t2 * s3) / det, (s2 * t2 - s3 * t1) / det


def damping(p: dict) -> dict:
    mh = p["mass_and_hydrostatics"]
    ixx, iyy, _ = inertia(p)
    z = 2 * DAMPING_RATIO
    k_sway = LATERAL_DRAG_N / LATERAL_SPEED_MS ** 2
    lwl = mh["lwl_m"]
    lin, quad = hydro_fit()
    return {
        "xU": -lin, "xUabsU": -quad,
        "yVabsV": -k_sway,
        "zW": -z * math.sqrt(mh["k33_n_m"] * mh["mass_listed_kg"]),
        "kP": -z * math.sqrt(mh["k44_nm_rad"] * ixx),
        "mQ": -z * math.sqrt(mh["k55_nm_rad"] * iyy),
        # strip-theory yaw damping from the sway coefficient (UNVERIFIED)
        "nRabsR": -(k_sway / lwl) * lwl ** 4 / 32,
    }


def build_sdf(p: dict, esc_mode: str = "unidir", lidar: bool = False) -> str:
    hull, mh, prop = p["hull"], p["mass_and_hydrostatics"], p["propulsion"]
    comp = p["compute_and_vision"]
    cg = mh["cg_stern_bottom_m"]
    ixx, iyy, izz = inertia(p)
    base_mass = mh["mass_listed_kg"] - 2 * PROP_LINK_MASS
    # keep the assembled CG on the listed value despite the two rotor links
    rotors = [prop["left_mount_flu_m"], prop["right_mount_flu_m"]]
    base_cg = [(mh["mass_listed_kg"] * cg[i] - PROP_LINK_MASS * sum(r[i] for r in rotors)) / base_mass
               for i in range(3)]
    t_max = prop["static_max_thrust_per_motor_n"]
    ct = t_max / (p["mass_and_hydrostatics"]["air_density_kg_m3"]
                  * (prop["max_rpm"] / 60) ** 2 * prop["prop_diameter_m"] ** 4)

    o = [
        '<?xml version="1.0"?>',
        f'<!-- GENERATED by scripts/generate_model.py (esc_mode={esc_mode}, lidar={lidar}). Do not edit. -->',
        '<sdf version="1.9">',
        '  <model name="airboat">',
        '    <link name="base_link">',
        '      <inertial>',
        f'        <pose>{base_cg[0]:.6f} {base_cg[1]:.6f} {base_cg[2]:.6f} 0 0 0</pose>',
        f'        <mass>{base_mass:.6f}</mass>',
        f'        <inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz>'
        '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>',
        '      </inertial>',
    ]
    for n, (x, y, z, dx, dy, dz) in enumerate(buoyancy_boxes(hull["pontoon_spacing_m"])):
        o.append(f'      <collision name="buoy_{n}"><pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>'
                 f'<geometry><box><size>{dx:.5f} {dy:.6f} {dz:.5f}</size></box></geometry></collision>')

    r = hull["pontoon_diameter_m"] / 2
    for side, y in (("left", hull["pontoon_spacing_m"] / 2), ("right", -hull["pontoon_spacing_m"] / 2)):
        o.append(f'      <visual name="{side}_pontoon"><pose>0.9 {y} {r} 0 1.5707963 0</pose><geometry>'
                 f'<cylinder><radius>{r}</radius><length>{hull["length_m"]}</length></cylinder></geometry>'
                 '<material><ambient>0.15 0.15 0.17 1</ambient><diffuse>0.3 0.3 0.33 1</diffuse></material></visual>')
    o.append('      <visual name="equipment_box"><pose>0.75 0 0.29 0 0 0</pose><geometry><box>'
             '<size>0.56 0.24 0.13</size></box></geometry><material><ambient>0.6 0.6 0.6 1</ambient>'
             '<diffuse>0.8 0.8 0.8 1</diffuse></material></visual>')

    hfov = math.radians(comp["camera_hfov_deg"])
    cx, cy, cz = comp["camera_mount_m"]
    o += [
        '      <sensor name="imu_sensor" type="imu">',
        f'        <pose degrees="true">{cg[0]} {cg[1]} {cg[2]} 180 0 0</pose>',
        '        <always_on>1</always_on><update_rate>1000</update_rate>',
        '      </sensor>',
        f'      <sensor name="gps" type="navsat"><pose>{cg[0]} {cg[1]} 0.45 0 0 0</pose>'
        '<always_on>1</always_on><update_rate>10</update_rate></sensor>',
        f'      <sensor name="compass" type="magnetometer"><pose>{cg[0]} {cg[1]} 0.45 0 0 0</pose>'
        '<always_on>1</always_on><update_rate>50</update_rate></sensor>',
        '      <sensor name="siyi_zr10" type="camera">',
        f'        <pose>{cx} {cy} {cz} 0 0 0</pose><topic>airboat/camera/image_raw</topic>',
        '        <always_on>1</always_on><update_rate>15</update_rate>',
        f'        <camera><horizontal_fov>{hfov:.6f}</horizontal_fov><image><width>{CAMERA_RES[0]}</width>'
        f'<height>{CAMERA_RES[1]}</height></image><clip><near>0.1</near><far>300</far></clip>'
        '<camera_info_topic>airboat/camera/camera_info</camera_info_topic></camera>',
        '      </sensor>',
    ]
    if lidar:
        lx, ly, lz = LIDAR_POS_M
        o.append(f'      <sensor name="lidar_2d" type="gpu_lidar"><pose>{lx} {ly} {lz} 0 0 0</pose>'
                 '<topic>airboat/scan</topic><always_on>1</always_on><update_rate>10</update_rate><lidar>'
                 '<scan><horizontal><samples>720</samples><min_angle>-3.14159</min_angle>'
                 '<max_angle>3.14159</max_angle></horizontal></scan>'
                 f'<range><min>0.6</min><max>{LIDAR_MAX_RANGE_M}</max></range></lidar></sensor>')
    o.append('    </link>')

    for side, mount in (("left", prop["left_mount_flu_m"]), ("right", prop["right_mount_flu_m"])):
        x, y, z = mount
        o += [
            f'    <link name="{side}_prop_link">',
            f'      <pose>{x} {y} {z} 0 0 0</pose>',
            f'      <inertial><mass>{PROP_LINK_MASS}</mass><inertia><ixx>2.4e-4</ixx><iyy>1.2e-4</iyy>'
            '<izz>1.2e-4</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>',
            f'      <visual name="disc"><pose>0 0 0 0 1.5707963 0</pose><geometry><cylinder>'
            f'<radius>{prop["prop_diameter_m"] / 2}</radius><length>0.008</length></cylinder></geometry></visual>',
            '    </link>',
            f'    <joint name="{side}_prop_joint" type="revolute">',
            f'      <parent>base_link</parent><child>{side}_prop_link</child>',
            '      <axis><xyz>1 0 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>',
            '    </joint>',
        ]

    # Thrusters take force in newtons from air_thrust_node (air density, not water).
    for side in ("left", "right"):
        o += [
            '    <plugin filename="gz-sim-thruster-system" name="gz::sim::systems::Thruster">',
            f'      <namespace>airboat</namespace><joint_name>{side}_prop_joint</joint_name>',
            f'      <topic>{side}_thrust</topic>',
            f'      <fluid_density>{mh["air_density_kg_m3"]}</fluid_density>',
            f'      <propeller_diameter>{prop["prop_diameter_m"]}</propeller_diameter>',
            f'      <thrust_coefficient>{ct:.5f}</thrust_coefficient>',
            # limits leave room for the half aerodynamic drag subtracted by the node
            f'      <max_thrust_cmd>{t_max}</max_thrust_cmd><min_thrust_cmd>{-t_max}</min_thrust_cmd>',
            '    </plugin>',
        ]

    d = damping(p)
    o += ['    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">',
          '      <link_name>base_link</link_name>',
          '      <!-- world (ENU) frame: head current for an east-bound boat -->',
          f'      <default_current>{-p["environment_hodeidah_winter"]["current_ms"]} 0 0</default_current>',
          '      <disable_coriolis>true</disable_coriolis><disable_added_mass>true</disable_added_mass>']
    o += [f'      <{k}>{v:.4f}</{k}>' for k, v in d.items()]
    o += ['    </plugin>',
          '    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">',
          '      <dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency>',
          '    </plugin>']

    pwm = prop["pwm_unidir_us" if esc_mode == "unidir" else "pwm_bidir_us"]
    mult, off = (1.0, 0.0) if esc_mode == "unidir" else (2.0, -0.5)
    o += ['    <plugin filename="ArduPilotPlugin" name="ArduPilotPlugin">',
          '      <fdm_addr>127.0.0.1</fdm_addr><fdm_port_in>9002</fdm_port_in><lock_step>1</lock_step>',
          '      <modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>',
          '      <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>',
          '      <imuName>base_link::imu_sensor</imuName>']
    for channel, side in ((0, "left"), (2, "right")):  # SERVO1 -> channel 0, SERVO3 -> channel 2
        o += [f'      <control channel="{channel}">',
              f'        <jointName>{side}_prop_joint</jointName><type>COMMAND</type>',
              f'        <cmd_topic>/airboat/cmd/{side}</cmd_topic>',
              f'        <servo_min>{pwm["min"]}</servo_min><servo_max>{pwm["max"]}</servo_max>',
              f'        <multiplier>{mult}</multiplier><offset>{off}</offset>',
              '      </control>']
    o += ['    </plugin>', '  </model>', '</sdf>', '']
    return "\n".join(o)


VARIANTS = {
    "airboat": ("unidir", False),
    "airboat_bidir": ("bidir", False),
    "airboat_lidar": ("unidir", True),
    "airboat_bidir_lidar": ("bidir", True),
}


def model_config(name: str) -> str:
    return ('<?xml version="1.0"?>\n<model>\n'
            f'  <name>{name}</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n'
            '  <description>Twin-hull air-propelled autonomous boat</description>\n</model>\n')


def main() -> None:
    params = load_params()
    for name, (mode, lidar) in VARIANTS.items():
        out = PKG / "models" / name
        out.mkdir(parents=True, exist_ok=True)
        (out / "model.sdf").write_text(build_sdf(params, mode, lidar), encoding="utf-8", newline="\n")
        (out / "model.config").write_text(model_config(name), encoding="utf-8", newline="\n")
        print(f"wrote {out / 'model.sdf'}")


if __name__ == "__main__":
    main()
