#!/usr/bin/env python3
"""
Autonomous Airboat - Pure-Python Engineering Calculations & Verification Script
Zero external dependencies (stdlib math/sys only).

Validates core equations from:
  - 86-page Engineering Study PDF (Al-Hodeidah winter baseline, 200 W scenario)
  - Boat02_R28_Checked_AR.step reference geometry
  - ECO-001: Raspberry Pi 5 -> NVIDIA Jetson Nano 4GB (JetPack 4.6)

Run:
  python calculations/airboat_engineering_calc.py
"""

from __future__ import annotations

import math
import sys
from typing import List, Tuple

# ---------------------------------------------------------------------------
# Frozen Baseline Constants (SI Units)
# ---------------------------------------------------------------------------
G = 9.81                    # [m/s^2] engineering gravity used in study hydrostatics
G_STD = 9.80665             # [m/s^2] standard gravity used in gf -> N thrust conversion

# Hull geometry (Section 1.2 & Section 7.5 of study)
L_HULL = 1.80               # [m] total pontoon length
L_STERN = 0.45              # [m]
L_CYL_END = 1.20            # [m] cylinder is [0.45, 1.20]
R_CYL = 0.11                # [m] pontoon cylinder radius (D = 0.22 m)
S_SPACING = 0.75            # [m] center-to-center spacing (Y = +/-0.375 m)
C_STERN = 1.115702          # [-] stern tip shaping coefficient
C_BOW = 2.479339            # [-] bow tip shaping coefficient
SKIN_AREAL_MASS = 1.250     # [kg/m^2] Dejia DCW1250 PVC

# Mass & CG (200 W listed scenario, Section 5)
M_LISTED = 14.1987          # [kg]
M_TARGET_MAX = 15.0         # [kg]
CG_LISTED = (0.74034, 0.00019, 0.24191)  # [m] (X from stern, Y from CL, Z from bottom)

# Fluid properties (Al-Hodeidah winter, Section 2 & 7.1)
RHO_WATER = 1025.56         # [kg/m^3]
NU_WATER = 8.46e-7          # [m^2/s]
RHO_AIR = 1.18              # [kg/m^3]

# Wind profile (Section 2, p.11-12)
U_10_WINTER = 5.33          # [m/s]
Z_REF_BOAT = 0.30           # [m]
Z0_ROUGH = 0.0001           # [m]

# Current & resistance parameters (Section 7)
U_CURRENT = 0.50            # [m/s] head current
FORM_FACTOR_K = 0.2508      # [-] R_VP = k * R_F
K_X_AERO = 0.185471         # [m^2] equivalent frontal drag area (200 W scenario)

# Study Table 7.5 wave-making resistance with catamaran interference [m/s -> N]
RW_TABLE_MS_N: List[Tuple[float, float]] = [
    (0.5, 1.53),
    (1.0, 2.88),
    (1.5, 4.91),
    (2.0, 5.47),
    (2.5, 5.78),
    (3.0, 6.11),
    (3.5, 6.44),
    (4.0, 6.68),
    (4.5, 7.01),
    (5.0, 7.02),
]

# Propulsion: T-Motor MN3510 360KV + P15x5 CF (Section 8, Tables 5 & 7)
PROP_DIAM = 0.381           # [m] 15 in
PROP_MOUNT_Z = 0.380        # [m]
YAW_LEVER = S_SPACING / 2.0 # [m] 0.375 m
PITCH_LEVER = PROP_MOUNT_Z - CG_LISTED[2]  # [m] 0.13809 m
MAX_RPM = 6040.0

# Static table: (RPM, T_static_N, P_elec_W) per motor at 22.2 V (6S)
PROP_STATIC_TABLE: List[Tuple[float, float, float]] = [
    (2600.0, 3.33, 22.20),
    (3300.0, 5.69, 44.40),
    (3800.0, 7.65, 66.60),
    (4500.0, 11.57, 124.32),
    (5300.0, 14.32, 170.94),
    (5720.0, 16.67, 235.32),
    (6040.0, 18.63, 277.50),
]

# Reference APC 15x5.5MR coefficients (Section 8, Table 7): (J, Ct, Cp)
APC_COEFF_TABLE: List[Tuple[float, float, float]] = [
    (0.0000, 0.0862, 0.0273),
    (0.0352, 0.0825, 0.0273),
    (0.0703, 0.0784, 0.0272),
    (0.1055, 0.0740, 0.0269),
    (0.1407, 0.0692, 0.0265),
    (0.1759, 0.0639, 0.0259),
    (0.2110, 0.0582, 0.0250),
    (0.2462, 0.0521, 0.0239),
    (0.2814, 0.0457, 0.0226),
    (0.3166, 0.0390, 0.0211),
    (0.3517, 0.0320, 0.0194),
    (0.3869, 0.0247, 0.0174),
]

# Energy & battery (Section 9)
BAT_NOM_WH = 1332.0         # [Wh] 2 x 6S 30Ah @ 22.2 V
USABLE_FRAC = 0.85          # [-] 15% reserve
USABLE_WH = BAT_NOM_WH * USABLE_FRAC  # 1132.20 Wh
RANGE_TARGET_KM = 30.0      # [km]
REG_EFF = 0.90              # [-] DC-DC regulator efficiency

# Non-compute electronics from study (p.63):
# ZR10(4.0 W) + B535(4.6 W) + ESP32-S3(2.0 W) + GPS(1.0 W) + IMU(1.0 W) = 12.6 W
# + 1.0 W aux directly = (12.6 / 0.90) + 1.0 = 15.0 W
NON_COMPUTE_W_FROM_BAT = (4.0 + 4.6 + 2.0 + 1.0 + 1.0) / REG_EFF + 1.0


# ---------------------------------------------------------------------------
# Helper Functions
# ---------------------------------------------------------------------------
def interp1(x: float, xs: List[float], ys: List[float]) -> float:
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            t = (x - xs[i]) / (xs[i + 1] - xs[i])
            return ys[i] + t * (ys[i + 1] - ys[i])
    return ys[-1]


def simpson_integrate(func, a: float, b: float, n: int = 1200) -> float:
    if n % 2 == 1:
        n += 1
    h = (b - a) / n
    s = func(a) + func(b)
    for i in range(1, n):
        weight = 4.0 if i % 2 == 1 else 2.0
        s += weight * func(a + i * h)
    return s * h / 3.0


def hull_rz(x: float) -> Tuple[float, float]:
    """Return (radius r [m], centerline height zc [m]) at longitudinal station x [m]."""
    if x <= 0.0:
        return 0.0, 0.025
    if x < L_STERN:
        u = x / L_STERN
        f = 2.0 * u - u * u
        r = R_CYL * math.sqrt(f * f + C_STERN * u * (1.0 - u) ** 4)
        zc = R_CYL - 0.085 * (1.0 - u) ** 2
        return r, zc
    if x <= L_CYL_END:
        return R_CYL, R_CYL
    if x < L_HULL:
        u = (L_HULL - x) / (L_HULL - L_CYL_END)
        f = 2.0 * u - u * u
        r = R_CYL * math.sqrt(f * f + C_BOW * u * (1.0 - u) ** 4)
        zc = R_CYL + 0.070 * (1.0 - u) ** 2
        return r, zc
    return 0.0, 0.180


def hull_dr_dx(x: float, dx: float = 1e-4) -> float:
    x0 = max(0.0, x - dx)
    x1 = min(L_HULL, x + dx)
    return (hull_rz(x1)[0] - hull_rz(x0)[0]) / (x1 - x0)


def submerged_section(x: float, draft_t: float) -> Tuple[float, float, float, float]:
    """Return (area A [m^2], waterline beam w [m], wetted arc [m], centroid z_b [m]) for ONE pontoon."""
    r, zc = hull_rz(x)
    if r <= 1e-9:
        return 0.0, 0.0, 0.0, zc
    q = max(-1.0, min(1.0, (draft_t - zc) / r))
    if q <= -1.0:
        return 0.0, 0.0, 0.0, zc - r
    if q >= 1.0:
        return math.pi * r * r, 0.0, 2.0 * math.pi * r, zc
    area = r * r * (math.pi / 2.0 + math.asin(q) + q * math.sqrt(max(0.0, 1.0 - q * q)))
    w = 2.0 * r * math.sqrt(max(0.0, 1.0 - q * q))
    theta_sub = 2.0 * (math.pi / 2.0 + math.asin(q))  # wetted central angle [rad]
    arc = r * theta_sub
    # Exact centroid offset from circle center for circular segment
    half_angle = theta_sub / 2.0
    # z_centroid = zc - (2/3) * r * sin(half_angle)^3 / area_unit
    z_cent = zc - (2.0 * (r ** 3) * (math.sin(half_angle) ** 3)) / (3.0 * area)
    return area, w, arc, z_cent


# ---------------------------------------------------------------------------
# 1. Hull Geometry & Skin Mass
# ---------------------------------------------------------------------------
def compute_hull_geometry() -> dict:
    # Both pontoons
    vol_one = simpson_integrate(lambda x: math.pi * (hull_rz(x)[0] ** 2), 0.0, L_HULL, 1800)
    area_one = simpson_integrate(
        lambda x: 2.0 * math.pi * hull_rz(x)[0] * math.sqrt(1.0 + hull_dr_dx(x) ** 2),
        0.001,
        L_HULL - 0.001,
        1800,
    )
    vol_both_l = 2.0 * vol_one * 1000.0
    area_both_m2 = 2.0 * area_one
    skin_mass_kg = area_both_m2 * SKIN_AREAL_MASS
    return {
        "vol_both_l": vol_both_l,
        "skin_area_both_m2": area_both_m2,
        "skin_mass_both_kg": skin_mass_kg,
    }


# ---------------------------------------------------------------------------
# 2. Static Hydrostatics Solver
# ---------------------------------------------------------------------------
def solve_hydrostatics(mass_kg: float, kg_m: float = CG_LISTED[2]) -> dict:
    target_disp = mass_kg / RHO_WATER  # [m^3]

    def disp_at_t(draft_t: float) -> float:
        return 2.0 * simpson_integrate(lambda x: submerged_section(x, draft_t)[0], 0.0, L_HULL, 1200)

    lo, hi = 0.005, 0.220
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if disp_at_t(mid) < target_disp:
            lo = mid
        else:
            hi = mid
    draft_t = 0.5 * (lo + hi)

    # Discretize stations for derived hydrostatics
    n = 1200
    dx = L_HULL / n
    aw = 0.0
    sw = 0.0
    vol = 0.0
    mom_x = 0.0
    mom_z = 0.0
    lcf_num = 0.0
    x_min_wl = L_HULL
    x_max_wl = 0.0
    it_acc = 0.0

    for i in range(n + 1):
        x = i * dx
        wt = 1.0 if (i == 0 or i == n) else (4.0 if i % 2 == 1 else 2.0)
        area, w, arc, zc_sub = submerged_section(x, draft_t)
        slope = math.sqrt(1.0 + hull_dr_dx(x) ** 2)
        if w > 1e-6:
            x_min_wl = min(x_min_wl, x)
            x_max_wl = max(x_max_wl, x)
        aw += wt * 2.0 * w
        sw += wt * 2.0 * arc * slope
        vol += wt * 2.0 * area
        mom_x += wt * 2.0 * area * x
        mom_z += wt * 2.0 * area * zc_sub
        lcf_num += wt * 2.0 * w * x
        it_acc += wt * 2.0 * ((w ** 3) / 12.0 + w * ((S_SPACING / 2.0) ** 2))

    factor = dx / 3.0
    aw *= factor
    sw *= factor
    vol *= factor
    lcb = (mom_x * factor) / vol
    kb = (mom_z * factor) / vol
    lcf = (lcf_num * factor) / aw
    it_m4 = it_acc * factor

    il_acc = 0.0
    for i in range(n + 1):
        x = i * dx
        wt = 1.0 if (i == 0 or i == n) else (4.0 if i % 2 == 1 else 2.0)
        _, w, _, _ = submerged_section(x, draft_t)
        il_acc += wt * 2.0 * w * ((x - lcf) ** 2)
    il_m4 = il_acc * factor

    bm_t = it_m4 / vol
    bm_l = il_m4 / vol
    gm_t = kb + bm_t - kg_m
    gm_l = kb + bm_l - kg_m
    k33 = RHO_WATER * G * aw
    k44 = mass_kg * G * gm_t
    k55 = mass_kg * G * gm_l
    return {
        "mass_kg": mass_kg,
        "draft_mm": draft_t * 1000.0,
        "disp_l": vol * 1000.0,
        "lwl_m": x_max_wl - x_min_wl,
        "aw_m2": aw,
        "sw_m2": sw,
        "lcb_mm": lcb * 1000.0,
        "kb_mm": kb * 1000.0,
        "it_m4": it_m4,
        "il_m4": il_m4,
        "gm_t_m": gm_t,
        "gm_l_m": gm_l,
        "k33_n_m": k33,
        "k44_nm_rad": k44,
        "k55_nm_rad": k55,
    }


# ---------------------------------------------------------------------------
# 3. Wind Profile & Longitudinal Resistance (Al-Hodeidah Winter)
# ---------------------------------------------------------------------------
def wind_at_height(z_m: float, u10: float = U_10_WINTER) -> float:
    return u10 * math.log(z_m / Z0_ROUGH) / math.log(10.0 / Z0_ROUGH)


def resistance_winter(v_ground: float, lwl_m: float, sw_m2: float, w_head: float) -> dict:
    u_rel = v_ground + U_CURRENT
    w_rel = v_ground + w_head
    re = u_rel * lwl_m / NU_WATER
    fr = u_rel / math.sqrt(G * lwl_m)
    cf = 0.075 / ((math.log10(re) - 2.0) ** 2)
    r_f = 0.5 * RHO_WATER * (u_rel ** 2) * sw_m2 * cf
    r_vp = FORM_FACTOR_K * r_f
    r_v = r_f + r_vp
    rw_xs = [p[0] for p in RW_TABLE_MS_N]
    rw_ys = [p[1] for p in RW_TABLE_MS_N]
    r_w = interp1(v_ground, rw_xs, rw_ys)
    r_h = r_v + r_w
    r_a = 0.5 * RHO_AIR * (w_rel ** 2) * K_X_AERO
    r_total = r_h + r_a
    return {
        "v_ms": v_ground,
        "u_rel_ms": u_rel,
        "w_rel_ms": w_rel,
        "re": re,
        "fr": fr,
        "r_f": r_f,
        "r_vp": r_vp,
        "r_w": r_w,
        "r_h": r_h,
        "r_a": r_a,
        "r_total": r_total,
    }


# ---------------------------------------------------------------------------
# 4. Air Propulsion (Static + Advance Ratio Correction)
# ---------------------------------------------------------------------------
def prop_static(rpm: float) -> Tuple[float, float]:
    """Return (thrust_N, elec_power_W) per motor in static air."""
    rpms = [p[0] for p in PROP_STATIC_TABLE]
    ts = [p[1] for p in PROP_STATIC_TABLE]
    ps = [p[2] for p in PROP_STATIC_TABLE]
    if rpm < rpms[0]:
        scale = rpm / rpms[0]
        return ts[0] * (scale ** 2), ps[0] * (scale ** 3)
    return interp1(rpm, rpms, ts), interp1(rpm, rpms, ps)


def prop_in_flow(rpm: float, v_axial: float) -> Tuple[float, float, float]:
    """Return (thrust_N, elec_power_W, advance_ratio_J) per motor in axial flow v_axial [m/s]."""
    t0, p0 = prop_static(rpm)
    n_rps = rpm / 60.0
    if n_rps <= 1e-6:
        return 0.0, 0.0, 0.0
    j = max(0.0, v_axial / (n_rps * PROP_DIAM))
    js = [p[0] for p in APC_COEFF_TABLE]
    cts = [p[1] for p in APC_COEFF_TABLE]
    cps = [p[2] for p in APC_COEFF_TABLE]
    ft = interp1(j, js, cts) / cts[0]
    fp = interp1(j, js, cps) / cps[0]
    return t0 * ft, p0 * fp, j


def solve_rpm_for_total_thrust(target_total_n: float, v_axial: float) -> Tuple[float, float]:
    """Solve RPM for twin motors producing target_total_n in flow v_axial. Returns (rpm, total_power_W)."""
    target_per_motor = target_total_n / 2.0
    t_max, _, _ = prop_in_flow(MAX_RPM, v_axial)
    if target_per_motor > t_max:
        return -1.0, -1.0
    lo, hi = 100.0, MAX_RPM
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        tm, _, _ = prop_in_flow(mid, v_axial)
        if tm < target_per_motor:
            lo = mid
        else:
            hi = mid
    rpm = 0.5 * (lo + hi)
    _, pm, _ = prop_in_flow(rpm, v_axial)
    return rpm, 2.0 * pm


# ---------------------------------------------------------------------------
# Main Verification Runner
# ---------------------------------------------------------------------------
def main() -> int:
    print("=" * 72)
    print(" AUTONOMOUS AIRBOAT - ENGINEERING CALCULATIONS & VERIFICATION")
    print("=" * 72)

    # 1. Hull geometry
    geom = compute_hull_geometry()
    print("\n[1] Hull Geometry & Skin Mass (Both Pontoons)")
    print(f"    Geometric Volume : {geom['vol_both_l']:.2f} L   (Study ref: 104.64 L)")
    print(f"    Outer Skin Area  : {geom['skin_area_both_m2']:.4f} m^2 (Study ref: 2.1298 m^2)")
    print(f"    PVC Skin Mass    : {geom['skin_mass_both_kg']:.4f} kg  (Study ref: 2.6623 kg)")

    # 2. Hydrostatics
    h200 = solve_hydrostatics(M_LISTED, CG_LISTED[2])
    h15 = solve_hydrostatics(M_TARGET_MAX, 0.2394)
    print("\n[2] Static Hydrostatics (Al-Hodeidah Winter, rho = 1025.56 kg/m^3)")
    print(f"    200W ({M_LISTED:.4f} kg): T={h200['draft_mm']:.2f} mm (ref 44.50), LWL={h200['lwl_m']:.4f} m (ref 1.5115), "
          f"Sw={h200['sw_m2']:.4f} m^2 (ref 0.5589), GM_T={h200['gm_t_m']:.3f} m (ref 4.658), GM_L={h200['gm_l_m']:.3f} m (ref 5.134)")
    print(f"    15kg ({M_TARGET_MAX:.4f} kg): T={h15['draft_mm']:.2f} mm (ref 46.14), LWL={h15['lwl_m']:.4f} m (ref 1.5165), "
          f"GM_T={h15['gm_t_m']:.3f} m (ref 4.480)")
    print(f"    Stiffness (200W) : K33={h200['k33_n_m']:.2f} N/m, K44={h200['k44_nm_rad']:.2f} N*m/rad, K55={h200['k55_nm_rad']:.2f} N*m/rad")

    # 3. Wind & resistance
    k_wind = wind_at_height(Z_REF_BOAT, 1.0)
    w_030 = wind_at_height(Z_REF_BOAT, U_10_WINTER)
    print("\n[3] Al-Hodeidah Winter Wind Profile & Longitudinal Resistance")
    print(f"    K(0.30 m) = {k_wind:.6f} (ref 0.695424), U(0.30 m) = {w_030:.3f} m/s (ref 3.707 m/s)")
    print("    V_g [m/s] |  R_F [N] | R_VP [N] |  R_W [N] |  R_H [N] |  R_A [N] | R_tot [N] | T_max [N] |  SF")
    res_map = {}
    for v in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0]:
        r = resistance_winter(v, h200["lwl_m"], h200["sw_m2"], w_030)
        t_one_max, _, _ = prop_in_flow(MAX_RPM, r["w_rel_ms"])
        t_tot_max = 2.0 * t_one_max
        sf = t_tot_max / r["r_total"]
        res_map[v] = (r, t_tot_max, sf)
        print(f"    {v:9.1f} | {r['r_f']:8.2f} | {r['r_vp']:8.2f} | {r['r_w']:8.2f} | "
              f"{r['r_h']:8.2f} | {r['r_a']:8.2f} | {r['r_total']:9.2f} | {t_tot_max:9.2f} | {sf:4.2f}")

    # 4. Moments at max static thrust
    r20, t_max_20, sf_20 = res_map[2.0]
    t_static_max_one = PROP_STATIC_TABLE[-1][1]
    t_static_max_tot = 2.0 * t_static_max_one
    tau_z_max = t_static_max_one * YAW_LEVER
    tau_y_max = t_static_max_tot * PITCH_LEVER
    pitch_deg_est = math.degrees(tau_y_max / h200["k55_nm_rad"])
    print("\n[4] Air Propulsion Moments (T-Motor MN3510 360KV + P15x5 CF)")
    print(f"    Max Static Yaw Torque (1 motor @ 18.63 N, d/2=0.375 m) : {tau_z_max:.2f} N*m")
    print(f"    Max Static Pitch-Down Torque (37.27 N, dz={PITCH_LEVER:.4f} m) : {tau_y_max:.2f} N*m (~{pitch_deg_est:.2f} deg)")
    print(f"    At V=2.0 m/s winter: R_0={r20['r_total']:.2f} N, T_max={t_max_20:.2f} N, Margin=+{t_max_20-r20['r_total']:.2f} N, SF={sf_20:.2f}")

    # 5. Energy & 30 km Range — Pi 5 vs Jetson Nano 4GB ECO Sensitivity Matrix
    print("\n[5] 30 km Range Energy Matrix (Usable = 1132.20 Wh @ 85% of 1332 Wh)")
    print("    Note: Jetson Nano 4GB power & mass values are mode estimates [UNVERIFIED until measured].")
    compute_cases = [
        ("Pi 5 baseline (Study)", 12.0, 0.054),
        ("Jetson Nano 4GB (5W mode) [UNVERIFIED]", 5.0, 0.220),
        ("Jetson Nano 4GB (10W mode) [UNVERIFIED]", 10.0, 0.220),
        ("Jetson Nano 4GB (15W peak) [UNVERIFIED]", 15.0, 0.250),
    ]
    print(f"    {'Compute Option':40s} | {'V [m/s]':>7s} | {'t [h]':>5s} | {'P_tot [W]':>9s} | {'E_tot [Wh]':>10s} | {'Margin [Wh]':>11s} | {'Range [km]':>10s} | {'m_est [kg]':>10s}")
    for label, p_comp_w, m_comp_kg in compute_cases:
        p_elec_bat = NON_COMPUTE_W_FROM_BAT + (p_comp_w / REG_EFF)
        m_est = M_LISTED - 0.054 + m_comp_kg
        for v in [1.0, 1.5, 2.0]:
            r_v, _, _ = res_map[v]
            rpm_v, p_prop_w = solve_rpm_for_total_thrust(r_v["r_total"], r_v["w_rel_ms"])
            t_h = RANGE_TARGET_KM / (3.6 * v)
            p_tot = p_prop_w + p_elec_bat
            e_tot = p_tot * t_h
            margin_wh = USABLE_WH - e_tot
            range_km = RANGE_TARGET_KM * (USABLE_WH / e_tot)
            print(f"    {label:40s} | {v:7.1f} | {t_h:5.2f} | {p_tot:9.2f} | {e_tot:10.2f} | {margin_wh:+11.2f} | {range_km:10.2f} | {m_est:10.3f}")

    # 6. Built-in Verification Assertions against 86-page Study
    print("\n[6] Self-Check Assertions vs 86-Page Study")
    checks = [
        ("Geometric volume (~104.64 L)", geom["vol_both_l"], 104.64, 0.015),
        ("Skin area (~2.1298 m^2)", geom["skin_area_both_m2"], 2.1298, 0.015),
        ("Skin mass (~2.6623 kg)", geom["skin_mass_both_kg"], 2.6623, 0.015),
        ("Draft 200W (~44.50 mm)", h200["draft_mm"], 44.50, 0.02),
        ("LWL 200W (~1.5115 m)", h200["lwl_m"], 1.5115, 0.02),
        ("GM_T 200W (~4.658 m)", h200["gm_t_m"], 4.6584, 0.02),
        ("Wind K(0.30) (~0.695424)", k_wind, 0.695424, 0.005),
        ("Wind U(0.30) (~3.707 m/s)", w_030, 3.707, 0.005),
        ("Winter R_0 @ 2.0 m/s (~16.81 N)", r20["r_total"], 16.81, 0.02),
        ("Winter T_max @ 2.0 m/s (~29.38 N)", t_max_20, 29.38, 0.03),
        ("Thrust SF @ 2.0 m/s (~1.75)", sf_20, 1.75, 0.03),
    ]
    failed = 0
    for name, actual, expected, rel_tol in checks:
        rel_err = abs(actual - expected) / expected
        ok = rel_err <= rel_tol
        status = "PASS" if ok else "FAIL"
        if not ok:
            failed += 1
        print(f"    [{status}] {name:38s}: actual={actual:.4f}, expected={expected:.4f}, err={rel_err*100:.2f}% (tol {rel_tol*100:.1f}%)")

    print("-" * 72)
    if failed:
        print(f"RESULT: FAILED ({failed} check(s) exceeded tolerance)")
        return 1
    print(f"RESULT: ALL {len(checks)} CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
