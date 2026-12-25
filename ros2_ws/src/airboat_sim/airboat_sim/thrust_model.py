"""Air-propeller thrust and aerodynamic drag (pure Python, SI units).

Assumptions (UNVERIFIED): ESC command is proportional to RPM; the advance-ratio
correction uses APC 15x5.5MR coefficients (the study's reference prop, not the
P15x5 actually fitted); reverse thrust equals forward thrust times REVERSE_FACTOR.
"""

from __future__ import annotations

import math

PROP_DIAM_M = 0.381
MAX_RPM = 6040.0
RHO_AIR = 1.18
AERO_KX_M2 = 0.185471
REVERSE_FACTOR = 1.0

STATIC = [(0.0, 0.0), (2600.0, 3.33), (3300.0, 5.69), (3800.0, 7.65), (4500.0, 11.57),
          (5300.0, 14.32), (5720.0, 16.67), (6040.0, 18.63)]
CT = [(0.0000, 0.0862), (0.0352, 0.0825), (0.0703, 0.0784), (0.1055, 0.0740),
      (0.1407, 0.0692), (0.1759, 0.0639), (0.2110, 0.0582), (0.2462, 0.0521),
      (0.2814, 0.0457), (0.3166, 0.0390), (0.3517, 0.0320), (0.3869, 0.0247)]


def interp(x: float, table) -> float:
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def thrust_n(command: float, v_axial_ms: float = 0.0) -> float:
    """Thrust of one motor [N] for command in [-1, 1] and axial airspeed [m/s]."""
    command = max(-1.0, min(1.0, command))
    rpm = abs(command) * MAX_RPM
    if rpm < 1.0:
        return 0.0
    sign = 1.0 if command > 0 else -1.0
    j = max(0.0, sign * v_axial_ms / (rpm / 60.0 * PROP_DIAM_M))
    t = interp(rpm, STATIC) * interp(j, CT) / CT[0][1]
    return t if sign > 0 else -t * REVERSE_FACTOR


def aero_drag_n(v_air_x_ms: float) -> float:
    """Longitudinal air drag [N], signed like the body-x airspeed."""
    return 0.5 * RHO_AIR * AERO_KX_M2 * v_air_x_ms * abs(v_air_x_ms)


def airspeed_body_x(u_body_ms: float, yaw_rad: float, wind_east_ms: float, wind_north_ms: float) -> float:
    """Body-x speed relative to the air (positive = air coming from the bow)."""
    return u_body_ms - (wind_east_ms * math.cos(yaw_rad) + wind_north_ms * math.sin(yaw_rad))
