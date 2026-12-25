"""Bearing and range from a detection box (flat water) and LiDAR fusion.

Body frame FLU. roll/pitch are the CAMERA attitude in the level frame
(pitch positive = nose down). The ZR10 is gimbal-stabilised, so use the gimbal
attitude when available, not the hull IMU.
"""

import math

# camera mount 0.43175 m above pontoon bottom minus 0.0445 m static draft
CAMERA_HEIGHT_M = 0.43175 - 0.0445
HFOV_DEG = 71.5


def focal_px(width: int, hfov_deg: float = HFOV_DEG) -> float:
    return width / 2 / math.tan(math.radians(hfov_deg) / 2)


def ray_level(u, v, width, height, roll=0.0, pitch=0.0, yaw=0.0, hfov_deg=HFOV_DEG):
    """Unit-forward ray of pixel (u, v) in the level frame aligned with the hull."""
    f = focal_px(width, hfov_deg)
    x, y, z = 1.0, -(u - width / 2) / f, -(v - height / 2) / f
    y, z = math.cos(roll) * y - math.sin(roll) * z, math.sin(roll) * y + math.cos(roll) * z
    x, z = math.cos(pitch) * x + math.sin(pitch) * z, -math.sin(pitch) * x + math.cos(pitch) * z
    x, y = math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y
    return x, y, z


def locate(box, width, height, roll=0.0, pitch=0.0, yaw=0.0, camera_height=CAMERA_HEIGHT_M,
           max_range=100.0):
    """box = (x1, y1, x2, y2). Return (bearing_rad, range_m or None, object_width_m or None)."""
    u, v = (box[0] + box[2]) / 2, box[3]
    x, y, z = ray_level(u, v, width, height, roll, pitch, yaw)
    bearing = math.atan2(y, x)
    if z >= -1e-6:
        return bearing, None, None          # at or above the horizon
    t = camera_height / -z
    rng = t * math.hypot(x, y)
    if rng > max_range:
        return bearing, None, None
    return bearing, rng, (box[2] - box[0]) * t / focal_px(width)


def fuse_lidar(bearing, scan_ranges, angle_min, angle_increment, window=math.radians(2.0),
               range_min=0.6, range_max=25.0):
    """Nearest valid LiDAR return within +/- window of the camera bearing, or None."""
    hits = [r for i, r in enumerate(scan_ranges)
            if range_min <= r <= range_max
            and abs(math.atan2(math.sin(angle_min + i * angle_increment - bearing),
                               math.cos(angle_min + i * angle_increment - bearing))) <= window]
    return min(hits) if hits else None
