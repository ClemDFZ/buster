"""Small, dependency-free helpers shared by the Isaac bridge and tests."""
from __future__ import annotations

import math
from typing import Iterable


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def mecanum_wheel_speeds(vx: float, vy: float, wz: float, wheel_radius: float = 0.0485,
                         half_length: float = 0.21, half_width: float = 0.21) -> tuple[float, ...]:
    """Return FL, FR, RL, RR angular speeds for the Tank convention."""
    k = half_length + half_width
    return ((vx - vy - k * wz) / wheel_radius,
            (vx + vy + k * wz) / wheel_radius,
            (vx + vy - k * wz) / wheel_radius,
            (vx - vy + k * wz) / wheel_radius)


def limited_tilt(value: float) -> float:
    """Clamp tilt to the URDF limits (-30..45 degrees)."""
    return clamp(value, math.radians(-30.0), math.radians(45.0))


def finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def integrate_planar(x: float, y: float, yaw: float, vx: float, vy: float, wz: float,
                     dt: float) -> tuple[float, float, float]:
    """Integrate a body-frame planar twist. Returns (x, y, yaw)."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (
        x + (c * vx - s * vy) * dt,
        y + (s * vx + c * vy) * dt,
        yaw + wz * dt,
    )


def slipped_body_velocity(vx: float, vy: float, wz: float, slip: float, noise_std: float,
                          rng) -> tuple[float, float, float]:
    """Scale the true body twist by (1 - slip) and add gaussian noise."""
    scale = 1.0 - slip
    return (
        scale * vx + rng.gauss(0.0, noise_std),
        scale * vy + rng.gauss(0.0, noise_std),
        scale * wz + rng.gauss(0.0, noise_std),
    )


def quat_xyzw_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def pose_error(gt_xyyaw: tuple[float, float, float],
               est_xyyaw: tuple[float, float, float]) -> tuple[float, float, float, float]:
    """GT minus estimate: (dx, dy, dyaw, distance). Same sign as /odom_gt_error."""
    dx = gt_xyyaw[0] - est_xyyaw[0]
    dy = gt_xyyaw[1] - est_xyyaw[1]
    dyaw = math.atan2(math.sin(gt_xyyaw[2] - est_xyyaw[2]), math.cos(gt_xyyaw[2] - est_xyyaw[2]))
    return dx, dy, dyaw, math.hypot(dx, dy)
