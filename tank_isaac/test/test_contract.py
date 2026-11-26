import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from tank_isaac.contract import (
    finite,
    integrate_planar,
    limited_tilt,
    mecanum_wheel_speeds,
    pose_error,
    slipped_body_velocity,
)


def test_mecanum_zero_and_limits():
    assert mecanum_wheel_speeds(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 0.0)
    assert finite(mecanum_wheel_speeds(0.3, -0.3, 0.6))
    assert limited_tilt(-10.0) == math.radians(-30.0)


def test_wheel_odometry_slips_and_drifts_from_truth():
    x, y, yaw = integrate_planar(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.5)
    assert abs(x - 0.5) < 1e-9 and abs(y) < 1e-9
    x, y, yaw = integrate_planar(0.0, 0.0, math.pi / 2.0, 1.0, 0.0, 0.0, 1.0)
    assert abs(x) < 1e-9 and abs(y - 1.0) < 1e-9
    rng = random.Random(1)
    vx, vy, wz = slipped_body_velocity(1.0, 0.0, 0.0, 0.25, 0.0, rng)
    assert abs(vx - 0.75) < 1e-9 and vy == 0.0 and wz == 0.0
    dx, dy, dyaw, dist = pose_error((1.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert (dx, dy, dyaw, dist) == (1.0, 0.0, 0.0, 1.0)
