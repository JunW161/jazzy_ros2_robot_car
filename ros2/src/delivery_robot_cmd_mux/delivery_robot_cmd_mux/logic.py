from __future__ import annotations
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Velocity:
    linear_x: float = 0.0
    angular_z: float = 0.0


def clamp_velocity(value: Velocity, max_linear: float, max_angular: float) -> Velocity:
    values = (value.linear_x, value.angular_z, max_linear, max_angular)
    if not all(math.isfinite(v) for v in values):
        return Velocity()
    if max_linear <= 0 or max_angular <= 0:
        return Velocity()
    return Velocity(
        max(-max_linear, min(max_linear, float(value.linear_x))),
        max(-max_angular, min(max_angular, float(value.angular_z))),
    )


def select_velocity(mode: str, manual: Velocity, nav: Velocity,
                    manual_fresh: bool, nav_fresh: bool) -> Velocity:
    mode = mode.upper()
    if mode == 'MANUAL' and manual_fresh:
        return manual
    if mode == 'NAVIGATION' and nav_fresh:
        return nav
    return Velocity()


def clamp_wheel_rpm(value: Velocity, radius_m: float, track_m: float, max_wheel_rpm: float) -> Velocity:
    """Scale both components together to cap *each* wheel for v+omega commands.

    Saturating v and w separately cannot guarantee a differential drive wheel cap.
    Invalid geometry and NaN fail closed (zero command).
    """
    if not all(math.isfinite(k) for k in (value.linear_x, value.angular_z, radius_m, track_m, max_wheel_rpm)):
        return Velocity()
    if radius_m <= 0.0 or track_m <= 0.0 or max_wheel_rpm <= 0.0:
        return Velocity()
    rpm_factor = 60.0 / (2.0 * math.pi * radius_m)
    left = (value.linear_x - 0.5 * track_m * value.angular_z) * rpm_factor
    right = (value.linear_x + 0.5 * track_m * value.angular_z) * rpm_factor
    peak = max(abs(left), abs(right))
    if not math.isfinite(peak):
        return Velocity()
    if peak > max_wheel_rpm:
        scale = max_wheel_rpm / peak
        return Velocity(value.linear_x * scale, value.angular_z * scale)
    return value
