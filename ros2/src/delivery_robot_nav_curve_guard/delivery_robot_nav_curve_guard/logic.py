"""Curvature-preserving, navigation-only wheel RPM limiter.

Never enlarge an RPP turn by changing v and omega independently.
Drive/Collision Monitor and firmware remain the final safety authorities.
"""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class CurveResult:
    linear: float
    angular: float
    left_before: float
    right_before: float
    left_after: float
    right_after: float
    status: str


def wheel_rpm(linear, angular, radius=0.044, track=0.195):
    f = 60.0 / (2.0 * math.pi * radius)
    return (f * (linear - 0.5 * track * angular),
            f * (linear + 0.5 * track * angular))


def improve_arc(linear, angular, *, enabled=True, radius=0.044, track=0.195,
                min_inner_rpm=18.0, max_wheel_rpm=49.0,
                max_linear=0.18, max_angular=0.94,
                min_curve_linear=0.06, max_delta_linear=0.045):
    # Preserve the public signature and launch-file parameters of V5.19.2.
    values = (linear, angular, radius, track, min_inner_rpm,
              max_wheel_rpm, max_linear, max_angular,
              min_curve_linear, max_delta_linear)
    if not all(math.isfinite(x) for x in values) or min(radius,track,max_wheel_rpm,max_linear,max_angular)<=0:
        raise ValueError('invalid/non-finite drive-kinematics input')
    if min_inner_rpm < 0 or min_inner_rpm >= max_wheel_rpm or max_delta_linear<0:
        raise ValueError('invalid drive-kinematics limits')
    left,right=wheel_rpm(linear,angular,radius,track)
    def result(v,w,state):
        l,r=wheel_rpm(v,w,radius,track)
        return CurveResult(v,w,left,right,l,r,state)
    if not enabled:
        return result(linear,angular,'DISABLED')
    # No distortion of STOP, spin, reverse, straight or commands beyond Nav caps.
    if not (min_curve_linear <= linear <= max_linear+1e-8 and
            0.10 <= abs(angular) <= max_angular+1e-8):
        return result(linear,angular,'PASS_SPIN_STOP_REVERSE_OR_STRAIGHT')
    peak=max(abs(left),abs(right))
    if peak <= max_wheel_rpm + 1e-8:
        status='ALREADY_DRIVEABLE' if min(abs(left),abs(right))>=min_inner_rpm else 'INNER_RPM_LOW_PATH_PRESERVED'
        return result(linear,angular,status)
    # Scale BOTH components by exactly the same factor, preserving curvature
    # R=v/omega. A lower minimum wheel rpm cannot be imposed here without
    # changing the path; leave the issue to wheel PID and report diagnostics.
    scale=max_wheel_rpm/peak
    if not 0 < scale < 1:
        raise ValueError('invalid wheel scaling')
    return result(linear*scale,angular*scale,'WHEEL_RPM_CAPPED_CURVATURE_PRESERVED')
