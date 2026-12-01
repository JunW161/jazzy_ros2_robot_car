#!/usr/bin/env python3
"""Read-only ROS2 Jazzy localization health monitor for the live delivery robot.

No motor publishers, no TF broadcaster, no parameter changes and no goal actions.
Its purpose is to identify WHICH upstream stream prevents AMCL from refreshing
map->odom; it never replaces or re-stamps missing sensor data.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformListener, TransformException


@dataclass
class Sample:
    receive_monotonic: float = 0.0
    stamp: float = 0.0
    count: int = 0
    gap_max: float = 0.0
    invalid_layout: bool = False


def classify(ages: dict[str, float | None], receptions: dict[str, float | None], tf: dict[str, float | None]):
    """Pure root-cause hints; safe and host-testable (not a fault reset)."""
    def missing(name, timeout):
        r = receptions.get(name)
        a = ages.get(name)
        return r is None or r > timeout or a is None or not -0.15 <= a <= timeout

    reasons = []
    if missing('/odom', 0.70):
        if missing('/robot/wheel_debug', 1.20) and missing('/imu/data_raw', 0.90):
            reasons.append('MCU/Agent/Wi-Fi: /odom, wheel_debug and IMU are all stale; check micro-ROS session and power')
        elif receptions.get('/odom') is not None and receptions['/odom'] < 0.70 and (
                ages.get('/odom') is None or ages['/odom'] > 0.70 or ages['/odom'] < -0.15):
            reasons.append('MCU CLOCK: /odom arrives but header timestamp differs from Ubuntu; check Agent epoch sync')
        else:
            reasons.append('RAW ODOM: /odom missing/stale despite other MCU data; inspect RELIABLE publish and Agent')
    elif missing('/odometry/filtered', 0.75):
        reasons.append('EKF: /odom is fresh but /odometry/filtered is stale; inspect EKF input/diagnostics')
    elif tf.get('odom->base_link') is None or tf['odom->base_link'] > 0.90:
        reasons.append('EKF TF: filtered odom fresh but odom->base_link TF missing/stale; check sole TF owner')

    if missing('/scan', 0.85):
        reasons.append('LIDAR: /scan missing/stale or wrong header timestamp; AMCL cannot republish map->odom')
    if tf.get('map->odom') is None or tf['map->odom'] > 1.50:
        if not missing('/scan', 0.85) and not missing('/odometry/filtered', 0.75):
            reasons.append('AMCL: scan and EKF fresh, but map->odom stale; check initial pose, /amcl lifecycle and scan->odom TF at scan timestamp')
        else:
            reasons.append('MAP TF: map->odom stale; correct upstream /scan, /odom and EKF before changing AMCL tolerances')
    return reasons


class LocalizationHealth(Node):
    TOPICS = {
        '/odom': Odometry,
        '/odometry/filtered': Odometry,
        '/scan': LaserScan,
        '/imu/data_raw': Imu,
        '/robot/wheel_debug': Float32MultiArray,
    }

    def __init__(self):
        super().__init__('localization_health_v6')
        self.samples = {name: Sample() for name in self.TOPICS}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.started = time.monotonic()
        self.last_warn = 0.0
        self.last_ok = 0.0
        self.subs = []
        for name, typ in self.TOPICS.items():
            self.subs.append(self.create_subscription(
                typ, name, lambda msg, n=name: self.on_message(n, msg),
                qos_profile_sensor_data))
        self.create_timer(1.0, self.check)
        self.get_logger().info('V6 read-only localization health monitor started; no TF or motor commands')

    def on_message(self, name, msg):
        s = self.samples[name]
        now = time.monotonic()
        if s.count:
            s.gap_max = max(s.gap_max, now - s.receive_monotonic)
        s.receive_monotonic = now
        s.count += 1
        if name == '/robot/wheel_debug':
            s.invalid_layout = len(msg.data) != 10
        else:
            h = msg.header.stamp
            s.stamp = h.sec + h.nanosec * 1e-9

    def tf_age(self, target, source, ros_now):
        try:
            t = self.buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return ros_now - stamp if math.isfinite(stamp) and stamp > 1e9 else None

    def check(self):
        now_m = time.monotonic()
        if now_m - self.started < 12.0:
            return  # allow AMCL initial pose, TF buffer and transports to start
        now_ros = self.get_clock().now().nanoseconds / 1e9
        ages, receptions = {}, {}
        for name, s in self.samples.items():
            receptions[name] = (now_m - s.receive_monotonic) if s.count else None
            if name != '/robot/wheel_debug':
                ages[name] = now_ros - s.stamp if s.stamp > 1e9 else None
            else:
                ages[name] = receptions[name]
        frames = {
            'odom->base_link': self.tf_age('odom', 'base_link', now_ros),
            'map->odom': self.tf_age('map', 'odom', now_ros),
        }
        issues = classify(ages, receptions, frames)
        if self.samples['/robot/wheel_debug'].invalid_layout:
            issues.append('WHEEL: /robot/wheel_debug must have exactly 10 fields')
        if issues and now_m - self.last_warn >= 3.0:
            self.last_warn = now_m
            short = ', '.join(
                f'{k}={"none" if v is None else f"{v:.2f}s"}' for k, v in (
                    ('odom_age', ages.get('/odom')),
                    ('ekf_age', ages.get('/odometry/filtered')),
                    ('scan_age', ages.get('/scan')),
                    ('tf_odom_age', frames['odom->base_link']),
                    ('tf_map_age', frames['map->odom']),
                ))
            self.get_logger().warning('LOCALIZATION_STALE %s; %s', short, '; '.join(issues))
        elif not issues and now_m - self.last_ok > 30.0:
            self.last_ok = now_m
            self.get_logger().info('LOCALIZATION_OK /odom, EKF, LiDAR, TF timestamps fresh')


def main():
    rclpy.init()
    node = LocalizationHealth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
