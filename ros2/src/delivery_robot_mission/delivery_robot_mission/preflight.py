"""Fail-closed, read-only preflight for direct Mission Manager service clients.

We never synthesize TF, rewrite timestamps, publish motor commands or clear
collision zones. All timeouts are explicit and are not proof of physical safety.
"""
from __future__ import annotations
import math
import time


def evaluate_streams(now_mono, now_ros, streams, tf_ages, scan_tf_valid, mux_mode, *, require_idle_mux=True):
    """Pure policy that can be exercised without ROS or connected hardware.

    streams entries: topic -> (arrival_monotonic, header_stamp_ros).
    Time ages use the robot ROS clock; monotonic arrivals detect paused sensors.
    """
    issues = []
    windows = {'/scan': 0.85, '/odometry/filtered': 0.75}
    for topic, timeout in windows.items():
        receipt, stamp = streams.get(topic, (None, None))
        if receipt is None or not math.isfinite(receipt) or now_mono - receipt > timeout:
            issues.append(f'{topic}: no recent messages')
        elif stamp is None or not math.isfinite(stamp) or stamp <= 0:
            issues.append(f'{topic}: missing/invalid header stamp')
        elif not -0.20 <= now_ros - stamp <= timeout:
            issues.append(f'{topic}: header stamp out of sync ({now_ros-stamp:.2f}s)')
    for key, upper, future_tolerance in (
        ('map->odom', 1.50, 0.80),
        ('odom->base_link', 0.90, 0.20),
    ):
        age = tf_ages.get(key)
        if age is None or not math.isfinite(age) or not -future_tolerance <= age <= upper:
            issues.append(f'TF {key}: missing, stale or invalid timestamp')
    if not scan_tf_valid:
        issues.append('LiDAR: scan frame cannot transform to base_link at scan timestamp')
    if require_idle_mux and mux_mode not in ('STOP', 'MANUAL', 'NAV_IDLE'):
        issues.append(f'Command Mux: expected STOP/MANUAL/NAV_IDLE, observed {mux_mode or "UNKNOWN"}')
    return issues


class RobotPreflight:
    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String

        self.node = node
        self.Time = Time
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.streams = {}
        self.scan_frame = None
        self.scan_stamp = None
        self.mux_mode = None
        self.mux_at = None
        self.subs = [
            node.create_subscription(Odometry, '/odometry/filtered',
                                     lambda m: self._observe('/odometry/filtered', m),
                                     qos_profile_sensor_data),
            node.create_subscription(LaserScan, '/scan',
                                     lambda m: self._observe('/scan', m),
                                     qos_profile_sensor_data),
            node.create_subscription(String, '/delivery_robot/cmd_mux/state',
                                     self._on_mux, 10),
        ]

    def _observe(self, name, msg):
        stamp = msg.header.stamp
        self.streams[name] = (time.monotonic(), stamp.sec + stamp.nanosec * 1e-9)
        if name == '/scan':
            self.scan_frame = str(msg.header.frame_id).lstrip('/')
            self.scan_stamp = stamp

    def _on_mux(self, msg):
        self.mux_mode = msg.data
        self.mux_at = time.monotonic()

    def _tf_age(self, target, source, now_ros):
        try:
            t = self.tf.lookup_transform(target, source, self.Time())
            stamp = t.header.stamp
            secs = stamp.sec + stamp.nanosec * 1e-9
            return now_ros-secs if secs > 0 else None
        except Exception:
            return None

    def issues(self, *, require_idle_mux=True):
        now_mono = time.monotonic()
        now_ros = self.node.get_clock().now().nanoseconds * 1e-9
        tf_ages = {'map->odom': self._tf_age('map', 'odom', now_ros),
                   'odom->base_link': self._tf_age('odom', 'base_link', now_ros)}
        scan_valid = False
        if self.scan_frame and self.scan_stamp is not None:
            try:
                scan_valid = bool(self.tf.can_transform('base_link', self.scan_frame,
                    self.Time.from_msg(self.scan_stamp)))
            except Exception:
                scan_valid = False
        mux_mode = self.mux_mode if self.mux_at is not None and now_mono-self.mux_at <= 1.0 else None
        return evaluate_streams(now_mono, now_ros, self.streams,
                                tf_ages, scan_valid, mux_mode,
                                require_idle_mux=require_idle_mux)
