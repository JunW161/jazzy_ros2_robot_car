from __future__ import annotations
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .logic import Velocity, clamp_velocity, clamp_wheel_rpm, select_velocity


class CommandMux(Node):
    def __init__(self):
        super().__init__('delivery_robot_cmd_mux')
        self.declare_parameter('manual_topic', '/cmd_vel_manual')
        self.declare_parameter('nav_topic', '/cmd_vel_nav')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('manual_timeout', 0.35)
        self.declare_parameter('nav_timeout', 0.35)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('max_linear', 0.20)
        self.declare_parameter('max_angular', 0.94)
        self.declare_parameter('wheel_radius_m', 0.044)
        self.declare_parameter('wheel_track_m', 0.195)
        self.declare_parameter('max_wheel_rpm', 49.0)
        # MANUAL/MAPPING-only caps. Navigation continues using max_linear,
        # max_angular and max_wheel_rpm above, without any change.
        # With R=44mm and track=195mm, 40 wheel RPM is 0.1843m/s
        # straight or 1.8903rad/s in-place.
        self.declare_parameter('manual_max_linear', 0.18430676901060117)
        self.declare_parameter('manual_max_angular', 1.8903258360061657)
        self.declare_parameter('manual_max_wheel_rpm', 40.0)
        self.declare_parameter('initial_mode', 'STOP')

        self.manual_timeout = float(self.get_parameter('manual_timeout').value)
        self.nav_timeout = float(self.get_parameter('nav_timeout').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.wheel_radius_m = float(self.get_parameter('wheel_radius_m').value)
        self.wheel_track_m = float(self.get_parameter('wheel_track_m').value)
        # Deliberate upper bound: even a mistaken launch parameter cannot exceed 50 RPM.
        self.max_wheel_rpm = min(49.0, float(self.get_parameter('max_wheel_rpm').value))
        # Hard ceilings prevent a launch typo from lifting MANUAL above 40RPM.
        # The existing navigation settings and their execution path are intact.
        self.manual_max_linear = min(0.18430676901060117,
                                     float(self.get_parameter('manual_max_linear').value))
        self.manual_max_angular = min(1.8903258360061657,
                                      float(self.get_parameter('manual_max_angular').value))
        self.manual_max_wheel_rpm = min(40.0, self.max_wheel_rpm,
                                        float(self.get_parameter('manual_max_wheel_rpm').value))
        self.mode = str(self.get_parameter('initial_mode').value).upper()
        if self.mode not in ('STOP', 'MANUAL', 'NAVIGATION', 'NAV_IDLE'):
            self.mode = 'STOP'

        self.lock = threading.RLock()
        self.manual = Velocity(); self.nav = Velocity()
        self.manual_at = 0.0; self.nav_at = 0.0
        manual_topic = str(self.get_parameter('manual_topic').value)
        nav_topic = str(self.get_parameter('nav_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)
        self.out = self.create_publisher(Twist, out_topic, 10)
        self.state_pub = self.create_publisher(String, '/delivery_robot/cmd_mux/state', 10)
        self.create_subscription(Twist, manual_topic, self._manual, 10)
        self.create_subscription(Twist, nav_topic, self._nav, 10)
        self.create_service(SetBool, '/delivery_robot/cmd_mux/set_navigation', self._set_navigation)
        self.create_service(Trigger, '/delivery_robot/cmd_mux/stop', self._stop)
        self.create_service(Trigger, '/delivery_robot/cmd_mux/navigation_idle', self._navigation_idle)
        self.create_service(Trigger, '/delivery_robot/cmd_mux/set_manual', self._manual_mode)
        rate = max(5.0, float(self.get_parameter('publish_rate').value))
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'Command mux started in {self.mode} mode; output={out_topic}')

    def _velocity(self, msg: Twist) -> Velocity:
        limited = clamp_velocity(Velocity(msg.linear.x, msg.angular.z), self.max_linear, self.max_angular)
        return clamp_wheel_rpm(limited, self.wheel_radius_m, self.wheel_track_m, self.max_wheel_rpm)

    def _manual_velocity(self, msg: Twist) -> Velocity:
        # Only manual commands use this larger, separate envelope. Wheel RPM
        # limiting scales v and w together and still fails closed on NaN/Inf.
        limited = clamp_velocity(Velocity(msg.linear.x, msg.angular.z),
                                 self.manual_max_linear, self.manual_max_angular)
        return clamp_wheel_rpm(limited, self.wheel_radius_m, self.wheel_track_m,
                               self.manual_max_wheel_rpm)

    def _manual(self, msg: Twist):
        with self.lock:
            self.manual = self._manual_velocity(msg); self.manual_at = time.monotonic()

    def _nav(self, msg: Twist):
        with self.lock:
            self.nav = self._velocity(msg); self.nav_at = time.monotonic()

    def _change(self, mode: str):
        with self.lock:
            self.mode = mode
            self.manual_at = 0.0; self.nav_at = 0.0
        self._publish_zero()
        self.get_logger().warn(f'Command authority -> {mode}')

    def _set_navigation(self, req, resp):
        self._change('NAVIGATION' if req.data else 'MANUAL')
        resp.success = True; resp.message = f'Mode is {self.mode}'
        return resp

    def _navigation_idle(self, _req, resp):
        """End an automatic navigation leg without issuing operator STOP.

        Atomic mode swap invalidates any nonzero Nav2 Twist still queued for the
        previous goal, and immediately publishes Twist(0). Future Nav2 Twists
        cannot move the robot until a new explicitly authorized goal re-arms
        NAVIGATION via set_navigation. Preserve operator STOP and MANUAL modes.
        """
        with self.lock:
            mode = self.mode
            if mode in ('NAVIGATION', 'NAV_IDLE'):
                self.mode = 'NAV_IDLE'
                self.nav = Velocity()
                self.nav_at = 0.0
                self.manual_at = 0.0
            elif mode not in ('STOP', 'MANUAL'):
                resp.success = False
                resp.message = 'Unrecognized Mux state; idle refused'
                return resp
        self._publish_zero()
        resp.success = True
        resp.message = ('NAV_IDLE: zero velocity; awaiting new goal' if mode in
                        ('NAVIGATION', 'NAV_IDLE') else
                        f'{mode} operator authority preserved; no automatic re-arm')
        return resp

    def _stop(self, _req, resp):
        self._change('STOP'); resp.success = True; resp.message = 'STOP active'
        return resp

    def _manual_mode(self, _req, resp):
        self._change('MANUAL'); resp.success = True; resp.message = 'MANUAL active'
        return resp

    def _publish_zero(self):
        # Avoid publishing on a destroyed ROS context during Ctrl+C/shutdown.
        try:
            if rclpy.ok(context=self.context):
                self.out.publish(Twist())
                return True
        except Exception:
            pass
        return False

    def _tick(self):
        now = time.monotonic()
        with self.lock:
            selected = select_velocity(
                self.mode, self.manual, self.nav,
                now - self.manual_at <= self.manual_timeout,
                now - self.nav_at <= self.nav_timeout,
            )
            mode = self.mode
        msg = Twist(); msg.linear.x = selected.linear_x; msg.angular.z = selected.angular_z
        self.out.publish(msg)
        state = String(); state.data = mode; self.state_pub.publish(state)

    def destroy_node(self):
        for _ in range(5):
            if not self._publish_zero():
                break
        return super().destroy_node()


def main():
    rclpy.init()
    node = CommandMux()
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
