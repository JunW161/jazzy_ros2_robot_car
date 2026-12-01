"""Nav-only Twist correction. Downstream smoother, CM and Mux remain authoritative."""
import json
import time
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import rclpy
from rclpy.node import Node
from .logic import improve_arc


class CurveGuard(Node):
    def __init__(self):
        super().__init__('nav_curve_guard')
        defaults={'enabled':True,'wheel_radius_m':0.044,'track_width_m':0.195,
                  'min_inner_wheel_rpm':18.0,'max_wheel_rpm':49.0,
                  'max_linear_mps':0.18,'max_angular_radps':0.94,
                  'minimum_curve_linear_mps':0.06,'max_delta_linear_mps':0.055}
        for key,value in defaults.items():self.declare_parameter(key,value)
        self.params={key:self.get_parameter(key).value for key in defaults}
        self.pub=self.create_publisher(Twist,'/cmd_vel_nav_raw',10)
        self.diag=self.create_publisher(String,'/nav/curve_guard/status',10)
        self.sub=self.create_subscription(Twist,'/cmd_vel_nav_controller_raw',self.on_twist,10)
        self.last_status=0.0
        self.get_logger().info('Nav curve guard: only /cmd_vel_nav_controller_raw -> '
                               '/cmd_vel_nav_raw -> Smoother -> Collision Monitor -> Mux')

    def on_twist(self,msg):
        # Preserve all other Twist fields, including any explicit zero command.
        try:
            result=improve_arc(msg.linear.x,msg.angular.z,
                enabled=bool(self.get_parameter('enabled').value),
                radius=float(self.params['wheel_radius_m']),
                track=float(self.params['track_width_m']),
                min_inner_rpm=float(self.params['min_inner_wheel_rpm']),
                max_wheel_rpm=float(self.params['max_wheel_rpm']),
                max_linear=float(self.params['max_linear_mps']),
                max_angular=float(self.params['max_angular_radps']),
                min_curve_linear=float(self.params['minimum_curve_linear_mps']),
                max_delta_linear=float(self.params['max_delta_linear_mps']))
        except ValueError as exc:
            # Fail closed rather than forwarding invalid/NaN commands.
            self.get_logger().error('Unsafe curve command/config: '+str(exc))
            self.pub.publish(Twist())
            return
        out=Twist()
        out.linear=msg.linear
        out.angular=msg.angular
        out.linear.x=result.linear
        out.angular.z=result.angular
        self.pub.publish(out)
        now=time.monotonic()
        if now-self.last_status>=0.3:
            entry={'state':result.status,'left_rpm_before':round(result.left_before,2),
                   'right_rpm_before':round(result.right_before,2),
                   'left_rpm_after':round(result.left_after,2),
                   'right_rpm_after':round(result.right_after,2),
                   'linear_before':round(msg.linear.x,4),'linear_after':round(result.linear,4),
                   'angular':round(result.angular,4)}
            t=String();t.data=json.dumps(entry,ensure_ascii=False)
            self.diag.publish(t);self.last_status=now


def main(args=None):
    rclpy.init(args=args)
    node=CurveGuard()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':main()
