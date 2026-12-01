"""Read-only visualization of *actual* Planner paths (not invented detours).
An unchanged path is reported as unchanged. RViz: Marker /nav/route_marker.
"""
import json,math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker


def path_changed(old,new):
    if min(len(old),len(new))<5:return bool(old!=new)
    if abs(len(old)-len(new))>max(5, int(.3*len(old))):return True
    return sum(math.hypot(old[round(f*(len(old)-1))][0]-new[round(f*(len(new)-1))][0],
                          old[round(f*(len(old)-1))][1]-new[round(f*(len(new)-1))][1])>=0.20
               for f in (.25,.5,.75))>=2

class PathObserver(Node):
    def __init__(self):
        super().__init__('nav_path_monitor')
        self.previous=[];self.version=0;self.messages=0
        self.status=self.create_publisher(String,'/nav/replan/status',10)
        self.route=self.create_publisher(Path,'/nav/visible_detour_path',10)
        self.marker=self.create_publisher(Marker,'/nav/route_marker',10)
        self.create_subscription(Path,'/plan',self.cb,10)
        self.create_subscription(Path,'/received_global_plan',self.cb,10)
        self.get_logger().info('Watching actual Nav2 /plan for geometric change; never sending motion')

    def cb(self,msg):
        if msg.header.frame_id!='map' or len(msg.poses)<2:return
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        if any(not(math.isfinite(x) and math.isfinite(y)) for x,y in points):return
        distinct=bool(self.previous) and path_changed(self.previous,points)
        if distinct or self.version==0:self.version+=1
        self.messages+=1
        self.previous=points
        status=String()
        status.data=json.dumps({'path_version':self.version,'messages':self.messages,
          'different_geometry':distinct,'waypoints':len(points),
          'length_m':round(sum(math.hypot(x2-x1,y2-y1) for (x1,y1),(x2,y2) in zip(points,points[1:])),3)})
        self.status.publish(status)
        self.route.publish(msg)
        marker=Marker();marker.header=msg.header;marker.ns='nav_verified_route';marker.id=0
        marker.type=Marker.LINE_STRIP;marker.action=Marker.ADD
        marker.pose.orientation.w=1.0
        marker.scale.x=0.035
        marker.color.r=0.02;marker.color.g=0.75;marker.color.b=0.93;marker.color.a=0.95
        marker.lifetime.sec=6
        marker.points=[p.pose.position for p in msg.poses]
        self.marker.publish(marker)
        if distinct:self.get_logger().info(f'Nav2 changed route geometry; version={self.version}')

def main():
    rclpy.init();n=PathObserver()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
