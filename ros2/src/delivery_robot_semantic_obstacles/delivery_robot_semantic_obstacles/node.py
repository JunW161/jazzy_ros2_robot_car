"""ROS node: classify `/scan` clusters using static `/map`; publish a dynamic
object-only 5cm keepout mask. Does not publish Twist or change any motor limit.

The original scan->costmap and Collision Monitor stay independently active.
"""
from __future__ import annotations
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import CostmapFilterInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .geometry import (classify_cluster,clusters_from_scan,mark_expanded_points,
                       transform_points,yaw_from_quaternion)

class SemanticObstacleNode(Node):
    def __init__(self):
        super().__init__('semantic_obstacle_node')
        self.declare_parameter('clearance_m',0.05)
        self.declare_parameter('map_wall_match_m',0.10)
        self.declare_parameter('min_wall_length_m',0.80)
        self.declare_parameter('max_scan_age_s',0.60)
        self.map=None;self.map_grid=None;self.last_scan_time=None
        self.previous_objects=[]
        self.last_mask=None
        self.last_mask_time=0.0
        self.tf_buffer=Buffer(cache_time=Duration(seconds=6.0))
        self.tf_listener=TransformListener(self.tf_buffer,self)
        latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.info_pub=self.create_publisher(CostmapFilterInfo,'/nav/semantic_filter_info',latched)
        self.mask_pub=self.create_publisher(OccupancyGrid,'/nav/semantic_keepout_mask',latched)
        self.diagnostic=self.create_publisher(String,'/nav/semantic_obstacles/status',10)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,latched)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_timer(0.5,self.tick)
        self.get_logger().info('Semantic object-only +5cm mask initialized; WALL requires map corroboration')

    def on_map(self,msg):
        if msg.info.width<=0 or msg.info.height<=0 or msg.info.resolution<=0 or len(msg.data)!=msg.info.width*msg.info.height:
            return
        p=msg.info.origin.position;q=msg.info.origin.orientation
        self.map=msg
        self.map_grid={'width':msg.info.width,'height':msg.info.height,
                       'resolution':msg.info.resolution,'origin':(p.x,p.y,yaw_from_quaternion(q)),
                       'data':list(msg.data)}
        self.publish_filter_info()
        self.publish_mask([])

    def publish_filter_info(self):
        if self.map is None:return
        info=CostmapFilterInfo()
        info.header.stamp=self.get_clock().now().to_msg()
        info.header.frame_id=self.map.header.frame_id or 'map'
        info.type=0  # KeepoutFilter
        info.filter_mask_topic='/nav/semantic_keepout_mask'
        info.base=0.0;info.multiplier=1.0
        # Publish ONCE per /map change: Jazzy KeepoutFilter resets its mask
        # subscription whenever another CostmapFilterInfo arrives.
        self.info_pub.publish(info)

    def publish_mask(self,points):
        if self.map is None:return
        out=OccupancyGrid()
        out.header.stamp=self.get_clock().now().to_msg()
        out.header.frame_id=self.map.header.frame_id or 'map' 
        out.info=self.map.info
        raw=[0]*(out.info.width*out.info.height)
        mark_expanded_points(raw,self.map_grid,points,float(self.get_parameter('clearance_m').value))
        if self.last_mask == raw:
            return
        # Global costmap 4 Hz, replanning 2 Hz; don't flood KeepoutFilter
        # with 6 Hz full-grid updates/warnings for tiny measurement jitter.
        now=time.monotonic()
        if now-self.last_mask_time<0.4 and self.last_mask is not None and any(raw):
            return
        out.data=raw
        self.mask_pub.publish(out)
        self.last_mask=list(raw)
        self.last_mask_time=now

    def on_scan(self,msg):
        if self.map_grid is None:return
        now=self.get_clock().now()
        age=(now.nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
        if not (-0.20<=age<=float(self.get_parameter('max_scan_age_s').value)):
            self.log_status('STALE_SCAN',0,0,0);return
        try:
            tf=self.tf_buffer.lookup_transform(self.map.header.frame_id or 'map', msg.header.frame_id,
                              rclpy.time.Time.from_msg(msg.header.stamp), timeout=Duration(seconds=0.1))
        except TransformException:
            self.log_status('TF_MISSING',0,0,0);return
        q=tf.transform.rotation;p=tf.transform.translation
        yaw=yaw_from_quaternion(q)
        raw=clusters_from_scan(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max)
        objects=[];wall_count=0;object_count=0;centers=[];moving_count=0
        track_time=time.monotonic()
        for segment in raw:
            xy=transform_points(segment.xy,p.x,p.y,yaw)
            cls=classify_cluster(xy,self.map_grid,
                 min_wall_len=float(self.get_parameter('min_wall_length_m').value),
                 wall_match_radius=float(self.get_parameter('map_wall_match_m').value))
            if cls=='WALL':wall_count+=1
            else:
                object_count+=1;objects.extend(xy)
                cx=sum(point[0] for point in xy)/len(xy)
                cy=sum(point[1] for point in xy)/len(xy)
                centers.append((cx,cy))
                # Moving objects are tracked in *map* coordinates to avoid
                # confusing the robot's own odometry with target motion.
                for px,py,pt in self.previous_objects:
                    dt=track_time-pt;distance=math.hypot(cx-px,cy-py)
                    if 0.05<dt<1.0 and 0.08<distance<0.45 and distance/dt>0.12:
                        moving_count+=1;break
        self.previous_objects=[(x,y,track_time) for x,y in centers]
        self.last_scan_time=track_time
        self.publish_mask(objects)
        self.log_status('OK',wall_count,object_count,len(objects),moving_count)

    def log_status(self,status,walls,objects,points,moving=0):
        msg=String()
        msg.data=json.dumps({'state':status,'walls':walls,'objects_or_unknown':objects,
                            'semantic_points':points,'moving_object_candidates':moving,'extra_clearance_m':float(self.get_parameter('clearance_m').value)})
        self.diagnostic.publish(msg)

    def tick(self):
        if self.map is None:return
        # Republish filter-info for late subscribers; if LiDAR stops, remove
        # stale semantic mask. The original /scan safety watchdog MUST stop motion.
        if self.last_scan_time is None or time.monotonic()-self.last_scan_time>0.8:
            self.publish_mask([])
            self.log_status('NO_FRESH_SCAN',0,0,0)

def main(args=None):
    rclpy.init(args=args);node=SemanticObstacleNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
