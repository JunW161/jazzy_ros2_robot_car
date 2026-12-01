#pragma once
#include <chrono>
#include <algorithm>
#include <cmath>
#include <vector>
#include <utility>
#include <memory>
#include <string>
#include <limits>
#include <optional>
#include <future>
#include <deque>
#include <queue>
#include <functional>
#include <cstdint>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "corridor502_core.hpp"
namespace nav502 {
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
using Path=nav_msgs::msg::Path;
using Goal=geometry_msgs::msg::PoseStamped;
using Status=BT::NodeStatus;
inline Pose pose2(const geometry_msgs::msg::Pose&p){return {p.position.x,p.position.y,tf2::getYaw(p.orientation)};}
inline bool still(const geometry_msgs::msg::Twist&t){return std::isfinite(t.linear.x)&&std::isfinite(t.linear.y)&&std::isfinite(t.angular.z)&&std::hypot(t.linear.x,t.linear.y)<=.01&&std::abs(t.angular.z)<=.03;}
struct Context {
 rclcpp::Node::SharedPtr node;std::shared_ptr<tf2_ros::Buffer> tf;
 rclcpp::CallbackGroup::SharedPtr group;rclcpp::executors::SingleThreadedExecutor exec;
 rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub;
 rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub,map_sub;
 rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
 rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub,demand_sub,cm_output_sub;
 rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr cm_sub;
 geometry_msgs::msg::Twist demand,cm_output;
 Clock::time_point demand_at{},cm_output_at{};
 MotionBlockGate motion_gate;
 uint8_t cm_action=0;std::string cm_polygon;
 bool blocked_event=false;
 // Monitor publishes state changes, not a periodic heartbeat. Only use a
 // STOP/APPROACH state together with fresh nonzero input and measured standstill.
 bool actual_stop_event(){
   using CM=nav2_msgs::msg::CollisionMonitorState;
   const auto now=Clock::now();
   const bool action=(cm_action==CM::STOP||cm_action==CM::APPROACH)&&!cm_polygon.empty();
   const bool requested=demand_at!=Clock::time_point{}&&now-demand_at<=300ms&&
     std::isfinite(demand.linear.x)&&std::isfinite(demand.linear.y)&&std::isfinite(demand.angular.z)&&!still(demand);
   const bool output_zero=cm_output_at!=Clock::time_point{}&&now-cm_output_at<=300ms&&still(cm_output);
   if(!motion_gate.update(action,requested,output_zero,stopped(),
       std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()))return false;
   blocked_event=true;report("CONFIRMED_LOCAL_MOTION_BLOCK "+cm_polygon);return true;
 }
 // A one-time local probe is ONLY used after a controller failure or stop.
 // No committed-path geometry, no route prediction, no continuous replan.
 bool local_obstruction(){
   Block b;bool clear=scene.segment(robot,advance(robot,.15),0.16,false,&b);
   return !clear&&(std::string_view(b.reason)=="SCAN"||std::string_view(b.reason)=="GRID_LETHAL");
 }
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
 rclcpp::Publisher<Path>::SharedPtr route_pub;
 sensor_msgs::msg::LaserScan::ConstSharedPtr scan,processed;
 struct PendingScan {sensor_msgs::msg::LaserScan::ConstSharedPtr msg;Clock::time_point received;};
 std::deque<PendingScan> pending_scans;
 Clock::time_point processed_at{};
 uint64_t processed_count=0;
 static constexpr auto SCAN_SYNC_LIMIT=400ms;
 static constexpr double SCAN_SYNC_AGE=.40;
 nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
 nav_msgs::msg::Odometry::ConstSharedPtr odom;
 geometry_msgs::msg::Twist cmd;
 Clock::time_point scan_at{},grid_at{},odom_at{},cmd_at{},last_status{},last_route{};
 Scene scene;Pose robot,odom_robot;Goal goal;Path committed;
 bool remote_reject=false,near_reject=false;
 bool active=false,data_fault=false,plan_failed=false,obstacle=false,prefer_mppi=false,backup_tried=false,side_tried=false,initial_done=false;
 unsigned recovery_episodes=0;double reverse_total=0.0,forward_total=0.0;
 bool pending_escape=false;std::string pending_escape_direction;Pose pending_escape_odom;
 bool native_current_valid=false,retaining_prefix=false,backup_completed=false,prefix_hold=false;
 struct Rejection {std::vector<Pose> poses;Pose robot;uint64_t scan_id;nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;};
 std::deque<Rejection> rejected; unsigned no_motion_retries=0; Clock::time_point next_warning_plan{};
 double old_yaw=0,side_angle=0;Pose maneuver_start;
 std::string base="base_link",last_message;
 Context(const BT::NodeConfiguration&cfg){
   node=cfg.blackboard->get<rclcpp::Node::SharedPtr>("node");tf=cfg.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
   node->get_parameter_or<std::string>("robot_base_frame",base,"base_link");
   group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
   exec.add_callback_group(group,node->get_node_base_interface());
   // The original V4.7 ChooseDetourVia uses the client node default group.
   // Native IsPathValid used to spin that group; retain it when replacing the service node.
   auto default_group=node->get_node_base_interface()->get_default_callback_group();
   if(!default_group->get_associated_with_executor_atomic().load())
     exec.add_callback_group(default_group,node->get_node_base_interface());
   rclcpp::SubscriptionOptions opts;opts.callback_group=group;
   scan_sub=node->create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS().keep_last(1),[this](sensor_msgs::msg::LaserScan::ConstSharedPtr m){scan=m;scan_at=Clock::now();pending_scans.push_back({m,scan_at});while(pending_scans.size()>8)pending_scans.pop_front();},opts);
   grid_sub=node->create_subscription<nav_msgs::msg::OccupancyGrid>("/global_costmap/costmap",rclcpp::QoS(1).reliable(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){grid=m;grid_at=Clock::now();scene.grid={int(m->info.width),int(m->info.height),m->info.resolution,pose2(m->info.origin),m->data};},opts);
   map_sub=node->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).reliable().transient_local(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){
     if(m->header.frame_id=="map")scene.static_map={int(m->info.width),int(m->info.height),m->info.resolution,pose2(m->info.origin),m->data};else scene.static_map=Grid{};
   },opts);
   odom_sub=node->create_subscription<nav_msgs::msg::Odometry>("/odometry/filtered",rclcpp::SensorDataQoS().keep_last(1),[this](nav_msgs::msg::Odometry::ConstSharedPtr m){odom=m;odom_at=Clock::now();},opts);
   cmd_sub=node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",rclcpp::QoS(1).best_effort(),[this](geometry_msgs::msg::Twist::ConstSharedPtr m){cmd=*m;cmd_at=Clock::now();},opts);
   demand_sub=node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_smoothed",rclcpp::QoS(1).best_effort(),[this](geometry_msgs::msg::Twist::ConstSharedPtr m){demand=*m;demand_at=Clock::now();},opts);
   cm_output_sub=node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_nav",rclcpp::QoS(1).best_effort(),[this](geometry_msgs::msg::Twist::ConstSharedPtr m){cm_output=*m;cm_output_at=Clock::now();},opts);
   cm_sub=node->create_subscription<nav2_msgs::msg::CollisionMonitorState>("/collision_monitor_state",rclcpp::QoS(10).best_effort(),[this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr m){cm_action=m->action_type;cm_polygon=m->polygon_name;if(cm_action!=nav2_msgs::msg::CollisionMonitorState::STOP&&cm_action!=nav2_msgs::msg::CollisionMonitorState::APPROACH)motion_gate.reset();},opts);
   status=node->create_publisher<std_msgs::msg::String>("/nav/v502/status",10);
   route_pub=node->create_publisher<Path>("/nav/v502/committed_path",rclcpp::QoS(1).reliable());
 }
 void report(const std::string&s){auto n=Clock::now();if(s==last_message&&n-last_status<1s)return;last_message=s;last_status=n;std_msgs::msg::String m;m.data=s;status->publish(m);RCLCPP_INFO(node->get_logger(),"V5191 %s",s.c_str());}
 bool fresh(const builtin_interfaces::msg::Time&t,double max){if(t.sec==0&&t.nanosec==0)return false;double age=(node->now()-rclcpp::Time(t,node->get_clock()->get_clock_type())).seconds();return std::isfinite(age)&&age>=-0.8&&age<=max;}
 bool bad(const char*s){data_fault=true;processed.reset();processed_at={};scene.scan.clear();report(std::string("DATA_FAULT ")+s);return false;}
 bool health(){
   exec.spin_some(5ms);auto n=Clock::now();
   if(!scan||n-scan_at>700ms||!fresh(scan->header.stamp,.7)||scan->header.frame_id.empty())return bad("SCAN_STALE");
   if(!grid||n-grid_at>1500ms||!fresh(grid->header.stamp,1.5)||grid->header.frame_id!="map"||!scene.grid.valid())return bad("COSTMAP_STALE_OR_INVALID");
   if(!odom||n-odom_at>500ms||!fresh(odom->header.stamp,.5)||odom->header.frame_id!="odom")return bad("ODOM_STALE_OR_FRAME");
   odom_robot=pose2(odom->pose.pose);if(!finite(odom_robot))return bad("ODOM_POSE_INVALID");
   try{
     auto t=tf->lookupTransform("map","odom",tf2::TimePointZero);
     if(!fresh(t.header.stamp,.8))return bad("MAP_ODOM_STALE");
     auto p=tf->lookupTransform("map",base,tf2::TimePointZero);
     if(!fresh(p.header.stamp,.8))return bad("MAP_BASE_STALE");
     robot={p.transform.translation.x,p.transform.translation.y,tf2::getYaw(p.transform.rotation)};
     if(!finite(robot))return bad("ROBOT_POSE_INVALID");
   }catch(const tf2::TransformException&e){
     RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),2000,"V510 localization TF: %s",e.what());
     return bad("LOCALIZATION_TF_UNAVAILABLE");
   }
   // Nonblocking, bounded scan queue: newest *transformable* scan, never latest TF.
   // Keep pending newer scans while their exact-stamp transforms arrive.
   auto scan_fresh=[this](const sensor_msgs::msg::LaserScan::ConstSharedPtr&m,Clock::time_point received){
     if(!m||m->header.frame_id.empty()||(m->header.stamp.sec==0&&m->header.stamp.nanosec==0)||Clock::now()-received>SCAN_SYNC_LIMIT)return false;
     const double age=(node->now()-rclcpp::Time(m->header.stamp,node->get_clock()->get_clock_type())).seconds();
     return std::isfinite(age)&&age>=-.05&&age<=SCAN_SYNC_AGE;
   };
   while(!pending_scans.empty()&&Clock::now()-pending_scans.front().received>SCAN_SYNC_LIMIT)pending_scans.pop_front();
   std::string tf_error;
   for(size_t j=pending_scans.size();j>0;--j){
     const auto entry=pending_scans[j-1];const auto &m=entry.msg;
     if(!scan_fresh(m,entry.received))continue;
     if(processed&&rclcpp::Time(m->header.stamp)<=rclcpp::Time(processed->header.stamp))continue;
     geometry_msgs::msg::TransformStamped s;
     try{
       s=tf->lookupTransform("map",m->header.frame_id,rclcpp::Time(m->header.stamp,node->get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(0.0));
     }catch(const tf2::TransformException&e){tf_error=e.what();continue;}
     double a=tf2::getYaw(s.transform.rotation),c=std::cos(a),si=std::sin(a);std::vector<Point> points;
     if(!std::isfinite(a)||!std::isfinite(s.transform.translation.x)||!std::isfinite(s.transform.translation.y)||!std::isfinite(m->angle_min)||!std::isfinite(m->range_min))return bad("SCAN_GEOMETRY_INVALID");
     if(m->ranges.size()<30||!std::isfinite(m->angle_increment)||std::abs(m->angle_increment)*m->ranges.size()<5.2||!std::isfinite(m->range_max)||m->range_max<.5)return bad("SCAN_COVERAGE");
     int usable=0;
     for(size_t i=0;i<m->ranges.size();++i){double r=m->ranges[i];if(std::isinf(r)&&r>0){++usable;continue;}if(!std::isfinite(r)||r<std::max(.05,double(m->range_min))||r>m->range_max)continue;++usable;if(r>3.0)continue;
       double b=m->angle_min+i*double(m->angle_increment),x=r*std::cos(b),y=r*std::sin(b);points.push_back({s.transform.translation.x+c*x-si*y,s.transform.translation.y+si*x+c*y});}
     if(usable<int(m->ranges.size()/4))return bad("SCAN_TOO_FEW_VALID_BEAMS");
     scene.scan=std::move(points);processed=m;processed_at=entry.received;++processed_count;
     pending_scans.erase(pending_scans.begin(),pending_scans.begin()+j);break;
   }
   if(!scan_fresh(processed,processed_at)){
     if(!tf_error.empty())RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),2000,"V510 scan TF: %s",tf_error.c_str());
     return bad("SCAN_TF_SYNC_EXPIRED");
   }
   return true;
 }
 bool stopped(){return odom&&Clock::now()-cmd_at<=600ms&&still(odom->twist.twist)&&still(cmd);}
 void publish_route(bool force=false){if(force||Clock::now()-last_route>1s){route_pub->publish(committed);last_route=Clock::now();}}
 void clear_route(const BT::Blackboard::Ptr&bb){retaining_prefix=false;prefix_hold=false;committed=Path();committed.header.frame_id="map";committed.header.stamp=node->now();bb->set<Path>("path",Path());bb->set<Path>("candidate502",Path());publish_route(true);}
 std::vector<Pose> route_poses(const Path&p){std::vector<Pose> v;if(p.header.frame_id!="map")return v;v.reserve(p.poses.size());for(auto &q:p.poses){if(!q.header.frame_id.empty()&&q.header.frame_id!="map")return {};v.push_back(pose2(q.pose));}return v;}
 Scene::RouteCheck hard_route(const Path&p){return scene.hard_route(robot,route_poses(p));}
 Scene::RouteCheck warning_route(const Path&p){return scene.warning_route(robot,route_poses(p));}
 Scene::RouteCheck physical_grid_route(const Path&p){return scene.physical_grid_route(robot,route_poses(p));}
 void trial_compare(const Path&p,bool physical_blocked){auto t=scene.trial_warning_route(robot,route_poses(p));RCLCPP_INFO_THROTTLE(node->get_logger(),*node->get_clock(),1000,"V510 TRIAL_12_14_16_18 scan18=%s physical_block=%s",!t.valid?"INVALID":t.hit?"BLOCKED":"CLEAR",physical_blocked?"YES":"NO");}
 bool execution_clear(){return scene.execution_clear(robot,route_poses(committed));}
 bool execution_guard_report(){Block b;if(scene.execution_clear(robot,route_poses(committed),PREFIX,&b))return true;report("EXECUTION_PREFIX_UNSAFE_STOP_KEEP_GOAL "+block_detail(b));return false;}
 std::string block_detail(const Block&b){std::string out=b.reason;if(b.i>=0){out+=" cell_i="+std::to_string(b.i)+" cell_j="+std::to_string(b.j)+" cost="+std::to_string(b.value)+" cell_map_x="+std::to_string(b.point.x)+" y="+std::to_string(b.point.y)+" static_near="+(!scene.static_map.valid()?"UNKNOWN":scene.static_map.known_obstacle(b.point)?"YES":"NO");}else if(std::string_view(b.reason)=="SCAN")out+=" scan_map_x="+std::to_string(b.point.x)+" y="+std::to_string(b.point.y);return out;}
 bool duplicate_rejection(const Path&p){auto v=route_poses(p);for(auto &r:rejected){if(r.scan_id!=processed_count||r.grid!=grid||dist(r.robot,robot)>1e-6||std::abs(norm(r.robot.a-robot.a))>1e-6||r.poses.size()!=v.size())continue;bool same=true;for(size_t i=0;i<v.size();++i){if(dist(r.poses[i],v[i])>1e-6||std::abs(norm(r.poses[i].a-v[i].a))>1e-6){same=false;break;}}if(same)return true;}return false;}
 void remember_rejection(const Path&p){auto v=route_poses(p);if(v.empty()||!std::all_of(v.begin(),v.end(),finite))return;rejected.push_back({std::move(v),robot,processed_count,grid});while(rejected.size()>4)rejected.pop_front();}
 bool route_clear(const Path&p){auto r=hard_route(p);auto g=physical_grid_route(p);return r.valid&&!r.hit&&g.valid&&!g.hit;}
 void grid_hit_report(const std::string&kind,const Scene::RouteCheck&r){if(!r.valid){report(kind+" INVALID_PATH_OR_DEVIATION");return;}if(r.hit)report(kind+" footprint_pose_map_x="+std::to_string(r.at.x)+" y="+std::to_string(r.at.y)+" "+block_detail(r.block));}
 void hit_report(const std::string&kind,const Scene::RouteCheck&r){if(!r.valid){report(kind+" INVALID_PATH_OR_DEVIATION");return;}if(r.hit)report(kind+" scan_map_x="+std::to_string(r.point.x)+" y="+std::to_string(r.point.y)+" path_x="+std::to_string(r.at.x)+" y="+std::to_string(r.at.y));}
 Path rotation(double yaw){Path p;p.header.frame_id="map";p.header.stamp=node->now();Goal q;q.header=p.header;q.pose.position.x=robot.x;q.pose.position.y=robot.y;tf2::Quaternion r;r.setRPY(0,0,yaw);q.pose.orientation=tf2::toMsg(r);p.poses.push_back(q);return p;}
};
inline std::shared_ptr<Context> context(const BT::NodeConfiguration&cfg){std::shared_ptr<Context> c;try{c=cfg.blackboard->get<std::shared_ptr<Context>>("v502_context");}catch(const std::exception&){}if(!c){c=std::make_shared<Context>(cfg);cfg.blackboard->set("v502_context",c);}return c;}
class Nav502:public BT::SyncActionNode{
 std::shared_ptr<Context> c;
 bool same_goal(){Goal g;return getInput("goal",g)&&g.header.frame_id=="map"&&g.pose==c->goal.pose;}
 Status yes(){return Status::SUCCESS;} Status no(){return Status::FAILURE;}
 Status ok(bool v){return v?yes():no();}
public:
 Nav502(const std::string&n,const BT::NodeConfiguration&cfg):BT::SyncActionNode(n,cfg),c(context(cfg)){}
 static BT::PortsList providedPorts(){return {BT::InputPort<std::string>("op"),BT::InputPort<Goal>("goal"),BT::InputPort<Path>("candidate"),BT::InputPort<uint16_t>("error_code"),BT::InputPort<std::string>("direction"),BT::InputPort<double>("distance"),BT::OutputPort<Path>("rotation_path"),BT::OutputPort<double>("angle")};}
 Status tick() override{
   std::string op;if(!getInput("op",op))return no();auto bb=config().blackboard;
   if(op=="reset"){
     Goal g;if(!getInput("goal",g)||g.header.frame_id!="map"||!finite(pose2(g.pose)))return no();c->goal=g;c->active=true;c->remote_reject=c->near_reject=false;c->data_fault=c->plan_failed=c->obstacle=c->prefer_mppi=c->backup_tried=c->side_tried=c->initial_done=false;c->native_current_valid=false;c->recovery_episodes=0;c->reverse_total=c->forward_total=0.;c->pending_escape=false;c->pending_escape_direction.clear();c->no_motion_retries=0;c->backup_completed=false;c->rejected.clear();c->next_warning_plan={};c->blocked_event=false;c->motion_gate.reset();bb->set<uint16_t>("follow_path_error_code",0);c->clear_route(bb);c->report("NEW_GOAL");return yes();}
   if(!same_goal()){c->report("GOAL_CHANGED_CANCEL_AND_RESEND");return no();}
   if(op=="data_fault")return ok(c->data_fault);
   if(op=="clear_display"){c->clear_route(bb);return yes();}
   if(op=="initial_done")return ok(c->initial_done);
   if(op=="mark_initial"){c->initial_done=true;return yes();}
   if(op=="normal_mode")return ok(!c->prefer_mppi);
   if(op=="allow_mppi")return ok(!c->data_fault);
   if(!c->health())return no();
   if(op=="health"){c->publish_route();return ok(!c->data_fault);}
   const double dx=c->goal.pose.position.x-c->robot.x,dy=c->goal.pose.position.y-c->robot.y;
   const double d=std::hypot(dx,dy),bearing=d>.001?std::atan2(dy,dx):c->robot.a;
   if(op=="startup"){
     if(d<=.10||std::abs(norm(bearing-c->robot.a))<=ANGLE_TOL){c->report("STARTUP_ALREADY_WITHIN_20_DEG_OR_XY_REACHED");return no();}
     if(!c->stopped()){c->report("STARTUP_NOT_STATIONARY_SKIP_SINGLE_ATTEMPT");return no();}
     setOutput("rotation_path",c->rotation(bearing));c->report("STARTUP_DWB_SINGLE_ATTEMPT");return yes();}
   if(op=="motion_event")return ok(!c->data_fault&&!c->actual_stop_event());
   if(op=="start_plan"){
     if(c->data_fault)return no();c->remote_reject=c->near_reject=false;c->blocked_event=false;c->motion_gate.reset();
     bb->set<Path>("candidate502",Path());bb->set<uint16_t>("follow_path_error_code",0);
     c->report("GRIDBASED_PLAN_ONCE");return yes();}
   if(op=="commit"){
     if(c->data_fault)return no();Path p;if(!getInput("candidate",p))return no();
     auto poses=c->route_poses(p);
     if(poses.empty()||poses.size()>12000||!std::all_of(poses.begin(),poses.end(),finite)){c->report("INVALID_PATH_FORMAT");return no();}
     // NativePath502 has already validated this exact candidate, once.
     // No C++ corridor, scan, costmap, deviation or prefix veto.
     c->remote_reject=c->near_reject=false;c->committed=p;bb->set<Path>("path",p);c->blocked_event=false;c->motion_gate.reset();
     c->publish_route(true);c->report("FIXED_PATH_COMMITTED");return yes();}
   if(op=="follow_failed"){
     if(c->data_fault)return no();uint16_t code=0;getInput("error_code",code);
     using Result=nav2_msgs::action::FollowPath::Result;
     if(c->blocked_event||code==Result::NO_VALID_CONTROL||code==Result::PATIENCE_EXCEEDED||code==Result::FAILED_TO_MAKE_PROGRESS||code==Result::INVALID_PATH||code==Result::CONTROLLER_TIMED_OUT||code==Result::TF_ERROR){
       c->report("LOCAL_EXECUTION_FAILED code="+std::to_string(code)+" goal_distance="+std::to_string(d));return yes();}
     c->report("FOLLOW_FAILURE_NOT_RECOVERABLE code="+std::to_string(code));return no();}
   if(op=="resume_same_if_clear"){
     uint16_t code=0;getInput("error_code",code);
     if(c->data_fault||!c->stopped()||c->committed.poses.empty()||
        (!c->blocked_event&&code!=nav2_msgs::action::FollowPath::Result::NO_VALID_CONTROL))return no();
     // A cleared CM state after cancellation is NOT evidence of clearance.
     // Require fresh local clearance for one controller retry; RPP/CM remain active.
     if(!c->scene.translation(c->robot,.15,0.16))return no();
     c->blocked_event=false;c->motion_gate.reset();bb->set<uint16_t>("follow_path_error_code",0);
     c->report("RESUME_SAME_FIXED_PATH_ONCE");return yes();}
   // V5.19: cost 99/StartOccupied/PathInvalid is a recovery trigger, not
   // a NavigateToPose failure. Native Nav2 still checks each commanded motion.
   auto account_escape=[&](){
     if(!c->pending_escape)return;
     const double moved=dist(c->odom_robot,c->pending_escape_odom);
     if(std::isfinite(moved)){
       if(c->pending_escape_direction=="reverse")c->reverse_total+=moved;
       if(c->pending_escape_direction=="forward")c->forward_total+=moved;
     }
     c->pending_escape=false;c->pending_escape_direction.clear();
   };
   if(op=="recovery_enter"){
     account_escape();
     if(c->remote_reject&&!c->near_reject&&!c->local_obstruction()){
       c->report("RC2_REMOTE_PATH_REJECT_NO_LOCAL_ESCAPE");return no();}
     if(c->data_fault||!c->stopped()||c->recovery_episodes>=3){
       c->report("RECOVERY_UNAVAILABLE_OR_BUDGET_EXHAUSTED");return no();}
     ++c->recovery_episodes;c->report("RECOVERY_ENTER_EPISODE_"+std::to_string(c->recovery_episodes)+"_KEEP_GOAL");return yes();
   }
   if(op=="escape_probe"){
     account_escape();
     std::string direction;double distance=0;
     if(!getInput("direction",direction)||!getInput("distance",distance)||
        (direction!="forward"&&direction!="reverse")||!std::isfinite(distance)||
        distance<.04||distance>.10||c->data_fault||!c->stopped())return no();
     // Hard per-goal odometry budgets; do not restart by re-entering the BT.
     if(direction=="reverse"&&c->reverse_total+distance>.200001){c->report("REVERSE_BUDGET_EXHAUSTED");return no();}
     if(direction=="forward"&&c->forward_total+distance>.300001){c->report("FORWARD_BUDGET_EXHAUSTED");return no();}
     Block reason;
     const double signed_dist=direction=="forward"?distance:-distance;
     // Check a swept 16 cm physical CIRCLE (+1 cm sample allowance), not the
     // old rotated 34x34 cm square, which overblocked rear-wall corners.
     // An actual lethal grid cell / scan hit intersecting the disk remains hard
     // STOP, including at the initial pose. No costmap cells are rewritten.
     // Behavior Server / Collision Monitor independently enforce live safety.
     if(!c->scene.escape_segment_round(c->robot,advance(c->robot,signed_dist),PHYSICAL,true,&reason)){
       c->report("ESCAPE_"+direction+"_UNSAFE_"+c->block_detail(reason));return no();}
     c->pending_escape=true;c->pending_escape_direction=direction;c->pending_escape_odom=c->odom_robot;
     c->blocked_event=false;c->motion_gate.reset();
     c->report("ROUND_ESCAPE_"+direction+"_8CM_START");return yes();
   }
   if(op=="escape_done"){
     if(!c->pending_escape)return no();
     const double moved=dist(c->odom_robot,c->pending_escape_odom);
     if(!std::isfinite(moved))return no();
     account_escape();
     if(moved<.025){c->report("ESCAPE_NO_ODOMETRY_PROGRESS");return no();}
     c->report("ESCAPE_TRANSLATION_DONE_REPLAN_OR_CONTINUE");return yes();
   }
   if(op=="side_complete"){
     c->blocked_event=false;c->motion_gate.reset();
     c->report("SIDE_ESCAPE_DONE_REPLAN_ORIGINAL_GOAL");return yes();
   }
   if(op=="recovery_exhausted"){
     account_escape();
     c->report("RECOVERY_EXHAUSTED_NO_SAFE_MOTION_GOAL_FAILED");return no();
   }
   if(op=="manual_allowed"){
     if(c->data_fault||c->side_tried||!c->stopped()||!c->local_obstruction()){
       c->report("MANUAL_RECOVERY_NOT_SAFE_OR_NOT_NEEDED");return no();}
     c->blocked_event=false;c->motion_gate.reset();c->report("MANUAL_RECOVERY_ONCE");return yes();}
   if(op=="restore_committed"||op=="prepare_final"){
     // FollowPath may complete a phase and leave {path} empty. Restore the
     // exact path committed for THIS goal; never synthesize an empty path.
     const auto poses=c->route_poses(c->committed);
     if(c->data_fault||c->committed.header.frame_id!="map"||poses.empty()||poses.size()>12000||
        !std::all_of(poses.begin(),poses.end(),finite)){
       c->report("COMMITTED_PATH_UNAVAILABLE_OR_INVALID");return no();}
     if(op=="prepare_final"){
       if(d>.20){c->report("RC2_FINAL_TOO_FAR_REPLAN distance="+std::to_string(d));return no();}
       Path tail=c->committed;
       // Start at nearest pose within the last 40 cm of this route.
       size_t best=tail.poses.size()-1;double nearest=dist(c->robot,poses.back()),walk=0.;
       for(size_t j=poses.size()-1;j>0;--j){walk+=dist(poses[j],poses[j-1]);if(walk>.40)break;double dd=dist(c->robot,poses[j-1]);if(dd<nearest){nearest=dd;best=j-1;}}
       if(best>0&&best==tail.poses.size()-1)--best;
       tail.poses.erase(tail.poses.begin(),tail.poses.begin()+best);
       bb->set<Path>("path",tail);c->report("RC2_FINAL_SUFFIX poses="+std::to_string(tail.poses.size()));return yes();
     }
     bb->set<Path>("path",c->committed);
     c->report("RESTORED_NONEMPTY_COMMITTED_PATH");return yes();}
   if(op=="resume_data"){
     const auto poses=c->route_poses(c->committed);
     if(c->data_fault||c->committed.header.frame_id!="map"||poses.empty()||poses.size()>12000||
        !std::all_of(poses.begin(),poses.end(),finite))return no();
     // Restore the path on the BT blackboard BEFORE FollowPath restarts.
     bb->set<Path>("path",c->committed);
     c->blocked_event=false;c->motion_gate.reset();bb->set<uint16_t>("follow_path_error_code",0);
     c->report("DATA_RECOVERED_RESUME_FIXED_PATH_NONEMPTY");return yes();}
   if(op=="side"){
     if(c->data_fault)return no();
     if(c->side_tried)return no();c->side_tried=true;
     double a=c->scene.side_choice(c->robot,0.16);if(a==0||!c->stopped()){c->report("SIDE_ESCAPE_UNSAFE");return no();}
     c->blocked_event=false;c->motion_gate.reset();c->old_yaw=c->robot.a;c->side_angle=a;setOutput("angle",a);c->report("SIDE_ESCAPE_90_BEGIN");return yes();}
   if(op=="side_forward"){
     if(c->data_fault)return no();
     if(std::abs(norm(c->robot.a-c->old_yaw-c->side_angle))>10*PI/180||!c->stopped()||!c->scene.translation(c->robot,.30,0.16)){c->report("SIDE_FORWARD_RECHECK_FAILED");return no();}
     c->blocked_event=false;c->motion_gate.reset();c->maneuver_start=c->odom_robot;c->report("SIDE_FORWARD_30_BEGIN");return yes();}
   if(op=="return"){
     if(c->data_fault)return no();
     double moved=(c->odom_robot.x-c->maneuver_start.x)*std::cos(c->maneuver_start.a)+(c->odom_robot.y-c->maneuver_start.y)*std::sin(c->maneuver_start.a);
     double a=norm(c->old_yaw-c->robot.a);if(moved<.27||!c->stopped()||!c->scene.spin(c->robot,a,0.16)){c->report("RETURN_RECHECK_FAILED");return no();}c->blocked_event=false;c->motion_gate.reset();setOutput("angle",a);c->report("SIDE_RETURN_OLD_YAW");return yes();}
   if(op=="side_done"){
     if(c->data_fault)return no();
     if(std::abs(norm(c->old_yaw-c->robot.a))>10*PI/180){c->report("OLD_YAW_NOT_REACHED");return no();}
     c->blocked_event=false;c->motion_gate.reset();c->report("SIDE_ESCAPE_DONE_FINAL_PLAN");return yes();}
   if(op=="data_recovered"){if(c->data_fault)return no();c->report("STARTUP_DATA_READY");return yes();}
   return no();
 }
};
class Wait502:public BT::StatefulActionNode{
 std::shared_ptr<Context> c;Clock::time_point begin{},stable{};uint64_t stable_count=0,seen_scan=0;unsigned fresh_after=0;std::string mode;rclcpp::Time stable_ros{0,0,RCL_ROS_TIME};
 Status check(){
   Goal g;if(!getInput("goal",g)||g.header.frame_id!="map"||g.pose!=c->goal.pose)return Status::FAILURE;
   auto n=Clock::now();bool ready=c->health();
   // FollowPath is halted by the guard branch. Never send motion from this wait.
   if(mode=="hold"){
     if(!ready||c->data_fault||!c->prefix_hold)return Status::FAILURE;
     if(n-begin>=6s){c->report("PREFIX_HOLD_TIMEOUT_KEEP_GOAL_RECOVERY");return Status::FAILURE;}
     c->report("HOLD_MOTION_WHILE_PLANNING");return Status::RUNNING;
   }
   bool good=ready&&(mode=="ready"||c->stopped());
   if(good){
     if(stable==Clock::time_point{}){stable=n;stable_count=c->processed_count;seen_scan=stable_count;fresh_after=0;stable_ros=c->node->now();}
     if(mode=="post_turn"&&c->processed&&c->processed_count!=seen_scan){
       seen_scan=c->processed_count;
       if(rclcpp::Time(c->processed->header.stamp,stable_ros.get_clock_type())>stable_ros)++fresh_after;
     }
     bool post=mode=="post_turn"&&n-stable>=300ms&&fresh_after>=2&&c->processed&&c->grid&&
       rclcpp::Time(c->processed->header.stamp,stable_ros.get_clock_type())>stable_ros&&
       rclcpp::Time(c->grid->header.stamp,stable_ros.get_clock_type())>stable_ros;
     if((mode=="ready"&&n-stable>=500ms&&c->processed_count>=stable_count+2)||(mode=="stopped"&&n-stable>=300ms)||post){
       if(mode=="ready"||post)c->data_fault=false;
       c->report(mode=="ready"?"DATA_READY":post?"POST_TURN_FRESH_SCAN_AND_COSTMAP":"ROBOT_STANDSTILL_CONFIRMED");return Status::SUCCESS;}}
   else stable=Clock::time_point{};
   const bool tf_recoverable=(c->last_message.find("MAP_ODOM_STALE")!=std::string::npos||
       c->last_message.find("MAP_BASE_STALE")!=std::string::npos||
       c->last_message.find("LOCALIZATION_TF_UNAVAILABLE")!=std::string::npos||
       c->last_message.find("SCAN_TF_SYNC_EXPIRED")!=std::string::npos);
   const auto bound=(mode=="ready"||(mode=="post_turn"&&tf_recoverable))?22s:6s;
   if(n-begin>=bound){c->report(mode=="ready"?"WAIT_TF_OR_SENSOR_TIMEOUT_NO_MOTION":"WAIT_TIMEOUT_NO_RECOVERY_MOTION");return Status::FAILURE;}
   return Status::RUNNING;
 }
public:
 Wait502(const std::string&n,const BT::NodeConfiguration&cfg):BT::StatefulActionNode(n,cfg),c(context(cfg)){}
 static BT::PortsList providedPorts(){return {BT::InputPort<std::string>("mode"),BT::InputPort<Goal>("goal")};}
 Status onStart()override{if(!getInput("mode",mode)||(mode!="ready"&&mode!="stopped"&&mode!="post_turn"&&mode!="hold"))return Status::FAILURE;begin=Clock::now();stable={};return check();}
 Status onRunning()override{return check();}
 void onHalted()override{stable={};}
};

// RC2 bounded alternative A*: does not modify the live costmap.
namespace detour522 {
struct XY {double x,y;};
struct GridView {
 int w,h; double res; const std::vector<int8_t>& data;
 bool valid()const{return w>0&&h>0&&w<=10000&&h<=10000&&std::isfinite(res)&&res>=.01&&res<=.2&&size_t(w)*h==data.size()&&data.size()<=300000;}
 int cell(XY p)const{if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<0||p.y<0||p.x>=w*res||p.y>=h*res)return -1;return int(p.y/res)*w+int(p.x/res);}
 XY center(int i)const{return {(i%w+.5)*res,(i/w+.5)*res};}
 bool hard(int i)const{return i<0||size_t(i)>=data.size()||data[i]<0||data[i]>=99;}
 bool disk(XY p,double r)const{
   if(cell(p)<0||p.x-r<0||p.y-r<0||p.x+r>=w*res||p.y+r>=h*res)return false;
   int a=int((p.x-r)/res),b=int((p.x+r)/res),c=int((p.y-r)/res),d=int((p.y+r)/res);
   for(int y=c;y<=d;++y)for(int x=a;x<=b;++x){
     int v=data[y*w+x];if(v>=0&&v<100)continue;
     double dx=std::max({x*res-p.x,0.,p.x-(x+1)*res}),dy=std::max({y*res-p.y,0.,p.y-(y+1)*res});
     if(dx*dx+dy*dy<=r*r)return false;
   }return !hard(cell(p));
 }
 bool line(XY a,XY b,double r)const{
   double d=std::hypot(b.x-a.x,b.y-a.y);if(!std::isfinite(d)||d/res>12000)return false;
   int n=std::max(1,int(std::ceil(d/(res*.5))));
   for(int k=0;k<=n;++k){double t=double(k)/n;if(!disk({a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)},r+res*.25))return false;}
   return true;
 }
};
inline std::vector<XY> search(const GridView& g,XY start,XY goal,double radius,double weight,int& expanded){
 expanded=0;if(!g.valid())return {};
 int a=g.cell(start),b=g.cell(goal);if(a<0||b<0)return {};
 // Grid centres and exact endpoints must both be safe. No forced clearing of start/goal.
 const double r=radius+g.res*.25;
 if(!g.disk(start,r)||!g.disk(goal,r)||!g.line(start,g.center(a),radius)||!g.line(g.center(b),goal,radius))return {};
 const auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds(140);
 size_t n=g.data.size();std::vector<double> best(n,std::numeric_limits<double>::infinity());std::vector<int> parent(n,-1);std::vector<int8_t> clear(n,-1);
 auto safe=[&](int i){if(clear[i]<0)clear[i]=g.disk(g.center(i),r)?1:0;return clear[i]==1;};
 using Item=std::pair<double,int>;std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;
 auto h=[&](int i){auto p=g.center(i),z=g.center(b);return std::hypot(p.x-z.x,p.y-z.y);};
 best[a]=0;q.push({h(a),a});
 while(!q.empty()){
   if(++expanded>60000||std::chrono::steady_clock::now()>until)return {};
   auto item=q.top();q.pop();int i=item.second;if(item.first>best[i]+h(i)+1e-9)continue;
   if(i==b){std::vector<XY> p;for(int k=b;k>=0;k=parent[k]){p.push_back(g.center(k));if(k==a)break;if(p.size()>12000)return {};}
     std::reverse(p.begin(),p.end());p.insert(p.begin(),start);p.push_back(goal);
     // Remove only collinear points; preserve all actual turns.
     std::vector<XY> out;for(auto z:p){if(!out.empty()&&std::hypot(z.x-out.back().x,z.y-out.back().y)<1e-8)continue;
       if(out.size()>=2){auto u=out[out.size()-2],v=out.back();double x=v.x-u.x,y=v.y-u.y,dx=z.x-v.x,dy=z.y-v.y;
         if(std::abs(x*dy-y*dx)<1e-9&&x*dx+y*dy>0)out.pop_back();}out.push_back(z);}
     return out;}
   int x=i%g.w,y=i/g.w;
   for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){if(!dx&&!dy)continue;int xx=x+dx,yy=y+dy;if(xx<0||yy<0||xx>=g.w||yy>=g.h)continue;
     int j=yy*g.w+xx;if(!safe(j))continue;
     if(dx&&dy&&(!safe(y*g.w+xx)||!safe(yy*g.w+x)))continue;
     if(!g.line(g.center(i),g.center(j),radius))continue;
     double v=best[i]+g.res*std::hypot(dx,dy)*(1+weight*double(g.data[j])/98.0);
     if(v+1e-9<best[j]){best[j]=v;parent[j]=i;q.push({v+h(j),j});}
   }
 }return {};
}
} // detour522

class NativePath502:public BT::StatefulActionNode {
 using S=nav2_msgs::srv::IsPathValid;
 using Client=rclcpp::Client<S>;
 std::shared_ptr<Context> c;Client::SharedPtr client;
 std::optional<Client::FutureAndRequestId> pending;Clock::time_point since;Path checked_path;
 std::vector<std::pair<std::string,Path>> choices;size_t choice=0;bool adaptive=false,raw_geometry=false;
 // Grid costs are OccupancyGrid values, NOT native 0..255 values.
 // This is only a conservative screen for modified geometry; the native
 // footprint validator is still mandatory. No costmap cells are modified.
 struct CostScore {double peak=0,mean=0;bool clear=true;};
 CostScore score(const Path &p,bool report=true){
   CostScore out;const auto &g=c->scene.grid;size_t count=0;
   if(!g.valid()||!std::isfinite(g.res)||g.res<=0){out.clear=false;return out;}
   auto sample=[&](double x,double y){
     const auto q=g.local({x,y});
     if(!std::isfinite(q.x)||!std::isfinite(q.y)||q.x<0||q.y<0||q.x>=g.w*g.res||q.y>=g.h*g.res){out.clear=false;return;}
     int ix=int(std::floor(q.x/g.res)),iy=int(std::floor(q.y/g.res));
     int v=int(g.data[size_t(iy)*g.w+ix]);
     if(v<0||v>=99){out.clear=false;if(report)c->report("RC2_SCREEN_BLOCK cost="+std::to_string(v)+" map_x="+std::to_string(x)+" y="+std::to_string(y)+" distance="+std::to_string(std::hypot(x-c->robot.x,y-c->robot.y)));return;}
     out.peak=std::max(out.peak,double(v));out.mean+=v;++count;
   };
   if(p.poses.empty()){out.clear=false;return out;}
   auto a=p.poses.front().pose.position;sample(a.x,a.y);
   const double step=std::min(.025,double(g.res)*.5);
   for(size_t i=1;i<p.poses.size()&&out.clear;++i){
     auto b=p.poses[i].pose.position;double d=std::hypot(b.x-a.x,b.y-a.y);
     if(!std::isfinite(d)||d/step>12000||count>48000){out.clear=false;break;}
     int n=std::max(1,int(std::ceil(d/step)));
     for(int k=1;k<=n&&out.clear;++k){double t=double(k)/n;sample(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y));}
     a=b;
   }
   if(count)out.mean/=count;return out;
 }
 std::optional<Path> softened(const Path &raw,double alpha,int passes){
   if(raw.poses.size()<3||!c->scene.grid.valid())return std::nullopt;
   const double res=c->scene.grid.res;
   if(!std::isfinite(res)||res<=0)return std::nullopt;
   Path p=raw;const double limit=std::min(.025,res*.45);bool moved=false;
   // Jacobi updates, bounded displacement from original, endpoints untouched.
   for(int k=0;k<passes;++k){Path next=p;
     for(size_t i=1;i+1<p.poses.size();++i){
       auto a=p.poses[i-1].pose.position,b=p.poses[i].pose.position,d=p.poses[i+1].pose.position;
       if(std::hypot(b.x-a.x,b.y-a.y)<1e-5||std::hypot(d.x-b.x,d.y-b.y)<1e-5)continue;
       auto &q=next.poses[i].pose.position;const auto o=raw.poses[i].pose.position;
       q.x=b.x+alpha*((a.x+d.x)*.5-b.x);q.y=b.y+alpha*((a.y+d.y)*.5-b.y);
       double dx=q.x-o.x,dy=q.y-o.y,r=std::hypot(dx,dy);
       if(r>limit){q.x=o.x+dx*limit/r;q.y=o.y+dy*limit/r;}
       // Only change a local corner if both adjacent links stay centre-clear.
       Path local;local.header=p.header;local.poses={p.poses[i-1],next.poses[i],p.poses[i+1]};
       if(!score(local,false).clear){q=b;continue;}
       moved=moved||std::hypot(q.x-b.x,q.y-b.y)>1e-6;
     }p=std::move(next);
   }
   if(!moved)return std::nullopt;
   auto before=score(raw,false),after=score(p);
   if(!after.clear)return std::nullopt;
   c->report("RC2_SOFT_SCORE before_peak="+std::to_string(before.peak)+" after_peak="+std::to_string(after.peak)+" before_mean="+std::to_string(before.mean)+" after_mean="+std::to_string(after.mean));
   return densified(p,raw_geometry);
 }
 std::optional<Path> densified(const Path &p,bool raw_heading){
   if(p.poses.empty()||!c->scene.grid.valid())return std::nullopt;
   const double res=c->scene.grid.res;
   if(!std::isfinite(res)||res<=0)return std::nullopt;
   Path dense=p;dense.poses.clear();dense.poses.push_back(p.poses.front());
   const double step=std::min(.025,res*.5);
   for(size_t i=1;i<p.poses.size();++i){
     const auto a=p.poses[i-1].pose.position,b=p.poses[i].pose.position;
     double dx=b.x-a.x,dy=b.y-a.y,d=std::hypot(dx,dy);
     if(!std::isfinite(d)||d/step>12000)return std::nullopt;
     int n=std::max(1,int(std::ceil(d/step)));
     if(dense.poses.size()+size_t(n)>12000)return std::nullopt;
     // For raw Smac geometry, assign an actual segment heading rather than yaw=0.
     if(raw_heading&&d>1e-6){tf2::Quaternion rot;rot.setRPY(0,0,std::atan2(dy,dx));dense.poses.back().pose.orientation=tf2::toMsg(rot);}
     for(int k=1;k<=n;++k){auto q=p.poses[i];double t=double(k)/n;
       q.pose.position.x=a.x+dx*t;q.pose.position.y=a.y+dy*t;
       q.pose.position.z=a.z+(b.z-a.z)*t;
       if(d>1e-6){tf2::Quaternion rot;rot.setRPY(0,0,std::atan2(dy,dx));q.pose.orientation=tf2::toMsg(rot);}
       dense.poses.push_back(q);
     }
   }
   dense.poses.back()=p.poses.back();return dense;
 }

 std::optional<Path> detour(double radius,double weight){
   if(!c->grid||!c->scene.grid.valid()||!c->health())return std::nullopt;
   const auto snapshot=c->grid;const auto &info=snapshot->info;auto o=pose2(info.origin);
   if(!finite(o))return std::nullopt;
   double co=std::cos(o.a),si=std::sin(o.a);
   auto local=[&](double x,double y){x-=o.x;y-=o.y;return detour522::XY{co*x+si*y,-si*x+co*y};};
   detour522::GridView g{int(info.width),int(info.height),info.resolution,snapshot->data};
   int expanded=0;auto p=detour522::search(g,local(c->robot.x,c->robot.y),local(c->goal.pose.position.x,c->goal.pose.position.y),radius,weight,expanded);
   c->report("RC2_DETOUR_SEARCH radius="+std::to_string(radius)+" weight="+std::to_string(weight)+" expanded="+std::to_string(expanded)+" points="+std::to_string(p.size()));
   if(p.size()<2)return std::nullopt;
   Path out;out.header.frame_id="map";out.header.stamp=c->node->now();
   for(auto a:p){Goal q=c->goal;q.header=out.header;q.pose.position.x=o.x+co*a.x-si*a.y;q.pose.position.y=o.y+si*a.x+co*a.y;out.poses.push_back(q);}
   out.poses.back()=c->goal;out.poses.back().header=out.header;
   auto dense=densified(out,true);if(!dense||!score(*dense).clear)return std::nullopt;
   return dense;
 }

 // A detour can be gently smoothed only if its independent swept-disc
 // clearance is preserved. Native validation remains mandatory for each choice.
 bool detour_clearance(const Path &p,double radius){
   if(!c->grid||p.poses.size()<2)return false;
   const auto snapshot=c->grid;const auto &info=snapshot->info;auto o=pose2(info.origin);
   if(!finite(o))return false;
   double co=std::cos(o.a),si=std::sin(o.a);
   auto local=[&](const Goal& q){double x=q.pose.position.x-o.x,y=q.pose.position.y-o.y;return detour522::XY{co*x+si*y,-si*x+co*y};};
   detour522::GridView g{int(info.width),int(info.height),info.resolution,snapshot->data};
   if(!g.valid())return false;
   for(size_t i=1;i<p.poses.size();++i)if(!g.line(local(p.poses[i-1]),local(p.poses[i]),radius))return false;
   return true;
 }
 void append_detour(double radius,double weight,const std::string& label){
   auto p=detour(radius,weight);if(!p)return;
   if(auto q=softened(*p,.18,3);q&&detour_clearance(*q,radius))choices.emplace_back(label+"_SMOOTH",std::move(*q));
   choices.emplace_back(label,std::move(*p));
 }

 Status send_choice(){
   checked_path=choices[choice].second;
   if(!client->service_is_ready())return fault("IS_PATH_VALID_SERVICE_UNAVAILABLE");
   auto req=std::make_shared<S::Request>();req->path=checked_path;
   try{pending.emplace(client->async_send_request(req));since=Clock::now();return Status::RUNNING;}
   catch(const std::exception&){return fault("IS_PATH_VALID_REQUEST_ERROR");}
 }
 void report_invalid_path(const S::Response &response){
   std::string msg="NAV2_PATH_INVALID candidate="+choices[choice].first+" poses="+std::to_string(checked_path.poses.size());
   if(!response.invalid_pose_indices.empty()){
     const int32_t i=response.invalid_pose_indices.front();
     msg+=" index="+std::to_string(i);
     if(i>=0&&static_cast<size_t>(i)<checked_path.poses.size()){
       auto &p=checked_path.poses[static_cast<size_t>(i)].pose.position;
       const double distance=std::hypot(p.x-c->robot.x,p.y-c->robot.y);
       if(distance>.5)c->remote_reject=true;else c->near_reject=true;
       msg+=" map_x="+std::to_string(p.x)+" y="+std::to_string(p.y)+" distance="+std::to_string(std::hypot(p.x-c->robot.x,p.y-c->robot.y));
     }
   }else if(c->scene.grid.valid()){
     // The Jazzy PlannerServer may NOT fill invalid_pose_indices: report an
     // indicative high-cost centre cell, NOT an authoritative collision index.
     const auto &grid=c->scene.grid;
     bool suspect=false;
     for(size_t i=0;i<checked_path.poses.size();++i){
       const auto &p=checked_path.poses[i].pose.position;
       const auto q=grid.local({p.x,p.y});
       if(!std::isfinite(q.x)||!std::isfinite(q.y))continue;
       int x=int(std::floor(q.x/grid.res)),y=int(std::floor(q.y/grid.res));
       if(x<0||y<0||x>=grid.w||y>=grid.h)continue;
       int cost=int(grid.data[size_t(y)*grid.w+x]);
       if(cost<0||cost>=99){msg+=" suspect_center_index="+std::to_string(i)+
         " suspect_cost="+std::to_string(cost)+" map_x="+
         std::to_string(p.x)+" y="+std::to_string(p.y);suspect=true;break;}
     }
     if(!suspect&&c->grid){const auto &info=c->grid->info;
       detour522::GridView v{int(info.width),int(info.height),info.resolution,c->grid->data};
       if(v.valid())for(size_t i=0;i<checked_path.poses.size();++i){const auto &p=checked_path.poses[i].pose.position;
         const auto q=grid.local({p.x,p.y});
         if(!v.disk({q.x,q.y},.18)) {msg+=" suspect_disk_index="+std::to_string(i)+" map_x="+std::to_string(p.x)+" y="+std::to_string(p.y)+" distance="+std::to_string(std::hypot(p.x-c->robot.x,p.y-c->robot.y));break;}}
     }
   }
   c->report(msg);
 }
 Status fault(const char *why){if(pending){client->remove_pending_request(pending->request_id);pending.reset();}c->bad(why);return Status::FAILURE;}
 bool goal_ok(){Goal g;return getInput("goal",g)&&g.header.frame_id=="map"&&g.pose==c->goal.pose;}
public:
 NativePath502(const std::string&n,const BT::NodeConfiguration&cfg):BT::StatefulActionNode(n,cfg),c(context(cfg)){
   client=c->node->create_client<S>("/is_path_valid",rmw_qos_profile_services_default,c->group);
 }
 static BT::PortsList providedPorts(){return {BT::InputPort<Goal>("goal"),BT::InputPort<Path>("path"),BT::InputPort<bool>("adaptive",false,"Try bounded smoothing then original candidate"),BT::InputPort<bool>("raw_geometry",false,"Smac internal smoother disabled"),BT::InputPort<bool>("detour_only",false,"Bounded alternative grid search"),BT::OutputPort<Path>("selected_path")};}
 Status onStart()override{
   if(!goal_ok()||c->data_fault)return Status::FAILURE;
   bool detour_only=false;getInput("detour_only",detour_only);
   if(detour_only){
     choices.clear();choice=0;adaptive=true;raw_geometry=true;
     if(!c->health())return Status::FAILURE;
     append_detour(.21,4.0,"RC2_DETOUR_WIDE");
     append_detour(.18,1.0,"RC2_DETOUR_NEAR");
     if(choices.empty()){c->report("RC2_DETOUR_NO_ROUTE_OR_BUDGET");return Status::FAILURE;}
     c->report("V522_TRY "+choices[0].first);return send_choice();
   }
   Path p;if(!getInput("path",p)||p.poses.empty()||p.header.frame_id!="map"||p.poses.size()>12000){
     c->report("PATH_CANDIDATE_EMPTY_OR_BAD_FRAME");return Status::FAILURE;
   }
   for(const auto &point:p.poses){
     if(!point.header.frame_id.empty()&&point.header.frame_id!="map"){
       c->report("PATH_POSE_FRAME_MISMATCH");return Status::FAILURE;
     }
     if(!finite(pose2(point.pose))){c->report("PATH_POSE_NONFINITE");return Status::FAILURE;}
   }
   choices.clear();choice=0;adaptive=false;getInput("adaptive",adaptive);raw_geometry=false;getInput("raw_geometry",raw_geometry);
   if(adaptive){
     if(!c->health())return Status::FAILURE;
     if(auto q=softened(p,.30,4))choices.emplace_back("SMOOTH",std::move(*q));
     if(auto q=softened(p,.12,2))choices.emplace_back("GENTLE",std::move(*q));
   }
   // Rank only the smooth variants by soft costs, never veto on soft increase.
   if(choices.size()>1){auto a=score(choices[0].second,false),b=score(choices[1].second,false);
     if(b.mean+.15*b.peak+.5<a.mean+.15*a.peak)std::swap(choices[0],choices[1]);}
   if(raw_geometry){
     if(score(p).clear){if(auto q=densified(p,true))choices.emplace_back("RAW_GEOMETRY",std::move(*q));}
   }else{choices.emplace_back("PLANNER_ORIGINAL",std::move(p));}
   if(choices.empty()){c->report("V522_NO_SCREENED_CANDIDATE");return Status::FAILURE;}
   c->report("V522_TRY "+choices[0].first);return send_choice();
 }
 Status onRunning()override{
   if(!goal_ok()||c->data_fault){onHalted();return Status::FAILURE;}
   c->exec.spin_some(5ms);
   if(!pending)return fault("IS_PATH_VALID_NO_REQUEST");
   if(pending->future.wait_for(0ms)==std::future_status::ready){
     try{auto response=pending->future.get();bool valid=response->is_valid;pending.reset();
       if(!valid){report_invalid_path(*response);
         if(adaptive&&choice+1<choices.size()){++choice;if(!c->health())return Status::FAILURE;
           c->report("V522_TRY "+choices[choice].first);return send_choice();}
         return Status::FAILURE;}
       if(adaptive){
         // Only publish the exact path approved by the native service.
         if(!setOutput("selected_path",checked_path))return fault("V522_SELECTED_PATH_OUTPUT_ERROR");
         c->report("V522_ACCEPT "+choices[choice].first+" poses="+std::to_string(checked_path.poses.size()));
       }
       return Status::SUCCESS;}
     catch(const std::exception&){return fault("IS_PATH_VALID_RESPONSE_ERROR");}
   }
   if(Clock::now()-since>800ms)return fault("IS_PATH_VALID_TIMEOUT");
   return Status::RUNNING;
 }
 void onHalted()override{if(pending){client->remove_pending_request(pending->request_id);pending.reset();}}
};

}
