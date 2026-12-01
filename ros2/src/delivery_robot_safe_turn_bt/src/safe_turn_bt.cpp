#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "selector_core.hpp"

namespace delivery_robot_safe_turn_bt {
using namespace std::chrono_literals;
class ChooseSafeTurn : public BT::SyncActionNode {
public:
  ChooseSafeTurn(const std::string&name,const BT::NodeConfiguration&config)
  : BT::SyncActionNode(name,config) {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node_->get_parameter_or<std::string>("robot_base_frame",base_frame_,"base_link");
    report_=node_->create_publisher<std_msgs::msg::String>("/nav/safe_turn/status",10);
    scan_sub_=node_->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg){onScan(msg);});
  }
  static BT::PortsList providedPorts() {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
            BT::OutputPort<double>("spin_dist"),
            BT::InputPort<bool>("startup",false,"Only spin if goal heading error is large")};
  }
  BT::NodeStatus tick() override {
    geometry_msgs::msg::PoseStamped goal;
    if(!getInput("goal",goal) || goal.header.frame_id.empty())return fail("NO_GOAL");
    std::vector<delivery_safe_turn::Point> pts;
    {
      std::lock_guard<std::mutex> lock(m_);
      if(!has_scan_ || std::chrono::steady_clock::now()-last_scan_>700ms)
        return fail("STALE_SCAN_OR_TF");
      pts=points_;
    }
    geometry_msgs::msg::PoseStamped pose;
    if(!nav2_util::getCurrentPose(pose,*tf_,goal.header.frame_id,base_frame_,0.25))
      return fail("NO_GOAL_TF");
    const double dx=goal.pose.position.x-pose.pose.position.x;
    const double dy=goal.pose.position.y-pose.pose.position.y;
    const double yaw=tf2::getYaw(pose.pose.orientation);
    const double target=(std::hypot(dx,dy)>0.25)?std::atan2(dy,dx):tf2::getYaw(goal.pose.orientation);
    bool startup=false;
    getInput("startup",startup);
    const double angle=startup?delivery_safe_turn::choose_startup(target-yaw,pts):
                              delivery_safe_turn::choose(target-yaw,pts);
    if (std::abs(angle)<0.20)return fail("NO_CLEAR_SPIN_ARC");
    setOutput("spin_dist",angle);
    std_msgs::msg::String msg;msg.data="SAFE_TURN selected="+std::to_string(angle)+
      " rad; Nav2 Spin will still validate the rolling costmap and Collision Monitor";
    report_->publish(msg);
    RCLCPP_INFO(node_->get_logger(),"%s",msg.data.c_str());
    return BT::NodeStatus::SUCCESS;
  }
private:
  BT::NodeStatus fail(const char*reason) {
    std_msgs::msg::String msg;msg.data=std::string("SAFE_TURN_BLOCKED: ")+reason;
    report_->publish(msg);RCLCPP_WARN(node_->get_logger(),"%s",msg.data.c_str());
    return BT::NodeStatus::FAILURE;
  }
  void onScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr&msg) {
    if(msg->header.frame_id.empty()||msg->ranges.empty())return;
    geometry_msgs::msg::TransformStamped tr;
    try {
      tr=tf_->lookupTransform(base_frame_,msg->header.frame_id,
                             rclcpp::Time(msg->header.stamp),rclcpp::Duration::from_seconds(0.03));
    } catch (const tf2::TransformException&) {return;}
    const double phi=tf2::getYaw(tr.transform.rotation);
    const double c=std::cos(phi),s=std::sin(phi);
    std::vector<delivery_safe_turn::Point> points;
    const size_t step=std::max<size_t>(1,msg->ranges.size()/900);
    for(size_t i=0;i<msg->ranges.size();i+=step) {
      const double r=msg->ranges[i];
      if(!std::isfinite(r) || r<=std::max<double>(0.05,msg->range_min) ||
         r>=msg->range_max || r>2.0)continue;
      const double a=msg->angle_min+static_cast<double>(i)*msg->angle_increment;
      const double x=r*std::cos(a),y=r*std::sin(a);
      points.push_back({tr.transform.translation.x+c*x-s*y,
                        tr.transform.translation.y+s*x+c*y});
    }
    if(points.size()<3)return;
    std::lock_guard<std::mutex> lock(m_);
    points_=std::move(points);last_scan_=std::chrono::steady_clock::now();has_scan_=true;
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer>tf_;
  std::string base_frame_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr report_;
  std::mutex m_;
  std::vector<delivery_safe_turn::Point>points_;
  std::chrono::steady_clock::time_point last_scan_{};
  bool has_scan_{false};
};
} // namespace delivery_robot_safe_turn_bt
#include "detour_via_bt.hpp"
#include "corridor502_bt.hpp"

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<nav502::Nav502>("Nav502");
  factory.registerNodeType<nav502::Wait502>("Wait502");
  factory.registerNodeType<nav502::NativePath502>("NativePath502");
  factory.registerNodeType<delivery_robot_safe_turn_bt::ChooseSafeTurn>("ChooseSafeTurn");
  factory.registerNodeType<delivery_robot_safe_turn_bt::ChooseDetourVia>("ChooseDetourVia");
}
