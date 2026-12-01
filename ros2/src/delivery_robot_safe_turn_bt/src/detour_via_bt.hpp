#pragma once
// Generate a genuine, collision-screened via-point for Nav2's
// ComputePathThroughPoses.  This BT node ONLY proposes poses, NEVER cmds motion.
// The Nav2 planner validates whole paths through lethal/unknown cells, and
// Controller/Collision Monitor check actual velocity independently.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_util/robot_utils.hpp"
#include "detour_core.hpp"

namespace delivery_robot_safe_turn_bt {
using namespace std::chrono_literals;

class ChooseDetourVia : public BT::SyncActionNode {
public:
  ChooseDetourVia(const std::string &name, const BT::NodeConfiguration &config)
  : BT::SyncActionNode(name, config) {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node_->get_parameter_or<std::string>("robot_base_frame", base_frame_, "base_link");
    status_ = node_->create_publisher<std_msgs::msg::String>("/nav/detour_candidate/status", 10);
    points_pub_ = node_->create_publisher<geometry_msgs::msg::PoseArray>("/nav/detour_candidate_waypoints", 10);
    sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/global_costmap/costmap", rclcpp::QoS(1).reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> g(mu_);
        latest_map_ = msg;
        map_received_ = std::chrono::steady_clock::now();
      });
  }
  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::string>("side"),
      BT::OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals")
    };
  }
  BT::NodeStatus tick() override {
    geometry_msgs::msg::PoseStamped goal;
    std::string side;
    if (!getInput("goal", goal) || goal.header.frame_id.empty()) return fail("NO_GOAL");
    if (!getInput("side", side) || (side != "left" && side != "right")) return fail("BAD_SIDE");
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
    {
      std::lock_guard<std::mutex> g(mu_);
      if (!latest_map_ || std::chrono::steady_clock::now() - map_received_ > 1500ms)
        return fail("NO_FRESH_GLOBAL_COSTMAP");
      map = latest_map_;
    }
    if (map->header.frame_id != goal.header.frame_id ||
        map->info.resolution <= 0.0f || map->info.width < 3 || map->info.height < 3 ||
        map->data.size() != static_cast<size_t>(map->info.width) * map->info.height)
      return fail("INVALID_COSTMAP_OR_FRAME");
    geometry_msgs::msg::PoseStamped pose;
    if (!nav2_util::getCurrentPose(pose, *tf_, goal.header.frame_id, base_frame_, 0.25))
      return fail("NO_ROBOT_TF");
    delivery_detour::Grid grid;
    grid.width=static_cast<int>(map->info.width);
    grid.height=static_cast<int>(map->info.height);
    grid.resolution=map->info.resolution;
    grid.origin_x=map->info.origin.position.x;
    grid.origin_y=map->info.origin.position.y;
    grid.origin_yaw=tf2::getYaw(map->info.origin.orientation);
    grid.data=&map->data;
    delivery_detour::Waypoint via_candidate;
    if (!delivery_detour::choose_via(
        grid, pose.pose.position.x, pose.pose.position.y,
        goal.pose.position.x, goal.pose.position.y, side=="left", via_candidate))
      return fail("NO_FREE_LATERAL_VIA_" + side);
    const double px=via_candidate.x, py=via_candidate.y;
    geometry_msgs::msg::PoseStamped via = goal;
    via.header.stamp = node_->now();
    via.pose.position.x = px;
    via.pose.position.y = py;
    via.pose.position.z = 0.0;
    const double heading = std::atan2(goal.pose.position.y-py, goal.pose.position.x-px);
    via.pose.orientation.x = 0.0;
    via.pose.orientation.y = 0.0;
    via.pose.orientation.z = std::sin(0.5*heading);
    via.pose.orientation.w = std::cos(0.5*heading);
    auto fresh_goal=goal;
    fresh_goal.header.stamp=node_->now();
    setOutput("goals", std::vector<geometry_msgs::msg::PoseStamped>{via, fresh_goal});
    geometry_msgs::msg::PoseArray waypoints;
    waypoints.header = via.header;
    waypoints.poses.push_back(via.pose);
    waypoints.poses.push_back(goal.pose);
    points_pub_->publish(waypoints);
    report("VIA_"+side+" x="+std::to_string(px)+" y="+std::to_string(py)+
           " PENDING_NAV2_COMPUTE_PATH_THROUGH_POSES");
    return BT::NodeStatus::SUCCESS;
  }
private:
  BT::NodeStatus fail(const std::string &msg) {
    report("VIA_UNAVAILABLE "+msg);
    return BT::NodeStatus::FAILURE;
  }
  void report(const std::string &s) {
    std_msgs::msg::String out;out.data=s;status_->publish(out);
    RCLCPP_INFO(node_->get_logger(),"ChooseDetourVia: %s",s.c_str());
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string base_frame_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr points_pub_;
  std::mutex mu_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_map_;
  std::chrono::steady_clock::time_point map_received_{};
};
}  // namespace delivery_robot_safe_turn_bt
