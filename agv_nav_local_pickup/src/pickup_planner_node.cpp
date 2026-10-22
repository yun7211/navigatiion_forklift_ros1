#include "agv_nav_local_pickup/pickup_planner_node.hpp"

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <agv_nav_msgs/PoseSteering.h>
#include <agv_nav_msgs/Operation.h>

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace agv_nav_local_pickup {
namespace {
bool readPose(const geometry_msgs::Pose &message, Pose &pose) {
  const auto &q = message.orientation;
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-6 || !std::isfinite(message.position.x) ||
      !std::isfinite(message.position.y)) { return false; }
  const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
  pose = {message.position.x, message.position.y,
          std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))};
  return true;
}

geometry_msgs::Pose messagePose(const Pose &pose) {
  geometry_msgs::Pose result;
  result.position.x = pose.x;
  result.position.y = pose.y;
  result.orientation.z = std::sin(pose.yaw / 2.0);
  result.orientation.w = std::cos(pose.yaw / 2.0);
  return result;
}
}  // namespace

PickupPlannerNode::PickupPlannerNode(const ros::NodeHandle &nh,
                                     const ros::NodeHandle &private_nh) {
  private_nh.param("wheelbase", config_.wheelbase, config_.wheelbase);
  private_nh.param("max_steering", config_.max_steering, config_.max_steering);
  private_nh.param("speed", config_.speed, config_.speed);
  private_nh.param("direction", config_.direction, config_.direction);
  private_nh.param("insertion_distance", config_.insertion_distance, config_.insertion_distance);
  private_nh.param("body_front", config_.body_front, config_.body_front);
  private_nh.param("body_rear", config_.body_rear, config_.body_rear);
  private_nh.param("half_width", config_.half_width, config_.half_width);
  private_nh.param("safety_margin", config_.safety_margin, config_.safety_margin);
  private_nh.param("max_acceleration", config_.max_acceleration, config_.max_acceleration);
  private_nh.param("max_jerk", config_.max_jerk, config_.max_jerk);
  private_nh.param("max_time", config_.max_time, config_.max_time);

  path_pub_ = nh.advertise<nav_msgs::Path>("pickup_path", 10);
  service_ = nh.advertiseService("get_pickup_path",
                                 &PickupPlannerNode::serviceCallback, this);
}

bool PickupPlannerNode::serviceCallback(agv_nav_msgs::GetPath::Request &request,
                                        agv_nav_msgs::GetPath::Response &response) {
  nav_msgs::Path visualization;
  visualization.header = request.map.header;
  visualization.header.stamp = ros::Time::now();

  Pose start, goal;
  Grid map;
  map.width = request.map.info.width;
  map.height = request.map.info.height;
  map.resolution = request.map.info.resolution;
  map.data = request.map.data;

  if (request.target.goal_op.operation != agv_nav_msgs::Operation::LOAD ||
      request.map.header.frame_id.empty() ||
      !readPose(request.target.start.pose, start) ||
      !readPose(request.target.goal.pose, goal) ||
      !readPose(request.map.info.origin, map.origin)) {
    ROS_WARN("Rejected invalid pickup request");
    path_pub_.publish(visualization);
    return true;
  }

  const auto began = std::chrono::steady_clock::now();
  const auto result = planPickup(start, goal, map, config_);
  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - began).count();

  if (!result.valid || !std::isfinite(request.max_planning_time) ||
      (request.max_planning_time > 0.0 && elapsed > request.max_planning_time)) {
    ROS_WARN("Pickup planning rejected: %s", result.error.c_str());
    path_pub_.publish(visualization);
    return true;
  }

  response.path.robot_id = request.target.robot_id;
  response.path.goal_id = request.target.goal_id;
  response.path.target_start = request.target.start;
  response.path.target_goal = request.target.goal;
  for (const auto &point : result.path) {
    agv_nav_msgs::PoseSteering pose;
    pose.pose = messagePose(point.pose);
    pose.steering = point.steering;
    response.path.path.push_back(pose);

    geometry_msgs::PoseStamped displayed;
    displayed.header = visualization.header;
    displayed.pose = pose.pose;
    visualization.poses.push_back(displayed);
  }
  response.valid = true;
  path_pub_.publish(visualization);
  ROS_INFO("Pickup path: %zu points, %.3f s", result.path.size(), elapsed);
  return true;
}

}  // namespace agv_nav_local_pickup
