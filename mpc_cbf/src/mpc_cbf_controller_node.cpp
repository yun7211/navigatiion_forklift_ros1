#include "mpc_cbf/mpc_cbf_controller_node.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>

namespace mpc_cbf
{
MpcCbfControllerNode::MpcCbfControllerNode(const ros::NodeHandle& nh,
                                           const ros::NodeHandle& private_nh)
{
  MpcCbfConfig config;
  private_nh.param("wheelbase", config.wheelbase, config.wheelbase);
  private_nh.param("control_dt", config.dt, config.dt);
  private_nh.param("horizon", config.horizon, config.horizon);
  private_nh.param("max_speed", config.max_speed, config.max_speed);
  private_nh.param("max_steering_angle", config.max_steering_angle, config.max_steering_angle);
  private_nh.param("stop_distance", config.stop_distance, config.stop_distance);
  private_nh.param("goal_tolerance", config.goal_tolerance, config.goal_tolerance);
  private_nh.param("data_timeout", data_timeout_, 1.0);
  if (!std::isfinite(data_timeout_) || data_timeout_ <= 0) {
    throw std::invalid_argument("Invalid data timeout parameter");
  }
  controller_ = std::make_unique<MpcCbfTracking>(config);
  command_pub_ = nh.advertise<mpc_cbf::VehicleCmd>("vehicle_cmd", 10);
  odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
    "odometry", 10, &MpcCbfControllerNode::odomCallback, this);
  trajectory_sub_ = nh.subscribe<mpc_cbf::LocalTrajectory>(
    "local_trajectory", 10, &MpcCbfControllerNode::trajectoryCallback, this);
  state_sub_ = nh.subscribe<mpc_cbf::TrajectoryState>(
    "trajectory_state", 10, &MpcCbfControllerNode::stateCallback, this);
  timer_ = nh.createTimer(ros::Duration(config.dt), &MpcCbfControllerNode::update, this);
  ROS_INFO("MPC-CBF rear-steering controller started");
}

void MpcCbfControllerNode::odomCallback(const nav_msgs::OdometryConstPtr& message)
{
  odom_ = message;
  odom_time_ = Clock::now();
}

void MpcCbfControllerNode::trajectoryCallback(
  const mpc_cbf::LocalTrajectoryConstPtr& message)
{
  trajectory_ = message;
  trajectory_time_ = Clock::now();
}

void MpcCbfControllerNode::stateCallback(
  const mpc_cbf::TrajectoryStateConstPtr& message)
{
  align_failed_ = message->align_failed_flag != 0;
}

void MpcCbfControllerNode::publish(const Control& command)
{
  mpc_cbf::VehicleCmd message;
  message.speed = command[0];
  message.steering_angle = command[1];
  command_pub_.publish(message);
}

void MpcCbfControllerNode::stop() { publish(controller_->stop()); }

void MpcCbfControllerNode::halt(const char* reason)
{
  const std::string message(reason);
  publish(controller_->stop(message.c_str()));
  const auto now = Clock::now();
  if (std::chrono::duration<double>(now - last_warning_).count() > 2.0) {
    ROS_WARN("MPC stopped: %s", message.c_str());
    last_warning_ = now;
  }
}

void MpcCbfControllerNode::update(const ros::TimerEvent&)
{
  const auto now = Clock::now();
  auto age = [now](Clock::time_point received) {
    return std::chrono::duration<double>(now - received).count();
  };
  if (!odom_ || !trajectory_) { halt("waiting_for_odometry_and_trajectory"); return; }
  if (age(odom_time_) > data_timeout_ || age(trajectory_time_) > data_timeout_) {
    halt("stale_odometry_or_trajectory"); return;
  }
  const auto& frame = odom_->header.frame_id;
  if (frame.empty() || trajectory_->header.frame_id != frame) {
    halt("trajectory_frame_mismatch"); return;
  }
  if (align_failed_) { halt("alignment_failed"); return; }
  const auto& q = odom_->pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm) || norm < 1e-12) { halt("invalid_odometry_orientation"); return; }
  const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y) / norm,
                                1 - 2 * (q.y * q.y + q.z * q.z) / norm);
  const auto& position = odom_->pose.pose.position;
  std::vector<TrackingPoint> points;
  points.reserve(trajectory_->trajectory.size());
  for (const auto& point : trajectory_->trajectory) {
    points.push_back({point.x, point.y, point.yaw, point.speed, point.curve, point.gear});
  }
  const auto command = controller_->solve({position.x, position.y, yaw}, points);
  if (std::strcmp(controller_->status(), "optimal") != 0 &&
      std::strcmp(controller_->status(), "stopped") != 0) {
    halt(controller_->status()); return;
  }
  publish(command);
}
}  // namespace mpc_cbf
