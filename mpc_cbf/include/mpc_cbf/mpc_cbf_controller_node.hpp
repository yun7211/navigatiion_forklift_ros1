#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>

#include "mpc_cbf/mpc_cbf_tracking.hpp"
#include "mpc_cbf/LocalTrajectory.h"
#include "mpc_cbf/TrajectoryState.h"
#include "mpc_cbf/VehicleCmd.h"

namespace mpc_cbf
{
class MpcCbfControllerNode
{
public:
  explicit MpcCbfControllerNode(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh);
  void stop();

private:
  using Clock = std::chrono::steady_clock;
  void update(const ros::TimerEvent& event);
  void publish(const Control& command);
  void halt(const char* reason);
  void odomCallback(const nav_msgs::OdometryConstPtr& message);
  void trajectoryCallback(const mpc_cbf::LocalTrajectoryConstPtr& message);
  void stateCallback(const mpc_cbf::TrajectoryStateConstPtr& message);

  std::unique_ptr<MpcCbfTracking> controller_;
  double data_timeout_;
  bool align_failed_ = false;
  nav_msgs::OdometryConstPtr odom_;
  mpc_cbf::LocalTrajectoryConstPtr trajectory_;
  Clock::time_point odom_time_, trajectory_time_, last_warning_{};
  ros::Subscriber odom_sub_, trajectory_sub_, state_sub_;
  ros::Publisher command_pub_;
  ros::Timer timer_;
};
}  // namespace mpc_cbf
