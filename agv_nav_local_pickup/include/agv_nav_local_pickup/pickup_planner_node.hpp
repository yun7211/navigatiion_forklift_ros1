#pragma once

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <agv_nav_msgs/GetPath.h>

#include "agv_nav_local_pickup/pickup_planner.hpp"

namespace agv_nav_local_pickup {

// ROS1 node wrapping the polynomial pickup planner (pallet approach + insertion).
class PickupPlannerNode {
public:
  PickupPlannerNode(const ros::NodeHandle &nh, const ros::NodeHandle &private_nh);

private:
  bool serviceCallback(agv_nav_msgs::GetPath::Request &request,
                       agv_nav_msgs::GetPath::Response &response);

  Config config_;
  ros::ServiceServer service_;
  ros::Publisher path_pub_;
};

}  // namespace agv_nav_local_pickup
