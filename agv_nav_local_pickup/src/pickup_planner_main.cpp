#include "agv_nav_local_pickup/pickup_planner_node.hpp"

int main(int argc, char **argv) {
  ros::init(argc, argv, "local_pickup_planner");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  agv_nav_local_pickup::PickupPlannerNode node(nh, private_nh);
  ros::spin();
  return 0;
}
